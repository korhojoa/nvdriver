//! USB dock write combining. The Linux adapter owns the two byte buffers
//! and the USB transfers. This plan owns their offsets and ordering.
//! The caller serializes access with the pump lock.

use core::mem::{align_of, size_of, swap};

#[derive(Clone, Copy, Default)]
struct Piece {
    rel: u64,
    bytes: u32,
    at: u32,
}

/// Opaque to C. A zeroed allocation is an empty plan.
#[derive(Default)]
pub struct Batch {
    pieces: [Piece; 32],
    count: usize,
    used: u32,
}

const _: () = assert!(align_of::<Batch>() <= align_of::<u64>());

#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_dock_batch_size() -> usize {
    size_of::<Window>()
}

/// Reserve a source span. A refusal leaves the entire plan unchanged so
/// the caller can flush older writes before accepting an overlapping one.
pub(super) fn batch_reserve(batch: &mut Batch, rel: u64, bytes: u32, capacity: u32) -> u32 {
    let Some(end) = rel.checked_add(u64::from(bytes)) else {
        return u32::MAX;
    };
    let at = batch.used;
    if bytes == 0 || bytes > capacity.min(WINDOW as u32).saturating_sub(at) {
        return u32::MAX;
    }
    let used = at + bytes;
    for piece in batch.pieces.iter_mut().take(batch.count) {
        let limit = piece.rel + u64::from(piece.bytes);
        if rel < limit && piece.rel < end {
            return u32::MAX;
        }
        // Descending addresses: all higher spans have been checked.
        // Join only if both the source and destination are contiguous.
        if rel == limit && piece.at + piece.bytes == at {
            piece.bytes += bytes;
            batch.used = used;
            return at;
        }
    }
    if batch.count == batch.pieces.len() {
        return u32::MAX;
    }
    let mut incoming = Piece { rel, bytes, at };
    for (i, slot) in batch.pieces.iter_mut().enumerate() {
        if i == batch.count {
            *slot = incoming;
            break;
        }
        if slot.rel < incoming.rel {
            swap(slot, &mut incoming);
        }
    }
    batch.count += 1;
    batch.used = used;
    at
}

/// Pop the lowest address. A nonzero more flag joins the next piece to
/// the same transfer. On a failed transfer discard everything still held.
pub(super) fn next(
    batch: &mut Batch,
    discard: bool,
    rel: &mut u64,
    at: &mut u32,
    more: &mut u32,
) -> u32 {
    if discard || batch.count == 0 {
        batch.count = 0;
        batch.used = 0;
        return 0;
    }
    batch.count -= 1;
    let Some(piece) = batch.pieces.get(batch.count) else {
        return 0;
    };
    *rel = piece.rel;
    *at = piece.at;
    *more = u32::from(
        batch
            .count
            .checked_sub(1)
            .and_then(|i| batch.pieces.get(i))
            .is_some_and(|next| next.rel == piece.rel + u64::from(piece.bytes)),
    );
    piece.bytes
}

const WINDOW: usize = 0x10000;

/// Return one contiguous BAR write. The caller consumes the returned pointer
/// before modifying either buffer or asking for the next run. A failed write
/// discards the unsent tail, including disjoint runs.
pub(super) fn batch_run(
    batch: &mut Batch,
    discard: bool,
    input: &mut [u8; WINDOW],
    output: &mut [u8; WINDOW],
    start: &mut u64,
    src: &mut *mut u8,
    pieces: &mut u32,
) -> u32 {
    let (mut rel, mut at, mut more) = (0, 0, 0);
    let mut bytes = 0;
    *pieces = 0;
    loop {
        let n = next(batch, discard, &mut rel, &mut at, &mut more);
        if n == 0 {
            return 0;
        }
        if *pieces == 0 {
            *start = rel;
            if more == 0 {
                *src = input.as_mut_ptr().wrapping_add(at as usize);
                *pieces = 1;
                return n;
            }
            *src = output.as_mut_ptr();
        }
        crate::le::idx::copy(
            &mut output[bytes as usize..],
            &input[at as usize..(at + n) as usize],
        );
        *pieces += 1;
        bytes += n;
        if more == 0 {
            return bytes;
        }
    }
}

// Linux allocates this object zeroed and pins it under probe_lock. No C
// caller needs to know the window size or mutate a partially sent batch.
#[repr(C)]
pub(crate) struct Window {
    plan: Batch,
    input: [u8; WINDOW],
    output: [u8; WINDOW],
}

use super::usb_dock_recovery::Binding;
#[cfg(not(test))]
type Pci = *mut core::ffi::c_void;

impl Window {
    // Only a single, fully owned span can cross an isolated source upload.
    // Keep the bytes pending on a clean decline. Never replay a possibly
    // issued write on an ambiguous completion.
    #[inline(never)]
    pub(crate) fn with_prefix(
        &mut self,
        aperture: (u64, u64),
        source: Option<(u64, u64)>,
        post: &mut super::usb_dock_transport::Postlude<'_>,
        send: impl FnOnce(&mut super::usb_dock_transport::Postlude<'_>) -> i32,
    ) -> Option<i32> {
        use super::usb_dock_layout::dock_overlap;
        use super::usb_dock_transport::{Postlude, SampleSubmission, Segment, Submission};
        let [ring, put, bell] = post.job.list.writes else {
            return None;
        };
        if self.plan.count != 1 || post.published || post.job.list.suffix.is_some() {
            return None;
        }
        let piece = self.plan.pieces[0];
        let n = u64::from(piece.bytes);
        let start = aperture.0.checked_add(piece.rel)?;
        if piece.at != 0
            || piece.bytes != self.plan.used
            || n == 0
            || n > 160
            || (start | n) & 3 != 0
            || piece.rel.checked_add(n)? > aperture.1
            || start.checked_add(n).is_none()
            || source.is_some_and(|(off, len)| dock_overlap(off, len, piece.rel, n))
            || dock_overlap(post.job.offset, 16, piece.rel, n)
            || post.job.list.writes.iter().any(|w| {
                w.bar == 1
                    && dock_overlap(w.offset, core::mem::size_of_val(w.data) as u64, start, n)
            })
        {
            return None;
        }
        // An opaque zero keeps x86_64 from filling the array with memset.
        let mut data = [core::hint::black_box(0u32); 40];
        let data = &mut data[..n as usize / 4];
        for (i, dst) in data.iter_mut().enumerate() {
            *dst = crate::le::idx::u32(&self.input, i * 4);
        }
        let writes = [
            Segment {
                bar: 1,
                offset: start,
                data,
            },
            *ring,
            *put,
            *bell,
        ];
        let mut fused = Postlude {
            target: post.target,
            job: SampleSubmission {
                list: Submission {
                    tag: post.job.list.tag,
                    suffix: None,
                    writes: &writes,
                },
                offset: post.job.offset,
                value: None,
            },
            published: false,
        };
        let rc = send(&mut fused);
        if fused.published || (rc != 0 && rc != -11) {
            self.plan.count = 0;
            self.plan.used = 0;
        }
        post.published = fused.published;
        post.job.value = fused.job.value;
        Some(rc)
    }

    fn flush_held(
        &mut self,
        b: &mut Binding,
        mut send: impl FnMut(u64, *mut u8, u32, u32) -> i32,
    ) -> i32 {
        let (mut start, mut src, mut pieces) = (0, core::ptr::null_mut(), 0);
        loop {
            let rc = b.failure();
            let bytes = batch_run(
                &mut self.plan,
                rc != 0,
                &mut self.input,
                &mut self.output,
                &mut start,
                &mut src,
                &mut pieces,
            );
            if bytes == 0 {
                return rc;
            }
            b.record_batch_error(send(start, src, bytes, pieces));
        }
    }

    fn hold_write(
        &mut self,
        b: &mut Binding,
        rel: u64,
        data: &[u8],
        send: impl FnMut(u64, *mut u8, u32, u32) -> i32,
    ) -> bool {
        if data.is_empty() || data.len() > WINDOW || b.failure() != 0 {
            return false;
        }
        let bytes = data.len() as u32;
        let mut at = batch_reserve(&mut self.plan, rel, bytes, WINDOW as u32);
        if at == u32::MAX {
            if self.flush_held(b, send) != 0 {
                return false;
            }
            at = batch_reserve(&mut self.plan, rel, bytes, WINDOW as u32);
            if at == u32::MAX {
                return false;
            }
        }
        crate::le::idx::copy(&mut self.input[at as usize..], data);
        true
    }
}

#[cfg(not(test))]
mod linux {
    use super::*;
    unsafe extern "C" {
        fn nv_rs_dock_bar_xfer(
            pci: Pci,
            rel: u64,
            buf: *mut u8,
            n: u64,
            write: bool,
            pieces: u32,
        ) -> i32;
    }

    // SAFETY: Linux holds probe_lock, pins the optional window and passes
    // either a separate buffer for this synchronous access or null to drain.
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_bar(
        pci: Pci,
        b: &mut Binding,
        window: *mut Window,
        rel: u64,
        buf: *mut u8,
        n: u64,
        write: bool,
        hold: bool,
    ) -> i32 {
        let send = |start, data, len: u32, pieces| unsafe {
            nv_rs_dock_bar_xfer(pci, start, data, u64::from(len), true, pieces)
        };
        if let Some(w) = unsafe { window.as_mut() } {
            if write && hold && !buf.is_null() && n <= WINDOW as u64 {
                let data = unsafe { core::slice::from_raw_parts(buf, n as usize) };
                if w.hold_write(b, rel, data, send) {
                    return 0;
                }
            }
            w.flush_held(b, send);
        }
        let rc = b.failure();
        if rc != 0 || buf.is_null() {
            return rc;
        }
        unsafe { nv_rs_dock_bar_xfer(pci, rel, buf, n, write, 0) }
    }
}

#[cfg(test)]
mod tests {
    use super::{batch_reserve as reserve, batch_run as run, Batch, WINDOW};

    #[test]
    fn failed_overlap_cannot_replay_held_data_after_last_close() {
        use super::super::usb_dock_recovery::{nv_rs_usb_map_close, nv_rs_usb_map_open};
        use super::{Binding, Window};
        let mut w = Window {
            plan: Batch::default(),
            input: [0; WINDOW],
            output: [0; WINDOW],
        };
        let mut b = Binding::default();
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, false, 0, 73, &mut false),
            0
        );
        let mut sent = Vec::new();
        let mut fail = |addr, _, len, pieces| {
            sent.push((addr, len, pieces));
            -5
        };
        assert!(w.hold_write(&mut b, 8, &[1; 4], &mut fail));
        assert!(w.hold_write(&mut b, 0, &[2; 4], &mut fail));
        assert!(!w.hold_write(&mut b, 0, &[3; 4], &mut fail));
        assert!(!w.hold_write(&mut b, 16, &[4; 4], &mut fail));
        assert_eq!(w.flush_held(&mut b, &mut fail), -5);
        assert_eq!(sent, [(0, 4, 1)]);
        assert_eq!(b.stop_error(false), -5);
        assert!(nv_rs_usb_map_close(&mut b));
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, false, 0, 73, &mut false),
            0
        );
        assert_eq!(
            w.flush_held(&mut b, |_, _, _, _| panic!("replayed write")),
            0
        );
        assert!(w.hold_write(&mut b, 0, &[7; 4], |_, _, _, _| unreachable!()));
        let mut fresh = 0;
        assert_eq!(
            w.flush_held(&mut b, |addr, data, len, _| {
                assert_eq!((addr, len), (0, 4));
                fresh = unsafe { *data };
                0
            }),
            0
        );
        assert_eq!(fresh, 7);
    }

    #[test]
    fn held_push_is_not_replayed_or_lost_on_decline() {
        use super::super::usb_dock_transport::{Postlude, SampleSubmission, Segment, Submission};
        use super::{Binding, Window};
        let mut w = Window {
            plan: Batch::default(),
            input: [0; WINDOW],
            output: [0; WINDOW],
        };
        let mut binding = Binding::default();
        let data = [3u8; 60];
        for rel in [128, 188] {
            assert!(w.hold_write(&mut binding, rel, &data, |_, _, _, _| unreachable!()));
        }
        let writes = [
            Segment {
                bar: 1,
                offset: 8192,
                data: &[1, 2, 3, 4],
            },
            Segment {
                bar: 1,
                offset: 16384,
                data: &[2],
            },
            Segment {
                bar: 0,
                offset: 128,
                data: &[1],
            },
        ];
        let mut post = Postlude {
            target: 12,
            job: SampleSubmission {
                list: Submission {
                    tag: 0,
                    suffix: None,
                    writes: &writes,
                },
                offset: 256,
                value: None,
            },
            published: false,
        };
        for (window, source) in [
            ((4096, 240), None),
            ((4096, 4096), Some((247, 16))),
            ((8064, 4096), None),
        ] {
            assert_eq!(
                w.with_prefix(window, source, &mut post, |_| unreachable!()),
                None
            );
        }
        for rc in [0, -11, -5] {
            assert_eq!(
                w.with_prefix((4096, 4096), None, &mut post, |job| {
                    let p = &job.job.list.writes[0];
                    assert_eq!(p.offset, 4224);
                    assert_eq!(p.data, &[0x03030303; 30]);
                    assert!(super::super::usb_dock_transport::postlude_fits(
                        &job.job, 13
                    ));
                    rc
                }),
                Some(rc)
            );
        }
        assert_eq!(w.plan.count, 0);
        assert!(w.hold_write(&mut binding, 128, &data, |_, _, _, _| unreachable!()));
        assert_eq!(
            w.with_prefix((4096, 4096), None, &mut post, |job| {
                job.published = true;
                0
            }),
            Some(0)
        );
        assert!(post.published);
        assert_eq!(w.flush_held(&mut binding, |_, _, _, _| panic!("replay")), 0);
    }

    #[test]
    fn all_write_orders() {
        let mut input = [0; WINDOW];
        let mut output = [0; WINDOW];
        let mut plan = Batch::default();
        let (mut start, mut src, mut pieces) = (0, core::ptr::null_mut(), 0);
        let mut seen = 0;
        for order in 0u32..256 {
            let indices = [0, 2, 4, 6].map(|shift| (order >> shift) & 3);
            if indices.iter().fold(0, |mask, i| mask | (1 << i)) != 15 {
                continue;
            }
            for i in indices {
                let at = reserve(&mut plan, u64::from(4 * i), 4, WINDOW as u32) as usize;
                input[at..at + 4].fill((seen * 4 + i) as u8);
            }
            assert_eq!(
                run(
                    &mut plan,
                    false,
                    &mut input,
                    &mut output,
                    &mut start,
                    &mut src,
                    &mut pieces
                ),
                16
            );
            assert_eq!(start, 0);
            let direct = order == 0xe4;
            assert_eq!(pieces == 1, direct);
            let data = if direct { &mut input } else { &mut output };
            assert_eq!(src, data.as_mut_ptr());
            for (i, word) in data[..16].as_chunks::<4>().0.iter().enumerate() {
                assert_eq!(*word, [(seen * 4) as u8 + i as u8; 4]);
            }
            assert_eq!(
                run(
                    &mut plan,
                    false,
                    &mut input,
                    &mut output,
                    &mut start,
                    &mut src,
                    &mut pieces
                ),
                0
            );
            seen += 1;
        }
        assert_eq!(seen, 24);
    }

    #[test]
    fn discard_failed_batch() {
        let mut input = [0; WINDOW];
        let mut output = [0; WINDOW];
        let mut plan = Batch::default();
        let (mut start, mut src, mut pieces) = (0, core::ptr::null_mut(), 0);
        assert_eq!(reserve(&mut plan, 12, 4, 8), 0);
        assert_eq!(reserve(&mut plan, 0, 4, 8), 4);
        assert_eq!(
            run(
                &mut plan,
                false,
                &mut input,
                &mut output,
                &mut start,
                &mut src,
                &mut pieces
            ),
            4
        );
        assert_eq!(
            (start, src, pieces),
            (0, input.as_mut_ptr().wrapping_add(4), 1)
        );
        assert_eq!(
            run(
                &mut plan,
                true,
                &mut input,
                &mut output,
                &mut start,
                &mut src,
                &mut pieces
            ),
            0
        );
        assert_eq!(
            run(
                &mut plan,
                false,
                &mut input,
                &mut output,
                &mut start,
                &mut src,
                &mut pieces
            ),
            0
        );
        assert_eq!(reserve(&mut plan, 12, 4, 8), 0);
    }
}
