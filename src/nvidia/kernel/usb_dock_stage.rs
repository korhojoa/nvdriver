//! USB SRAM staging. The queue lock protects the staging window. A read
//! that armed the dock must always finish, even if the copy never launched.

use super::usb_dock_io::Port;
use super::usb_dock_recovery::{ENODEV, ESHUTDOWN};
use super::usb_dock_transport::{geometry, Geometry, PIPE_MAX};
use core::ffi::c_void;

// Linux errno values used by the adapter.
const EIO: i32 = -5;
const ENXIO: i32 = -6;
const EAGAIN: i32 = -11;
const EINVAL: i32 = -22;

pub(super) trait Transport {
    fn write(&mut self) -> i32;
    fn arm(&mut self) -> i32;
    fn copy(&mut self, upload: bool) -> i32;
    fn finish(&mut self, receive: bool) -> i32;
    fn now(&self) -> u64;
}

#[derive(Debug, PartialEq)]
enum Outcome {
    Complete,
    NoChannel,
    Failed(i32),
}

impl Outcome {
    fn usb(rc: i32) -> Self {
        if rc == 0 {
            Self::Complete
        } else {
            Self::Failed(rc)
        }
    }
    fn engine(rc: i32) -> Self {
        if rc == 1 {
            Self::NoChannel
        } else {
            Self::usb(rc)
        }
    }
}

fn stage_chunk(io: &mut impl Transport, upload: bool, split: &mut u64) -> Outcome {
    if upload {
        let rc = io.write();
        *split = io.now();
        if rc != 0 {
            return Outcome::Failed(rc);
        }
        return Outcome::engine(io.copy(true));
    }
    let rc = io.arm();
    if rc != 0 {
        *split = io.now();
        return Outcome::Failed(rc);
    }
    let launch = Outcome::engine(io.copy(false));
    *split = io.now();
    let finish = io.finish(launch == Outcome::Complete);
    // A clean cancellation preserves the launch outcome. A failed
    // cancellation is terminal even when no copy channel was available.
    if launch == Outcome::Complete || finish != 0 {
        Outcome::usb(finish)
    } else {
        launch
    }
}

fn previous_error(error: i32, batch: i32) -> i32 {
    if error != 0 {
        error
    } else {
        batch
    }
}

fn fail_transfer(rc: i32, error: &mut i32, batch: &mut i32) -> i32 {
    *error = if matches!(rc, ENODEV | ESHUTDOWN) {
        ENODEV
    } else {
        EIO
    };
    *batch = *error;
    *error
}

fn transfer(
    io: &mut impl Transport,
    upload: bool,
    fallback: bool,
    split: &mut u64,
    error: &mut i32,
    batch: &mut i32,
) -> i32 {
    let previous = previous_error(*error, *batch);
    if previous != 0 {
        *split = io.now();
        return previous;
    }
    match stage_chunk(io, upload, split) {
        Outcome::Complete => 0,
        Outcome::NoChannel if upload && fallback => EAGAIN,
        Outcome::NoChannel => ENXIO,
        Outcome::Failed(rc) => fail_transfer(rc, error, batch),
    }
}

impl Geometry {
    // Only the direct path can retire a short last chunk. Both paths
    // require four full payloads before starting a new pipeline group.
    pub(super) fn pipeline_chunks(&self, bytes: u64, direct: bool) -> usize {
        let size = self.payload as u64;
        if bytes < 4 * size {
            return 0;
        }
        let count = if direct {
            bytes.div_ceil(size)
        } else {
            bytes / size
        };
        count.min(PIPE_MAX as u64) as usize
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_pipeline_candidate(bytes: u64) -> bool {
    geometry().pipeline_chunks(bytes, true) != 0
}

#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_stage_bytes() -> u32 {
    Port::BYTES
}

unsafe extern "C" {
    fn nv_rs_dock_host_transfer(
        token: u64,
        off: u64,
        buf: *mut u8,
        len: u64,
        to_host: bool,
        before: *mut u8,
    ) -> i32;
}

/// Direct transfers use a contiguous caller buffer. Mirrored transfers
/// reuse a single SRAM-sized scratch buffer and an optional full snapshot.
/// A readback publishes changed bytes and advances the snapshot to them.
#[repr(C)]
pub struct StageRange {
    phys: u64,
    page: u64,
    token: u64,
    rel: u64,
    bytes: u64,
    buffer: *mut u8,
    snapshot: *mut u8,
    gpu: u32,
    upload: bool,
    direct: bool,
    fallback: bool,
    postlude: *mut c_void,
}

struct Span {
    offset: usize,
    phys: u64,
    host: u64,
    bytes: u32,
    fallback: bool,
}

impl StageRange {
    fn validate(&self) -> i32 {
        let Some(end) = self.rel.checked_add(self.bytes) else {
            return EINVAL;
        };
        let Some(host) = self.page.checked_mul(4096) else {
            return EINVAL;
        };
        if self.bytes == 0
            || self.bytes > isize::MAX as u64
            || self.phys.checked_add(end).is_none()
            || host.checked_add(end).is_none()
        {
            return EINVAL;
        }
        0
    }

    #[cfg(test)]
    fn chunks(&self, visit: impl FnMut(Span) -> i32) -> i32 {
        if self.validate() != 0 {
            return EINVAL;
        }
        self.chunks_from(0, visit)
    }

    fn chunks_from(&self, mut done: u64, mut visit: impl FnMut(Span) -> i32) -> i32 {
        let host = self.page * 4096;
        while done < self.bytes {
            let bytes = (self.bytes - done).min(u64::from(Port::BYTES));
            let rel = self.rel + done;
            let rc = visit(Span {
                offset: done as usize,
                phys: self.phys + rel,
                host: host + rel,
                bytes: bytes as u32,
                fallback: self.upload && !self.direct && self.fallback && done == 0,
            });
            if rc != 0 {
                // EAGAIN is reserved for safe BAR fallback before any GPU work.
                return if rc == EAGAIN && done != 0 { EIO } else { rc };
            }
            done += bytes;
        }
        0
    }
}

/// # Safety
/// Caller holds the RM and pump locks, a PCI reference and a live mirror.
/// Direct buffers and snapshots cover the whole request. Mirror scratch
/// covers one staging window, except for snapshot-only uploads. The adapter
/// holds these buffers independently from the timing and error fields.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_usb_stage_range(
    pci: *mut c_void,
    range: &StageRange,
    times: &mut [u64; 3],
    error: &mut i32,
    batch: &mut i32,
    host_failure: &mut bool,
) -> i32 {
    let previous = previous_error(*error, *batch);
    if previous != 0 {
        return previous;
    }
    if range.buffer.is_null() && (range.direct || !range.upload || range.snapshot.is_null()) {
        return EINVAL;
    }
    if range.validate() != 0 {
        return EINVAL;
    }
    let mut done = 0;
    if range.upload {
        let src = if !range.snapshot.is_null() {
            range.snapshot.cast_const()
        } else if range.direct {
            range.buffer.cast_const()
        } else {
            core::ptr::null()
        };
        // The entire range was checked above. Stage each batch before
        // publication so a missing host page never strands a GPU acquire.
        let result = unsafe {
            Port::pipeline(
                range.gpu,
                range.phys + range.rel,
                range.bytes,
                src,
                times,
                range.postlude,
                |at, dst, n| {
                    let rc = nv_rs_dock_host_transfer(
                        range.token,
                        range.page * 4096 + range.rel + at,
                        dst,
                        n,
                        false,
                        core::ptr::null_mut(),
                    );
                    *host_failure = rc != 0;
                    rc
                },
            )
        };
        match result {
            Ok(bytes) => done = bytes,
            Err(rc) if *host_failure => return rc,
            Err(rc) => return fail_transfer(rc, error, batch),
        }
    }
    range.chunks_from(done, |span| {
        let buffer = if range.direct {
            range.buffer.wrapping_add(span.offset)
        } else {
            range.buffer
        };
        let snapshot = if range.snapshot.is_null() {
            core::ptr::null_mut()
        } else {
            range.snapshot.wrapping_add(span.offset)
        };
        let src = if !range.upload {
            core::ptr::null()
        } else if !snapshot.is_null() {
            snapshot.cast_const()
        } else {
            buffer.cast_const()
        };
        let dst = if range.upload {
            core::ptr::null_mut()
        } else {
            buffer
        };
        // SAFETY: chunks preflights all offsets. Each buffer is held for
        // this request and the port is dropped before advancing.
        let mut io = unsafe {
            Port::new(
                pci,
                range.gpu,
                span.phys,
                span.bytes,
                src,
                dst,
                (range.bytes - span.offset as u64) / u64::from(Port::BYTES),
            )
        };
        range.transfer_span(
            &mut io,
            span.fallback,
            times,
            error,
            batch,
            host_failure,
            |to_host| {
                // SAFETY: the C adapter resolves and locks the allocation for
                // the entire span. A snapshot only participates in readback.
                unsafe {
                    nv_rs_dock_host_transfer(
                        range.token,
                        span.host,
                        buffer,
                        u64::from(span.bytes),
                        to_host,
                        snapshot,
                    )
                }
            },
        )
    })
}

impl StageRange {
    #[allow(clippy::too_many_arguments)]
    fn transfer_span(
        &self,
        io: &mut impl Transport,
        fallback: bool,
        times: &mut [u64; 3],
        error: &mut i32,
        batch: &mut i32,
        host_failure: &mut bool,
        copy: impl Fn(bool) -> i32,
    ) -> i32 {
        let mut copy_host = |to_host| {
            let rc = copy(to_host);
            *host_failure = rc != 0;
            rc
        };
        let start = io.now();
        if self.upload && !self.direct && self.snapshot.is_null() {
            let rc = copy_host(false);
            if rc != 0 {
                return rc;
            }
        }
        let before = if self.upload { io.now() } else { start };
        let mut split = 0;
        let mut rc = transfer(io, self.upload, fallback, &mut split, error, batch);
        let after = io.now();
        if rc == 0 && !self.direct && !self.upload {
            rc = copy_host(true);
        }
        let (host, usb, engine) = if self.upload {
            (
                before.wrapping_sub(start),
                split.wrapping_sub(before),
                after.wrapping_sub(split),
            )
        } else {
            (
                io.now().wrapping_sub(after),
                after.wrapping_sub(split),
                split.wrapping_sub(start),
            )
        };
        times[0] = times[0].wrapping_add(host);
        times[1] = times[1].wrapping_add(usb);
        times[2] = times[2].wrapping_add(engine);
        rc
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn private_upload_admission_matches_pipeline_geometry() {
        let geom = geometry();
        let start = 4 * geom.payload as u64;
        assert!(!nv_rs_usb_pipeline_candidate(start - 1));
        assert!(nv_rs_usb_pipeline_candidate(start));
        assert_eq!(geom.pipeline_chunks(start, true), 4);
        assert_eq!(geom.pipeline_chunks(u64::MAX, true), PIPE_MAX);
        // [O] Recorded upload spans with short tails at ten slots per half.
        for (bytes, count) in [(655360, 5), (688128, 5), (950272, 6)] {
            assert!(nv_rs_usb_pipeline_candidate(bytes));
            assert_eq!(geom.pipeline_chunks(bytes, true), count);
            assert_eq!(geom.pipeline_chunks(bytes, false), count - 1);
        }
    }

    #[derive(Default)]
    struct Probe {
        usb: i32,
        ce: i32,
        finish: i32,
        calls: Vec<&'static str>,
    }
    impl Transport for Probe {
        fn now(&self) -> u64 {
            self.calls.len() as u64
        }
        fn write(&mut self) -> i32 {
            self.calls.push("write");
            self.usb
        }
        fn arm(&mut self) -> i32 {
            self.calls.push("arm");
            self.usb
        }
        fn copy(&mut self, upload: bool) -> i32 {
            self.calls.push(if upload { "upload" } else { "read" });
            self.ce
        }
        fn finish(&mut self, receive: bool) -> i32 {
            self.calls.push(if receive { "receive" } else { "cancel" });
            self.finish
        }
    }
    #[test]
    fn only_first_upload_with_no_channel_can_fall_back() {
        for (upload, fallback, expected) in [
            (true, true, EAGAIN),
            (true, false, ENXIO),
            (false, true, ENXIO),
        ] {
            let mut probe = Probe {
                ce: 1,
                ..Default::default()
            };
            let (mut split, mut error, mut batch) = (0, 0, 0);
            assert_eq!(
                transfer(&mut probe, upload, fallback, &mut split, &mut error, &mut batch),
                expected
            );
            assert_eq!((error, batch), (0, 0));
            if upload {
                assert_eq!(probe.calls, ["write", "upload"]);
                assert_eq!(split, 1);
            } else {
                assert_eq!(probe.calls, ["arm", "read", "cancel"]);
                assert_eq!(split, 2);
            }
        }
    }
    #[test]
    fn failed_launch_cancels_once_and_cannot_replay() {
        let mut probe = Probe {
            ce: -1,
            ..Default::default()
        };
        let (mut split, mut error, mut batch) = (0, 0, 0);
        assert_eq!(
            transfer(&mut probe, false, false, &mut split, &mut error, &mut batch),
            EIO
        );
        assert_eq!((error, batch), (EIO, EIO));
        batch = 0;
        probe.ce = 0;
        assert_eq!(
            transfer(&mut probe, true, true, &mut split, &mut error, &mut batch),
            EIO
        );
        assert_eq!(probe.calls, ["arm", "read", "cancel"]);
        let mut fresh = 0;
        assert_eq!(
            transfer(&mut probe, true, true, &mut split, &mut fresh, &mut batch),
            0
        );
        assert_eq!(probe.calls, ["arm", "read", "cancel", "write", "upload"]);
    }
    #[test]
    fn usb_status_cannot_impersonate_a_missing_channel() {
        for (upload, rc, expected) in [
            (true, 1, EIO),
            (false, 1, EIO),
            (true, EAGAIN, EIO),
            (false, ENODEV, ENODEV),
        ] {
            let mut probe = Probe {
                usb: rc,
                ..Default::default()
            };
            let (mut split, mut error, mut batch) = (0, 0, 0);
            assert_eq!(
                transfer(&mut probe, upload, true, &mut split, &mut error, &mut batch),
                expected
            );
            assert_eq!((error, batch, split), (expected, expected, 1));
            assert_eq!(probe.calls.len(), 1);
        }
    }
    #[test]
    fn finish_detects_removal_even_during_cancellation() {
        for (ce, finish, expected) in [
            (0, 0, 0),
            (0, 1, EIO),
            (0, ESHUTDOWN, ENODEV),
            (1, ENODEV, ENODEV),
            (1, EIO, EIO),
        ] {
            let mut probe = Probe {
                ce,
                finish,
                ..Default::default()
            };
            let (mut split, mut error, mut batch) = (0, 0, 0);
            assert_eq!(
                transfer(&mut probe, false, false, &mut split, &mut error, &mut batch),
                expected
            );
            assert_eq!((error, batch, split), (expected, expected, 2));
            assert_eq!(
                probe.calls,
                ["arm", "read", if ce == 0 { "receive" } else { "cancel" }]
            );
        }
    }

    fn sample_range() -> StageRange {
        StageRange {
            phys: 0x10000,
            page: 2,
            token: 1,
            rel: 8,
            bytes: u64::from(Port::BYTES) * 2 + 4,
            buffer: core::ptr::null_mut(),
            snapshot: core::ptr::null_mut(),
            gpu: 1,
            upload: true,
            direct: false,
            fallback: true,
            postlude: core::ptr::null_mut(),
        }
    }

    #[test]
    fn staged_host_failure_does_not_poison_transport() {
        for upload in [false, true] {
            for host in [false, true] {
                let mut range = sample_range();
                range.upload = upload;
                let mut probe = Probe {
                    usb: if host { 0 } else { EIO },
                    ..Default::default()
                };
                let (mut error, mut batch, mut failed) = (0, 0, false);
                let rc = range.transfer_span(
                    &mut probe,
                    false,
                    &mut [0; 3],
                    &mut error,
                    &mut batch,
                    &mut failed,
                    |write| {
                        assert_ne!(upload, write);
                        if host {
                            EIO
                        } else {
                            assert!(upload);
                            0
                        }
                    },
                );
                assert_eq!((rc, failed), (EIO, host));
                assert_eq!((error, batch), if host { (0, 0) } else { (EIO, EIO) });
                if host && upload {
                    assert!(probe.calls.is_empty());
                }
                if host && !upload {
                    assert_eq!(probe.calls, ["arm", "read", "receive"]);
                }
            }
        }
    }

    #[test]
    fn preflight_rejects_host_and_gpu_wrap_before_io() {
        for range in [
            StageRange {
                page: 1 << 52,
                ..sample_range()
            },
            StageRange {
                page: u64::MAX >> 12,
                ..sample_range()
            },
            StageRange {
                phys: u64::MAX - 4096,
                ..sample_range()
            },
            StageRange {
                rel: u64::MAX - 3,
                ..sample_range()
            },
        ] {
            assert_eq!(
                range.chunks(|_| panic!("invalid span reached transport")),
                EINVAL
            );
        }
    }

    #[test]
    fn short_tail_has_exact_offsets_and_no_fallback() {
        let mut range = sample_range();
        for (upload, direct) in [(true, false), (false, false), (true, true), (false, true)] {
            range.upload = upload;
            range.direct = direct;
            let mut visits = 0;
            assert_eq!(
                range.chunks(|span| {
                    let offset = visits * u64::from(Port::BYTES);
                    assert_eq!(span.offset as u64, offset);
                    assert_eq!(span.host, 8200 + offset);
                    assert_eq!(span.phys, 0x10008 + offset);
                    assert_eq!(span.bytes, if visits < 2 { Port::BYTES } else { 4 });
                    assert_eq!(span.fallback, upload && !direct && visits == 0);
                    visits += 1;
                    0
                }),
                0
            );
            assert_eq!(visits, 3);
        }
    }

    #[test]
    fn no_replay_or_tail_after_second_chunk_failure() {
        let mut visits = 0;
        assert_eq!(
            sample_range().chunks(|_| {
                visits += 1;
                if visits == 2 {
                    EAGAIN
                } else {
                    0
                }
            }),
            EIO
        );
        assert_eq!(visits, 2);
    }
}
