//! USB mirror dependencies for the existing Ampere pushbuffer path.
//! Method numbers follow clc56f.h, clc6b5.h and clc6c0.h. The decoder
//! persists per channel. Only the adapter touches mappings or device I/O.
use core::ffi::CStr;

pub(super) const READ: i32 = 1;
pub(super) const WRITE: i32 = 2;
pub(super) const RELEASE_BIT: i32 = 4;
pub(super) const ACQUIRE_BIT: i32 = 8;
const RELEASE: i32 = READ | WRITE | RELEASE_BIT;
const ACQUIRE: i32 = READ | ACQUIRE_BIT;
const UNSUPPORTED: i32 = -95;
const OVERFLOW: i32 = -75;
const CE_LAUNCH: u32 = 0x300;

#[repr(C)]
#[derive(Default, Copy, Clone)]
pub struct Decoder {
    cls: [u32; 8],
    pub(super) host_sem: u64,
    pub(super) host_payload: u64,
    ce_sem: u64,
    ce_in: u64,
    ce_out: u64,
    ce_pitch_in: u32,
    ce_pitch_out: u32,
    ce_len: u32,
    ce_count: u32,
    ce_remap: u32,
    cs_sem: u64,
    i2m_out: u64,
    i2m_len: u32,
    i2m_count: u32,
    i2m_pitch: u32,
    i2m_traced: u32,
    i2m_pending: bool,
    inline_args: bool,
    arg_start: u64,
    arg_low: u32,
    mme_n: u32,
    mme_p: [u32; 2],
    ce_payload: u32,
    cs_payload: u32,
}

pub(super) trait Sink {
    // Previews and offline decoders never defer a dependency.
    fn copy_projection(&self, _va: u64, _bytes: u64) -> Option<bool> {
        None
    }
    fn isolated_source(&self, va: u64, bytes: u64) -> bool {
        self.copy_projection(va, bytes) == Some(true)
    }
    fn range(&mut self, va: u64, bytes: u64, dir: i32, what: &'static CStr);
    fn expect(&mut self, value: u64, len: u8, op: Option<u32>);
    fn pins(&mut self, va: u64);
    fn table(&mut self, base: u64, len: u32, va: u64);
    fn trace(&mut self, index: u32, base: u64, word: u32);
    fn read_qmd(&mut self, va: u64, words: &mut [u32; 64]) -> Result<bool, i32>;
}

pub(super) fn pair(lo: u32, hi: u32) -> u64 {
    u64::from(lo) | (u64::from(hi) << 32)
}
pub(super) fn argument_start(dst: u64, len: u32) -> u64 {
    if len == 0x160 {
        dst.wrapping_add(0x160)
    } else {
        0
    }
}
fn set_high(dst: &mut u64, hi: u32) {
    *dst = pair(*dst as u32, hi);
}
fn set_low(dst: &mut u64, lo: u32) {
    *dst = pair(lo, (*dst >> 32) as u32);
}
fn descriptor_error(rc: i32, lookup: impl FnOnce() -> i32) -> i32 {
    if rc != -2 {
        return rc;
    }
    match lookup() {
        -2 => 0,
        0 => -116,
        error => error,
    }
}

fn pitch_offset(count: u32, pitch: u32) -> u64 {
    u64::from(count.saturating_sub(1)) * u64::from(pitch)
}

pub(super) enum HostField {
    Payload(bool),
    Execute(u32),
    Other,
}

// Submission and inspection use the same method state. Inspection never
// runs a method or mutates a live channel.
pub(super) fn host_field(address: &mut u64, payload: &mut u64, m: u32, v: u32) -> HostField {
    match m {
        0x5c => set_low(address, v & !3),
        0x60 => set_high(address, v & 0xff),
        0x64 => {
            set_low(payload, v);
            return HostField::Payload(false);
        }
        0x68 => {
            set_high(payload, v);
            return HostField::Payload(true);
        }
        0x6c => return HostField::Execute(v & 7),
        _ => {}
    }
    HostField::Other
}

// This state lives for a single publication. Only the USB mirror upload
// can be joined. The original packets, destinations and releases stay in order.
#[derive(Default)]
pub(super) struct CopyBatch {
    first: Option<CopyLaunch>,
    second: Option<CopyLaunch>,
    pub(super) final_entry: bool,
}

struct CopyLaunch {
    src: u64,
    dst: u64,
    bytes: u64,
    sem: u64,
    width: u32,
    payload: u32,
}

impl CopyLaunch {
    fn disjoint(&self, base: u64, bytes: u64) -> bool {
        use super::usb_dock_layout::dock_overlap;
        self.width == 16
            && self.sem != 0
            && !dock_overlap(base, bytes, self.sem, 16)
            && !dock_overlap(base, bytes, self.dst, self.bytes)
            && !dock_overlap(self.dst, self.bytes, self.sem, 16)
    }
    fn adjacent(&self, src: u64, bytes: u64) -> Option<(u64, u64)> {
        // Both lengths are single-line u32 values.
        (self.src.checked_add(self.bytes) == Some(src) || src.checked_add(bytes) == Some(self.src))
            .then_some((self.src.min(src), self.bytes + bytes))
    }
    fn overlaps(&self, va: u64, bytes: u64) -> bool {
        use super::usb_dock_layout::dock_overlap;
        // An existing waiter can widen a semaphore to 16 bytes.
        dock_overlap(self.src, self.bytes, va, bytes)
            || dock_overlap(self.dst, self.bytes, va, bytes)
            || (self.width != 0 && dock_overlap(self.sem, 16, va, bytes))
    }

    fn finish_copy(&self, s: &mut impl Sink) {
        s.range(self.dst, self.bytes, WRITE, c"copy destination");
        copy_release(s, self.payload, self.sem, self.width);
    }
}

fn copy_release(s: &mut impl Sink, payload: u32, va: u64, width: u32) {
    s.expect(u64::from(payload), 4, None);
    if width != 0 {
        s.range(va, width.into(), RELEASE, c"copy semaphore");
    }
}

fn copy_source(s: &mut impl Sink, va: u64, bytes: u64) {
    s.range(va, bytes, READ, c"copy source");
}

impl CopyBatch {
    // Only the final decoded copy or pair, with a single disjoint release
    // address, can carry a publication. Keep the two original releases.
    pub(super) fn final_source(&self) -> Option<(u64, u64)> {
        if !self.final_entry {
            return None;
        }
        let first = self.first.as_ref()?;
        let (base, bytes) = self.span(first);
        if !first.disjoint(base, bytes)
            || self.second.as_ref().is_some_and(|next| {
                !next.disjoint(base, bytes)
                    || first.sem != next.sem
                    || first.payload == next.payload
                    || super::usb_dock_layout::dock_overlap(
                        first.dst,
                        first.bytes,
                        next.dst,
                        next.bytes,
                    )
            })
        {
            return None;
        }
        Some((base, bytes))
    }
    fn span(&self, first: &CopyLaunch) -> (u64, u64) {
        self.second
            .as_ref()
            .map_or((first.src, first.bytes), |second| {
                (first.src.min(second.src), first.bytes + second.bytes)
            })
    }
    // Let the pump inspect pending writes before taking the mutable sink.
    // Recheck the actual decoded launch and projection in dispatch_copy.
    pub(super) fn split_before_launch(
        &self,
        dec: &Decoder,
        method: u32,
        value: u32,
        blocked: impl FnOnce(u64, u64, Option<(u64, u32)>) -> bool,
    ) -> bool {
        let Some(first) = &self.first else {
            return false;
        };
        method == CE_LAUNCH
            && value & 3 != 0
            && first
                .adjacent(dec.ce_in, dec.ce_len.into())
                .is_some_and(|(base, bytes)| {
                    blocked(
                        base,
                        bytes,
                        (first.width != 0).then_some((first.sem, first.width)),
                    )
                })
    }
    pub(super) fn overlaps_entry(&self, va: u64, bytes: u64) -> bool {
        self.second.is_some() || self.first.as_ref().is_some_and(|p| p.overlaps(va, bytes))
    }

    pub(super) fn drain_copy(&mut self, s: &mut impl Sink) {
        if let Some(first) = self.first.take() {
            let (base, bytes) = self.span(&first);
            copy_source(s, base, bytes);
            first.finish_copy(s);
            if let Some(second) = self.second.take() {
                second.finish_copy(s);
            }
        }
    }

    fn dispatch_copy(&mut self, s: &mut impl Sink, next: CopyLaunch) {
        if let Some(first) = &self.first {
            if self.second.is_none()
                && let Some((base, bytes)) = first.adjacent(next.src, next.bytes)
                && !first.overlaps(next.src, next.bytes)
                && s.isolated_source(base, bytes)
            {
                self.second = Some(next);
                if !self.final_entry {
                    self.drain_copy(s);
                }
                return;
            }
            self.drain_copy(s);
        }
        self.first = Some(next);
    }
}

impl Decoder {
    pub(super) fn decode_method(
        &mut self,
        s: &mut impl Sink,
        sub: u32,
        m: u32,
        v: u32,
        sync_pins: bool,
    ) -> Result<(), i32> {
        let mut batch = CopyBatch::default();
        self.decode_for_upload(s, sub, m, v, sync_pins, &mut batch)?;
        batch.drain_copy(s);
        Ok(())
    }

    pub(super) fn decode_for_upload(
        &mut self,
        s: &mut impl Sink,
        sub: u32,
        m: u32,
        v: u32,
        sync_pins: bool,
        batch: &mut CopyBatch,
    ) -> Result<(), i32> {
        let Some(class) = self.cls.get_mut(sub as usize) else {
            return Err(-22);
        };
        if m < 0x100 {
            batch.drain_copy(s);
            if m == 0 {
                *class = v & 0xffff;
                return Ok(());
            }
            if let HostField::Execute(op) =
                host_field(&mut self.host_sem, &mut self.host_payload, m, v)
            {
                let wide = v & (1 << 24) != 0;
                let len = if wide { 8 } else { 4 };
                let want = if wide {
                    self.host_payload
                } else {
                    u64::from(self.host_payload as u32)
                };
                // A reduction has no known result before execution.
                s.expect(want, if op == 6 { 0 } else { len }, Some(op));
                let size = if v & (1 << 25) != 0 {
                    16
                } else {
                    u64::from(len)
                };
                s.range(
                    self.host_sem,
                    size,
                    if matches!(op, 1 | 6) {
                        RELEASE
                    } else {
                        ACQUIRE
                    },
                    c"host semaphore",
                );
            }
            return Ok(());
        }
        let mut cls = *class & 0xff;
        if cls == 0 {
            cls = if (0x240..=0x41c).contains(&m) || m == 0x708 {
                0xb5
            } else {
                0xc0
            };
        }
        if cls != 0xb5 {
            batch.drain_copy(s);
        }
        match cls {
            0xb5 => self.copy_method(s, m, v, batch),
            0xc0 => self.compute_method(s, m, v, sync_pins),
            _ => Ok(()),
        }
    }

    fn copy_method(
        &mut self,
        s: &mut impl Sink,
        m: u32,
        v: u32,
        batch: &mut CopyBatch,
    ) -> Result<(), i32> {
        match m {
            0x240 => set_high(&mut self.ce_sem, v & 0x1ffff),
            0x244 => set_low(&mut self.ce_sem, v),
            0x248 => self.ce_payload = v,
            0x400 => set_high(&mut self.ce_in, v & 0x1ffff),
            0x404 => set_low(&mut self.ce_in, v),
            0x408 => set_high(&mut self.ce_out, v & 0x1ffff),
            0x40c => set_low(&mut self.ce_out, v),
            0x410 => self.ce_pitch_in = v,
            0x414 => self.ce_pitch_out = v,
            0x418 => self.ce_len = v,
            0x41c => self.ce_count = v,
            0x708 => self.ce_remap = v,
            CE_LAUNCH => {
                let width = match (v >> 3) & 3 {
                    0 => 0,
                    2 => 16,
                    _ => 4,
                };
                if v & 3 != 0 {
                    if v & 0x180 != 0x180 || v & 0x3000 != 0 {
                        return Err(UNSUPPORTED);
                    }
                    let lines = if v & (1 << 9) != 0 { self.ce_count } else { 1 };
                    let remap = v & (1 << 10) != 0;
                    let len = u64::from(self.ce_len);
                    let dst = if remap {
                        len * u64::from(1 + ((self.ce_remap >> 16) & 3))
                            * u64::from(1 + ((self.ce_remap >> 24) & 3))
                    } else {
                        len
                    };
                    let bytes = pitch_offset(lines, self.ce_pitch_out)
                        .checked_add(dst)
                        .ok_or(OVERFLOW)?;
                    let launch = CopyLaunch {
                        src: self.ce_in,
                        dst: self.ce_out,
                        bytes,
                        sem: self.ce_sem,
                        width,
                        payload: self.ce_payload,
                    };
                    if !remap
                        && lines == 1
                        && len != 0
                        && self.ce_in != 0
                        && (self.ce_in | len) & 3 == 0
                        && s.copy_projection(self.ce_in, len) == Some(true)
                        && s.copy_projection(self.ce_out, len) == Some(false)
                    {
                        batch.dispatch_copy(s, launch);
                    } else {
                        batch.drain_copy(s);
                        if !remap {
                            copy_source(s, self.ce_in, pitch_offset(lines, self.ce_pitch_in) + len);
                        }
                        launch.finish_copy(s);
                    }
                } else if let Some(first) = batch
                    .second
                    .as_mut()
                    .or(batch.first.as_mut())
                    .filter(|first| first.width == 0 && width != 0)
                {
                    // A standalone CE release follows a copy without a
                    // semaphore. Keep its exact expectation with that copy.
                    s.expect(u64::from(first.payload), 4, None);
                    first.sem = self.ce_sem;
                    first.width = width;
                    first.payload = self.ce_payload;
                } else {
                    batch.drain_copy(s);
                    copy_release(s, self.ce_payload, self.ce_sem, width);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn inline_bytes(&self) -> u64 {
        pitch_offset(self.i2m_count, self.i2m_pitch) + u64::from(self.i2m_len)
    }

    fn compute_method(
        &mut self,
        s: &mut impl Sink,
        m: u32,
        v: u32,
        sync_pins: bool,
    ) -> Result<(), i32> {
        match m {
            0x180 => self.i2m_len = v,
            0x184 => self.i2m_count = v,
            0x188 => set_high(&mut self.i2m_out, v & 0x1ffff),
            0x18c => set_low(&mut self.i2m_out, v),
            0x190 => self.i2m_pitch = v,
            0x1b0 => {
                // GA102 libcuda puts arguments immediately after a 0x160-byte header.
                let linear = v & 1 != 0;
                self.inline_args = linear && self.arg_start != 0 && self.i2m_out == self.arg_start;
                self.arg_start = if linear {
                    argument_start(self.i2m_out, self.i2m_len)
                } else {
                    0
                };
                if self.arg_start != 0 && sync_pins {
                    s.pins(0);
                }
                self.i2m_traced = 0;
                self.i2m_pending = linear;
                if !linear {
                    return Err(UNSUPPORTED);
                }
                s.range(
                    self.i2m_out,
                    self.inline_bytes(),
                    WRITE,
                    c"inline-to-memory destination",
                );
            }
            0x1b4 => {
                let i = self.i2m_traced;
                if i < 8 {
                    s.trace(i, self.i2m_out, v);
                }
                if (self.inline_args || self.arg_start == 0) && i < self.i2m_len / 4 {
                    if i & 1 == 0 {
                        self.arg_low = v;
                    } else {
                        let va = pair(self.arg_low, v);
                        if !self.inline_args {
                            s.table(self.i2m_out, self.i2m_len, va);
                        } else if va != 0 && va != u64::MAX {
                            s.pins(va);
                        }
                    }
                }
                self.i2m_traced = i.wrapping_add(1);
                self.i2m_pending = false;
            }
            0x2b4 => qmd_ranges(s, u64::from(v) << 8)?,
            0x3800..=0x3fff => {
                // The first two macro parameters give the source address (high, low).
                if m & 4 == 0 {
                    self.mme_n = 0;
                }
                if let Some(slot) = self.mme_p.get_mut(self.mme_n as usize) {
                    *slot = v;
                }
                self.mme_n = self.mme_n.wrapping_add(1);
                if self.mme_n == 2 && self.i2m_pending {
                    self.i2m_pending = false;
                    s.range(
                        pair(self.mme_p[1], self.mme_p[0] & 0x1ffff),
                        self.inline_bytes(),
                        READ,
                        c"inline data source",
                    );
                }
            }
            0x1b00 => set_high(&mut self.cs_sem, v & 0x1ffff),
            0x1b04 => set_low(&mut self.cs_sem, v),
            0x1b08 => self.cs_payload = v,
            0x1b0c => {
                let op = v & 3;
                s.expect(
                    u64::from(self.cs_payload),
                    if op == 0 { 4 } else { 0 },
                    Some(0xc0 | op),
                );
                let dir = match op {
                    0 | 2 => RELEASE,
                    1 => ACQUIRE,
                    _ => READ,
                };
                s.range(
                    self.cs_sem,
                    if v & (1 << 28) != 0 { 4 } else { 16 },
                    dir,
                    c"compute semaphore",
                );
            }
            _ => {}
        }
        Ok(())
    }
}

// QMD V03_00 (clc6c0qmd.h). Buffer enable bits start at bit 640.
// Two releases precede the eight constant buffer addresses in the descriptor.
#[inline(never)]
fn qmd_ranges(s: &mut impl Sink, va: u64) -> Result<(), i32> {
    let mut storage = core::mem::MaybeUninit::<[u32; 64]>::uninit();
    // SAFETY: initialize every word in place before lending it to the
    // reader. An array literal here generates a kernel memset on x86.
    let q = unsafe {
        super::usb_dock_transport::repeat_word(storage.as_mut_ptr().cast(), 64, 0);
        storage.assume_init_mut()
    };
    s.range(va, 256, READ, c"launch descriptor");
    if !s.read_qmd(va, q)? {
        return Ok(());
    }
    for i in 0..8 {
        if q[20] >> i & 1 != 0 {
            let hi = q[33 + 2 * i];
            s.range(
                pair(q[32 + 2 * i], hi & 0x1ffff),
                u64::from(hi >> 19) << 4,
                READ,
                c"constant buffer",
            );
        }
    }
    for i in [24, 28] {
        let w = q[i + 1];
        let wide = w & (1 << 29) != 0;
        s.expect(
            pair(q[i + 2], if wide { q[i + 3] } else { 0 }),
            if wide { 8 } else { 4 },
            None,
        );
        if w & (1 << 23) != 0 {
            let size = match w >> 30 {
                1 => 4,
                2 => 8,
                _ => 16,
            };
            s.range(pair(q[i], w & 0xff), size, RELEASE, c"launch release");
        }
    }
    Ok(())
}

// The queue and mappings remain locked by the pump. The adapter passes the
// three disjoint expectation fields separately to avoid borrowing a whole
// queue while a callback consults it. No method retains a pointer.
#[cfg(not(test))]
pub(super) mod adapter {
    use super::Sink;
    use core::ffi::{c_char, c_void, CStr};

    #[repr(C)]
    pub struct Port {
        state: *mut c_void,
        pub(crate) pci: *mut c_void,
        pub(crate) owner: *mut c_void,
        want: *mut u64,
        len: *mut u8,
        op: *mut u32,
        error: *mut i32,
        pub(crate) pending: *mut c_void,
    }

    unsafe extern "C" {
        fn nv_rs_dock_range(
            state: *mut c_void,
            pci: *mut c_void,
            va: u64,
            bytes: u64,
            dir: i32,
            what: *const c_char,
            pending: *mut c_void,
        );
        fn nv_rs_dock_launch_pins(state: *mut c_void, pci: *mut c_void, va: u64);
        fn nv_rs_dock_table_pointer(owner: *mut c_void, base: u64, bytes: u32, target: u64);
        fn nv_rs_dock_trace_inline(state: *mut c_void, i: u32, base: u64, v: u32);
    }
    impl Port {
        pub(crate) fn peek(&self, va: u64, words: &mut [u32], gpu: bool) -> i32 {
            unsafe {
                super::super::usb_dock_completion::linux::nv_rs_dock_peek(
                    self.owner,
                    self.pci,
                    va,
                    core::mem::size_of_val(words) as u32,
                    words.as_mut_ptr(),
                    gpu,
                )
            }
        }
        fn mirror_status(&self, va: u64, bytes: u64) -> i32 {
            // SAFETY: the pump holds the owner. The lookup takes its mirror
            // lock and does not change the active pushbuffer projection.
            unsafe {
                super::super::usb_dock_completion::linux::nv_rs_dock_mirror_lookup(
                    self.owner,
                    va,
                    bytes,
                    core::ptr::null_mut(),
                )
            }
        }
    }
    impl Sink for Port {
        fn isolated_source(&self, va: u64, bytes: u64) -> bool {
            // SAFETY: this port only exists during the locked pump pass.
            unsafe { super::super::usb_dock_mirror::isolated_source(self.owner.cast(), va, bytes) }
        }
        fn copy_projection(&self, va: u64, bytes: u64) -> Option<bool> {
            match self.mirror_status(va, bytes) {
                0 => Some(true),
                -2 => Some(false),
                _ => None,
            }
        }
        fn range(&mut self, va: u64, bytes: u64, dir: i32, what: &'static CStr) {
            // SAFETY: the name is static and the caller holds the queue lock.
            unsafe {
                nv_rs_dock_range(
                    self.state,
                    self.pci,
                    va,
                    bytes,
                    dir,
                    what.as_ptr(),
                    self.pending,
                )
            }
        }
        fn expect(&mut self, value: u64, len: u8, op: Option<u32>) {
            // SAFETY: these queue fields are live and serialized by the pump.
            unsafe {
                self.want.write(value);
                self.len.write(len);
                if let Some(op) = op {
                    self.op.write(op);
                }
            }
        }
        fn pins(&mut self, va: u64) {
            // SAFETY: the queue and device remain live until dispatch returns.
            unsafe { nv_rs_dock_launch_pins(self.state, self.pci, va) }
        }
        fn table(&mut self, base: u64, len: u32, va: u64) {
            // SAFETY: the queue holds a client reference throughout dispatch.
            unsafe { nv_rs_dock_table_pointer(self.owner, base, len, va) }
        }
        fn trace(&mut self, i: u32, base: u64, v: u32) {
            // SAFETY: the callback only reads the current channel number.
            unsafe { nv_rs_dock_trace_inline(self.state, i, base, v) }
        }
        fn read_qmd(&mut self, va: u64, words: &mut [u32; 64]) -> Result<bool, i32> {
            // The caller holds the queue lock. Only a wholly device-only
            // descriptor may be skipped. A lost host projection is stale.
            if unsafe { self.error.read() } != 0 {
                return Ok(false);
            }
            let rc = self.peek(va, words, false);
            if rc == 0 {
                return Ok(true);
            }
            let status = super::descriptor_error(rc, || self.mirror_status(va, 1));
            if status == 0 {
                Ok(false)
            } else {
                Err(status)
            }
        }
    }
}

#[cfg(test)]
pub(super) mod tests {
    #[test]
    fn descriptor_lookup_distinguishes_device_only_from_failed_reads() {
        assert_eq!(super::descriptor_error(-2, || -2), 0);
        assert_eq!(super::descriptor_error(-2, || 0), -116);
        assert_eq!(super::descriptor_error(-2, || -34), -34);
        assert_eq!(super::descriptor_error(-5, || unreachable!()), -5);
    }

    use super::*;
    #[derive(Default)]
    pub(crate) struct Capture {
        pub(crate) ranges: Vec<(u64, u64, i32)>,
        pub(crate) mapping: Option<(u64, u64)>,
        want: (u64, u8, Option<u32>),
        pub(crate) pins: Vec<u64>,
        pub(crate) table: Vec<(u64, u32, u64)>,
        qmd: Option<[u32; 64]>,
        pub(crate) descriptor_fault: i32,
    }
    impl Sink for Capture {
        fn copy_projection(&self, va: u64, bytes: u64) -> Option<bool> {
            let (base, n) = self.mapping?;
            if !super::super::usb_dock_layout::dock_overlap(base, n, va, bytes) {
                Some(false)
            } else {
                (base <= va && va + bytes <= base + n).then_some(true)
            }
        }
        fn range(&mut self, va: u64, n: u64, dir: i32, _: &'static CStr) {
            self.ranges.push((va, n, dir));
        }
        fn expect(&mut self, value: u64, len: u8, op: Option<u32>) {
            self.want = (value, len, op);
        }
        fn pins(&mut self, va: u64) {
            self.pins.push(va);
        }
        fn table(&mut self, base: u64, len: u32, va: u64) {
            self.table.push((base, len, va));
        }
        fn trace(&mut self, _: u32, _: u64, _: u32) {}
        fn read_qmd(&mut self, _: u64, words: &mut [u32; 64]) -> Result<bool, i32> {
            if self.descriptor_fault != 0 {
                return Err(self.descriptor_fault);
            }
            if let Some(q) = self.qmd {
                *words = q;
                Ok(true)
            } else {
                Ok(false)
            }
        }
    }

    #[test]
    fn consecutive_compute_releases_from_stalled_queue() {
        use super::super::usb_dock_packet::{decode_packet, Action, Packet};

        // Complete entries on either side of GET. The inline write in the
        // first entry must not hide either compute semaphore release.
        let first = [
            0x20022062,
            0x7f,
            0x65c64100,
            0x20022060,
            8,
            1,
            0x2001206c,
            0x41,
            0x6002206d,
            u32::MAX,
            u32::MAX,
            0x200426c0,
            2,
            0x140fff0,
            0xeb,
            0,
        ];
        let second = [0x200125a6, 0x1000, 0x200426c0, 2, 0x140fff0, 0xec, 0];
        let mut dec = Decoder::default();
        for (words, payload) in [(&first[..], 0xeb), (&second[..], 0xec)] {
            let mut sink = Capture::default();
            let mut packet = Packet::default();
            for (i, &word) in words.iter().enumerate() {
                match decode_packet(&mut packet, word, (words.len() - i - 1) as u32) {
                    Action::Skip => continue,
                    Action::Dispatch | Action::Immediate => dec
                        .decode_method(&mut sink, packet.sub, packet.method, packet.value, true)
                        .unwrap(),
                    action => panic!("unexpected packet {action:?} at word {i}"),
                }
            }
            assert_eq!(sink.want, (payload, 4, Some(0xc0)));
            assert_eq!(sink.ranges.last(), Some(&(0x20140fff0, 16, RELEASE)));
        }
    }

    #[test]
    fn rejected_layouts_emit_no_ranges() {
        let mut d = Decoder::default();
        let mut s = Capture::default();
        for (m, v) in [(0x300, 1), (0x300, 0x1181), (0x1b0, 0)] {
            assert_eq!(d.decode_method(&mut s, 0, m, v, false), Err(UNSUPPORTED));
        }
        assert_eq!(d.decode_method(&mut s, 8, 0, 0, false), Err(-22));
        for m in [0x414, 0x418, 0x41c, 0x708] {
            d.decode_method(&mut s, 0, m, u32::MAX, false).unwrap();
        }
        assert_eq!(
            d.decode_method(&mut s, 0, 0x300, 0x781, false),
            Err(OVERFLOW)
        );
        assert!(s.ranges.is_empty());
    }

    #[test]
    fn copy_spans_precede_release() {
        let mut d = Decoder::default();
        let mut s = Capture::default();
        for (m, v) in [
            (0, 0xc6b5),
            (0x404, 4),
            (0x40c, 8),
            (0x410, 16),
            (0x414, 32),
            (0x418, 12),
            (0x41c, 3),
            (0x244, 128),
            (0x248, 7),
            (0x300, 0x391),
        ] {
            d.decode_method(&mut s, 3, m, v, false).unwrap();
        }
        assert_eq!(
            s.ranges,
            [(4, 44, READ), (8, 76, WRITE), (128, 16, RELEASE)]
        );
        assert_eq!(s.want, (7, 4, None));
        s.ranges.clear();
        d.decode_method(&mut s, 3, 0x708, 0x01030000, false)
            .unwrap();
        d.decode_method(&mut s, 3, 0x300, 0x581, false).unwrap();
        assert_eq!(s.ranges, [(8, 96, WRITE)]);
    }

    #[test]
    fn descriptor_dependencies_require_a_read() {
        let mut s = Capture::default();
        qmd_ranges(&mut s, 4096).unwrap();
        assert_eq!(s.ranges, [(4096, 256, READ)]);
        s.ranges.clear();
        let mut q = [0; 64];
        q[20] = 1 << 7;
        q[46] = 8;
        q[47] = 2 << 19;
        q[28] = 16;
        q[29] = (1 << 23) | (1 << 29) | (2 << 30);
        q[30] = 42;
        q[31] = 7;
        s.qmd = Some(q);
        qmd_ranges(&mut s, 4096).unwrap();
        assert_eq!(
            s.ranges,
            [(4096, 256, READ), (8, 32, READ), (16, 8, RELEASE)]
        );
        assert_eq!(s.want, ((7 << 32) + 42, 8, None));
    }

    #[test]
    fn inline_words_cancel_macro_source() {
        let mut d = Decoder::default();
        let mut s = Capture::default();
        for (m, v) in [
            (0, 0xc6c0),
            (0x18c, 4096),
            (0x180, 8),
            (0x1b0, 1),
            (0x1b4, 16),
            (0x1b4, 1),
            (0x3800, 2),
            (0x3804, 0),
            (0x1b0, 1),
            (0x3800, 3),
            (0x3804, 4),
        ] {
            d.decode_method(&mut s, 2, m, v, false).unwrap();
        }
        assert_eq!(s.table, [(4096, 8, (1 << 32) + 16)]);
        assert_eq!(
            s.ranges,
            [(4096, 8, WRITE), (4096, 8, WRITE), ((3 << 32) + 4, 8, READ)]
        );
    }
}
