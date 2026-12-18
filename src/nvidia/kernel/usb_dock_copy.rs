//! USB mirror transfer policy. The USB pump holds probe_lock and RM
//! throughout each request. Linux owns all buffers and device handles.
use super::{nv_rs_usb_valid_range, Mirror, NO_BAR};

const STAGE_MIN: u64 = 0x4000;
const AGAIN: i32 = -11;
const STALE: i32 = -116;

// A detached view of the Linux allocation under the allocation mutex.
// No Rust slice is ever formed over memory shared with a CPU mapping.
#[repr(C)]
struct Host {
    kernel: *mut u8,
    coherent: *mut u8,
    pages: *const *mut u8,
    count: u64,
    coherent_bytes: u64,
    shift: u32,
    external: bool,
    writable: bool,
}

impl Host {
    fn window(&self, off: u64, len: u64, write: bool) -> Result<(*mut u8, usize, usize), i32> {
        if self.external {
            return Err(STALE);
        }
        if write && !self.writable {
            return Err(-13);
        }
        let (base, size) = if self.coherent.is_null() {
            let page = 1u64.checked_shl(self.shift).ok_or(-34)?;
            (self.kernel, self.count.checked_mul(page).ok_or(-34)?)
        } else {
            (self.coherent, self.coherent_bytes)
        };
        let end = off
            .checked_add(len)
            .filter(|&end| end <= size && end <= isize::MAX as u64)
            .ok_or(-34)?;
        Ok((base, off as usize, end as usize))
    }
}

type HostCopy = unsafe extern "C" fn(*mut u8, *const u8, usize);

// SAFETY: Linux holds the allocation lock. Buffers cover len bytes and
// are disjoint from host storage. A null buffer requests validation only.
// Page handles remain valid until unmap, including the complete preflight.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_host_transfer(
    host: Option<&Host>,
    off: u64,
    buf: *mut u8,
    len: u64,
    write: bool,
    before: *mut u8,
    map: unsafe extern "C" fn(*mut u8) -> *mut u8,
    unmap: unsafe extern "C" fn(*mut u8),
    copy: HostCopy,
) -> i32 {
    let Some(h) = host else {
        return STALE;
    };
    let (base, start, end) = match h.window(off, len, write) {
        Ok(v) => v,
        Err(rc) => return rc,
    };
    if start == end {
        return 0;
    }
    if buf.is_null() {
        return if write && before.is_null() { 0 } else { -22 };
    }
    let mut replaced = 0;
    let mut span = |ptr: *mut u8, at: usize, n: usize| unsafe {
        let data = buf.add(at);
        if !write {
            copy(data, ptr, n)
        } else if before.is_null() {
            copy(ptr, data, n)
        } else {
            replaced += super::nv_rs_usb_dock_merge(ptr, before.add(at), data, n)
        }
    };
    if !base.is_null() {
        span(unsafe { base.add(start) }, 0, end - start);
        note_replaced(off, len, replaced);
        return 0;
    }
    let Some(page) = 1usize.checked_shl(h.shift) else {
        return -34;
    };
    let first = start / page;
    let last = (end - 1) / page;
    if h.pages.is_null() || last >= isize::MAX as usize / core::mem::size_of::<*mut u8>() {
        return -34;
    }
    // No earlier page may be modified if a later page is absent.
    let handle = |i: usize| unsafe { h.pages.add(i).read() };
    if (first..=last).any(|i| handle(i).is_null()) {
        return -34;
    }
    let mut pos = start;
    while pos < end {
        let within = pos % page;
        let n = (page - within).min(end - pos);
        unsafe {
            let addr = map(handle(pos / page));
            span(addr.add(within), pos - start, n);
            unmap(addr);
        }
        pos += n;
    }
    note_replaced(off, len, replaced);
    0
}

// Observation only: a copy to the host that replaced CPU stores means an
// image fell behind the GPU somewhere (or both sides wrote one byte).
static REPLACED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

fn note_replaced(off: u64, len: u64, replaced: usize) {
    if replaced == 0 {
        return;
    }
    let total = REPLACED.fetch_add(replaced as u64, core::sync::atomic::Ordering::Relaxed);
    #[cfg(not(test))]
    unsafe {
        linux::nv_rs_dock_note_replaced(off, len, replaced as u64, total + replaced as u64)
    };
    #[cfg(test)]
    let _ = (off, len, total);
}

fn valid_capacity(capacity: u64) -> bool {
    capacity >= 4 && capacity & 3 == 0
}

struct Span {
    start: u64,
    bytes: u64,
    leading: u64,
    requested: u64,
}

impl Span {
    fn new(va: u64, bytes: u64) -> Result<Self, i32> {
        if !nv_rs_usb_valid_range(va, bytes) {
            return Err(-22);
        }
        let start = va & !3;
        let end = (va + bytes).checked_add(3).ok_or(-22)? & !3;
        Ok(Self {
            start,
            bytes: end - start,
            leading: va - start,
            requested: bytes,
        })
    }

    fn pieces(&self, capacity: u64, mut visit: impl FnMut(u64, u64, u64, u64) -> i32) -> i32 {
        if !valid_capacity(capacity) {
            return -22;
        }
        let mut off = 0;
        while off < self.bytes {
            let len = (self.bytes - off).min(capacity);
            let skip = self.leading.saturating_sub(off);
            let take = len.min(self.leading + self.requested - off) - skip;
            let rc = visit(off, len, skip, take);
            if rc != 0 {
                return rc;
            }
            off += len;
        }
        0
    }
}

impl Mirror {
    fn relative(&self, va: u64, bytes: u64) -> Result<u64, i32> {
        let rel = va.checked_sub(self.va).ok_or(-34)?;
        if rel > self.len || bytes > self.len - rel {
            return Err(-34);
        }
        Ok(rel)
    }

    fn stage_plan(&self, pin: u64, upload: bool, snapshot: bool) -> Result<(bool, bool), i32> {
        if pin != 0 && pin != self.token {
            return Err(STALE);
        }
        // Pins require readback scratch even on the first upload.
        Ok((
            !upload || !snapshot || pin != 0,
            pin == 0 && self.wc_off != NO_BAR,
        ))
    }
}

// Two disjoint word buffers bound the debug scan regardless of mirror size.
// Log at most 64 examples but count every difference across all chunks.
fn compare_words(
    base: u64,
    bytes: u64,
    buf: &mut [u32],
    mut read: impl FnMut(u64, &mut [u32], bool) -> i32,
    mut report: impl FnMut(u64, u32, u32),
) -> Result<u64, (u64, u64, i32)> {
    let (gpu, host) = buf.split_at_mut(buf.len() / 2);
    if gpu.is_empty() || bytes & 3 != 0 || !nv_rs_usb_valid_range(base, bytes) {
        return Err((base, bytes, -22));
    }
    let mut diff = 0u64;
    let mut off = 0;
    while off < bytes {
        let n = ((bytes - off) / 4).min(gpu.len() as u64) as usize;
        let va = base + off;
        for (dst, device) in [(&mut gpu[..n], true), (&mut host[..n], false)] {
            let rc = read(va, dst, device);
            if rc != 0 {
                return Err((va, n as u64 * 4, rc));
            }
        }
        for (i, (&g, &h)) in gpu[..n].iter().zip(&host[..n]).enumerate() {
            if g != h {
                if diff < 64 {
                    report(va + i as u64 * 4, h, g);
                }
                diff += 1;
            }
        }
        off += n as u64 * 4;
    }
    Ok(diff)
}

// A pinned range that a launch may write stays live until its release.
// The CPU can still store elsewhere in it, and GPU work can read those
// bytes. Compare in private copies only: words where both views share
// alignment, bytes elsewhere.
fn word_views<'a>(a: &'a [u8], b: &'a [u8]) -> Option<(usize, &'a [u64], &'a [u64])> {
    // SAFETY: every bit pattern is a valid u64.
    let ((ap, aw, _), (bp, bw, _)) = unsafe { (a.align_to::<u64>(), b.align_to::<u64>()) };
    (a.len() == b.len() && ap.len() == bp.len() && aw.len() == bw.len()).then_some((
        ap.len(),
        aw,
        bw,
    ))
}

fn first_difference(a: &[u8], b: &[u8]) -> Option<usize> {
    let mut start = 0;
    if let Some((head, aw, bw)) = word_views(a, b) {
        if let Some(i) = (0..head).find(|&i| a[i] != b[i]) {
            return Some(i);
        }
        start = head
            + 8 * aw
                .iter()
                .zip(bw)
                .position(|(x, y)| x != y)
                .unwrap_or(aw.len());
    }
    (start..a.len().min(b.len())).find(|&i| a[i] != b[i])
}

fn last_difference(a: &[u8], b: &[u8]) -> Option<usize> {
    let mut end = a.len().min(b.len());
    if let Some((head, aw, bw)) = word_views(a, b) {
        let tail = head + 8 * aw.len();
        if let Some(i) = (tail..end).rev().find(|&i| a[i] != b[i]) {
            return Some(i);
        }
        end = match aw.iter().zip(bw).rposition(|(x, y)| x != y) {
            Some(w) => head + 8 * w + 8,
            None => head,
        };
    }
    (0..end).rev().find(|&i| a[i] != b[i])
}

/// The word-aligned span of a window that holds every byte the CPU
/// changed since host and GPU last agreed. None when nothing changed.
fn changed_span(host: &[u8], agreed: &[u8]) -> Option<(usize, usize)> {
    let first = first_difference(host, agreed)?;
    let last = last_difference(host, agreed)?;
    Some((first & !3, ((last + 4) & !3).min(host.len())))
}

/// Put the CPU changes over the GPU bytes of one span. Bytes the CPU did
/// not change keep the GPU value, including writes not yet copied back.
fn overlay_changes(host: &[u8], agreed: &[u8], gpu: &mut [u8]) {
    for i in 0..gpu.len().min(host.len()).min(agreed.len()) {
        if host[i] != agreed[i] {
            gpu[i] = host[i];
        }
    }
}

pub(crate) mod linux {
    #[cfg(not(test))]
    use super::super::super::usb_dock_completion::linux::{
        nv_rs_dock_free_buffer, nv_rs_dock_mirror_lookup,
    };
    use super::super::SHIFT;
    #[cfg(test)]
    use super::fixture::*;
    use super::*;
    use core::ffi::c_void;
    type Ptr = *mut c_void;
    #[cfg(not(test))]
    unsafe extern "C" {
        fn nv_rs_dock_diff_buffer(n: u32) -> *mut u32;
        fn nv_rs_dock_diff(va: u64, host: u32, gpu: u32);
        fn nv_rs_dock_diff_result(va: u64, n: u64, count: u64, rc: i32);
        pub(super) fn nv_rs_dock_note_replaced(off: u64, bytes: u64, count: u64, total: u64);
        fn nv_rs_dock_scratch(bytes: u32) -> *mut u8;
        fn nv_rs_dock_stage_buffer(pci: Ptr) -> *mut u8;
        fn nv_rs_dock_hold_upload(token: u64) -> Ptr;
        fn nv_rs_dock_put_upload(held: Ptr);
        fn nv_rs_dock_sram_enabled() -> bool;
        fn nv_rs_dock_held(pci: Ptr) -> Ptr;
        fn nv_rs_dock_flush(pci: Ptr) -> i32;
        fn nv_rs_dock_bar(pci: Ptr, rel: u64, buf: *mut u8, n: u64, write: bool, hold: bool)
            -> i32;
        pub(crate) fn nv_rs_dock_host_copy(
            token: u64,
            off: u64,
            buf: *mut u8,
            len: u64,
            to_host: bool,
        ) -> i32;
        fn nv_rs_dock_stage_range(
            pci: Ptr,
            m: &Mirror,
            rel: u64,
            bytes: u64,
            buf: *mut u8,
            snapshot: *mut u8,
            upload: bool,
            direct: bool,
            fallback: bool,
            host_failure: &mut bool,
            postlude: Ptr,
        ) -> i32;
    }

    // Only the entry points below construct a transfer. Its view is a
    // detached projection of a live mirror, valid until the pump unlocks.
    struct Transfer<'a> {
        pci: Ptr,
        m: &'a Mirror,
        upload: bool,
        postlude: Ptr,
    }

    fn lookup(owner: Ptr, va: u64, n: u64, out: &mut Mirror) -> Result<(), i32> {
        let rc = unsafe { nv_rs_dock_mirror_lookup(owner, va, n, core::ptr::from_mut(out).cast()) };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }

    #[cfg(not(test))]
    pub(crate) fn sample_offset(owner: Ptr, va: u64) -> Option<u64> {
        let mut m = Mirror::default();
        lookup(owner, va, 16, &mut m).ok()?;
        if m.wc_off == NO_BAR {
            return None;
        }
        m.wc_off
            .checked_add(va.checked_sub(m.va)?)
            .filter(|off| off & 15 == 0)
    }

    // The pump pins the mapping until publication. Keep the allocation
    // independently alive as well. Never retain a scratch pointer or pages
    // borrowed from the registry. Only an exact, admitted gap can arm it.
    #[cfg(not(test))]
    pub(crate) struct OwnedUpload {
        allocation: Ptr,
        mirror: Mirror,
        va: u64,
        bytes: u64,
        pub(crate) armed: bool,
    }

    #[cfg(not(test))]
    impl Drop for OwnedUpload {
        fn drop(&mut self) {
            // SAFETY: retain acquired exactly one reference.
            unsafe { nv_rs_dock_put_upload(self.allocation) };
        }
    }

    #[cfg(not(test))]
    impl OwnedUpload {
        pub(crate) fn retain(owner: Ptr, va: u64, bytes: u64) -> Option<Self> {
            if !super::super::super::usb_dock_stage::nv_rs_usb_pipeline_candidate(bytes)
                || !unsafe { nv_rs_dock_sram_enabled() }
            {
                return None;
            }
            let mut mirror = Mirror::default();
            lookup(owner, va, bytes, &mut mirror).ok()?;
            let allocation = unsafe { nv_rs_dock_hold_upload(mirror.token) };
            if allocation.is_null() {
                return None;
            }
            Some(Self {
                allocation,
                mirror,
                va,
                bytes,
                armed: false,
            })
        }

        pub(crate) fn arm(&mut self, va: u64, n: u32) -> bool {
            if self.armed || self.va != va || self.bytes != u64::from(n) {
                return false;
            }
            self.armed = true;
            true
        }

        pub(crate) fn drain(
            &mut self,
            owner: Ptr,
            pci: Ptr,
            postlude: Ptr,
            host: &mut bool,
        ) -> i32 {
            if !core::mem::take(&mut self.armed) {
                return 0;
            }
            if !postlude.is_null() {
                let t = Transfer {
                    pci,
                    m: &self.mirror,
                    upload: true,
                    postlude,
                };
                let rc = t.staged(
                    self.va - self.mirror.va,
                    self.bytes,
                    core::ptr::null_mut(),
                    0,
                    host,
                );
                // AGAIN is reserved for no-channel before any GPU work.
                if rc != AGAIN || *host {
                    return rc;
                }
            }
            unsafe {
                super::super::super::usb_dock_completion::linux::nv_rs_dock_sync_data(
                    owner, pci, self.va, self.bytes, true, host,
                )
            }
        }
    }

    #[cfg(not(test))]
    pub(crate) fn check_destination(owner: Ptr, va: u64, bytes: u64) -> i32 {
        let mut m = Mirror::default();
        if let Err(rc) = lookup(owner, va, bytes, &mut m) {
            return rc;
        }
        // The detached projection and its start page describe the same
        // live fragment. A null buffer checks access without copying.
        let t = Transfer {
            pci: core::ptr::null_mut(),
            m: &m,
            upload: false,
            postlude: core::ptr::null_mut(),
        };
        t.host(va - m.va, core::ptr::null_mut(), bytes, true)
    }

    impl Transfer<'_> {
        fn host(&self, rel: u64, buf: *mut u8, bytes: u64, write: bool) -> i32 {
            // Mirror admission checked the entire host page extent.
            unsafe {
                nv_rs_dock_host_copy(
                    self.m.token,
                    (self.m.start_page << SHIFT) + rel,
                    buf,
                    bytes,
                    write,
                )
            }
        }

        #[allow(clippy::too_many_arguments)]
        fn stage(
            &self,
            rel: u64,
            bytes: u64,
            buf: *mut u8,
            snapshot: *mut u8,
            direct: bool,
            fallback: bool,
            host_failure: &mut bool,
        ) -> i32 {
            let mut issue = |postlude: Ptr| unsafe {
                nv_rs_dock_stage_range(
                    self.pci,
                    self.m,
                    rel,
                    bytes,
                    buf,
                    snapshot,
                    self.upload,
                    direct,
                    fallback,
                    host_failure,
                    postlude,
                )
            };
            #[cfg(not(test))]
            if !self.postlude.is_null() {
                use crate::usb_dock_layout::linux::nv_rs_pci_usb_wc_window;
                use crate::usb_dock_transport::Postlude;
                let (mut base, mut length) = (0, 0);
                // Only an isolated source may supply a postlude. The pump
                // holds probe_lock and stage_range never flushes the window.
                // All other stages retain the original flush barrier.
                let source = (self.m.wc_off != NO_BAR).then_some((self.m.wc_off, self.m.len));
                if let Some(window) = unsafe {
                    nv_rs_dock_held(self.pci)
                        .cast::<crate::usb_dock_batch::Window>()
                        .as_mut()
                } && unsafe { nv_rs_pci_usb_wc_window(self.pci, &mut base, &mut length) } == 0
                    && let Some(rc) = window.with_prefix(
                        (base, length),
                        source,
                        unsafe { &mut *self.postlude.cast::<Postlude<'_>>() },
                        |item| issue(core::ptr::from_mut(item).cast()),
                    )
                {
                    return rc;
                }
            }
            let rc = unsafe { nv_rs_dock_flush(self.pci) };
            if rc != 0 {
                return rc;
            }
            issue(self.postlude)
        }

        fn staged(
            &self,
            rel: u64,
            bytes: u64,
            snapshot: *mut u8,
            pin: u64,
            host_failure: &mut bool,
        ) -> i32 {
            let (scratch, fallback) = match self.m.stage_plan(pin, self.upload, !snapshot.is_null())
            {
                Ok(plan) => plan,
                Err(rc) => {
                    *host_failure = true;
                    return rc;
                }
            };
            if (pin == 0 && bytes < STAGE_MIN) || !unsafe { nv_rs_dock_sram_enabled() } {
                return AGAIN;
            }
            let mut buf = core::ptr::null_mut();
            if scratch {
                buf = unsafe { nv_rs_dock_stage_buffer(self.pci) };
                if buf.is_null() {
                    if pin != 0 {
                        *host_failure = true;
                        return -12;
                    }
                    return AGAIN;
                }
            }
            self.stage(rel, bytes, buf, snapshot, false, fallback, host_failure)
        }

        fn gpu(&self, rel: u64, buf: *mut u8, n: u64, hold: bool) -> i32 {
            if self.m.wc_off != NO_BAR {
                return unsafe {
                    nv_rs_dock_bar(self.pci, self.m.wc_off + rel, buf, n, self.upload, hold)
                };
            }
            if !unsafe { nv_rs_dock_sram_enabled() } {
                return -95;
            }
            self.stage(rel, n, buf, core::ptr::null_mut(), true, false, &mut false)
        }

        fn piece(
            &self,
            rel: u64,
            buf: *mut u8,
            n: u64,
            skip: u64,
            take: u64,
            rejected: &mut bool,
        ) -> i32 {
            if self.upload {
                let rc = self.host(rel, buf, n, false);
                if rc != 0 {
                    *rejected = true;
                    return rc;
                }
                let rc = self.staged(rel, n, buf, 0, rejected);
                if rc != AGAIN || *rejected {
                    return rc;
                }
                self.gpu(rel, buf, n, true)
            } else {
                let rc = self.gpu(rel, buf, n, false);
                if rc != 0 {
                    return rc;
                }
                // Padding belongs to the CPU, even on a split BAR read.
                let rc = self.host(rel + skip, buf.wrapping_add(skip as usize), take, true);
                *rejected = rc != 0;
                rc
            }
        }
    }

    #[cfg(not(test))]
    pub(crate) unsafe fn compare_mirror(owner: Ptr, pci: Ptr, va: u64) {
        const BYTES: u32 = 2 * 65536;
        let mut m = Mirror::default();
        if let Err(rc) = lookup(owner, va, 4, &mut m) {
            unsafe { nv_rs_dock_diff_result(va, 4, 0, rc) }
            return;
        }
        let buf = unsafe { nv_rs_dock_diff_buffer(BYTES) };
        if buf.is_null() {
            unsafe { nv_rs_dock_diff_result(m.va, m.len, 0, -12) }
            return;
        }
        // Linux returns a private, zeroed word buffer for this pass.
        let result = unsafe {
            let words = core::slice::from_raw_parts_mut(buf, BYTES as usize / 4);
            compare_words(
                m.va,
                m.len,
                words,
                |addr, dst, gpu| {
                    nv_rs_usb_word(
                        owner,
                        pci,
                        addr,
                        core::mem::size_of_val(dst) as u32,
                        dst.as_mut_ptr().cast(),
                        gpu,
                        false,
                    )
                },
                |addr, h, g| nv_rs_dock_diff(addr, h, g),
            )
        };
        unsafe {
            nv_rs_dock_free_buffer(buf.cast());
            match result {
                Ok(count) => nv_rs_dock_diff_result(m.va, m.len, count, 0),
                Err((addr, n, rc)) => nv_rs_dock_diff_result(addr, n, 0, rc),
            }
        }
    }

    // SAFETY: the C adapter supplies a pinned owner and PCI reference,
    // a snapshot covering bytes when present, and no borrowed bitmap.
    // The Rust completion path keeps the origin until retry expiry.
    #[allow(clippy::too_many_arguments)]
    pub(crate) unsafe fn staged_copy(
        owner: Ptr,
        pci: Ptr,
        va: u64,
        bytes: u64,
        upload: bool,
        snapshot: *mut u8,
        pin: u64,
        host_failure: &mut bool,
    ) -> i32 {
        let mut m = Mirror::default();
        if let Err(rc) = lookup(owner, va, bytes, &mut m) {
            *host_failure = true;
            return if pin != 0 { STALE } else { rc };
        }
        Transfer {
            pci,
            m: &m,
            upload,
            postlude: core::ptr::null_mut(),
        }
        .staged(va - m.va, bytes, snapshot, pin, host_failure)
    }

    #[cfg(not(test))]
    const REFRESH_WINDOW: u64 = 64 << 10;

    #[cfg(not(test))]
    impl Transfer<'_> {
        // Large spans use SRAM like other copies. Small ones go through BAR
        // and a write is held until the next flush, as for normal uploads.
        fn put(&self, rel: u64, buf: *mut u8, n: u64, host_failure: &mut bool) -> i32 {
            let rc = self.staged(rel, n, buf, 0, host_failure);
            if rc != AGAIN || *host_failure {
                return rc;
            }
            self.gpu(rel, buf, n, true)
        }
        fn get(&self, rel: u64, buf: *mut u8, n: u64, host_failure: &mut bool) -> i32 {
            if n >= STAGE_MIN && unsafe { nv_rs_dock_sram_enabled() } {
                return self.stage(
                    rel,
                    n,
                    buf,
                    core::ptr::null_mut(),
                    true,
                    false,
                    host_failure,
                );
            }
            self.gpu(rel, buf, n, false)
        }
    }

    /// Upload the bytes the CPU changed since host and GPU last agreed
    /// (agreed covers va..va+bytes) into a live pinned range, and advance
    /// agreed. GPU bytes the CPU did not change stay on the GPU. Returns
    /// the number of bytes written to the GPU in uploaded.
    ///
    /// # Safety
    /// The pump holds the RM and pump locks and a PCI reference. agreed is
    /// the private snapshot of this live range, va and bytes are words.
    #[cfg(not(test))]
    #[allow(clippy::too_many_arguments)]
    pub(crate) unsafe fn refresh_pin(
        owner: Ptr,
        pci: Ptr,
        va: u64,
        bytes: u64,
        agreed: *mut u8,
        pin: u64,
        uploaded: &mut u64,
        host_failure: &mut bool,
    ) -> i32 {
        let mut m = Mirror::default();
        if (va | bytes) & 3 != 0 || agreed.is_null() {
            return -22;
        }
        if lookup(owner, va, bytes, &mut m).is_err() || m.token != pin {
            *host_failure = true;
            return STALE;
        }
        let window = bytes.min(REFRESH_WINDOW) as usize;
        let scratch = unsafe { nv_rs_dock_scratch(2 * window as u32) };
        if scratch.is_null() {
            *host_failure = true;
            return -12;
        }
        // SAFETY: Linux returns a private buffer of 2 * window bytes.
        let (host, gpu) =
            unsafe { core::slice::from_raw_parts_mut(scratch, 2 * window) }.split_at_mut(window);
        let read = Transfer {
            pci,
            m: &m,
            upload: false,
            postlude: core::ptr::null_mut(),
        };
        let write = Transfer {
            upload: true,
            ..read
        };
        let mut rc = 0;
        let mut off = 0;
        while off < bytes && rc == 0 {
            let n = (bytes - off).min(window as u64) as usize;
            let rel = va - m.va + off;
            rc = read.host(rel, host.as_mut_ptr(), n as u64, false);
            if rc != 0 {
                *host_failure = true;
                break;
            }
            // SAFETY: the live range owns its snapshot and the caller
            // passes the view of va. No CPU mapping aliases it.
            let mine = unsafe { core::slice::from_raw_parts_mut(agreed.add(off as usize), n) };
            if let Some((lo, hi)) = changed_span(&host[..n], mine) {
                let len = (hi - lo) as u64;
                let at = rel + lo as u64;
                let src = if (lo..hi).all(|i| host[i] != mine[i]) {
                    host[lo..hi].as_mut_ptr()
                } else {
                    rc = read.get(at, gpu.as_mut_ptr(), len, host_failure);
                    if rc == 0 {
                        overlay_changes(&host[lo..hi], &mine[lo..hi], &mut gpu[..hi - lo]);
                    }
                    gpu.as_mut_ptr()
                };
                if rc == 0 {
                    rc = write.put(at, src, len, host_failure);
                }
                if rc == 0 {
                    crate::le::idx::copy(&mut mine[lo..hi], &host[lo..hi]);
                    *uploaded += len;
                }
            }
            off += n as u64;
        }
        unsafe { nv_rs_dock_free_buffer(scratch) };
        rc
    }

    // SAFETY: buf covers bytes. For a host write the source is read-only.
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_word(
        owner: Ptr,
        pci: Ptr,
        va: u64,
        bytes: u32,
        buf: *mut u8,
        gpu: bool,
        write: bool,
    ) -> i32 {
        let n = u64::from(bytes);
        if buf.is_null() || (va | n) & 3 != 0 {
            return -22;
        }
        let mut m = Mirror::default();
        if let Err(rc) = lookup(owner, va, n, &mut m) {
            return rc;
        }
        let t = Transfer {
            pci,
            m: &m,
            upload: write,
            postlude: core::ptr::null_mut(),
        };
        let rel = va - m.va;
        if gpu {
            t.gpu(rel, buf, n, false)
        } else {
            t.host(rel, buf, n, write)
        }
    }

    // SAFETY: a supplied pushbuffer is word-aligned, covers the complete
    // entry chunk and comes with its already validated mirror projection.
    // The flag belongs to the entry batch or a single copy attempt. Never retain
    // a reference across I/O callbacks that can access the binding.
    #[unsafe(no_mangle)]
    pub(super) unsafe extern "C" fn nv_rs_usb_sync(
        owner: Ptr,
        pci: Ptr,
        va: u64,
        bytes: u64,
        upload: bool,
        entry: *mut u8,
        cached: *const Mirror,
        capacity: u32,
        rejected: *mut bool,
    ) -> i32 {
        let span = match Span::new(va, bytes) {
            Ok(s) => s,
            Err(rc) => return rc,
        };
        if !valid_capacity(u64::from(capacity)) {
            return -22;
        }
        let mut found = Mirror::default();
        let m = if let Some(view) = unsafe { cached.as_ref() } {
            if entry.is_null() || !upload || span.bytes != bytes || bytes > u64::from(capacity) {
                return -22;
            }
            view
        } else {
            if !entry.is_null() {
                return -22;
            }
            if let Err(rc) = lookup(owner, span.start, span.bytes, &mut found) {
                unsafe { rejected.write(true) };
                return rc;
            }
            &found
        };
        let rel = match m.relative(span.start, span.bytes) {
            Ok(v) => v,
            Err(rc) => {
                unsafe { rejected.write(true) };
                return rc;
            }
        };
        let t = Transfer {
            pci,
            m,
            upload,
            postlude: core::ptr::null_mut(),
        };
        let mut host_failure = false;
        let rc = t.sync(&span, rel, entry, bytes, capacity, &mut host_failure);
        if host_failure {
            unsafe { rejected.write(true) };
        }
        rc
    }

    impl Transfer<'_> {
        fn sync(
            &self,
            span: &Span,
            rel: u64,
            entry: *mut u8,
            bytes: u64,
            capacity: u32,
            host_failure: &mut bool,
        ) -> i32 {
            if !entry.is_null() {
                return self.piece(rel, entry, bytes, 0, bytes, host_failure);
            }
            let rc = self.staged(
                rel + span.leading,
                bytes,
                core::ptr::null_mut(),
                0,
                host_failure,
            );
            if rc != AGAIN || *host_failure {
                return rc;
            }
            let size = span.bytes.min(u64::from(capacity)) as u32;
            let buf = unsafe { nv_rs_dock_scratch(size) };
            if buf.is_null() {
                *host_failure = true;
                return -12;
            }
            let rc = span.pieces(u64::from(size), |off, n, skip, take| {
                self.piece(rel + off, buf, n, skip, take, host_failure)
            });
            unsafe { nv_rs_dock_free_buffer(buf) };
            rc
        }
    }
}
#[cfg(test)]
mod fixture {
    use super::*;
    use core::ffi::c_void;
    type Ptr = *mut c_void;
    const BASE: u64 = 0x201420000;
    const SIZE: usize = 40;

    // Run the exported transfer path with only the Linux operations
    // replaced. The test owns both arrays for the whole synchronous call.
    pub(super) unsafe fn nv_rs_dock_mirror_lookup(owner: Ptr, va: u64, n: u64, out: Ptr) -> i32 {
        let m = Mirror {
            va: BASE,
            len: SIZE as u64,
            token: owner as u64,
            ..Default::default()
        };
        if let Err(rc) = m.relative(va, n) {
            return rc;
        }
        unsafe { out.cast::<Mirror>().write(m) };
        0
    }
    pub(super) unsafe fn nv_rs_dock_scratch(bytes: u32) -> *mut u8 {
        assert!(bytes as usize <= SIZE);
        Box::into_raw(Box::new([0u8; SIZE])).cast()
    }
    pub(super) unsafe fn nv_rs_dock_free_buffer(ptr: *mut u8) {
        unsafe { drop(Box::from_raw(ptr.cast::<[u8; SIZE]>())) }
    }
    pub(super) unsafe fn nv_rs_dock_host_copy(
        token: u64,
        off: u64,
        buf: *mut u8,
        len: u64,
        to_host: bool,
    ) -> i32 {
        if !to_host {
            if token == 0 {
                return -5;
            }
            unsafe {
                core::ptr::copy_nonoverlapping(
                    (token as *const u8).add(off as usize),
                    buf,
                    len as usize,
                );
            }
            return 0;
        }
        assert!(off + len <= SIZE as u64);
        if token == 0 {
            return -5;
        }
        unsafe {
            core::ptr::copy_nonoverlapping(buf, (token as *mut u8).add(off as usize), len as usize);
        }
        0
    }
    pub(super) unsafe fn nv_rs_dock_bar(
        pci: Ptr,
        rel: u64,
        buf: *mut u8,
        n: u64,
        write: bool,
        hold: bool,
    ) -> i32 {
        if write {
            assert!(hold && pci.is_null());
            return -5;
        }
        assert!(!hold && (rel | n) & 3 == 0 && rel + n <= SIZE as u64);
        unsafe {
            core::ptr::copy_nonoverlapping(pci.cast::<u8>().add(rel as usize), buf, n as usize);
        }
        0
    }
    pub(super) unsafe fn nv_rs_dock_sram_enabled() -> bool {
        false
    }
    pub(super) unsafe fn nv_rs_dock_stage_buffer(_: Ptr) -> *mut u8 {
        unreachable!()
    }
    pub(super) unsafe fn nv_rs_dock_flush(_: Ptr) -> i32 {
        unreachable!()
    }
    #[allow(clippy::too_many_arguments)]
    pub(super) unsafe fn nv_rs_dock_stage_range(
        _: Ptr,
        _: &Mirror,
        _: u64,
        _: u64,
        _: *mut u8,
        _: *mut u8,
        _: bool,
        _: bool,
        _: bool,
        _: &mut bool,
        _: Ptr,
    ) -> i32 {
        unreachable!()
    }

    unsafe extern "C" fn host_map(ptr: *mut u8) -> *mut u8 {
        ptr
    }
    unsafe extern "C" fn host_unmap(_: *mut u8) {}
    unsafe extern "C" fn host_copy(dst: *mut u8, src: *const u8, n: usize) {
        unsafe { core::ptr::copy_nonoverlapping(src, dst, n) }
    }
    #[test]
    fn host_permissions_precede_copy_on_all_backings() {
        for shift in [12, 16] {
            let page = 1usize << shift;
            for mode in 0..3 {
                let mut memory = vec![7u8; 2 * page];
                let base = memory.as_mut_ptr();
                let pages = [base, base.wrapping_add(page)];
                let mut h = Host {
                    kernel: if mode == 0 {
                        base
                    } else {
                        core::ptr::null_mut()
                    },
                    coherent: if mode == 1 {
                        base
                    } else {
                        core::ptr::null_mut()
                    },
                    coherent_bytes: memory.len() as u64,
                    pages: pages.as_ptr(),
                    count: 2,
                    shift,
                    external: false,
                    writable: false,
                };
                let off = (page - 2) as u64;
                let mut before = [7u8; 4];
                let agreed = before.as_mut_ptr();
                let run = |h: &Host, buf: Option<&mut [u8; 4]>, write, merge: bool| unsafe {
                    nv_rs_usb_host_transfer(
                        Some(h),
                        off,
                        buf.map_or(core::ptr::null_mut(), |b| b.as_mut_ptr()),
                        4,
                        write,
                        if merge { agreed } else { core::ptr::null_mut() },
                        host_map,
                        host_unmap,
                        host_copy,
                    )
                };
                let mut data = [0; 4];
                assert_eq!(run(&h, Some(&mut data), false, false), 0);
                assert_eq!(data, before);
                data = [1, 7, 7, 2];
                assert_eq!(run(&h, None, true, false), -13);
                for merge in [false, true] {
                    assert_eq!(run(&h, Some(&mut data), true, merge), -13);
                }
                h.writable = true;
                assert_eq!(run(&h, None, true, false), 0);
                if mode == 2 {
                    let missing = [base, core::ptr::null_mut()];
                    h.pages = missing.as_ptr();
                    assert_eq!(run(&h, Some(&mut data), true, true), -34);
                    h.pages = pages.as_ptr();
                }
                assert_eq!(memory[page - 2..page + 2], before);
                unsafe { base.add(page).write(9) };
                assert_eq!(run(&h, Some(&mut data), true, true), 0);
                assert_eq!(memory[page - 2..page + 2], [1, 7, 9, 2]);
                assert_eq!(run(&h, Some(&mut data), true, false), 0);
                assert_eq!(memory[page - 2..page + 2], data);
                h.external = true;
                assert_eq!(run(&h, None, true, false), STALE);
                h.external = false;
                assert_eq!(h.window(u64::MAX - 1, 4, false), Err(-34));
                h.count = u64::MAX;
                assert_eq!(h.window(off, 4, false).is_ok(), mode == 1);
            }
        }
    }

    #[test]
    fn compare_counts_beyond_log_limit_and_stops_at_failed_read() {
        let mut seen = Vec::new();
        let mut scratch = [0; 32];
        assert_eq!(
            compare_words(
                BASE,
                268,
                &mut scratch,
                |_, dst, gpu| {
                    dst.fill(u32::from(gpu));
                    0
                },
                |va, h, g| seen.push((va, h, g))
            ),
            Ok(67)
        );
        assert_eq!(seen.len(), 64);
        assert_eq!(seen[63], (BASE + 252, 0, 1));
        let mut calls = 0;
        assert_eq!(
            compare_words(
                BASE,
                268,
                &mut scratch,
                |va, _, gpu| {
                    calls += 1;
                    if va == BASE + 64 && gpu {
                        -5
                    } else {
                        0
                    }
                },
                |_, _, _| {}
            ),
            Err((BASE + 64, 64, -5))
        );
        assert_eq!(calls, 3);
    }

    #[test]
    fn changed_span_finds_cpu_stores_at_any_alignment() {
        // Equal alignment exercises the word scan, a shift the byte scan.
        #[repr(C, align(8))]
        struct Aligned([u8; 200]);
        let agreed = Aligned([0; 200]);
        for shift in 0..8 {
            let a = &agreed.0[shift..shift + 160];
            assert_eq!(changed_span(&[0u8; 160], a), None);
            for (first, last) in [(0, 0), (5, 5), (5, 130), (17, 159), (64, 71)] {
                let mut host = Aligned([0; 200]);
                host.0[shift + first] = 1;
                host.0[shift + last] = 2;
                let h = &host.0[shift..shift + 160];
                assert_eq!(first_difference(h, a), Some(first));
                assert_eq!(last_difference(h, a), Some(last));
                let want = (first & !3, ((last + 4) & !3).min(160));
                assert_eq!(changed_span(h, a), Some(want));
            }
        }
        let mut host = Aligned([0; 200]);
        host.0[34] = 3;
        assert_eq!(
            changed_span(&host.0[1..41], &agreed.0[..40]),
            Some((32, 36))
        );
    }

    #[test]
    fn overlay_keeps_gpu_bytes_the_cpu_did_not_change() {
        // [O] Recorded mask words: the CPU rewrote some, others kept their value.
        let agreed = [1u8, 1, 1, 1, 2, 2, 2, 2];
        let host = [9u8, 1, 1, 1, 2, 2, 8, 2];
        let mut gpu = [1u8, 5, 1, 1, 7, 2, 2, 2];
        overlay_changes(&host, &agreed, &mut gpu);
        assert_eq!(gpu, [9, 5, 1, 1, 7, 2, 8, 2]);
    }

    #[test]
    fn staged_copy_rejects_lost_pin_before_io() {
        let mut host = [0u8; SIZE];
        let mut before = [0u8; SIZE];
        let owner = host.as_mut_ptr();
        for (va, pin) in [(BASE, 1), (BASE + SIZE as u64, owner as u64)] {
            let mut failed = false;
            let rc = unsafe {
                linux::staged_copy(
                    owner.cast(),
                    core::ptr::null_mut(),
                    va,
                    4,
                    false,
                    before.as_mut_ptr(),
                    pin,
                    &mut failed,
                )
            };
            assert_eq!((rc, failed), (STALE, true));
        }
    }

    #[test]
    fn fallback_readback_marks_only_the_failed_attempt() {
        let mut gpu = [0u8; SIZE];
        let mut host = [0u8; SIZE];
        for (owner, expected) in [(core::ptr::null_mut(), -5), (host.as_mut_ptr(), 0)] {
            let mut failed = false;
            let rc = unsafe {
                linux::nv_rs_usb_sync(
                    owner.cast(),
                    gpu.as_mut_ptr().cast(),
                    BASE,
                    4,
                    false,
                    core::ptr::null_mut(),
                    core::ptr::null(),
                    4,
                    &mut failed,
                )
            };
            assert_eq!(rc, expected);
            assert_eq!(failed, expected != 0);
        }
    }

    #[test]
    fn fallback_upload_distinguishes_host_copy_from_bar_failure() {
        let mut host = [0u8; SIZE];
        for owner in [core::ptr::null_mut(), host.as_mut_ptr()] {
            let mut rejected = false;
            let rc = unsafe {
                linux::nv_rs_usb_sync(
                    owner.cast(),
                    core::ptr::null_mut(),
                    BASE,
                    4,
                    true,
                    core::ptr::null_mut(),
                    core::ptr::null(),
                    4,
                    &mut rejected,
                )
            };
            assert_eq!(rc, -5);
            assert_eq!(rejected, owner.is_null());
        }
    }

    #[test]
    fn fallback_preserves_neighbors_at_every_word_boundary() {
        let mut gpu = core::array::from_fn::<u8, SIZE, _>(|i| i as u8);
        for start in 0..4 {
            for len in 1..=35 {
                for cap in [4, 8, 16, 64] {
                    let mut host = [0x55u8; SIZE];
                    let rc = unsafe {
                        linux::nv_rs_usb_sync(
                            host.as_mut_ptr().cast(),
                            gpu.as_mut_ptr().cast(),
                            BASE + start,
                            len,
                            false,
                            core::ptr::null_mut(),
                            core::ptr::null(),
                            cap,
                            &mut false,
                        )
                    };
                    assert_eq!(rc, 0);
                    for (i, &byte) in host.iter().enumerate() {
                        assert_eq!(
                            byte,
                            if (start..start + len).contains(&(i as u64)) {
                                gpu[i]
                            } else {
                                0x55
                            }
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn fallback_rejects_bad_extents_and_stops_before_tail() {
        for (start, n) in [(0, 0), (u64::MAX - 6, 5), (u64::MAX, 1)] {
            assert!(Span::new(start, n).is_err());
        }
        let m = Mirror {
            va: 0x203a00000,
            len: 65536,
            ..Default::default()
        };
        assert_eq!(m.relative(m.va - 4, 4), Err(-34));
        assert_eq!(m.relative(m.va + 4, 65536), Err(-34));
        assert_eq!(m.relative(m.va + 4, 65532), Ok(4));
        let s = Span::new(m.va + 1, 131073).unwrap();
        let mut offsets = Vec::new();
        assert_eq!(
            s.pieces(65536, |off, _, _, _| {
                offsets.push(off);
                if off == 65536 {
                    -5
                } else {
                    0
                }
            }),
            -5
        );
        assert_eq!(offsets, [0, 65536]);
    }

    #[test]
    fn staging_requires_pin_identity_and_limits_bar_fallback() {
        let mut m = Mirror {
            token: 9,
            ..Default::default()
        };
        assert_eq!(m.stage_plan(7, true, true), Err(STALE));
        assert_eq!(m.stage_plan(9, true, true), Ok((true, false)));
        assert_eq!(m.stage_plan(0, true, true), Ok((false, true)));
        assert_eq!(m.stage_plan(0, false, false), Ok((true, true)));
        m.wc_off = NO_BAR;
        assert_eq!(m.stage_plan(0, true, false), Ok((true, false)));
    }
}
