//! USB bridge transactions under the adapter's I/O mutex. The control
//! endpoint and the preallocated bulk buffer belong to the same device.
//! A split SRAM read retains only its plan while the mutex is unlocked.

use super::usb_dock_config::{bar_resource, Bars};
use super::usb_dock_layout::dock_overlap;
use super::usb_dock_recovery::ENODEV;
use core::ffi::c_void;

const IO: i32 = -5;
const INVALID: i32 = -22;
const TIMEOUT: i32 = -110;
const SLOT: usize = 0x4000;
const SRAM: usize = 0x80000;
const STREAM: usize = 1 << 20;
const BULK_MS: u32 = 30000;
const READ_MS: u32 = 5000;
const WRITE: u8 = 0x40;

#[repr(C)]
struct Port {
    device: *mut c_void,
    scratch: *mut u8,
    out: unsafe extern "C" fn(*mut c_void, u8, u8, u64, u32, u16) -> i32,
    input: unsafe extern "C" fn(*mut c_void, *mut u32, *mut u8, *mut u8) -> i32,
    bulk: unsafe extern "C" fn(*mut c_void, bool, u32, u32, *mut i32) -> i32,
    delay: unsafe extern "C" fn(),
    copy: unsafe extern "C" fn(*mut c_void, *const c_void, usize),
}

fn status(rc: i32) -> Result<(), i32> {
    if rc == 0 {
        Ok(())
    } else {
        Err(rc)
    }
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_stream_bytes() -> usize {
    STREAM
}

// Linux owns the status reply buffer under the I/O mutex. A cancelled operation
// may be idle while the dock still records a failed transfer.
#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_snapshot(b: &[u8; 40], slots: u8, generic: bool, probe: bool) -> i32 {
    let required = if generic { 63 } else { 31 };
    if b[0] != 0x53 || b[1] != 3 || b[2] & required != required || b[3] > slots || b[4] < slots {
        return -71;
    }
    if probe && b[6] != 0 {
        return -16;
    }
    if probe && b[8] != 0 {
        return IO;
    }
    0
}

// Status reply byte 18: the optional request forms that the PIPE firmware
// supports in addition to its stream, dispatch, status and list requests.
const FEATURE_GROUPS: u8 = 1;
const FEATURE_SHORT: u8 = 2;
const FEATURE_REPLY: u8 = 4;
const FEATURE_SAMPLE: u8 = 8;
const FEATURE_LIST: u8 = 16;
const FEATURE_COMPACT: u8 = 32;
const FEATURE_SESSION: u8 = 64;
const UNSUPPORTED: i32 = -95;

/// The load-time dock options, as the module parameters hold them.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DockOptions {
    pub stream_depth: u32,
    pub dispatch: u32,
    pub half_slots: u32,
    pub direct_upload: bool,
    pub async_download: bool,
    pub generic: bool,
    pub sample: bool,
    pub short_dispatch: bool,
    pub bulk_reply: bool,
    pub list_sample: bool,
    pub postlude: bool,
    pub compact: bool,
    pub session: bool,
    pub poll_release: bool,
}

impl DockOptions {
    fn pipe(&self) -> bool {
        self.stream_depth != 0
            || self.dispatch != 0
            || self.half_slots != 10
            || self.generic
            || self.sample
            || self.short_dispatch
            || self.bulk_reply
            || self.list_sample
            || self.postlude
            || self.compact
            || self.session
            || self.poll_release
    }
}

// Decide the PIPE options from the status reply (None: no reply, stock firmware).
// With `auto` and no PIPE option given, use every reported feature with the
// settings that ran on hardware; a busy or faulted dock then keeps the stock
// requests. Given options must all be reported.
fn dock_admit(f6: Option<&[u8; 40]>, superspeed: bool, auto: bool, o: &mut DockOptions) -> i32 {
    let reply = f6.filter(|b| b[0] == 0x53 && b[1] == 3);
    let features = reply.map_or(0, |b| b[18]);
    let has = |bit: u8| features & bit != 0;
    let given = *o;
    let selected = auto
        && !o.pipe()
        && superspeed
        && reply.is_some_and(|b| b[2] & 63 == 63)
        && has(FEATURE_GROUPS);
    if selected {
        o.stream_depth = 2;
        o.dispatch = 1;
        o.direct_upload = true;
        o.async_download = true;
        o.generic = true;
        o.short_dispatch = has(FEATURE_SHORT);
        o.bulk_reply = has(FEATURE_REPLY);
        o.list_sample = has(FEATURE_SAMPLE);
        o.postlude = has(FEATURE_LIST) && o.short_dispatch && o.bulk_reply && o.list_sample;
    }
    if !o.pipe() {
        return 0;
    }
    let Some(b) = reply else { return UNSUPPORTED };
    if (o.session && !o.poll_release)
        || (o.poll_release && (!has(FEATURE_SESSION) || !o.compact || !o.postlude))
        || (o.compact && (!has(FEATURE_COMPACT) || !o.bulk_reply || !o.short_dispatch))
        || (o.postlude
            && (!has(FEATURE_LIST) || !o.list_sample || !o.bulk_reply || !o.short_dispatch))
        || (o.list_sample && (!has(FEATURE_SAMPLE) || !o.generic || o.stream_depth != 2))
        || (o.bulk_reply && (!has(FEATURE_REPLY) || o.dispatch == 0))
        || (o.short_dispatch && (!has(FEATURE_SHORT) || o.dispatch == 0))
        || o.stream_depth > 2
        || !superspeed
        || (o.stream_depth == 0 && (!o.generic || o.half_slots != 10 || o.sample))
        || !(6..=10).contains(&o.half_slots)
        || (o.dispatch != 0
            && (!has(FEATURE_GROUPS) || o.dispatch != 1 || o.stream_depth != 2 || !o.direct_upload))
    {
        return UNSUPPORTED;
    }
    let rc = nv_rs_usb_snapshot(b, o.half_slots as u8, o.generic, true);
    if rc != 0 && selected {
        *o = given;
        return 0;
    }
    rc
}

// `f6` is the 40-byte status reply (request 0xF6), or null when the dock did not answer.
#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_dock_admit(
    f6: *const [u8; 40],
    superspeed: bool,
    auto: bool,
    o: &mut DockOptions,
) -> i32 {
    // SAFETY: a non-null `f6` points to the adapter's 40-byte reply buffer under its I/O mutex.
    dock_admit(unsafe { f6.as_ref() }, superspeed, auto, o)
}

#[cfg(test)]
fn stock_options() -> DockOptions {
    DockOptions {
        stream_depth: 0,
        dispatch: 0,
        half_slots: 10,
        direct_upload: false,
        async_download: false,
        generic: false,
        sample: false,
        short_dispatch: false,
        bulk_reply: false,
        list_sample: false,
        postlude: false,
        compact: false,
        session: false,
        poll_release: false,
    }
}

#[cfg(test)]
fn f6_reply(features: u8) -> [u8; 40] {
    let mut b = [0u8; 40];
    b[..8].copy_from_slice(&[0x53, 3, 63, 6, 10, 10, 0, 0]);
    b[18] = features;
    b
}

#[test]
fn stock_firmware_keeps_stock_requests_and_refuses_pipe_options() {
    let mut o = stock_options();
    assert_eq!(dock_admit(None, true, true, &mut o), 0);
    assert!(!o.pipe() && !o.direct_upload && !o.async_download);
    o.generic = true;
    assert_eq!(dock_admit(None, true, true, &mut o), UNSUPPORTED);
    // A reply that is not a PIPE status counts as no reply.
    let mut o = stock_options();
    assert_eq!(dock_admit(Some(&[0u8; 40]), true, true, &mut o), 0);
    assert!(!o.pipe());
}

#[test]
fn reported_features_select_the_hardware_settings() {
    let mut o = stock_options();
    assert_eq!(dock_admit(Some(&f6_reply(0x1f)), true, true, &mut o), 0);
    assert_eq!((o.stream_depth, o.dispatch, o.half_slots), (2, 1, 10));
    assert!(o.direct_upload && o.async_download && o.generic);
    assert!(o.short_dispatch && o.bulk_reply && o.list_sample && o.postlude);
    assert!(!o.compact && !o.session && !o.poll_release && !o.sample);
    // Only reported forms are used; the list form needs all three before it.
    let mut o = stock_options();
    assert_eq!(
        dock_admit(
            Some(&f6_reply(FEATURE_GROUPS | FEATURE_LIST)),
            true,
            true,
            &mut o
        ),
        0
    );
    assert!(o.generic && o.dispatch == 1 && !o.short_dispatch && !o.postlude);
    // No auto selection without command groups, without auto, or below USB 3.
    for (features, superspeed, auto) in [(0, true, true), (0x1f, true, false), (0x1f, false, true)]
    {
        let mut o = stock_options();
        assert_eq!(
            dock_admit(Some(&f6_reply(features)), superspeed, auto, &mut o),
            0
        );
        assert!(!o.pipe());
    }
}

#[test]
fn given_options_need_reported_features() {
    let mut o = stock_options();
    o.stream_depth = 2;
    o.generic = true;
    o.list_sample = true;
    assert_eq!(
        dock_admit(Some(&f6_reply(0)), true, true, &mut o),
        UNSUPPORTED
    );
    assert_eq!(
        dock_admit(Some(&f6_reply(FEATURE_SAMPLE)), true, true, &mut o),
        0
    );
    // Given options are kept as given: no auto additions.
    assert!(o.dispatch == 0 && !o.direct_upload && !o.short_dispatch);
    o.compact = true;
    o.bulk_reply = true;
    o.short_dispatch = true;
    o.dispatch = 1;
    o.direct_upload = true;
    assert_eq!(
        dock_admit(Some(&f6_reply(0x1f)), true, true, &mut o),
        UNSUPPORTED
    );
    // A busy or faulted dock refuses given options and keeps stock requests in auto.
    let mut b = f6_reply(0x1f);
    b[6] = 7;
    let mut o = stock_options();
    assert_eq!(dock_admit(Some(&b), true, true, &mut o), 0);
    assert!(!o.pipe() && !o.direct_upload);
    o.stream_depth = 2;
    o.generic = true;
    assert_eq!(dock_admit(Some(&b), true, true, &mut o), -16);
    b[6] = 0;
    b[8] = 3;
    let mut o = stock_options();
    assert_eq!(dock_admit(Some(&b), true, true, &mut o), 0);
    assert!(!o.pipe());
}

#[test]
fn cancelled_pipe_fault_is_diagnostic_only_until_recovery() {
    let mut b = [0u8; 40];
    // [O] Idle and first-fault fields as the PIPE firmware reported two real faults.
    b[..8].copy_from_slice(&[0x53, 3, 63, 6, 10, 10, 0, 0]);
    assert_eq!(nv_rs_usb_snapshot(&b, 10, true, true), 0);
    for fault in [2, 3] {
        b[8] = fault;
        assert_eq!(nv_rs_usb_snapshot(&b, 10, true, false), 0);
        assert_eq!(nv_rs_usb_snapshot(&b, 10, true, true), IO);
    }
    b[6] = 7;
    assert_eq!(nv_rs_usb_snapshot(&b, 10, true, true), -16);
    b[2] = 31;
    assert_eq!(nv_rs_usb_snapshot(&b, 10, true, false), -71);
    assert_eq!(nv_rs_usb_snapshot(&b, 10, false, false), 0);
    assert_eq!(nv_rs_usb_snapshot(&b, 5, false, false), -71);
    assert_eq!(nv_rs_usb_snapshot(&b, 11, false, false), -71);
}

fn memory_format(address: u64, write: bool) -> u8 {
    (u8::from(address >> 32 != 0) * 0x20) | (u8::from(write) * WRITE)
}

impl Port {
    fn header(&self, format: u8, mask: u8, address: u64, data: u32, mode: u16) -> Result<(), i32> {
        // SAFETY: Linux holds io for this synchronous endpoint request.
        status(unsafe { (self.out)(self.device, format, mask, address, data, mode) })
    }

    fn request(
        &self,
        format: u8,
        address: u64,
        value: u32,
        width: u32,
        completion: bool,
    ) -> Result<u32, i32> {
        let lane = (address & 3) as u32;
        if !matches!(width, 1 | 2 | 4) || lane + width > 4 {
            return Err(INVALID);
        }
        let shift = 8 * lane;
        let mask = (((1u32 << width) - 1) << lane) as u8;
        let read = format & WRITE == 0;
        let payload = if read { 0 } else { value << shift };
        for _ in 0..10 {
            self.header(format, mask, address & !3, payload, 0)?;
            if !completion {
                return Ok(0);
            }
            let Some(data) = self.reply_word()? else {
                // Only an explicit retry response permits another request.
                unsafe { (self.delay)() };
                continue;
            };
            return Ok((data >> shift) & (u32::MAX >> (32 - 8 * width)));
        }
        Err(TIMEOUT)
    }

    fn reply_word(&self) -> Result<Option<u32>, i32> {
        let (mut data, mut cpl, mut retry) = (0, 0, 0);
        // SAFETY: all three outputs live until the callback returns.
        status(unsafe { (self.input)(self.device, &mut data, &mut cpl, &mut retry) })?;
        if retry != 0 {
            Ok(None)
        } else if cpl != 0 {
            Err(IO)
        } else {
            Ok(Some(data))
        }
    }

    fn pad_bulk(&self, bytes: usize, wire: usize) {
        // SAFETY: the plan bounds wire by the probe-time scratch size.
        for i in bytes..wire {
            unsafe { self.scratch.add(i).write_volatile(0) }
        }
    }

    // Only an empty first read can be retriggered. A timeout after
    // receiving any bytes leaves the device cursor at an unknown offset.
    fn bulk_exact(&self, read: bool, n: usize, wait: u32, first: bool) -> Result<(), i32> {
        let mut actual = 0;
        // SAFETY: all callers limit n to the probe-time buffer capacity.
        let rc = unsafe { (self.bulk)(self.device, read, n as u32, wait, &mut actual) };
        if rc == TIMEOUT && read && (!first || actual != 0) {
            return Err(IO);
        }
        status(rc)?;
        if actual as usize != n {
            return Err(IO);
        }
        Ok(())
    }

    // The DMA buffer is private to the adapter. Never pass a vmalloc
    // pointer directly to USB or copy a short receive into the caller.
    unsafe fn chunk(
        &self,
        chunk: Chunk,
        buffer: *mut u8,
        read: bool,
        wait: u32,
        first: bool,
    ) -> Result<(), i32> {
        // SAFETY: the plan intersects the caller's span with this chunk.
        // nv_rs_copy_owned preserves arbitrary bytes including padding.
        unsafe {
            if !read {
                (self.copy)(
                    self.scratch.cast(),
                    buffer.add(chunk.at).cast(),
                    chunk.bytes,
                );
                self.pad_bulk(chunk.bytes, chunk.wire);
            }
            self.bulk_exact(read, chunk.wire, wait, first)?;
            if read && chunk.bytes != 0 {
                (self.copy)(
                    buffer.add(chunk.at).cast(),
                    self.scratch.add(chunk.skip).cast(),
                    chunk.bytes,
                );
            }
        }
        Ok(())
    }

    unsafe fn stream(&self, addr: u64, buffer: *mut u8, n: usize, read: bool) -> Result<(), i32> {
        if buffer.is_null()
            || n > isize::MAX as usize
            || addr.checked_add(n as u64).is_none()
            || (addr | n as u64) & 3 != 0
        {
            return Err(INVALID);
        }
        let mut at = 0;
        while at < n {
            let address = addr + at as u64;
            let bytes = STREAM.min(n - at);
            let format = memory_format(address, !read);
            self.header(
                format,
                15,
                address,
                (bytes / 4) as u32,
                if read { 2 } else { 1 },
            )?;
            let chunk = Chunk {
                at,
                bytes,
                skip: 0,
                wire: bytes,
            };
            // SAFETY: each transfer is bounded by the preflighted span.
            unsafe { self.chunk(chunk, buffer, read, BULK_MS, at == 0) }?;
            at += bytes;
        }
        Ok(())
    }
}

struct Chunk {
    at: usize,
    bytes: usize,
    skip: usize,
    wire: usize,
}

#[repr(C)]
#[derive(Default, Debug, PartialEq, Eq)]
struct Plan {
    offset: u32,
    len: u32,
    wire: u32,
    slot: u32,
    read: bool,
}
impl Plan {
    fn new(offset: u32, len: usize, read: bool) -> Option<Self> {
        let start = offset as usize;
        if len == 0 || len > SRAM.checked_sub(start)? || (!read && !start.is_multiple_of(SLOT)) {
            return None;
        }
        // Bulk IN always begins at SRAM zero. Bulk OUT begins on a slot.
        let wire = (if read { start + len } else { len }).next_multiple_of(512);
        Some(Self {
            offset,
            len: len as u32,
            wire: wire as u32,
            slot: if read { 0 } else { (start / SLOT) as u32 },
            read,
        })
    }

    // The control request counts SRAM slots. A write can send the
    // entire armed range from the existing DMA buffer. Keep the read
    // boundaries for the first-packet timeout and response drain.
    fn bulk_limit(&self) -> usize {
        if self.read {
            SLOT
        } else {
            STREAM
        }
    }

    fn chunk(&self, done: usize) -> Chunk {
        let start = if self.read { self.offset as usize } else { 0 };
        let wire = self.bulk_limit().min(self.wire as usize - done);
        let skip = start.saturating_sub(done).min(wire);
        let at = done.saturating_sub(start);
        let bytes = (wire - skip).min((self.len as usize).saturating_sub(at));
        Chunk {
            at,
            bytes,
            skip,
            wire,
        }
    }

    fn matches_buffer(&self, offset: u32, buf: *mut u8, len: usize) -> bool {
        !buf.is_null() && offset == self.offset && len == self.len as usize && len != 0
    }

    unsafe fn transfer(
        &self,
        port: &Port,
        offset: u32,
        buf: *mut u8,
        len: usize,
        first_ms: u32,
    ) -> Result<(), i32> {
        if !self.matches_buffer(offset, buf, len) {
            return Err(INVALID);
        }
        for done in (0..self.wire as usize).step_by(self.bulk_limit()) {
            let wait = if !self.read {
                BULK_MS
            } else if done == 0 {
                first_ms
            } else {
                READ_MS
            };
            // SAFETY: the original plan bounds both spans; the caller
            // supplies the same offset and length even across split I/O.
            unsafe { port.chunk(self.chunk(done), buf, self.read, wait, done == 0) }?;
        }
        Ok(())
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_memory(
    port: &Port,
    gone: bool,
    addr: u64,
    word: *mut u32,
    write: bool,
) -> i32 {
    // Memory writes are posted. Only reads have a completion.
    unsafe {
        request_word(
            port,
            gone,
            memory_format(addr, write),
            addr,
            word,
            4,
            !write,
        )
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_cfg(
    port: &Port,
    gone: bool,
    bus: u8,
    reg: u32,
    word: *mut u32,
    width: u32,
    write: bool,
) -> i32 {
    let format = (if write { 0x44 } else { 0x04 }) | u8::from(bus != 0);
    let addr = (u64::from(bus) << 24) | u64::from(reg & 0xfff);
    unsafe { request_word(port, gone, format, addr, word, width, true) }
}

unsafe fn request_word(
    port: &Port,
    gone: bool,
    format: u8,
    addr: u64,
    word: *mut u32,
    width: u32,
    completion: bool,
) -> i32 {
    if gone {
        return ENODEV;
    }
    // SAFETY: a read may have an uninitialized output word. Never
    // borrow it as a reference or read it before completion.
    let write = format & WRITE != 0;
    let value = if write { unsafe { word.read() } } else { 0 };
    match port.request(format, addr, value, width, completion) {
        Err(rc) => rc,
        Ok(v) => {
            if !write {
                unsafe { word.write(v) }
            }
            0
        }
    }
}

type Arm = unsafe extern "C" fn(*mut c_void, u16, u16) -> i32;

impl Plan {
    unsafe fn arm(&self, device: *mut c_void, arm: Arm) -> Result<(), i32> {
        // 0xF2 uses sectors for length and 16 KiB slots for placement.
        let value = (self.wire / 512) as u16 | (u16::from(self.read) << 15);
        let index = self.slot as u16 | ((self.wire.div_ceil(SLOT as u32) as u16) << 8);
        status(unsafe { arm(device, value, index) })
    }

    // Once launched, consume the whole armed response even if an intervening
    // config failure or a mismatched destination prevents publication.
    fn drain_read(&self, port: &Port) -> Result<(), i32> {
        for done in (0..self.wire as usize).step_by(SLOT) {
            port.bulk_exact(true, self.chunk(done).wire, READ_MS, done == 0)?;
        }
        Ok(())
    }
}

// The boot image and the physical ring have independent extents.
// Only fully acknowledged bulk transfers advance sent. The final armed
// slot stalls the reader while we refill the slots it already consumed.
#[repr(C)]
struct Image {
    ctx: *mut c_void,
    fill: unsafe extern "C" fn(*mut c_void, usize, *mut u8, usize) -> bool,
    now: unsafe extern "C" fn() -> u64,
    arm: Arm,
    xdata: unsafe extern "C" fn(*mut c_void, u16, *mut u8) -> i32,
    bytes: usize,
    sent: usize,
    total: usize,
    ring: u32,
    capacity: u32,
    start: u32,
    value: u32,
}

impl Image {
    fn check_time(&self, begin: u64) -> Result<(), i32> {
        if unsafe { (self.now)() }.wrapping_sub(begin) >= 60_000_000_000 {
            Err(TIMEOUT)
        } else {
            Ok(())
        }
    }

    fn send_slot(&mut self, port: &Port) -> Result<(), i32> {
        let off = self.sent * SLOT;
        let n = (self.bytes - off).min(SLOT);
        // SAFETY: io pins the DMA scratch, separate from the page list.
        // Linux reports success only after initializing the whole prefix.
        if !unsafe { (self.fill)(self.ctx, off, port.scratch, n) } {
            return Err(IO);
        }
        port.pad_bulk(n, SLOT);
        port.bulk_exact(false, SLOT, BULK_MS, false)?;
        self.sent += 1;
        Ok(())
    }

    fn stream(&mut self, port: &Port, bars: &Bars, bus: u8, flush: Flush) -> Result<(), i32> {
        self.sent = 0;
        self.total = self.bytes.div_ceil(SLOT);
        let ring = self.ring as usize;
        let capacity = self.capacity as usize;
        let slots = capacity / SLOT;
        if self.total == 0
            || !ring.is_multiple_of(SLOT)
            || !capacity.is_multiple_of(SLOT)
            || slots < 2
            || capacity > SRAM.saturating_sub(ring)
            || bar_resource(bars, 0, self.start.into(), 4, INVALID) != 0
            || bars.bus[0].checked_add(self.start.into()).is_none()
        {
            return Err(INVALID);
        }
        let begin = unsafe { (self.now)() };
        status(unsafe { flush(port.device) })?;
        let refill = |image: &Self, mut armed: usize| -> Result<usize, i32> {
            while armed < image.total.min(image.sent + slots) {
                // After a stalled probe the queued read needs the gate
                // transfer before we can consume its reply or time out.
                if image.sent == 0 {
                    image.check_time(begin)?;
                }
                let at = ring + (armed % slots) * SLOT;
                let plan = Plan::new(at as u32, SLOT, false).ok_or(INVALID)?;
                unsafe { plan.arm(port.device, image.arm) }?;
                armed += 1;
            }
            Ok(armed)
        };
        let mut limit = refill(self, 0)?;
        self.check_time(begin)?;
        Bar0Io {
            port,
            bar: bars.bus[0],
        }
        .post(self.start.into(), self.value)?;
        loop {
            let ready = if limit == self.total {
                limit
            } else {
                limit - 1
            };
            while self.sent < ready {
                self.check_time(begin)?;
                self.send_slot(port)?;
            }
            if self.sent == self.total {
                return Ok(());
            }
            // XDATA 0xb296 low bits clear when the config read stalls.
            // Keep that one reply pending until the gate slot is sent.
            loop {
                self.check_time(begin)?;
                port.header(0x05, 0x0f, u64::from(bus) << 24, 0, 0)?;
                let mut state = 0;
                status(unsafe { (self.xdata)(port.device, 0xb296, &mut state) })?;
                if state & 3 == 0 {
                    break;
                }
                port.reply_word()?.ok_or(IO)?;
            }
            limit = refill(self, limit)?;
            self.send_slot(port)?;
            port.reply_word()?.ok_or(IO)?;
        }
    }
}

// SAFETY: Linux holds io for the entire stream and pins the page list.
// Neither the scratch pointer nor the image context survives the call.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_image_stream(
    port: &Port,
    bars: &Bars,
    bus: u8,
    image: &mut Image,
    flush: Flush,
) -> i32 {
    image.stream(port, bars, bus, flush).err().unwrap_or(0)
}

// SAFETY: io pins the callbacks and scratch. A split read additionally
// holds sram_rd until finish. No plan survives an unsuccessful start.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_sram_start(
    port: *const Port,
    device: *mut c_void,
    pending: *mut Plan,
    offset: u32,
    src: *const u8,
    len: usize,
    flush: Flush,
    arm: Arm,
) -> i32 {
    let read = !pending.is_null();
    if !read && src.is_null() {
        return INVALID;
    }
    let Some(plan) = Plan::new(offset, len, read) else {
        return INVALID;
    };
    let result = unsafe {
        status(flush(device))
            .and_then(|_| plan.arm(device, arm))
            .and_then(|_| {
                if read {
                    pending.write(plan);
                    Ok(())
                } else {
                    plan.transfer(&*port, offset, src.cast_mut(), len, 0)
                }
            })
    };
    result.err().unwrap_or(0)
}

// SAFETY: io and sram_rd protect a successful start. Never borrow the
// port after disconnect. Cancellation has no bulk response to consume.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_sram_finish(
    plan: &mut Plan,
    port: *const Port,
    offset: u32,
    dst: *mut u8,
    len: usize,
    go: bool,
    gone: bool,
    config_error: i32,
    receive: Option<unsafe extern "C" fn(*mut c_void, u32, u32) -> i32>,
) -> i32 {
    let plan = core::mem::take(plan);
    if gone {
        return ENODEV;
    }
    if !plan.read {
        return INVALID;
    }
    if !go {
        return config_error;
    }
    let port = unsafe { &*port };
    // F2 starts at zero. Queue the prefix and payload together under io,
    // even on config or destination mismatch, and publish only a full read.
    if let Some(queue) =
        receive.filter(|_| plan.offset >= SLOT as u32 && plan.offset.is_multiple_of(SLOT as u32))
    {
        let rc = unsafe { queue(port.device, plan.offset, plan.wire) };
        if rc != 0 {
            return rc;
        }
        if config_error != 0 {
            return config_error;
        }
        if !plan.matches_buffer(offset, dst, len) {
            return INVALID;
        }
        unsafe { (port.copy)(dst.cast(), port.scratch.add(offset as usize).cast(), len) };
        return 0;
    }
    if config_error != 0 || !plan.matches_buffer(offset, dst, len) {
        let rc = if config_error != 0 {
            config_error
        } else {
            INVALID
        };
        return plan.drain_read(port).err().unwrap_or(rc);
    }
    unsafe { plan.transfer(port, offset, dst, len, READ_MS) }
        .err()
        .unwrap_or(0)
}
// The dock routes software vector 129 to its SRAM completion queue.
// Preserve the USB adapter's posted BAR0 and completed config write order.
// The copy engine uses this same bus address to start split reads.
pub(super) const DOCK_CQ_BUS: u64 = 0x0082_200c;
const LEAF_STATUS: u64 = 0xb81010;
const LEAF_SET: u64 = 0xb81210;
const LEAF_CLEAR: u64 = 0xb81410;
const TOP_SET: u64 = 0xb81608;
const TOP_CLEAR: u64 = 0xb81610;
const TRIGGER: u64 = 0xb81640;
const REARM: u64 = 0x88704;
const VECTOR_WAIT_MS: u32 = 100;

#[repr(C)]
#[derive(Default)]
struct VectorState {
    retries: u32,
    armed: bool,
    enabled: bool,
}

struct Bar0Io<'a> {
    port: &'a Port,
    bar: u64,
}

impl Bar0Io<'_> {
    fn post(&self, offset: u64, mut value: u32) -> Result<(), i32> {
        let address = self.bar.checked_add(offset).ok_or(INVALID)?;
        // SAFETY: io is locked and the payload lives through the request.
        status(unsafe { nv_rs_usb_memory(self.port, false, address, &mut value, true) })
    }
    fn enable(&self) -> Result<(), i32> {
        self.post(LEAF_SET, 2)?;
        self.post(TOP_SET, 4)
    }
    fn route(&self, bus: u8, on: bool) -> Result<(), i32> {
        let cfg = |reg, width, mut value| {
            // SAFETY: io is locked and the word is initialized.
            status(unsafe { nv_rs_usb_cfg(self.port, false, bus, reg, &mut value, width, true) })
        };
        if !on {
            self.post(TOP_CLEAR, 4)?;
            return cfg(0x6a, 2, 0x80);
        }
        self.post(TOP_CLEAR, u32::MAX)?;
        self.post(LEAF_CLEAR, u32::MAX)?;
        self.post(LEAF_CLEAR + 4, u32::MAX)?;
        self.post(LEAF_STATUS, 2)?;
        cfg(0x6a, 2, 0x80)?;
        cfg(0x6c, 4, DOCK_CQ_BUS as u32)?;
        cfg(0x70, 4, (DOCK_CQ_BUS >> 32) as u32)?;
        cfg(0x74, 2, 0)?;
        cfg(0x6a, 2, 0x81)?;
        self.enable()
    }
    fn finish_vector(&self, state: &mut VectorState) -> Result<(), i32> {
        // Always try both writes. A failed cleanup requires explicit routing.
        let ack = self.post(LEAF_STATUS, 2);
        let rearm = self.post(REARM, 0);
        if ack.is_err() || rearm.is_err() {
            state.armed = false;
            state.enabled = false;
        }
        ack.and(rearm)
    }
    fn receive(
        &self,
        state: &mut VectorState,
        mut read: impl FnMut(u32) -> Result<(), i32>,
    ) -> Result<(), i32> {
        if state.enabled {
            // A trigger timeout is uncertain. Only a timeout from an
            // empty initial bulk IN permits re-enabling and retriggering.
            self.post(TRIGGER, 129)?;
            match read(VECTOR_WAIT_MS) {
                Err(TIMEOUT) => {
                    state.enabled = false;
                    // Finish the first interrupt before requesting another
                    // delivery. Keep the same F2 arm and the same buffer.
                    self.finish_vector(state)?;
                    state.retries = state.retries.saturating_add(1);
                }
                result => return result,
            }
        }
        self.enable()?;
        state.enabled = true;
        self.post(TRIGGER, 129)?;
        read(READ_MS)
    }
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_vector_route(
    state: &mut VectorState,
    port: &Port,
    bar: u64,
    bus: u8,
    on: bool,
    flush: i32,
) -> i32 {
    state.armed = false;
    state.enabled = false;
    if flush != 0 {
        return flush;
    }
    if let Err(rc) = (Bar0Io { port, bar }).route(bus, on) {
        return rc;
    }
    state.armed = on;
    state.enabled = on;
    0
}

const PROM_START: u64 = 0x300000;
const PROM_LEN: u64 = 0x100000;
const BLOCK: usize = 0x10000;

#[repr(C)]
struct BarCache {
    prom: *mut u8,
    base: u64,
    valid: bool,
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_cache_bytes() -> usize {
    BLOCK
}

impl BarCache {
    // Invalidate before posting. Even a failed stream may have delivered
    // a prefix. A write to the PCFG shadow can change the whole PROM view.
    fn written(&mut self, vector: &mut VectorState, off: u64, n: u64) {
        if dock_overlap(off, n, PROM_START, PROM_LEN) || dock_overlap(off, n, 0x88000, 0x1000) {
            self.valid = false;
        }
        if dock_overlap(off, n, LEAF_CLEAR, 4) || dock_overlap(off, n, TOP_CLEAR, 4) {
            vector.enabled = false;
        }
    }

    unsafe fn prom_word(&mut self, port: &Port, bar: u64, off: u64) -> Result<u32, i32> {
        let base = off & !(BLOCK as u64 - 1);
        if !self.valid || self.base != base {
            self.valid = false;
            // SAFETY: the Linux adapter provides BLOCK bytes under io.
            unsafe {
                port.stream(
                    bar.checked_add(base).ok_or(INVALID)?,
                    self.prom,
                    BLOCK,
                    true,
                )
            }?;
            self.base = base;
            self.valid = true;
        }
        // SAFETY: the whole block was received. Word access is aligned.
        let data = unsafe { core::slice::from_raw_parts(self.prom, BLOCK) };
        Ok(crate::le::idx::u32(data, (off - base) as usize))
    }
}

type Flush = unsafe extern "C" fn(*mut c_void) -> i32;

// Linux holds io. A word is an aligned, possibly uninitialized output
// or a readable u32. A block covers len bytes and never aliases cache.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_bar_access(
    port: &Port,
    bars: &Bars,
    cache: &mut BarCache,
    vector: &mut VectorState,
    slot: i32,
    off: u64,
    buf: *mut u8,
    len: usize,
    word: bool,
    write: bool,
    flush: Flush,
) -> i32 {
    if buf.is_null() || (word && len != 4) {
        return INVALID;
    }
    let real = bar_resource(
        bars,
        slot,
        off,
        len as u64,
        if word { INVALID } else { -34 },
    );
    if real < 0 {
        return real;
    }
    let base = bars.bus[real as usize];
    let Some(address) = base.checked_add(off) else {
        return INVALID;
    };
    if address.checked_add(len as u64).is_none() {
        return INVALID;
    }
    // SAFETY: flush runs synchronously with the same device pinned.
    let rc = unsafe { flush(port.device) };
    if rc != 0 {
        return rc;
    }
    if real == 0 && write {
        cache.written(vector, off, len as u64);
    }
    if !word {
        // SAFETY: stream checks the address and uses a private DMA buffer.
        return unsafe { port.stream(address, buf, len, !write) }
            .err()
            .unwrap_or(0);
    }
    if real == 0 && !write && dock_overlap(off, 4, PROM_START, PROM_LEN) {
        // SAFETY: BAR sizes are powers of two. A BAR reaching the PROM
        // area holds the whole aligned block. Publish only a complete read.
        return match unsafe { cache.prom_word(port, base, off) } {
            Ok(v) => {
                unsafe { buf.cast::<u32>().write(v) };
                0
            }
            Err(rc) => rc,
        };
    }
    // SAFETY: the caller provided an aligned word and flush checked removal.
    unsafe { nv_rs_usb_memory(port, false, address, buf.cast(), write) }
}

// Linux holds pci->access from snapshot through publication, including
// the read that drains a zero operation. The USB mutex nests inside it.
#[repr(C)]
struct Window {
    pci: *mut c_void,
    dev: *mut c_void,
    removed: unsafe extern "C" fn(*mut c_void) -> bool,
    read: unsafe extern "C" fn(*mut c_void, i32, u64, *mut u32) -> i32,
    receive: unsafe extern "C" fn(*mut c_void, i32, u64, *mut u8, usize) -> i32,
    send: unsafe extern "C" fn(*mut c_void, i32, u64, *const u8, usize) -> i32,
    alloc: unsafe extern "C" fn(usize) -> *mut u8,
    release: unsafe extern "C" fn(*const u8),
    size: u64,
    base: u64,
    length: u64,
    res: i32,
    mapped: bool,
}

// Discriminants match nv_rs_usb_wc_kind in pci_adapter.c.
#[derive(Clone, Copy, PartialEq)]
enum WindowOp {
    Words,
    Fill,
    Vram,
    Sysmem,
    Read,
    Receive,
    Zero,
    Map,
}

impl Window {
    fn present(&self) -> Result<(), i32> {
        if unsafe { (self.removed)(self.pci) } {
            Err(ENODEV)
        } else {
            Ok(())
        }
    }

    fn read_word(&self, at: u64) -> Result<u32, i32> {
        self.present()?;
        let mut word = 0;
        status(unsafe { (self.read)(self.dev, self.res, at, &mut word) })?;
        Ok(word)
    }

    fn start(&self, op: WindowOp, rel: u64, bytes: u64) -> Result<u64, i32> {
        self.present()?;
        let absolute = match op {
            WindowOp::Map if self.mapped => return Err(-16),
            WindowOp::Map | WindowOp::Zero => rel,
            _ if !self.mapped => return Err(ENODEV),
            _ if rel > self.length || bytes > self.length - rel => return Err(-34),
            _ => self.base.checked_add(rel).ok_or(-34)?,
        };
        if absolute > self.size || bytes > self.size - absolute {
            return Err(-6);
        }
        Ok(absolute)
    }

    // SAFETY: the caller supplies the requested kernel buffer, or an
    // aligned array of one DMA address per Sysmem entry. No pointer escapes.
    unsafe fn transfer(
        &mut self,
        op: WindowOp,
        rel: u64,
        bytes: u64,
        buf: *mut u8,
        [value, step, flags]: [u64; 3],
    ) -> Result<(), i32> {
        use WindowOp::*;
        let mask = match op {
            Map => 4095,
            Vram | Sysmem => 7,
            Read if bytes == 8 => 7,
            _ => 3,
        };
        if (rel | bytes) & mask != 0
            || (op == Map && bytes == 0)
            || (op == Read && !matches!(bytes, 4 | 8))
            || (matches!(op, Words | Read | Receive | Sysmem)
                && (buf.is_null() || bytes > isize::MAX as u64))
        {
            return Err(INVALID);
        }
        let offset = self.start(op, rel, bytes)?;
        match op {
            Map => {
                self.base = offset;
                self.length = bytes;
                self.mapped = true;
                return Ok(());
            }
            Read if bytes == 8 => {
                let lo = self.read_word(offset)?;
                let hi = self.read_word(offset + 4)?;
                unsafe {
                    buf.cast::<u64>()
                        .write(u64::from(lo) | (u64::from(hi) << 32))
                };
                return Ok(());
            }
            _ if bytes == 0 => return Ok(()),
            // The four-byte BAR1 semaphore is in video memory. Use the same
            // exact-length bulk completion as block reads to save a control IN.
            Read | Receive => {
                return status(unsafe {
                    (self.receive)(self.dev, self.res, offset, buf, bytes as usize)
                })
            }
            Vram if step
                .checked_mul(bytes / 8 - 1)
                .and_then(|n| value.checked_add(n))
                .is_none() =>
            {
                return Err(INVALID)
            }
            _ => {}
        }

        // Raw words already have the wire format. Port::chunk copies
        // them directly into the USB DMA buffer, including vmalloc input.
        let capacity = bytes.min(BLOCK as u64) as usize;
        let scratch = if op == Words {
            core::ptr::null_mut()
        } else {
            let p = unsafe { (self.alloc)(capacity) };
            if p.is_null() {
                return Err(-12);
            }
            if matches!(op, Zero | Fill) {
                unsafe {
                    repeat_word(
                        p.cast(),
                        capacity / 4,
                        if op == Zero { 0 } else { value as u32 },
                    )
                };
            }
            p
        };
        let result = bar_blocks(offset, bytes, |at, n| {
            self.present()?;
            let done = at - offset;
            let source = if op == Words {
                unsafe { buf.add(done as usize) }
            } else {
                if matches!(op, Vram | Sysmem) {
                    for i in 0..n / 8 {
                        let q = done / 8 + i as u64;
                        let pa = if op == Vram {
                            value + q * step
                        } else {
                            unsafe { buf.cast::<u64>().add(q as usize).read() }
                        };
                        // Preserve the existing low/high word layout.
                        let pte = (pa >> 4) | flags;
                        unsafe {
                            let dst = scratch.cast::<u32>().add(2 * i);
                            dst.write(pte as u32);
                            dst.add(1).write((pte >> 32) as u32);
                        }
                    }
                }
                scratch
            };
            status(unsafe { (self.send)(self.dev, self.res, at, source, n) })
        });
        if !scratch.is_null() {
            unsafe { (self.release)(scratch) };
        }
        result?;
        if op == Zero {
            self.read_word(offset + (bytes - 4))?;
        }
        Ok(())
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_window(
    window: &mut Window,
    kind: u32,
    rel: u64,
    bytes: u64,
    buf: *mut u8,
    value: u64,
    step: u64,
    flags: u64,
) -> i32 {
    use WindowOp::*;
    const OPS: [WindowOp; 8] = [Words, Fill, Vram, Sysmem, Read, Receive, Zero, Map];
    let Some(&op) = OPS.get(kind as usize) else {
        return INVALID;
    };
    unsafe { window.transfer(op, rel, bytes, buf, [value, step, flags]) }
        .err()
        .unwrap_or(0)
}

// Both callers preflight the complete span before the first write.
fn bar_blocks(
    offset: u64,
    bytes: u64,
    mut send: impl FnMut(u64, usize) -> Result<(), i32>,
) -> Result<(), i32> {
    let mut done = 0;
    while done < bytes {
        let n = (bytes - done).min(BLOCK as u64);
        send(offset + done, n as usize)?;
        done += n;
    }
    Ok(())
}

pub(super) unsafe fn repeat_word(buf: *mut u32, count: usize, value: u32) {
    for i in 0..count {
        unsafe { buf.add(i).write_volatile(value) };
    }
}

// Hold the PCI access lock for the fill. The adapter takes the USB
// mutex independently for each chunk so other transfers can progress.
fn fill_bar(
    offset: u64,
    value: u32,
    count: u32,
    mut send: impl FnMut(u64, usize) -> i32,
    mut read: impl FnMut(u64) -> Result<u32, i32>,
) -> Result<(), i32> {
    if offset & 3 != 0 {
        return Err(INVALID);
    }
    let bytes = u64::from(count) * 4;
    let end = offset.checked_add(bytes).ok_or(INVALID)?;
    if count == 0 {
        return Ok(());
    }
    bar_blocks(offset, bytes, |at, n| status(send(at, n)))?;
    // A transport error or a bad readback cannot establish how much
    // reached the device. Never issue a second series of posted writes.
    if read(offset)? != value || (count > 1 && read(end - 4)? != value) {
        return Err(IO);
    }
    Ok(())
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_fill32(
    device: *mut c_void,
    offset: u64,
    value: u32,
    count: u32,
    buf: *mut u32,
    send: unsafe extern "C" fn(*mut c_void, i32, u64, *const u8, usize) -> i32,
    read: unsafe extern "C" fn(*mut c_void, i32, u64, *mut u32) -> i32,
) -> i32 {
    if count != 0 && buf.is_null() {
        return -12;
    }
    // SAFETY: the caller provides BLOCK bytes, aligned for u32.
    unsafe { repeat_word(buf, (count as usize).min(BLOCK / 4), value) };
    fill_bar(
        offset,
        value,
        count,
        |at, n| unsafe { send(device, 0, at, buf.cast(), n) },
        |at| {
            let mut word = 0;
            status(unsafe { read(device, 0, at, &mut word) })?;
            Ok(word)
        },
    )
    .err()
    .unwrap_or(0)
}

// SAFETY: the adapter holds sram_rd and io from planning to completion.
// The validated plan and destination cover the original read.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_vector_read(
    state: &mut VectorState,
    port: &Port,
    bar: u64,
    offset: u32,
    dst: *mut u8,
    len: usize,
    flush: Flush,
    arm: Arm,
    stop: unsafe extern "C" fn(*mut c_void, i32),
) -> i32 {
    let Some(plan) = Plan::new(offset, len, true) else {
        return INVALID;
    };
    if !state.armed || dst.is_null() {
        return INVALID;
    }
    let io = Bar0Io { port, bar };
    // SAFETY: Linux pins the device and serializes both callbacks.
    let rc = unsafe { flush(port.device) };
    if rc != 0 {
        return rc;
    }
    let result = unsafe { plan.arm(port.device, arm) }.and_then(|_| {
        // A vector read owns the whole DMA buffer under io. Keep the
        // previous host queue intact through partial transfers and cleanup.
        const _: () = assert!(SRAM <= STREAM);
        io.receive(state, |wait| {
            port.bulk_exact(true, plan.wire as usize, wait, true)
        })
    });
    // Failed cleanup before a retry already invalidated the route.
    let cleanup = if state.armed {
        io.finish_vector(state)
    } else {
        Ok(())
    };
    match result.and(cleanup) {
        Ok(()) => {
            // SAFETY: cleanup uses the separate control buffer. Plan::new
            // checked offset + len against the received, sector-rounded span.
            unsafe { (port.copy)(dst.cast(), port.scratch.add(offset as usize).cast(), len) };
            0
        }
        Err(rc) => {
            // An F2 arm was attempted. Even an empty final timeout
            // cannot rule out a late completion on the shared IN. Latch
            // the first error under both locks before any other arm.
            unsafe { stop(port.device, rc) };
            rc
        }
    }
}

type FlightIo = unsafe extern "C" fn(*mut c_void, u32, u32) -> i32;

// Linux retains the I/O mutex and the URB through the callback. Only
// prepare the inactive DMA half while the other one is in flight.
#[repr(C)]
struct PipeOps {
    list: unsafe extern "C" fn(*mut c_void, u8, u8) -> i32,
    port: *const Port,
    flight: *mut c_void,
    arm: Arm,
    xdata: unsafe extern "C" fn(*mut c_void, u16, *mut u8) -> i32,
    send: FlightIo,
    reap: unsafe extern "C" fn(*mut c_void) -> i32,
    second: *mut c_void,
    control: unsafe extern "C" fn(*mut c_void, u8, u8) -> i32,
    cancel: unsafe extern "C" fn(*mut c_void),
    depth: u8,
    prepare: bool,
    dispatch: unsafe extern "C" fn(*mut c_void, u8, u8) -> i32,
    bars: *const Bars,
    window: u64,
    length: u64,
    pub receive: Option<FlightIo>,
    sample: Option<unsafe extern "C" fn(*mut c_void, u8, u8) -> i32>,
    sample_receive: Option<FlightIo>,
    sample_base: u64,
    sample_length: u64,
    postlude: bool,
    poll_release: bool,
    compact: Option<unsafe extern "C" fn(*mut c_void, u8, u8) -> i32>,
    retain: Option<unsafe extern "C" fn(*mut c_void, u8)>,
}

pub(crate) const HALF: usize = 10 * SLOT;
#[cfg(test)]
pub(crate) const PAYLOAD: usize = HALF - 512;
pub(crate) const PIPE_MAX: usize = 32;
pub(crate) const FENCE_BUS: u64 = 0x820800;
const FENCE_XDATA: u16 = 0xa800;
// The last page is separate from the preload, both refill halves and
// the command. No CPU access to the receipt until its IN has retired.
const RECEIPT_AT: usize = STREAM - 4096;
const RECEIPT_BYTES: usize = 16;
const _: () = assert!(2 * HALF + PACKET <= RECEIPT_AT && RECEIPT_AT + RECEIPT_BYTES <= STREAM);
pub(super) const COMMAND_WORDS: usize = 26;
pub(super) const PUSH_WORDS: usize = PIPE_MAX * COMMAND_WORDS;
const PACKET: usize = 64 + PUSH_WORDS * 4;
#[cfg(test)]
pub(super) const GROUP: usize = PAYLOAD * PIPE_MAX;

// Compact form (PIPE feature 32): pack only the command records. The ordered list, if present,
// is already validated by encode_postlude and stays byte-for-byte intact.
fn compact_packet(packet: &mut [u32], count: usize, list_bytes: usize) -> Option<usize> {
    const HEADER: usize = 16;
    const SECOND: usize = HEADER + COMMAND_WORDS;
    if !(4..=PIPE_MAX).contains(&count)
        || list_bytes > POSTLUDE_BYTES
        || !list_bytes.is_multiple_of(4)
    {
        return None;
    }
    let end = HEADER + count * COMMAND_WORDS;
    if packet.len() != end + list_bytes / 4 {
        return None;
    }
    let header = packet[HEADER - 1];
    let mode = if list_bytes == 0 { 4 } else { 5 };
    if header & 0xff00ffff != ((count as u32) << 24) | (mode << 8) | 0x53 {
        return None;
    }

    let mut mask = 0u32;
    for record in packet[SECOND..end].as_chunks::<COMMAND_WORDS>().0 {
        for (i, &word) in record.iter().enumerate() {
            if word != packet[HEADER + i] {
                mask |= 1 << i;
            }
        }
    }
    let words = SECOND + 1 + (count - 1) * mask.count_ones() as usize + list_bytes / 4;
    if words > LIST_WORDS || words >= packet.len() {
        return None;
    }

    // Carry the extra mask word through the stream. Each kept source
    // is read before storing its predecessor and dst never exceeds src.
    // The size check above leaves space for the final carried word.
    let mut carry = mask;
    let mut dst = HEADER;
    for src in HEADER..packet.len() {
        if (SECOND..end).contains(&src) && mask & (1 << ((src - SECOND) % COMMAND_WORDS)) == 0 {
            continue;
        }
        let word = packet[src];
        packet[dst] = carry;
        carry = word;
        dst += 1;
    }
    packet[dst] = carry;
    packet[HEADER - 1] = header | (2 << 8);
    Some(words * 4)
}

pub(super) struct Geometry {
    pub half: usize,
    pub payload: usize,
    pub group: usize,
}

fn layout(slots: usize) -> Geometry {
    let half = slots * SLOT;
    let payload = half - 512;
    Geometry {
        half,
        payload,
        group: payload * PIPE_MAX,
    }
}

// Probe bounds the read-only module option before publishing the bus.
// The two marker mappings stay fixed for the lifetime of the channel.
pub(super) fn geometry() -> Geometry {
    #[cfg(not(test))]
    unsafe {
        unsafe extern "C" {
            fn nv_rs_usb_half_slots() -> u32;
        }
        layout(nv_rs_usb_half_slots() as usize)
    }
    #[cfg(test)]
    layout(10)
}

#[test]
fn stream_slot_bounds() {
    for slots in 6..=10 {
        let g = layout(slots);
        assert!(2 * g.half + PACKET <= RECEIPT_AT);
        assert_eq!(g.group, (slots * SLOT - 512) * PIPE_MAX);
        assert_eq!(g.half % 4096, 0);
    }
}

type PacketEncoder<'a> = dyn FnMut(u8, u64, u64, u64, &mut [u32]) -> Result<(), i32> + 'a;
pub(super) struct Dispatch<'a, 'p> {
    pub postlude: Option<&'a mut Postlude<'p>>,
    pub pb: u64,
    pub userd: u64,
    pub bell: u32,
    pub groups: u8,
    pub span: usize,
    pub tag: u8,
    pub src: *const u8,
    pub now: extern "C" fn() -> u64,
    pub published: u8,
    pub completed: u8,
    pub encode: &'a mut PacketEncoder<'a>,
}

// Every chunk except the last advances the one-byte dock fence.
pub(super) fn dispatch_fence(base: u8, chunks: usize, groups: u8) -> u8 {
    base.wrapping_add(groups.wrapping_mul(chunks as u8 - 1))
}

pub(super) fn dispatch_addr(out: &mut [u32], at: usize, addr: u64) {
    // ASM2464 B218..B21F: most significant byte first within each dword.
    out[at] = (addr as u32).swap_bytes();
    out[at + 1] = ((addr >> 32) as u32).swap_bytes();
}

/// Ordered posted writes. Addresses are relative to the mapped BAR,
/// never raw bus addresses from the caller.
#[derive(Clone, Copy)]
pub(super) struct Segment<'a> {
    pub bar: usize,
    pub offset: u64,
    pub data: &'a [u32],
}
pub(super) struct Submission<'a> {
    pub suffix: Option<Segment<'a>>,
    pub tag: u8,
    pub writes: &'a [Segment<'a>],
}

// None on success means use a normal peek. Even a matching reply
// reports only a BAR1 observation, never evidence of GPU completion.
pub(super) struct SampleSubmission<'a> {
    pub list: Submission<'a>,
    pub offset: u64,
    pub value: Option<[u32; 4]>,
}

pub(super) struct Postlude<'a> {
    pub target: u32,
    pub job: SampleSubmission<'a>,
    pub published: bool,
}

const POSTLUDE_BYTES: usize = 240;
const SAMPLE_BYTES: usize = 24;
const _: () = assert!(
    2 * HALF + PACKET + LIST_WORDS * 4 <= RECEIPT_AT
        && RECEIPT_AT + RECEIPT_BYTES + SAMPLE_BYTES <= STREAM
);

// The firmware accepts the list only in the unused end of the last command
// packet. A command ending exactly on a boundary has no room.
pub(super) fn postlude_fits(job: &SampleSubmission<'_>, chunks: usize) -> bool {
    let list = &job.list;
    if !(4..=PIPE_MAX).contains(&chunks)
        || list.suffix.is_some()
        || !(1..=16).contains(&list.writes.len())
    {
        return false;
    }
    let command = 64 + chunks * COMMAND_WORDS * 4;
    let room = (command.next_multiple_of(1024) - command).min(POSTLUDE_BYTES);
    let mut words = LIST_WORDS - list_capacity(list.writes.len()) + 3;
    for w in list.writes {
        if w.data.is_empty() || w.data.len() > (room / 4).saturating_sub(words) {
            return false;
        }
        words += w.data.len();
    }
    true
}

#[derive(Clone, Copy)]
struct Observation {
    header: u32,
    cookie: u32,
}
impl Observation {
    fn decode(&self, reply: &[u8]) -> Result<Option<[u32; 4]>, i32> {
        use crate::le::idx::u32 as word;
        let hdr = word(reply, 0);
        if hdr & !0x8000 != self.header || word(reply, 4) != self.cookie {
            return Err(IO);
        }
        // Version 0x82 means the two reads on the dock disagreed.
        Ok((hdr & 0x8000 == 0).then(|| {
            [
                word(reply, 8),
                word(reply, 12),
                word(reply, 16),
                word(reply, 20),
            ]
        }))
    }
}

// The firmware handles one 1024-byte OUT packet per list request before it
// returns endpoint ownership.
const LIST_WORDS: usize = 1024 / 4;
pub(super) const fn list_capacity(count: usize) -> usize {
    LIST_WORDS - (1 + 3 * count)
}

impl PipeOps {
    fn encode_list(
        &self,
        job: &Submission<'_>,
        out: &mut [u32],
        absolute: bool,
    ) -> Result<u32, i32> {
        let count = job.writes.len();
        if !(1..=16).contains(&count) || out.len() < LIST_WORDS {
            return Err(INVALID);
        }
        out[0] = 0x153 | (u32::from(job.tag) << 16) | ((count as u32) << 24);
        let mut at = LIST_WORDS - list_capacity(count);
        for (i, w) in job.writes.iter().enumerate() {
            if w.bar > 1 || w.data.is_empty() || w.data.len() > LIST_WORDS - at {
                return Err(INVALID);
            }
            let bytes = (w.data.len() * 4) as u64;
            let addr = if absolute {
                self.bar_address(w.bar, w.offset, bytes)?
            } else {
                self.mapped(w.bar, w.offset, bytes)?
            };
            if addr & 3 != 0 {
                return Err(INVALID);
            }
            let h = 1 + i * 3;
            dispatch_addr(out, h, addr);
            out[h + 2] = w.data.len() as u32 | (u32::from(memory_format(addr, true)) << 16);
            for &word in w.data {
                unsafe { out.as_mut_ptr().add(at).write_volatile(word) };
                at += 1;
            }
        }
        Ok((at * 4) as u32)
    }

    fn append_sample(packet: &mut [u32], bytes: u32, addr: u64) -> Result<Observation, i32> {
        use core::sync::atomic::{AtomicU32, Ordering};
        static COOKIE: AtomicU32 = AtomicU32::new(1);
        if addr & 3 != 0 {
            return Err(INVALID);
        }
        let cookie = COOKIE.fetch_add(1, Ordering::Relaxed);
        let end = bytes as usize / 4;
        packet[0] = (packet[0] & !0xff00) | 0x200;
        dispatch_addr(packet, end, addr);
        packet[end + 2] = cookie;
        Ok(Observation {
            cookie,
            header: packet[0],
        })
    }

    unsafe fn post_list(
        &self,
        job: &Submission<'_>,
        sample_at: Option<u64>,
    ) -> Result<Option<[u32; 4]>, i32> {
        let port = unsafe { &*self.port };
        let offset = if job.suffix.is_some() { 4096 } else { 0 };
        let packet = unsafe {
            core::slice::from_raw_parts_mut(port.scratch.add(offset).cast::<u32>(), LIST_WORDS)
        };
        let mut bytes = self.encode_list(job, packet, false)?;
        let mut command_fn = self.list;
        // Decide before the first transfer. A full packet or F2-owned IN
        // still admits the ordinary list, with its control completion.
        let sample = if let (Some(at), Some(control), Some(receive)) =
            (sample_at, self.sample, self.sample_receive)
            && self.depth == 2
            && bytes as usize + 12 <= LIST_WORDS * 4
        {
            // Queue writes are absolute BAR1 offsets. Mirror samples
            // are relative to the live WC mapping under PCI access.
            if self.window != 0
                || !matches!(at.checked_add(16),Some(end) if end<=self.sample_length)
            {
                return Err(INVALID);
            }
            let addr = self.mapped(1, self.sample_base.checked_add(at).ok_or(INVALID)?, 16)?;
            let expected = Self::append_sample(packet, bytes, addr)?;
            bytes += 12;
            command_fn = control;
            Some((receive, expected))
        } else {
            None
        };
        if let Some(tail) = &job.suffix {
            let n = core::mem::size_of_val(tail.data);
            if tail.bar != 1 || n == 0 || n > offset {
                return Err(INVALID);
            }
            let address = self.mapped(1, tail.offset, n as u64)?;
            // SAFETY: [0,n) is disjoint from the validated list at offset.
            // Port::stream only reads the source on OUT and waits for completion.
            unsafe { port.stream(address, tail.data.as_ptr().cast_mut().cast(), n, false) }?;
        }
        let command = |n| unsafe { command_fn(port.device, n, job.tag) };
        let send = || {
            match command(job.writes.len() as u8) {
                9 => (),
                rc if rc < 0 => return Err(rc),
                _ => return Err(IO),
            }
            status(unsafe { (self.send)(self.flight, offset as u32, bytes) })?;
            if let Some((receive, expected)) = sample {
                let reply =
                    unsafe { self.retire_reply(receive, self.flight, self.second, SAMPLE_BYTES) }?;
                return expected.decode(reply);
            }
            status(unsafe { (self.reap)(self.flight) })?;
            for _ in 0..8 {
                match command(0) {
                    4 => return Ok(None),
                    9 => (),
                    rc if rc < 0 => return Err(rc),
                    _ => return Err(IO),
                }
            }
            Err(TIMEOUT)
        };
        let result = send();
        if result.is_err() {
            unsafe { (self.cancel)(self.flight) };
            if sample.is_some() {
                unsafe { (self.cancel)(self.second) };
            }
            // Delivery can be ambiguous. Never retry even after an idle reply.
            if command(255) != 0 || sample.is_some() {
                return Err(super::usb_dock_recovery::ESHUTDOWN);
            }
        }
        result
    }
}

pub(super) unsafe extern "C" fn drive_sample(ctx: *mut c_void, ops: *mut c_void) -> i32 {
    let job = unsafe { &mut *ctx.cast::<SampleSubmission>() };
    job.value = None;
    match unsafe { (&*ops.cast::<PipeOps>()).post_list(&job.list, Some(job.offset)) } {
        Ok(value) => {
            job.value = value;
            0
        }
        Err(rc) => rc,
    }
}

pub(super) unsafe extern "C" fn drive_list(ctx: *mut c_void, ops: *mut c_void) -> i32 {
    unsafe { (&*ops.cast::<PipeOps>()).post_list(&*ctx.cast::<Submission>(), None) }
        .err()
        .unwrap_or(0)
}

impl PipeOps {
    fn mapped(&self, bar: usize, rel: u64, bytes: u64) -> Result<u64, i32> {
        let offset = if bar == 1 {
            if rel > self.length || bytes > self.length - rel {
                return Err(INVALID);
            }
            self.window.checked_add(rel).ok_or(INVALID)?
        } else {
            rel
        };
        self.bar_address(bar, offset, bytes)
    }

    fn bar_address(&self, bar: usize, offset: u64, bytes: u64) -> Result<u64, i32> {
        // SAFETY: Linux holds both the PCI window and dock mutex.
        let bars = unsafe { self.bars.as_ref() }.ok_or(INVALID)?;
        let res = bar_resource(
            bars,
            (bar * super::usb_dock_config::VIRTUAL_BAR_SLOTS) as i32,
            offset,
            bytes,
            INVALID,
        );
        let addr = bars
            .bus
            .get(res as usize)
            .and_then(|b| b.checked_add(offset))
            .ok_or(INVALID)?;
        let end = addr.checked_add(bytes - 1).ok_or(INVALID)?;
        if (addr >> 32 != 0) != (bar == 1) || addr >> 32 != end >> 32 {
            return Err(INVALID);
        }
        Ok(addr)
    }

    // The IN slot is idle and disjoint from the queued OUT. The caller
    // consumes the reply before any other use of scratch under the mutex.
    unsafe fn retire_reply(
        &self,
        receive: FlightIo,
        last: *mut c_void,
        prior: *mut c_void,
        bytes: usize,
    ) -> Result<&[u8], i32> {
        let ptr = unsafe { (*self.port).scratch.add(RECEIPT_AT) };
        crate::le::idx::zero(unsafe { core::slice::from_raw_parts_mut(ptr, bytes) });
        status(unsafe { receive(prior, RECEIPT_AT as u32, bytes as u32) })?;
        status(unsafe { (self.reap)(last) })?;
        status(unsafe { (self.reap)(prior) })?;
        Ok(unsafe { core::slice::from_raw_parts(ptr, bytes) })
    }

    fn flights(&self) -> [*mut c_void; 2] {
        [self.flight, self.second]
    }

    fn retain_session(&self, mode: u8) -> bool {
        mode == 8 && self.retain.is_some()
    }

    unsafe fn retire_tagged(
        &self,
        receive: FlightIo,
        tag: u8,
        count: usize,
        release: u32,
        sample: Option<&Observation>,
        mode: u8,
    ) -> Result<Option<[u32; 4]>, i32> {
        // The last OUT is still queued. Reuse only its retired predecessor.
        let slots = self.flights();
        let prior = slots[count & 1];
        let last = slots[(count - 1) & 1];
        status(unsafe { (self.reap)(prior) })?;
        let bytes = if sample.is_some() {
            RECEIPT_BYTES + SAMPLE_BYTES
        } else {
            RECEIPT_BYTES
        };
        let reply = unsafe { self.retire_reply(receive, last, prior, bytes) }?;
        // Linux rejects short transfers. Compare the entire record, including
        // reserved bytes and the GPU's release sequence, before reusing SRAM.
        let mut expected = [
            0x53,
            mode,
            tag,
            count as u8,
            4,
            1,
            1,
            dispatch_fence(tag, count, 1),
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        crate::le::idx::put_u32(&mut expected, 8, release);
        if sample.is_some() {
            expected[12] = 4;
            expected[13] = u8::from(self.retain_session(mode));
        }
        if !crate::le::idx::eq(&reply[..RECEIPT_BYTES], &expected) {
            return Err(super::usb_dock_recovery::ESHUTDOWN);
        }
        match sample {
            Some(expected) => expected
                .decode(&reply[RECEIPT_BYTES..])
                .map_err(|_| super::usb_dock_recovery::ESHUTDOWN),
            None => Ok(None),
        }
    }

    // Validate queue offsets against BAR resources directly. The dispatch
    // scrub and sample addresses are both relative to the locked WC map.
    unsafe fn encode_postlude(
        &self,
        job: &SampleSubmission<'_>,
        count: usize,
        tag: u8,
        out: *mut u32,
    ) -> Option<(u32, Observation)> {
        if !postlude_fits(job, count) {
            return None;
        }
        let addr = self.mapped(1, job.offset, 16).ok()?;
        // The dispatch command is still private. The list sits immediately
        // after the exact CE bytes and cannot overlap either refill.
        let packet = unsafe { core::slice::from_raw_parts_mut(out, LIST_WORDS) };
        let bytes = self.encode_list(&job.list, packet, true).ok()?;
        packet[0] = (packet[0] & !0xff0000) | (u32::from(tag) << 16);
        Some((bytes + 12, Self::append_sample(packet, bytes, addr).ok()?))
    }

    unsafe fn dispatch_groups(&self, job: &mut Dispatch<'_, '_>) -> Result<(), i32> {
        let geom = geometry();
        use super::usb_dock_recovery::ESHUTDOWN;
        let count = job.span.div_ceil(geom.payload);
        if !(4..=PIPE_MAX).contains(&count)
            || (job.span != geom.group && job.groups != 1)
            || self.depth != 2
            || !(1..=254).contains(&job.groups)
            || job.src.is_null()
        {
            return Err(INVALID);
        }
        let pb = self.mapped(1, job.pb, 0x3004)?;
        let userd = self.mapped(1, job.userd, 4)?;
        let bell = self.mapped(0, u64::from(job.bell), 4)?;
        let port = unsafe { &*self.port };
        let slots = self.flights();

        let mut batch = PipeData {
            span: job.span,
            ahead: None,
            direct: job.src,
            wire: job.src,
            count,
            offset: 0x14000,
            base: job.tag,
            now: job.now,
        };
        let receive = self.receive.filter(|_| job.groups == 1);
        let ptr = unsafe { port.scratch.add(2 * geom.half) }.cast::<u32>();
        let words = 16 + count * COMMAND_WORDS;
        let mut bytes = (words * 4) as u32;
        // A missing capability, occupied IN or non-fitting list leaves
        // publication with the caller. Decide before arming the dispatch request.
        let mut observation = None;
        if let Some(post) = job.postlude.as_deref_mut() {
            if post.published {
                return Err(INVALID);
            }
            post.job.value = None;
            if self.postlude
                && receive.is_some()
                && let Some((n, expected)) =
                    unsafe { self.encode_postlude(&post.job, count, job.tag, ptr.add(words)) }
            {
                observation = Some(expected);
                bytes += n;
            }
        }
        // Encode once. The encoder advances a private PUT and sequence.
        // If compression does not fit, arm the original wire format.
        let mut encode = |group| -> Result<u32, i32> {
            let packet = unsafe { core::slice::from_raw_parts_mut(ptr, words) };
            (job.encode)(group, pb, userd, bell, packet)?;
            if receive.is_some() {
                let mode = if observation.is_some() { 5 } else { 4 };
                packet[15] = (packet[15] & 0x00ff00ff) | (mode << 8) | ((count as u32) << 24);
            }
            Ok(packet[14])
        };
        let mut request = self.dispatch;
        let mut mode = if observation.is_some() { 5 } else { 4 };
        let mut ready = None;
        if let Some(start) = self.compact.filter(|_| receive.is_some()) {
            ready = Some(encode(0)?);
            let packet = unsafe { core::slice::from_raw_parts_mut(ptr, bytes as usize / 4) };
            if let Some(len) = compact_packet(packet, count, bytes as usize - words * 4) {
                bytes = len as u32;
                request = start;
                mode += 2;
                // The codec only shrinks a packet. Keep v7 if the
                // additional word cannot fit in this single OUT.
                if self.poll_release
                    && mode == 7
                    && len <= 1020
                    && let Some(post) = job.postlude.as_ref()
                {
                    packet[len / 4] = post.target;
                    mode = 8;
                    if self.retain_session(mode) {
                        packet[16] |= 1 << 31;
                    }
                    packet[15] = (packet[15] & !0xff00) | (u32::from(mode) << 8);
                    bytes += 4;
                }
            }
        }
        let compact = mode >= 6;
        let control = |n| unsafe { request(port.device, n, job.tag) };
        let mut queued = 0;
        let mut run = || {
            match control(job.groups) {
                state if state == if compact { 7 } else { 2 } => (),
                rc if rc < 0 => return Err(rc),
                _ => return Err(IO),
            }
            for group in 0..job.groups {
                // Both flights must be retired before staging the next preload.
                batch.direct = unsafe { job.src.add(group as usize * geom.group) };
                unsafe {
                    self.stage(&batch, 0);
                    self.stage(&batch, 1);
                }
                // Slot zero always owns both preload halves. Retire it
                // before overwriting either half even when sent second.
                let command =
                    || status(unsafe { (self.send)(slots[1], (2 * geom.half) as u32, bytes) });
                if compact {
                    command()?;
                }
                status(unsafe { (self.send)(slots[0], 0, (2 * geom.half) as u32) })?;
                let release = match ready {
                    Some(value) => value,
                    None => encode(group)?,
                };
                if !compact {
                    command()?;
                }
                queued = group + 1;
                for index in 2..count {
                    let slot = slots[index & 1];
                    status(unsafe { (self.reap)(slot) })?;
                    let at = unsafe { self.stage(&batch, index) };
                    status(unsafe { (self.send)(slot, at, geom.half as u32) })?;
                }
                if let Some(receive) = receive {
                    let value = unsafe {
                        self.retire_tagged(
                            receive,
                            job.tag,
                            count,
                            release,
                            observation.as_ref(),
                            mode,
                        )
                    }?;
                    if observation.is_some()
                        && let Some(post) = job.postlude.as_deref_mut()
                    {
                        // Publish endpoint ownership only for a verified receipt.
                        if self.retain_session(mode)
                            && let Some(retain) = self.retain
                        {
                            unsafe { retain(port.device, dispatch_fence(job.tag, count, 1)) };
                        }
                        post.job.value = value;
                        post.published = true;
                    }
                    return Ok(());
                }
                for slot in slots {
                    status(unsafe { (self.reap)(slot) })?;
                }
            }
            let start = (job.now)();
            // The firmware still processes the final marker when OUT retires. Give it
            // one microframe before querying. Only a tagged reply retires the job.
            super::ga10x_gsp::sleep_us(125);
            loop {
                let rc = control(0);
                if rc < 0 {
                    return Err(rc);
                }
                match rc & 255 {
                    4 if rc >> 8 == i32::from(job.groups) * 257 => return Ok(()),
                    1..=3 | 7..=8 if (job.now)().wrapping_sub(start) < 100_000_000 => (),
                    1..=3 | 7..=8 => return Err(TIMEOUT),
                    _ => return Err(IO),
                }
            }
        };
        let result = run();
        if result.is_err() {
            for slot in slots {
                unsafe { (self.cancel)(slot) };
            }
            let rc = control(255);
            if rc < 0 || rc & 255 != 0 {
                return Err(ESHUTDOWN);
            }
            job.published = (rc >> 8) as u8;
            job.completed = (rc >> 16) as u8;
            // The dock increments completed before arming IN. Only a
            // confirmed pending publication can safely use the marker drain.
            if (receive.is_some() && (job.published, job.completed) != (1, 0))
                || job.published > queued
                || job.completed > job.published
                || job.published - job.completed > 1
            {
                return Err(ESHUTDOWN);
            }
        } else {
            job.published = job.groups;
            job.completed = job.groups;
        }
        result
    }
}

pub(super) unsafe extern "C" fn drive_dispatch(ctx: *mut c_void, ops: *mut c_void) -> i32 {
    // SAFETY: both objects live through the synchronous adapter callback.
    unsafe { (&*ops.cast::<PipeOps>()).dispatch_groups(&mut *ctx.cast::<Dispatch>()) }
        .err()
        .unwrap_or(0)
}

pub(crate) fn sentinel(index: usize) -> u32 {
    0x51000000 | index as u32
}

pub(crate) struct PipeData<'a> {
    pub span: usize,
    pub ahead: Option<&'a mut dyn FnMut()>,
    pub direct: *const u8,
    pub wire: *const u8,
    pub count: usize,
    pub offset: u32,
    pub base: u8,
    pub now: extern "C" fn() -> u64,
}

// The GPU signals the dock counter after consuming a half. It can only
// be one or two completions ahead of the last half the host reclaimed.
// Reject out-of-range observations rather than accepting a stale wrap.
fn reusable(done: u8, base: u8, index: usize) -> Result<bool, i32> {
    let delta = done.wrapping_sub(base) as usize;
    if delta > index {
        return Err(IO);
    }
    Ok(delta >= index - 1)
}

impl PipeOps {
    // The pinned source remains owned by the caller until both URBs
    // have retired. Never touch a half before reaping its previous URB.
    unsafe fn stage(&self, batch: &PipeData<'_>, index: usize) -> u32 {
        let geom = geometry();
        let port = unsafe { &*self.port };
        let at = (index & 1) * geom.half;
        let dst = unsafe { port.scratch.add(at) };
        if batch.direct.is_null() {
            unsafe {
                (port.copy)(
                    dst.cast(),
                    batch.wire.add(index * geom.half).cast(),
                    geom.half,
                )
            };
        } else {
            let len = (batch.span - index * geom.payload).min(geom.payload);
            unsafe {
                (port.copy)(
                    dst.cast(),
                    batch.direct.add(index * geom.payload).cast(),
                    len,
                )
            };
            let tail = unsafe { core::slice::from_raw_parts_mut(dst.add(len), geom.half - len) };
            crate::le::idx::zero(tail);
            crate::le::idx::put_u32(tail, geom.half - len - 4, sentinel(index));
        }
        at as u32
    }

    unsafe fn stream(&self, batch: &mut PipeData<'_>) -> Result<(), i32> {
        let geom = geometry();
        use super::usb_dock_recovery::ESHUTDOWN;
        if batch.offset != 0x14000 || self.depth > 2 {
            return Err(INVALID);
        }
        let port = unsafe { &*self.port };
        let base = batch.base;
        let control = |count| unsafe { (self.control)(port.device, count, base) };
        let slots = self.flights();
        let depth = usize::from(self.depth);
        let mut run = || {
            // The first two markers are already resident. The dock
            // owns DMA rearming from this point until DONE or CANCEL.
            match control(batch.count as u8) {
                1 => (),
                rc if rc < 0 => return Err(rc),
                _ => return Err(IO),
            }
            for index in 2..batch.count {
                let flight = slots[index % depth];
                status(unsafe { (self.reap)(flight) })?;
                let at = unsafe { self.stage(batch, index) };
                status(unsafe { (self.send)(flight, at, geom.half as u32) })?;
                if self.prepare
                    && index + 1 == 2 + depth
                    && let Some(prepare) = batch.ahead.take()
                {
                    prepare();
                }
            }
            for &flight in &slots[..depth] {
                status(unsafe { (self.reap)(flight) })?;
            }
            let start = (batch.now)();
            loop {
                match control(0) {
                    4 => return Ok(()),
                    1..=3 if (batch.now)().wrapping_sub(start) < 100_000_000 => (),
                    1..=3 => return Err(TIMEOUT),
                    rc if rc < 0 => return Err(rc),
                    _ => return Err(IO),
                }
            }
        };
        let result = run();
        if result.is_err() {
            for &flight in &slots[..depth] {
                unsafe { (self.cancel)(flight) };
            }
            // Never send the recovery markers to an unconfirmed DMA engine.
            if control(255) != 0 {
                return Err(ESHUTDOWN);
            }
        }
        result
    }

    unsafe fn drive(&self, batch: &mut PipeData<'_>) -> Result<(), i32> {
        let geom = geometry();
        if !(2..=PIPE_MAX).contains(&batch.count) || batch.wire.is_null() {
            return Err(INVALID);
        }
        let port = unsafe { &*self.port };
        if batch.count == 2 {
            let begin = (batch.now)();
            loop {
                let mut done = 0;
                status(unsafe { (self.xdata)(port.device, FENCE_XDATA, &mut done) })?;
                if done == batch.base.wrapping_add(1) {
                    return Ok(());
                }
                if (batch.now)().wrapping_sub(begin) > 1_000_000_000 {
                    return Err(TIMEOUT);
                }
            }
        }
        if self.depth != 0 {
            return unsafe { self.stream(batch) };
        }
        for index in 2..batch.count {
            let at = (index & 1) * geom.half;
            let plan = Plan::new(
                batch.offset.checked_add(at as u32).ok_or(INVALID)?,
                geom.half,
                false,
            )
            .ok_or(INVALID)?;
            // The outstanding URB, if any, owns the opposite half.
            unsafe { self.stage(batch, index) };
            let begin = (batch.now)();
            loop {
                let mut done = 0;
                status(unsafe { (self.xdata)(port.device, FENCE_XDATA, &mut done) })?;
                if reusable(done, batch.base, index)? {
                    break;
                }
                if (batch.now)().wrapping_sub(begin) > 1_000_000_000 {
                    return Err(TIMEOUT);
                }
            }
            // One outstanding bulk at most. Do not disturb an active DMA
            // with a new arm. Linux drains even after a failed fence read.
            status(unsafe { (self.reap)(self.flight) })?;
            unsafe { plan.arm(port.device, self.arm) }?;
            status(unsafe { (self.send)(self.flight, at as u32, geom.half as u32) })?;
        }
        status(unsafe { (self.reap)(self.flight) })
    }
}

pub(crate) unsafe extern "C" fn drive_pipe(ctx: *mut c_void, ops: *mut c_void) -> i32 {
    // SAFETY: synchronous nv_rs_usb_dock_pipe supplies both objects.
    unsafe { (&*ops.cast::<PipeOps>()).drive(&mut *ctx.cast::<PipeData>()) }
        .err()
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{vec, vec::Vec};

    #[test]
    fn compact_records() {
        // Vary positions only on the last record. Earlier rows must
        // still supply their unchanged values in ascending mask order.
        for count in 4..=PIPE_MAX {
            for selected in 0..=COMMAND_WORDS {
                for list in [0, 19, 52, 60] {
                    let end = 16 + count * COMMAND_WORDS;
                    let mut packet: Vec<_> = (0..end + list)
                        .map(|i| (i % COMMAND_WORDS) as u32)
                        .collect();
                    let mode = if list == 0 { 4 } else { 5 };
                    packet[15] = ((count as u32) << 24) | 0x00fa0053 | mode << 8;
                    for word in &mut packet[end - selected..end] {
                        *word ^= u32::MAX;
                    }
                    for (i, w) in packet[end..].iter_mut().enumerate() {
                        *w = i as u32 + 100;
                    }
                    let original = packet.clone();
                    let bytes = 172 + 4 * ((count - 1) * selected + list);
                    let result = compact_packet(&mut packet, count, list * 4);
                    if bytes > 1024 || bytes >= 4 * original.len() {
                        assert_eq!(result, None);
                        assert_eq!(packet, original);
                        continue;
                    }
                    assert_eq!(result, Some(bytes));
                    assert_eq!(packet[..15], original[..15]);
                    assert_eq!(packet[15], original[15] + 512);
                    assert_eq!(
                        packet[16],
                        ((1u32 << selected) - 1) << (COMMAND_WORDS - selected)
                    );
                    assert_eq!(&packet[17..43], &original[16..42]);
                    let mut at = 43;
                    for row in original[42..end].as_chunks::<COMMAND_WORDS>().0 {
                        assert_eq!(packet[at..at + selected], row[COMMAND_WORDS - selected..]);
                        at += selected;
                    }
                    assert_eq!(packet[at..bytes / 4], original[end..]);
                }
            }
        }
    }
    #[test]
    fn compact_rejects_bad_envelopes_before_writing() {
        for (n, header, count, list) in [
            (0, 0, 4, 0),
            (120, 0x04fa0353, 4, 0),
            (120, 0x04fa0452, 4, 0),
            (120, 0x05fa0453, 4, 0),
            (120, 0x04fa0553, 4, 0),
            (119, 0x04fa0453, 4, 0),
            (121, 0x04fa0453, 4, 0),
            (121, 0x04fa0553, 4, 5),
            (181, 0x04fa0553, 4, 244),
            (120, 0x04fa0453, usize::MAX, 0),
            (120, 0x04fa0453, 4, usize::MAX),
        ] {
            let mut packet = vec![0; n];
            if n > 15 {
                packet[15] = header;
            }
            let original = packet.clone();
            assert_eq!(compact_packet(&mut packet, count, list), None);
            assert_eq!(packet, original);
        }
    }

    #[test]
    fn queued_download_is_atomic() {
        unsafe extern "C" fn receive(ctx: *mut c_void, split: u32, wire: u32) -> i32 {
            let m = unsafe { &mut *ctx.cast::<Mock>() };
            assert_eq!(split, 81920);
            assert_eq!(wire, 278528);
            m.probes += 1;
            for (i, b) in m.scratch[..wire as usize].iter_mut().enumerate() {
                *b = pattern(i);
            }
            m.flush
        }
        for (go, gone, offset, config, usb, want) in [
            (true, false, 81920, 0, 0, 0),
            (true, false, 81921, 0, 0, INVALID),
            (true, false, 81920, IO, 0, IO),
            (true, false, 81920, 0, TIMEOUT, TIMEOUT),
            (true, false, 81920, 0, IO, IO),
            (false, false, 81920, 0, 0, 0),
            (true, true, 81920, 0, 0, ENODEV),
        ] {
            let mut m = Mock {
                flush: usb,
                ..Default::default()
            };
            let port = m.port();
            let mut buf = vec![0xab; 196608];
            let mut plan = Plan::new(81920, buf.len(), true).unwrap();
            assert_eq!(
                unsafe {
                    nv_rs_usb_sram_finish(
                        &mut plan,
                        &port,
                        offset,
                        buf.as_mut_ptr(),
                        buf.len(),
                        go,
                        gone,
                        config,
                        Some(receive),
                    )
                },
                want
            );
            assert_eq!(plan, Plan::default());
            assert_eq!(m.probes, usize::from(go && !gone));
            assert!(buf.iter().enumerate().all(|(i, &b)| b
                == if go && want == 0 {
                    pattern(i + 81920)
                } else {
                    0xab
                }));
        }
    }

    #[derive(Default)]
    struct Mock {
        headers: Vec<(u8, u8, u64, u32, u16)>,
        response: (u32, u8, u8),
        replies: Vec<usize>,
        probes: usize,
        busy: usize,
        fail_arm: Option<usize>,
        fail_page: Option<usize>,
        image: Option<Vec<u8>>,
        xdata_error: i32,
        expire_probe: bool,
        fail_header: Option<(usize, i32)>,
        flush: i32,
        stopped: Vec<i32>,
        arm: i32,
        arms: Vec<(u16, u16)>,
        calls: Vec<(bool, u32, u32)>,
        fault: Option<(usize, i32, i32)>,
        wire: Vec<u8>,
        scratch: Vec<u8>,
    }
    unsafe extern "C" fn header(
        ctx: *mut c_void,
        fmt: u8,
        mask: u8,
        addr: u64,
        data: u32,
        mode: u16,
    ) -> i32 {
        let io = unsafe { &mut *ctx.cast::<Mock>() };
        io.headers.push((fmt, mask, addr, data, mode));
        io.fail_header
            .filter(|f| f.0 == io.headers.len())
            .map_or(0, |f| f.1)
    }
    unsafe extern "C" fn input(
        ctx: *mut c_void,
        data: *mut u32,
        cpl: *mut u8,
        retry: *mut u8,
    ) -> i32 {
        let io = unsafe { &mut *ctx.cast::<Mock>() };
        io.replies.push(io.calls.len());
        unsafe { (*data, *cpl, *retry) = io.response }
        0
    }
    unsafe extern "C" fn delay() {}
    unsafe extern "C" fn copy(dest: *mut c_void, src: *const c_void, n: usize) {
        unsafe { core::ptr::copy_nonoverlapping(src.cast::<u8>(), dest.cast::<u8>(), n) }
    }
    unsafe extern "C" fn bulk(
        ctx: *mut c_void,
        read: bool,
        n: u32,
        wait: u32,
        got: *mut i32,
    ) -> i32 {
        let io = unsafe { &mut *ctx.cast::<Mock>() };
        io.calls.push((read, n, wait));
        if let Some((_, rc, count)) = io.fault.filter(|f| f.0 == io.calls.len()) {
            unsafe { *got = count };
            return rc;
        }
        let count = n as usize;
        if read {
            let at = io.wire.len();
            for (i, b) in io.scratch[..count].iter_mut().enumerate() {
                *b = pattern(at + i)
            }
            io.wire.resize(at + count, 0);
        } else {
            io.wire.extend_from_slice(&io.scratch[..count]);
        }
        unsafe { *got = n as i32 }
        0
    }
    fn pattern(i: usize) -> u8 {
        (i % 251) as u8
    }
    impl Mock {
        fn port(&mut self) -> Port {
            self.scratch.resize(nv_rs_usb_stream_bytes(), 0xed);
            Port {
                scratch: self.scratch.as_mut_ptr(),
                device: core::ptr::from_mut(self).cast(),
                out: header,
                input,
                bulk,
                delay,
                copy,
            }
        }
    }

    unsafe extern "C" fn flush(ctx: *mut c_void) -> i32 {
        unsafe { (*ctx.cast::<Mock>()).flush }
    }
    unsafe extern "C" fn arm(ctx: *mut c_void, value: u16, index: u16) -> i32 {
        let io = unsafe { &mut *ctx.cast::<Mock>() };
        io.arms.push((value, index));
        if io.fail_arm == Some(io.arms.len()) {
            return ENODEV;
        }
        io.arm
    }
    const BAR: u64 = 0x10000000;
    fn routed() -> VectorState {
        VectorState {
            armed: true,
            enabled: true,
            retries: 0,
        }
    }
    unsafe extern "C" fn stop_io(ctx: *mut c_void, rc: i32) {
        let io = unsafe { &mut *ctx.cast::<Mock>() };
        io.stopped.push(rc);
        io.flush = rc;
    }
    fn read_vector(io: &mut Mock, state: &mut VectorState, dst: &mut [u8]) -> i32 {
        unsafe {
            nv_rs_usb_vector_read(
                state,
                &io.port(),
                BAR,
                0,
                dst.as_mut_ptr(),
                dst.len(),
                flush,
                arm,
                stop_io,
            )
        }
    }
    #[test]
    fn vector_setup_stops_at_each_failure_and_rearms_only_after_complete_setup() {
        let mut io = Mock::default();
        let p = io.port();
        let mut state = routed();
        for step in 1..=11 {
            io.headers.clear();
            io.fail_header = Some((step, IO));
            assert_eq!(nv_rs_usb_vector_route(&mut state, &p, BAR, 1, true, 0), IO);
            assert!(!state.armed && !state.enabled);
            assert_eq!(io.headers.len(), step);
        }
        io.headers.clear();
        io.fail_header = None;
        assert_eq!(
            nv_rs_usb_vector_route(&mut state, &p, BAR, 1, true, ENODEV),
            ENODEV
        );
        assert!(io.headers.is_empty());
        assert_eq!(nv_rs_usb_vector_route(&mut state, &p, BAR, 1, true, 0), 0);
        assert!(state.armed && state.enabled);
        let writes: Vec<_> = io.headers.iter().map(|h| (h.2, h.3)).collect();
        assert_eq!(
            writes,
            [
                (BAR + 0xb81610, u32::MAX),
                (BAR + 0xb81410, u32::MAX),
                (BAR + 0xb81414, u32::MAX),
                (BAR + 0xb81010, 2),
                (0x1000068, 0x800000),
                (0x100006c, 0x82200c),
                (0x1000070, 0),
                (0x1000074, 0),
                (0x1000068, 0x810000),
                (BAR + 0xb81210, 2),
                (BAR + 0xb81608, 4)
            ]
        );
        io.headers.clear();
        assert_eq!(nv_rs_usb_vector_route(&mut state, &p, BAR, 1, false, 0), 0);
        assert_eq!(io.headers.len(), 2);
        assert!(!state.armed && !state.enabled);
    }
    #[test]
    fn vector_cleanup_failure_invalidates_route_and_keeps_first_error() {
        for step in [2, 3] {
            for transfer in [0, ENODEV] {
                let mut io = Mock {
                    fail_header: Some((step, IO)),
                    fault: (transfer != 0).then_some((1, transfer, 0)),
                    ..Default::default()
                };
                let mut state = routed();
                let mut dst = [0; 512];
                assert_eq!(
                    read_vector(&mut io, &mut state, &mut dst),
                    if transfer == 0 { IO } else { transfer }
                );
                assert_eq!(
                    io.headers.iter().map(|h| h.2 - BAR).collect::<Vec<_>>(),
                    [TRIGGER, LEAF_STATUS, REARM]
                );
                assert_eq!(dst, [0; 512]);
                assert!(!state.armed && !state.enabled);
                assert_eq!(read_vector(&mut io, &mut state, &mut dst), INVALID);
                assert_eq!(io.arms.len(), 1);
                assert_eq!(io.calls.len(), 1);
                assert_eq!(io.stopped, [if transfer == 0 { IO } else { transfer }]);
                let rc = io.flush;
                assert_eq!(
                    nv_rs_usb_vector_route(&mut state, &io.port(), BAR, 1, true, rc),
                    rc
                );
                // Only a fresh binding clears the transport error.
                io = Mock::default();
                assert_eq!(
                    nv_rs_usb_vector_route(&mut state, &io.port(), BAR, 1, true, 0),
                    0
                );
                assert_eq!(read_vector(&mut io, &mut state, &mut dst), 0);
                assert_eq!(dst[17], pattern(17));
            }
        }
    }
    #[test]
    fn vector_failed_retry_cleanup_stops_before_second_trigger() {
        for step in [2, 3] {
            let mut io = Mock {
                fault: Some((1, TIMEOUT, 0)),
                fail_header: Some((step, IO)),
                ..Default::default()
            };
            let mut state = routed();
            let mut dst = vec![0xaa; 73728];
            assert_eq!(read_vector(&mut io, &mut state, &mut dst), IO);
            assert_eq!(
                io.headers.iter().map(|h| h.2 - BAR).collect::<Vec<_>>(),
                [TRIGGER, LEAF_STATUS, REARM]
            );
            assert_eq!(io.stopped, [IO]);
            assert!(!state.armed && !state.enabled);
            assert_eq!(state.retries, 0);
            assert_eq!(io.calls.len(), 1);
            assert_eq!(io.arms.len(), 1);
            assert!(dst.iter().all(|&b| b == 0xaa));
        }
    }
    #[test]
    fn vector_retry_requires_empty_initial_bulk_and_never_rearms_the_sram() {
        for (rc, actual, expected) in [
            (TIMEOUT, 0, 0),
            (TIMEOUT, 4, IO),
            (TIMEOUT, 65536, IO),
            (0, 65536, IO),
            (ENODEV, 0, ENODEV),
        ] {
            let mut io = Mock {
                fault: Some((1, rc, actual)),
                ..Default::default()
            };
            let mut state = routed();
            let mut dst = vec![0xaa; 73728];
            assert_eq!(read_vector(&mut io, &mut state, &mut dst), expected);
            assert_eq!(io.arms, [(0x8090, 0x500)]);
            assert!(io.calls.iter().all(|&(read, n, _)| read && n == 73728));
            let retried = expected == 0;
            assert_eq!(state.retries, u32::from(retried));
            assert_eq!(io.calls[0].2, VECTOR_WAIT_MS);
            assert_eq!(io.calls.len(), if retried { 2 } else { 1 });
            assert_eq!(
                io.headers.iter().filter(|h| h.2 == BAR + TRIGGER).count(),
                if retried { 2 } else { 1 }
            );
            if retried {
                assert_eq!(
                    io.headers.iter().map(|h| h.2 - BAR).collect::<Vec<_>>(),
                    [
                        TRIGGER,
                        LEAF_STATUS,
                        REARM,
                        LEAF_SET,
                        TOP_SET,
                        TRIGGER,
                        LEAF_STATUS,
                        REARM
                    ]
                );
                assert!(io.stopped.is_empty());
                assert_eq!(io.calls[1].2, READ_MS);
                assert!(dst.iter().enumerate().all(|(i, &b)| b == pattern(i)));
            } else {
                assert!(dst.iter().all(|&b| b == 0xaa));
                assert_eq!(io.stopped, [expected]);
                assert_eq!(read_vector(&mut io, &mut state, &mut dst), expected);
                assert_eq!(io.arms.len(), 1);
                assert_eq!(io.calls.len(), 1);
            }
        }
    }
    #[test]
    fn vector_mask_and_preflight_never_replay_uncertain_requests() {
        let mut io = Mock::default();
        let mut state = routed();
        let mut dst = [0; 4];
        let mut cache = BarCache {
            prom: core::ptr::null_mut(),
            base: 0,
            valid: false,
        };
        cache.written(&mut state, TOP_CLEAR, 4);
        assert!(!state.enabled);
        io.flush = ENODEV;
        assert_eq!(read_vector(&mut io, &mut state, &mut dst), ENODEV);
        assert!(io.arms.is_empty() && io.headers.is_empty());
        assert!(io.stopped.is_empty());
        io.flush = 0;
        io.arm = IO;
        assert_eq!(read_vector(&mut io, &mut state, &mut dst), IO);
        assert_eq!(io.headers.len(), 2);
        assert_eq!(io.stopped, [IO]);
        io = Mock::default();
        assert_eq!(read_vector(&mut io, &mut state, &mut dst), 0);
        assert_eq!(
            io.headers.iter().map(|h| h.2 - BAR).collect::<Vec<_>>(),
            [LEAF_SET, TOP_SET, TRIGGER, LEAF_STATUS, REARM]
        );
        io.headers.clear();
        io.fail_header = Some((1, TIMEOUT));
        assert_eq!(read_vector(&mut io, &mut state, &mut dst), TIMEOUT);
        assert_eq!(state.retries, 0);
        assert_eq!(io.calls.len(), 1);
        assert_eq!(io.headers.len(), 3);
        assert_eq!(io.stopped, [TIMEOUT]);
    }

    #[test]
    fn posted_write_and_failed_upload_stop_without_retry() {
        let mut io = Mock {
            response: (0, 0, 1),
            fault: Some((1, TIMEOUT, 1)),
            ..Default::default()
        };
        let p = io.port();
        let mut v = 7;
        assert_eq!(
            unsafe { nv_rs_usb_memory(&p, false, 1 << 32, &mut v, true) },
            0
        );
        assert_eq!(io.headers, [(0x60, 15, 1 << 32, 7, 0)]);
        let mut data = vec![1; STREAM + 4];
        assert_eq!(
            unsafe { p.stream(0, data.as_mut_ptr(), data.len(), false) },
            Err(TIMEOUT)
        );
        assert_eq!(io.headers.len(), 2);
        assert_eq!(io.calls.len(), 1);
    }

    #[test]
    fn control_lane_retry_limit_and_failed_completion() {
        let mut io = Mock::default();
        let p = io.port();
        io.response = (0x12345678, 0, 0);
        assert_eq!(p.request(5, 0x100006a, 0, 2, true), Ok(0x1234));
        assert_eq!(io.headers[0], (5, 12, 0x1000068, 0, 0));
        let mut v = 0x81;
        assert_eq!(
            unsafe { nv_rs_usb_cfg(&p, false, 1, 0x6a, &mut v, 2, true) },
            0
        );
        assert_eq!(io.headers[1], (0x45, 12, 0x1000068, 0x810000, 0));
        io.response = (0, 1, 0);
        assert_eq!(
            unsafe { nv_rs_usb_cfg(&p, false, 1, 0, &mut v, 4, false) },
            IO
        );
        assert_eq!(v, 0x81);
        io.response = (0, 0, 1);
        assert_eq!(p.request(5, 0, 0, 4, true), Err(TIMEOUT));
        assert_eq!(p.request(5, 3, 0, 2, true), Err(INVALID));
        assert_eq!(
            unsafe { nv_rs_usb_cfg(&p, true, 1, 0, &mut v, 4, false) },
            ENODEV
        );
        assert_eq!(io.headers.len(), 13);
    }
    #[test]
    fn sram_limits_before_padding_and_split_read_identity() {
        for (off, n, read) in [
            (0, 0, true),
            (0, usize::MAX, true),
            (0, u32::MAX as usize, false),
            (u32::MAX, 1, true),
            (SRAM as u32, 1, false),
            (1, 512, false),
            (0, SRAM + 1, true),
        ] {
            assert!(Plan::new(off, n, read).is_none());
        }
        let last = Plan::new((SRAM - 1) as u32, 1, true).unwrap();
        assert_eq!(last.wire, SRAM as u32);
        assert_eq!(last.chunk(SRAM - SLOT).skip, SLOT - 1);
        let mut io = Mock::default();
        let p = io.port();
        let mut plan = Plan::default();
        for (off, len, go, gone, error, expected) in [
            (0, 1, true, false, 0, INVALID),
            (1, SLOT, true, false, 0, INVALID),
            (1, SLOT + 1, true, false, IO, IO),
            (1, SLOT + 1, false, false, IO, IO),
            (1, SLOT + 1, false, false, 0, 0),
            (1, SLOT + 1, true, true, IO, ENODEV),
            (1, SLOT + 1, true, false, 0, 0),
        ] {
            io.calls.clear();
            io.wire.clear();
            let mut buf = vec![9; SLOT + 1];
            assert_eq!(
                unsafe {
                    nv_rs_usb_sram_start(
                        &p,
                        p.device,
                        &mut plan,
                        1,
                        core::ptr::null(),
                        buf.len(),
                        flush,
                        arm,
                    )
                },
                0
            );
            assert_eq!(
                unsafe {
                    nv_rs_usb_sram_finish(
                        &mut plan,
                        &p,
                        off,
                        buf.as_mut_ptr(),
                        len,
                        go,
                        gone,
                        error,
                        None,
                    )
                },
                expected
            );
            assert_eq!(plan, Plan::default());
            if go && !gone {
                assert_eq!(
                    io.calls,
                    [(true, SLOT as u32, READ_MS), (true, 512, READ_MS)]
                );
            } else {
                assert!(io.calls.is_empty());
            }
            for (i, b) in buf.iter().enumerate() {
                assert_eq!(
                    *b,
                    if go && expected == 0 {
                        pattern(i + 1)
                    } else {
                        9
                    }
                );
            }
        }
    }

    #[test]
    fn sram_flush_and_arm_failures_do_not_publish_or_transfer() {
        let mut io = Mock::default();
        let p = io.port();
        let mut plan = Plan::default();
        for read in [true, false] {
            for (cfg, arm_rc, expected) in [(IO, 0, IO), (0, TIMEOUT, TIMEOUT), (0, 0, 0)] {
                io.flush = cfg;
                io.arm = arm_rc;
                io.arms.clear();
                let pending = if read {
                    &mut plan as *mut Plan
                } else {
                    core::ptr::null_mut()
                };
                assert_eq!(
                    unsafe {
                        nv_rs_usb_sram_start(
                            &p,
                            p.device,
                            pending,
                            0,
                            [4; 3].as_ptr(),
                            3,
                            flush,
                            arm,
                        )
                    },
                    expected
                );
                assert_eq!(io.arms.len(), usize::from(cfg == 0));
                assert_eq!(io.calls.len(), usize::from(!read && expected == 0));
                assert_eq!(plan.read, read && expected == 0);
                plan = Plan::default();
            }
        }
    }
    #[test]
    fn sram_prefix_tail_and_zero_padding() {
        let mut io = Mock::default();
        let p = io.port();
        let off = 0x14000;
        let mut data = vec![42; SLOT + 5];
        let n = data.len() - 2;
        let plan = Plan::new(off, n, true).unwrap();
        assert_eq!(
            unsafe { plan.transfer(&p, off, data[1..].as_mut_ptr(), n, 100) },
            Ok(())
        );
        assert_eq!((data[0], data[n + 1]), (42, 42));
        assert!(data[1..=n]
            .iter()
            .enumerate()
            .all(|(i, &b)| b == pattern(off as usize + i)));
        assert_eq!(io.calls.len(), 7);
        assert_eq!(io.calls[0], (true, SLOT as u32, 100));
        assert_eq!(io.calls[6], (true, 512, 5000));
        let mut io = Mock::default();
        let p = io.port();
        let plan = Plan::new(off, n, false).unwrap();
        assert_eq!(plan.slot, 5);
        assert_eq!(
            unsafe { plan.transfer(&p, off, data[1..].as_mut_ptr(), n, 0) },
            Ok(())
        );
        assert_eq!(&io.wire[..n], &data[1..=n]);
        assert_eq!(io.wire.len(), SLOT + 512);
        assert_eq!(io.calls, [(false, (SLOT + 512) as u32, BULK_MS)]);
        assert!(io.wire[n..].iter().all(|&b| b == 0));
    }
    #[test]
    fn model_upload_checks_the_entire_armed_span() {
        let n = 21 * SLOT;
        let mut src = vec![42; n];
        let mut io = Mock {
            fault: Some((1, 0, (n - SLOT) as i32)),
            ..Mock::default()
        };
        let port = io.port();
        let plan = Plan::new(0x14000, n, false).unwrap();
        assert_eq!(
            unsafe { plan.transfer(&port, plan.offset, src.as_mut_ptr(), n, 0) },
            Err(IO)
        );
        assert_eq!(io.calls, [(false, n as u32, BULK_MS)]);
    }
    #[test]
    fn only_empty_first_timeout_can_signal_masked_vector() {
        for (at, rc, actual, expected) in [
            (1, TIMEOUT, 0, TIMEOUT),
            (1, TIMEOUT, 8, IO),
            (2, TIMEOUT, 0, IO),
            (2, 0, 512, IO),
            (2, ENODEV, 0, ENODEV),
        ] {
            let mut io = Mock::default();
            let p = io.port();
            io.fault = Some((at, rc, actual));
            let mut data = vec![42; 3 * SLOT];
            let plan = Plan::new(0, data.len(), true).unwrap();
            assert_eq!(
                unsafe { plan.transfer(&p, 0, data.as_mut_ptr(), data.len(), 100) },
                Err(expected)
            );
            assert_eq!(io.calls.len(), at);
            assert!(data[(at - 1) * SLOT..].iter().all(|&b| b == 42));
        }
    }
    struct BarFixture {
        io: Mock,
        bars: Bars,
        cache: BarCache,
        vector: VectorState,
        _storage: Vec<u8>,
    }
    impl BarFixture {
        fn new() -> Self {
            let mut storage = vec![0; BLOCK];
            let mut bars = Bars::default();
            bars.real = [0, -1, 1, -1, 3, -1];
            bars.bus[0] = BAR;
            bars.bus[1] = 1 << 35;
            bars.size[0] = 1 << 24;
            bars.size[1] = 1 << 28;
            Self {
                io: Mock::default(),
                bars,
                cache: BarCache {
                    prom: storage.as_mut_ptr(),
                    base: 0,
                    valid: false,
                },
                vector: routed(),
                _storage: storage,
            }
        }
        fn access(
            &mut self,
            slot: i32,
            off: u64,
            words: &mut [u32],
            word: bool,
            write: bool,
        ) -> i32 {
            unsafe {
                nv_rs_usb_bar_access(
                    &self.io.port(),
                    &self.bars,
                    &mut self.cache,
                    &mut self.vector,
                    slot,
                    off,
                    words.as_mut_ptr().cast(),
                    core::mem::size_of_val(words),
                    word,
                    write,
                    flush,
                )
            }
        }
        fn read(&mut self, off: u64, v: &mut u32) -> i32 {
            self.access(0, off, core::slice::from_mut(v), true, false)
        }
    }

    unsafe extern "C" fn image_fill(
        ctx: *mut c_void,
        offset: usize,
        dst: *mut u8,
        n: usize,
    ) -> bool {
        let io = unsafe { &mut *ctx.cast::<Mock>() };
        assert_eq!(offset, io.calls.len() * SLOT);
        if io.fail_page == Some(offset / SLOT) {
            return false;
        }
        if let Some(source) = &io.image {
            let bytes = &source[offset..offset + n];
            unsafe { dst.copy_from_nonoverlapping(bytes.as_ptr(), n) };
        } else {
            unsafe { dst.write_bytes(pattern(offset / SLOT), n) };
        }
        true
    }

    unsafe extern "C" fn gate_status(ctx: *mut c_void, addr: u16, state: *mut u8) -> i32 {
        assert_eq!(addr, 0xb296);
        let io = unsafe { &mut *ctx.cast::<Mock>() };
        io.probes += 1;
        if io.expire_probe {
            IMAGE_CLOCK.set(IMAGE_CLOCK.get().wrapping_add(60_000_000_000));
        }
        unsafe { *state = u8::from(io.probes <= io.busy) };
        io.xdata_error
    }
    std::thread_local! {
        static IMAGE_CLOCK: core::cell::Cell<u64> = const { core::cell::Cell::new(u64::MAX - 1) };
    }
    unsafe extern "C" fn image_time() -> u64 {
        IMAGE_CLOCK.get()
    }

    fn image_plan(bytes: usize) -> Image {
        Image {
            ctx: core::ptr::null_mut(),
            fill: image_fill,
            now: image_time,
            arm,
            xdata: gate_status,
            bytes,
            sent: 0,
            total: 0,
            ring: 0x40000,
            capacity: 0x28000,
            start: 0x100,
            value: 2,
        }
    }

    fn boot_stream(bus: &mut BarFixture, image: &mut Image) -> i32 {
        let port = bus.io.port();
        image.ctx = port.device;
        unsafe { nv_rs_usb_image_stream(&port, &bus.bars, 3, image, flush) }
    }

    #[test]
    fn image_ring_wraps_only_after_gate_and_pads_the_tail() {
        let mut bus = BarFixture::new();
        bus.io.busy = 2;
        let mut image = image_plan(21 * SLOT + 11);
        assert_eq!(boot_stream(&mut bus, &mut image), 0);
        assert_eq!((image.sent, image.total), (22, 22));
        assert_eq!(bus.io.headers[0], (0x40, 15, BAR + 0x100, 2, 0));
        assert_eq!(bus.io.headers[1..], [(5, 15, 3 << 24, 0, 0); 4]);
        assert_eq!(bus.io.replies, [9, 9, 10, 19]);
        assert_eq!(bus.io.arms.len(), 22);
        for (i, &cmd) in bus.io.arms.iter().enumerate() {
            assert_eq!(cmd, (32, 0x110 + (i % 10) as u16));
        }
        assert_eq!(bus.io.wire.len(), 22 * SLOT);
        for (i, &v) in bus.io.wire.iter().enumerate() {
            assert_eq!(
                v,
                if i < image.bytes {
                    pattern(i / SLOT)
                } else {
                    0
                }
            );
        }
    }

    #[test]
    fn captured_image_slot_count_and_last_gate() {
        let mut bus = BarFixture::new();
        let mut image = image_plan(74_985_472);
        // Optionally supply the raw 580.178.04 .fwimage section. Keep
        // proprietary bytes outside the repository and test executable.
        if let Some(path) = std::env::var_os("NV_RS_USB_FWIMAGE") {
            let source = std::fs::read(path).unwrap();
            assert_eq!(source.len(), image.bytes);
            bus.io.image = Some(source);
        }
        assert_eq!(boot_stream(&mut bus, &mut image), 0);
        assert_eq!(image.sent, 4577);
        assert_eq!(bus.io.arms.len(), 4577);
        assert_eq!(bus.io.replies.len(), 508);
        assert_eq!(bus.io.replies.last(), Some(&4573));
        assert_eq!(bus.io.wire.len(), 4577 * SLOT);
        if let Some(source) = &bus.io.image {
            assert!(bus.io.wire[..image.bytes] == source[..]);
            std::println!("USB image matched all {} bytes", image.bytes);
        }
        assert!(bus.io.wire[image.bytes..].iter().all(|b| *b == 0));
    }

    #[test]
    fn image_stream_stops_at_each_failed_boundary() {
        for (step, rc, sent) in [
            (0, -19, 0),
            (1, -19, 0),
            (2, -5, 0),
            (3, -5, 1),
            (4, -19, 9),
            (5, -5, 9),
            (6, -19, 9),
            (7, -5, 9),
            (8, -5, 10),
            (9, -5, 10),
            (10, -5, 9),
            (11, -5, 9),
            (12, -19, 9),
        ] {
            let mut bus = BarFixture::new();
            let io = &mut bus.io;
            match step {
                0 => io.flush = ENODEV,
                1 => io.fail_arm = Some(2),
                2 => io.fail_header = Some((1, IO)),
                3 => io.fault = Some((2, 0, 7)),
                4 => io.fail_header = Some((2, ENODEV)),
                5 => io.xdata_error = IO,
                6 => io.fail_arm = Some(11),
                7 => io.fault = Some((10, IO, 0)),
                8 => io.response.1 = 1,
                9 => io.response.2 = 1,
                10 => {
                    io.busy = 1;
                    io.response.1 = 1;
                }
                11 => io.fail_page = Some(9),
                _ => io.fault = Some((10, ENODEV, 0)),
            }
            let mut image = image_plan(12 * SLOT);
            assert_eq!(boot_stream(&mut bus, &mut image), rc, "step {step}");
            assert_eq!(image.sent, sent, "step {step}");
            assert_eq!(bus.io.wire.len(), sent * SLOT);
            assert_eq!(
                bus.io.calls.len(),
                sent + usize::from(matches!(step, 3 | 7 | 12))
            );
        }
    }

    #[test]
    fn expired_image_poll_consumes_the_outstanding_reply_before_return() {
        for busy in [0, 1] {
            let mut bus = BarFixture::new();
            bus.io.busy = busy;
            bus.io.expire_probe = true;
            let mut image = image_plan(12 * SLOT);
            assert_eq!(boot_stream(&mut bus, &mut image), TIMEOUT);
            assert_eq!(image.sent, 10 - busy);
            assert_eq!(bus.io.replies, [image.sent]);
            assert_eq!(bus.io.probes, 1);
        }
    }

    #[test]
    fn image_stream_refuses_bad_geometry_before_arming() {
        for (ring, capacity, bytes) in [
            (0, SLOT, 1),
            (1, 2 * SLOT, 1),
            (0, 2 * SLOT + 1, 1),
            (SRAM - SLOT, 2 * SLOT, 1),
            (0, 2 * SLOT, 0),
        ] {
            let mut bus = BarFixture::new();
            let mut image = image_plan(bytes);
            image.ring = ring as u32;
            image.capacity = capacity as u32;
            assert_eq!(boot_stream(&mut bus, &mut image), INVALID);
            assert!(bus.io.arms.is_empty() && bus.io.headers.is_empty());
        }
    }

    #[test]
    fn prom_cache_obeys_flush_and_failed_stream_boundaries() {
        let mut bus = BarFixture::new();
        let mut v = 0;
        assert_eq!(bus.read(PROM_START, &mut v), 0);
        assert_eq!(v, 0x03020100);
        assert_eq!(bus.read(PROM_START + 4, &mut v), 0);
        assert_eq!(v, 0x07060504);
        assert_eq!(bus.io.calls.len(), 1);
        bus.io.flush = ENODEV;
        v = 41;
        assert_eq!(bus.read(PROM_START, &mut v), ENODEV);
        assert_eq!(v, 41);
        bus.io.flush = 0;
        for (slot, off) in [(2, PROM_START), (0, PROM_START - 8), (0, 0x89000)] {
            assert_eq!(bus.access(slot, off, &mut [0; 2], false, true), 0);
            assert!(bus.cache.valid);
        }
        for off in [PROM_START - 4, 0x88000 - 4] {
            bus.io.fault = Some((bus.io.calls.len() + 1, TIMEOUT, 4));
            assert_eq!(bus.access(0, off, &mut [0; 2], false, true), TIMEOUT);
            assert!(!bus.cache.valid);
            bus.io.fault = Some((bus.io.calls.len() + 1, 0, 4));
            v = 42;
            assert_eq!(bus.read(PROM_START, &mut v), IO);
            assert_eq!(v, 42);
            assert!(!bus.cache.valid);
            assert_eq!(bus.read(PROM_START, &mut v), 0);
            assert!(bus.cache.valid);
        }
        assert_eq!(bus.access(0, 0x88000, &mut [1], true, true), 0);
        assert!(!bus.cache.valid);
    }

    #[test]
    fn bar_block_and_word_share_mask_invalidation_and_preflight() {
        for off in [TOP_CLEAR, LEAF_CLEAR] {
            let mut bus = BarFixture::new();
            for (slot, addr, rc) in [
                (1, off, INVALID),
                (0, off - 1, INVALID),
                (0, (1 << 24) - 4, -34),
            ] {
                assert_eq!(bus.access(slot, addr, &mut [0; 2], false, true), rc);
            }
            assert!(bus.io.headers.is_empty());
            assert_eq!(bus.access(2, off, &mut [0; 2], false, true), 0);
            assert_eq!(bus.access(0, off, &mut [0], true, false), 0);
            assert!(bus.vector.enabled);
            bus.io.fail_header = Some((bus.io.headers.len() + 1, IO));
            assert_eq!(bus.access(0, off - 4, &mut [0; 2], false, true), IO);
            assert!(!bus.vector.enabled);
            bus.vector.enabled = true;
            assert_eq!(bus.access(0, off, &mut [0], true, true), 0);
            assert!(!bus.vector.enabled);
        }
    }

    unsafe extern "C" fn send_fill(
        ctx: *mut c_void,
        slot: i32,
        off: u64,
        data: *const u8,
        n: usize,
    ) -> i32 {
        let bus = unsafe { &mut *ctx.cast::<BarFixture>() };
        unsafe {
            nv_rs_usb_bar_access(
                &bus.io.port(),
                &bus.bars,
                &mut bus.cache,
                &mut bus.vector,
                slot,
                off,
                data.cast_mut(),
                n,
                false,
                true,
                flush,
            )
        }
    }
    unsafe extern "C" fn check_fill(ctx: *mut c_void, _: i32, off: u64, word: *mut u32) -> i32 {
        unsafe { (&mut *ctx.cast::<BarFixture>()).read(off, &mut *word) }
    }
    #[test]
    fn bar_fill_stops_on_partial_transfer_or_bad_readback_without_replay() {
        let mut buf = vec![0u32; BLOCK / 4];
        let value = 0x12345678;
        let count = (BLOCK / 2 + 1) as u32;
        for (fail, expected, requests) in [
            (0, 0, 5),
            (1, TIMEOUT, 1),
            (2, TIMEOUT, 2),
            (3, TIMEOUT, 3),
            (4, IO, 4),
            (5, ENODEV, 5),
        ] {
            let mut bus = BarFixture::new();
            bus.io.response = (if fail == 4 { 0 } else { value }, 0, 0);
            if (1..=3).contains(&fail) {
                bus.io.fault = Some((fail, TIMEOUT, 4));
            }
            if fail == 5 {
                bus.io.fail_header = Some((5, ENODEV));
            }
            assert_eq!(
                unsafe {
                    nv_rs_usb_fill32(
                        core::ptr::from_mut(&mut bus).cast(),
                        0x700000,
                        value,
                        count,
                        buf.as_mut_ptr(),
                        send_fill,
                        check_fill,
                    )
                },
                expected
            );
            assert_eq!(bus.io.headers.len(), requests);
            assert_eq!(bus.io.calls.len(), requests.min(3));
            if fail == 0 {
                assert_eq!(bus.io.wire.len(), count as usize * 4);
                assert!(bus
                    .io
                    .wire
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .all(|v| crate::le::idx::u32(v, 0) == value));
                assert_eq!(bus.io.headers[4].2, BAR + 0x700000 + 2 * BLOCK as u64);
            }
        }
        assert_eq!(
            fill_bar(u64::MAX - 3, 0, 2, |_, _| panic!(), |_| panic!()),
            Err(INVALID)
        );
        assert_eq!(fill_bar(0, 0, 0, |_, _| panic!(), |_| panic!()), Ok(()));
    }

    #[test]
    fn bar_stream_address_width_short_tail_and_failed_chunk() {
        let mut io = Mock::default();
        let p = io.port();
        let mut data = vec![9; STREAM + 4];
        let base = (1u64 << 32) - STREAM as u64;
        assert_eq!(
            unsafe { p.stream(base, data.as_mut_ptr(), data.len(), false) },
            Ok(())
        );
        assert_eq!(
            io.headers,
            [(0x40, 15, base, 262144, 1), (0x60, 15, 1 << 32, 1, 1)]
        );
        assert_eq!(io.wire, data);
        io.calls.clear();
        io.headers.clear();
        io.wire.clear();
        io.fault = Some((2, 0, 2));
        assert_eq!(
            unsafe { p.stream(base, data.as_mut_ptr(), data.len(), true) },
            Err(IO)
        );
        assert_eq!(
            io.headers,
            [(0, 15, base, 262144, 2), (0x20, 15, 1 << 32, 1, 2)]
        );
        assert_eq!(data[STREAM - 1], pattern(STREAM - 1));
        assert_eq!(data[STREAM], 9);
        assert_eq!(
            unsafe { p.stream(u64::MAX - 3, data.as_mut_ptr(), 4, true) },
            Err(INVALID)
        );
        assert_eq!(io.calls.len(), 2);
    }
    #[derive(Default)]
    struct WindowMock {
        sent: Vec<(u64, usize)>,
        data: Vec<u8>,
        reads: Vec<u64>,
        fail_read: usize,
        disconnect_after: usize,
    }
    impl WindowMock {
        fn bind(&mut self) -> Window {
            unsafe extern "C" fn removed(p: *mut c_void) -> bool {
                let m = unsafe { &*p.cast::<WindowMock>() };
                m.disconnect_after != 0 && m.sent.len() >= m.disconnect_after
            }
            unsafe extern "C" fn word(p: *mut c_void, _: i32, at: u64, out: *mut u32) -> i32 {
                let m = unsafe { &mut *p.cast::<WindowMock>() };
                m.reads.push(at);
                unsafe { out.write(at as u32) };
                if m.fail_read == m.reads.len() {
                    IO
                } else {
                    0
                }
            }
            unsafe extern "C" fn receive(
                _: *mut c_void,
                _: i32,
                at: u64,
                p: *mut u8,
                n: usize,
            ) -> i32 {
                unsafe { p.write_bytes((at >> 12) as u8, n) };
                0
            }
            unsafe extern "C" fn send(
                p: *mut c_void,
                _: i32,
                at: u64,
                src: *const u8,
                n: usize,
            ) -> i32 {
                let m = unsafe { &mut *p.cast::<WindowMock>() };
                m.sent.push((at, src as usize));
                m.data
                    .extend_from_slice(unsafe { core::slice::from_raw_parts(src, n) });
                0
            }
            unsafe extern "C" fn alloc(n: usize) -> *mut u8 {
                assert!(n <= BLOCK);
                Box::into_raw(Box::new([0u64; BLOCK / 8])).cast()
            }
            unsafe extern "C" fn release(p: *const u8) {
                drop(unsafe { Box::from_raw(p.cast_mut().cast::<[u64; BLOCK / 8]>()) });
            }
            let pci = core::ptr::from_mut(self).cast();
            Window {
                pci,
                dev: pci,
                removed,
                read: word,
                receive,
                send,
                alloc,
                release,
                size: 0x80000,
                base: 0x1000,
                length: 0x40000,
                res: 2,
                mapped: true,
            }
        }
    }

    #[test]
    fn window_unmap_remap_and_checked_ranges() {
        use WindowOp::*;
        let mut m = WindowMock::default();
        let mut w = m.bind();
        let null = core::ptr::null_mut();
        let mut buf = [0u8; 4];
        unsafe {
            assert_eq!(nv_rs_usb_window(&mut w, 99, 0, 0, null, 0, 0, 0), INVALID);
            assert_eq!(w.transfer(Map, 0, 4096, null, [0; 3]), Err(-16));
            w.mapped = false;
            assert_eq!(
                w.transfer(Receive, 0, 4, buf.as_mut_ptr(), [0; 3]),
                Err(ENODEV)
            );
            assert_eq!(
                w.transfer(Map, u64::MAX - 4095, 4096, null, [0; 3]),
                Err(-6)
            );
            assert!(!w.mapped);
            w.transfer(Map, 0x5000, 4096, null, [0; 3]).unwrap();
            assert_eq!(w.transfer(Fill, 4096, 4, null, [0; 3]), Err(-34));
            assert_eq!(
                w.transfer(Vram, 0, 16, null, [u64::MAX, 1, 0]),
                Err(INVALID)
            );
            w.transfer(Receive, 4092, 4, buf.as_mut_ptr(), [0; 3])
                .unwrap();
        }
        assert_eq!(buf, [5; 4]);
        assert!(m.sent.is_empty());
    }

    #[test]
    fn window_semaphore_uses_one_bulk_read() {
        let mut m = WindowMock::default();
        let mut buf = [0u8; 4];
        unsafe {
            m.bind()
                .transfer(WindowOp::Read, 0x3000, 4, buf.as_mut_ptr(), [0; 3])
                .unwrap();
        }
        assert_eq!(buf, [4; 4]);
        assert!(m.reads.is_empty());
    }

    #[test]
    fn window_read_commits_only_both_words() {
        for failed in 0..=2 {
            let mut m = WindowMock {
                fail_read: failed,
                ..Default::default()
            };
            let mut out = u64::MAX;
            let rc = unsafe {
                nv_rs_usb_window(
                    &mut m.bind(),
                    4,
                    8,
                    8,
                    core::ptr::from_mut(&mut out).cast(),
                    0,
                    0,
                    0,
                )
            };
            assert_eq!(rc, if failed == 0 { 0 } else { IO });
            assert_eq!(
                out,
                if failed == 0 {
                    0x100c_00001008
                } else {
                    u64::MAX
                }
            );
            assert_eq!(m.reads.len(), if failed == 1 { 1 } else { 2 });
        }
    }

    #[test]
    fn window_direct_words_and_generated_blocks() {
        use WindowOp::*;
        let n = BLOCK + 8;
        let mut input = vec![0x37u8; n];
        let mut m = WindowMock::default();
        unsafe {
            m.bind()
                .transfer(Words, 0, n as u64, input.as_mut_ptr(), [0; 3])
        }
        .unwrap();
        assert_eq!(
            m.sent,
            [
                (0x1000, input.as_ptr() as usize),
                (0x11000, input.as_ptr() as usize + BLOCK)
            ]
        );
        assert_eq!(m.data, input);
        let mut pages: Vec<u64> = (0..n / 8).map(|i| 0x1000000100 + 4096 * i as u64).collect();
        for op in [Vram, Sysmem, Fill] {
            let mut m = WindowMock::default();
            unsafe {
                m.bind().transfer(
                    op,
                    0,
                    n as u64,
                    pages.as_mut_ptr().cast(),
                    [pages[0], 4096, 3],
                )
            }
            .unwrap();
            assert_eq!(m.data.len(), n);
            for (i, pair) in m.data.as_chunks::<8>().0.iter().enumerate() {
                assert_eq!(
                    u64::from_le_bytes(*pair),
                    if op == Fill {
                        0x100_00000100
                    } else {
                        (pages[i] >> 4) | 3
                    }
                );
            }
        }
    }

    #[test]
    fn window_disconnect_stops_writes_and_drain() {
        for limit in 0..=2 {
            let mut m = WindowMock {
                disconnect_after: limit,
                ..Default::default()
            };
            let rc = unsafe {
                m.bind().transfer(
                    WindowOp::Zero,
                    4,
                    BLOCK as u64 + 4,
                    core::ptr::null_mut(),
                    [0; 3],
                )
            };
            assert_eq!(rc, if limit == 0 { Ok(()) } else { Err(ENODEV) });
            assert_eq!(m.sent.len(), if limit == 1 { 1 } else { 2 });
            assert!(m.data.iter().all(|&b| b == 0));
            if limit == 0 {
                assert_eq!(m.reads, [BLOCK as u64 + 4]);
            } else {
                assert!(m.reads.is_empty());
            }
        }
    }
    #[test]
    fn double_buffer_never_reuses_a_live_half() {
        for base in 0..=u8::MAX {
            for i in 2..=PIPE_MAX {
                assert_eq!(reusable(base.wrapping_add(i as u8 - 2), base, i), Ok(false));
                assert_eq!(reusable(base.wrapping_add(i as u8 - 1), base, i), Ok(true));
                assert_eq!(reusable(base.wrapping_add(i as u8), base, i), Ok(true));
                assert_eq!(reusable(base.wrapping_add(i as u8 + 1), base, i), Err(IO));
            }
        }
    }

    #[test]
    fn pipe_retirement_and_usb_failures() {
        extern "C" fn now() -> u64 {
            0
        }
        unsafe extern "C" fn fence(ctx: *mut c_void, addr: u16, dst: *mut u8) -> i32 {
            let m = unsafe { &mut *ctx.cast::<Mock>() };
            if addr != FENCE_XDATA {
                return INVALID;
            }
            m.probes += 1;
            // Each reuse first sees the previous value.
            unsafe { *dst = 250u8.wrapping_add((m.probes / 2) as u8) };
            if m.probes == 3 {
                m.xdata_error
            } else {
                0
            }
        }
        unsafe extern "C" fn send(ctx: *mut c_void, off: u32, n: u32) -> i32 {
            let m = unsafe { &mut *ctx.cast::<Mock>() };
            if m.busy != 0 {
                return IO;
            }
            m.busy = 1;
            m.wire
                .extend_from_slice(&m.scratch[off as usize..(off + n) as usize]);
            m.flush
        }
        unsafe extern "C" fn unused_control(_: *mut c_void, _: u8, _: u8) -> i32 {
            IO
        }
        unsafe extern "C" fn unused_cancel(_: *mut c_void) {}
        unsafe extern "C" fn reap(ctx: *mut c_void) -> i32 {
            let m = unsafe { &mut *ctx.cast::<Mock>() };
            m.busy = 0;
            if m.expire_probe && m.arms.len() == 1 {
                TIMEOUT
            } else {
                0
            }
        }
        let mut data: Vec<u8> = (0..HALF * PIPE_MAX).map(pattern).collect();
        for (i, c) in data.as_chunks_mut::<HALF>().0.iter_mut().enumerate() {
            c[HALF - 4..].copy_from_slice(&sentinel(i).to_le_bytes());
        }
        assert_eq!(PAYLOAD + 512, HALF);
        assert_eq!(FENCE_BUS & 4095, u64::from(FENCE_XDATA & 4095));
        for (arm_error, read_error, submit_error, timeout, want) in [
            (None, 0, 0, false, 0),
            (Some(2), 0, 0, false, ENODEV),
            (None, IO, 0, false, IO),
            (None, 0, IO, false, IO),
            (None, 0, 0, true, TIMEOUT),
        ] {
            let mut m = Mock {
                fail_arm: arm_error,
                xdata_error: read_error,
                flush: submit_error,
                expire_probe: timeout,
                ..Default::default()
            };
            let port = m.port();
            let mut ops = PipeOps {
                list: unused_control,
                port: &port,
                flight: port.device,
                arm,
                xdata: fence,
                send,
                reap,
                second: core::ptr::null_mut(),
                control: unused_control,
                cancel: unused_cancel,
                depth: 0,
                prepare: false,
                dispatch: unused_control,
                bars: core::ptr::null(),
                window: 0,
                length: 0,
                receive: None,
                sample: None,
                sample_receive: None,
                sample_base: 0,
                sample_length: 0,
                postlude: false,
                poll_release: false,
                compact: None,
                retain: None,
            };
            let mut batch = PipeData {
                span: geometry().group,
                ahead: None,
                direct: core::ptr::null(),
                wire: data.as_ptr(),
                count: PIPE_MAX,
                offset: 0x14000,
                base: 250,
                now,
            };
            let rc = unsafe {
                drive_pipe(
                    core::ptr::from_mut(&mut batch).cast(),
                    core::ptr::from_mut(&mut ops).cast(),
                )
            };
            assert_eq!(rc, want);
            if rc == 0 {
                assert_eq!(m.wire, &data[2 * HALF..]);
                assert_eq!(m.busy, 0);
                assert_eq!(m.arms.len(), PIPE_MAX - 2);
            } else {
                assert_eq!(m.wire.len(), HALF);
            }
            for (i, arm) in m.arms.iter().enumerate() {
                assert_eq!(*arm, (320, if i % 2 == 0 { 0xa05 } else { 0xa0f }));
            }
        }
    }

    #[test]
    fn firmware_stream_retires_each_half_and_aborts_before_drain() {
        use super::super::usb_dock_recovery::ESHUTDOWN;
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        enum ReplyFault {
            #[default]
            Clean,
            Legacy,
            Submit,
            LastOut,
            Lost,
            Cancel,
            Corrupt(usize),
        }
        #[derive(Default)]
        struct Trial {
            compact: bool,
            polled: bool,
            keep: bool,
            retained: Option<u8>,
            chunks: usize,
            fused: bool,
            span: usize,
            reply_slot: Option<usize>,
            fault: ReplyFault,
            cancelled: [bool; 2],
            pending: [bool; 2],
            sent: usize,
            peak: usize,
            mode: i32,
            requests: Vec<(u8, u8)>,
            bad: bool,
            scratch: *const u8,
        }
        #[derive(Clone, Copy)]
        struct Slot(*mut Trial, usize);
        unsafe extern "C" fn control(ctx: *mut c_void, count: u8, base: u8) -> i32 {
            let t = unsafe { &mut *ctx.cast::<Trial>() };
            t.requests.push((count, base));
            if t.pending.iter().any(|b| *b) {
                t.bad = true;
            }
            match count {
                255 if t.mode == 4 => IO,
                255 => 0,
                0 if t.mode == 3 => 5,
                0 if t.mode == 5 => 2,
                0 => 4,
                _ if t.mode == 1 => IO,
                _ => 1,
            }
        }
        unsafe extern "C" fn send(ctx: *mut c_void, offset: u32, n: u32) -> i32 {
            let Slot(p, slot) = unsafe { *ctx.cast::<Slot>() };
            let t = unsafe { &mut *p };
            if n as usize != HALF || offset as usize != (t.sent & 1) * HALF || t.pending[slot] {
                return INVALID;
            }
            if t.mode == 2 && t.sent == 1 {
                return IO;
            }
            let wire = unsafe { core::slice::from_raw_parts(t.scratch.add(offset as usize), HALF) };
            let len = if t.mode == 6 && t.sent == 29 {
                78336
            } else {
                PAYLOAD
            };
            if wire[0] != pattern((t.sent + 2) * PAYLOAD)
                || wire[len - 1] != pattern((t.sent + 2) * PAYLOAD + len - 1)
                || wire[len..HALF - 4].iter().any(|&v| v != 0)
                || wire[HALF - 4..] != sentinel(t.sent + 2).to_le_bytes()
            {
                t.bad = true;
            }
            t.pending[slot] = true;
            t.peak = t.peak.max(t.pending.iter().filter(|v| **v).count());
            t.sent += 1;
            0
        }
        unsafe extern "C" fn cancel(ctx: *mut c_void) {
            let Slot(p, slot) = unsafe { *ctx.cast::<Slot>() };
            let t = unsafe { &mut *p };
            t.pending[slot] = false;
            t.cancelled[slot] = true;
        }
        unsafe extern "C" fn reap(ctx: *mut c_void) -> i32 {
            let Slot(p, slot) = unsafe { *ctx.cast::<Slot>() };
            let t = unsafe { &mut *p };
            if let Some(reply) = t.reply_slot {
                t.bad |= !t.pending[slot];
                if slot == reply {
                    t.bad |= t.pending[1 - slot];
                    if matches!(t.fault, ReplyFault::Lost | ReplyFault::Cancel) {
                        return TIMEOUT;
                    }
                } else if t.fault == ReplyFault::LastOut {
                    return IO;
                }
            }
            if t.pending[slot] && t.mode == 4 {
                return TIMEOUT;
            }
            t.pending[slot] = false;
            0
        }
        unsafe extern "C" fn fence(_: *mut c_void, _: u16, _: *mut u8) -> i32 {
            IO
        }
        extern "C" fn now() -> u64 {
            use core::sync::atomic::{AtomicU64, Ordering};
            static N: AtomicU64 = AtomicU64::new(0);
            N.fetch_add(100_000_000, Ordering::Relaxed)
        }
        let src: Vec<u8> = (0..PIPE_MAX * PAYLOAD).map(pattern).collect();
        let mut wire = vec![0; HALF * PIPE_MAX];
        for (i, c) in wire.as_chunks_mut::<HALF>().0.iter_mut().enumerate() {
            c[..PAYLOAD].copy_from_slice(&src[i * PAYLOAD..(i + 1) * PAYLOAD]);
            c[HALF - 4..].copy_from_slice(&sentinel(i).to_le_bytes());
        }
        let mut mock = Mock::default();
        for depth in [1, 2] {
            for direct in [src.as_ptr(), core::ptr::null()] {
                for (mode, want) in [
                    (0, 0),
                    (1, IO),
                    (2, IO),
                    (3, IO),
                    (4, ESHUTDOWN),
                    (5, TIMEOUT),
                    (6, 0),
                ] {
                    if mode == 6 && direct.is_null() {
                        continue;
                    }
                    let mut port = mock.port();
                    let mut t = Trial {
                        mode,
                        scratch: port.scratch,
                        ..Default::default()
                    };
                    let ptr = core::ptr::from_mut(&mut t);
                    port.device = ptr.cast();
                    let mut slots = [Slot(ptr, 0), Slot(ptr, 1)];
                    let ops = PipeOps {
                        list: control,
                        port: &port,
                        flight: core::ptr::from_mut(&mut slots[0]).cast(),
                        second: core::ptr::from_mut(&mut slots[1]).cast(),
                        arm,
                        xdata: fence,
                        send,
                        reap,
                        control,
                        cancel,
                        depth,
                        prepare: true,
                        dispatch: control,
                        bars: core::ptr::null(),
                        window: 0,
                        length: 0,
                        receive: None,
                        sample: None,
                        sample_receive: None,
                        sample_base: 0,
                        sample_length: 0,
                        postlude: false,
                        poll_release: false,
                        compact: None,
                        retain: None,
                    };
                    let mut prepared = 0;
                    let mut prepare = || {
                        prepared += 1;
                    };
                    let mut batch = PipeData {
                        span: if mode == 6 {
                            31 * PAYLOAD + 78336
                        } else {
                            geometry().group
                        },
                        ahead: Some(&mut prepare),
                        direct,
                        wire: wire.as_ptr(),
                        count: PIPE_MAX,
                        offset: 0x14000,
                        base: 250,
                        now,
                    };
                    assert_eq!(unsafe { ops.drive(&mut batch) }.err().unwrap_or(0), want);
                    assert_eq!(t.pending, [false, false]);
                    assert!(!t.bad);
                    assert_eq!(t.requests[0], (32, 250));
                    if want == 0 {
                        assert_eq!(prepared, 1);
                        assert_eq!(t.peak, depth as usize);
                        assert_eq!(t.sent, 30);
                        assert_eq!(t.requests, [(32, 250), (0, 250)]);
                    } else {
                        assert_eq!(t.requests.last(), Some(&(255, 250)));
                    }
                }
            }
        }
        // Drive the same two Linux flight callbacks with a chained dispatch transaction.
        unsafe extern "C" fn dispatch(ctx: *mut c_void, count: u8, base: u8) -> i32 {
            let t = unsafe { &mut *ctx.cast::<Trial>() };
            t.requests.push((count, base));
            t.bad |= t.pending.iter().any(|b| *b);
            if t.chunks != 0 {
                return match count {
                    1 if t.compact => 7,
                    1 => 2,
                    0 => 0x010104,
                    255 if t.cancelled != [true, true] => {
                        t.bad = true;
                        IO
                    }
                    255 => match t.fault {
                        ReplyFault::Cancel => IO,
                        ReplyFault::LastOut => 0x000100,
                        _ => 0x010100,
                    },
                    _ => INVALID,
                };
            }
            match (count, t.mode) {
                (2, 1) => IO,
                (2, _) => 2,
                (0, 2) => 0x010104,
                (0, 3) => 5,
                (0, 5) => 8,
                (0, _) => 0x020204,
                (255, 4) => IO,
                (255, 6) => 0x030300,
                (255, 1) => 0,
                (255, 9) => 0xff0000,
                (255, _) => 0x010200,
                _ => INVALID,
            }
        }
        unsafe extern "C" fn tagged_receive(ctx: *mut c_void, offset: u32, n: u32) -> i32 {
            let Slot(p, slot) = unsafe { *ctx.cast::<Slot>() };
            let t = unsafe { &mut *p };
            if t.sent != t.chunks
                || slot != t.chunks % 2
                || t.pending[slot]
                || !t.pending[1 - slot]
                || offset as usize != STREAM - 4096
                || n != if t.fused { 40 } else { 16 }
                || t.reply_slot.is_some()
            {
                return INVALID;
            }
            if t.fault == ReplyFault::Submit {
                return IO;
            }
            t.reply_slot = Some(slot);
            t.pending[slot] = true;
            let chunks = t.chunks as u8;
            let mut reply = [0u8; 40];
            reply[..16].copy_from_slice(&[
                0x53,
                4,
                250,
                chunks,
                4,
                1,
                1,
                249u8.wrapping_add(chunks),
                0x78,
                0x56,
                0x34,
                0x12,
                0,
                0,
                0,
                0,
            ]);
            if t.fused {
                reply[1] = 5;
                reply[12] = 4;
                reply[16..20].copy_from_slice(&[0x53, if t.mode == 10 { 0x82 } else { 2 }, 250, 4]);
                let end = 2 * HALF
                    + (if t.compact {
                        172
                    } else {
                        64 + COMMAND_WORDS * 4 * t.chunks
                    })
                    + 208;
                let cookie = unsafe { core::slice::from_raw_parts(t.scratch.add(end - 4), 4) };
                reply[20..24].copy_from_slice(cookie);
                reply[24] = 12;
                reply[39] = 42;
            }
            if t.compact {
                reply[13] = u8::from(t.keep);
                reply[1] += if t.polled { 3 } else { 2 };
            }
            if let ReplyFault::Corrupt(i) = t.fault {
                reply[i] ^= 1;
            }
            unsafe {
                t.scratch
                    .cast_mut()
                    .add(offset as usize)
                    .copy_from_nonoverlapping(reply.as_ptr(), n as usize)
            };
            0
        }
        unsafe extern "C" fn enqueue(ctx: *mut c_void, offset: u32, n: u32) -> i32 {
            let Slot(p, slot) = unsafe { *ctx.cast::<Slot>() };
            let t = unsafe { &mut *p };
            let i = if t.compact && t.sent < 2 {
                1 - t.sent
            } else {
                t.sent % 32
            };
            let (at, bytes) = match i {
                0 => (0, 2 * HALF),
                1 if t.compact => (
                    2 * HALF,
                    172 + if t.polled {
                        212
                    } else if t.fused {
                        208
                    } else {
                        0
                    },
                ),
                1 if t.chunks != 0 => (
                    2 * HALF,
                    64 + 4 * COMMAND_WORDS * t.chunks + if t.fused { 208 } else { 0 },
                ),
                1 => (2 * HALF, PACKET),
                _ => (i % 2 * HALF, HALF),
            };
            if slot != i % 2 || (at, bytes) != (offset as usize, n as usize) || t.pending[slot] {
                return INVALID;
            }
            if t.sent == 35 && t.mode >= 6 {
                return IO;
            }
            let buf = unsafe { core::slice::from_raw_parts(t.scratch.add(at), bytes) };
            if i == 1 {
                t.bad |= buf[0] != (t.sent / 32) as u8;
                if t.chunks != 0 {
                    let header = match (t.fault, t.chunks) {
                        (ReplyFault::Legacy, PIPE_MAX) => [0x53, 2, 250, 0],
                        (ReplyFault::Legacy, _) => [0x53, 3, 250, t.chunks as u8],
                        _ if t.polled => [0x53, 8, 250, t.chunks as u8],
                        _ if t.compact => [0x53, if t.fused { 7 } else { 6 }, 250, t.chunks as u8],
                        _ if t.fused => [0x53, 5, 250, t.chunks as u8],
                        _ => [0x53, 4, 250, t.chunks as u8],
                    };
                    let end = if t.compact {
                        172
                    } else {
                        64 + 4 * COMMAND_WORDS * t.chunks
                    };
                    if t.compact {
                        t.bad |= buf[64..68] != [0, 0, 0, if t.keep { 128 } else { 0 }];
                    }
                    if t.fused {
                        let list = &buf[end..];
                        if t.polled {
                            t.bad |= list[208..] != 0x98765432u32.to_le_bytes();
                        }
                        t.bad |= list[..4] != [0x53, 2, 250, 4]
                            || list[4..12] != [0, 0, 0x2f, 0xf8, 0, 0, 0, 8]
                            || list[196..204] != [0, 0x10, 0x01, 0, 0, 0, 0, 8];
                    }
                    t.bad |= buf[60..64] != header
                        || buf[56..60] != [0x78, 0x56, 0x34, 0x12]
                        || buf[if t.compact { 68 } else { 64 }..end]
                            .iter()
                            .any(|&b| b != 0x5a);
                }
            } else {
                for (j, chunk) in buf.as_chunks::<HALF>().0.iter().enumerate() {
                    let k = t.sent / 32 * 32 + i + j;
                    let n = if t.span == 0 {
                        PAYLOAD
                    } else {
                        (t.span - k * PAYLOAD).min(PAYLOAD)
                    };
                    t.bad |= chunk[0] != pattern(k * PAYLOAD)
                        || chunk[n - 1] != pattern(k * PAYLOAD + n - 1)
                        || chunk[n..HALF - 4].iter().any(|&v| v != 0)
                        || chunk[HALF - 4..] != sentinel(i + j).to_le_bytes();
                }
            }
            t.sent += 1;
            t.pending[slot] = true;
            0
        }
        let src: Vec<_> = (0..2 * GROUP).map(pattern).collect();
        let mut bars = Bars::default();
        bars.bus[0] = 0x10000000;
        bars.bus[1] = 8 << 32;
        bars.size[0] = 0x1000000;
        bars.size[1] = 0x8000000;
        super::super::usb_dock_config::tests::publish(&mut bars);
        assert_eq!(bars.real[..3], [0, -1, 1]);
        for (mode, want) in [
            (0, 0),
            (1, IO),
            (2, IO),
            (3, IO),
            (4, ESHUTDOWN),
            (5, TIMEOUT),
            (6, ESHUTDOWN),
            (7, IO),
            (8, INVALID),
            (9, ESHUTDOWN),
        ] {
            let mut port = mock.port();
            let mut t = Trial {
                mode,
                scratch: port.scratch,
                ..Default::default()
            };
            let ptr = core::ptr::from_mut(&mut t);
            port.device = ptr.cast();
            let mut slots = [Slot(ptr, 0), Slot(ptr, 1)];
            let ops = PipeOps {
                list: control,
                port: &port,
                flight: core::ptr::from_mut(&mut slots[0]).cast(),
                second: core::ptr::from_mut(&mut slots[1]).cast(),
                arm,
                xdata: fence,
                send: enqueue,
                reap,
                control,
                cancel,
                depth: 2,
                prepare: false,
                dispatch,
                bars: &bars,
                window: 0x100000,
                length: if mode == 8 { 0x3000 } else { 0x40000 },
                // A multi-group job must retain the old status path.
                receive: Some(tagged_receive),
                sample: None,
                sample_receive: None,
                sample_base: 0,
                sample_length: 0,
                postlude: false,
                poll_release: false,
                compact: None,
                retain: None,
            };
            if mode == 0 {
                unsafe extern "C" fn list(ctx: *mut c_void, count: u8, tag: u8) -> i32 {
                    let rc = unsafe { control(ctx, count, tag) };
                    if rc == 1 || rc == 2 {
                        9
                    } else {
                        rc
                    }
                }
                unsafe extern "C" fn list_send(ctx: *mut c_void, offset: u32, n: u32) -> i32 {
                    let Slot(p, slot) = unsafe { *ctx.cast::<Slot>() };
                    let t = unsafe { &mut *p };
                    let version = unsafe { *t.scratch.add(1) };
                    t.bad |= offset != 0
                        || n != if version == 2 {
                            208
                        } else if t.mode == 8 {
                            1024
                        } else {
                            196
                        }
                        || slot != 0
                        || t.pending[slot];
                    t.sent += 1;
                    if t.mode == 2 {
                        return IO;
                    }
                    t.pending[slot] = true;
                    0
                }
                let post = PipeOps {
                    list,
                    send: list_send,
                    ..ops
                };
                let data = [0x12345678; 32];
                let writes = [
                    Segment {
                        bar: 1,
                        offset: 0x2ff8,
                        data: &[0, 0xd0010],
                    },
                    Segment {
                        bar: 1,
                        offset: 0,
                        data: &data,
                    },
                    Segment {
                        bar: 1,
                        offset: 0x2008c,
                        data: &[0],
                    },
                    Segment {
                        bar: 0,
                        offset: 0xbb0090,
                        data: &[0x20014],
                    },
                ];
                let mut job = Submission {
                    suffix: None,
                    tag: 250,
                    writes: &writes,
                };
                for (m, rc) in [
                    (0, 0),
                    (1, IO),
                    (2, IO),
                    (3, IO),
                    (4, ESHUTDOWN),
                    (5, TIMEOUT),
                ] {
                    t.mode = m;
                    t.requests.clear();
                    t.sent = 0;
                    assert_eq!(
                        unsafe {
                            drive_list(
                                core::ptr::from_mut(&mut job).cast(),
                                core::ptr::from_ref(&post).cast_mut().cast(),
                            )
                        },
                        rc
                    );
                    assert!(!t.bad);
                    assert_eq!(t.pending, [false, false]);
                    assert_eq!(t.sent, usize::from(m != 1));
                    assert_eq!(
                        t.requests.last(),
                        Some(&(if m == 0 { 0 } else { 255 }, 250))
                    );
                }
                unsafe extern "C" fn sample_in(ctx: *mut c_void, offset: u32, n: u32) -> i32 {
                    let Slot(p, slot) = unsafe { *ctx.cast::<Slot>() };
                    let t = unsafe { &mut *p };
                    if n != 24
                        || offset as usize != RECEIPT_AT
                        || slot != 1
                        || t.pending != [true, false]
                    {
                        return INVALID;
                    }
                    if t.fault == ReplyFault::Submit {
                        return IO;
                    }
                    t.pending[slot] = true;
                    t.reply_slot = Some(slot);
                    let out = unsafe { core::slice::from_raw_parts(t.scratch, 208) };
                    t.bad |= out[..4] != [0x53, 2, 250, 4]
                        || out[196..204] != [0, 0x10, 0x01, 0, 0, 0, 0, 8];
                    let reply = unsafe {
                        core::slice::from_raw_parts_mut(t.scratch.cast_mut().add(RECEIPT_AT), 24)
                    };
                    reply[..4].copy_from_slice(&out[..4]);
                    reply[4..8].copy_from_slice(&out[204..208]);
                    for i in 0..4 {
                        reply[8 + 4 * i] = i as u8 + 1;
                    }
                    if let ReplyFault::Corrupt(at) = t.fault {
                        reply[at] ^= 1;
                    }
                    if t.mode == 7 {
                        reply[1] = 0x82;
                    }
                    0
                }
                let sampled = PipeOps {
                    sample: Some(list),
                    sample_receive: Some(sample_in),
                    sample_base: 0x100000,
                    sample_length: 0x40000,
                    window: 0,
                    length: 0x140000,
                    receive: None,
                    ..post
                };
                for (m, fault, rc) in [
                    (0, ReplyFault::Clean, 0),
                    (7, ReplyFault::Clean, 0),
                    (7, ReplyFault::Corrupt(4), ESHUTDOWN),
                    (0, ReplyFault::Submit, ESHUTDOWN),
                    (0, ReplyFault::LastOut, ESHUTDOWN),
                    (0, ReplyFault::Lost, ESHUTDOWN),
                    (4, ReplyFault::Cancel, ESHUTDOWN),
                ]
                .into_iter()
                .chain((0..8).map(|i| (0, ReplyFault::Corrupt(i), ESHUTDOWN)))
                {
                    t.mode = m;
                    t.fault = fault;
                    t.reply_slot = None;
                    t.cancelled = [false; 2];
                    t.sent = 0;
                    t.requests.clear();
                    let mut request = SampleSubmission {
                        list: Submission {
                            tag: job.tag,
                            writes: &writes,
                            suffix: None,
                        },
                        offset: 0x100,
                        value: Some([9; 4]),
                    };
                    assert_eq!(
                        unsafe {
                            drive_sample(
                                core::ptr::from_mut(&mut request).cast(),
                                core::ptr::from_ref(&sampled).cast_mut().cast(),
                            )
                        },
                        rc
                    );
                    assert_eq!(request.value, (rc == 0 && m == 0).then_some([1, 2, 3, 4]));
                    assert_eq!(t.sent, 1);
                    assert_eq!(t.pending, [false; 2]);
                    assert_eq!(t.cancelled, [rc != 0; 2]);
                    assert_eq!(
                        t.requests,
                        if rc == 0 {
                            vec![(4, 250)]
                        } else {
                            vec![(4, 250), (255, 250)]
                        }
                    );
                    assert!(!t.bad);
                }
                t.fault = ReplyFault::Clean;
                t.reply_slot = None;
                t.requests.clear();
                for at in [1, 0x3fff4, u64::MAX] {
                    assert_eq!(unsafe { sampled.post_list(&job, Some(at)) }, Err(INVALID));
                }
                assert!(t.requests.is_empty());
                assert_eq!(unsafe { post.post_list(&job, Some(0x100)) }, Ok(None));
                assert_eq!(t.requests, [(4, 250), (0, 250)]);
                t.requests.clear();
                t.mode = 8;
                let full = Submission {
                    tag: job.tag,
                    suffix: None,
                    writes: &[Segment {
                        bar: 1,
                        offset: 0,
                        data: &[1; list_capacity(1)],
                    }],
                };
                assert_eq!(unsafe { sampled.post_list(&full, Some(0x100)) }, Ok(None));
                assert_eq!(t.requests, [(1, 250), (0, 250)]);
                assert!(!t.bad);
                t.mode = 0;
                let mut packet = [0u32; PACKET / 4];
                assert_eq!(post.encode_list(&job, &mut packet, false), Ok(196));
                assert_eq!(packet[0], 0x04fa0153);
                assert_eq!(packet[3], 0x600002);
                assert_eq!(packet[12], 0x400001);
                assert_eq!(packet[15..47], data);
                unsafe extern "C" fn publish(ctx: *mut c_void, count: u8, _: u8) -> i32 {
                    let bus = unsafe { &mut *ctx.cast::<Mock>() };
                    bus.replies.push(bus.calls.len());
                    if count == 0 {
                        4
                    } else {
                        9
                    }
                }
                unsafe extern "C" fn compact_send(ctx: *mut c_void, offset: u32, n: u32) -> i32 {
                    if offset != 4096 {
                        return INVALID;
                    }
                    unsafe { list_send(ctx, 0, n) }
                }
                let tail = [0xababababu32; 800];
                for fail in [true, false] {
                    let mut bus = Mock::default();
                    if fail {
                        bus.fault = Some((1, IO, 1024));
                    }
                    let source = bus.port();
                    let compact = PipeOps {
                        port: &source,
                        list: publish,
                        send: compact_send,
                        ..post
                    };
                    let upload = Submission {
                        tag: job.tag,
                        writes: &writes,
                        suffix: Some(Segment {
                            bar: 1,
                            offset: 128,
                            data: &tail,
                        }),
                    };
                    t.mode = 0;
                    t.sent = 0;
                    assert_eq!(
                        unsafe { compact.post_list(&upload, None) },
                        if fail { Err(IO) } else { Ok(None) }
                    );
                    assert_eq!(bus.headers, [(0x60, 15, 0x8_0010_0080, 800, 1)]);
                    assert_eq!(t.sent, usize::from(!fail));
                    assert!(!t.bad);
                    if fail {
                        assert!(bus.replies.is_empty());
                    } else {
                        assert_eq!(bus.replies, [1, 1]);
                        assert_eq!(bus.wire, [0xab; 3200]);
                        assert_eq!(&bus.scratch[4096..4100], &packet[0].to_le_bytes());
                    }
                }
                if let Ok(dir) = std::env::var("NV_RS_PACKET_DIR") {
                    let bytes: Vec<_> = packet[..49].iter().flat_map(|w| w.to_le_bytes()).collect();
                    std::fs::write(std::path::Path::new(&dir).join("list.bin"), bytes).unwrap();
                }
                for (bar, offset, n) in [
                    (0, 1, 1),
                    (1, 0x40000, 2),
                    (2, 0, 1),
                    (0, 0, 0),
                    (1, 0, LIST_WORDS - 3),
                    (1, 0, PACKET / 4),
                ] {
                    let oversized = [0; PACKET / 4];
                    let bad = [Segment {
                        bar,
                        offset,
                        data: &oversized[..n],
                    }];
                    assert_eq!(
                        post.encode_list(
                            &Submission {
                                suffix: None,
                                tag: 0,
                                writes: &bad
                            },
                            &mut packet,
                            false
                        ),
                        Err(INVALID)
                    );
                }
                for (length, fits) in [(53, true), (54, false)] {
                    let data = [1u32; 54];
                    let request = SampleSubmission {
                        list: Submission {
                            suffix: None,
                            tag: 1,
                            writes: &[Segment {
                                bar: 1,
                                offset: 0,
                                data: &data[..length],
                            }],
                        },
                        offset: 0,
                        value: None,
                    };
                    assert_eq!(postlude_fits(&request, 13), fits);
                }
                unsafe extern "C" fn retain(ctx: *mut c_void, tag: u8) {
                    let t = unsafe { &mut *ctx.cast::<Trial>() };
                    assert_eq!(t.pending, [false, false]);
                    assert!(t.retained.replace(tag).is_none());
                }
                for (compress, poll_release, keep) in [
                    (false, false, false),
                    (true, false, false),
                    (true, true, false),
                    (true, true, true),
                ] {
                    for (chunks, fault, want, fuse) in (4..=PIPE_MAX)
                        .map(|n| (n, ReplyFault::Clean, 0))
                        .chain((0..16).map(|i| (13, ReplyFault::Corrupt(i), ESHUTDOWN)))
                        .chain([
                            (7, ReplyFault::Legacy, 0),
                            (32, ReplyFault::Legacy, 0),
                            (4, ReplyFault::Submit, ESHUTDOWN),
                            (7, ReplyFault::LastOut, IO),
                            (13, ReplyFault::Lost, ESHUTDOWN),
                            (32, ReplyFault::Cancel, ESHUTDOWN),
                        ])
                        .map(|(n, f, w)| (n, f, w, false))
                        .chain((4..=PIPE_MAX).map(|n| (n, ReplyFault::Clean, 0, true)))
                        .chain((0..24).map(|i| (13, ReplyFault::Corrupt(i), ESHUTDOWN, true)))
                        .chain([
                            (7, ReplyFault::Submit, ESHUTDOWN, true),
                            (13, ReplyFault::LastOut, IO, true),
                            (13, ReplyFault::Cancel, ESHUTDOWN, true),
                            (32, ReplyFault::Lost, ESHUTDOWN, true),
                            (13, ReplyFault::Legacy, 0, true),
                        ])
                    {
                        let span = match chunks {
                            7 => 1 << 20,
                            13 => 2 << 20,
                            _ => chunks * PAYLOAD,
                        };
                        let mut postlude = Postlude {
                            target: 0x98765432,
                            job: SampleSubmission {
                                list: Submission {
                                    suffix: None,
                                    tag: 91,
                                    writes: &writes,
                                },
                                offset: 0x100,
                                value: None,
                            },
                            published: false,
                        };
                        let fits = (64 + 104 * chunks - 1) % 1024 + 1 + 208 <= 1024;
                        assert_eq!(postlude_fits(&postlude.job, chunks), fits);
                        let fused = fuse && fits && fault != ReplyFault::Legacy;
                        t = Trial {
                            mode: if fuse && chunks == 7 { 10 } else { 0 },
                            compact: compress && fault != ReplyFault::Legacy,
                            polled: poll_release && fused,
                            keep: keep && fused,
                            fused,
                            chunks,
                            span,
                            fault,
                            scratch: port.scratch,
                            ..Default::default()
                        };
                        let mut encode = |_: u8, _: u64, _: u64, _: u64, w: &mut [u32]| {
                            w[0] = 0;
                            w[14] = 0x12345678;
                            w[15] = if chunks == PIPE_MAX {
                                0x00fa0253
                            } else {
                                0x00fa0353 | ((chunks as u32) << 24)
                            };
                            w[16..].fill(0x5a5a5a5a);
                            Ok(())
                        };
                        let mut tagged = Dispatch {
                            pb: 0,
                            userd: 0x2008c,
                            bell: 0xbb0090,
                            groups: 1,
                            span,
                            tag: 250,
                            src: src.as_ptr(),
                            now,
                            published: 0,
                            completed: 0,
                            encode: &mut encode,
                            postlude: fuse.then_some(&mut postlude),
                        };
                        let single = PipeOps {
                            compact: compress.then_some(dispatch),
                            retain: keep.then_some(retain),
                            poll_release,
                            postlude: fuse,
                            receive: ops.receive.filter(|_| fault != ReplyFault::Legacy),
                            ..ops
                        };
                        assert_eq!(
                            unsafe { single.dispatch_groups(&mut tagged) }
                                .err()
                                .unwrap_or(0),
                            want,
                            "{chunks} {fault:?}"
                        );
                        assert!(!t.bad);
                        assert_eq!(
                            t.retained,
                            (t.keep && want == 0).then_some(249u8.wrapping_add(chunks as u8))
                        );
                        assert_eq!(
                            tagged.postlude.as_ref().is_some_and(|p| p.published),
                            fused && want == 0
                        );
                        assert_eq!(
                            tagged.postlude.as_ref().and_then(|p| p.job.value),
                            (fused && want == 0 && t.mode != 10).then_some([12, 0, 0, 42 << 24])
                        );
                        assert_eq!(t.sent, chunks);
                        assert_eq!(t.pending, [false, false]);
                        if want == 0 {
                            if fault == ReplyFault::Legacy {
                                assert_eq!(t.requests, [(1, 250), (0, 250)]);
                            } else {
                                assert_eq!(t.requests, [(1, 250)]);
                            }
                            assert_eq!((tagged.published, tagged.completed), (1, 1));
                        } else {
                            assert_eq!(t.requests, [(1, 250), (255, 250)]);
                            if fault == ReplyFault::LastOut {
                                assert_eq!((tagged.published, tagged.completed), (1, 0));
                            }
                        }
                    }
                }
                t = Trial {
                    scratch: port.scratch,
                    ..Default::default()
                };
            }
            let mut encode = |i, p, u, b, w: &mut [u32]| {
                assert_eq!((p, u, b), (0x8_0010_0000, 0x8_0012_008c, 0x10bb0090));
                w[0] = u32::from(i);
                Ok(())
            };
            let mut job = Dispatch {
                pb: 0,
                userd: 0x2008c,
                bell: 0xbb0090,
                groups: 2,
                span: GROUP,
                tag: 250,
                src: src.as_ptr(),
                now,
                published: 0,
                completed: 0,
                encode: &mut encode,
                postlude: None,
            };
            assert_eq!(
                unsafe {
                    drive_dispatch(
                        core::ptr::from_mut(&mut job).cast(),
                        core::ptr::from_ref(&ops).cast_mut().cast(),
                    )
                },
                want
            );
            assert!(!t.bad);
            assert_eq!(t.pending, [false, false]);
            if mode == 0 {
                assert_eq!(t.sent, 64);
                assert_eq!(t.requests, [(2, 250), (0, 250)]);
                assert_eq!((job.published, job.completed), (2, 2));
            } else if mode == 8 {
                assert!(t.requests.is_empty());
            } else {
                assert_eq!(t.requests.last(), Some(&(255, 250)));
            }
            if mode == 7 {
                assert_eq!((job.published, job.completed), (2, 1));
            }
        }
    }
}
