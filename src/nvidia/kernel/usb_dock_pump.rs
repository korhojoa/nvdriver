//! USB queue submission. One locked pass owns the channel state. Linux
//! supplies mapping, transport, clock and diagnostic operations. The
//! ring snapshot is disjoint from the reusable pushbuffer chunk.
use super::usb_dock_method::{host_field, CopyBatch, Decoder, HostField, Sink};
use super::usb_dock_mirror::{Client, PinPreview};
use super::usb_dock_packet::{decode_packet, Action, Packet};
use super::usb_dock_recovery::{deadline_reached, transfer_failed, Retry};
use super::usb_dock_semaphore::Semaphore;
use super::usb_dock_writeback::Writeback;

const GET: u64 = 0x88;
const PUT: u64 = 0x8c;
const ENOENT: i32 = -2;
const ERANGE: i32 = -34;

#[repr(C)]
#[derive(Default)]
pub struct Channel {
    get_retry: Retry,
    producer_retry: Retry,
    dec: Decoder,
    pub(super) parent: u32,
    pub(super) object: u32,
    pub(super) entries: u32,
    pub(super) token: u32,
    gp_get: u32,
    forwarded_put: u32,
    pub(super) ring: u64,
    pub(super) userd: u64,
    next_get: usize,
    since: usize,
    pub(super) ready: bool,
    dumped: bool,
    pub(super) outstanding: bool,
    yielding: bool,
}

#[cfg(target_pointer_width = "64")]
const _: () = assert!(core::mem::size_of::<Channel>() == 264);

#[derive(Debug, PartialEq)]
pub(super) enum Failure {
    Reject(i32),
    Transfer(i32),
}

type Result<T> = core::result::Result<T, Failure>;

// Only the initial lookup may classify a range as device-only. Once
// admitted, a missing mirror must stop the submission before publication.
pub(super) fn mapped_failure(rc: i32) -> Failure {
    Failure::Transfer(mapped_status(rc))
}

pub(super) fn mapped_status(rc: i32) -> i32 {
    if rc == ENOENT {
        super::usb_dock_recovery::ESTALE
    } else {
        rc
    }
}

pub(super) fn host_status(rc: i32) -> Result<()> {
    if rc == 0 {
        Ok(())
    } else {
        Err(Failure::Reject(mapped_status(rc)))
    }
}

fn transfer(rc: i32) -> Result<()> {
    if rc == 0 {
        Ok(())
    } else {
        Err(Failure::Transfer(rc))
    }
}

struct Producers<'a> {
    sem: &'a [Semaphore],
    wb: &'a [Writeback],
    channel: u8,
}

impl Producers<'_> {
    fn peer_writes(&self) -> impl Iterator<Item = &Writeback> {
        self.wb
            .iter()
            .filter(|w| !w.available() && w.ch != self.channel)
    }
    fn peer_releases(&self) -> impl Iterator<Item = &Semaphore> {
        self.sem.iter().filter(|s| s.release_conflict(self.channel))
    }
    fn has_peer(&self) -> bool {
        self.peer_writes().next().is_some() || self.peer_releases().next().is_some()
    }
    fn blocked_range(&self, va: u64, bytes: u64) -> bool {
        self.peer_writes().any(|w| w.overlaps_range(va, bytes))
            || self.peer_releases().any(|s| s.overlaps(va, bytes))
    }
}

// A joined source must not combine two gap plans into a larger one.
// Include this channel's writes as well as peers. An earlier release
// can also refresh host pages through a different user registration.
fn split_sources(bus: &mut impl Bus, va: u64, bytes: u64, release: Option<(u64, u32)>) -> bool {
    let p = bus.producers();
    if p.wb
        .iter()
        .any(|w| !w.available() && w.overlaps_range(va, bytes))
        || super::usb_dock_writeback::release_overlaps(p.sem, va, bytes)
    {
        return true;
    }
    let Some((address, width)) = release else {
        return false;
    };
    let Some(s) = p.sem.iter().find(|s| s.used && s.va == address) else {
        // A new release seeds the GPU from the host, never the reverse.
        return false;
    };
    // A changed GPU word is held while a release owns it. Otherwise a
    // changed host counter can trigger a readback in sync_semaphore.
    if s.release {
        return false;
    }
    let n = s.bytes.max(width);
    let last = s.last;
    let mut host = [0; 4];
    n > 16
        || bus.peek(address, &mut host[..(n / 4) as usize], false) != 0
        || !super::usb_dock_semaphore::same_words(n, &host, &last)
}

// Decode against a private copy before any upload, expectation change,
// snapshot allocation or semaphore sync. Actual tracking still validates
// the uploaded bytes: a concurrent host edit must never bypass admission.
struct Preview<'a, B> {
    bus: &'a mut B,
    pending: &'a mut PinPreview,
    blocked: bool,
    conflict: (u64, u64),
    argument: u64,
    wakes_peer: bool,
}
impl<B: Bus> Sink for Preview<'_, B> {
    fn range(&mut self, va: u64, bytes: u64, dir: i32, _: &'static core::ffi::CStr) {
        if va != 0 && bytes != 0 && dir & super::usb_dock_method::WRITE != 0 {
            let producers = self.bus.producers();
            if producers.blocked_range(va, bytes) {
                self.blocked = true;
                self.conflict = (va, bytes);
            }
            if dir & super::usb_dock_method::RELEASE_BIT != 0 {
                self.wakes_peer |= Semaphore::peer_waits_at(producers.sem, producers.channel, va);
            }
        }
    }
    fn expect(&mut self, _: u64, _: u8, _: Option<u32>) {}
    fn pins(&mut self, argument: u64) {
        self.argument = argument;
        let owner = self.bus.pin_owner();
        if self.blocked || owner.is_null() {
            return;
        }
        let producers = self.bus.producers();
        // SAFETY: the bus pins the owner for the entire pump pass.
        self.blocked = unsafe {
            self.pending.conflicts(owner, argument, |va, bytes| {
                self.conflict = (va, bytes);
                producers.blocked_range(va, bytes)
            })
        };
    }
    fn table(&mut self, base: u64, bytes: u32, target: u64) {
        // SAFETY: the bus pins the owner for the entire preview.
        unsafe {
            self.pending
                .remember(self.bus.pin_owner(), base, bytes, target)
        };
    }
    fn trace(&mut self, _: u32, _: u64, _: u32) {}
    fn read_qmd(&mut self, va: u64, words: &mut [u32; 64]) -> core::result::Result<bool, i32> {
        self.bus.methods().read_qmd(va, words)
    }
}

trait Bus {
    fn pin_owner(&self) -> *mut Client;
    fn producers(&self) -> Producers<'_>;
    fn peek(&mut self, va: u64, words: &mut [u32], gpu: bool) -> i32;
    type Methods: Sink;
    fn can_submit(&self) -> bool {
        true
    }
    fn begin_submission(&mut self) {}
    fn wants_postlude(&self) -> bool {
        false
    }
    fn finish_batch(&mut self, batch: &mut CopyBatch) -> bool {
        batch.drain_copy(self.methods());
        false
    }
    fn drain_source(&mut self, _postlude: *mut core::ffi::c_void) -> Result<()> {
        Ok(())
    }
    fn methods(&mut self) -> &mut Self::Methods;
    fn error(&self) -> i32;
    fn select(&mut self, channel: u8);
    fn read(&self, offset: u64) -> u32;
    fn lookup(&mut self, va: u64, bytes: u64) -> i32;
    fn upload(&mut self, va: u64, dst: &mut [u32]) -> i32;
    fn flush(&mut self) -> i32;
    fn ordered(
        &mut self,
        _ring: u64,
        _words: &[u32],
        _put_at: u64,
        _put: u32,
        _token: u32,
        _fused: bool,
    ) -> Option<Result<()>> {
        None
    }
    fn ring(&mut self, offset: u64, words: &[u32]) -> i32;
    fn put(&mut self, offset: u64, value: u32) -> i32;
    fn kick(&mut self, token: u32) -> i32;
    fn get(&mut self, offset: u64, value: &mut u32) -> i32;
    fn reflect(&mut self, offset: u64, value: u32);
    fn now(&self) -> usize;
    fn entry(&self, _index: u32, _va: u64, _words: u32, _lo: u32, _hi: u32) {}
    fn trace(&self, _index: u32, _va: u64, _words: u32, _segment: Option<&[u32]>) {}
    fn profile(&mut self, _token: u32, _entries: u32, _put: u32, _rc: i32) {}
    fn stall(&mut self, _get: u32, _scratch: &mut [u32], _ring: u64, _entries: u32) {}
}

fn ring_entry(bus: &impl Bus, ring: u64, index: u32) -> (u32, u32, u64, u32) {
    let offset = ring + 8 * u64::from(index);
    let lo = bus.read(offset);
    let hi = bus.read(offset + 4);
    let (va, words) = entry_fields(lo, hi);
    (lo, hi, va, words)
}

fn entry_fields(lo: u32, hi: u32) -> (u64, u32) {
    (
        u64::from(lo & !3) | (u64::from(hi & 0xff) << 32),
        (hi >> 10) & 0x1f_ffff,
    )
}

trait Inspection: Bus {
    fn report_entry(&self, get: u32, index: u32, va: u64, words: u32, rc: i32, preview: &[u32]);
    fn payload(&self, high: bool, value: u32);
    fn host_execution(&mut self, entry: u32, word: u32, address: u64, payload: u64, execute: u32);
    fn execution(
        &self,
        address: u64,
        value: u32,
        op: u32,
        host: &[u32; 2],
        gpu: &[u32; 2],
        status: [i32; 2],
    );
}

// Read-only scheduling probe. Use the same class and packet decoder
// as submission, but never project memory, chase launch pointers or
// publish a release. Unsupported commands give no scheduling hint.
struct CounterProbe {
    address: u64,
    have: u32,
    want: u32,
    value: Option<u32>,
    advances: bool,
}
impl Sink for CounterProbe {
    fn range(&mut self, va: u64, _: u64, dir: i32, _: &'static core::ffi::CStr) {
        if va == self.address
            && dir & super::usb_dock_method::RELEASE_BIT != 0
            && let Some(v) = self.value.take()
        {
            self.advances |=
                v != self.have && v.wrapping_sub(self.have) <= self.want.wrapping_sub(self.have);
        }
    }
    fn expect(&mut self, value: u64, len: u8, op: Option<u32>) {
        self.value = (len == 4 && op.is_none()).then_some(value as u32);
    }
    fn pins(&mut self, _: u64) {}
    fn table(&mut self, _: u64, _: u32, _: u64) {}
    fn trace(&mut self, _: u32, _: u64, _: u32) {}
    fn read_qmd(&mut self, _: u64, _: &mut [u32; 64]) -> core::result::Result<bool, i32> {
        Err(-95)
    }
}

// A copy can advance a compute wait even when no direct pointer in
// the launch identifies the destination. Inspect only the pending head.
// Bound work per peer to small entries, including a standalone release.
// The normal decoder remains responsible for all submission decisions.
#[inline(never)]
fn advances_wait(bus: &mut impl Bus, peer: &Channel, address: u64, have: u32, want: u32) -> bool {
    if !peer.ready
        || peer.forwarded_put >= peer.entries
        || !peer
            .queued_put(|off| bus.read(off))
            .is_some_and(|put| put < peer.entries)
    {
        return false;
    }
    let (_, _, va, n) = ring_entry(bus, peer.ring, peer.forwarded_put);
    // An opaque zero keeps x86_64 from filling the array with memset.
    let mut words = [core::hint::black_box(0u32); 64];
    let Some(data) = words.get_mut(..n as usize) else {
        return false;
    };
    if n == 0 || bus.peek(va, data, false) != 0 {
        return false;
    }
    let mut packet = Packet::default();
    let mut storage = core::mem::MaybeUninit::uninit();
    let dec = super::usb_dock_layout::preview_copy(&peer.dec, &mut storage);
    let mut probe = CounterProbe {
        address,
        have,
        want,
        value: None,
        advances: false,
    };
    for (i, &word) in data.iter().enumerate() {
        match decode_packet(&mut packet, word, n - i as u32 - 1) {
            Action::Skip => continue,
            Action::Dispatch | Action::Immediate => {
                if packet.dispatch_method(dec, &mut probe, false).is_err() {
                    return false;
                }
            }
            _ => return false,
        }
    }
    probe.advances
}

// A compute entry can upload its arguments before acquiring the peer
// counter. Accept only complete single-row inline writes outside every
// host mapping. No launch, macro, mapped store or release may precede it.
fn setup_prefix(bus: &mut impl Bus, data: &[u32]) -> Option<(usize, bool)> {
    let mut arguments = 0;
    let mut mapped = false;
    let owner = bus.pin_owner();
    if owner.is_null() {
        return None;
    }
    let mut off = 0;
    while let Some(header) = data.get(off..off + 9) {
        let sub = header[0] & 0xe000;
        if header[0] != (0x20020062 | sub) {
            break;
        }
        let len = header[4];
        if header[1] > 0x1ffff
            || header[3] != (0x20020060 | sub)
            || header[5] != 1
            || header[6] != (0x2001006c | sub)
            || header[7] != 0x41
            || len == 0
            || len & 3 != 0
            || len / 4 > 0x1fff
            || header[8] != (0x6000006d | sub | ((len / 4) << 16))
        {
            return None;
        }
        let dst = super::usb_dock_method::pair(header[2], header[1]);
        let start = off + 9;
        off += 9 + (len / 4) as usize;
        if off > data.len() || dst == 0 || bus.lookup(dst, len.into()) != ENOENT {
            return None;
        }
        // A direct pin can justify a brief yield without a known producer.
        if dst == arguments && !mapped {
            let mut preview = PinPreview::default();
            mapped = data[start..off].as_chunks::<2>().0.iter().any(|p| {
                let va = super::usb_dock_method::pair(p[0], p[1]);
                // SAFETY: the owner stays pinned throughout this pump pass.
                va != 0
                    && va != u64::MAX
                    && unsafe { preview.conflicts(owner, va, |base, n| va.wrapping_sub(base) < n) }
            });
        }
        arguments = super::usb_dock_method::argument_start(dst, len);
    }
    Some((off, mapped))
}

// Scheduling hint only. The original hardware acquire and all admission
// checks still run, including on an inconclusive peek.
#[inline(never)]
fn waiting_submission(
    bus: &mut impl Bus,
    va: u64,
    words: u32,
    segment: &mut [u32],
    short_yield: &mut bool,
    peers: (&[Channel], &[Channel]),
) -> bool {
    let mut prefix = [0; 8];
    if words < 8 || bus.peek(va, &mut prefix, false) != 0 {
        return false;
    }
    let mut remaining = words;
    let compute = prefix[0] & !0xe000 == 0x20020062;
    let mut direct = false;
    if compute {
        // Bound speculative work and borrow the pump scratch before decode.
        let Some(data) = segment.get_mut(..(words as usize).min(512)) else {
            return false;
        };
        if bus.peek(va, data, false) != 0 {
            return false;
        }
        let Some((off, mapped)) = setup_prefix(bus, data) else {
            return false;
        };
        let Some(wait) = data.get(off..off + 8) else {
            return false;
        };
        for (dst, src) in prefix.iter_mut().zip(wait) {
            *dst = *src;
        }
        direct = mapped;
        remaining -= off as u32;
    }
    let mut packet = Packet::default();
    let (mut address, mut payload) = (0, 0);
    let mut chained = false;
    for (i, &word) in prefix.iter().enumerate() {
        let action = decode_packet(&mut packet, word, remaining - i as u32 - 1);
        if i == 0 || i == 6 {
            if action != Action::Skip {
                return false;
            }
        } else if action != Action::Dispatch {
            return false;
        } else if i == 7 {
            // A second semaphore packet can precede the release of a
            // pin held by the previous launch. Split before the first
            // wait only when a peer can advance that exact counter.
            chained = !compute && packet.method == 0x5c;
            if !chained && packet.method != if compute { 0x188 } else { 0x400 } {
                return false;
            }
        } else {
            if packet.method != 0x5c + (i as u32 - 1) * 4 {
                return false;
            }
            let field = host_field(&mut address, &mut payload, packet.method, packet.value);
            if i == 5 && !matches!(field, HostField::Execute(3)) {
                return false;
            }
        }
    }
    let wide = prefix[5] & (1 << 24) != 0;
    let mut value = [0; 4];
    if !wide {
        payload = u64::from(payload as u32);
    }
    if address == 0
        || bus.peek(address, &mut value[..if wide { 2 } else { 1 }], false) != 0
        || super::usb_dock_semaphore::acquire_met(3, wide, payload, &value) != Some(false)
    {
        return false;
    }
    // A matching producer gets the same bounded turn as a waiting copy.
    // Speculative direct pins keep their original, shorter GET interval.
    let matched = (compute || chained)
        && !wide
        && prefix[5] & (1 << 12) != 0
        && peers
            .0
            .iter()
            .chain(peers.1)
            .any(|p| advances_wait(bus, p, address, value[0], payload as u32));
    *short_yield = compute && !matched;
    (!compute && !chained) || direct || matched
}

// Limit fault diagnostics to method boundaries and control operands.
// Never print inline data, application arguments or memory contents.
#[cfg(not(test))]
#[inline(never)]
fn report_methods(ch: u8, entry: u32, words: &[u32]) {
    let mut packet = Packet::default();
    let mut remaining = 64;
    for (i, &word) in words.iter().enumerate() {
        match decode_packet(&mut packet, word, (words.len() - i - 1) as u32) {
            Action::Skip => continue,
            Action::Dispatch | Action::Immediate => (),
            _ => break,
        }
        let method = packet.method;
        if method == 0x1b4 {
            continue;
        }
        let value = match method {
            0x5c..=0x6c
            | 0x180..=0x190
            | 0x1b0
            | 0x240..=0x248
            | 0x300
            | 0x400..=0x41c
            | 0x1b00..=0x1b0c => packet.value,
            _ => 0,
        };
        // SAFETY: the adapter logs only these scalar values.
        unsafe { linux::nv_rs_dock_method_log(ch.into(), entry, i as u32, method, value) };
        remaining -= 1;
        if remaining == 0 {
            break;
        }
    }
}

// Limit segmented stall inspection to one low counter per entry.
// Larger entries get a bounded host decode, with packet and semaphore state
// preserved across chunks. Never print inline data from the new path.
#[inline(never)]
fn inspect_entry(bus: &mut impl Inspection, get: u32, index: u32, seg: &mut [u32], ring: u64) {
    let (_, _, va, n) = ring_entry(bus, ring, index);
    let count = n as usize;
    let segmented = count > seg.len();
    if count == 0
        || (segmented && (seg.len() < 16 || count > 65536 || count.div_ceil(seg.len()) > 4))
    {
        bus.report_entry(get, index, va, n, -7, &[]);
        return;
    }
    let mut packet = Packet::default();
    let (mut address, mut payload) = (0, 0);
    let mut budget = 16;
    for off in (0..count).step_by(seg.len()) {
        let at = va + 4 * off as u64;
        let size = (count - off).min(seg.len());
        let words = &mut seg[..size];
        let rc = bus.peek(at, words, false);
        if rc != 0 {
            bus.report_entry(get, index, at, size as u32, rc, &[]);
            return;
        }
        if off == 0 {
            let shown = if segmented { 0 } else { count.min(16) };
            bus.report_entry(get, index, va, n, rc, &words[..shown]);
        }
        if bus.error() != 0 {
            return;
        }
        #[cfg(not(test))]
        if !segmented {
            report_methods(bus.producers().channel, index, words);
        }
        for (i, &word) in words.iter().enumerate() {
            let pos = off + i;
            // Keep the existing short-dump handling for small entries.
            let following = if segmented {
                (count - pos - 1) as u32
            } else {
                u32::MAX
            };
            match decode_packet(&mut packet, word, following) {
                Action::Skip => continue,
                Action::Dispatch | Action::Immediate => (),
                _ => return,
            }
            let v = packet.value;
            match host_field(&mut address, &mut payload, packet.method, v) {
                HostField::Other => (),
                HostField::Payload(high) => {
                    if !segmented {
                        bus.payload(high, v)
                    }
                }
                HostField::Execute(op) => {
                    let mut width = 2;
                    if segmented {
                        bus.host_execution(index, pos as u32, address, payload, v);
                        budget -= 1;
                        if budget == 0 {
                            return;
                        }
                        if budget != 15 || op != 3 || address == 0 {
                            continue;
                        }
                        width = 1;
                    }
                    let (mut h, mut g) = ([0; 2], [0; 2]);
                    let hr = bus.peek(address, &mut h[..width], false);
                    if bus.error() != 0 || (segmented && hr != 0) {
                        return;
                    }
                    let gr = bus.peek(address, &mut g[..width], true);
                    bus.execution(address, v, op, &h, &g, [hr, gr]);
                    if bus.error() != 0 || (segmented && gr != 0) {
                        return;
                    }
                }
            }
        }
    }
}

// GET and the ring extent were checked by the pump.
fn inspect_stall(bus: &mut impl Inspection, get: u32, seg: &mut [u32], ring: u64, entries: u32) {
    let mut index = if get == 0 { entries - 1 } else { get - 1 };
    while bus.error() == 0 {
        inspect_entry(bus, get, index, seg, ring);
        if index == get {
            break;
        }
        index = get;
    }
}

struct Timing {
    hz: usize,
    get: usize,
    retry: usize,
}

impl Packet {
    fn dispatch_method(&self, dec: &mut Decoder, sink: &mut impl Sink, pins: bool) -> Result<()> {
        dec.decode_method(sink, self.sub, self.method, self.value, pins)
            .map_err(Failure::Reject)
    }
}

enum Entry {
    Ready,
    PeerRelease,
    Blocked(u64, u64, u64, bool),
}

#[inline(never)]
fn decode_pushbuffer(
    bus: &mut impl Bus,
    dec: &mut Decoder,
    segment: &mut [u32],
    entry: (u32, u64, u32),
    pins: bool,
    mut pending: Option<&mut PinPreview>,
    batch: &mut CopyBatch,
) -> Result<Entry> {
    let (index, va, words) = entry;
    if words == 0 {
        return Ok(Entry::Ready);
    }
    // A wholly device-resident entry has no mirror. A hole detected
    // after preflight is a stale mapping, never a device-only entry.
    match bus.lookup(va, u64::from(words) * 4) {
        ENOENT => {
            if pending.is_none() {
                batch.drain_copy(bus.methods());
                transfer(bus.error())?;
                bus.trace(index, va, words, None);
            }
            return Ok(Entry::Ready);
        }
        0 => (),
        rc => return Err(Failure::Reject(rc)),
    }
    if pending.is_some() && bus.producers().blocked_range(va, u64::from(words) * 4) {
        return Ok(Entry::Blocked(va, u64::from(words) * 4, 0, false));
    }
    let mut packet = Packet::default();
    let mut wakes_peer = false;
    let mut decoding = true;
    let mut off = 0;
    while off < words {
        let n = (words - off).min(segment.len() as u32);
        let chunk = &mut segment[..n as usize];
        let at = va + u64::from(off) * 4;
        if pending.is_some() {
            host_status(bus.peek(at, chunk, false))?;
        } else {
            if batch.overlaps_entry(at, u64::from(n) * 4) {
                batch.drain_copy(bus.methods());
                transfer(bus.error())?;
            }
            match bus.upload(at, chunk) {
                0 => (),
                rc => return Err(mapped_failure(rc)),
            }
        }
        if decoding {
            for (j, &word) in chunk.iter().enumerate() {
                match decode_packet(&mut packet, word, words - off - j as u32 - 1) {
                    Action::Skip => continue,
                    Action::Dispatch | Action::Immediate => {
                        if let Some(pending) = pending.as_deref_mut() {
                            let mut check = Preview {
                                bus,
                                pending,
                                blocked: false,
                                conflict: (0, 0),
                                argument: 0,
                                wakes_peer: false,
                            };
                            packet.dispatch_method(dec, &mut check, pins)?;
                            wakes_peer |= check.wakes_peer;
                            if check.blocked {
                                return Ok(Entry::Blocked(
                                    check.conflict.0,
                                    check.conflict.1,
                                    check.argument,
                                    check.argument != 0 && check.pending.all_selected,
                                ));
                            }
                        } else {
                            if batch.split_before_launch(
                                dec,
                                packet.method,
                                packet.value,
                                |va, n, release| split_sources(bus, va, n, release),
                            ) {
                                batch.drain_copy(bus.methods());
                                transfer(bus.error())?;
                            }
                            if let Err(rc) = dec.decode_for_upload(
                                bus.methods(),
                                packet.sub,
                                packet.method,
                                packet.value,
                                pins,
                                batch,
                            ) {
                                // Show the methods this entry gave the decoder.
                                #[cfg(not(test))]
                                report_methods(bus.producers().channel, index, chunk);
                                return Err(Failure::Reject(rc));
                            }
                        }
                        transfer(bus.error())?;
                    }
                    Action::End => {
                        decoding = false;
                        break;
                    }
                    action @ (Action::Truncated | Action::Unsupported) => {
                        #[cfg(not(test))]
                        report_methods(bus.producers().channel, index, chunk);
                        let rc = if matches!(action, Action::Truncated) {
                            -22
                        } else {
                            -95
                        };
                        return Err(Failure::Reject(rc));
                    }
                }
            }
        }
        off += n;
    }
    if pending.is_none() && words <= 64 && words as usize <= segment.len() {
        bus.trace(index, va, words, Some(&segment[..words as usize]));
    }
    Ok(if wakes_peer {
        Entry::PeerRelease
    } else {
        Entry::Ready
    })
}

impl Channel {
    // A speculative yield must never consume the producer conflict budget.
    // Once a conflict is pending, later hints cannot restart its deadline.
    fn producer_blocked(&mut self, now: usize, retry: usize) -> bool {
        if self.yielding {
            self.yielding = false;
            self.producer_retry.pending = false;
        }
        self.producer_retry.elapsed(now, retry)
    }

    pub(super) fn queued_put(&self, read: impl FnOnce(u64) -> u32) -> Option<u32> {
        let put = read(self.userd + PUT);
        (put != self.forwarded_put || put >= self.entries).then_some(put)
    }

    pub(super) fn retry_pending(&self) -> bool {
        self.ready && (self.producer_retry.pending || self.get_retry.pending)
    }

    pub(super) fn needs_pump(&self) -> bool {
        (self.ready && self.outstanding) || self.retry_pending()
    }

    // All uploads and validation precede publication. A failed posted
    // write must never advance the software PUT or replay the doorbell.
    fn publish(&self, bus: &mut impl Bus, snapshot: &[u32], put: u32, fused: bool) -> Result<()> {
        let mut i = self.forwarded_put;
        // A single contiguous span fits in one ordered USB list. A wrap
        // retains the existing two-write path. Never retry a submitted list.
        for combine in [true, false] {
            if combine && !fused {
                continue;
            }
            if !combine {
                if fused {
                    bus.drain_source(core::ptr::null_mut())?;
                }
                transfer(bus.flush())?;
            }
            if put <= i {
                continue;
            }
            let words = &snapshot[2 * i as usize..2 * put as usize];
            if let Some(rc) = bus.ordered(
                self.ring + 8 * u64::from(i),
                words,
                self.userd + PUT,
                put,
                self.token,
                combine,
            ) {
                return rc;
            }
        }
        while i != put {
            let end = if put > i { put } else { self.entries };
            transfer(bus.ring(
                self.ring + 8 * u64::from(i),
                &snapshot[2 * i as usize..2 * end as usize],
            ))?;
            i = if end == self.entries { 0 } else { end };
        }
        transfer(bus.put(self.userd + PUT, put))?;
        transfer(bus.kick(self.token))
    }

    fn forward_entries(
        &mut self,
        bus: &mut impl Bus,
        segment: &mut [u32],
        snapshot: &mut [u32],
        pins: bool,
        time: &Timing,
        peers: (&[Channel], &[Channel]),
    ) -> Result<bool> {
        let retry = time.retry;
        let put = self.queued_put(|off| bus.read(off));
        if put.is_some_and(|p| p >= self.entries)
            || self.forwarded_put >= self.entries
            || self.entries as usize > snapshot.len() / 2
        {
            return Err(Failure::Reject(ERANGE));
        }
        let Some(put) = put else {
            self.producer_retry.pending = false;
            return Ok(false);
        };
        let indices = (self.forwarded_put..self.entries)
            .chain(0..put)
            .take_while(|&i| i != put);
        // A producer can finish between passes. Snapshot the whole ring
        // before any upload even if no peer is left on the retry.
        for i in indices.clone() {
            let at = 2 * i as usize;
            let (lo, hi, _, _) = ring_entry(bus, self.ring, i);
            snapshot[at] = lo;
            snapshot[at + 1] = hi;
        }
        let entries = indices.map(|i| {
            let at = 2 * i as usize;
            let (lo, hi) = (snapshot[at], snapshot[at + 1]);
            let (va, words) = entry_fields(lo, hi);
            (i, lo, hi, va, words)
        });
        let mut publish_end = put;
        let mut split_hint = None;
        for (i, _, _, va, words) in entries.clone() {
            let mut short_yield = false;
            if waiting_submission(bus, va, words, segment, &mut short_yield, peers) {
                if i != self.forwarded_put {
                    publish_end = i;
                    split_hint = Some(short_yield);
                    break;
                }
                // The GPU may see an unmirrored store. Give other queues
                // a bounded turn, then let the hardware evaluate the wait.
                if !self.producer_retry.pending || self.yielding {
                    self.yielding = true;
                    if !self
                        .producer_retry
                        .elapsed(bus.now(), if short_yield { time.get } else { retry })
                    {
                        return Ok(true);
                    }
                }
            }
        }
        if bus.producers().has_peer() {
            let mut release_end = None;
            let mut storage = core::mem::MaybeUninit::uninit();
            let probe = super::usb_dock_layout::preview_copy(&self.dec, &mut storage);
            let mut pending = PinPreview::default();
            for (i, _, _, va, words) in entries.clone().take_while(|e| e.0 != publish_end) {
                match decode_pushbuffer(
                    bus,
                    probe,
                    segment,
                    (i, va, words),
                    pins,
                    Some(&mut pending),
                    &mut CopyBatch::default(),
                )? {
                    Entry::Ready => (),
                    Entry::PeerRelease => release_end = Some((i + 1) % self.entries),
                    Entry::Blocked(addr, len, arg, all) => {
                        // A later conflict must not withhold the release a
                        // peer needs to finish. Stop at a complete entry and
                        // recheck the untouched suffix on the next pass.
                        let Some(end) = release_end else {
                            if self.producer_blocked(bus.now(), retry) {
                                #[cfg(not(test))]
                                unsafe {
                                    linux::nv_rs_dock_conflict(i, addr, len, arg, all);
                                    if let Some(dst) = segment.get_mut(..words as usize) {
                                        if bus.peek(va, dst, false) == 0 {
                                            report_methods(bus.producers().channel, i, dst);
                                        }
                                    }
                                    // GET can equal PUT even while a hardware acquire
                                    // blocks the last entry. Inspect host mirrors only
                                    // after the conflict deadline, before teardown.
                                    let mut writers = 0u64;
                                    let queues = peers;
                                    let peers = bus.producers();
                                    for w in
                                        peers.peer_writes().filter(|w| w.overlaps_range(addr, len))
                                    {
                                        writers |= 1u64.checked_shl(w.ch.into()).unwrap_or(0);
                                        linux::nv_rs_dock_conflict(
                                            u32::from(w.ch)
                                                + if w.view.is_null() { 0 } else { 512 },
                                            w.va,
                                            w.bytes.into(),
                                            w.seq.into(),
                                            w.lingering,
                                        );
                                    }
                                    for s in peers.peer_releases().filter(|s| s.overlaps(addr, len))
                                    {
                                        linux::nv_rs_dock_conflict(
                                            256 + u32::from(s.ch),
                                            s.va,
                                            s.bytes.into(),
                                            s.seq.into(),
                                            false,
                                        );
                                    }
                                    for (ch, peer) in queues.0.iter().enumerate().chain(
                                        queues
                                            .1
                                            .iter()
                                            .enumerate()
                                            .map(|(k, p)| (queues.0.len() + 1 + k, p)),
                                    ) {
                                        if ch >= 64
                                            || writers & (1u64 << ch) == 0
                                            || !peer.ready
                                            || peer.forwarded_put >= peer.entries
                                        {
                                            continue;
                                        }
                                        let last = peer
                                            .forwarded_put
                                            .checked_sub(1)
                                            .unwrap_or(peer.entries - 1);
                                        let (_, _, at, count) = ring_entry(bus, peer.ring, last);
                                        if count != 0
                                            && let Some(data) = segment.get_mut(..count as usize)
                                            && bus.peek(at, data, false) == 0
                                        {
                                            report_methods(ch as u8, last, data);
                                        }
                                    }
                                };
                                #[cfg(test)]
                                let _ = (addr, len, arg, all);
                                return Err(Failure::Reject(-16));
                            }
                            return Ok(true);
                        };
                        publish_end = end;
                        split_hint = None;
                        break;
                    }
                }
            }
        }
        self.producer_retry.pending = false;
        bus.begin_submission();
        let mut count = 0;
        let mut batch = CopyBatch::default();
        for (i, lo, hi, va, words) in entries.take_while(|e| e.0 != publish_end) {
            bus.entry(i, va, words, lo, hi);
            batch.final_entry =
                i + 1 == publish_end && publish_end > self.forwarded_put && bus.wants_postlude();
            decode_pushbuffer(
                bus,
                &mut self.dec,
                segment,
                (i, va, words),
                pins,
                None,
                &mut batch,
            )?;
            count += 1;
        }
        let fused = bus.finish_batch(&mut batch);
        transfer(bus.error())?;
        let result = self.publish(bus, snapshot, publish_end, fused);
        bus.profile(
            self.token,
            count,
            publish_end,
            match &result {
                Err(Failure::Transfer(rc)) => *rc,
                _ => 0,
            },
        );
        result?;
        // Idle time before this kick is not a GPU stall. A later kick
        // while waiting for GET must not move the diagnostic deadline.
        if !self.outstanding {
            self.since = bus.now();
        }
        self.forwarded_put = publish_end;
        self.outstanding = true;
        self.yielding = split_hint.is_some();
        if publish_end != put {
            let ticks = if split_hint == Some(true) {
                time.get
            } else {
                retry
            };
            self.producer_retry.elapsed(bus.now(), ticks);
        }
        Ok(self.producer_retry.pending)
    }

    // GP_GET returns ring space. The release pass independently owns
    // completion. A deferred or failed read keeps this queue runnable.
    fn poll_get(
        &mut self,
        bus: &mut impl Bus,
        time: &Timing,
        segment: &mut [u32],
        submitted: bool,
    ) -> Result<()> {
        if !self.outstanding {
            return Ok(());
        }
        let now = bus.now();
        if self.next_get != 0
            && !deadline_reached(now, self.next_get)
            && !(self.get_retry.pending && self.get_retry.retry_due(now))
        {
            return Ok(());
        }
        // A busy producer has room to keep submitting while less than
        // a quarter of the ring has been posted since the last GET.
        // Keep the original deadline on wrap, retry and idle passes.
        if submitted
            && self.next_get != 0
            && !self.get_retry.pending
            && !self.producer_retry.pending
            && self.forwarded_put > self.gp_get
            && self.forwarded_put - self.gp_get < self.entries / 4
            && !deadline_reached(now, self.next_get.wrapping_add(time.get.saturating_mul(3)))
        {
            return Ok(());
        }
        self.next_get = now.wrapping_add(time.get);
        let mut get = 0;
        let rc = bus.get(self.userd + GET, &mut get);
        let now = bus.now();
        let mut error = bus.error();
        if transfer_failed(&mut self.get_retry, &mut error, rc, now, time.retry) {
            return transfer(error);
        }
        transfer(error)?;
        if get >= self.entries {
            return Err(Failure::Transfer(ERANGE));
        }
        bus.reflect(self.userd + GET, get);
        if get != self.gp_get || get == self.forwarded_put {
            self.since = now;
            self.dumped = false;
        } else if !self.dumped && now.wrapping_sub(self.since.wrapping_add(time.hz)) as isize > 0 {
            self.dumped = true;
            bus.stall(get, segment, self.ring, self.entries);
            // Stall diagnostics may read through the shared SRAM window.
            transfer(bus.error())?;
        }
        self.gp_get = get;
        self.outstanding = get != self.forwarded_put;
        Ok(())
    }
}

/// Check the clock only between independent groups. Always run at
/// least one group, including when a tick elapsed during setup.
pub(super) struct ServiceSlice {
    deadline: usize,
    last: Option<usize>,
}
impl ServiceSlice {
    pub(super) fn new(now: usize, ticks: usize) -> Self {
        Self {
            deadline: now.wrapping_add(ticks),
            last: None,
        }
    }
    pub(super) fn defer_group(&mut self, group: usize, now: usize) -> bool {
        if self.last.is_some_and(|last| last != group) && deadline_reached(now, self.deadline) {
            return true;
        }
        self.last = Some(group);
        false
    }
}

fn pump_channels(
    bus: &mut impl Bus,
    channels: &mut [Channel],
    segment: &mut [u32],
    snapshot: &mut [u32],
    time: &Timing,
    pins: bool,
    resume: &mut u8,
) -> Result<bool> {
    transfer(bus.error())?;
    if channels.len() > 256 || segment.is_empty() {
        return Err(Failure::Reject(-22));
    }
    // Bound a sweep by the existing GET service interval. Never suspend
    // inside a channel: the snapshot, held uploads and kick are one unit.
    // The next pass borrows the current table again, so a close, resize
    // or slot replacement between passes cannot leave a stale reference.
    let start = usize::from(core::mem::take(resume));
    let start = if start < channels.len() { start } else { 0 };
    let mut slice = ServiceSlice::new(bus.now(), time.get);
    // A resumed pass skips the prefix. Request a fresh sweep even if the
    // suffix is idle: a rearmed doorbell may have rung for the prefix.
    let mut due = start != 0;
    for k in start..channels.len() {
        let (before, rest) = channels.split_at_mut(k);
        let (c, after) = rest.split_first_mut().unwrap();
        if !c.ready {
            continue;
        }
        if slice.defer_group(k, bus.now()) {
            *resume = k as u8;
            return Ok(true);
        }
        bus.select(k as u8);
        // Unmapping the last bell disables submission. Earlier kicks may
        // still need GET, release polling and ordered copy-back.
        let previous = c.forwarded_put;
        if bus.can_submit() {
            due |= c.forward_entries(bus, segment, snapshot, pins, time, (before, after))?;
        }
        c.poll_get(bus, time, segment, previous != c.forwarded_put)?;
        due |= c.outstanding;
    }
    Ok(due)
}

#[cfg(not(test))]
pub(super) mod linux {
    use super::super::usb_dock_method::adapter::Port;
    use super::super::usb_dock_mirror::transfer::linux::OwnedUpload;
    use super::super::usb_dock_semaphore::{ReleaseSample, SEMAPHORES};
    use super::super::usb_dock_writeback::SLOTS;
    use super::*;
    use core::ffi::c_void;
    use core::sync::atomic::{AtomicU64, Ordering};
    type Context = *mut c_void;
    static IMAGE_BEHIND: AtomicU64 = AtomicU64::new(0);
    unsafe extern "C" {
        fn nv_rs_dock_note_image(va: u64, bytes: u32, count: u64, total: u64);
        pub(crate) fn nv_rs_dock_ticks() -> usize;
        pub(crate) fn nv_rs_dock_shadow_word(queue: Context, off: u32) -> u32;
        fn nv_rs_dock_shadow_store(ctx: Context, off: u32, v: u32);
        fn nv_rs_dock_lookup_entry(ctx: Context, va: u64, n: u64) -> i32;
        fn nv_rs_dock_upload_entry(ctx: Context, va: u64, n: u32, dst: *mut u32) -> i32;
        fn nv_rs_dock_submit_flush(ctx: Context) -> i32;
        fn nv_rs_usb_list_sample() -> bool;
        fn nv_rs_dock_new_batch(queue: Context);
        fn nv_rs_usb_postlude() -> bool;
        fn nv_rs_dock_submit_bases(ctx: Context, queue: *mut u64, bell: *mut u64) -> bool;
        fn nv_rs_dock_submit_list(
            ctx: Context,
            job: Context,
            run: unsafe extern "C" fn(Context, Context) -> i32,
        ) -> i32;
        fn nv_rs_dock_submit_ring(ctx: Context, off: u64, src: *const u32, n: u32) -> i32;
        fn nv_rs_dock_submit_put(ctx: Context, off: u64, put: u32) -> i32;
        fn nv_rs_dock_submit_token(ctx: Context, token: u32) -> i32;
        fn nv_rs_dock_submit_get(ctx: Context, off: u64, get: *mut u32) -> i32;
        fn nv_rs_dock_submit_profile(ctx: Context, token: u32, count: u32, put: u32, rc: i32);
        fn nv_rs_dock_trace_entry(ctx: Context, i: u32, va: u64, words: u32, lo: u32, hi: u32);
        fn nv_rs_dock_trace_words(ctx: Context, i: u32, va: u64, words: u32, seg: *const u32);
        pub(super) fn nv_rs_dock_conflict(index: u32, va: u64, bytes: u64, arg: u64, all: bool);
        pub(super) fn nv_rs_dock_method_log(
            ch: u32,
            entry: u32,
            offset: u32,
            method: u32,
            value: u32,
        );
        fn nv_rs_dock_stopped(ctx: Context);
        fn nv_rs_dock_report_entry(
            ctx: Context,
            get: u32,
            index: u32,
            va: u64,
            n: u32,
            rc: i32,
            preview: *const u32,
            len: u32,
        );
        fn nv_rs_dock_report_payload(high: bool, v: u32);
        fn nv_rs_dock_host_execution(
            ch: u32,
            entry: u32,
            word: u32,
            address: u64,
            payload: u64,
            execute: u32,
        );
        fn nv_rs_dock_report_execution(
            va: u64,
            v: u32,
            op: u32,
            h: *const u32,
            g: *const u32,
            hr: i32,
            gr: i32,
        );
    }

    struct Linux<'a> {
        ctx: Context,
        queue: Context,
        port: &'a mut Port,
        channel: *mut u8,
        sem: *const [Semaphore; SEMAPHORES],
        wb: *const [Writeback; SLOTS],
        error: *const i32,
        trace: bool,
        submit: bool,
        seq: *const u32,
        sample: *mut ReleaseSample,
        before: Option<u32>,
        held: Option<OwnedUpload>,
    }
    // SAFETY: the C caller pins the mappings and holds the pump and RM
    // locks for this synchronous pass. No callback retains a buffer.
    impl Bus for Linux<'_> {
        type Methods = Port;
        fn pin_owner(&self) -> *mut Client {
            self.port.owner.cast()
        }
        fn peek(&mut self, va: u64, words: &mut [u32], gpu: bool) -> i32 {
            self.port.peek(va, words, gpu)
        }
        fn producers(&self) -> Producers<'_> {
            // The pump lock pins both disjoint tables. No table borrow
            // crosses a mutating callback into completion tracking.
            unsafe {
                Producers {
                    sem: &*self.sem,
                    wb: &*self.wb,
                    channel: self.channel.read(),
                }
            }
        }
        fn can_submit(&self) -> bool {
            self.submit
        }
        fn begin_submission(&mut self) {
            // SAFETY: queue storage is live for this pump. Tracking updates
            // the sequence during decode, so keep no references across I/O.
            unsafe {
                (*self.sample).width = 0;
                self.before = nv_rs_usb_list_sample().then(|| self.seq.read());
                nv_rs_dock_new_batch(self.queue);
            }
        }
        fn methods(&mut self) -> &mut Port {
            self.port
        }
        fn wants_postlude(&self) -> bool {
            self.before.is_some() && unsafe { nv_rs_usb_postlude() }
        }
        fn finish_batch(&mut self, batch: &mut CopyBatch) -> bool {
            let mut held = batch
                .final_source()
                .filter(|&(va, n)| {
                    !split_sources(self, va, n, None) && self.port.isolated_source(va, n)
                })
                .and_then(|(va, n)| OwnedUpload::retain(self.port.owner, va, n));
            // Only the synchronous range callbacks may arm or drain this upload.
            self.port.pending = held
                .as_mut()
                .map_or(core::ptr::null_mut(), |p| core::ptr::from_mut(p).cast());
            batch.drain_copy(self.port);
            self.port.pending = core::ptr::null_mut();
            self.held = held.filter(|p| p.armed);
            self.held.is_some()
        }
        fn drain_source(&mut self, postlude: Context) -> Result<()> {
            if let Some(mut upload) = self.held.take() {
                super::super::usb_dock_completion::mapped_copy(|host| {
                    upload.drain(self.port.owner, self.port.pci, postlude, host)
                })?;
            }
            Ok(())
        }
        fn error(&self) -> i32 {
            unsafe { self.error.read() }
        }
        fn select(&mut self, k: u8) {
            unsafe { self.channel.write(k) }
        }
        fn read(&self, off: u64) -> u32 {
            unsafe { nv_rs_dock_shadow_word(self.queue, off as u32) }
        }
        fn lookup(&mut self, va: u64, n: u64) -> i32 {
            unsafe { nv_rs_dock_lookup_entry(self.ctx, va, n) }
        }
        fn upload(&mut self, va: u64, dst: &mut [u32]) -> i32 {
            let n = core::mem::size_of_val(dst);
            let rc = unsafe { nv_rs_dock_upload_entry(self.ctx, va, n as u32, dst.as_mut_ptr()) };
            if rc == 0 {
                // SAFETY: the queue lock covers the slots for this pump,
                // and dst holds the n bytes now on the GPU.
                let behind = unsafe {
                    let words = core::slice::from_raw_parts(dst.as_ptr().cast::<u8>(), n);
                    super::super::usb_dock_writeback::wb_note_upload(&*self.wb, va, words) as u64
                };
                // Observation only: how often an image lagged the ring.
                if behind != 0 {
                    let total = IMAGE_BEHIND.fetch_add(behind, Ordering::Relaxed) + behind;
                    unsafe { nv_rs_dock_note_image(va, n as u32, behind, total) };
                }
            }
            rc
        }
        fn flush(&mut self) -> i32 {
            unsafe { nv_rs_dock_submit_flush(self.ctx) }
        }
        // Out of line: inlined, its list buffer took nv_rs_usb_pump over the
        // 1024-byte kernel stack frame limit.
        #[inline(never)]
        fn ordered(
            &mut self,
            ring: u64,
            words: &[u32],
            put_at: u64,
            put: u32,
            token: u32,
            fused: bool,
        ) -> Option<Result<()>> {
            use super::super::usb_dock_transport::{
                drive_list, list_capacity, Segment, Submission,
            };
            let (mut queue, mut bell) = (0, 0);
            if words.len() > list_capacity(3) - 2
                || !unsafe { nv_rs_dock_submit_bases(self.ctx, &mut queue, &mut bell) }
            {
                return None;
            }
            let (Some(ring), Some(put_at)) = (queue.checked_add(ring), queue.checked_add(put_at))
            else {
                return Some(transfer(ERANGE));
            };
            let writes = [
                Segment {
                    bar: 1,
                    offset: ring,
                    data: words,
                },
                Segment {
                    bar: 1,
                    offset: put_at,
                    data: core::slice::from_ref(&put),
                },
                Segment {
                    bar: 0,
                    offset: bell,
                    data: core::slice::from_ref(&token),
                },
            ];
            let mut list = Submission {
                suffix: None,
                tag: put as u8,
                writes: &writes,
            };
            // With postlude enabled, only a held, isolated upload may
            // supply a sample. Other submissions keep the fresh read.
            if let Some(before) = self.before.filter(|_| fused || !self.wants_postlude()) {
                use super::super::usb_dock_mirror::transfer::linux::sample_offset;
                use super::super::usb_dock_transport::{drive_sample, Postlude, SampleSubmission};
                let peers = self.producers();
                // SAFETY: live decode has drained under the same queue lock.
                if let Some(mut item) =
                    ReleaseSample::select(peers.sem, peers.channel, before, unsafe {
                        self.seq.read()
                    })
                    && let Some(offset) = sample_offset(self.port.owner, item.va)
                {
                    let mut job = SampleSubmission {
                        list,
                        offset,
                        value: None,
                    };
                    // SAFETY: the adapter retires both flights synchronously.
                    // Even a missing observation must never replay the list.
                    let rc = if fused {
                        let mut post = Postlude {
                            target: item.target_low(),
                            job,
                            published: false,
                        };
                        if let Err(e) = self.drain_source(core::ptr::from_mut(&mut post).cast()) {
                            return Some(Err(e));
                        }
                        if !post.published {
                            return None;
                        }
                        job = post.job;
                        0
                    } else {
                        unsafe {
                            nv_rs_dock_submit_list(
                                self.ctx,
                                core::ptr::from_mut(&mut job).cast(),
                                drive_sample,
                            )
                        }
                    };
                    if rc == 0
                        && let Some(value) = job.value
                    {
                        item.offset = offset;
                        item.value = value;
                        unsafe { self.sample.write(item) };
                    }
                    return Some(transfer(rc));
                }
            }
            if fused {
                return None;
            }
            // SAFETY: the synchronous adapter holds access until all writes retire.
            Some(transfer(unsafe {
                nv_rs_dock_submit_list(self.ctx, core::ptr::from_mut(&mut list).cast(), drive_list)
            }))
        }
        fn ring(&mut self, off: u64, words: &[u32]) -> i32 {
            unsafe {
                nv_rs_dock_submit_ring(
                    self.ctx,
                    off,
                    words.as_ptr(),
                    core::mem::size_of_val(words) as u32,
                )
            }
        }
        fn put(&mut self, off: u64, v: u32) -> i32 {
            unsafe { nv_rs_dock_submit_put(self.ctx, off, v) }
        }
        fn kick(&mut self, token: u32) -> i32 {
            unsafe { nv_rs_dock_submit_token(self.ctx, token) }
        }
        fn get(&mut self, off: u64, get: &mut u32) -> i32 {
            unsafe { nv_rs_dock_submit_get(self.ctx, off, get) }
        }
        fn reflect(&mut self, off: u64, v: u32) {
            unsafe { nv_rs_dock_shadow_store(self.ctx, off as u32, v) }
        }
        fn now(&self) -> usize {
            unsafe { nv_rs_dock_ticks() }
        }
        fn entry(&self, i: u32, va: u64, n: u32, lo: u32, hi: u32) {
            if self.trace {
                unsafe { nv_rs_dock_trace_entry(self.ctx, i, va, n, lo, hi) }
            }
        }
        fn trace(&self, i: u32, va: u64, n: u32, seg: Option<&[u32]>) {
            if self.trace {
                unsafe {
                    nv_rs_dock_trace_words(
                        self.ctx,
                        i,
                        va,
                        n,
                        seg.map_or(core::ptr::null(), <[u32]>::as_ptr),
                    )
                }
            }
        }
        fn profile(&mut self, token: u32, n: u32, put: u32, rc: i32) {
            unsafe { nv_rs_dock_submit_profile(self.ctx, token, n, put, rc) }
        }
        fn stall(&mut self, get: u32, seg: &mut [u32], ring: u64, entries: u32) {
            unsafe { nv_rs_dock_stopped(self.ctx) }
            inspect_stall(self, get, seg, ring, entries);
        }
    }
    impl Inspection for Linux<'_> {
        fn host_execution(
            &mut self,
            entry: u32,
            word: u32,
            address: u64,
            payload: u64,
            execute: u32,
        ) {
            // SAFETY: the adapter logs only these scalar operands.
            unsafe {
                nv_rs_dock_host_execution(
                    self.channel.read().into(),
                    entry,
                    word,
                    address,
                    payload,
                    execute,
                )
            }
        }
        fn report_entry(&self, get: u32, index: u32, va: u64, n: u32, rc: i32, preview: &[u32]) {
            unsafe {
                nv_rs_dock_report_entry(
                    self.ctx,
                    get,
                    index,
                    va,
                    n,
                    rc,
                    preview.as_ptr(),
                    core::mem::size_of_val(preview) as u32,
                )
            }
        }
        fn payload(&self, high: bool, v: u32) {
            unsafe { nv_rs_dock_report_payload(high, v) }
        }
        fn execution(&self, va: u64, v: u32, op: u32, h: &[u32; 2], g: &[u32; 2], rc: [i32; 2]) {
            unsafe { nv_rs_dock_report_execution(va, v, op, h.as_ptr(), g.as_ptr(), rc[0], rc[1]) }
        }
    }

    /// # Safety
    /// The caller provides count admitted channel records and a zeroed
    /// chunk plus capacity ring entries, disjoint from the method port,
    /// queue flags and all memory written by the I/O callbacks.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn nv_rs_usb_pump(
        ctx: Context,
        queue: Context,
        port: &mut Port,
        channels: *mut Channel,
        count: u32,
        scratch: *mut u32,
        chunk: u32,
        capacity: u32,
        channel: *mut u8,
        sem: *const [Semaphore; SEMAPHORES],
        wb: *const [Writeback; SLOTS],
        error: *const i32,
        rejected: *mut bool,
        due: &mut bool,
        resume: &mut u8,
        hz: u32,
        get: usize,
        retry: usize,
        pins: bool,
        trace: bool,
        submit: bool,
        seq: *const u32,
        sample: *mut ReleaseSample,
    ) -> i32 {
        // The schedule also survives queue retries. A prior pass is stale.
        unsafe { (*sample).width = 0 };
        if count == 0 {
            *due = false;
            *resume = 0;
            return 0;
        }
        if count > 256 || chunk == 0 || capacity > (u32::MAX / 4).saturating_sub(chunk) / 2 {
            return -22;
        }
        let mut bus = Linux {
            ctx,
            queue,
            port,
            channel,
            sem,
            wb,
            error,
            trace,
            submit,
            seq,
            sample,
            before: None,
            held: None,
        };
        // SAFETY: these lengths are the allocation sizes from channel admission.
        let channels = unsafe { core::slice::from_raw_parts_mut(channels, count as usize) };
        let scratch =
            unsafe { core::slice::from_raw_parts_mut(scratch, (chunk + 2 * capacity) as usize) };
        let (segment, snapshot) = scratch.split_at_mut(chunk as usize);
        let time = Timing {
            hz: hz as usize,
            get,
            retry,
        };
        match pump_channels(&mut bus, channels, segment, snapshot, &time, pins, resume) {
            Ok(pending) => {
                *due = pending;
                0
            }
            Err(Failure::Reject(rc)) => {
                unsafe {
                    (*sample).width = 0;
                    rejected.write(true)
                };
                rc
            }
            Err(Failure::Transfer(rc)) => {
                unsafe { (*sample).width = 0 };
                rc
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::super::usb_dock_method::tests::Capture;
    use super::*;

    const BASE: u64 = 0x203a00000;
    const CHUNK: usize = 16384;
    const CLOCK: Timing = Timing {
        hz: 1000,
        get: 50,
        retry: 5000,
    };
    // Reproduce the rejected readguard predicate only in the host fixture.
    fn changed_pin_source(bus: &mut impl Bus, va: u64, bytes: u64) -> bool {
        let end = va.saturating_add(bytes);
        for i in 0..bus.producers().wb.len() {
            let p = bus.producers();
            let w = &p.wb[i];
            if w.lingering
                || w.view.is_null()
                || !w.overlaps_range(va, bytes)
                || !p
                    .sem
                    .iter()
                    .filter_map(Semaphore::open_release)
                    .any(|(ch, seq)| ch == w.ch && w.covered_by(seq))
            {
                continue;
            }
            let mut at = va.max(w.va);
            let limit = end.min(w.va.saturating_add(w.bytes.into()));
            if (at | limit) & 3 != 0 {
                return true;
            }
            let (view, base) = (w.view, w.va);
            let mut host = [0; 96];
            while at < limit {
                let count = ((limit - at) / 4).min(host.len() as u64) as usize;
                if bus.peek(at, &mut host[..count], false) != 0 {
                    return true;
                }
                // SAFETY: the pump lock pins this fragment during host-only
                // preview. The intersection stays inside its live view.
                for word in &host[..count] {
                    if *word
                        != unsafe {
                            view.add((at - base) as usize)
                                .cast::<u32>()
                                .read_unaligned()
                        }
                    {
                        return true;
                    }
                    at += 4;
                }
            }
        }
        false
    }

    #[derive(Default)]
    struct Mock {
        sink: Capture,
        owner: *mut Client,
        sem: Vec<Semaphore>,
        wb: Vec<Writeback>,
        words: Vec<u32>,
        mapped: usize,
        reads: Vec<(u64, usize)>,
        spans: Vec<(u64, Vec<u32>)>,
        shadow: [u32; 8],
        put: u32,
        expected_put: Option<u32>,
        get: u32,
        fail_get: i32,
        fail_upload: i32,
        preview_error: i32,
        source: Option<(u64, Vec<u32>)>,
        counter: Option<u32>,
        fail_write: usize,
        step: usize,
        kicks: Vec<u32>,
        reflected: Vec<u32>,
        now: usize,
        inspections: Vec<(u64, usize, bool)>,
        host_methods: Vec<(u32, u32, u64, u64, u32)>,
        stalled: usize,
        stall_error: i32,
        drain: bool,
        kick_ticks: usize,
        selected: Vec<u8>,
        postlude: Option<i32>,
        attempted: Vec<(u64, u64)>,
        drained: usize,
    }
    impl Mock {
        fn entry_data(words: Vec<u32>) -> Self {
            let mut m = Self {
                mapped: words.len(),
                words,
                put: 1,
                get: 1,
                ..Default::default()
            };
            m.shadow[0] = BASE as u32;
            m.shadow[1] = ((BASE >> 32) as u32) | ((m.words.len() as u32) << 10);
            m
        }
        fn step(&mut self) -> i32 {
            self.step += 1;
            if self.step == self.fail_write {
                -5
            } else {
                0
            }
        }
        fn pass(&mut self, c: &mut Channel) -> Result<bool> {
            pump_channels(
                self,
                core::slice::from_mut(c),
                &mut vec![0; CHUNK],
                &mut [0; 8],
                &CLOCK,
                false,
                &mut 0,
            )
        }
    }

    impl Inspection for Mock {
        fn host_execution(
            &mut self,
            entry: u32,
            word: u32,
            address: u64,
            payload: u64,
            execute: u32,
        ) {
            self.host_methods
                .push((entry, word, address, payload, execute));
        }
        fn report_entry(&self, _: u32, _: u32, _: u64, n: u32, rc: i32, preview: &[u32]) {
            if rc != 0 || !preview.is_empty() {
                assert_eq!(preview.len(), if rc == 0 { n.min(16) as usize } else { 0 });
            }
        }
        fn payload(&self, _: bool, _: u32) {}
        fn execution(&self, _: u64, _: u32, _: u32, _: &[u32; 2], _: &[u32; 2], _: [i32; 2]) {}
    }

    #[test]
    fn segmented_stall_samples_first_wait_once() {
        // GP_GET 963 had 46,773 and 46,526 words in the two entries.
        // Exercise both a packet and a semaphore spanning chunk boundaries.
        let mut bus = Mock::entry_data(vec![0; 46773]);
        let addr = 0x20140ffd0u64;
        let command = [0x20050017, addr as u32, 2, 0x7c5, 0, 0x1003];
        bus.words[CHUNK - 2..CHUNK + 4].copy_from_slice(&command);
        bus.words[2 * CHUNK - 1..2 * CHUNK + 5].copy_from_slice(&command);
        bus.words[2 * CHUNK + 5] = 7 << 29;
        bus.words[2 * CHUNK + 6..2 * CHUNK + 12].copy_from_slice(&command);
        let mut seg = vec![0; CHUNK];
        inspect_entry(&mut bus, 0, 0, &mut seg, 0x1800);
        assert_eq!(
            bus.host_methods,
            [
                (0, CHUNK as u32 + 3, addr, 0x7c5, 0x1003),
                (0, 2 * CHUNK as u32 + 4, addr, 0x7c5, 0x1003)
            ]
        );
        assert_eq!(
            bus.inspections,
            [
                (BASE, CHUNK, false),
                (BASE + 65536, CHUNK, false),
                (addr, 1, false),
                (addr, 1, true),
                (BASE + 131072, 46773 - 2 * CHUNK, false)
            ]
        );
        bus.inspections.clear();
        bus.host_methods.clear();
        bus.words.truncate(CHUNK + 1);
        inspect_entry(&mut bus, 0, 0, &mut seg, 0x1800);
        assert_eq!(bus.inspections.len(), 2);
        assert!(bus.host_methods.is_empty());
        bus.inspections.clear();
        bus.shadow[1] = 2 | (65537 << 10);
        inspect_entry(&mut bus, 0, 0, &mut seg, 0x1800);
        assert!(bus.inspections.is_empty());
        let mut bus = Mock::entry_data(vec![(4 << 29) | (3 << 16) | (0x6c >> 2); CHUNK + 1]);
        inspect_entry(&mut bus, 0, 0, &mut seg, 0x1800);
        assert_eq!(bus.host_methods.len(), 16);
        assert_eq!(bus.inspections, [(BASE, CHUNK, false)]);
    }

    #[test]
    fn diagnostic_wrap_immediate_end_and_failed_transfer() {
        let address = 0x20143fc44u64;
        let execute = (4 << 29) | (3 << 16) | (0x6c >> 2);
        let mut bus = Mock {
            words: vec![
                (1 << 29) | (2 << 16) | (0x5c >> 2),
                address as u32,
                2,
                execute,
                7 << 29,
                execute,
            ],
            ..Default::default()
        };
        for i in [0, 6] {
            bus.shadow[i] = BASE as u32;
            bus.shadow[i + 1] = ((BASE >> 32) as u32) | ((bus.words.len() as u32) << 10);
        }
        let expected = [(BASE, 6, false), (address, 2, false), (address, 2, true)];
        inspect_stall(&mut bus, 0, &mut [0; 6], 0x1800, 4);
        assert_eq!(bus.inspections, expected.repeat(2));
        bus.inspections.clear();
        bus.stalled = 0;
        bus.stall_error = -19;
        inspect_stall(&mut bus, 0, &mut [0; 6], 0x1800, 4);
        assert_eq!(bus.inspections, expected);
        bus.inspections.clear();
        bus.stalled = 0;
        inspect_stall(&mut bus, 0, &mut [execute; 5], 0x1800, 4);
        assert!(bus.inspections.is_empty());
    }

    impl Bus for Mock {
        type Methods = Capture;
        fn pin_owner(&self) -> *mut Client {
            self.owner
        }
        fn peek(&mut self, va: u64, words: &mut [u32], gpu: bool) -> i32 {
            self.inspections.push((va, words.len(), gpu));
            if gpu {
                self.stalled += 1;
                return self.stall_error;
            }
            if self.preview_error != 0 {
                return self.preview_error;
            }
            if matches!(va, 0x20140fff0 | 0x20140ff20) && words.len() == 1 {
                let Some(counter) = self.counter else {
                    return ENOENT;
                };
                words[0] = counter;
                return 0;
            }
            if let Some((start, data)) = &self.source {
                let i = (va.wrapping_sub(*start) / 4) as usize;
                if let Some(span) = data.get(i..i.saturating_add(words.len())) {
                    words.copy_from_slice(span);
                    return 0;
                }
            }
            if va >= BASE && va < BASE + self.words.len() as u64 * 4 {
                let i = ((va - BASE) / 4) as usize;
                if words.len() > self.words.len() - i {
                    return ERANGE;
                }
                words.copy_from_slice(&self.words[i..i + words.len()]);
            }
            0
        }
        fn producers(&self) -> Producers<'_> {
            Producers {
                sem: &self.sem,
                wb: &self.wb,
                channel: *self.selected.last().unwrap(),
            }
        }
        fn can_submit(&self) -> bool {
            !self.drain
        }
        fn methods(&mut self) -> &mut Capture {
            &mut self.sink
        }
        fn wants_postlude(&self) -> bool {
            self.postlude.is_some()
        }
        fn finish_batch(&mut self, batch: &mut CopyBatch) -> bool {
            let source = batch.final_source();
            batch.drain_copy(self.methods());
            if let Some(span) = source {
                self.attempted.push(span);
            }
            source.is_some()
        }
        fn drain_source(&mut self, _: *mut core::ffi::c_void) -> Result<()> {
            self.drained += 1;
            Ok(())
        }
        fn ordered(
            &mut self,
            _: u64,
            _: &[u32],
            _: u64,
            put: u32,
            _: u32,
            fused: bool,
        ) -> Option<Result<()>> {
            if !fused {
                return None;
            }
            assert_eq!(self.step, 0);
            assert_eq!(put, self.expected_put.unwrap_or(self.put));
            self.postlude.filter(|&rc| rc != -11).map(transfer)
        }
        fn error(&self) -> i32 {
            if self.stalled != 0 {
                self.stall_error
            } else {
                0
            }
        }
        fn select(&mut self, i: u8) {
            self.selected.push(i);
        }
        fn read(&self, offset: u64) -> u32 {
            if offset == 0x400 + PUT {
                self.put
            } else {
                self.shadow[((offset - 0x1800) / 4) as usize]
            }
        }
        fn lookup(&mut self, va: u64, n: u64) -> i32 {
            if va < BASE || va - BASE >= self.mapped as u64 * 4 {
                ENOENT
            } else if n > 4 * self.mapped as u64 - (va - BASE) {
                ERANGE
            } else {
                0
            }
        }
        fn upload(&mut self, va: u64, dst: &mut [u32]) -> i32 {
            self.reads.push((va, dst.len()));
            if self.fail_upload != 0 {
                return self.fail_upload;
            }
            let i = ((va - BASE) / 4) as usize;
            dst.copy_from_slice(&self.words[i..i + dst.len()]);
            // Simulate userspace changing a descriptor after it was read.
            self.shadow[0] = 0;
            0
        }
        fn flush(&mut self) -> i32 {
            self.step()
        }
        fn ring(&mut self, off: u64, words: &[u32]) -> i32 {
            self.spans.push((off, words.to_vec()));
            self.step()
        }
        fn put(&mut self, off: u64, v: u32) -> i32 {
            assert_eq!(
                (off, v),
                (0x400 + PUT, self.expected_put.unwrap_or(self.put))
            );
            self.step()
        }
        fn kick(&mut self, token: u32) -> i32 {
            self.now = self.now.wrapping_add(self.kick_ticks);
            self.kicks.push(token);
            self.step()
        }
        fn now(&self) -> usize {
            self.now
        }
        fn get(&mut self, off: u64, get: &mut u32) -> i32 {
            assert_eq!(off, 0x400 + GET);
            *get = self.get;
            self.fail_get
        }
        fn reflect(&mut self, off: u64, v: u32) {
            assert_eq!(off, 0x400 + GET);
            self.reflected.push(v);
        }
        fn stall(&mut self, _: u32, _: &mut [u32], _: u64, _: u32) {
            self.stalled += 1;
        }
    }
    fn channel() -> Channel {
        Channel {
            entries: 4,
            token: 0x20017,
            ring: 0x1800,
            userd: 0x400,
            ready: true,
            ..Default::default()
        }
    }

    fn waiting_copy_fixture() -> Mock {
        // [O] Recorded from channel 13 of a CUDA application on the dock.
        // Complete packets up to the first CE launch.
        let mut bus = Mock::entry_data(vec![
            0x20050017, 0x0140fff0, 2, 0x3d83, 0, 0x1003, 0x20048100, 0x7c, 0x5ebf5400, 0x7e,
            0x047c4200, 0x20018106, 0x5000, 0x200180c0, 0x182,
        ]);
        bus.counter = Some(0x3d7a);
        bus
    }

    fn chained_fixture() -> Mock {
        // [O] Recorded channel 0 entry 356 and channel 13 entry 1.
        let mut bus = Mock::entry_data(vec![
            0x20050017, 0x0140ff20, 2, 5, 0, 0x1003, 0x20050017, 0x0143ff6c, 2, 0xfc6, 0, 3,
        ]);
        bus.counter = Some(1);
        bus.put = 2;
        bus.shadow[2] = (BASE + 48) as u32;
        bus.shadow[3] = ((BASE >> 32) as u32) | (21 << 10);
        bus.words.extend([
            0x20050017, 0x0140fff0, 2, 0x3d5d, 0, 0x1003, 0x20048100, 0x7d, 0x5f5400, 0x7d,
            0xdc9c4200, 0x20018106, 0x5000, 0x200180c0, 0x182, 0x20038090, 2, 0x0140ff20, 2,
            0x200180c0, 0x14,
        ]);
        bus
    }

    #[test]
    fn read_guard_needs_a_live_snapshot_and_its_own_later_release() {
        use super::super::usb_dock_completion::tests::Handoff;
        use super::super::usb_dock_method::{RELEASE_BIT, WRITE};
        const SRC: u64 = 0x7dc41d7c00;
        const RELEASE: u64 = 0x20140fff0;
        let mut snapshot = vec![0; 31040];
        let mut q = Handoff::pin(SRC, 31040, &mut snapshot, 1, 122501);
        q.submit(1, 1, 2, &[(RELEASE, 16, WRITE | RELEASE_BIT)]);
        let mut bus = Mock::default();
        bus.select(13);
        bus.wb.push(core::mem::take(q.reservation()));
        let mut data = vec![0; 7760];
        *data.last_mut().unwrap() = 7;
        bus.source = Some((SRC, data));
        assert!(!changed_pin_source(&mut bus, SRC, 31040));
        bus.sem.push(core::mem::take(q.release_slot(RELEASE)));
        bus.sem[0].ch = 0;
        assert!(!changed_pin_source(&mut bus, SRC, 31040));
        bus.sem[0].ch = 1;
        bus.sem[0].seq = 122502;
        assert!(!changed_pin_source(&mut bus, SRC, 31040));
        bus.sem[0].seq = 122503;
        assert!(!changed_pin_source(&mut bus, SRC + 31040, 4));
        assert!(bus.inspections.is_empty());
        assert!(!changed_pin_source(&mut bus, SRC, 31036));
        assert!(changed_pin_source(&mut bus, SRC, 31040));
        assert!(changed_pin_source(&mut bus, SRC + 31036, 16));
        bus.wb[0].lingering = true;
        assert!(!changed_pin_source(&mut bus, SRC, 31040));
        bus.wb[0].lingering = false;
        bus.wb[0].view = core::ptr::null_mut();
        assert!(!changed_pin_source(&mut bus, SRC, 31040));
        assert!(bus.inspections.iter().all(|i| !i.2));
    }

    impl Mock {
        fn replay_guard(
            &mut self,
            c: &mut Channel,
            q: &mut super::super::usb_dock_completion::tests::Handoff,
            reader: u8,
            release: u64,
            (src, n): (u64, u64),
        ) -> Result<bool> {
            let bus = self;
            bus.select(reader);
            bus.wb.push(core::mem::take(q.reservation()));
            let slot = q.release_slot(release);
            bus.sem.push(core::mem::take(slot));
            let result = if changed_pin_source(bus, src, n) {
                if c.producer_blocked(bus.now(), CLOCK.retry) {
                    Err(Failure::Reject(-16))
                } else {
                    Ok(true)
                }
            } else {
                c.forward_entries(bus, &mut [0; 64], &mut [0; 8], false, &CLOCK, (&[], &[]))
            };
            // Restore the original slot, including ordering metadata.
            *slot = bus.sem.pop().unwrap();
            *q.reservation() = bus.wb.pop().unwrap();
            result
        }
    }

    #[test]
    fn replaced_release_frees_rg01_reader_once_gpu_passes_pin_release() {
        use super::super::usb_dock_completion::tests::Handoff;
        use super::super::usb_dock_method::{READ, RELEASE_BIT, WRITE};
        use super::super::usb_dock_semaphore::acquire_met;
        const PIN: u64 = 0x7deca00000;
        const SRC: u64 = 0x7decbe2200;
        const N: u64 = 0x7940;
        // rg01 queue 9 entry 11. Packet headers reconstructed from method offsets.
        let mut bus = Mock::entry_data(vec![
            0x20048100, 0x7d, 0xecbe2200, 0x7d, 0x10328000, 0x20018106, 0x7940, 0x200180c0, 0x182,
            0x20038090, 2, 0x0140ff60, 12, 0x200180c0, 0x14,
        ]);
        let mut copy = channel();
        assert!(advances_wait(&mut bus, &copy, 0x20140ff60, 11, 12));
        // Queue 1 entries 903 and 904. No operands for 905..936 were captured.
        for (addr, have, want, met) in [
            (0x20140ffd0, 0x12f8, 0x12f9, false),
            (0x20143fc54, 0x20ee, 0x20ee, true),
            (0x20143fc4c, 0x20ea, 0x20ee, false),
        ] {
            assert_eq!(
                acquire_met(3, false, want as u64, &[have, 0, 0, 0]),
                Some(met)
            );
            assert!(!advances_wait(&mut bus, &copy, addr, have, want));
        }
        // Model replacement on the cp01 owner address. Neither this address
        // nor the intermediate and final payloads were visible in rg01.
        const OWNER: u64 = 0x20140ffe0;
        let mut snapshot = vec![0; 0x200000];
        let mut q = Handoff::pin(PIN, 0x200000, &mut snapshot, 1, 0x1aeab);
        assert_eq!(q.reservation().seq, 0x1aeac);
        let release = [(OWNER, 16, WRITE | RELEASE_BIT)];
        q.submit(1, 1, 2, &release);
        let first = q.release_slot(OWNER).seq;
        q.submit(1, 1, 3, &release);
        assert_ne!(first, q.release_slot(OWNER).seq);
        bus.source = Some((SRC, vec![7; N as usize / 4]));
        bus.sink.mapping = Some((SRC, N));
        let step = |bus: &mut Mock, copy: &mut Channel, q: &mut Handoff| {
            bus.replay_guard(copy, q, 9, OWNER, (SRC, N))
        };
        assert_eq!(step(&mut bus, &mut copy, &mut q), Ok(true));
        // Payload 2 is the release armed right after the pin. Once the GPU
        // shows it, every pin write is complete, even with 3 still pending.
        // The old rule waited for 3 and timed out here (rg01).
        q.sample(2, &[(OWNER, false), (PIN, true), (OWNER, true)]);
        assert!(!q.reservation().used);
        q.read_source(9, SRC, N, &[(SRC, true)]);
        assert_eq!(step(&mut bus, &mut copy, &mut q), Ok(false));
        q.sample(3, &[(OWNER, false), (OWNER, true)]);
        q.check_drained(&mut snapshot, 1, 2);
        assert_eq!(bus.kicks.len(), 1);
        assert!(bus.sink.ranges.contains(&(SRC, N, READ)));
        assert!(bus
            .sink
            .ranges
            .contains(&(0x20140ff60, 16, READ | WRITE | RELEASE_BIT)));
    }

    #[test]
    fn changed_source_waits_for_pin_and_uploads_once() {
        use super::super::usb_dock_completion::tests::Handoff;
        use super::super::usb_dock_method::{READ, RELEASE_BIT, WRITE};
        // op01 skip 367 plus cp01 index 218 and mask 219. The CE
        // destination and counter payloads are modeled. Include sequence wrap.
        let release = 0x20140ffe0;
        for (reader, prior, pin, src, n, word, old, new) in [
            (
                9,
                122501,
                0x7dc4000000,
                0x7dc41d7c00,
                31040u64,
                1usize,
                1u8,
                7u32,
            ),
            (1, u32::MAX - 1, 0x7dc4000000, 0x7dc41d7c00, 31040, 1, 1, 7),
            (9, 104583, 0x7dfc800000, 0x7dfc9ece00, 31040, 1, 7, 7),
            (2, 106092, 0x7dfc800000, 0x7dfc9ffe00, 4, 0, 1, 0),
            (9, 106092, 0x7dfc800000, 0x7dfc8ad600, 31040, 1, 1, 7),
        ] {
            let changed = u32::from(old) != new;
            let mut snapshot = vec![0; 0x200000];
            snapshot[(src - pin) as usize + word * 4] = old;
            let mut q = Handoff::pin(pin, 0x200000, &mut snapshot, 1, prior);
            q.submit(1, 1, 2, &[(release, 16, WRITE | RELEASE_BIT)]);
            // Direct tracking skips the gap but refreshes the live pin.
            q.read_source(reader, src, n, &[(src, true)]);
            let mut bus = Mock::entry_data(vec![
                0x20048100,
                (src >> 32) as u32,
                src as u32,
                0x7e,
                0x047c4200,
                0x20018106,
                n as u32,
                0x200180c0,
                0x182,
            ]);
            let mut host = vec![0; n as usize / 4];
            host[word] = new;
            bus.source = Some((src, host));
            bus.sink.mapping = Some((src, n));
            let mut c = channel();
            let mut step = |bus: &mut Mock, q: &mut Handoff| {
                bus.replay_guard(&mut c, q, reader, release, (src, n))
            };
            assert_eq!(step(&mut bus, &mut q), Ok(changed));
            if changed {
                assert!(bus.kicks.is_empty() && bus.reads.is_empty() && bus.sink.ranges.is_empty());
                q.sample(1, &[(release, false)]);
                assert!(q.reservation().used);
                q.sample(2, &[(release, false), (pin, true), (release, true)]);
                assert!(!q.reservation().used);
                bus.now = CLOCK.get;
                assert_eq!(step(&mut bus, &mut q), Ok(false));
                q.read_source(reader, src, n, &[(src, true)]);
            }
            assert_eq!(bus.kicks.len(), 1);
            assert!(bus.sink.ranges.contains(&(src, n, READ)));
            assert_eq!(bus.stalled, 0);
        }
    }

    #[test]
    fn chained_wait_retires_pin_before_overlapping_copy() {
        use super::super::usb_dock_completion::tests::Handoff;
        use super::super::usb_dock_method::{RELEASE_BIT, WRITE};
        use super::super::usb_dock_semaphore::acquire_met;
        const PIN: u64 = 0x7ddc800000;
        const DEST: u64 = 0x7ddc9c4200;
        const COMPUTE: u64 = 0x20140fff0;
        const COPY: u64 = 0x20140ff20;
        for visible in [false, true] {
            let mut bus = chained_fixture();
            let mut compute = channel();
            let mut copy = channel();
            // Both producer heads wrap to zero. The test shares the mock
            // ring storage using separate slots and different ring depths.
            compute.entries = 2;
            compute.forwarded_put = 1;
            copy.forwarded_put = 3;
            copy.token += 1;
            bus.shadow.copy_within(2..4, 6);
            bus.shadow[2] = (BASE + bus.words.len() as u64 * 4) as u32;
            bus.shadow[3] = ((BASE >> 32) as u32) | (17 << 10);
            bus.words.extend_from_within(..12);
            // The trace masks the operand at 0x1698. Omit that method.
            bus.words.extend([0x200426c0, 2, 0x140fff0, 0x3d65, 0]);
            bus.mapped = bus.words.len();
            bus.put = 0;
            bus.get = 0;
            let mut snapshot = vec![0; 0x200000];
            let mut q = Handoff::new(PIN, 0x200000, &mut snapshot);
            // The trace shows the pin, current 0x3d64 and pending 0x3d65.
            // Model the earlier release at the observed current value.
            q.submit(0, 0x3d5d, 0x3d64, &[(COMPUTE, 16, WRITE | RELEASE_BIT)]);
            let step = |bus: &mut Mock,
                        q: &mut Handoff,
                        ch,
                        queue: &mut Channel,
                        peers: &[Channel],
                        value| {
                bus.counter = Some(value);
                bus.select(ch);
                bus.wb.push(core::mem::take(q.reservation()));
                let r = queue.forward_entries(
                    bus,
                    &mut [0; 64],
                    &mut [0; 8],
                    false,
                    &CLOCK,
                    (&[], peers),
                );
                *q.reservation() = bus.wb.pop().unwrap();
                r
            };
            // A producer that arrives after the consumer was sent cannot
            // undo the new release. Preserve the observed timeout as a control.
            let peers = if visible {
                core::slice::from_ref(&copy)
            } else {
                &[]
            };
            assert_eq!(
                step(&mut bus, &mut q, 0, &mut compute, peers, 1),
                Ok(visible)
            );
            if !visible {
                assert_eq!(bus.kicks, [compute.token]);
                q.submit(0, 0x3d5d, 0x3d65, &bus.sink.ranges);
            }
            assert_eq!(step(&mut bus, &mut q, 13, &mut copy, &[], 0x3d64), Ok(true));
            assert_eq!(copy.forwarded_put, 3);
            q.sample(0x3d64, &[(COMPUTE, false), (PIN, true), (COMPUTE, true)]);
            // 0x3d64 is the release that followed the pin. The pin retires
            // even with 0x3d65 already forwarded, so the copy into it is
            // no longer held until a timeout, as in the trace.
            assert!(!q.reservation().used);
            if !visible {
                bus.now = CLOCK.get;
                assert_eq!(
                    step(&mut bus, &mut q, 13, &mut copy, &[], 0x3d64),
                    Ok(false)
                );
                assert_eq!(bus.kicks, [compute.token, copy.token]);
                assert!(bus.sink.ranges.contains(&(DEST, 0x5000, WRITE)));
                continue;
            }
            assert!(bus.kicks.is_empty());
            bus.now = CLOCK.get;
            assert_eq!(
                step(&mut bus, &mut q, 13, &mut copy, &[], 0x3d64),
                Ok(false)
            );
            assert_eq!(bus.kicks, [copy.token]);
            assert!(bus.sink.ranges.contains(&(DEST, 0x5000, WRITE)));
            q.submit(13, 1, 2, &bus.sink.ranges);
            bus.sink.ranges.clear();
            q.sample(1, &[(COPY, false)]);
            assert!(q.reservation().used);
            q.sample(2, &[(COPY, false), (DEST, true), (COPY, true)]);
            q.sample(2, &[]);
            // The capture ends before the remaining increments. Inject
            // their endpoint and the second counter only as GPU progress.
            for (counter, target, met) in [
                (1, 5, false),
                (2, 5, false),
                (5, 5, true),
                (0xfc6, 0xfc6, true),
            ] {
                assert_eq!(
                    acquire_met(3, false, target, &[counter, 0, 0, 0]),
                    Some(met)
                );
            }
            assert_eq!(step(&mut bus, &mut q, 0, &mut compute, &[], 5), Ok(false));
            assert_eq!(bus.kicks, [copy.token, compute.token]);
            q.submit(0, 0x3d64, 0x3d65, &bus.sink.ranges);
            q.sample(0x3d64, &[(COMPUTE, false)]);
            q.sample(0x3d65, &[(COMPUTE, false), (COMPUTE, true)]);
            q.sample(0x3d65, &[]);
            q.check_drained(&mut snapshot, 2, 3);
            for c in [&mut copy, &mut compute] {
                c.poll_get(&mut bus, &CLOCK, &mut [0; 64], true).unwrap();
                assert_eq!(c.forwarded_put, 0);
                assert!(!c.needs_pump());
            }
        }
    }

    #[test]
    fn chained_wait_yields_to_an_advancing_copy() {
        let mut bus = chained_fixture();
        let mut peer = channel();
        peer.forwarded_put = 1;
        let check = |bus: &mut Mock| {
            let mut short = false;
            let wait = super::waiting_submission(
                bus,
                BASE,
                12,
                &mut [],
                &mut short,
                (&[], core::slice::from_ref(&peer)),
            );
            (wait, short)
        };
        assert_eq!(check(&mut bus), (true, false));
        bus.counter = Some(5);
        assert!(!check(&mut bus).0);
        bus.counter = Some(1);
        bus.words[5] = 3;
        assert!(!check(&mut bus).0);
        bus.words[5] = 0x1003;
        bus.put = 1;
        assert!(!check(&mut bus).0);
    }

    #[test]
    fn pending_copy_advances_only_its_own_wait() {
        // [O] Recorded channel 13 entry 89. Ring entry 3 wraps to zero.
        let mut bus = waiting_copy_fixture();
        bus.words
            .extend([0x20038090, 2, 0x0140ff20, 0x5a, 0x200180c0, 0x14]);
        bus.put = 0;
        bus.shadow[6] = BASE as u32;
        bus.shadow[7] = ((BASE >> 32) as u32) | (21 << 10);
        let mut peer = channel();
        peer.forwarded_put = 3;
        let check = |b: &mut Mock, addr| super::advances_wait(b, &peer, addr, 0x59, 0x60);
        assert!(check(&mut bus, 0x20140ff20));
        assert!(!check(&mut bus, 0x20140fff0));
        for v in [0x58, 0x59, 0x61] {
            bus.words[18] = v;
            assert!(!check(&mut bus, 0x20140ff20));
        }
        bus.words[18] = 0x60;
        assert!(check(&mut bus, 0x20140ff20));
        bus.put = 3;
        assert!(!check(&mut bus, 0x20140ff20));
        bus.put = 0;
        bus.shadow[6] += 15 * 4;
        bus.shadow[7] = ((BASE >> 32) as u32) | (6 << 10);
        assert!(check(&mut bus, 0x20140ff20));
        bus.words[20] = 0;
        assert!(!check(&mut bus, 0x20140ff20));
    }

    #[test]
    fn inline_setup_can_yield_before_a_peer_acquire() {
        // [O] Recorded entry 555. Preserve the method order and lengths. Inline
        // argument data was not logged and must never be decoded as methods.
        let mut words = Vec::new();
        for (lo, n) in [(0x082f0000, 0x160), (0x082f0160, 0x70), (0x082f1860, 0x20)] {
            words.extend([
                0x20022062,
                0x7e,
                lo,
                0x20022060,
                n,
                1,
                0x2001206c,
                0x41,
                0x6000206d | ((n / 4) << 16),
            ]);
            words.resize(words.len() + n as usize / 4, 0xdeadbeef);
        }
        assert_eq!(words.len(), 151);
        words.extend([
            0x20050017, 0x0140ff20, 2, 0x1d, 0, 0x1003, 0x20022062, 2, 0x0143fc54,
        ]);
        const PIN: u64 = 0x7dcc3d7000;
        super::super::usb_dock_mirror::tests::with_test_pin(PIN, |owner| {
            let mut bus = Mock::entry_data(words);
            bus.owner = owner;
            bus.counter = Some(0x17);
            let mut peer = channel();
            peer.forwarded_put = 3;
            bus.shadow[6] = (BASE + 160 * 4) as u32;
            bus.shadow[7] = ((BASE >> 32) as u32) | (6 << 10);
            bus.words
                .extend([0x20038090, 2, 0x0140ff20, 0x18, 0x200180c0, 0x14]);
            let mut short = true;
            assert!(super::waiting_submission(
                &mut bus,
                BASE,
                160,
                &mut [0; 256],
                &mut short,
                (&[], &[peer])
            ));
            assert!(!short);
            bus.words.truncate(160);
            assert!(!super::waiting_submission(
                &mut bus,
                BASE,
                160,
                &mut [0; 256],
                &mut false,
                (&[], &[])
            ));
            bus.words[106] = (PIN + 0x200) as u32;
            bus.words[107] = (PIN >> 32) as u32;
            let mut c = channel();
            bus.get = 0;
            assert_eq!(bus.pass(&mut c), Ok(true));
            assert!(bus.kicks.is_empty() && bus.reads.is_empty());
            c.forwarded_put = 3;
            bus.shadow[6] = (BASE + 151 * 4) as u32;
            bus.shadow[7] = 2 | (6 << 10);
            bus.expected_put = Some(0);
            assert_eq!(bus.pass(&mut c), Ok(true));
            assert_eq!(c.forwarded_put, 0);
            assert!(c.yielding && c.producer_retry.retry_due(CLOCK.get));
            assert!(!c.producer_retry.retry_due(CLOCK.get - 1));
            assert!(!c.producer_blocked(CLOCK.get, CLOCK.retry));
            assert!(!c.producer_blocked(CLOCK.get + CLOCK.retry - 1, CLOCK.retry));
            assert!(c.producer_blocked(CLOCK.get + CLOCK.retry, CLOCK.retry));
            let mut scratch = [0; 256];
            let waits = |b: &mut Mock, buf: &mut [u32]| {
                super::waiting_submission(
                    b,
                    BASE,
                    b.words.len() as u32,
                    buf,
                    &mut false,
                    (&[], &[]),
                )
            };
            assert!(waits(&mut bus, &mut scratch));
            bus.counter = Some(0x1d);
            assert!(!waits(&mut bus, &mut scratch));
            bus.counter = Some(0x17);
            bus.words[97] = 0x200120ad;
            assert!(!waits(&mut bus, &mut scratch));
            bus.words[97] = 0x20022062;
            bus.words[1] = (BASE >> 32) as u32;
            bus.words[2] = BASE as u32;
            assert!(!waits(&mut bus, &mut scratch));
        });
    }

    #[test]
    fn waiting_copy_does_not_claim_a_destination_before_peer_release() {
        let mut bus = waiting_copy_fixture();
        let mut c = channel();
        bus.get = 0;
        for _ in 0..2 {
            assert_eq!(bus.pass(&mut c), Ok(true));
            assert!(bus.kicks.is_empty() && bus.reads.is_empty());
            assert_eq!(c.forwarded_put, 0);
        }
        bus.counter = Some(0x3d83);
        bus.get = 1;
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!(bus.kicks, [c.token]);
        assert_eq!(bus.reads, [(BASE, 15)]);
    }

    #[test]
    fn waiting_copy_allows_complete_wrapped_prefix_to_run() {
        let mut bus = waiting_copy_fixture();
        let mut c = channel();
        c.forwarded_put = 3;
        bus.shadow[6] = (BASE + 24) as u32;
        bus.shadow[7] = ((BASE >> 32) as u32) | (9 << 10);
        bus.get = 0;
        bus.expected_put = Some(0);
        assert_eq!(bus.pass(&mut c), Ok(true));
        assert_eq!(bus.reads, [(BASE + 24, 9)]);
        assert_eq!(c.forwarded_put, 0);
        bus.shadow[0] = BASE as u32;
        bus.counter = Some(0x3d84);
        bus.now = CLOCK.get;
        bus.expected_put = None;
        bus.get = 1;
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!(bus.kicks, [c.token, c.token]);
        assert_eq!(bus.reads, [(BASE + 24, 9), (BASE, 15)]);
    }

    #[test]
    fn unobserved_copy_wait_returns_to_hardware() {
        let mut bus = waiting_copy_fixture();
        let mut c = channel();
        bus.counter = None;
        assert_eq!(bus.pass(&mut c), Ok(false));
        let mut bus = waiting_copy_fixture();
        let mut c = channel();
        bus.get = 0;
        assert_eq!(bus.pass(&mut c), Ok(true));
        bus.now = CLOCK.retry;
        bus.get = 1;
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!(bus.kicks, [c.token]);
    }

    fn peer_submission(op: u32) -> Mock {
        let mut bus = Mock::entry_data(vec![
            (1 << 29) | (5 << 16) | (0x5c >> 2),
            0x140fff0,
            2,
            0xe7,
            0,
            op,
        ]);
        let mut release = Semaphore::default();
        release.used = true;
        release.release = true;
        release.ch = 1;
        release.va = 0x20140fff0;
        release.bytes = 4;
        bus.sem.push(release);
        bus
    }

    #[test]
    fn adjacent_uploads_keep_each_destination_and_release_in_one_kick() {
        use super::super::usb_dock_method::{READ, RELEASE_BIT, WRITE};
        // Two 1 MiB source ranges from the stock CUDA upload trace. Exercise
        // both possible orders of the two halves of the staging allocation.
        const SRC: u64 = 0x7f6fc00000;
        const DST: u64 = 0x7d44e02800;
        const SEM: u64 = 0x20140ff60;
        const N: u64 = 1 << 20;
        let copy = |src: u64, dst: u64, sem: u64, value| {
            [
                0x20048100,
                (src >> 32) as u32,
                src as u32,
                (dst >> 32) as u32,
                dst as u32,
                0x20018106,
                N as u32,
                0x200180c0,
                0x182,
                0x20038090,
                (sem >> 32) as u32,
                sem as u32,
                value,
                0x200180c0,
                0x14,
            ]
        };
        for rc in [0, -5, -11] {
            let mut words = copy(SRC, DST, SEM, 1).to_vec();
            words.extend(copy(SRC + N, DST + N, SEM, 2));
            let mut bus = Mock::entry_data(words);
            bus.sink.mapping = Some((SRC, 2 * N));
            bus.postlude = Some(rc);
            let mut c = channel();
            let result = bus.pass(&mut c);
            assert_eq!(bus.attempted, [(SRC, 2 * N)]);
            assert_eq!(bus.drained, usize::from(rc == -11));
            assert_eq!(bus.step, if rc == -11 { 4 } else { 0 });
            assert_eq!(c.forwarded_put, u32::from(rc != -5));
            assert_eq!(
                result,
                if rc == -5 {
                    Err(Failure::Transfer(rc))
                } else {
                    Ok(false)
                }
            );
        }
        use Pending::*;
        enum Pending {
            Clear,
            Write,
            Fragmented,
            Counter(u32),
        }
        for (src, next, sem, same_kick, pending, joined) in [
            (SRC, SRC + N, SEM, true, Clear, true),
            (SRC + N, SRC, SEM, true, Clear, true),
            (SRC, SRC, SEM, true, Clear, false),
            (SRC, SRC + N, SRC + N, true, Clear, false),
            (SRC, SRC + N, SEM, false, Clear, false),
            (SRC, SRC + N + 4, SEM, true, Clear, false),
            (SRC, SRC + N, SEM, true, Write, false),
            (SRC + N, SRC, SEM, true, Fragmented, false),
            (SRC, SRC + N, SEM, true, Counter(0), true),
            (SRC, SRC + N, SEM, true, Counter(1), false),
        ] {
            let first = copy(src, DST, sem, 1);
            let mut words = first.to_vec();
            words.extend(copy(next, DST + N, SEM, 2));
            let mut bus = Mock::entry_data(words);
            match pending {
                Clear => (),
                Write => {
                    let mut w = Writeback::default();
                    w.used = true;
                    w.va = next + 4;
                    w.bytes = 4;
                    bus.wb.push(w);
                }
                Fragmented => {
                    // Each half fits the gap scratch. Their union does not.
                    for base in [src, next] {
                        for i in 0..129 {
                            let mut r = Semaphore::default();
                            r.used = true;
                            r.release = true;
                            r.va = base + 8 * i + 4;
                            r.bytes = 4;
                            bus.sem.push(r);
                        }
                    }
                }
                Counter(last) => {
                    let mut r = Semaphore::default();
                    r.used = true;
                    r.va = sem;
                    r.bytes = 16;
                    r.last[0] = last;
                    bus.sem.push(r);
                }
            }
            bus.sink.mapping = Some((SRC, 2 * N));
            bus.shadow[1] = 2 | ((first.len() as u32) << 10);
            bus.shadow[2] = (BASE + 4 * first.len() as u64) as u32;
            bus.shadow[3] = bus.shadow[1];
            let mut c = channel();
            if !same_kick {
                bus.pass(&mut c).unwrap();
                // The mock modifies the snapshotted first entry on upload.
                assert_eq!(bus.sink.ranges.len(), 3);
            }
            bus.put = 2;
            bus.get = 2;
            bus.pass(&mut c).unwrap();
            let release = READ | WRITE | RELEASE_BIT;
            let mut expected = vec![
                if joined {
                    (SRC, 2 * N, READ)
                } else {
                    (src, N, READ)
                },
                (DST, N, WRITE),
                (sem, 16, release),
            ];
            if !joined {
                expected.push((next, N, READ));
            }
            expected.extend([(DST + N, N, WRITE), (SEM, 16, release)]);
            assert_eq!(bus.sink.ranges, expected);
            assert_eq!(bus.kicks.len(), if same_kick { 1 } else { 2 });
        }
    }

    #[test]
    fn indirect_producer_defers_before_upload_across_ring_entries() {
        const PIN: u64 = 0x7f71600000;
        super::super::usb_dock_mirror::tests::with_test_pin(PIN, |owner| {
            let inline = |low: u32, len: u32, lo: u32, hi: u32| {
                [
                    (1 << 29) | (4 << 16) | (0x180 >> 2),
                    len,
                    1,
                    0x7f,
                    low,
                    (5 << 29) | (3 << 16) | (0x1b0 >> 2),
                    1,
                    lo,
                    hi,
                ]
            };
            let table = inline(0x71400000, 8, PIN as u32, 0x7f);
            let mut words = table.to_vec();
            words.extend(inline(0x86220000, 0x160, 0x100, 1));
            words.extend(inline(0x86220160, 8, 0x71400000, 0x7f));
            let mut bus = Mock::entry_data(words);
            bus.owner = owner;
            bus.shadow[1] = 2 | ((table.len() as u32) << 10);
            bus.shadow[2] = (BASE + 4 * table.len() as u64) as u32;
            bus.shadow[3] = 2 | (((bus.words.len() - table.len()) as u32) << 10);
            bus.put = 2;
            bus.get = 2;
            let mut w = Writeback::default();
            w.va = PIN + 4092;
            w.bytes = 4;
            w.used = true;
            w.ch = 1;
            bus.wb.push(w);
            let mut c = channel();
            assert_eq!(bus.pass(&mut c), Ok(true));
            assert!(bus.reads.is_empty() && bus.sink.table.is_empty() && bus.sink.pins.is_empty());
            assert_eq!((bus.step, c.forwarded_put), (0, 0));
            // An unrelated peer remains active. Retry still runs preflight.
            bus.wb[0].va += 4;
            assert_eq!(bus.pass(&mut c), Ok(false));
            assert_eq!(bus.kicks, [c.token]);
            assert_eq!(bus.sink.pins, [0x7f71400000]);
            assert!(bus.sink.table.contains(&(0x7f71400000, 8, PIN)));
        });
    }

    #[test]
    fn release_before_blocked_entry_can_wake_peer_across_wrap() {
        let mut bus = peer_submission(1);
        let mut c = channel();
        c.forwarded_put = 3;
        let mut wait = Semaphore::default();
        wait.va = 0x20140ffd0;
        wait.bytes = 16;
        super::super::usb_dock_semaphore::arm_slot(
            &mut wait, false, true, 12, 0x24f, 4, 3, &mut 0, 5000,
        );
        bus.sem.push(wait);
        bus.sem[0].ch = 12;
        bus.words.extend_from_within(..);
        bus.words[7] = 0x140ffd0;
        bus.words[9] = 0x24f;
        bus.mapped = bus.words.len();
        bus.shadow[6] = (BASE + 24) as u32;
        bus.shadow[7] = bus.shadow[1];
        bus.expected_put = Some(0);
        bus.get = 0;
        assert_eq!(bus.pass(&mut c), Ok(true));
        assert_eq!(c.forwarded_put, 0);
        assert_eq!(bus.reads, [(BASE + 24, 6)]);
        assert_eq!(bus.kicks, [c.token]);
        assert!(c.needs_pump());
        // Mock::upload deliberately overwrites descriptor zero. Restore
        // the queued suffix before the next snapshot.
        bus.shadow[0] = BASE as u32;
        assert_eq!(bus.pass(&mut c), Ok(true));
        assert_eq!(bus.kicks.len(), 1);
        bus.sem[0].release = false;
        bus.expected_put = None;
        bus.now = CLOCK.get;
        bus.get = 1;
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!(bus.reads, [(BASE + 24, 6), (BASE, 6)]);
        assert_eq!(bus.kicks, [c.token, c.token]);
        assert_eq!(c.forwarded_put, 1);
    }

    #[test]
    fn producer_in_wrapped_tail_defers_whole_kick_but_services_get() {
        let mut bus = peer_submission(1);
        let mut c = channel();
        c.forwarded_put = 3;
        c.outstanding = true;
        bus.get = 3;
        // A valid earlier entry, then a conflicting release after wrap.
        bus.shadow[6] = BASE as u32;
        bus.shadow[7] = 2 | (3 << 10);
        bus.words
            .splice(0..0, [(1 << 29) | (2 << 16) | (0x5c >> 2), 0x140ffec, 2]);
        bus.mapped = bus.words.len();
        bus.shadow[1] = 2 | ((bus.mapped as u32) << 10);
        assert_eq!(bus.pass(&mut c), Ok(true));
        assert_eq!(bus.reflected, [3]);
        assert_eq!((bus.step, c.forwarded_put, c.dec.host_sem), (0, 3, 0));
        assert!(bus.reads.is_empty() && bus.spans.is_empty() && bus.kicks.is_empty());
        assert!(c.producer_retry.pending && !c.outstanding);
        assert!(c.needs_pump());
        bus.sem[0].release = false;
        bus.now = CLOCK.get;
        bus.get = 1;
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!(bus.kicks, [c.token]);
        assert_eq!(bus.spans.len(), 2);
        assert_eq!(c.dec.host_sem, 0x20140fff0);
        assert!(!c.producer_retry.pending);
        assert!(!c.needs_pump());
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!(bus.kicks.len(), 1);
    }

    #[test]
    fn producer_timeout_is_bounded_across_wrap_and_waiters_can_join() {
        let mut bus = peer_submission(1);
        let mut c = channel();
        bus.now = usize::MAX - 100;
        assert_eq!(bus.pass(&mut c), Ok(true));
        bus.now = 4898;
        assert_eq!(bus.pass(&mut c), Ok(true));
        bus.now += 1;
        assert_eq!(bus.pass(&mut c), Err(Failure::Reject(-16)));
        assert!(bus.reads.is_empty() && bus.kicks.is_empty());
        for (op, ch) in [(0, 1), (1, 0)] {
            let mut bus = peer_submission(op);
            bus.sem[0].ch = ch;
            assert_eq!(bus.pass(&mut channel()), Ok(false));
            assert_eq!(bus.kicks.len(), 1);
        }
    }

    #[test]
    fn peer_writeback_blocks_partial_overlap_until_replaceable() {
        let mut bus = peer_submission(1);
        let mut c = channel();
        let mut w = Writeback::default();
        w.va = bus.sem.pop().unwrap().va + 3;
        w.bytes = 16;
        w.ch = 1;
        w.used = true;
        bus.wb.push(w);
        assert_eq!(bus.pass(&mut c), Ok(true));
        bus.wb[0].lingering = true;
        bus.wb[0].retry.pending = true;
        assert_eq!(bus.pass(&mut c), Ok(true));
        assert!(bus.reads.is_empty() && bus.kicks.is_empty());
        bus.wb[0].retry.pending = false;
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!(bus.kicks.len(), 1);
    }

    #[test]
    fn host_preview_and_descriptor_faults_reject_before_publication() {
        for (rc, expected) in [(ENOENT, -116), (-5, -5)] {
            let mut bus = peer_submission(0);
            bus.preview_error = rc;
            assert_eq!(bus.pass(&mut channel()), Err(Failure::Reject(expected)));
            assert!(bus.reads.is_empty() && bus.spans.is_empty() && bus.kicks.is_empty());
        }
        let mut bus = Mock::entry_data(vec![(1 << 29) | (1 << 16) | (0x2b4 >> 2), 16]);
        bus.sink.descriptor_fault = -5;
        let mut c = channel();
        c.dec
            .decode_method(&mut bus.sink, 0, 0, 0xc0, false)
            .unwrap();
        assert_eq!(bus.pass(&mut c), Err(Failure::Reject(-5)));
        assert!(bus.spans.is_empty() && bus.kicks.is_empty());
    }

    #[test]
    fn preflight_and_upload_are_distinct_failure_boundaries() {
        let mut bus = Mock::entry_data(vec![0; CHUNK + 1]);
        bus.mapped = CHUNK;
        assert_eq!(bus.pass(&mut channel()), Err(Failure::Reject(ERANGE)));
        assert!(bus.reads.is_empty() && bus.spans.is_empty());
        bus.mapped = 0;
        assert_eq!(bus.pass(&mut channel()), Ok(false));
        assert!(bus.reads.is_empty());
        assert_eq!(bus.kicks, [0x20017]);
        bus.mapped = CHUNK + 1;
        bus.fail_upload = ENOENT;
        assert_eq!(bus.pass(&mut channel()), Err(Failure::Transfer(-116)));
        assert_eq!(bus.kicks.len(), 1);
    }

    #[test]
    fn rejected_packets_and_failed_uploads_never_reach_the_ring() {
        for (word, upload, error) in [
            (0x20010000, 0, Failure::Reject(-22)),
            (0x40000000, 0, Failure::Reject(-95)),
            (0, -5, Failure::Transfer(-5)),
        ] {
            let mut bus = Mock::entry_data(vec![word]);
            bus.fail_upload = upload;
            let mut c = channel();
            assert_eq!(bus.pass(&mut c), Err(error));
            assert_eq!((bus.step, c.forwarded_put, c.outstanding), (0, 0, false));
            assert!(bus.spans.is_empty() && bus.kicks.is_empty() && bus.reflected.is_empty());
        }
    }

    #[test]
    fn wrap_to_zero_retries_get_without_republishing_or_masking_invalid_put() {
        let mut bus = Mock::entry_data(vec![0]);
        let mut c = channel();
        bus.put = 0;
        bus.get = 0;
        for i in 1..=3 {
            c.gp_get = 3;
            c.forwarded_put = 3;
            bus.now += 100;
            bus.fail_get = -5;
            assert_eq!(bus.pass(&mut c), Ok(true));
            assert_eq!((c.forwarded_put, c.gp_get), (0, 3));
            bus.now += 100;
            bus.fail_get = 0;
            assert_eq!(bus.pass(&mut c), Ok(false));
            assert_eq!(
                (bus.kicks.len(), bus.spans.len(), bus.reflected.len()),
                (i, i, i)
            );
            assert_eq!((c.gp_get, bus.spans[i - 1].0), (0, 0x1818));
        }
        c.outstanding = true;
        bus.put = c.entries;
        assert_eq!(bus.pass(&mut c), Err(Failure::Reject(ERANGE)));
        assert_eq!(bus.kicks.len(), 3);
    }

    #[test]
    fn split_packets_publish_only_the_decoded_snapshot() {
        for op in [1, 3, 5] {
            let mut words = vec![0; CHUNK + 2];
            words[CHUNK - 2] = (op << 29) | (3 << 16) | (0x5c >> 2);
            words[CHUNK - 1] = 0x1234;
            words[CHUNK] = 0x56;
            words[CHUNK + 1] = 0x78;
            let mut bus = Mock::entry_data(words);
            let mut c = channel();
            let original = bus.shadow[..2].to_vec();
            assert_eq!(bus.pass(&mut c), Ok(false));
            assert_eq!(bus.reads, [(BASE, CHUNK), (BASE + 65536, 2)]);
            assert_eq!(
                c.dec.host_sem,
                match op {
                    1 => 0x5600001234,
                    3 => 0x78,
                    _ => 0x7800001234,
                }
            );
            assert_eq!(c.dec.host_payload, if op == 1 { 0x78 } else { 0 });
            assert_eq!(bus.spans, [(0x1800, original)]);
            assert_eq!(bus.kicks, [0x20017]);
        }
    }

    #[test]
    fn wrapped_publication_stops_at_each_failed_transfer() {
        for fail in 1..=6 {
            let mut c = channel();
            c.forwarded_put = 3;
            let mut bus = Mock::entry_data(vec![0]);
            bus.fail_write = fail;
            let result = bus.pass(&mut c);
            assert_eq!(bus.step, fail.min(5));
            assert_eq!(bus.kicks.len(), usize::from(fail >= 5));
            if fail <= 5 {
                assert_eq!(result, Err(Failure::Transfer(-5)));
                assert_eq!(c.forwarded_put, 3);
                assert!(bus.reflected.is_empty());
            } else {
                assert_eq!(result, Ok(false));
                assert_eq!(bus.spans[0].0, 0x1818);
                assert_eq!(bus.spans[1].0, 0x1800);
                assert_eq!(c.forwarded_put, 1);
            }
        }
    }
    #[test]
    fn get_retries_never_replay_the_doorbell() {
        let mut c = channel();
        let mut bus = Mock::entry_data(vec![0]);
        bus.fail_get = -5;
        bus.now = usize::MAX - 100;
        assert_eq!(bus.pass(&mut c), Ok(true));
        bus.now = 4898;
        assert_eq!(bus.pass(&mut c), Ok(true));
        bus.now = 4899;
        assert_eq!(bus.pass(&mut c), Err(Failure::Transfer(-5)));
        assert_eq!(bus.kicks, [0x20017]);
        assert!(bus.reflected.is_empty());
    }
    #[test]
    fn busy_get_deferral_is_bounded_and_preserves_wrap_pressure_and_retries() {
        for (put, submitted, retry, elapsed, read) in [
            (7, true, false, 0, false),
            (7, true, false, 149, false),
            (7, true, false, 150, true),
            (7, false, false, 0, true),
            (7, true, true, 0, true),
            (260, true, false, 0, true),
            (0, true, false, 0, true),
            (4, true, false, 0, true),
        ] {
            let mut c = channel();
            c.entries = 1024;
            c.gp_get = 4;
            c.forwarded_put = put;
            c.outstanding = true;
            c.next_get = usize::MAX - 10;
            c.get_retry.pending = retry;
            let mut bus = Mock {
                now: c.next_get.wrapping_add(elapsed),
                get: put,
                ..Default::default()
            };
            c.poll_get(&mut bus, &CLOCK, &mut [0; 16], submitted)
                .unwrap();
            assert_eq!(bus.reflected.len(), usize::from(read));
            assert_eq!(c.outstanding, !read);
            if !read {
                assert_eq!(c.gp_get, 4);
                assert!(c.needs_pump());
                c.poll_get(&mut bus, &CLOCK, &mut [0; 16], false).unwrap();
                assert_eq!(bus.reflected, [put]);
            }
        }
    }

    #[test]
    fn stalled_channel_reports_once_and_reflects_only_valid_progress() {
        let mut c = channel();
        let mut bus = Mock::entry_data(vec![0]);
        bus.get = 0;
        for elapsed in [0, 1, 1000, 1100] {
            bus.now = 70000 + elapsed;
            assert_eq!(bus.pass(&mut c), Ok(true));
            assert_eq!(bus.stalled, usize::from(elapsed > 1000));
        }
        assert_eq!(bus.stalled, 1);
        assert_eq!(bus.reflected, [0, 0, 0]);
        bus.now = 71200;
        bus.get = 4;
        assert_eq!(bus.pass(&mut c), Err(Failure::Transfer(ERANGE)));
        assert_eq!(bus.reflected, [0, 0, 0]);
        assert_eq!(bus.kicks, [0x20017]);
    }

    #[test]
    fn diagnostic_transport_failure_stops_before_the_next_channel() {
        let mut bus = Mock::entry_data(vec![0]);
        bus.now = 1100;
        bus.get = 0;
        bus.stall_error = -19;
        let mut channels = [channel(), channel()];
        channels[0].forwarded_put = 1;
        channels[0].outstanding = true;
        assert_eq!(
            pump_channels(
                &mut bus,
                &mut channels,
                &mut [0; 16],
                &mut [0; 8],
                &CLOCK,
                false,
                &mut 0,
            ),
            Err(Failure::Transfer(-19))
        );
        assert_eq!(bus.stalled, 1);
        assert!(bus.kicks.is_empty() && bus.reads.is_empty());
    }

    fn sweep(bus: &mut Mock, channels: &mut [Channel], resume: &mut u8) -> Result<bool> {
        pump_channels(
            bus,
            channels,
            &mut [0; 16],
            &mut [0; 8],
            &CLOCK,
            false,
            resume,
        )
    }
    #[test]
    fn yield_preserves_kick_order_and_rechecks_skipped_doorbells() {
        let mut bus = Mock {
            put: 1,
            get: 1,
            now: usize::MAX - 10,
            kick_ticks: CLOCK.get,
            ..Default::default()
        };
        let mut channels: Vec<_> = (0..256)
            .map(|token| Channel { token, ..channel() })
            .collect();
        let mut resume = 0;
        for i in 0..256 {
            assert_eq!(sweep(&mut bus, &mut channels, &mut resume), Ok(true));
            assert_eq!(resume, (i + 1) as u8);
            assert_eq!(bus.kicks.len(), i + 1);
            assert_eq!(channels[i].forwarded_put, 1);
            assert_eq!(bus.reflected.len(), i + 1);
        }
        assert_eq!(bus.kicks, (0..256).collect::<Vec<_>>());
        assert_eq!(sweep(&mut bus, &mut channels, &mut resume), Ok(false));
        assert_eq!(bus.kicks.len(), 256);
        // A new PUT in an already visited slot must get another pass.
        channels[0].forwarded_put = 0;
        resume = 255;
        assert_eq!(sweep(&mut bus, &mut channels, &mut resume), Ok(true));
        assert_eq!(resume, 0);
        assert_eq!(sweep(&mut bus, &mut channels, &mut resume), Ok(true));
        assert_eq!(bus.kicks.last(), Some(&0));
        assert_eq!(bus.kicks.len(), 257);
    }

    #[test]
    fn resume_revalidates_slots_bell_and_transport_before_publication() {
        let mut bus = Mock {
            put: 1,
            get: 1,
            kick_ticks: CLOCK.get,
            ..Default::default()
        };
        let mut channels = [channel(), Channel::default(), channel(), channel()];
        let mut resume = 0;
        assert_eq!(sweep(&mut bus, &mut channels, &mut resume), Ok(true));
        assert_eq!(resume, 2);
        channels[2] = Channel::default();
        bus.drain = true;
        assert_eq!(sweep(&mut bus, &mut channels, &mut resume), Ok(true));
        assert_eq!(bus.selected, [0, 3]);
        assert_eq!(bus.kicks.len(), 1);
        bus.drain = false;
        resume = 3;
        assert_eq!(sweep(&mut bus, &mut channels[..2], &mut resume), Ok(false));
        assert_eq!(resume, 0);
        assert_eq!(bus.selected, [0, 3, 0]);
        resume = 3;
        bus.fail_write = bus.step + 1;
        assert_eq!(
            sweep(&mut bus, &mut channels, &mut resume),
            Err(Failure::Transfer(-5))
        );
        assert_eq!(bus.kicks.len(), 1);
        assert_eq!(channels[3].forwarded_put, 0);
    }

    #[test]
    fn closing_bell_drains_get_without_submitting_more() {
        let mut c = channel();
        c.outstanding = true;
        c.forwarded_put = 1;
        let mut bus = Mock {
            drain: true,
            put: 2,
            get: 1,
            ..Default::default()
        };
        assert_eq!(bus.pass(&mut c), Ok(false));
        assert_eq!((c.gp_get, c.forwarded_put), (1, 1));
        assert_eq!(bus.reflected, [1]);
        assert!(bus.kicks.is_empty() && bus.spans.is_empty() && bus.reads.is_empty());
    }
}
