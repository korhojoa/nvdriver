//! Channel ranges in a USB shadow mapping. The adapter supplies the
//! allocation offsets and keeps the original descriptor until admission.

const USERD_BYTES: u64 = 0x200;

pub(super) fn dock_overlap(a: u64, len_a: u64, b: u64, len_b: u64) -> bool {
    len_a != 0 && len_b != 0 && if a <= b { b - a < len_a } else { a - b < len_b }
}

// The preview must not modify live decoder or upload state. Copy in place so
// LLVM cannot lower the aggregate assignment to a kernel memcpy.
pub(super) fn preview_copy<'a, T: Copy>(
    src: &T,
    dst: &'a mut core::mem::MaybeUninit<T>,
) -> &'a mut T {
    use core::mem::{align_of, size_of, MaybeUninit};
    type Word = MaybeUninit<u32>;
    const {
        assert!(align_of::<T>() >= align_of::<Word>());
        assert!(size_of::<T>().is_multiple_of(size_of::<Word>()));
    }
    let src = core::ptr::from_ref(src).cast::<Word>();
    let out = dst.as_mut_ptr().cast::<Word>();
    // SAFETY: T is Copy. The exclusive destination is disjoint
    // and Word preserves any uninitialized padding without reading
    // it as an integer. Both spans cover exactly one T.
    unsafe {
        for i in 0..size_of::<T>() / size_of::<Word>() {
            out.add(i).write_volatile(src.add(i).read());
        }
        dst.assume_init_mut()
    }
}

struct Layout {
    ring: u64,
    userd: u64,
    ring_bytes: u64,
}

impl Layout {
    fn new(ring: u64, userd: u64, entries: u32) -> Self {
        Self {
            ring,
            userd,
            ring_bytes: u64::from(entries) * 8,
        }
    }

    fn intersects(&self, start: u64, bytes: u64) -> bool {
        dock_overlap(self.ring, self.ring_bytes, start, bytes)
            || dock_overlap(self.userd, USERD_BYTES, start, bytes)
    }
}

/// Return zero on refusal. A valid ring always has at least two entries.
/// The scratch segment holds both the ring and a pushbuffer chunk.
pub(super) fn ring_bytes(
    base: u64,
    bytes: u64,
    chunk: u32,
    ring: u64,
    userd: u64,
    entries: u32,
) -> u32 {
    if entries < 2
        || !entries.is_power_of_two()
        || base.checked_add(bytes).is_none()
        || bytes > u64::from(u32::MAX - chunk)
    {
        return 0;
    }
    let (Some(ring), Some(userd)) = (ring.checked_sub(base), userd.checked_sub(base)) else {
        return 0;
    };
    let layout = Layout::new(ring, userd, entries);
    if ring & 7 != 0
        || userd & 3 != 0
        || layout.ring_bytes > bytes.saturating_sub(ring)
        || USERD_BYTES > bytes.saturating_sub(userd)
        || dock_overlap(ring, layout.ring_bytes, userd, USERD_BYTES)
    {
        return 0;
    }
    layout.ring_bytes as u32
}

/// Compare two admitted ranges relative to the same mapping.
fn layout_conflict(
    ring: u64,
    userd: u64,
    entries: u32,
    other_ring: u64,
    other_userd: u64,
    other_entries: u32,
) -> bool {
    let candidate = Layout::new(ring, userd, entries);
    let other = Layout::new(other_ring, other_userd, other_entries);
    other.intersects(candidate.ring, candidate.ring_bytes)
        || other.intersects(candidate.userd, USERD_BYTES)
}

// Map handles are valid only under the probe lock. A registry lends one
// queue at a time, so peer scans finish before modifying the chosen queue.
use super::usb_dock_pump::Channel;
use super::usb_dock_recovery::Retry;
use super::usb_dock_semaphore::{sem_retire, Semaphore, SEMAPHORES};
use super::usb_dock_writeback::{slot_busy, History, Writeback, HISTORY, SLOTS};

const CHANNELS: usize = 256;
type Result<T> = core::result::Result<T, i32>;
#[repr(C)]
#[derive(Default, Copy, Clone)]
pub(crate) struct Map {
    pub(crate) pci: *mut core::ffi::c_void,
    pub(crate) owner: *mut core::ffi::c_void,
    pub(crate) bar: u64,
    pub(crate) base: u64,
    pub(crate) bytes: u64,
    pub(crate) client: u32,
    pub(crate) memory: u32,
    pub(crate) count: u32,
    pub(crate) capacity: u32,
    pub(crate) doorbell: bool,
    pub(crate) local: bool,
    pub(crate) pump: *mut core::ffi::c_void,
    pub(crate) file: *mut core::ffi::c_void,
    pub(crate) mm: *mut core::ffi::c_void,
    pub(crate) gpu: u32,
    pub(crate) owner_error: i32,
    pub(crate) file_error: i32,
    pub(crate) pending: bool,
}

pub(crate) struct Tables<'a> {
    channels: &'a mut [Channel; CHANNELS],
    pub(crate) sem: &'a mut [Semaphore; SEMAPHORES],
    pub(crate) wb: &'a mut [Writeback; SLOTS],
    pub(crate) quiet: &'a mut [History; HISTORY],
    count: &'a mut u32,
    pub(crate) retry: &'a mut Retry,
    pub(crate) comparison: &'a mut u64,
}

impl Channel {
    fn clear_channel(&mut self) {
        // A Channel contains potentially uninitialized padding. It cannot
        // be borrowed as a byte slice for le::idx::zero. Volatile stores
        // keep the kernel object free of memset. All fields accept zero.
        let ptr = core::ptr::from_mut(self).cast::<u8>();
        for i in 0..core::mem::size_of::<Self>() {
            // SAFETY: every byte is inside our exclusively borrowed slot.
            unsafe { ptr.add(i).write_volatile(0) };
        }
    }
}

impl Map {
    // CUDA contexts can share a client and its BAR0 doorbell. The
    // allocation handle must still select exactly one BAR1 shadow.
    fn conflicts_with(&self, peer: &Self) -> bool {
        if self.pci != peer.pci || peer.doorbell || peer.count == 0 {
            return false;
        }
        dock_overlap(self.bar, self.bytes, peer.bar, peer.bytes)
            || (self.owner == peer.owner
                && (self.owner.is_null()
                    || self.mm != peer.mm
                    || self.pump != peer.pump
                    || self.client != peer.client
                    || self.memory == peer.memory))
    }
}

impl Tables<'_> {
    pub(super) fn live(&self) -> &[Channel] {
        &self.channels[..(*self.count as usize).min(CHANNELS)]
    }
    fn find(&self, object: u32) -> Option<usize> {
        self.live()
            .iter()
            .position(|c| object != 0 && c.object == object)
    }
    // A scheduled poll can be a replaceable late-write watch. Conversely,
    // a retired channel can still own data after GP_GET reaches GP_PUT.
    pub(crate) fn unfinished(&self) -> bool {
        self.live().iter().any(Channel::needs_pump) || self.completion_pending()
    }

    pub(super) fn completion_pending(&self) -> bool {
        self.wb.iter().any(|w| !w.available())
            || self
                .sem
                .iter()
                .any(|s| s.open_release().is_some() || s.open_acquire().is_some())
    }
    fn pending(&self, i: usize) -> bool {
        slot_busy(self.wb, self.sem, i as u8)
    }
    fn vacancy(&self, c: &Descriptor, ring: u64, userd: u64) -> Result<usize> {
        let mut free = None;
        for (i, other) in self.live().iter().enumerate() {
            if other.object == 0 {
                if !self.pending(i) {
                    free.get_or_insert(i);
                    continue;
                }
                if other.entries == 0 {
                    continue;
                }
            }
            if other.object == c.object
                || layout_conflict(
                    ring,
                    userd,
                    c.entries,
                    other.ring,
                    other.userd,
                    other.entries,
                )
            {
                return Err(if other.object == 0 { -16 } else { -17 });
            }
        }
        free.or_else(|| (self.live().len()..CHANNELS).find(|&i| !self.pending(i)))
            .ok_or(-28)
    }
    fn retire(&mut self, all: bool, object: u32, mut trace: impl FnMut(usize, u32)) {
        for i in 0..self.live().len() {
            let c = &mut self.channels[i];
            if c.object != 0 && (all || c.object == object || c.parent == object) {
                trace(i, c.object);
                sem_retire(self.sem, i as u8);
                // Detach submission immediately. Completion records still
                // own the ring, USERD and token until their last reference.
                if c.ready && slot_busy(self.wb, self.sem, i as u8) {
                    c.object = 0;
                    c.ready = false;
                    c.outstanding = false;
                } else {
                    c.clear_channel();
                }
            }
        }
        self.trim_retired();
    }
    pub(crate) fn trim_retired(&mut self) {
        while let Some(c) = self.live().last() {
            if c.object != 0 || self.pending(self.live().len() - 1) {
                break;
            }
            *self.count -= 1;
        }
        if *self.count == 0 {
            *self.comparison = 0;
        }
    }
}

pub(crate) trait Registry {
    type Key: Copy + Eq;
    fn first(&self) -> Option<Self::Key>;
    fn next(&self, k: Self::Key) -> Option<Self::Key>;
    fn view(&self, k: Self::Key) -> Map;
    fn tables(&mut self, k: Self::Key) -> Option<Tables<'_>>;
    fn reserve(&mut self, k: Self::Key, entries: u32, bytes: u32) -> Result<()>;
    fn window(&self, k: Self::Key) -> Result<(u64, u64)>;
    fn trace(
        _event: u32,
        _slot: usize,
        _object: u32,
        _token: u32,
        _ring: u64,
        _entries: u32,
        _userd: u64,
    ) {
    }

    fn check_window(&self, k: Self::Key) -> Result<()> {
        let q = self.view(k);
        let (base, len) = self.window(k)?;
        if dock_overlap(q.bar, q.bytes, base, len) {
            return Err(-16);
        }
        let mut next = self.first();
        while let Some(peer) = next {
            next = self.next(peer);
            if peer != k && q.conflicts_with(&self.view(peer)) {
                return Err(-16);
            }
        }
        Ok(())
    }
    fn admit_channel(&mut self, k: Self::Key, c: &Descriptor, chunk: u32) -> Result<()> {
        let q = self.view(k);
        let n = ring_bytes(q.base, q.bytes, chunk, c.ring, c.userd, c.entries);
        if n == 0 || c.object == 0 {
            return Err(-22);
        }
        let (ring, userd) = (c.ring - q.base, c.userd - q.base);
        let slot = match self.tables(k) {
            Some(t) => t.vacancy(c, ring, userd)?,
            None if q.count == 0 => 0,
            None => return Err(-22),
        };
        // A failed growth leaves the old channels and allocation usable.
        if q.capacity < c.entries {
            self.reserve(k, c.entries, chunk + n)?;
        }
        let t = self.tables(k).ok_or(-12)?;
        let dst = &mut t.channels[slot];
        dst.clear_channel();
        dst.object = c.object;
        dst.parent = c.parent;
        dst.entries = c.entries;
        dst.ring = ring;
        dst.userd = userd;
        *t.count = (*t.count).max(slot as u32 + 1);
        Self::trace(0, slot, c.object, 0, ring, c.entries, userd);
        Ok(())
    }
    fn bind_token(&mut self, k: Self::Key, object: u32, token: u32) -> Result<()> {
        let t = self.tables(k).ok_or(-2)?;
        let i = t.find(object).ok_or(-2)?;
        let c = &t.channels[i];
        if c.ready {
            return if c.token == token { Ok(()) } else { Err(-22) };
        }
        let gpu = self.view(k).pci;
        let mut next = self.first();
        while let Some(peer) = next {
            next = self.next(peer);
            let m = self.view(peer);
            if !m.doorbell
                && m.pci == gpu
                && self.tables(peer).is_some_and(|t| {
                    t.live().iter().enumerate().any(|(i, c)| {
                        c.token == token
                            && (c.ready || (c.object == 0 && c.entries != 0 && t.pending(i)))
                    })
                })
            {
                return Err(-16);
            }
        }
        let t = self.tables(k).ok_or(-2)?;
        let c = &mut t.channels[i];
        c.token = token;
        c.ready = true;
        Self::trace(1, i, object, token, 0, 0, 0);
        Ok(())
    }
    fn retire_channels(&mut self, k: Self::Key, object: u32) {
        let m = self.view(k);
        if let Some(mut t) = self.tables(k) {
            t.retire(object == m.client || object == m.memory, object, |i, id| {
                Self::trace(2, i, id, 0, 0, 0, 0)
            });
        }
    }
    fn dock_route(&mut self, client: u32, reply: Reply) -> Result<()> {
        let mut tracked = false;
        let mut chosen = None;
        let mut next = self.first();
        while let Some(k) = next {
            next = self.next(k);
            let m = self.view(k);
            if m.doorbell || !m.local || m.client != client {
                continue;
            }
            tracked = true;
            let matches = match reply {
                Reply::Free(id) => {
                    self.retire_channels(k, id);
                    continue;
                }
                Reply::Allocate {
                    lookup,
                    memory,
                    ref channel,
                    ..
                } => {
                    // A later token reply names only the client and object.
                    // Refuse ambiguous handles before changing either queue.
                    if lookup == 0
                        && m.memory != memory
                        && self
                            .tables(k)
                            .is_some_and(|t| t.find(channel.object).is_some())
                    {
                        return Err(-17);
                    }
                    lookup == 0 && m.memory == memory
                }
                Reply::Token(id, _) => self.tables(k).is_some_and(|t| t.find(id).is_some()),
            };
            if matches && chosen.replace(k).is_some() {
                return Err(-16);
            }
        }
        if !tracked {
            return Ok(());
        }
        match reply {
            Reply::Free(_) => Ok(()),
            Reply::Allocate {
                lookup,
                channel,
                chunk,
                ..
            } => {
                if lookup != 0 {
                    return Err(lookup);
                }
                let k = chosen.ok_or(-2)?;
                self.check_window(k)?;
                self.admit_channel(k, &channel, chunk)
            }
            Reply::Token(id, token) => self.bind_token(chosen.ok_or(-2)?, id, token),
        }
    }
}

// Publish under the RM mutex so a free or handle reuse cannot overtake
// a token reply. Keep runtime decoder state off the ioctl stack.
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct Descriptor {
    pub(crate) parent: u32,
    pub(crate) object: u32,
    pub(crate) entries: u32,
    pub(crate) ring: u64,
    pub(crate) userd: u64,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
#[repr(C)]
struct Mapping {
    client: u32,
    memory: u32,
    phys: u64,
    offset: u64,
    bytes: u64,
}

// [O] The doorbell window that the 580.178.04 CUDA library maps for a context.
// Only this exact write-only BAR0 window supports trapping on a CPU write.
const BELL_WINDOW: u64 = 0xbb_0000;
const BELL_BYTES: u64 = 0x1_0000;

#[repr(C)]
#[derive(Default)]
struct ShadowRequest {
    phys: u64,
    bytes: u64,
    starts: [u64; 2],
    lengths: [u64; 2],
    readable: bool,
    writable: bool,
    probe: bool,
}

#[repr(C)]
#[derive(Default)]
struct ShadowPlan {
    mapping: Mapping,
    offset: u64,
    track: bool,
    doorbell: bool,
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_plan_shadow(
    request: &ShadowRequest,
    reply: Option<&Mapping>,
    plan: &mut ShadowPlan,
) -> i32 {
    let r = request;
    *plan = ShadowPlan::default();
    if !r.probe || !r.writable || r.bytes == 0 {
        return 0;
    }
    let bell = !r.readable;
    if bell {
        if r.bytes != BELL_BYTES {
            return 0;
        }
    } else {
        let Some(mapping) =
            reply.filter(|m| m.memory != 0 && m.phys == r.phys && m.bytes == r.bytes)
        else {
            return 0;
        };
        plan.mapping = *mapping;
    }
    let bar = usize::from(r.readable);
    let Some(offset) = r.phys.checked_sub(r.starts[bar]).filter(|offset| {
        r.bytes <= r.lengths[bar]
            && *offset <= r.lengths[bar] - r.bytes
            && (!bell || *offset == BELL_WINDOW)
    }) else {
        // A bad doorbell must never become an ordinary writable page.
        return if bell { -95 } else { 0 };
    };
    plan.offset = offset;
    plan.track = true;
    plan.doorbell = bell;
    0
}

#[derive(Debug, PartialEq, Eq)]
enum Observation {
    Ignore,
    Map(u32, Mapping),
    Poll(u32),
    Channel(u32, Reply),
}

// These are the reply layouts of the 580 driver series. Read byte slices
// because neither the copied header nor the parameters require alignment.
fn observe_reply(
    cmd: u32,
    top: &[u8],
    params: &[u8],
    chunk: u32,
    resolve: impl FnOnce(u32, u32, u64, u64, &mut u64) -> i32,
) -> Observation {
    use crate::le::idx::{u32 as word, u64 as pair};
    use Observation::{Channel, Ignore, Map, Poll};
    if top.len() < 16 {
        return Ignore;
    }
    let client = word(top, 0);
    let object = word(top, 8);
    match cmd {
        0x4e if top.len() >= 56 && word(top, 40) == 0 => Map(
            word(top, 48),
            Mapping {
                client,
                memory: object,
                offset: pair(top, 16),
                bytes: pair(top, 24),
                phys: pair(top, 32),
            },
        ),
        0x29 if word(top, 12) == 0 => Channel(client, Reply::Free(object)),
        0x2a if top.len() >= 32 && word(top, 28) == 0 => match object {
            0x20801702 => Poll(client),
            0xc36f0108 if params.len() >= 4 => {
                Channel(client, Reply::Token(word(top, 4), word(params, 0)))
            }
            _ => Ignore,
        },
        0x2b if top.len() >= 32
            && word(top, 12) == 0xc56f
            && word(top, if top.len() >= 48 { 40 } else { 28 }) == 0 =>
        {
            // Report unsupported layouts only to a tracked dock client.
            let mut channel = Descriptor::default();
            let mut memory = 0;
            let mut lookup = -95;
            if params.len() == 368 && word(params, 4) == word(params, 32) {
                memory = word(params, 4);
                channel.parent = word(top, 4);
                channel.object = object;
                channel.entries = word(params, 16);
                channel.userd = pair(params, 64);
                lookup = resolve(
                    client,
                    memory,
                    pair(params, 8),
                    8 * u64::from(channel.entries),
                    &mut channel.ring,
                );
            }
            Channel(
                client,
                Reply::Allocate {
                    channel,
                    memory,
                    lookup,
                    chunk,
                },
            )
        }
        _ => Ignore,
    }
}

fn trace_reply(cmd: u32, top: &[u8]) -> bool {
    top.len() >= 16 && matches!(cmd, 0x27 | 0x2b | 0x4a | 0x4e | 0x57)
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Reply {
    Free(u32),
    Allocate {
        channel: Descriptor,
        memory: u32,
        lookup: i32,
        chunk: u32,
    },
    Token(u32, u32),
}

#[cfg(not(test))]
pub(crate) mod linux {
    use super::*;
    use core::ffi::c_void;
    type Ptr = *mut c_void;
    #[repr(C)]
    #[derive(Default)]
    struct Storage {
        channels: *mut [Channel; CHANNELS],
        sem: *mut [Semaphore; SEMAPHORES],
        wb: *mut [Writeback; SLOTS],
        quiet: *mut [History; HISTORY],
        count: *mut u32,
        retry: *mut Retry,
        comparison: *mut u64,
    }
    unsafe extern "C" {
        fn nv_rs_uvm_dock_offset(
            client: u32,
            memory: u32,
            va: u64,
            bytes: u64,
            offset: *mut u64,
        ) -> i32;
        fn nv_rs_dock_map_reply(fd: u32, mapping: &Mapping);
        pub(crate) fn nv_rs_dock_registry_lock();
        pub(crate) fn nv_rs_dock_registry_unlock();
        fn nv_rs_dock_probe_submit(client: u32) -> i32;
        fn nv_rs_dock_reply_trace(cmd: u32, size: u32, top: *const u8);
        pub(crate) fn nv_rs_dock_map_next(prev: Ptr) -> Ptr;
        fn nv_rs_dock_map_view(k: Ptr, m: *mut Map, storage: *mut Storage);
        fn nv_rs_dock_map_reserve(k: Ptr, entries: u32, bytes: u32) -> i32;
        pub(crate) fn nv_rs_pci_usb_wc_window(pci: Ptr, base: *mut u64, n: *mut u64) -> i32;
        fn nv_rs_dock_channel_trace(
            event: u32,
            slot: u32,
            object: u32,
            token: u32,
            ring: u64,
            entries: u32,
            userd: u64,
        );
    }
    // SAFETY: the C caller holds probe_lock until routing returns. Each
    // shadow owns at most one queue. Borrow it only through &mut self,
    // never across a list walk, allocation or callback into the registry.
    #[derive(Copy, Clone, PartialEq, Eq)]
    #[repr(transparent)]
    pub(crate) struct Key(Ptr);
    impl Key {
        pub(crate) fn raw(self) -> Ptr {
            self.0
        }
    }
    pub(crate) struct Linux(());
    impl Linux {
        /// # Safety
        /// Keep the probe lock held and all map keys live for this call.
        /// Only one registry may borrow the queue storage at a time.
        pub(crate) unsafe fn locked() -> Self {
            Self(())
        }
        fn inspect(k: Key) -> (Map, Storage) {
            let mut m = Map::default();
            let mut s = Storage::default();
            unsafe { nv_rs_dock_map_view(k.0, &mut m, &mut s) }
            (m, s)
        }
    }
    impl Registry for Linux {
        type Key = Key;
        fn first(&self) -> Option<Key> {
            self.next(Key(core::ptr::null_mut()))
        }
        fn next(&self, k: Key) -> Option<Key> {
            let next = unsafe { nv_rs_dock_map_next(k.0) };
            (!next.is_null()).then_some(Key(next))
        }
        fn view(&self, k: Key) -> Map {
            Self::inspect(k).0
        }
        fn tables(&mut self, k: Key) -> Option<Tables<'_>> {
            let s = Self::inspect(k).1;
            unsafe {
                Some(Tables {
                    channels: s.channels.as_mut()?,
                    sem: s.sem.as_mut()?,
                    wb: s.wb.as_mut()?,
                    quiet: s.quiet.as_mut()?,
                    count: s.count.as_mut()?,
                    retry: s.retry.as_mut()?,
                    comparison: s.comparison.as_mut()?,
                })
            }
        }
        fn reserve(&mut self, k: Key, entries: u32, bytes: u32) -> Result<()> {
            match unsafe { nv_rs_dock_map_reserve(k.0, entries, bytes) } {
                0 => Ok(()),
                rc => Err(rc),
            }
        }
        fn window(&self, k: Key) -> Result<(u64, u64)> {
            let (mut base, mut n) = (0, 0);
            match unsafe { nv_rs_pci_usb_wc_window(self.view(k).pci, &mut base, &mut n) } {
                0 => Ok((base, n)),
                rc => Err(rc),
            }
        }
        fn trace(event: u32, i: usize, id: u32, token: u32, ring: u64, entries: u32, userd: u64) {
            unsafe { nv_rs_dock_channel_trace(event, i as u32, id, token, ring, entries, userd) }
        }
    }
    // SAFETY: Linux passes immutable kernel copies valid until return.
    // The UVM lookup must finish before the registry lock is acquired.
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_reply(
        cmd: u32,
        top: *const u8,
        size: usize,
        params: *const u8,
        len: usize,
        chunk: u32,
        enabled: bool,
        trace: bool,
    ) -> i32 {
        if size < 16 || top.is_null() || size > isize::MAX as usize {
            return 0;
        }
        let top = unsafe { core::slice::from_raw_parts(top, size) };
        if enabled {
            let params = if params.is_null() || len > isize::MAX as usize {
                &[][..]
            } else {
                unsafe { core::slice::from_raw_parts(params, len) }
            };
            let event = observe_reply(
                cmd,
                top,
                params,
                chunk,
                |client, memory, va, n, off| unsafe {
                    nv_rs_uvm_dock_offset(client, memory, va, n, off)
                },
            );
            match event {
                Observation::Ignore => (),
                Observation::Map(fd, m) => unsafe { nv_rs_dock_map_reply(fd, &m) },
                Observation::Poll(client) => return unsafe { nv_rs_dock_probe_submit(client) },
                Observation::Channel(client, reply) => {
                    unsafe { nv_rs_dock_registry_lock() };
                    let result = unsafe { Linux::locked() }.dock_route(client, reply);
                    unsafe { nv_rs_dock_registry_unlock() };
                    if let Err(rc) = result {
                        return rc;
                    }
                }
            }
        }
        if trace && trace_reply(cmd, top) {
            unsafe { nv_rs_dock_reply_trace(cmd, size as u32, top.as_ptr()) }
        }
        0
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::super::usb_dock_semaphore::{arm_slot, tests::release_fixture};
    use super::*;
    #[test]
    fn shadow_requires_exact_bell_window_before_faults_are_enabled() {
        let mut r = ShadowRequest {
            phys: 0x1000_0000 + BELL_WINDOW,
            bytes: BELL_BYTES,
            starts: [0x1000_0000, 0],
            lengths: [BELL_WINDOW + BELL_BYTES, 0],
            probe: true,
            writable: true,
            readable: false,
        };
        let mut plan = ShadowPlan::default();
        assert_eq!(nv_rs_usb_plan_shadow(&r, None, &mut plan), 0);
        assert!(plan.track && plan.doorbell);
        assert_eq!(plan.offset, BELL_WINDOW);
        r.lengths[0] -= 1;
        assert_eq!(nv_rs_usb_plan_shadow(&r, None, &mut plan), -95);
        assert!(!plan.track && !plan.doorbell);
        r.phys -= 4096;
        assert_eq!(nv_rs_usb_plan_shadow(&r, None, &mut plan), -95);
        r.phys = 0;
        assert_eq!(nv_rs_usb_plan_shadow(&r, None, &mut plan), -95);
        r.bytes = 4096;
        assert_eq!(nv_rs_usb_plan_shadow(&r, None, &mut plan), 0);
        assert!(!plan.track);
    }

    #[test]
    fn shadow_queue_requires_matching_allocation_and_complete_bar_range() {
        let mut r = ShadowRequest {
            phys: 0x8000,
            bytes: 4096,
            starts: [0, 0x4000],
            lengths: [0, 0x5000],
            readable: true,
            writable: true,
            probe: true,
        };
        let m = Mapping {
            memory: 17,
            phys: r.phys,
            bytes: r.bytes,
            ..Default::default()
        };
        let mut plan = ShadowPlan::default();
        assert_eq!(nv_rs_usb_plan_shadow(&r, Some(&m), &mut plan), 0);
        assert!(plan.track && !plan.doorbell);
        assert_eq!((plan.offset, plan.mapping), (0x4000, m));
        for reply in [
            None,
            Some(Mapping { memory: 0, ..m }),
            Some(Mapping { phys: 1, ..m }),
            Some(Mapping { bytes: 1, ..m }),
        ] {
            assert_eq!(nv_rs_usb_plan_shadow(&r, reply.as_ref(), &mut plan), 0);
            assert!(!plan.track);
        }
        for (probe, writable, len) in [
            (true, true, 0x4fff),
            (true, false, 0x5000),
            (false, true, 0x5000),
        ] {
            r.probe = probe;
            r.writable = writable;
            r.lengths[1] = len;
            assert_eq!(nv_rs_usb_plan_shadow(&r, Some(&m), &mut plan), 0);
            assert!(!plan.track);
        }
    }

    pub(crate) const CHUNK: u32 = 65536;
    pub(crate) struct Queue {
        pub(crate) map: Map,
        retry: Retry,
        comparison: u64,
        pub(crate) channels: Box<[Channel; CHANNELS]>,
        sem: Box<[Semaphore; SEMAPHORES]>,
        wb: [Writeback; SLOTS],
        quiet: [History; HISTORY],
    }
    impl Queue {
        pub(crate) fn new() -> Self {
            Self {
                retry: Retry::default(),
                comparison: 0,
                map: Map {
                    client: 0xc1d00019,
                    memory: 0x5c000014,
                    bytes: 0x200000,
                    local: true,
                    ..Default::default()
                },
                channels: Box::new(core::array::from_fn(|_| Channel::default())),
                sem: release_fixture().0,
                wb: core::array::from_fn(|_| Writeback::default()),
                quiet: [History::default(); HISTORY],
            }
        }
    }
    pub(crate) struct TestBus {
        pub(crate) queues: Vec<Queue>,
        pub(crate) fail: bool,
    }
    impl Registry for TestBus {
        type Key = usize;
        fn first(&self) -> Option<usize> {
            (!self.queues.is_empty()).then_some(0)
        }
        fn next(&self, k: usize) -> Option<usize> {
            (k + 1 < self.queues.len()).then_some(k + 1)
        }
        fn view(&self, k: usize) -> Map {
            self.queues[k].map
        }
        fn tables(&mut self, k: usize) -> Option<Tables<'_>> {
            let q = &mut self.queues[k];
            (q.map.capacity != 0).then_some(Tables {
                channels: &mut q.channels,
                sem: &mut q.sem,
                wb: &mut q.wb,
                quiet: &mut q.quiet,
                count: &mut q.map.count,
                retry: &mut q.retry,
                comparison: &mut q.comparison,
            })
        }
        fn reserve(&mut self, k: usize, entries: u32, bytes: u32) -> Result<()> {
            assert_eq!(bytes, CHUNK + entries * 8);
            if self.fail {
                return Err(-12);
            }
            self.queues[k].map.capacity = entries;
            Ok(())
        }
        fn window(&self, _: usize) -> Result<(u64, u64)> {
            Ok((0x6200000, 0x7e00000))
        }
    }
    pub(crate) fn descriptor(id: u32, ring: u64, n: u32) -> Descriptor {
        Descriptor {
            parent: 3,
            object: id,
            entries: n,
            ring,
            userd: ring + 8 * u64::from(n),
        }
    }

    #[test]
    fn captured_channel_reply_checks_both_header_sizes_and_parameter_bounds() {
        let mut header = [0u8; 49];
        let top = &mut header[1..];
        let mut body = [0u8; 369];
        let params = &mut body[1..];
        for (off, value) in [
            (0, 0xc1d00019u32),
            (4, 0x5c000012),
            (8, 0x5c000019),
            (12, 0xc56f),
        ] {
            top[off..off + 4].copy_from_slice(&value.to_le_bytes());
        }
        for (off, value) in [
            (4, 0x5c000014u32),
            (8, 0x200000),
            (12, 2),
            (16, 1024),
            (32, 0x5c000014),
            (64, 0x2000),
        ] {
            params[off..off + 4].copy_from_slice(&value.to_le_bytes());
        }
        for size in 0..=48 {
            let got = observe_reply(
                0x2b,
                &top[..size],
                params,
                CHUNK,
                |client, memory, va, n, ring| {
                    assert_eq!(
                        (client, memory, va, n),
                        (0xc1d00019, 0x5c000014, 0x200200000, 8192)
                    );
                    *ring = 0;
                    0
                },
            );
            assert_eq!(
                got,
                if size < 32 {
                    Observation::Ignore
                } else {
                    Observation::Channel(
                        0xc1d00019,
                        Reply::Allocate {
                            channel: Descriptor {
                                parent: 0x5c000012,
                                object: 0x5c000019,
                                entries: 1024,
                                ring: 0,
                                userd: 0x2000,
                            },
                            memory: 0x5c000014,
                            lookup: 0,
                            chunk: CHUNK,
                        },
                    )
                }
            );
        }
        for len in 0..368 {
            assert!(matches!(
                observe_reply(0x2b, top, &params[..len], CHUNK, |_, _, _, _, _| panic!()),
                Observation::Channel(_, Reply::Allocate { lookup: -95, .. })
            ));
        }
        params[32] ^= 1;
        assert!(matches!(
            observe_reply(0x2b, top, params, CHUNK, |_, _, _, _, _| panic!()),
            Observation::Channel(_, Reply::Allocate { lookup: -95, .. })
        ));
        for (size, off) in [(32, 28), (48, 40)] {
            top[off] = 1;
            assert_eq!(
                observe_reply(0x2b, &top[..size], params, CHUNK, |_, _, _, _, _| panic!()),
                Observation::Ignore
            );
            top[off] = 0;
        }
    }

    #[test]
    fn reply_routes_only_complete_successful_observations() {
        let mut top = [0u8; 56];
        top[0] = 7;
        top[4] = 9;
        top[8] = 11;
        top[16] = 3;
        top[24] = 4;
        top[32] = 5;
        top[48] = 6;
        let observe = |cmd, bytes: &[u8], p: &[u8]| {
            observe_reply(cmd, bytes, p, CHUNK, |_, _, _, _, _| panic!())
        };
        assert_eq!(
            observe(0x4e, &top, &[]),
            Observation::Map(
                6,
                Mapping {
                    client: 7,
                    memory: 11,
                    offset: 3,
                    bytes: 4,
                    phys: 5
                }
            )
        );
        assert_eq!(observe(0x4e, &top[..55], &[]), Observation::Ignore);
        top[40] = 1;
        assert_eq!(observe(0x4e, &top, &[]), Observation::Ignore);
        assert_eq!(
            observe(0x29, &top[..16], &[]),
            Observation::Channel(7, Reply::Free(11))
        );
        top[8..12].copy_from_slice(&0xc36f0108u32.to_le_bytes());
        assert_eq!(observe(0x2a, &top, &[1; 3]), Observation::Ignore);
        assert_eq!(
            observe(0x2a, &top, &[8, 0, 0, 0]),
            Observation::Channel(7, Reply::Token(9, 8))
        );
        top[8..12].copy_from_slice(&0x20801702u32.to_le_bytes());
        assert_eq!(observe(0x2a, &top, &[]), Observation::Poll(7));
        top[28] = 1;
        assert_eq!(observe(0x2a, &top, &[]), Observation::Ignore);
        assert!(!trace_reply(0x2a, &top));
        assert!(trace_reply(0x4e, &top));
        assert!(!trace_reply(0x4e, &top[..15]));
    }

    #[test]
    fn growth_is_atomic_and_offsets_stay_relative() {
        let mut bus = TestBus {
            queues: vec![Queue::new()],
            fail: true,
        };
        let base = 1u64 << 32;
        bus.queues[0].map.base = base;
        bus.queues[0].map.bytes = 4096;
        let mut c = descriptor(3, base, 64);
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-12));
        assert_eq!(bus.view(0).count, 0);
        bus.fail = false;
        bus.admit_channel(0, &c, CHUNK).unwrap();
        assert_eq!(
            (
                bus.queues[0].channels[0].ring,
                bus.queues[0].channels[0].userd
            ),
            (0, 512)
        );
        assert_eq!((c.ring, c.userd), (base, base + 512));
        c.object += 1;
        c.ring = base + 1024;
        c.userd = base + 508;
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-17));
        c.userd = base + 3584;
        c.ring = base + 1016;
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-17));
        c.ring = base + 1024;
        bus.queues[0].map.bytes -= 1;
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-22));
        bus.queues[0].map.bytes += 1;
        bus.admit_channel(0, &c, CHUNK).unwrap();
        assert_eq!(bus.view(0).count, 2);
        assert_eq!(
            ring_bytes(
                u64::MAX - 4095,
                4096,
                0,
                u64::MAX - 4095,
                u64::MAX - 3583,
                64
            ),
            0
        );
        assert_eq!(ring_bytes(base, 4096, 0, base - 8, base + 512, 64), 0);
        assert_eq!(ring_bytes(0, 4096, 0, 0, 512, 1 << 31), 0);
    }

    #[test]
    fn growth_failure_and_retirement_preserve_pending_slot_ownership() {
        let mut bus = TestBus {
            queues: vec![Queue::new()],
            fail: false,
        };
        let mut c = descriptor(4, 0x1800, 32);
        c.userd = 0x400;
        bus.admit_channel(0, &c, CHUNK).unwrap();
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-17));
        c.object = 5;
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-17));
        c.ring = 0x800;
        c.userd = 0x1000;
        c.entries = 64;
        bus.fail = true;
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-12));
        assert_eq!((bus.view(0).count, bus.view(0).capacity), (1, 32));
        bus.fail = false;
        bus.admit_channel(0, &c, CHUNK).unwrap();
        bus.bind_token(0, 5, 0).unwrap();
        assert_eq!(bus.bind_token(0, 5, 1), Err(-22));
        assert!(!bus.queues[0].channels[0].ready);
        bus.retire_channels(0, 5);
        assert_eq!(bus.bind_token(0, 5, 0), Err(-2));
        bus.queues[0].wb[0].used = true;
        bus.queues[0].wb[0].ch = 1;
        bus.admit_channel(0, &c, CHUNK).unwrap();
        assert_eq!(bus.queues[0].channels[2].object, 5);
        bus.retire_channels(0, 5);
        bus.queues[0].wb[0].used = false;
        bus.admit_channel(0, &c, CHUNK).unwrap();
        assert_eq!(bus.queues[0].channels[1].object, 5);
        bus.retire_channels(0, 3);
        assert_eq!(bus.view(0).count, 0);
    }
    #[test]
    fn retired_channel_reserves_layout_and_device_token_until_last_reference() {
        let mut bus = TestBus {
            queues: vec![Queue::new(), Queue::new()],
            fail: false,
        };
        let c = descriptor(4, 0, 64);
        bus.admit_channel(0, &c, CHUNK).unwrap();
        bus.bind_token(0, 4, 0).unwrap();
        let q = &mut bus.queues[0];
        q.channels[0].outstanding = true;
        assert!(bus.tables(0).unwrap().unfinished());
        let q = &mut bus.queues[0];
        q.wb[0].used = true;
        arm_slot(&mut q.sem[0], true, false, 0, 7, 4, 0, &mut 0, 100);
        bus.retire_channels(0, 4);
        let old = &bus.queues[0].channels[0];
        assert!(!old.ready && !old.outstanding);
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-16));
        assert_eq!(
            bus.admit_channel(0, &descriptor(5, c.userd, 64), CHUNK),
            Err(-16)
        );
        bus.admit_channel(0, &descriptor(6, 4096, 64), CHUNK)
            .unwrap();
        bus.bind_token(0, 6, 1).unwrap();
        bus.admit_channel(1, &c, CHUNK).unwrap();
        assert_eq!(bus.bind_token(1, 4, 0), Err(-16));
        bus.queues[0].sem[0].used = false;
        assert_eq!(bus.bind_token(1, 4, 0), Err(-16));
        bus.queues[0].wb[0].used = false;
        bus.bind_token(1, 4, 0).unwrap();
        bus.admit_channel(0, &c, CHUNK).unwrap();
        assert_eq!(bus.queues[0].channels[0].object, 4);
    }

    #[test]
    fn all_slots_respect_pending_work_and_reverse_tokens() {
        let mut bus = TestBus {
            queues: vec![Queue::new()],
            fail: false,
        };
        for i in 0..CHANNELS as u32 {
            let c = descriptor(10 + i, 4096 * u64::from(i), 64);
            bus.admit_channel(0, &c, CHUNK).unwrap();
            bus.bind_token(0, c.object, CHANNELS as u32 - i).unwrap();
        }
        let c = descriptor(300, 0x100000, 64);
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-28));
        bus.retire_channels(0, 10);
        let q = &mut bus.queues[0];
        arm_slot(&mut q.sem[0], false, true, 0, 7, 4, 0, &mut 0, 100);
        assert_eq!(bus.admit_channel(0, &c, CHUNK), Err(-28));
        bus.queues[0].sem[0].used = false;
        bus.admit_channel(0, &c, CHUNK).unwrap();
        let slot = &bus.queues[0].channels[0];
        assert_eq!(slot.object, c.object);
        assert!(!slot.ready);
        bus.retire_channels(0, bus.view(0).client);
        assert_eq!(bus.view(0).count, 0);
    }

    #[test]
    fn sibling_contexts_route_by_memory_then_object_and_retire_separately() {
        let mut bus = TestBus {
            queues: vec![Queue::new(), Queue::new()],
            fail: false,
        };
        let client = 0xc1d00012;
        for (i, q) in bus.queues.iter_mut().enumerate() {
            q.map.client = client;
            q.map.owner = core::ptr::dangling_mut();
            q.map.mm = core::ptr::dangling_mut();
            q.map.memory = 0x5c00001c + 2 * i as u32;
            q.map.bar = 0xf000000 + 0x200000 * i as u64;
        }
        let alloc = |memory, object| Reply::Allocate {
            channel: descriptor(object, 0, 1024),
            memory,
            lookup: 0,
            chunk: CHUNK,
        };
        let first = bus.view(0).memory;
        let second = bus.view(1).memory;
        let a = 0x5c000025;
        let b = a + 1;
        bus.dock_route(client, alloc(first, a)).unwrap();
        assert_eq!(bus.dock_route(client, alloc(second, a)), Err(-17));
        bus.queues[1].map.bar -= 1;
        assert_eq!(bus.dock_route(client, alloc(second, b)), Err(-16));
        bus.queues[1].map.bar += 1;
        bus.queues[1].map.client += 1;
        assert_eq!(bus.check_window(1), Err(-16));
        bus.queues[1].map.client = client;
        assert_eq!(bus.view(1).capacity, 0);
        bus.dock_route(client, alloc(second, b)).unwrap();
        bus.dock_route(client, Reply::Token(b, 9)).unwrap();
        assert_eq!(bus.dock_route(client, Reply::Token(a, 9)), Err(-16));
        bus.dock_route(client, Reply::Token(a, 8)).unwrap();
        bus.dock_route(client, Reply::Free(first)).unwrap();
        assert_eq!(bus.view(0).count, 0);
        assert_eq!(bus.view(1).count, 1);
        assert_eq!(bus.queues[1].channels[0].token, 9);
        bus.dock_route(client, Reply::Free(client)).unwrap();
        assert_eq!(bus.view(1).count, 0);
    }

    #[test]
    fn token_reply_precedes_free_and_same_handle_reuse() {
        // At the first RM unlock a competing thread can complete a free
        // and a new allocation. Replay that schedule at the Linux handoff.
        let source = include_str!("../../../kernel-open/nvidia/rmapi_node.c");
        let (_, after_execute) = source.split_once("result = nv_rs_rmapi_execute(").unwrap();
        let (locked, _) = after_execute
            .split_once("mutex_unlock(&nv_rs_rmapi_lock)")
            .unwrap();
        let publish = "result = nv_rs_dock_channel_reply(";
        assert_eq!(source.matches(publish).count(), 1);
        let mut bus = TestBus {
            queues: vec![Queue::new()],
            fail: false,
        };
        let client = bus.view(0).client;
        let object = 0x5c000019;
        let memory = bus.view(0).memory;
        let alloc = |ring| Reply::Allocate {
            channel: descriptor(object, ring, 1024),
            memory,
            lookup: 0,
            chunk: CHUNK,
        };
        bus.dock_route(client, alloc(0)).unwrap();
        let old = Reply::Token(object, 0x10011);
        let delayed = if locked.contains(publish) {
            bus.dock_route(client, old).unwrap();
            None
        } else {
            Some(old)
        };
        bus.dock_route(client, Reply::Free(object)).unwrap();
        bus.dock_route(client, alloc(0x4000)).unwrap();
        if let Some(reply) = delayed {
            bus.dock_route(client, reply).unwrap();
        }
        let replacement = &bus.queues[0].channels[0];
        assert!(
            !replacement.ready,
            "stale token reached a replacement channel"
        );
        bus.dock_route(client, Reply::Token(object, 0xf)).unwrap();
        let replacement = &bus.queues[0].channels[0];
        assert_eq!((replacement.ring, replacement.token), (0x4000, 0xf));
    }

    #[test]
    fn route_by_process_and_reject_duplicate_device_tokens() {
        let mut bus = TestBus {
            queues: vec![Queue::new(), Queue::new()],
            fail: false,
        };
        let client = bus.view(0).client;
        let c = descriptor(0x5c000019, 0, 1024);
        let alloc = || Reply::Allocate {
            channel: descriptor(c.object, c.ring, c.entries),
            memory: 0x5c000014,
            lookup: 0,
            chunk: CHUNK,
        };
        assert_eq!(bus.dock_route(client, alloc()), Err(-16));
        bus.queues[1].map.local = false;
        bus.queues[0].map.bar = 0x6e00000;
        assert_eq!(bus.dock_route(client, alloc()), Err(-16));
        bus.queues[0].map.bar = 0xe800000;
        bus.dock_route(client, alloc()).unwrap();
        bus.dock_route(client, Reply::Token(c.object, 8)).unwrap();
        bus.admit_channel(1, &c, CHUNK).unwrap();
        assert_eq!(bus.bind_token(1, c.object, 8), Err(-16));
        bus.dock_route(client, Reply::Free(c.object)).unwrap();
        assert_eq!(bus.view(1).count, 1);
        bus.bind_token(1, c.object, 8).unwrap();
    }
}
