//! Publish GPU changes to a pin without overwriting unrelated CPU stores.

/// before holds the bytes host and GPU last agreed on. A published byte
/// becomes the new agreed value, so a later copy of the same unchanged
/// GPU byte cannot overwrite a newer CPU store. Returns the published
/// bytes the CPU had also changed: each one replaced a CPU store.
///
/// # Safety
/// The adapter holds the allocation lock and maps a writable destination
/// for `bytes` bytes. Both private buffers cover the same length, before
/// is writable, and neither aliases the destination. All spans fit in isize.
pub unsafe fn nv_rs_usb_dock_merge(
    host: *mut u8,
    before: *mut u8,
    after: *const u8,
    bytes: usize,
) -> usize {
    let mut replaced = 0;
    for index in 0..bytes {
        // SAFETY: all three spans cover this index. Do not construct a
        // mutable slice over the CPU mapping or store an unchanged byte.
        unsafe {
            let value = after.add(index).read();
            let agreed = before.add(index).read();
            if value != agreed {
                replaced += usize::from(host.add(index).read_volatile() != agreed);
                host.add(index).write_volatile(value);
                before.add(index).write(value);
            }
        }
    }
    replaced
}

// The mirror lock protects list membership, address-space bindings, bitmap
// storage and each owner's reference count. A map holds one reference and
// each mirror holds one more until its final page is removed.
use super::usb_dock_layout::{dock_overlap, Registry};
use super::usb_dock_upload::{self as upload, Uploads};
use core::ffi::c_void;
use core::ptr::null_mut;

const MIRRORS: usize = 256;
const SHIFT: u32 = 12;
const PAGE: u64 = 1 << SHIFT;
const NO_BAR: u64 = u64::MAX;
const WORD: u32 = usize::BITS;

#[repr(C)]
#[derive(Default)]
struct Mirror {
    space: u64,
    va: u64,
    len: u64,
    token: u64,
    start_page: u64,
    phys: u64,
    wc_off: u64,
    holes: *mut usize,
    gpu_id: u32,
    pages: u32,
    used: bool,
    partial: bool,
}
#[repr(C)]
pub(super) struct Client {
    next: *mut Client,
    // Each reference is held by a shadow or tree that pins this PCI object.
    pci: *mut c_void,
    mm: *mut c_void,
    refs: usize,
    gpu_id: u32,
    uploads: *mut c_void,
    sync_all: bool,
    has_space: bool,
    error: i32,
    space: u64,
    mirrors: [Mirror; MIRRORS],
}
#[cfg(target_pointer_width = "64")]
const _: () =
    assert!(core::mem::size_of::<Mirror>() == 80 && core::mem::size_of::<Client>() == 20544);

#[path = "usb_dock_copy.rs"]
pub(super) mod transfer;

fn nv_rs_usb_valid_range(start: u64, len: u64) -> bool {
    len != 0 && start.checked_add(len).is_some()
}

impl Mirror {
    fn checked_pages(&self) -> Result<u32, i32> {
        if !nv_rs_usb_valid_range(self.va, self.len)
            || !nv_rs_usb_valid_range(self.phys, self.len)
            || (self.wc_off != NO_BAR && !nv_rs_usb_valid_range(self.wc_off, self.len))
        {
            return Err(-22);
        }
        let pages = self.len.div_ceil(PAGE);
        if pages > i32::MAX as u64 {
            return Err(-7);
        }
        if self.start_page > ((u64::MAX - self.len) >> SHIFT) {
            return Err(-34);
        }
        Ok(pages as u32)
    }
    fn aliases(&self, m: &Self) -> bool {
        m.used
            && (self.token == m.token
                || dock_overlap(self.phys, self.len, m.phys, m.len)
                || (self.wc_off != NO_BAR
                    && m.wc_off != NO_BAR
                    && dock_overlap(self.wc_off, self.len, m.wc_off, m.len)))
    }
    // A set bit denotes an unmapped page. Skip whole words in large holes.
    fn next_page(&self, start: u32, hole: bool) -> u32 {
        if !self.partial {
            return if hole {
                self.pages
            } else {
                start.min(self.pages)
            };
        }
        let mut i = start;
        while i < self.pages {
            // SAFETY: partial mirrors reserve ceil(pages/WORD) words at admission.
            let word = unsafe { self.holes.add((i / WORD) as usize).read() };
            let bits = (if hole { word } else { !word }) & (usize::MAX << (i % WORD));
            let base = i - i % WORD;
            if bits != 0 {
                return (base + bits.trailing_zeros()).min(self.pages);
            }
            i = base + WORD;
        }
        self.pages
    }
    fn first_live(&self, va: u64, end: u64) -> Option<u32> {
        if !self.used || va >= end || end <= self.va || va >= self.va + self.len {
            return None;
        }
        let first = if self.partial {
            self.next_page((va.saturating_sub(self.va) >> SHIFT) as u32, false)
        } else {
            0
        };
        (first < self.pages && self.va + (u64::from(first) << SHIFT) < end).then_some(first)
    }
    // Return a detached contiguous view. Never export the owner's bitmap.
    unsafe fn project(&self, first: u32, last: u32, out: *mut Self) {
        let offset = u64::from(first) << SHIFT;
        // SAFETY: Linux passes writable, possibly uninitialized stack storage.
        // Write the complete record before any borrow of its bool fields.
        unsafe {
            out.write(Self {
                space: self.space,
                va: self.va + offset,
                len: self.len.min(u64::from(last) << SHIFT) - offset,
                token: self.token,
                start_page: self.start_page + u64::from(first),
                phys: self.phys + offset,
                wc_off: if self.wc_off == NO_BAR {
                    NO_BAR
                } else {
                    self.wc_off + offset
                },
                holes: null_mut(),
                gpu_id: self.gpu_id,
                pages: last - first,
                used: true,
                partial: false,
            })
        }
    }
    // The caller has already checked that at least one live page intersects.
    fn remove_pages(&mut self, va: u64, end: u64) -> bool {
        if va <= self.va && end >= self.va + self.len {
            return true;
        }
        if self.holes.is_null() {
            return false;
        }
        let mut first = va.saturating_sub(self.va).div_ceil(PAGE) as u32;
        let last = if end >= self.va + self.len {
            self.pages
        } else {
            ((end - self.va) >> SHIFT) as u32
        };
        while first < last {
            let count = (last - first).min(WORD - first % WORD);
            let mask = (usize::MAX >> (WORD - count)) << (first % WORD);
            // SAFETY: bitmap allocation covers all pages. Both locks are held.
            unsafe {
                *self.holes.add((first / WORD) as usize) |= mask;
            }
            first += count;
        }
        self.partial = true;
        self.next_page(0, false) == self.pages
    }
}

#[cfg(not(test))]
mod storage {
    use super::*;
    unsafe extern "C" {
        pub(super) fn nv_rs_dock_pin_lock();
        pub(super) fn nv_rs_dock_pin_unlock();
        pub(super) fn nv_rs_dock_pin_writable(pin: &Mirror) -> bool;
        pub(super) fn nv_rs_dock_visit_pin(
            state: *mut c_void,
            pci: *mut c_void,
            pin: &Mirror,
        ) -> bool;
        pub(super) fn nv_rs_dock_alloc_owner(mm: *mut c_void) -> *mut Client;
        pub(super) fn nv_rs_dock_drop_owner(owner: *mut Client);
        pub(super) fn nv_rs_dock_alloc_words(words: u32) -> *mut usize;
    }
    pub(super) unsafe fn free_words(ptr: *mut usize, _words: u32) {
        unsafe { super::super::usb_dock_completion::linux::nv_rs_dock_free_buffer(ptr.cast()) }
    }
}
#[cfg(test)]
mod storage {
    use super::*;
    pub(super) unsafe fn nv_rs_dock_alloc_owner(mm: *mut c_void) -> *mut Client {
        // All fields accept a zero bit pattern.
        let mut c = unsafe { Box::<Client>::new_zeroed().assume_init() };
        c.mm = mm;
        Box::into_raw(c)
    }
    pub(super) unsafe fn nv_rs_dock_drop_owner(owner: *mut Client) {
        unsafe {
            free_words((*owner).uploads.cast(), INDEX_WORDS);
            drop(Box::from_raw(owner))
        }
    }
    pub(super) unsafe fn nv_rs_dock_alloc_words(words: u32) -> *mut usize {
        Box::into_raw(vec![0usize; words as usize].into_boxed_slice()).cast()
    }
    pub(super) unsafe fn free_words(ptr: *mut usize, words: u32) {
        if !ptr.is_null() {
            unsafe {
                drop(Box::from_raw(core::ptr::slice_from_raw_parts_mut(
                    ptr,
                    words as usize,
                )))
            }
        }
    }
}

struct Clients(*mut Client);
impl Iterator for Clients {
    type Item = *mut Client;
    fn next(&mut self) -> Option<Self::Item> {
        let c = self.0;
        if c.is_null() {
            return None;
        }
        // SAFETY: traversal runs entirely under the mirror lock.
        self.0 = unsafe { (*c).next };
        Some(c)
    }
}

// SAFETY for the registry entry points: callers serialize access under
// mirror_lock. Only the list head and individual mutable fields are borrowed.
// The worker may independently read immutable identity through a pinned VMA.
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_owner_put(head: &mut *mut Client, c: *mut Client) {
    let mut link = core::ptr::from_mut(head);
    unsafe {
        while !(*link).is_null() {
            if *link == c {
                if (*c).refs > 1 {
                    (*c).refs -= 1;
                    return;
                }
                *link = (*c).next;
                storage::nv_rs_dock_drop_owner(c);
                return;
            }
            link = &raw mut (**link).next;
        }
    }
}

unsafe fn install(c: *mut Client, m: &Mirror, pages: u32) -> Result<(), i32> {
    let mirrors = unsafe { &mut (*c).mirrors };
    let mut vacant = None;
    for slot in mirrors {
        if slot.first_live(m.va, m.va + m.len).is_some() {
            return Err(-17);
        }
        if !slot.used && vacant.is_none() {
            vacant = Some(slot)
        }
    }
    let slot = vacant.ok_or(-28)?;
    let holes = if pages > 1 {
        let ptr = unsafe { storage::nv_rs_dock_alloc_words(pages.div_ceil(WORD)) };
        if ptr.is_null() {
            return Err(-12);
        }
        ptr
    } else {
        null_mut()
    };
    // Commit the space binding only after the bitmap allocation succeeds.
    slot.space = m.space;
    slot.va = m.va;
    slot.len = m.len;
    slot.token = m.token;
    slot.start_page = m.start_page;
    slot.phys = m.phys;
    slot.wc_off = m.wc_off;
    slot.holes = holes;
    slot.gpu_id = m.gpu_id;
    slot.pages = pages;
    slot.used = true;
    slot.partial = false;
    unsafe {
        (*c).has_space = true;
        (*c).space = m.space;
    }
    Ok(())
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_owner_get(
    head: &mut *mut Client,
    pci: *mut c_void,
    mm: *mut c_void,
    gpu: u32,
    multi: bool,
    allowed: bool,
    request: Option<&Mirror>,
    out: *mut *mut Client,
) -> i32 {
    let pages = match request.map(Mirror::checked_pages).transpose() {
        Ok(n) => n,
        Err(rc) => return rc,
    };
    if mm.is_null() {
        return -22;
    }
    if multi && !allowed {
        return -13;
    }
    let mut owner = core::ptr::null_mut::<Client>();
    let mut alias = false;
    for ptr in Clients(*head) {
        let c = unsafe { &*ptr };
        let same = c.gpu_id == gpu && c.mm == mm;
        if let Some(m) = request {
            if c.has_space && (c.space == m.space) != same {
                return -16;
            }
            if c.gpu_id == gpu && !same && c.mirrors.iter().any(|other| m.aliases(other)) {
                alias = true;
            }
        }
        if c.gpu_id != gpu {
            continue;
        }
        if same {
            owner = ptr
        } else if !multi {
            return -16;
        }
    }
    unsafe {
        if !owner.is_null() && (*owner).error != 0 {
            return (*owner).error;
        }
        if !owner.is_null() && (*owner).pci != pci {
            return super::usb_dock_recovery::ESTALE;
        }
        if alias {
            return -16;
        }
        if owner.is_null() {
            owner = storage::nv_rs_dock_alloc_owner(mm);
            if owner.is_null() {
                return -12;
            }
            (*owner).pci = pci;
            (*owner).gpu_id = gpu;
            (*owner).next = *head;
            *head = owner;
        }
        let Some(refs) = (*owner).refs.checked_add(1) else {
            return -75;
        };
        (*owner).refs = refs;
        if let Err(rc) = request
            .zip(pages)
            .map(|(m, n)| install(owner, m, n))
            .transpose()
        {
            nv_rs_usb_owner_put(head, owner);
            return rc;
        }
        out.write(owner);
    }
    0
}

pub(super) unsafe fn owner_space(head: *mut Client, space: u64) -> *mut Client {
    Clients(head)
        .find(|&c| unsafe { (*c).has_space && (*c).space == space })
        .unwrap_or(null_mut())
}

pub(crate) unsafe fn comparison_lookup(owner: *const Client, va: u64) -> i32 {
    // The setter holds the mirror lock across the entire owner scan.
    unsafe { nv_rs_usb_lookup(owner, va, 4, null_mut()) }
}

// SAFETY: the pump pins the owner. Never move a source read across a
// release when a different VA can refer to the same allocation or BAR.
pub(super) unsafe fn isolated_source(owner: *const Client, va: u64, bytes: u64) -> bool {
    let mut view = Mirror::default();
    unsafe {
        #[cfg(not(test))]
        storage::nv_rs_dock_pin_lock();
        let isolated = nv_rs_usb_lookup(owner, va, bytes, &mut view) == 0
            && !(*owner)
                .mirrors
                .iter()
                .any(|m| m.first_live(va, va + bytes).is_none() && view.aliases(m));
        #[cfg(not(test))]
        storage::nv_rs_dock_pin_unlock();
        isolated
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_lookup(
    owner: *const Client,
    va: u64,
    n: u64,
    out: *mut Mirror,
) -> i32 {
    if !nv_rs_usb_valid_range(va, n) {
        return -22;
    }
    let end = va + n;
    for m in unsafe { &(*owner).mirrors } {
        if let Some(first) = m.first_live(va, end) {
            if m.va + (u64::from(first) << SHIFT) > va || m.va + m.len < end {
                return -34;
            }
            let last = m.next_page(first, true);
            if ((end - m.va - 1) >> SHIFT) >= u64::from(last) {
                return -34;
            }
            if !out.is_null() {
                unsafe { m.project(first, last, out) }
            }
            return 0;
        }
    }
    -2
}

// A BAR0 doorbell belongs to the process and may span CUDA contexts.
// A BAR1 queue still belongs to the old address space, even before its
// first submission. Account for every reference before permitting reuse.
fn only_doorbells(registry: &impl Registry, owner: *mut Client, mut shadows: usize) -> bool {
    if shadows == 0 {
        return false;
    }
    let mut next = registry.first();
    while let Some(k) = next {
        next = registry.next(k);
        let map = registry.view(k);
        if map.owner != owner.cast() {
            continue;
        }
        if !map.doorbell || map.file_error != 0 || shadows == 0 {
            return false;
        }
        shadows -= 1;
    }
    shadows == 0
}

#[cfg(not(test))]
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_unmap(
    head: *mut Client,
    space: u64,
    va: u64,
    len: u64,
    released: &mut Mirror,
    end_out: *mut u64,
) -> *mut Client {
    // SAFETY: mirror_take holds the probe and mirror locks in that order.
    let registry = unsafe { super::usb_dock_layout::linux::Linux::locked() };
    unsafe { unmap(&registry, head, space, va, len, released, end_out) }
}

// Drain one allocation per call. UVM repeats until no allocation can be
// returned. Partial holes survive the pass and require no new storage.
unsafe fn unmap(
    registry: &impl Registry,
    head: *mut Client,
    space: u64,
    va: u64,
    len: u64,
    released: &mut Mirror,
    end_out: *mut u64,
) -> *mut Client {
    released.used = false;
    if len != u64::MAX && (va | len) & (PAGE - 1) != 0 {
        return null_mut();
    }
    let end = va.saturating_add(len);
    let owner = unsafe { owner_space(head, space) };
    if owner.is_null() {
        return null_mut();
    }
    let mut touched = false;
    for m in unsafe { &mut (*owner).mirrors } {
        if m.space != space || m.first_live(va, end).is_none() {
            continue;
        }
        touched = true;
        if m.remove_pages(va, end) {
            released.phys = m.phys;
            released.len = m.len;
            released.gpu_id = m.gpu_id;
            released.used = true;
            unsafe { storage::free_words(m.holes, m.pages.div_ceil(WORD)) }
            m.holes = null_mut();
            m.used = false;
            break;
        }
    }
    if va == 0 && len == u64::MAX {
        // The adapter drops the returned mirror reference after this call.
        // Do not admit a new space until the final empty drain pass.
        let c = unsafe { &*owner };
        let mirrors = c.mirrors.iter().filter(|m| m.used).count() + usize::from(released.used);
        let reusable =
            c.error == 0 && only_doorbells(registry, owner, c.refs.saturating_sub(mirrors));
        let c = unsafe { &mut *owner };
        if !reusable {
            super::usb_dock_recovery::nv_rs_usb_client_failure(
                &mut c.error,
                super::usb_dock_recovery::ESTALE,
            );
        }
        if !released.used {
            c.has_space = false;
            c.space = 0;
            // Drop old upload edges, collision spans and the full-sync fallback.
            let index = core::mem::replace(&mut c.uploads, null_mut());
            unsafe { storage::free_words(index.cast(), INDEX_WORDS) };
            c.sync_all = false;
        }
    } else if !touched {
        return null_mut();
    }
    if let Some(index) = unsafe { (*owner).uploads.cast::<Uploads>().as_mut() } {
        upload::upload_forget(index, va, end)
    }
    unsafe { end_out.write(end) }
    owner
}

const INDEX_WORDS: u32 =
    core::mem::size_of::<Uploads>().div_ceil(core::mem::size_of::<usize>()) as u32;

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_index_pin(
    owner: *mut Client,
    base: u64,
    bytes: u32,
    target: u64,
    shift: u32,
) -> bool {
    // SAFETY: the mirror lock serializes lazy allocation and all index accesses.
    unsafe {
        if (*owner).refs == 0 || (*owner).sync_all || !upload::upload_valid(base, bytes, target) {
            return true;
        }
        if (*owner).uploads.is_null() {
            (*owner).uploads = storage::nv_rs_dock_alloc_words(INDEX_WORDS).cast();
        }
        let indexed = (*owner)
            .uploads
            .cast::<Uploads>()
            .as_mut()
            .is_some_and(|u| upload::upload_add(u, base, bytes, target, shift));
        (*owner).sync_all = !indexed;
        indexed
    }
}

const PREVIEW_WORDS: u32 =
    core::mem::size_of::<upload::Pending>().div_ceil(core::mem::size_of::<usize>()) as u32;

// Belongs to one prospective kick, including all entries across wrap.
// The graph is allocated only on the first valid table pointer.
#[derive(Default)]
pub(super) struct PinPreview {
    graph: *mut upload::Pending,
    expanded: *mut Uploads,
    pub(super) all_selected: bool,
    full: bool,
}
impl Drop for PinPreview {
    fn drop(&mut self) {
        if !self.expanded.is_null() {
            unsafe { storage::free_words(self.expanded.cast(), INDEX_WORDS) }
        }
        if !self.graph.is_null() {
            unsafe { storage::free_words(self.graph.cast(), PREVIEW_WORDS) }
        }
    }
}
impl PinPreview {
    // SAFETY: owner is null or pinned by the queue for this call.
    pub(super) unsafe fn remember(
        &mut self,
        owner: *mut Client,
        base: u64,
        bytes: u32,
        target: u64,
    ) {
        if self.full || !upload::upload_valid(base, bytes, target) {
            return;
        }
        if self.expanded.is_null() {
            if self.graph.is_null() {
                self.graph = unsafe { storage::nv_rs_dock_alloc_words(PREVIEW_WORDS) }.cast();
            }
            let Some(graph) = (unsafe { self.graph.as_mut() }) else {
                self.full = true;
                return;
            };
            if graph.stage_target(base, bytes, target, SHIFT) {
                return;
            }
            // The one-page staging limit is not a dependency limit. An
            // all-pin scan here can block the release a peer copy needs.
            // Continue in a private index with the live collision rules.
            unsafe {
                #[cfg(not(test))]
                storage::nv_rs_dock_pin_lock();
                self.replay_preview(owner);
                #[cfg(not(test))]
                storage::nv_rs_dock_pin_unlock();
            }
            if self.full {
                return;
            }
        }
        self.full = !unsafe { upload::upload_add(&mut *self.expanded, base, bytes, target, SHIFT) };
    }

    // SAFETY: the mirror mutex protects the live graph. Staging exists
    // and no private index has been allocated for this kick yet.
    unsafe fn replay_preview(&mut self, owner: *mut Client) {
        self.expanded = unsafe { storage::nv_rs_dock_alloc_words(INDEX_WORDS) }.cast();
        let Some(dst) = (unsafe {
            self.expanded
                .cast::<core::mem::MaybeUninit<Uploads>>()
                .as_mut()
        }) else {
            self.full = true;
            return;
        };
        unsafe {
            if !owner.is_null()
                && let Some(live) = (*owner).uploads.cast::<Uploads>().as_ref()
            {
                super::usb_dock_layout::preview_copy(live, dst);
            }
            (*self.graph).replay_into(dst.assume_init_mut());
        }
    }

    // SAFETY: the queue pins owner. No reference into its mirror table
    // survives a lock release. Only detached spans reach the predicate.
    pub(super) unsafe fn conflicts(
        &mut self,
        owner: *mut Client,
        argument: u64,
        mut blocked: impl FnMut(u64, u64) -> bool,
    ) -> bool {
        let mut conflict = false;
        unsafe {
            #[cfg(not(test))]
            storage::nv_rs_dock_pin_lock();
            walk_selected(owner, argument, SHIFT, self, |pin| {
                if blocked(pin.va, pin.len) {
                    #[cfg(not(test))]
                    {
                        conflict = with_pin_unlocked(pin, || true).unwrap_or(false);
                    }
                    #[cfg(test)]
                    {
                        conflict = true;
                    }
                }
                !conflict
            });
            #[cfg(not(test))]
            storage::nv_rs_dock_pin_unlock();
        }
        conflict
    }
}

#[cfg(not(test))]
unsafe fn with_pin_unlocked(pin: &Mirror, visit: impl FnOnce() -> bool) -> Option<bool> {
    unsafe {
        storage::nv_rs_dock_pin_unlock();
        let result = storage::nv_rs_dock_pin_writable(pin).then(visit);
        storage::nv_rs_dock_pin_lock();
        result
    }
}

// A zero argument requests the explicit full scan. An incomplete graph
// requires the same selection, including pins mapped at distinct GPU VAs.
// Resolve the borrowed targets while locked, before any adapter callback.
unsafe fn select_pins(
    owner: *mut Client,
    argument: u64,
    shift: u32,
    preview: &mut PinPreview,
    selected: &mut [u64; MIRRORS.div_ceil(64)],
) {
    // SAFETY: the owner holds the index allocation throughout this walk.
    let mirrors = unsafe { &(*owner).mirrors };
    let lowest_pin = mirrors
        .iter()
        .filter(|m| m.used)
        .map(|m| m.va)
        .min()
        .unwrap_or(u64::MAX);
    let targets = unsafe {
        if argument != 0
            && !(*owner).sync_all
            && !preview.full
            && preview.expanded.is_null()
            && let Some(graph) = preview.graph.as_ref()
            && let Some(live) = (*owner).uploads.cast::<Uploads>().as_ref()
            && graph.needs_replay(live)
        {
            preview.replay_preview(owner);
        }
        if argument == 0 || (*owner).sync_all || preview.full {
            None
        } else if let Some(index) = preview.expanded.as_mut() {
            upload::upload_targets(index, argument, shift, lowest_pin)
        } else if let Some(graph) = preview.graph.as_mut() {
            graph.resolve_pending(
                (*owner).uploads.cast::<Uploads>().as_ref(),
                argument,
                shift,
                lowest_pin,
            )
        } else if let Some(u) = (*owner).uploads.cast::<Uploads>().as_mut() {
            upload::upload_targets(u, argument, shift, lowest_pin)
        } else {
            Some(core::slice::from_ref(&argument))
        }
    };
    preview.all_selected = targets.is_none();
    for (i, m) in mirrors.iter().enumerate() {
        if m.used
            && targets.is_none_or(|addresses| {
                addresses
                    .iter()
                    .any(|&va| m.first_live(va, va.saturating_add(1)).is_some())
            })
        {
            selected[i / 64] |= 1u64 << (i % 64);
        }
    }
}

// CPU address and GPU address are separate namespaces. The mirror token
// and projected page offset identify the backing allocation in either mode.
#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_pin_eligible(
    pin: &Mirror,
    user: bool,
    writable: bool,
    external: bool,
    cpu: u64,
) -> bool {
    if !user || !writable || external || cpu == 0 {
        return false;
    }
    pin.start_page
        .checked_mul(PAGE)
        .and_then(|offset| cpu.checked_add(offset))
        .is_some_and(|start| nv_rs_usb_valid_range(start, pin.len))
}

// The queue retains the client. The visitor drops and reacquires the
// mirror lock. Never retain a mirror reference or bitmap across that call.
unsafe fn walk_pins(
    owner: *mut Client,
    argument: u64,
    shift: u32,
    visit: impl FnMut(&Mirror) -> bool,
) {
    unsafe { walk_selected(owner, argument, shift, &mut PinPreview::default(), visit) }
}

unsafe fn walk_selected(
    owner: *mut Client,
    argument: u64,
    shift: u32,
    preview: &mut PinPreview,
    mut visit: impl FnMut(&Mirror) -> bool,
) {
    let mut selected = [0u64; MIRRORS.div_ceil(64)];
    unsafe { select_pins(owner, argument, shift, preview, &mut selected) };
    for i in 0..MIRRORS {
        if selected[i / 64] & (1u64 << (i % 64)) == 0 {
            continue;
        }
        let mut cursor = 0;
        loop {
            let pin = {
                // SAFETY: the lock protects this slot until projection completes.
                let m = unsafe { &(*owner).mirrors[i] };
                let Some(first) = m.first_live(cursor, u64::MAX) else {
                    break;
                };
                let mut pin = core::mem::MaybeUninit::uninit();
                // SAFETY: project initializes the whole detached record.
                unsafe {
                    m.project(first, m.next_page(first, true), pin.as_mut_ptr());
                    pin.assume_init()
                }
            };
            cursor = pin.va + pin.len;
            if !visit(&pin) {
                return;
            }
        }
    }
}

#[cfg(not(test))]
#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_launch_pins(
    owner: *mut Client,
    argument: u64,
    shift: u32,
    state: *mut c_void,
    pci: *mut c_void,
) {
    // SAFETY: Linux holds the queue and mirror locks on entry and return.
    unsafe {
        walk_pins(owner, argument, shift, |pin| {
            with_pin_unlocked(pin, || storage::nv_rs_dock_visit_pin(state, pci, pin))
                .unwrap_or(true)
        })
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::usb_dock_layout::tests::{Queue, TestBus};
    use super::*;
    fn mapping(space: u64, va: u64, len: u64) -> Mirror {
        Mirror {
            space,
            va,
            len,
            token: 7,
            start_page: 3,
            phys: 0x100000,
            wc_off: 0x200000,
            gpu_id: 1,
            ..Default::default()
        }
    }
    struct Pool {
        head: *mut Client,
    }
    impl Pool {
        fn add(&mut self, process: usize, m: &Mirror) -> Result<*mut Client, i32> {
            self.admit(process, 1, m.gpu_id, Some(m))
        }
        fn admit(
            &mut self,
            process: usize,
            pci: usize,
            gpu: u32,
            m: Option<&Mirror>,
        ) -> Result<*mut Client, i32> {
            let mut out = null_mut();
            // The test owns a private registry. Process tokens are opaque.
            let rc = unsafe {
                nv_rs_usb_owner_get(
                    &mut self.head,
                    core::ptr::without_provenance_mut(pci),
                    core::ptr::without_provenance_mut(process),
                    gpu,
                    true,
                    true,
                    m,
                    &mut out,
                )
            };
            if rc == 0 {
                Ok(out)
            } else {
                Err(rc)
            }
        }
        fn take(&mut self, space: u64, va: u64, len: u64) -> Option<Mirror> {
            self.take_with(
                &TestBus {
                    queues: vec![],
                    fail: false,
                },
                space,
                va,
                len,
            )
        }
        fn take_with(&mut self, r: &TestBus, space: u64, va: u64, len: u64) -> Option<Mirror> {
            let mut out = Mirror::default();
            let c = unsafe { unmap(r, self.head, space, va, len, &mut out, &mut 0) };
            if !out.used {
                return None;
            }
            unsafe { nv_rs_usb_owner_put(&mut self.head, c) }
            Some(out)
        }
    }
    pub(crate) fn with_test_pin(va: u64, run: impl FnOnce(*mut Client)) {
        let mut pool = Pool { head: null_mut() };
        let owner = pool.add(1, &mapping(1, va, PAGE)).unwrap();
        run(owner);
        pool.take(1, va, PAGE).unwrap();
        assert!(pool.head.is_null());
    }

    #[test]
    fn adjacent_source_requires_one_unaliased_projection() {
        let mut pool = Pool { head: null_mut() };
        let src = mapping(101, 0x7f6fc00000, 2 * PAGE);
        let owner = pool.add(1, &src).unwrap();
        let isolated = || unsafe { isolated_source(owner, src.va, src.len) };
        assert!(isolated());
        for alias in 0..4 {
            let mut other = mapping(101, 0x201400000, PAGE);
            if alias != 0 {
                other.token += 1;
            }
            if alias != 1 {
                other.phys += src.len;
            }
            if alias != 2 {
                other.wc_off += src.len;
            }
            assert_eq!(pool.add(1, &other), Ok(owner));
            assert_eq!(isolated(), alias == 3);
            pool.take(other.space, other.va, other.len).unwrap();
        }
        assert!(pool.take(src.space, src.va + PAGE, PAGE).is_none());
        assert!(!isolated());
        pool.take(src.space, src.va, PAGE).unwrap();
        assert!(pool.head.is_null());
    }

    #[test]
    fn detach_rejects_replacement_until_the_last_mirror_is_gone() {
        use super::super::usb_dock_layout::{
            tests::{Queue, TestBus},
            Registry,
        };
        use super::super::usb_dock_recovery::{nv_rs_usb_client_failure, ESTALE};
        use super::super::usb_dock_worker::detach_queue;
        let mut pool = Pool { head: null_mut() };
        let m = mapping(101, 0x7f57e00000, PAGE);
        let owner = pool.add(1, &m).unwrap();
        let file = pool.admit(1, 1, 1, None).unwrap();
        assert_eq!(owner, file);
        let mut queue = Queue::new();
        queue.map.owner = owner.cast();
        queue.map.file = core::ptr::dangling_mut();
        queue.map.pci = unsafe { (*owner).pci };
        queue.map.capacity = 64;
        let mut r = TestBus {
            queues: vec![queue],
            fail: false,
        };
        r.tables(0).unwrap().wb[0].used = true;
        detach_queue(&mut r, 0, |k, rc| {
            assert_eq!(k, 0);
            unsafe { nv_rs_usb_client_failure(&mut (*owner).error, rc) };
        });
        drop(r);
        unsafe { nv_rs_usb_owner_put(&mut pool.head, file) };
        assert_eq!(pool.admit(1, 1, 1, None), Err(ESTALE));
        let peer = pool.admit(2, 1, 1, None).unwrap();
        pool.take(101, m.va, m.len).unwrap();
        let fresh = pool.admit(1, 1, 1, None).unwrap();
        unsafe {
            nv_rs_usb_owner_put(&mut pool.head, fresh);
            nv_rs_usb_owner_put(&mut pool.head, peer);
        }
        assert!(pool.head.is_null());
    }

    #[test]
    fn context_rebind_requires_only_healthy_doorbells() {
        for case in ["bell", "queue", "failed", "unlisted", "mixed", "other"] {
            let mut pool = Pool { head: null_mut() };
            let owner = pool.admit(1, 1, 1, None).unwrap();
            let mut bus = TestBus {
                queues: vec![Queue::new()],
                fail: false,
            };
            let q = &mut bus.queues[0].map;
            q.owner = owner.cast();
            q.doorbell = case != "queue";
            if case == "failed" {
                q.file_error = -5;
            }
            if case == "unlisted" {
                q.owner = null_mut();
            }
            if case == "mixed" || case == "other" {
                let mut queue = Queue::new();
                if case == "mixed" {
                    queue.map.owner = pool.admit(1, 1, 1, None).unwrap().cast();
                }
                bus.queues.push(queue);
            }
            let mut pin = mapping(101, 0x7f57e00000, PAGE);
            pool.add(1, &pin).unwrap();
            unsafe {
                nv_rs_usb_index_pin(owner, 0x200000, 8, pin.va, 0);
                assert!(!(*owner).uploads.is_null());
                (*owner).sync_all = true;
            }
            pool.take_with(&bus, 101, 0, u64::MAX).unwrap();
            pin.space = 102;
            assert!(pool.add(1, &pin).is_err());
            assert!(pool.take_with(&bus, 101, 0, u64::MAX).is_none());
            assert!(unsafe { (*owner).uploads.is_null() && !(*owner).sync_all });
            if case == "bell" || case == "other" {
                assert_eq!(pool.add(1, &pin), Ok(owner));
                pool.take_with(&bus, 102, pin.va, PAGE).unwrap();
            } else {
                assert_eq!(pool.add(1, &pin), Err(-116));
            }
            unsafe {
                if case == "mixed" {
                    nv_rs_usb_owner_put(&mut pool.head, owner);
                }
                nv_rs_usb_owner_put(&mut pool.head, owner);
            }
            assert!(pool.head.is_null());
        }
    }

    #[test]
    fn queue_close_during_two_mirror_drain_preserves_first_failure() {
        for close_at in 0..=3 {
            for prior in [0, -5] {
                let mut pool = Pool { head: null_mut() };
                let owner = pool.admit(1, 1, 1, None).unwrap();
                let mut bus = TestBus {
                    queues: vec![Queue::new(), Queue::new()],
                    fail: false,
                };
                bus.queues[0].map.owner = owner.cast();
                bus.queues[0].map.doorbell = true;
                bus.queues[1].map.owner = pool.admit(1, 1, 1, None).unwrap().cast();
                for va in [0x203a00000, 0x201400000] {
                    assert_eq!(pool.add(1, &mapping(101, va, 0x200000)), Ok(owner));
                }
                unsafe { (*owner).error = prior };
                for pass in 0..=3 {
                    if pass == close_at {
                        bus.queues.pop().unwrap();
                        unsafe { nv_rs_usb_owner_put(&mut pool.head, owner) };
                    }
                    if pass < 3 {
                        let released = pool.take_with(&bus, 101, 0, u64::MAX);
                        assert_eq!(released.is_some(), pass < 2);
                        assert_eq!(unsafe { (*owner).has_space }, pass < 2);
                    }
                }
                let expected = match (prior, close_at) {
                    (0, 0) => Ok(owner),
                    (0, _) => Err(-116),
                    (error, _) => Err(error),
                };
                let next = mapping(102, 0x203a00000, PAGE);
                assert_eq!(pool.add(1, &next), expected);
                if expected.is_ok() {
                    pool.take(102, next.va, PAGE).unwrap();
                }
                unsafe { nv_rs_usb_owner_put(&mut pool.head, owner) };
                assert!(pool.head.is_null());
            }
        }
    }

    #[test]
    fn retired_space_releases_key_but_cannot_reactivate_old_shadows() {
        for live in [0, 1, 2] {
            let mut pool = Pool { head: null_mut() };
            let shadow = pool.admit(1, 1, 1, None).unwrap();
            let m = mapping(101, 0x7f57e00000, PAGE);
            pool.add(1, &m).unwrap();
            if live == 0 {
                pool.take(101, m.va, PAGE).unwrap();
            } else if live == 2 {
                let mut second = mapping(101, m.va + PAGE, PAGE);
                second.phys += PAGE;
                second.wc_off += PAGE;
                pool.add(1, &second).unwrap();
            }
            for _ in 0..live {
                pool.take(101, 0, u64::MAX).unwrap();
                assert_eq!(pool.admit(1, 1, 1, None), Err(-116));
            }
            assert!(pool.take(101, 0, u64::MAX).is_none());
            assert!(unsafe { owner_space(pool.head, 101) }.is_null());
            assert_eq!(pool.add(1, &m), Err(-116));
            pool.add(2, &m).unwrap();
            unsafe { nv_rs_usb_owner_put(&mut pool.head, shadow) };
            pool.take(101, m.va, PAGE).unwrap();
            assert!(pool.head.is_null());
        }
    }

    #[test]
    fn rebind_cannot_inherit_surviving_mirrors_or_shadows() {
        let mut pool = Pool { head: null_mut() };
        let m = mapping(1, 0x7f71600000, 3 * PAGE);
        for keep_mirror in [true, false] {
            let shadow = pool.admit(1, 1, 1, None).unwrap();
            assert_eq!(pool.add(1, &m), Ok(shadow));
            if keep_mirror {
                unsafe { nv_rs_usb_owner_put(&mut pool.head, shadow) };
                assert!(pool.take(1, m.va + PAGE, PAGE).is_none());
            } else {
                pool.take(1, m.va, m.len).unwrap();
            }
            for request in [None, Some(&m)] {
                assert_eq!(pool.admit(1, 2, 1, request), Err(-116));
            }
            assert_eq!(unsafe { (*shadow).refs }, 1);
            if keep_mirror {
                pool.take(1, m.va, m.len).unwrap();
            } else {
                unsafe { nv_rs_usb_owner_put(&mut pool.head, shadow) };
            }
            assert!(pool.head.is_null());
            pool.admit(1, 2, 1, Some(&m)).unwrap();
            pool.take(1, m.va, m.len).unwrap();
            assert!(pool.head.is_null());
        }
    }

    #[test]
    fn preview_walk_combines_committed_and_pending_edges_without_publishing() {
        let mut pool = Pool { head: null_mut() };
        let m = mapping(1, 0x7f71600000, 3 * PAGE);
        let owner = pool.add(1, &m).unwrap();
        let base = 0x7f71400ff0;
        let table = 0x7f71403000;
        let middle = 0x7f71405000;
        assert!(unsafe { nv_rs_usb_index_pin(owner, table, 32, middle, SHIFT) });
        let check = |p: &mut PinPreview, arg, addr| unsafe {
            p.conflicts(owner, arg, |va, bytes| dock_overlap(va, bytes, addr, 1))
        };
        {
            let mut p = PinPreview::default();
            unsafe { p.remember(owner, base, 32, table + 8) };
            unsafe { p.remember(owner, middle, 8, base) };
            unsafe { p.remember(owner, middle, 8, m.va + 1) };
            assert!(check(&mut p, base + 16, m.va + 2 * PAGE));
            assert!(!check(&mut p, base + 32, m.va));
            assert!(pool.take(1, m.va + PAGE, PAGE).is_none());
            assert!(!check(&mut p, base, m.va + PAGE));
            assert!(check(&mut p, base, m.va + 2 * PAGE));
            assert!(check(&mut p, 0, m.va));
        }
        let mut retry = PinPreview::default();
        assert!(!check(&mut retry, base, m.va));
        assert!(!check(&mut retry, table, m.va));
        unsafe { retry.remember(owner, base, u32::MAX, m.va) };
        assert!(check(&mut retry, table, m.va));
        pool.take(1, m.va, m.len).unwrap();
        assert!(pool.head.is_null());
    }

    #[test]
    fn mapped_pin_permissions_and_address_bounds() {
        let pin = mapping(1, 4 * PAGE, PAGE);
        let eligible = |cpu| nv_rs_usb_pin_eligible(&pin, true, true, false, cpu);
        assert!(eligible(PAGE));
        assert!(eligible(2 * PAGE));
        for cpu in [0, u64::MAX - 3 * PAGE, u64::MAX] {
            assert!(!eligible(cpu));
        }
        for (user, write, external) in [
            (false, true, false),
            (true, false, false),
            (true, true, true),
        ] {
            assert!(!nv_rs_usb_pin_eligible(&pin, user, write, external, PAGE));
        }
    }
    #[test]
    fn indirect_selection_follows_live_targets_only() {
        let mut pool = Pool { head: null_mut() };
        let m = mapping(1, PAGE, PAGE);
        let c = pool.add(1, &m).unwrap();
        let base = 0x7f71401ff0;
        let record = 0x7f71403000;
        let index = move |addr, n, target| {
            assert!(unsafe { nv_rs_usb_index_pin(c, addr, n, target, SHIFT) })
        };
        let selected = |owner, va| {
            let mut found = false;
            unsafe {
                walk_pins(owner, va, SHIFT, |pin| {
                    found = pin.va == PAGE;
                    false
                })
            }
            found
        };
        index(base, 32, record + 8);
        assert!(!selected(c, base + 16));
        index(record, 16, PAGE + 1);
        index(record, 16, base);
        index(base + 128, 8, record);
        index(u64::MAX - 8, 16, PAGE);
        for va in [base, base + 16, base + 31, base + 128, record + 8, PAGE + 7] {
            assert!(selected(c, va));
        }
        for va in [base - 1, base + 32, u64::MAX - 8] {
            assert!(!selected(c, va));
        }
        // Retain a queue reference across unmap and address reuse.
        unsafe {
            (*c).refs += 1;
        }
        pool.take(1, PAGE, PAGE).unwrap();
        assert_eq!(pool.add(1, &m), Ok(c));
        assert!(!selected(c, base));
        index(record, 16, PAGE + 2048);
        assert!(selected(c, base));
        unsafe {
            nv_rs_usb_owner_put(&mut pool.head, c);
        }
        pool.take(1, PAGE, PAGE).unwrap();
        assert!(pool.head.is_null());
        let next = pool.add(2, &m).unwrap();
        assert!(!selected(next, base));
        pool.take(1, PAGE, PAGE).unwrap();
    }
    #[test]
    fn recorded_indirect_launch_keeps_selective_and_full_scans_distinct() {
        use super::super::usb_dock_method::{tests::Capture, Decoder};
        // [O] Mapped ranges and recorded inline words from the GA102 indirect
        // access run. The trace logs at most eight words of each upload.
        let pins = [
            (0x200400000, 0x400000),
            (0x201600000, 0x400000),
            (0x201a00000, 0x400000),
            (0x201e00000, 0x400000),
            (0x202200000, 0x400000),
            (0x202600000, 0x400000),
            (0x202a00000, 0x400000),
            (0x202e00000, 0x400000),
            (0x203200000, 0x200000),
            (0x203400000, 0x200000),
            (0x203600000, 0x200000),
            (0x203800000, 0x200000),
            (0x203a00000, 0x200000),
            (0x203c00000, 0x200000),
            (0x203e00000, 0x200000),
            (0x204000000, 0x200000),
            (0x7f86000000, 0x200000),
            (0x7f85e00000, 0x200000),
            (0x7f85a00000, 0x200000),
            (0x7f84a00000, 0x200000),
            (0x7f71600000, 0x200000),
        ];
        let mut pool = Pool { head: null_mut() };
        for (i, &(va, len)) in pins.iter().enumerate() {
            let pin = Mirror {
                token: i as u64 + 1,
                phys: (i as u64 + 1) << 22,
                wc_off: NO_BAR,
                start_page: 0,
                ..mapping(1, va, len)
            };
            pool.add(1, &pin).unwrap();
        }
        let owner = pool.head;
        let launch = |with_upload, full| {
            let mut d = Decoder::default();
            let mut s = Capture::default();
            let mut inline = |base: u64, len, data: &[u32]| {
                for (m, v) in [
                    (0x188, (base >> 32) as u32),
                    (0x18c, base as u32),
                    (0x180, len),
                    (0x1b0, 1),
                ] {
                    d.decode_method(&mut s, 0, m, v, full).unwrap();
                }
                for &v in data {
                    d.decode_method(&mut s, 0, 0x1b4, v, full).unwrap();
                }
            };
            if with_upload {
                inline(
                    0x7f71400000,
                    48,
                    &[0x71400010, 0x7f, 0x71400020, 0x7f, 1, 0, 0x71600000, 0x7f],
                );
            }
            inline(
                0x7f86220000,
                0x160,
                &[0x100, 1, 1, 2, 1, 1, 0x8d000000, 0x7f],
            );
            inline(0x7f86220160, 8, &[0x71400000, 0x7f]);
            for (base, n, target) in s.table {
                assert!(unsafe { nv_rs_usb_index_pin(owner, base, n, target, SHIFT) });
            }
            let mut seen = Vec::new();
            for arg in s.pins {
                unsafe {
                    walk_pins(owner, arg, SHIFT, |pin| {
                        let range = (pin.va, pin.len);
                        if nv_rs_usb_pin_eligible(pin, true, true, false, pin.va)
                            && !seen.contains(&range)
                        {
                            seen.push(range);
                        }
                        true
                    })
                }
            }
            seen
        };
        // With no visible table upload the explicit mode must still
        // cover every writable pin. Never infer edges from header words.
        assert!(launch(false, false).is_empty());
        assert_eq!(launch(false, true), pins);
        assert_eq!(launch(true, false), [(0x7f71600000, 0x200000)]);
        assert_eq!(launch(true, true), pins);
        for (va, len) in pins {
            pool.take(1, va, len).unwrap();
        }
        assert!(pool.head.is_null());
    }

    #[test]
    fn large_preview_keeps_unrelated_copy_available_until_an_argument_reaches_it() {
        // GA102 entry 590. A copy waits for the compute release at the
        // end of this entry. Its destination is a writable 2 MiB pin.
        let mut pool = Pool { head: null_mut() };
        let dst = 0x7f1cc00000;
        let pin = mapping(1, dst, 0x200000);
        let owner = pool.add(1, &pin).unwrap();
        let conflicts = |preview: &mut PinPreview, arg| unsafe {
            preview.conflicts(owner, arg, |va, len| dock_overlap(va, len, dst, 0x30000))
        };
        let mut preview = PinPreview::default();
        let table = 0x7f31a68260;
        let prior = table + PAGE;
        assert!(unsafe { nv_rs_usb_index_pin(owner, prior, 8, table - PAGE, SHIFT) });
        for i in 0..128 {
            unsafe { preview.remember(owner, table - (127 - i) * PAGE, 32, 0x862000000001) };
        }
        let arg = 0x7f18090000;
        for va in [arg, 0x7f180d8a00, 0x7f1c9a8000, 0xc0] {
            assert!(!conflicts(&mut preview, va));
        }
        // Combine a committed edge, a staged edge and a later edge.
        assert!(!conflicts(&mut preview, prior));
        unsafe { preview.remember(owner, 0x862000000001, 8, dst) };
        assert!(conflicts(&mut preview, prior));
        assert!(!conflicts(&mut PinPreview::default(), prior));
        unsafe { preview.remember(owner, arg, 8, table) };

        assert!(conflicts(&mut preview, arg));
        assert!(!conflicts(&mut PinPreview::default(), arg));
        pool.take(1, pin.va, pin.len).unwrap();
    }

    #[test]
    fn preview_replays_source_overflow_before_selecting_pins() {
        for count in [128, 129] {
            let mut pool = Pool { head: null_mut() };
            let pin = mapping(1, 0x200400000, 2 * PAGE);
            let owner = pool.add(1, &pin).unwrap();
            let input = 0x7f4e007e80;
            let conflicts =
                |preview: &mut PinPreview| unsafe { preview.conflicts(owner, input, |_, _| true) };
            for word in 1..=count {
                assert!(unsafe { nv_rs_usb_index_pin(owner, input, 16, word, SHIFT) });
            }
            // One high but unmapped target changes the maximum on overflow.
            let high = 0x1e40000508b02;
            let mut preview = PinPreview::default();
            unsafe { preview.remember(owner, input, 16, high) };
            assert!(conflicts(&mut preview));
            assert!(!conflicts(&mut PinPreview::default()));
            assert!(unsafe { nv_rs_usb_index_pin(owner, input, 16, high, SHIFT) });
            assert!(conflicts(&mut PinPreview::default()));
            pool.take(1, pin.va, pin.len).unwrap();
            assert!(pool.head.is_null());
        }
    }

    #[test]
    fn decode_scalar_history_does_not_block_the_copy_waiting_for_compute() {
        // GA102 trace: the low word of each 4 KiB input is a float, the high
        // word is zero. Channel 12 waits for channel 1 before writing dst.
        let mut pool = Pool { head: null_mut() };
        let input = 0x7f68600000;
        let dst = 0x7f68401000;
        let pin = mapping(1, 0x7f68400000, 0x200000);
        let owner = pool.add(1, &pin).unwrap();
        let conflicts = |preview: &mut PinPreview| unsafe {
            preview.conflicts(owner, input, |va, len| dock_overlap(va, len, dst, 4))
        };
        for step in 0..=129 {
            let word = u64::from((step as f32).to_bits());
            let mut preview = PinPreview::default();
            unsafe { preview.remember(owner, input, 4096, word) };
            assert!(!conflicts(&mut preview), "preview step {step}");
            assert!(unsafe { nv_rs_usb_index_pin(owner, input, 4096, word, SHIFT) });
            assert!(!conflicts(&mut PinPreview::default()), "live step {step}");
        }

        // A later table can make a discarded target relevant. Both the
        // speculative and committed walks must reconsider the old bucket.
        let low = 0x43010000;
        let mut pending = PinPreview::default();
        unsafe { pending.remember(owner, low, 8, dst) };
        assert!(conflicts(&mut pending));
        assert!(!conflicts(&mut PinPreview::default()));
        assert!(unsafe { nv_rs_usb_index_pin(owner, low, 8, dst, SHIFT) });
        assert!(conflicts(&mut PinPreview::default()));
        pool.take(1, pin.va, pin.len).unwrap();
        assert!(pool.head.is_null());
    }

    #[test]
    fn incomplete_graph_and_explicit_scan_cover_only_this_clients_live_pins() {
        let mut pool = Pool { head: null_mut() };
        let m = mapping(1, 0x10000000, 3 * PAGE);
        let c = pool.add(1, &m).unwrap();
        let other = Mirror {
            token: 8,
            phys: 0x300000,
            wc_off: 0x400000,
            ..mapping(2, m.va, PAGE)
        };
        let peer = pool.add(2, &other).unwrap();
        assert!(pool.take(1, m.va + PAGE, PAGE).is_none());
        let table = 0x7f71401000;
        let scan = |owner, arg| {
            let mut runs = Vec::new();
            unsafe {
                walk_pins(owner, arg, SHIFT, |pin| {
                    // Both projections are pins with different CPU and GPU VAs.
                    if nv_rs_usb_pin_eligible(pin, true, true, false, PAGE) {
                        runs.push((pin.token, pin.start_page, pin.len));
                    }
                    true
                })
            };
            runs
        };
        let expected = [(7, 3, PAGE), (7, 5, PAGE)];
        assert_eq!(scan(c, 0), expected);
        assert!(scan(c, table).is_empty());
        for i in 1..=256 {
            assert!(unsafe { nv_rs_usb_index_pin(c, table, 8, i, SHIFT) });
        }
        // This address comes after bucket saturation and is never indexed.
        assert!(unsafe { nv_rs_usb_index_pin(c, table, 8, m.va, SHIFT) });
        assert_eq!(scan(c, table), expected);
        assert!(scan(c, table + PAGE).is_empty());
        assert!(scan(peer, table).is_empty());
        assert_eq!(scan(peer, 0), [(8, 3, PAGE)]);
        assert!(!unsafe { nv_rs_usb_index_pin(c, table, u32::MAX, m.va, SHIFT) });
        assert_eq!(scan(c, table + PAGE), expected);
        assert!(scan(peer, table + PAGE).is_empty());
        pool.take(1, m.va, m.len).unwrap();
        pool.take(2, other.va, other.len).unwrap();
        assert!(pool.head.is_null());
    }

    #[test]
    fn pin_walk_skips_holes_and_stops_on_failure() {
        let mut pool = Pool { head: null_mut() };
        let m = mapping(1, 0x10000000, 68 * PAGE);
        let c = pool.add(1, &m).unwrap();
        let hole = m.va + 63 * PAGE;
        assert!(pool.take(1, hole, 2 * PAGE).is_none());
        let scan = move |va, keep| {
            let mut runs = Vec::new();
            unsafe {
                walk_pins(c, va, SHIFT, |pin| {
                    assert!(pin.holes.is_null());
                    runs.push((pin.start_page, pin.len));
                    keep
                });
            }
            runs
        };
        assert!(scan(hole, true).is_empty());
        assert_eq!(scan(m.va + 1, false), [(3, 63 * PAGE)]);
        assert_eq!(
            scan(hole + 2 * PAGE, true),
            [(3, 63 * PAGE), (68, 3 * PAGE)]
        );
        unsafe {
            (*c).sync_all = true;
        }
        for va in [0, m.va, hole] {
            assert_eq!(scan(va, true), [(3, 63 * PAGE), (68, 3 * PAGE)]);
        }
        pool.take(1, m.va, m.len).unwrap();
    }
    #[test]
    fn short_final_page_returns_whole_backing_once() {
        let mut pool = Pool { head: null_mut() };
        let mut m = mapping(1, 0x10000000, PAGE + 8);
        m.start_page = u64::MAX >> SHIFT;
        assert_eq!(pool.add(1, &m), Err(-34));
        assert!(pool.head.is_null());
        m.start_page = 3;
        let c = pool.add(1, &m).unwrap();
        assert!(pool.take(1, m.va, PAGE).is_none());
        let mut v = Mirror::default();
        assert_eq!(unsafe { nv_rs_usb_lookup(c, m.va + PAGE, 8, &mut v) }, 0);
        assert_eq!((v.start_page, v.len, v.phys), (4, 8, m.phys + PAGE));
        let freed = pool.take(1, m.va + PAGE, PAGE).unwrap();
        assert_eq!((freed.phys, freed.len), (m.phys, m.len));
        assert!(pool.take(1, m.va, 2 * PAGE).is_none() && pool.head.is_null());
    }
    #[test]
    fn holes_preserve_peer_exclusion_and_offsets() {
        let mut pool = Pool { head: null_mut() };
        let m = mapping(1, 0x10000000, 68 * PAGE);
        let c = pool.add(1, &m).unwrap();
        let hole = m.va + 63 * PAGE;
        for _ in 0..2 {
            assert!(pool.take(1, hole, 2 * PAGE).is_none())
        }
        let mut v = Mirror::default();
        for (start, n, expected) in [
            (hole, PAGE * 2, -2),
            (hole - 4, 8, -34),
            (hole + PAGE * 2 - 4, 8, -34),
            (hole + PAGE * 2, PAGE * 3, 0),
        ] {
            assert_eq!(unsafe { nv_rs_usb_lookup(c, start, n, &mut v) }, expected)
        }
        assert_eq!(
            (v.start_page, v.phys, v.wc_off, v.len),
            (68, m.phys + 65 * PAGE, m.wc_off + 65 * PAGE, 3 * PAGE)
        );
        let mut other = mapping(2, hole, 2 * PAGE);
        other.token = 9;
        other.phys = m.phys + 63 * PAGE;
        other.wc_off = NO_BAR;
        assert_eq!(pool.add(2, &other), Err(-16));
        other.phys = 0x400000;
        other.wc_off = m.wc_off + 63 * PAGE;
        assert_eq!(pool.add(2, &other), Err(-16));
        other.wc_off = NO_BAR;
        other.space = 1;
        pool.add(1, &other).unwrap();
        assert!(pool.take(1, hole, PAGE).is_none());
        assert_eq!(unsafe { nv_rs_usb_lookup(c, hole + PAGE, PAGE, &mut v) }, 0);
        assert_eq!(
            (v.token, v.phys, v.wc_off, v.start_page),
            (9, other.phys + PAGE, NO_BAR, 4)
        );
        assert_eq!(pool.take(1, hole + PAGE, PAGE).unwrap().phys, other.phys);
        assert!(pool.take(1, m.va + PAGE, m.len - 2 * PAGE).is_none());
        assert!(pool.take(1, m.va + m.len - PAGE, PAGE).is_none());
        assert_eq!(pool.take(1, m.va, PAGE).unwrap().len, m.len);
        assert!(pool.head.is_null());
    }
    #[test]
    fn address_space_is_unique_and_capacity_rolls_back() {
        let mut pool = Pool { head: null_mut() };
        let mut m = mapping(1, PAGE, PAGE);
        for i in 1..=MIRRORS {
            m.va = i as u64 * PAGE;
            pool.add(1, &m).unwrap();
        }
        m.va = 0;
        assert_eq!(pool.add(1, &m), Err(-28));
        assert_eq!(unsafe { (*pool.head).refs }, MIRRORS);
        // A sparse selection must never alias the same bit in another
        // word. Include both sides of each boundary and the last slot.
        for i in [0, 63, 64, 127, 128, 191, 192, 255] {
            let va = (i + 1) * PAGE;
            let mut selected = Vec::new();
            unsafe {
                walk_pins(pool.head, va, SHIFT, |pin| {
                    selected.push(pin.va);
                    true
                })
            }
            assert_eq!(selected, [va]);
        }
        let mut all = Vec::new();
        unsafe {
            walk_pins(pool.head, 0, SHIFT, |pin| {
                all.push(pin.va);
                true
            })
        }
        assert_eq!(
            all,
            (1..=MIRRORS as u64).map(|i| i * PAGE).collect::<Vec<_>>()
        );
        m.gpu_id = 2;
        assert_eq!(pool.add(2, &m), Err(-16));
        m.space = 2;
        let peer = pool.add(2, &m).unwrap();
        let mut count = 0;
        while pool.take(1, 0, u64::MAX).is_some() {
            count += 1;
        }
        assert_eq!(count, MIRRORS);
        assert_eq!(unsafe { nv_rs_usb_lookup(peer, 0, PAGE, null_mut()) }, 0);
        assert_eq!(pool.take(2, 0, u64::MAX).unwrap().gpu_id, 2);
        assert!(pool.head.is_null());
    }

    #[test]
    fn comparison_uses_live_pages_across_two_processes_at_one_va() {
        use super::super::usb_dock_layout::tests::{Queue, TestBus};
        use super::super::usb_dock_worker::comparison;
        let mut pool = Pool { head: null_mut() };
        let base = 0x201438000;
        let a = pool.add(1, &mapping(1, base, 3 * PAGE)).unwrap();
        let mut peer = mapping(2, base, 3 * PAGE);
        peer.token = 8;
        peer.phys += 3 * PAGE;
        peer.wc_off += 3 * PAGE;
        let b = pool.add(2, &peer).unwrap();
        let mut r = TestBus {
            queues: vec![Queue::new(), Queue::new()],
            fail: false,
        };
        for (q, owner) in r.queues.iter_mut().zip([a, b]) {
            q.map.owner = owner.cast();
            q.map.count = 1;
            q.map.capacity = 64;
        }
        let mut seen = Vec::new();
        let mut run = |addr| {
            comparison(
                &mut r,
                Some(addr),
                |owner, va| unsafe { comparison_lookup(owner.cast(), va) },
                |k| seen.push(k),
            )
        };
        let word = base + PAGE + 4;
        assert_eq!(run(word), Err(-16));
        assert!(pool.take(1, base + PAGE, PAGE).is_none());
        assert_eq!(run(base), Err(-16));
        assert_eq!(run(word), Ok(word));
        assert_eq!(seen, [1]);
        assert!(pool.take(1, base, 3 * PAGE).is_some());
        assert!(pool.take(2, base, 3 * PAGE).is_some());
        assert!(pool.head.is_null());
    }

    #[test]
    fn split_and_whole_removal_at_identical_gpu_addresses() {
        let mut pool = Pool { head: null_mut() };
        let base = 0x200000000;
        let mut peer = mapping(102, base, 12 * PAGE);
        peer.gpu_id = 102;
        peer.phys = 0x400000;
        peer.wc_off = NO_BAR;
        peer.start_page = 0;
        let b = pool.add(1, &peer).unwrap();
        for first in [8, 0, 4] {
            let mut m = mapping(101, base + first * PAGE, 4 * PAGE);
            m.gpu_id = 101;
            m.phys += first * PAGE;
            m.wc_off = first * PAGE;
            m.start_page = 0;
            pool.add(1, &m).unwrap();
        }
        let a = unsafe { owner_space(pool.head, 101) };
        assert!(pool.take(101, base + 2 * PAGE, 2 * PAGE).is_none());
        let freed = pool.take(101, base + 4 * PAGE, 4 * PAGE).unwrap();
        assert_eq!(
            (freed.gpu_id, freed.phys, freed.len),
            (101, 0x104000, 4 * PAGE)
        );
        assert!(pool.take(101, base + 8 * PAGE, 2 * PAGE).is_none());
        let mut view = Mirror::default();
        for (c, i, n, offset) in [(a, 0, 2, 0), (a, 10, 2, 2), (b, 0, 12, 0)] {
            assert_eq!(
                unsafe { nv_rs_usb_lookup(c, base + i * PAGE, n * PAGE, &mut view) },
                0
            );
            assert_eq!((view.len, view.start_page), (n * PAGE, offset));
        }
        assert_eq!(
            unsafe { nv_rs_usb_lookup(a, base + 4 * PAGE, 1, null_mut()) },
            -2
        );
        assert!(pool.take(102, base + 4 * PAGE, PAGE).is_none());
        for (i, n) in [(0, 4), (5, 7)] {
            assert_eq!(
                unsafe { nv_rs_usb_lookup(b, base + i * PAGE, n * PAGE, &mut view) },
                0
            );
            assert_eq!((view.len, view.start_page), (n * PAGE, i));
        }
        for _ in 0..2 {
            let freed = pool.take(101, 0, u64::MAX).unwrap();
            assert_eq!((freed.gpu_id, freed.len), (101, 4 * PAGE));
        }
        assert!(pool.take(101, 0, u64::MAX).is_none());
        let freed = pool.take(102, 0, u64::MAX).unwrap();
        assert_eq!(
            (freed.gpu_id, freed.phys, freed.len),
            (102, 0x400000, 12 * PAGE)
        );
        assert!(pool.head.is_null());
    }
}
