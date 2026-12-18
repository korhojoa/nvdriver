//! Per-queue writeback ordering and late fence checks. All arguments are
//! held under the pump lock. The adapter owns storage and performs I/O.
use super::usb_dock_recovery::{deadline_reached, progress_expired, transfer_failed, Retry};
use super::usb_dock_semaphore::{same_words, Semaphore};

pub(super) const SLOTS: usize = 256;
pub(super) const HISTORY: usize = 32;
const QUIET: u8 = 4;

#[repr(C)]
#[derive(Default)]
pub struct Writeback {
    pub(super) va: u64,
    pub(super) retry: Retry,
    pub(super) bytes: u32,
    pub(super) seq: u32,
    last: [u32; 4],
    pub(super) until: usize,
    next: usize,
    step_ms: u16,
    pub(super) ch: u8,
    pub(super) used: bool,
    pub(super) lingering: bool,
    // The first release this channel armed after the last registration.
    // Once the GPU has passed it, every write of this range is complete.
    cover_len: u8,
    // The submission batch (Tracking::batch) of the last refresh of the
    // whole pin, 0: none. Host stores before that batch are on the GPU.
    pub(super) refreshed: u16,
    pub(super) snapshot: *mut u8,
    pub(super) token: u64,
    // The adapter reads view. Only the owner retains snapshot for kvfree.
    pub(super) view: *mut u8,
    offset: u32,
    charge: u32,
    // Repeated writes to the same destination can straddle releases.
    // Copy from the first dependency, retire only after the latest.
    first_seq: u32,
    cover_seq: u32,
    cover_va: u64,
    cover_want: u64,
}

#[repr(C)]
#[derive(Default, Copy, Clone)]
pub struct History {
    pub(super) va: u64,
    quiet: u8,
    late: bool,
}

#[cfg(target_pointer_width = "64")]
const _: () = assert!(core::mem::size_of::<Writeback>() == 128);

impl Writeback {
    fn before_release(&self, ch: u8, seq: u32) -> bool {
        self.used && !self.lingering && self.ch == ch && Self::precedes(self.first_seq, seq)
    }
    fn precedes(write: u32, release: u32) -> bool {
        (write.wrapping_sub(release) as i32) < 0
    }
    pub(super) fn covered_by(&self, release: u32) -> bool {
        Self::precedes(self.seq, release)
    }
    /// A final payload covers every earlier write. An intermediate one
    /// covers this range once it reaches the range's own first release.
    pub(super) fn complete(&self, sem: &Semaphore, now: &[u32; 4], reached: bool) -> bool {
        (reached && self.covered_by(sem.seq))
            || (self.cover_len != 0
                && self.cover_va == sem.va
                && sem.passed(self.cover_seq, self.cover_want, self.cover_len, now))
    }
    pub(super) fn small(&self) -> bool {
        self.view.is_null()
            && self.bytes != 0
            && self.bytes <= 16
            && (self.va | u64::from(self.bytes)) & 3 == 0
    }
}

impl Writeback {
    pub(super) fn attach_snapshot(&mut self, data: *mut u8, bytes: u32, token: u64) {
        self.snapshot = data;
        self.view = data;
        self.charge = bytes;
        self.offset = 0;
        self.token = token;
    }

    fn trim_front(&mut self, end: u64) {
        // end is strictly inside this live fragment. Each adjustment
        // stays within the original snapshot, even after several holes.
        let skip = (end - self.va) as u32;
        self.va = end;
        self.bytes -= skip;
        if !self.view.is_null() {
            self.offset += skip;
            self.view = self.view.wrapping_add(skip as usize);
        }
    }

    fn snapshot_base(&self) -> *mut u8 {
        self.view.wrapping_sub(self.offset as usize)
    }
}

/// Exactly one fragment owns the allocation and its full budget charge.
/// Transfer that ownership before freeing or reusing its slot. Queue
/// teardown can still free each non-null snapshot once in any order.
pub(super) fn wb_retire(
    slots: &mut [Writeback; SLOTS],
    i: usize,
    free: impl FnOnce(&mut Writeback),
) {
    let base = slots[i].snapshot;
    slots[i].used = false;
    if !base.is_null() {
        let charge = slots[i].charge;
        if let Some(next) = slots
            .iter_mut()
            .find(|s| s.used && s.snapshot_base() == base)
        {
            next.snapshot = base;
            next.charge = charge;
        } else {
            free(&mut slots[i]);
        }
    }
    let s = &mut slots[i];
    s.snapshot = core::ptr::null_mut();
    s.view = core::ptr::null_mut();
    s.charge = 0;
    s.offset = 0;
    s.lingering = false;
    s.retry.pending = false;
    s.refreshed = 0;
}

/// After its copy to the host, a whole pin's snapshot equals GPU memory.
/// Park it, so that the next launch of the same mapping uploads only the
/// CPU changes. A new GPU writer of any parked byte drops it first
/// (wb_drop_parked). Other ranges, and pins that share bytes with
/// another pending write or an open release, retire.
pub(super) fn wb_park(
    slots: &mut [Writeback; SLOTS],
    sem: &[Semaphore],
    i: usize,
    free: impl FnOnce(&mut Writeback),
) {
    let s = &slots[i];
    let whole = !s.snapshot.is_null()
        && s.offset == 0
        && s.view == s.snapshot
        && s.charge == s.bytes
        && !s.lingering;
    let (va, bytes) = (s.va, u64::from(s.bytes));
    let shared = slots
        .iter()
        .enumerate()
        .any(|(j, w)| j != i && w.overlaps_range(va, bytes));
    if !whole || shared || release_overlaps(sem, va, bytes) {
        return wb_retire(slots, i, free);
    }
    let s = &mut slots[i];
    s.used = false;
    s.retry.pending = false;
    s.cover_len = 0;
}

/// Free parked snapshots that overlap va..va+bytes, except keep.
pub(super) fn wb_drop_parked(
    slots: &mut [Writeback; SLOTS],
    va: u64,
    bytes: u64,
    keep: Option<usize>,
    mut free: impl FnMut(&mut Writeback),
) {
    for (i, s) in slots.iter_mut().enumerate() {
        if s.parked()
            && keep != Some(i)
            && super::usb_dock_layout::dock_overlap(s.va, s.bytes.into(), va, bytes)
        {
            s.unpark(&mut free);
        }
    }
}

/// The parked pin of this mapping, if any.
pub(super) fn wb_find_parked(
    slots: &[Writeback; SLOTS],
    va: u64,
    bytes: u32,
    token: u64,
) -> Option<usize> {
    slots
        .iter()
        .position(|s| s.parked() && s.va == va && s.bytes == bytes && s.token == token)
}

/// The pump puts pushbuffer words on the GPU outside tracking, and a ring
/// can lie inside a pinned mapping. An image that keeps the old words
/// would read them back as GPU writes and put an older ring pass over
/// commands the CPU already wrote for a later submission. Returns the
/// image bytes that differed.
pub(super) fn wb_note_upload(slots: &[Writeback; SLOTS], va: u64, data: &[u8]) -> usize {
    let end = va.saturating_add(data.len() as u64);
    let mut behind = 0;
    for s in slots {
        let lo = va.max(s.va);
        let hi = end.min(s.va.saturating_add(u64::from(s.bytes)));
        if s.view.is_null() || lo >= hi {
            continue;
        }
        // SAFETY: a non-null view holds the agreed bytes of s.va..+bytes,
        // and only the queue lock holder reaches the slots.
        let image = unsafe {
            core::slice::from_raw_parts_mut(s.view.add((lo - s.va) as usize), (hi - lo) as usize)
        };
        let words = &data[(lo - va) as usize..(hi - va) as usize];
        behind += image.iter().zip(words).filter(|(a, b)| a != b).count();
        crate::le::idx::copy(image, words);
    }
    behind
}

/// UVM has already removed these pages. Reuse slots released by the
/// same unmap before splitting any interior ranges. Late watches only
/// sample a word-sized value, which is invalid once any byte disappears.
pub(super) fn wb_unmap(
    slots: &mut [Writeback; SLOTS],
    start: u64,
    end: u64,
    mut free: impl FnMut(&mut Writeback),
) -> Result<(), i32> {
    if end <= start {
        return Ok(());
    }
    wb_drop_parked(slots, start, end - start, None, &mut free);
    let mut splits = 0;
    for i in 0..SLOTS {
        let s = &slots[i];
        if !s.overlaps_range(start, end - start) {
            continue;
        }
        let limit = s.va.saturating_add(u64::from(s.bytes));
        if s.lingering || (start <= s.va && limit <= end) {
            wb_retire(slots, i, &mut free);
        } else if start > s.va && end < limit {
            splits += 1;
        }
    }
    if splits > slots.iter().filter(|s| s.available()).count() {
        return Err(-28);
    }
    for i in 0..SLOTS {
        if !slots[i].overlaps_range(start, end - start) {
            continue;
        }
        let va = slots[i].va;
        if va >= start {
            slots[i].trim_front(end);
            continue;
        }
        if slots[i].pending_end().is_some_and(|limit| limit > end) {
            let j = usize::try_from(wb_slot(slots, &mut free)).map_err(|_| -28)?;
            let s = &slots[i];
            // Retain release order and retry deadline. The suffix borrows
            // the same backing, never the allocation ownership.
            let mut right = Writeback {
                va,
                bytes: s.bytes,
                seq: s.seq,
                first_seq: s.first_seq,
                ch: s.ch,
                until: s.until,
                retry: s.retry,
                used: true,
                view: s.view,
                offset: s.offset,
                token: s.token,
                cover_len: s.cover_len,
                cover_seq: s.cover_seq,
                cover_va: s.cover_va,
                cover_want: s.cover_want,
                ..Default::default()
            };
            right.trim_front(end);
            slots[j] = right;
        }
        slots[i].bytes = (start - va) as u32;
    }
    Ok(())
}

/// Produce a stable list because each copy can retire a slot. A combined
/// read is optional and must fit the scratch buffer and a single mirror.
pub(super) fn wb_plan(
    slots: &[Writeback; SLOTS],
    ch: u8,
    seq: u32,
    retire: impl Fn(&Writeback) -> bool,
    capacity: u32,
    indices: &mut [u16; SLOTS],
) -> (usize, Option<(u64, u64)>) {
    let mut count = 0;
    let mut small = 0;
    let mut start = u64::MAX;
    let mut end = 0;
    for (i, slot) in slots.iter().enumerate() {
        if !slot.before_release(ch, seq) {
            continue;
        }
        indices[count] = i as u16;
        count += 1;
        if retire(slot) && slot.small() {
            start = start.min(slot.va);
            end = end.max(slot.va.saturating_add(u64::from(slot.bytes)));
            small += 1;
        }
    }
    let span =
        (small > 1 && end - start <= u64::from(capacity) && end & 3 == 0).then_some((start, end));
    (count, span)
}

/// Reuse a channel number only after its older completions have drained.
pub(super) fn slot_busy(wb: &[Writeback; SLOTS], sem: &[Semaphore; 2048], ch: u8) -> bool {
    wb.iter().any(|slot| slot.used && slot.ch == ch)
        || sem.iter().any(|slot| {
            slot.open_acquire() == Some(ch)
                || slot.open_release().is_some_and(|(owner, _)| owner == ch)
        })
}

/// Removing a release must not turn a guarded write into a timed copy.
/// A surviving release must cover even the last of several writes.
pub(super) fn loses_guard(
    wb: &[Writeback; SLOTS],
    sem: &[Semaphore; 2048],
    removed: impl Fn(usize, &Semaphore) -> bool,
) -> bool {
    if !sem
        .iter()
        .enumerate()
        .any(|(i, s)| s.open_release().is_some() && removed(i, s))
    {
        return false;
    }
    wb.iter().filter(|w| w.used && !w.lingering).any(|w| {
        let mut lost = false;
        for (i, s) in sem.iter().enumerate() {
            let Some((ch, seq)) = s.open_release() else {
                continue;
            };
            if w.before_release(ch, seq) {
                if removed(i, s) {
                    lost = true
                } else if w.covered_by(seq) {
                    return false;
                }
            }
        }
        lost
    })
}

/// Never stop scheduling a live range solely because it is too early to
/// copy it. A pending release still owns its data even after the timer.
pub(super) fn wb_poll(
    slot: &mut Writeback,
    sem: &[Semaphore; 2048],
    outstanding: bool,
    now: usize,
    ticks: usize,
    open: &mut bool,
) -> bool {
    if !slot.used || slot.lingering {
        return false;
    }
    if !progress_expired(outstanding, &mut slot.until, now, ticks)
        || sem
            .iter()
            .filter_map(Semaphore::open_release)
            .any(|(ch, seq)| slot.before_release(ch, seq))
    {
        *open = true;
        return false;
    }
    // A successful small copy enters late-write monitoring.
    *open |= slot.small();
    true
}

/// Four quiet releases move the first check from 1 to 64 ms. Any late
/// GPU change puts that address back on the fast schedule.
fn watch_delay(history: &mut [History; HISTORY], next: &mut u32, va: u64) -> u16 {
    let index = history.iter().position(|h| h.va == va).unwrap_or_else(|| {
        let i = *next as usize % HISTORY;
        *next = next.wrapping_add(1);
        history[i] = History {
            va,
            ..Default::default()
        };
        i
    });
    let h = &mut history[index];
    h.quiet = if h.late {
        0
    } else {
        h.quiet.saturating_add(1).min(QUIET)
    };
    h.late = false;
    if h.quiet == QUIET {
        64
    } else {
        1
    }
}

impl Writeback {
    fn schedule_watch(&mut self, now: usize, hz: u32) {
        // Linux rounds positive millisecond delays up to whole ticks.
        let ticks = (u64::from(self.step_ms) * u64::from(hz)).div_ceil(1000);
        self.next = now.wrapping_add(ticks as usize);
    }
}

/// Begin only after the first copy to host memory succeeded.
pub(super) fn wb_watch(
    slot: &mut Writeback,
    history: &mut [History; HISTORY],
    next: &mut u32,
    value: &[u32; 4],
    now: usize,
    hz: u32,
) {
    slot.last = *value;
    slot.retry.pending = false;
    slot.lingering = true;
    slot.until = now.wrapping_add((hz as usize).wrapping_mul(2));
    slot.step_ms = watch_delay(history, next, slot.va);
    slot.schedule_watch(now, hz);
}

/// Sample once at the end of the window, even if backoff would put
/// the next read beyond it. Failed samples retain their own deadline.
pub(super) fn wb_due(slot: &mut Writeback, now: usize, hz: u32) -> bool {
    let deadline = if slot.retry.pending {
        slot.retry.retry_due(now)
    } else {
        deadline_reached(now, slot.until)
    };
    if !deadline && !deadline_reached(now, slot.next) {
        return false;
    }
    slot.step_ms = slot.step_ms.saturating_mul(2).min(256);
    slot.schedule_watch(now, hz);
    true
}

/// A failed host store leaves the previous snapshot intact. A successful
/// read with no store also finishes a retry. Never publish stale values
/// after the mirror disappears.
pub(super) fn wb_finish(
    slot: &mut Writeback,
    written: Option<&[u32; 4]>,
    rc: i32,
    batch: &mut i32,
    sampled_at: usize,
    now: usize,
    ticks: usize,
) -> bool {
    if rc == -2 {
        slot.used = false;
        slot.retry.pending = false;
        return false;
    }
    if transfer_failed(&mut slot.retry, batch, rc, now, ticks) {
        return false;
    }
    // A read begun before the deadline can complete after it. Only a
    // sample started at or beyond the deadline closes the window.
    if deadline_reached(sampled_at, slot.until) {
        slot.used = false;
    }
    if let Some(value) = written {
        slot.last = *value;
        return true;
    }
    false
}

/// A CPU store after the last copy wins. Retire that watch before a
/// later store of the original value can make the CPU change invisible.
pub(super) fn wb_late(
    slot: &mut Writeback,
    history: &mut [History; HISTORY],
    gpu: &[u32; 4],
    host: &[u32; 4],
) -> bool {
    let same = |values: &[u32; 4]| same_words(slot.bytes, &slot.last, values);
    if !same(host) {
        slot.used = false;
        return false;
    }
    if same(gpu) {
        return false;
    }
    if let Some(h) = history.iter_mut().find(|h| h.va == slot.va) {
        h.late = true;
    }
    true
}

/// Byte offset and size relative to one bounded upload request.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Gap {
    pub(super) offset: u32,
    pub(super) bytes: u32,
}

impl Writeback {
    pub(super) fn overlaps_range(&self, va: u64, bytes: u64) -> bool {
        self.used && super::usb_dock_layout::dock_overlap(self.va, self.bytes.into(), va, bytes)
    }
    fn pending_end(&self) -> Option<u64> {
        (self.used && !self.lingering).then(|| self.va.saturating_add(u64::from(self.bytes)))
    }
}

pub(super) fn wb_covers(slots: &[Writeback; SLOTS], va: u64, bytes: u64) -> bool {
    slots
        .iter()
        .any(|slot| !slot.lingering && slot.overlaps_range(va, bytes))
}

/// Return the existing write, -1 for a new destination, or -EBUSY.
/// Check every overlap before uploading any bytes. Reassigning an open
/// write to another channel loses the first release's data dependency.
pub(super) fn wb_prepare(
    slots: &[Writeback; SLOTS],
    va: u64,
    bytes: u32,
    ch: u8,
    pinned: bool,
    token: u64,
) -> i32 {
    let mut found = -1;
    for (i, slot) in slots.iter().enumerate() {
        if !slot.overlaps_range(va, u64::from(bytes)) {
            continue;
        }
        if slot.retry.pending {
            return -16;
        }
        if slot.lingering {
            continue;
        }
        let exact = slot.va == va && slot.bytes == bytes;
        if slot.ch != ch || (pinned && (!exact || slot.view.is_null() || slot.token != token)) {
            return -16;
        }
        if exact {
            found = i as i32;
        }
    }
    found
}

/// A new GPU destination supersedes older late-write watches. They must
/// not publish any of its bytes before its own release. Commit only after
/// mapping, snapshot allocation and any required upload have succeeded.
pub(super) fn supersede_watches(slots: &mut [Writeback; SLOTS], va: u64, bytes: u32) {
    for s in slots.iter_mut() {
        if s.lingering && s.overlaps_range(va, u64::from(bytes)) {
            s.used = false;
        }
    }
}

pub(super) fn wb_register(
    slots: &mut [Writeback; SLOTS],
    index: u32,
    va: u64,
    bytes: u32,
    ch: u8,
    seq: &mut u32,
    until: usize,
) {
    supersede_watches(slots, va, bytes);
    let slot = &mut slots[index as usize];
    *seq = seq.wrapping_add(1);
    if !slot.used || slot.lingering {
        slot.first_seq = *seq;
        slot.retry.pending = false;
    }
    slot.va = va;
    slot.bytes = bytes;
    slot.used = true;
    slot.lingering = false;
    slot.ch = ch;
    slot.seq = *seq;
    slot.until = until;
    // No earlier release covers this write. The next one on ch will.
    slot.cover_len = 0;
    // Only a pin has a refresh stamp (track_piece).
    if slot.view.is_null() {
        slot.refreshed = 0;
    }
}

/// Record the release just armed on ch as the cover of every pending
/// range of that channel registered since its previous release.
pub(super) fn wb_cover(
    slots: &mut [Writeback; SLOTS],
    ch: u8,
    sem: &Semaphore,
    want: u64,
    width: u8,
) {
    if !matches!(width, 4 | 8) {
        return;
    }
    for s in slots.iter_mut() {
        if s.used && !s.lingering && s.ch == ch && s.cover_len == 0 {
            s.cover_len = width;
            s.cover_seq = sem.seq;
            s.cover_va = sem.va;
            s.cover_want = want;
        }
    }
}

pub(super) fn release_overlaps(sem: &[Semaphore], va: u64, bytes: u64) -> bool {
    sem.iter()
        .any(|s| s.open_release().is_some() && s.overlaps(va, bytes))
}

/// Skip pending GPU destinations even on a read-only dependency. Coalesce
/// overlapping writes in either registration order. Each pass advances
/// past at least one slot or reaches the end. Reject before the first
/// upload if BAR word rounding could overwrite a pending byte.
pub(super) fn wb_gaps(
    sem: &[Semaphore],
    slots: &[Writeback; SLOTS],
    base: u64,
    bytes: u32,
    gaps: &mut [Gap; SLOTS + 1],
) -> i32 {
    let Some(end) = base.checked_add(u64::from(bytes)) else {
        return -1;
    };
    let mut cursor = base;
    let mut count = 0;
    while cursor < end {
        let mut stop = end;
        let mut skip = cursor;
        // A parked pin refreshes its own CPU changes (refresh_pins).
        let data = slots.iter().filter_map(|s| {
            let parked = s.parked().then(|| s.va.saturating_add(u64::from(s.bytes)));
            Some((s.va, s.pending_end().or(parked)?))
        });
        let releases = sem.iter().filter_map(|s| {
            s.open_release()?;
            Some((s.va, s.va.saturating_add(s.bytes.into())))
        });
        for (start, limit) in data.chain(releases) {
            if limit <= cursor {
                continue;
            }
            if start <= cursor {
                skip = skip.max(limit);
            } else {
                stop = stop.min(start);
            }
        }
        if skip > cursor {
            cursor = skip;
            continue;
        }
        if (cursor | stop) & 3 != 0 {
            let Some(rounded) = stop.checked_add(3) else {
                return -1;
            };
            let start = cursor & !3;
            let span = (rounded & !3) - start;
            if wb_covers(slots, start, span) || release_overlaps(sem, start, span) {
                return -1;
            }
        }
        let Some(gap) = gaps.get_mut(count) else {
            return -1;
        };
        *gap = Gap {
            offset: (cursor - base) as u32,
            bytes: (stop - cursor) as u32,
        };
        count += 1;
        cursor = stop;
    }
    count as i32
}

impl Writeback {
    fn replaceable_watch(&self) -> bool {
        self.lingering && !self.retry.pending
    }
    pub(super) fn available(&self) -> bool {
        !self.used || self.replaceable_watch()
    }
    /// A retired pin that keeps its snapshot as the GPU image (wb_park).
    pub(super) fn parked(&self) -> bool {
        !self.used && !self.snapshot.is_null()
    }
    fn unpark(&mut self, free: impl FnOnce(&mut Writeback)) {
        free(self);
        self.snapshot = core::ptr::null_mut();
        self.view = core::ptr::null_mut();
        self.charge = 0;
        self.offset = 0;
        self.refreshed = 0;
    }
}

/// Prefer empty slots, then replaceable watches, then a parked pin,
/// whose snapshot is freed.
pub(super) fn wb_slot(slots: &mut [Writeback; SLOTS], free: impl FnOnce(&mut Writeback)) -> i32 {
    let i = slots
        .iter()
        .position(|s| !s.used && !s.parked())
        .or_else(|| slots.iter().position(Writeback::replaceable_watch))
        .or_else(|| slots.iter().position(Writeback::parked));
    let Some(i) = i else {
        return -1;
    };
    if slots[i].parked() {
        slots[i].unpark(free);
    }
    i as i32
}

/// Free parked snapshots until bytes fit the budget.
pub(super) fn wb_budget_parked(
    slots: &mut [Writeback; SLOTS],
    bytes: u32,
    max: u32,
    mut free: impl FnMut(&mut Writeback),
) -> bool {
    for i in 0..SLOTS {
        if wb_budget(slots, bytes, max) {
            return true;
        }
        if slots[i].parked() {
            slots[i].unpark(&mut free);
        }
    }
    wb_budget(slots, bytes, max)
}

pub(super) fn wb_budget(slots: &[Writeback; SLOTS], bytes: u32, max: u32) -> bool {
    let mut available = max;
    for s in slots.iter().filter(|s| !s.snapshot.is_null()) {
        let Some(left) = available.checked_sub(s.charge) else {
            return false;
        };
        available = left;
    }
    bytes <= available
}

#[cfg(test)]
mod tests {
    use super::super::usb_dock_semaphore::arm_slot;
    use super::*;
    fn fence(va: u64, seq: u32) -> Writeback {
        Writeback {
            used: true,
            bytes: 4,
            ch: 1,
            va,
            seq,
            first_seq: seq,
            ..Default::default()
        }
    }
    #[test]
    fn split_snapshot_retains_original_charge_and_exact_views_in_any_retirement_order() {
        let start = 0x7f71600000;
        const PAGE: u64 = 4096;
        for order in [
            [0, 1, 2],
            [1, 2, 0],
            [2, 0, 1],
            [0, 2, 1],
            [1, 0, 2],
            [2, 1, 0],
        ] {
            let mut slots = core::array::from_fn(|_| Writeback::default());
            let mut buf = vec![0u8; 7 * PAGE as usize];
            let base = buf.as_mut_ptr();
            wb_register(&mut slots, 0, start, buf.len() as u32, 8, &mut 10, 55);
            slots[0].attach_snapshot(base, buf.len() as u32, 17);
            slots[0].retry.elapsed(20, 33);
            for (lo, hi) in [(0, 1), (2, 3), (4, 5), (6, 7)] {
                wb_unmap(
                    &mut slots,
                    start + lo * PAGE,
                    start + hi * PAGE,
                    |_| panic!(),
                )
                .unwrap();
            }
            let mut gaps = [Gap::default(); SLOTS + 1];
            assert_eq!(wb_gaps(&[], &slots, start, buf.len() as u32, &mut gaps), 4);
            for (j, g) in gaps.iter().take(4).enumerate() {
                assert_eq!((g.offset, g.bytes), (8192 * j as u32, 4096));
            }
            let mut freed = Vec::new();
            for (step, i) in order.into_iter().enumerate() {
                let s = &slots[i];
                let off = (2 * i + 1) * PAGE as usize;
                assert_eq!((s.va, s.bytes, s.token), (start + off as u64, 4096, 17));
                assert_eq!((s.ch, s.seq, s.until), (8, 11, 55));
                assert!(s.retry.pending && !s.retry.retry_due(52) && s.retry.retry_due(53));
                assert_eq!(s.view, base.wrapping_add(off));
                assert_eq!(wb_prepare(&slots, s.va, 4096, 8, true, 17), -16);
                assert_eq!(slots.iter().filter(|s| !s.snapshot.is_null()).count(), 1);
                assert!(!wb_budget(&slots, 1, buf.len() as u32));
                wb_retire(&mut slots, i, |s| freed.push(s.snapshot));
                assert_eq!(freed.len(), usize::from(step == 2));
            }
            assert_eq!(freed, [base]);
            assert!(wb_budget(&slots, buf.len() as u32, buf.len() as u32));
        }
    }

    #[test]
    fn unmap_write_uses_slots_freed_in_the_same_pass() {
        let mut slots = core::array::from_fn(|i| fence(0x200000 + 4 * i as u64, 11));
        let base = 0x10000;
        slots[0].va = base;
        slots[0].bytes = 3 * 4096;
        slots[255].va = base + 4096;
        wb_unmap(&mut slots, base + 4096, base + 8192, |_| panic!()).unwrap();
        assert_eq!((slots[0].va, slots[0].bytes), (base, 4096));
        assert_eq!((slots[255].va, slots[255].bytes), (base + 8192, 4096));
        assert_eq!(wb_prepare(&slots, base + 4096, 4096, 12, false, 0), -1);
        assert_eq!(wb_prepare(&slots, base + 8192, 4, 12, false, 0), -16);
    }

    #[test]
    fn release_plan_excludes_other_channels_late_and_future_writes() {
        let mut table = core::array::from_fn(|_| Writeback::default());
        table[0] = fence(4096, u32::MAX);
        table[1] = fence(4100, 0);
        table[2] = fence(4104, 1);
        table[3] = fence(4108, 2);
        table[4] = fence(4112, 0);
        table[4].lingering = true;
        table[5] = fence(4116, 0);
        table[5].ch = 2;
        table[255] = fence(4120, 0);
        table[255].bytes = 64;
        let mut out = [0; SLOTS];
        for (drop, capacity, span) in [
            (true, 8, (4096, 4104)),
            (false, 8, (0, 0)),
            (true, 7, (0, 0)),
        ] {
            assert_eq!(
                wb_plan(
                    &table,
                    1,
                    1,
                    |w| drop && w.covered_by(1),
                    capacity,
                    &mut out
                ),
                (3, (span.1 != 0).then_some(span))
            );
            assert_eq!(out[..3], [0, 1, 255]);
        }
    }

    #[test]
    fn pending_orphan_keeps_worker_scheduled_until_safe() {
        let mut sem = Box::new(core::array::from_fn(|_| Semaphore::default()));
        let mut slot = fence(4096, u32::MAX);
        slot.until = 10;
        let mut open = false;
        assert!(!wb_poll(&mut slot, &sem, false, 9, 5, &mut open));
        assert!(open);
        let mut seq = u32::MAX;
        arm_slot(&mut sem[2047], true, false, 1, 7, 4, 0, &mut seq, 10);
        open = false;
        assert!(!wb_poll(&mut slot, &sem, false, 11, 5, &mut open));
        assert!(open);
        sem[2047] = Semaphore::default();
        open = false;
        assert!(wb_poll(&mut slot, &sem, false, 11, 5, &mut open));
        assert!(open);
        slot.bytes = 64;
        open = false;
        assert!(wb_poll(&mut slot, &sem, false, 11, 5, &mut open));
        assert!(!open);
        assert!(!wb_poll(&mut slot, &sem, true, 12, 5, &mut open));
        assert!(open);
        assert_eq!(slot.until, 17);
    }

    #[test]
    fn host_store_ends_watch_before_late_gpu_change() {
        let mut slot = fence(4096, 1);
        let mut history = [History::default(); HISTORY];
        let gpu = [0; 4];
        assert!(!wb_late(&mut slot, &mut history, &gpu, &[7, 0, 0, 0]));
        assert!(!slot.used);
    }

    #[test]
    fn quiet_fences_speed_up_after_a_late_change() {
        let mut history = [History::default(); HISTORY];
        let mut next = 0;
        let mut slot = fence(4096, 1);
        for expected in [1, 1, 1, 64, 64] {
            assert_eq!(watch_delay(&mut history, &mut next, 4096), expected);
        }
        assert!(!wb_late(&mut slot, &mut history, &[0, 1, 0, 0], &[0; 4]));
        assert!(slot.used);
        assert!(wb_late(&mut slot, &mut history, &[1, 0, 0, 0], &[0; 4]));
        assert_eq!(watch_delay(&mut history, &mut next, 4096), 1);
        assert_eq!(next, 1);
    }

    #[test]
    fn read_dependencies_preserve_pending_gpu_bytes() {
        let mut slots = core::array::from_fn(|_| Writeback::default());
        let mut out = [Gap::default(); SLOTS + 1];
        slots[0] = fence(4104, 0);
        slots[0].bytes = 8;
        slots[1] = fence(4100, 1);
        slots[1].bytes = 8;
        slots[2] = fence(4116, 2);
        slots[3] = fence(4112, 3);
        slots[3].lingering = true;
        for _ in 0..2 {
            assert_eq!(wb_gaps(&[], &slots, 4096, 28, &mut out), 3);
            assert_eq!(
                out[..3],
                [
                    Gap {
                        offset: 0,
                        bytes: 4
                    },
                    Gap {
                        offset: 16,
                        bytes: 4
                    },
                    Gap {
                        offset: 24,
                        bytes: 4
                    }
                ]
            );
            assert_eq!(wb_gaps(&[], &slots, 4100, 12, &mut out), 0);
            slots.swap(0, 1);
        }
        slots[0].va = 4101;
        assert_eq!(wb_gaps(&[], &slots, 4096, 28, &mut out), -1);
        assert_eq!(wb_gaps(&[], &slots, u64::MAX - 1, 4, &mut out), -1);
    }

    #[test]
    fn full_table_has_room_for_both_endpoint_gaps() {
        let mut slots = core::array::from_fn(|i| fence(4100 + 8 * i as u64, 0));
        let mut out = [Gap::default(); SLOTS + 1];
        assert_eq!(wb_gaps(&[], &slots, 4096, 2052, &mut out), 257);
        for (i, gap) in out.iter().enumerate() {
            assert_eq!(
                *gap,
                Gap {
                    offset: 8 * i as u32,
                    bytes: 4
                }
            );
        }
        let none = |_: &mut Writeback| panic!("no parked pin");
        assert_eq!(wb_slot(&mut slots, none), -1);
        slots[9].lingering = true;
        assert_eq!(wb_slot(&mut slots, none), 9);
        slots[9].retry.pending = true;
        assert_eq!(wb_slot(&mut slots, none), -1);
        slots[5].used = false;
        assert_eq!(wb_slot(&mut slots, none), 5);
        slots[8].attach_snapshot(core::ptr::dangling_mut(), 4, 1);
        assert!(wb_budget(&slots, 4, 8));
        assert!(!wb_budget(&slots, 5, 8));
    }
    #[test]
    fn interior_destination_reopens_after_copy_completion() {
        // Recorded copy and later inline store. Also exercise the same
        // addresses with the first write deliberately still pending.
        let mut slots = core::array::from_fn(|_| Writeback::default());
        wb_register(&mut slots, 0, 0x201420000, 0x8000, 8, &mut 0, 50);
        let prepare = |table: &[Writeback; SLOTS]| wb_prepare(table, 0x201425a24, 4, 1, false, 0);
        assert_eq!(prepare(&slots), -16);
        slots[0].used = false;
        assert_eq!(prepare(&slots), -1);
        assert_eq!(wb_slot(&mut slots, |_| panic!("no parked pin")), 0);
    }

    #[test]
    fn parked_pin_keeps_its_image_until_reuse_overlap_or_need() {
        let mut image = [0u8; 8];
        let base = image.as_mut_ptr();
        let mut slots = core::array::from_fn(|_| Writeback::default());
        let pin = |slots: &mut [Writeback; SLOTS], i: u32| {
            wb_register(slots, i, 0x1000, 8, 1, &mut 0, 50);
            slots[i as usize].attach_snapshot(base, 8, 7);
        };
        let mut freed = 0;
        pin(&mut slots, 0);
        wb_park(&mut slots, &[], 0, |_| panic!("whole pin parks"));
        assert!(slots[0].parked() && slots[0].available());
        assert_eq!(wb_find_parked(&slots, 0x1000, 8, 7), Some(0));
        assert_eq!(wb_find_parked(&slots, 0x1000, 8, 8), None);
        // Teardown and unmap still see the allocation. Conflict checks
        // and pending work do not.
        assert!(!slots[0].overlaps_range(0x1000, 8));
        assert!(!wb_budget(&slots, 1, 8));
        // New empty slots come first; the parked pin is taken last.
        assert_eq!(wb_slot(&mut slots, |_| panic!("free slot first")), 1);
        for s in &mut slots[1..] {
            s.used = true;
        }
        assert_eq!(wb_slot(&mut slots, |s| freed += s.charge), 0);
        assert_eq!((freed, slots[0].parked()), (8, false));

        // Another writer drops it, the same pin keeps it.
        for s in &mut slots[1..] {
            s.used = false;
        }
        pin(&mut slots, 0);
        wb_park(&mut slots, &[], 0, |_| panic!("whole pin parks"));
        wb_drop_parked(&mut slots, 0x1004, 4, Some(0), |_| panic!("kept"));
        assert!(slots[0].parked());
        wb_drop_parked(&mut slots, 0x1004, 4, None, |s| freed += s.charge);
        assert_eq!((freed, slots[0].parked()), (16, false));

        // Budget pressure and unmap free it too.
        pin(&mut slots, 0);
        wb_park(&mut slots, &[], 0, |_| panic!("whole pin parks"));
        assert!(wb_budget_parked(&mut slots, 1, 8, |s| freed += s.charge));
        assert_eq!(freed, 24);
        pin(&mut slots, 0);
        wb_park(&mut slots, &[], 0, |_| panic!("whole pin parks"));
        wb_unmap(&mut slots, 0x1000, 0x2000, |s| freed += s.charge).unwrap();
        assert_eq!((freed, slots[0].parked()), (32, false));

        // A trimmed fragment cannot stand for the whole mapping.
        pin(&mut slots, 0);
        slots[0].trim_front(0x1004);
        wb_park(&mut slots, &[], 0, |s| freed += s.charge);
        assert_eq!((freed, slots[0].parked()), (40, false));

        // Another pending write in the pin keeps it from parking.
        pin(&mut slots, 0);
        wb_register(&mut slots, 1, 0x1004, 4, 2, &mut 0, 50);
        wb_park(&mut slots, &[], 0, |s| freed += s.charge);
        assert_eq!((freed, slots[0].parked()), (48, false));
    }

    #[test]
    fn pushbuffer_uploads_keep_pin_images_current() {
        // [O] A recorded model load: the ring at 0x201835xxx lies inside the
        // pinned argument mapping 0x201600000 +4 MiB.
        let mut image = [1u8; 8];
        let mut slots = core::array::from_fn(|_| Writeback::default());
        wb_register(&mut slots, 0, 0x1000, 8, 1, &mut 0, 50);
        slots[0].attach_snapshot(image.as_mut_ptr(), 8, 7);
        wb_park(&mut slots, &[], 0, |_| panic!("whole pin parks"));
        // A write range without an image overlaps too.
        wb_register(&mut slots, 1, 0x1000, 8, 1, &mut 0, 50);
        // The pump puts ring pass 2 on the GPU. Only the overlap changes.
        let mut gpu = [1u8; 8];
        let pass2 = [2u8; 8];
        crate::le::idx::copy(&mut gpu[4..], &pass2);
        assert_eq!(wb_note_upload(&slots, 0x1004, &pass2), 4);
        assert_eq!(image, [1, 1, 1, 1, 2, 2, 2, 2]);
        // The CPU writes pass 3 ahead of the pump, then the pin's copy
        // to the host runs. Pass 2 is no GPU write, so pass 3 stays.
        let mut host = [1, 1, 1, 1, 3, 3, 3, 3];
        let merge = |host: &mut [u8; 8], image: &mut [u8; 8]| unsafe {
            super::super::usb_dock_mirror::nv_rs_usb_dock_merge(
                host.as_mut_ptr(),
                image.as_mut_ptr(),
                gpu.as_ptr(),
                8,
            )
        };
        assert_eq!(merge(&mut host, &mut image), 0);
        assert_eq!(host, [1, 1, 1, 1, 3, 3, 3, 3]);
        // Without the note the image keeps pass 1, and the copy puts
        // pass 2 over all four CPU stores.
        let mut stale = [1u8; 8];
        assert_eq!(merge(&mut host, &mut stale), 4);
        assert_eq!(host, [1, 1, 1, 1, 2, 2, 2, 2]);
    }

    #[test]
    fn overlapping_writers_keep_the_first_channel_and_release() {
        let mut slots = core::array::from_fn(|_| Writeback::default());
        let va = 0x201420000;
        let mut seq = u32::MAX;
        wb_register(&mut slots, 9, va, 0x8000, 8, &mut seq, 40);
        for (start, bytes) in [(va, 0x8000), (va - 4, 8), (va + 0x7ffc, 8), (va + 4, 4)] {
            assert_eq!(wb_prepare(&slots, start, bytes, 12, false, 0), -16);
        }
        assert_eq!(wb_prepare(&slots, va + 0x8000, 4, 12, false, 0), -1);
        assert_eq!(wb_prepare(&slots, va, 0x8000, 8, false, 0), 9);
        assert!(slots[9].before_release(8, 1));
        assert_eq!((seq, slots[9].until), (0, 40));
        slots[9].attach_snapshot(core::ptr::dangling_mut(), 0x8000, 17);
        assert_eq!(wb_prepare(&slots, va, 0x8000, 8, true, 16), -16);
        assert_eq!(wb_prepare(&slots, va, 0x8000, 8, true, 17), 9);
        slots[255] = fence(va + 4, 1);
        slots[255].ch = 8;
        assert_eq!(wb_prepare(&slots, va, 0x8000, 8, true, 17), -16);
    }

    #[test]
    fn replacing_late_watches_respects_retry_and_boundaries() {
        let va = 0x2001ec000;
        let mut slots = core::array::from_fn(|_| Writeback::default());
        for (i, slot) in slots[..4].iter_mut().enumerate() {
            *slot = fence(va + 4 * i as u64, 1);
            slot.lingering = true;
        }
        slots[2].retry.pending = true;
        assert_eq!(wb_prepare(&slots, va + 4, 8, 8, false, 0), -16);
        slots[2].retry.pending = false;
        assert_eq!(wb_prepare(&slots, va + 4, 8, 8, false, 0), -1);
        assert!(slots[..4].iter().all(|s| s.used));
        wb_register(&mut slots, 4, va + 4, 8, 8, &mut 1, 50);
        assert!(slots[0].used && slots[3].used && slots[4].used);
        assert!(!slots[1].used && !slots[2].used);
    }
    #[test]
    fn final_watch_reads_the_tail_across_tick_wrap() {
        for hz in [100, 250, 300, 1000] {
            let mut slot = fence(0x201425a24, 1);
            let mut history = [History::default(); HISTORY];
            let mut batch = 0;
            let start = usize::MAX - 60;
            wb_watch(&mut slot, &mut history, &mut 0, &[5, 0, 0, 0], start, hz);
            assert_eq!(slot.next, start.wrapping_add(1));
            let end = start.wrapping_add(2 * hz as usize);
            assert_eq!(slot.until, end);
            let mut now = start;
            while now != end {
                if wb_due(&mut slot, now, hz) {
                    assert!(!wb_finish(&mut slot, None, 0, &mut batch, now, now, 5000));
                }
                now = now.wrapping_add(1);
            }
            assert!(slot.used);
            assert_eq!(slot.step_ms, 256);
            // Simulate an in-flight sample finishing one tick late.
            assert!(!wb_finish(
                &mut slot,
                None,
                0,
                &mut batch,
                end.wrapping_sub(1),
                end,
                5000
            ));
            assert!(slot.used);
            assert!(wb_due(&mut slot, end, hz));
            let gpu = [6, 0, 0, 0];
            assert!(wb_late(&mut slot, &mut history, &gpu, &[5, 0, 0, 0]));
            assert!(wb_finish(
                &mut slot,
                Some(&gpu),
                0,
                &mut batch,
                end,
                end,
                5000
            ));
            assert_eq!((slot.last, slot.used, batch), (gpu, false, 0));
        }
    }

    #[test]
    fn late_store_retry_cannot_skip_its_deadline() {
        let mut slot = fence(0x201425a24, 1);
        let mut history = [History::default(); HISTORY];
        let mut batch = 0;
        let old = [5, 0, 0, 0];
        let gpu = [6, 0, 0, 0];
        wb_watch(&mut slot, &mut history, &mut 0, &old, 0, 1000);
        slot.step_ms = 256;
        assert!(wb_due(&mut slot, 2001, 1000));
        assert!(wb_late(&mut slot, &mut history, &gpu, &old));
        assert!(!wb_finish(
            &mut slot,
            Some(&gpu),
            -5,
            &mut batch,
            2001,
            2001,
            5000
        ));
        assert!(slot.used && slot.retry.pending);
        assert_eq!(slot.last, old);
        assert!(!wb_due(&mut slot, 2002, 1000));
        assert!(wb_due(&mut slot, 6999, 1000));
        assert!(!wb_finish(
            &mut slot, None, -5, &mut batch, 6999, 6999, 5000
        ));
        assert_eq!(batch, 0);
        assert!(wb_due(&mut slot, 7001, 1000));
        assert!(!wb_finish(
            &mut slot, None, -5, &mut batch, 7001, 7001, 5000
        ));
        assert_eq!(batch, -5);
    }

    #[test]
    fn watch_retry_respects_host_stores_and_lost_mirrors() {
        for rc in [0, -2] {
            let mut slot = fence(0x201425a24, 1);
            let mut history = [History::default(); HISTORY];
            let mut batch = 0;
            wb_watch(&mut slot, &mut history, &mut 0, &[5, 0, 0, 0], 0, 250);
            assert!(!wb_finish(&mut slot, None, -5, &mut batch, 1, 1, 1250));
            assert!(slot.retry.pending);
            if rc == 0 {
                assert!(!wb_late(
                    &mut slot,
                    &mut history,
                    &[6, 0, 0, 0],
                    &[7, 0, 0, 0]
                ));
            }
            assert!(!wb_finish(&mut slot, None, rc, &mut batch, 2, 2, 1250));
            assert!(!slot.used && !slot.retry.pending);
            assert_eq!((slot.last[0], batch), (5, 0));
        }
    }
}
