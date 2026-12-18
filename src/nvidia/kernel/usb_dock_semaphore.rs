//! USB mirror semaphore state. The queue lock serializes slot reuse, reads
//! and writes. The adapter supplies the kernel clock and performs transfers.

use super::usb_dock_recovery::{progress_expired, transfer_failed, Retry};

#[derive(Default)]
#[repr(C)]
pub struct Semaphore {
    pub(super) va: u64,
    want: u64,
    acq_want: u64,
    pub(super) bytes: u32,
    pub(super) seq: u32,
    op: u32,
    pub(super) last: [u32; 4],
    owner: u16,
    peers: u16,
    retry: Retry,
    acq_retry: Retry,
    until: usize,
    acq_until: usize,
    pub(super) ch: u8,
    pub(super) acq_ch: u8,
    want_len: u8,
    acq_len: u8,
    pub(super) used: bool,
    pub(super) release: bool,
    acquire: bool,
    acq_reported: bool,
    sample_depth: u8,
    // Every payload armed since base was larger than the one before,
    // counted from base in the payload width. run_seq is the first arm.
    ordered: bool,
    run_seq: u32,
    base: u64,
}

// Check both sides of the ABI. Retry uses unsigned long for Linux jiffies.
#[cfg(target_pointer_width = "64")]
const _: () = assert!(core::mem::size_of::<Semaphore>() == 128);

pub(super) fn sem_slot(slots: &mut [Semaphore], va: u64, create: bool) -> i32 {
    let mut idle = None;
    for (i, slot) in slots.iter().enumerate() {
        if slot.used && slot.owner == 0 && slot.va == va {
            return i as i32;
        }
        if idle.is_none() && slot.is_idle() {
            idle = Some(i);
        }
    }
    let Some(i) = idle.filter(|_| create) else {
        return -1;
    };
    slots[i] = Semaphore {
        va,
        ..Default::default()
    };
    i as i32
}

// An address has one mirror snapshot and release. A second consumer uses
// the acquire fields of an idle slot. owner is the primary index plus one,
// so a zeroed slot is independent. The two u16 fields fit the old padding.
impl Semaphore {
    pub(super) fn peer_waits_at(slots: &[Self], channel: u8, va: u64) -> bool {
        slots.iter().enumerate().any(|(i, s)| {
            s.open_acquire().is_some_and(|ch| ch != channel) && slots[s.primary_index(i)].va == va
        })
    }

    pub(super) fn release_conflict(&self, channel: u8) -> bool {
        self.open_release().is_some_and(|(ch, _)| ch != channel)
    }
    pub(super) fn active_record(&self) -> bool {
        self.owner == 0 && !self.is_idle()
    }
    pub(super) fn overlaps(&self, va: u64, bytes: u64) -> bool {
        super::usb_dock_layout::dock_overlap(self.va, self.bytes.into(), va, bytes)
    }
    fn is_idle(&self) -> bool {
        !self.used || (!self.release && !self.acquire && self.peers == 0)
    }
    fn primary_index(&self, index: usize) -> usize {
        self.owner.checked_sub(1).map_or(index, usize::from)
    }
}

pub(super) fn existing_waiter(slots: &[Semaphore], root: usize, channel: u8) -> Option<usize> {
    let primary = &slots[root];
    if primary.open_acquire() == Some(channel) {
        return Some(root);
    }
    if primary.peers == 0 {
        return None;
    }
    slots
        .iter()
        .position(|s| s.owner == (root + 1) as u16 && s.open_acquire() == Some(channel))
}

fn wait_slot(slots: &[Semaphore; SEMAPHORES], root: usize, channel: u8) -> Option<usize> {
    existing_waiter(slots, root, channel).or_else(|| {
        if !slots[root].acquire {
            return Some(root);
        }
        slots.iter().position(Semaphore::is_idle)
    })
}

fn release_wait(slots: &mut [Semaphore; SEMAPHORES], i: usize) {
    let root = slots[i].primary_index(i);
    slots[i].acquire = false;
    slots[i].acq_retry.pending = false;
    if root != i {
        slots[root].peers -= 1;
        slots[i].owner = 0;
        slots[i].used = false;
    }
}

fn discard_address(slots: &mut [Semaphore; SEMAPHORES], root: usize) {
    if slots[root].peers != 0 {
        let tag = (root + 1) as u16;
        for slot in slots.iter_mut().filter(|s| s.owner == tag) {
            slot.used = false;
            slot.acquire = false;
            slot.owner = 0;
        }
    }
    let primary = &mut slots[root];
    primary.used = false;
    primary.acquire = false;
    primary.release = false;
    primary.peers = 0;
}

pub(super) fn sem_forget(slots: &mut [Semaphore; SEMAPHORES], start: u64, end: u64) {
    for i in 0..slots.len() {
        let s = &slots[i];
        if s.used && s.owner == 0 && s.overlaps(start, end.saturating_sub(start)) {
            discard_address(slots, i);
        }
    }
}

// The queue lock keeps this choice valid across the initial sample.
// A failed sample must not consume a peer slot or change the waiter count.
pub(super) struct BindingPlan {
    root: usize,
    waiter: usize,
    channel: u8,
    release: bool,
    acquire: bool,
}

impl BindingPlan {
    pub(super) fn check(
        slots: &[Semaphore; SEMAPHORES],
        root: usize,
        release: bool,
        acquire: bool,
        channel: u8,
    ) -> Result<Self, i32> {
        if root >= slots.len() || slots[root].owner != 0 {
            return Err(-22);
        }
        if release && slots[root].release_conflict(channel) {
            return Err(-16);
        }
        let waiter = if acquire {
            wait_slot(slots, root, channel).ok_or(-28)?
        } else {
            root
        };
        Ok(Self {
            root,
            waiter,
            channel,
            release,
            acquire,
        })
    }

    pub(super) fn commit(
        self,
        slots: &mut [Semaphore; SEMAPHORES],
        want: u64,
        width: u8,
        op: u32,
        seq: &mut u32,
        until: usize,
    ) {
        let Self {
            root,
            waiter,
            channel,
            release,
            acquire,
        } = self;
        arm_slot(
            &mut slots[root],
            release,
            acquire && waiter == root,
            channel,
            want,
            width,
            op,
            seq,
            until,
        );
        if waiter != root {
            if slots[waiter].owner == 0 {
                slots[waiter] = Semaphore {
                    owner: (root + 1) as u16,
                    ..Default::default()
                };
                slots[root].peers += 1;
            }
            arm_slot(
                &mut slots[waiter],
                false,
                true,
                channel,
                want,
                width,
                op,
                seq,
                until,
            );
        }
    }
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(super) fn sem_bind(
    slots: &mut [Semaphore; SEMAPHORES],
    index: u32,
    release: bool,
    acquire: bool,
    channel: u8,
    want: u64,
    width: u8,
    op: u32,
    seq: &mut u32,
    until: usize,
) -> i32 {
    match BindingPlan::check(slots, index as usize, release, acquire, channel) {
        Ok(plan) => {
            plan.commit(slots, want, width, op, seq, until);
            0
        }
        Err(rc) => rc,
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn arm_slot(
    slot: &mut Semaphore,
    release: bool,
    acquire: bool,
    channel: u8,
    want: u64,
    width: u8,
    op: u32,
    seq: &mut u32,
    until: usize,
) {
    slot.used = true;
    if release {
        // A single slot can be armed more than once before publication.
        // Never mistake an earlier identical payload for the final copy.
        slot.sample_depth = if !slot.release {
            1
        } else if slot.sample_depth == 1
            && slot.ch == channel
            && slot.seq == *seq
            && slot.want_len == width
            && slot.want != want
        {
            2
        } else {
            0
        };
        *seq = seq.wrapping_add(1);
        // Counted from base, each payload must grow and the run must stay
        // within half the payload range, so a smaller value never passes
        // for a wrapped larger one.
        let half = if width == 8 { 1 << 63 } else { 1 << 31 };
        if !slot.release {
            // A new run starts at the value host and GPU last agreed on.
            slot.base = read_payload(&slot.last, width == 8);
            slot.run_seq = *seq;
            let step = payload_distance(slot.base, want, width);
            slot.ordered = matches!(width, 4 | 8) && step != 0 && step < half;
        } else {
            let step = |value| payload_distance(slot.base, value, width);
            slot.ordered &=
                slot.want_len == width && step(want) > step(slot.want) && step(want) < half;
        }
        slot.release = true;
        slot.want = want;
        slot.want_len = width;
        slot.seq = *seq;
        slot.ch = channel;
        slot.until = until;
    }
    if acquire {
        slot.acquire = true;
        slot.acq_reported = false;
        slot.acq_want = want;
        slot.acq_len = width;
        slot.op = op;
        slot.acq_ch = channel;
        slot.acq_until = until;
    }
}

#[repr(u32)]
#[derive(Debug, PartialEq)]
pub enum Sync {
    Hold,
    ReadGpu,
    Matched,
    ToHost,
    ToGpu,
}

impl Semaphore {
    pub(super) fn open_acquire(&self) -> Option<u8> {
        (self.used && self.acquire).then_some(self.acq_ch)
    }

    pub(super) fn open_release(&self) -> Option<(u8, u32)> {
        (self.used && self.release).then_some((self.ch, self.seq))
    }
}

pub(super) const SEMAPHORES: usize = 2048;

// A single observation is valid only between the last kick of this
// queue pass and the first release check under the same pump and RM locks.
#[repr(C)]
#[derive(Default)]
pub struct ReleaseSample {
    pub(super) va: u64,
    pub(super) offset: u64,
    want: u64,
    last: [u32; 4],
    pub(super) value: [u32; 4],
    seq: u32,
    index: u16,
    ch: u8,
    pub(super) width: u8,
}

impl ReleaseSample {
    pub(super) fn target_low(&self) -> u32 {
        self.want as u32
    }
    pub(super) fn select(slots: &[Semaphore], ch: u8, before: u32, after: u32) -> Option<Self> {
        if before == after {
            return None;
        }
        let mut found = slots
            .iter()
            .enumerate()
            .filter(|(_, s)| s.open_release() == Some((ch, after)));
        let (i, s) = found.next()?;
        if s.sample_depth == 0
            || after.wrapping_sub(before) < u32::from(s.sample_depth)
            || found.next().is_some()
            || s.bytes != 16
            || !matches!(s.want_len, 4 | 8)
            || s.va & 15 != 0
        {
            return None;
        }
        Some(Self {
            va: s.va,
            offset: 0,
            want: s.want,
            last: s.last,
            value: [0; 4],
            seq: after,
            index: i as u16,
            ch,
            width: s.want_len,
        })
    }
    pub(super) fn observed(
        &self,
        i: usize,
        s: &Semaphore,
        offset: impl FnOnce(u64) -> Option<u64>,
    ) -> Option<(usize, [u32; 4])> {
        if self.width != 0
            && usize::from(self.index) == i
            && s.va == self.va
            && s.bytes == 16
            && s.open_release() == Some((self.ch, self.seq))
            && s.want_len == self.width
            && s.want == self.want
            && same_words(16, &self.last, &s.last)
            && classify_release(s, &self.value) == Release::Final
            && offset(s.va) == Some(self.offset)
        {
            Some((i, self.value))
        } else {
            None
        }
    }
}
const _: () = assert!(core::mem::size_of::<ReleaseSample>() == 64);

// The queue owns this scratch space. Only slot numbers move while sorting.
// The pump lock prevents rearming or reusing a slot during a pass.
#[repr(C)]
pub struct Schedule {
    slots: [u16; SEMAPHORES],
    count: u16,
    cursor: u16,
    waits: [u16; SEMAPHORES],
    wait_count: u16,
    wait_cursor: u16,
    pub(super) resume_group: u16,
    pub(super) sample: ReleaseSample,
}

pub(super) fn sem_plan(slots: &[Semaphore; SEMAPHORES], order: &mut Schedule, latest: u32) {
    order.wait_cursor = 0;
    order.wait_count = 0;
    order.cursor = 0;
    order.count = 0;
    let mut shared = false;
    for (i, slot) in slots.iter().enumerate() {
        if slot.open_acquire().is_some() {
            shared |= slot.owner != 0;
            order.waits[order.wait_count as usize] = i as u16;
            order.wait_count += 1;
        }
        if slot.open_release().is_some() {
            order.slots[order.count as usize] = i as u16;
            order.count += 1;
        }
    }
    // Keep each address contiguous. The primary can be idle or follow
    // a peer in slot order. No sort is needed for independent addresses.
    if shared {
        crate::heapsort_by_key(&mut order.waits[..order.wait_count as usize], |&i| {
            let index = usize::from(i);
            (slots[index].primary_index(index), i)
        });
    }
    // Sort by age relative to a single sequence number, including at wrap.
    // The timestamp release must reach the host before the tracking release.
    crate::heapsort_by_key(&mut order.slots[..order.count as usize], |&i| {
        let s = &slots[i as usize];
        (s.ch, core::cmp::Reverse(latest.wrapping_sub(s.seq)))
    });
}

impl Schedule {
    pub(super) fn next_release(&self) -> Option<usize> {
        self.slots[..usize::from(self.count)]
            .get(usize::from(self.cursor))
            .copied()
            .map(usize::from)
    }
}

/// A pending release blocks only its channel. Skip the rest of that
/// channel without another USB read, even after an intermediate value.
pub(super) fn sem_next(slots: &[Semaphore; SEMAPHORES], order: &mut Schedule) -> i32 {
    let blocked = order.cursor.checked_sub(1).and_then(|i| {
        slots[order.slots[i as usize] as usize]
            .open_release()
            .map(|(ch, _)| ch)
    });
    while order.cursor < order.count {
        let index = order.slots[order.cursor as usize];
        order.cursor += 1;
        if slots[index as usize]
            .open_release()
            .is_some_and(|(ch, _)| Some(ch) != blocked)
        {
            return i32::from(index);
        }
    }
    -1
}

// Copy only complete words. A short sample must preserve the untouched
// tail. A variable-length word loop can lower to a kernel memcpy call.
pub(super) fn copy_sample(dst: &mut [u32; 4], src: &[u32], bytes: u32) {
    let n = dst.len().min(src.len()).min((bytes / 4) as usize) * 4;
    // SAFETY: u32 has no padding and all bit patterns are valid. Both
    // disjoint borrows cover at least n bytes and live through the copy.
    unsafe {
        crate::le::idx::copy(
            core::slice::from_raw_parts_mut(dst.as_mut_ptr().cast(), n),
            core::slice::from_raw_parts(src.as_ptr().cast(), n),
        );
    }
}

/// Called only after both guarded data and the semaphore are host-visible.
fn commit_release(slot: &mut Semaphore, now: &[u32; 4], reached: bool) {
    copy_sample(&mut slot.last, now, slot.bytes);
    slot.release = !reached;
}

pub(super) fn same_words(bytes: u32, a: &[u32; 4], b: &[u32; 4]) -> bool {
    a.iter()
        .zip(b)
        .take((bytes / 4) as usize)
        .all(|(a, b)| a == b)
}

/// A pending release owns the GPU value until its guarded data is copied.
/// Never advance the snapshot before a necessary transfer succeeds.
pub(super) fn sem_sync(
    slot: &Semaphore,
    first: bool,
    host: &[u32; 4],
    gpu: Option<&[u32; 4]>,
) -> Sync {
    if first {
        return Sync::ToGpu;
    }
    if same_words(slot.bytes, host, &slot.last) {
        return Sync::Hold;
    }
    let Some(gpu) = gpu else { return Sync::ReadGpu };
    let changed = !same_words(slot.bytes, gpu, &slot.last);
    if slot.release && changed {
        Sync::Hold
    } else if same_words(slot.bytes, gpu, host) {
        Sync::Matched
    } else if changed {
        Sync::ToHost
    } else {
        Sync::ToGpu
    }
}

fn payload_distance(base: u64, value: u64, width: u8) -> u64 {
    let d = value.wrapping_sub(base);
    if width == 8 {
        d
    } else {
        d & u64::from(u32::MAX)
    }
}

impl Semaphore {
    /// The release armed at seq with payload want has executed once the GPU
    /// shows a payload of this ordered run at or after it. The GPU value can
    /// only be base or one of the payloads armed since, each larger.
    pub(super) fn passed(&self, seq: u32, want: u64, width: u8, now: &[u32; 4]) -> bool {
        let in_run = (seq.wrapping_sub(self.run_seq) as i32) >= 0
            && (self.seq.wrapping_sub(seq) as i32) >= 0;
        if !self.release || !self.ordered || !in_run || width != self.want_len {
            return false;
        }
        let step = |value| payload_distance(self.base, value, width);
        let value = step(read_payload(now, width == 8));
        step(want) != 0 && value >= step(want) && value <= step(self.want)
    }
}

fn read_payload(words: &[u32; 4], wide: bool) -> u64 {
    let low = u64::from(words[0]);
    if wide {
        low | (u64::from(words[1]) << 32)
    } else {
        low
    }
}

#[derive(Debug, PartialEq)]
enum Release {
    Wait,
    AlreadyVisible,
    Intermediate,
    Final,
}

fn classify_release(slot: &Semaphore, now: &[u32; 4]) -> Release {
    let known = slot.want_len != 0;
    let reached = !known || read_payload(now, slot.want_len == 8) == slot.want;
    if !same_words(slot.bytes, now, &slot.last) {
        if reached {
            Release::Final
        } else {
            Release::Intermediate
        }
    } else if reached && known && slot.bytes < 16 {
        Release::AlreadyVisible
    } else {
        // Repeated event payloads require a new timestamp.
        Release::Wait
    }
}

/// The adapter executes these transfers in order. Even an already
/// visible payload must drain earlier data before retiring the release.
#[repr(C)]
#[derive(Default, Debug, PartialEq)]
pub struct ReleasePlan {
    pub(super) data: bool,
    pub(super) final_value: bool,
    pub(super) publish: bool,
}

pub(super) fn sem_prepare(
    slots: &mut [Semaphore; SEMAPHORES],
    index: u32,
    value: &[u32; 4],
    rc: i32,
    plan: &mut ReleasePlan,
) {
    *plan = ReleasePlan::default();
    let i = index as usize;
    if i >= slots.len() || slots[i].open_release().is_none() {
        return;
    }
    if rc == -2 {
        // A failed lookup identifies one record. Only explicit range
        // removal invalidates other records that overlap its bytes.
        discard_address(slots, i);
        return;
    }
    if rc == 0 {
        let action = classify_release(&slots[i], value);
        plan.data = action != Release::Wait;
        plan.final_value = matches!(action, Release::AlreadyVisible | Release::Final);
        plan.publish = matches!(action, Release::Intermediate | Release::Final);
    }
}

pub(super) struct Progress<'a> {
    pub batch: &'a mut i32,
    pub open: &'a mut bool,
    pub now: usize,
    pub ticks: usize,
}

/// A failed data copy or semaphore store must leave the previous
/// snapshot and channel barrier intact. A progress timeout only requests
/// diagnostics. It cannot prove the GPU has made the guarded data ready.
pub(super) fn sem_finish(
    slot: &mut Semaphore,
    plan: &ReleasePlan,
    value: &[u32; 4],
    rc: i32,
    outstanding: bool,
    Progress {
        batch,
        open,
        now,
        ticks,
    }: Progress<'_>,
) -> bool {
    if slot.open_release().is_none() {
        return false;
    }
    if transfer_failed(&mut slot.retry, batch, rc, now, ticks) {
        *open = true;
        return false;
    }
    if plan.data {
        commit_release(slot, value, plan.final_value);
        if plan.final_value {
            return false;
        }
    }
    *open = true;
    if !progress_expired(outstanding, &mut slot.until, now, ticks) {
        return false;
    }
    slot.until = now.wrapping_add(ticks);
    true
}

/// Preserve the dock's acquire predicates, including circular comparison
/// in the width of the observed counter.
fn acquire_status(slot: &Semaphore, gpu: &[u32; 4]) -> Option<bool> {
    acquire_met(slot.op, slot.acq_len == 8, slot.acq_want, gpu)
}

pub(super) fn acquire_met(op: u32, wide: bool, want: u64, gpu: &[u32; 4]) -> Option<bool> {
    let value = read_payload(gpu, wide);
    Some(match op {
        0 | 0xc1 => value == want,
        2 => value >= want,
        3 if wide => value.wrapping_sub(want) as i64 >= 0,
        3 => (value as u32).wrapping_sub(want as u32) as i32 >= 0,
        4 => value & want != 0,
        5 => (value | want) == 0,
        _ => return None,
    })
}

/// Retiring the consumer ends its wait immediately. A release to the
/// same address still owns its pending data, even on a different channel.
pub(super) fn sem_retire(slots: &mut [Semaphore; SEMAPHORES], channel: u8) {
    for i in 0..slots.len() {
        if slots[i].open_acquire() == Some(channel) {
            release_wait(slots, i);
        }
    }
}

/// The release pass may already have retired a missing mirror. The pump
/// lock prevents any new wait from appearing until the next scan.
pub(super) fn sem_waiter(
    slots: &[Semaphore; SEMAPHORES],
    order: &mut Schedule,
    owner: &mut u32,
) -> i32 {
    while order.wait_cursor < order.wait_count {
        let index = order.waits[order.wait_cursor as usize];
        order.wait_cursor += 1;
        if slots[index as usize].open_acquire().is_some() {
            *owner = slots[index as usize].primary_index(index as usize) as u32;
            return i32::from(index);
        }
    }
    -1
}

/// A successful host check cannot clear a failed GPU read. Repeat the
/// read even when new submissions have extended the progress deadline.
/// Only a deadline sample is allowed to retire a wait.
pub(super) fn sem_sample(
    slot: &mut Semaphore,
    outstanding: bool,
    now: usize,
    ticks: usize,
    expired: &mut bool,
) -> bool {
    *expired = progress_expired(outstanding, &mut slot.acq_until, now, ticks);
    *expired || slot.acq_retry.pending
}

/// A progress deadline requests a GPU sample. It cannot prove completion.
/// While a live channel waits, keep forwarding host stores between samples.
/// Return true only when the adapter should log an unmet deadline.
fn observe_wait(
    slot: &mut Semaphore,
    gpu: Option<&[u32; 4]>,
    rc: i32,
    batch: &mut i32,
    open: &mut bool,
    now: usize,
    ticks: usize,
) -> bool {
    if transfer_failed(&mut slot.acq_retry, batch, rc, now, ticks) {
        *open = true;
        return false;
    }
    let Some(value) = gpu else {
        *open = true;
        return false;
    };
    let status = acquire_status(slot, value);
    // An unsupported predicate has no observable transition. Report it once.
    slot.acquire = status == Some(false);
    if slot.acquire {
        slot.acq_until = now.wrapping_add(ticks);
        *open = true;
    }
    let report = status != Some(true) && !slot.acq_reported;
    slot.acq_reported |= report;
    report
}

pub(super) fn sem_observe(
    slots: &mut [Semaphore; SEMAPHORES],
    index: u32,
    gpu: Option<&[u32; 4]>,
    rc: i32,
    Progress {
        batch,
        open,
        now,
        ticks,
    }: Progress<'_>,
) -> bool {
    let i = index as usize;
    if i >= slots.len() {
        return false;
    }
    if rc == -2 {
        // ENOENT invalidates every wait and release for the lost mirror.
        let root = slots[i].primary_index(i);
        discard_address(slots, root);
        return false;
    }
    let report = observe_wait(&mut slots[i], gpu, rc, batch, open, now, ticks);
    if !slots[i].acquire {
        release_wait(slots, i);
    }
    report
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    #[test]
    fn short_samples_preserve_unsampled_words() {
        for bytes in [0, 3, 4, 8, 12, 16, 20] {
            let mut dst = [9; 4];
            copy_sample(&mut dst, &[1, 2, 3, 4], bytes);
            for (i, word) in dst.iter().enumerate() {
                assert_eq!(
                    *word,
                    if i < (bytes / 4) as usize {
                        i as u32 + 1
                    } else {
                        9
                    }
                );
            }
        }
        let mut dst = [7; 4];
        copy_sample(&mut dst, &[1], 16);
        assert_eq!(dst, [1, 7, 7, 7]);
    }
    #[test]
    fn open_entries_survive_table_pressure() {
        let mut slots: Vec<_> = (0..2048).map(|_| Semaphore::default()).collect();
        let mut seq = u32::MAX;
        for (i, s) in slots.iter_mut().enumerate() {
            s.va = i as u64 + 1;
            arm_slot(s, i % 2 == 0, i % 2 != 0, 3, 7, 4, 0, &mut seq, 99);
        }
        assert_eq!(slots[0].seq, 0);
        assert_eq!(sem_slot(&mut slots, 3000, true), -1);
        slots[0].release = false;
        assert_eq!(sem_slot(&mut slots, 2048, true), 2047);
        assert_eq!(sem_slot(&mut slots, 3000, false), -1);
        assert_eq!(sem_slot(&mut slots, 3000, true), 0);
        assert_eq!((slots[0].va, slots[0].until, slots[0].want), (3000, 0, 0));
    }
    #[test]
    fn acquire_and_release_have_independent_channels() {
        let mut s = Semaphore::default();
        let mut seq = 5;
        arm_slot(&mut s, true, false, 3, 7, 4, 0, &mut seq, 99);
        arm_slot(&mut s, false, true, 8, 1, 8, 2, &mut seq, 101);
        assert_eq!((s.ch, s.want, s.want_len, s.until, s.seq), (3, 7, 4, 99, 6));
        assert_eq!(
            (s.acq_ch, s.acq_want, s.op, s.acq_until, seq),
            (8, 1, 2, 101, 6)
        );
        assert!(s.release && s.acquire);
    }
    #[test]
    fn pending_release_protects_data_even_when_values_match() {
        let mut s = Semaphore {
            bytes: 4,
            release: true,
            ..Default::default()
        };
        let h = [2, 0, 0, 0];
        let g = [3, 0, 0, 0];
        assert_eq!(sem_sync(&s, true, &h, None), Sync::ToGpu);
        assert_eq!(sem_sync(&s, false, &s.last, None), Sync::Hold);
        assert_eq!(sem_sync(&s, false, &h, None), Sync::ReadGpu);
        assert_eq!(sem_sync(&s, false, &h, Some(&h)), Sync::Hold);
        assert_eq!(sem_sync(&s, false, &h, Some(&g)), Sync::Hold);
        assert_eq!(sem_sync(&s, false, &h, Some(&s.last)), Sync::ToGpu);
        s.release = false;
        assert_eq!(sem_sync(&s, false, &h, Some(&h)), Sync::Matched);
        assert_eq!(sem_sync(&s, false, &h, Some(&g)), Sync::ToHost);
    }
    #[test]
    fn repeated_payload_waits_for_timestamp() {
        let mut s = Semaphore {
            bytes: 16,
            want_len: 4,
            want: 7,
            last: [7, 0, 1, 0],
            ..Default::default()
        };
        assert_eq!(classify_release(&s, &s.last), Release::Wait);
        assert_eq!(classify_release(&s, &[7, 0, 2, 0]), Release::Final);
        assert_eq!(classify_release(&s, &[6, 0, 2, 0]), Release::Intermediate);
        s.bytes = 4;
        assert_eq!(classify_release(&s, &[7, 0, 2, 0]), Release::AlreadyVisible);
        s.want_len = 0;
        assert_eq!(classify_release(&s, &s.last), Release::Wait);
        assert_eq!(classify_release(&s, &[8, 0, 0, 0]), Release::Final);
    }
    pub(crate) fn release_fixture() -> (Box<[Semaphore; SEMAPHORES]>, Schedule) {
        let slots: Vec<_> = (0..SEMAPHORES).map(|_| Semaphore::default()).collect();
        let sem = slots
            .into_boxed_slice()
            .try_into()
            .unwrap_or_else(|_| unreachable!());
        (
            sem,
            Schedule {
                slots: [0; SEMAPHORES],
                count: 0,
                cursor: 0,
                waits: [0; SEMAPHORES],
                wait_count: 0,
                wait_cursor: 0,
                resume_group: 0,
                sample: ReleaseSample::default(),
            },
        )
    }

    #[test]
    fn sample_excludes_a_prior_kick_or_ambiguous_release() {
        for second in [7, 8] {
            let mut s = Semaphore {
                va: 0x20140ff60,
                bytes: 16,
                ..Default::default()
            };
            let mut seq = 0;
            let select = |s: &Semaphore, before| {
                ReleaseSample::select(core::slice::from_ref(s), 1, before, s.seq).is_some()
            };
            arm_slot(&mut s, true, false, 1, 7, 4, 0, &mut seq, 100);
            arm_slot(&mut s, true, false, 1, second, 4, 0, &mut seq, 100);
            assert_eq!(select(&s, 0), second != 7);
            assert!(!select(&s, 1));
            arm_slot(&mut s, true, false, 1, 9, 4, 0, &mut seq, 100);
            assert!(!select(&s, 0));
        }
    }

    #[test]
    fn sample_requires_the_same_new_release_and_fresh_timestamp() {
        let mut slots = [Semaphore::default(), Semaphore::default()];
        let s = &mut slots[0];
        s.va = 0x20140fff0;
        s.bytes = 16;
        s.last = [7, 0, 1, 0];
        let mut seq = u32::MAX;
        arm_slot(s, true, false, 1, 7, 4, 0, &mut seq, 100);
        assert!(ReleaseSample::select(&slots, 1, 0, 0).is_none());
        let mut sample = ReleaseSample::select(&slots, 1, u32::MAX, 0).unwrap();
        assert_eq!(sample.target_low(), 7);
        sample.value = slots[0].last;
        let check = |a: &ReleaseSample, s: &Semaphore| a.observed(0, s, |_| Some(0));
        assert!(check(&sample, &slots[0]).is_none());
        sample.value = [6, 0, 2, 0];
        assert!(check(&sample, &slots[0]).is_none());
        sample.value[0] = 7;
        assert_eq!(check(&sample, &slots[0]), Some((0, sample.value)));
        assert!(sample.observed(0, &slots[0], |_| Some(4)).is_none());
        slots[0].seq = 1;
        assert!(check(&sample, &slots[0]).is_none());
        slots[0].seq = 0;
        slots[0].last[2] = 3;
        assert!(check(&sample, &slots[0]).is_none());
        slots[1].used = true;
        slots[1].ch = 1;
        slots[1].release = true;
        assert!(ReleaseSample::select(&slots, 1, u32::MAX, 0).is_none());
    }
    #[test]
    fn release_order_wrap_and_block() {
        let (mut slots, mut order) = release_fixture();
        let sem = &mut *slots;
        let mut seq = u32::MAX - 2;
        for (i, ch) in [(7, 1), (3, 0), (2, 0), (0, 1), (2047, 0)] {
            arm_slot(&mut sem[i], true, false, ch, 9, 4, 0, &mut seq, 99);
            sem[i].bytes = 4;
        }
        sem_plan(sem, &mut order, seq);
        assert_eq!(sem_next(sem, &mut order), 3);
        commit_release(&mut sem[3], &[4, 7, 0, 0], false);
        assert_eq!(sem[3].last, [4, 0, 0, 0]);
        assert_eq!(sem_next(sem, &mut order), 7);
        commit_release(&mut sem[7], &[9, 0, 0, 0], true);
        assert_eq!(sem_next(sem, &mut order), 0);
        assert_eq!(sem_next(sem, &mut order), -1);
        sem_plan(sem, &mut order, seq);
        for i in [3, 2, 2047, 0] {
            assert_eq!(sem_next(sem, &mut order), i);
            commit_release(&mut sem[i as usize], &[9, 0, 0, 0], true);
        }
        assert_eq!(sem_next(sem, &mut order), -1);
        sem_plan(sem, &mut order, seq);
        assert_eq!(order.count, 0);
    }

    #[test]
    fn full_release_schedule() {
        let (mut slots, mut order) = release_fixture();
        let sem = &mut *slots;
        let mut seq = u32::MAX - 1024;
        for (i, s) in sem.iter_mut().enumerate().rev() {
            arm_slot(s, true, false, i as u8, 1, 4, 0, &mut seq, 100);
        }
        sem_plan(sem, &mut order, seq);
        assert_eq!(order.count as usize, SEMAPHORES);
        for ch in 0..256 {
            assert_eq!(sem_next(sem, &mut order), 1792 + ch);
        }
        assert_eq!(sem_next(sem, &mut order), -1);
    }

    #[test]
    fn acquire_width_is_independent_of_record_and_release() {
        let mut s = Semaphore {
            bytes: 16,
            ..Default::default()
        };
        let mut seq = 0;
        arm_slot(&mut s, false, true, 1, 7, 4, 0, &mut seq, 10);
        arm_slot(&mut s, true, false, 2, 8, 8, 0, &mut seq, 11);
        assert_eq!(acquire_status(&s, &[7, 42, 0, 0]), Some(true));
        arm_slot(&mut s, false, true, 1, 7, 8, 0, &mut seq, 12);
        assert_eq!(acquire_status(&s, &[7, 42, 0, 0]), Some(false));
        assert_eq!(acquire_status(&s, &[7, 0, 42, 0]), Some(true));
    }

    #[test]
    fn circular_acquire_uses_the_counter_width() {
        let mut s = Semaphore {
            bytes: 4,
            acq_len: 4,
            acq_want: u64::from(u32::MAX),
            op: 3,
            ..Default::default()
        };
        assert_eq!(acquire_status(&s, &[0; 4]), Some(true));
        s.bytes = 8;
        s.acq_len = 8;
        assert_eq!(acquire_status(&s, &[0; 4]), Some(false));
        s.acq_want = u64::MAX;
        assert_eq!(acquire_status(&s, &[0; 4]), Some(true));
        s.op = 2;
        assert_eq!(acquire_status(&s, &[0; 4]), Some(false));
        s.op = 0xc1;
        assert_eq!(acquire_status(&s, &[u32::MAX; 4]), Some(true));
    }

    #[test]
    fn late_host_signal_survives_deadline() {
        let mut slot = Semaphore {
            bytes: 4,
            ..Default::default()
        };
        let (mut seq, mut batch, mut open) = (0, 0, false);
        arm_slot(&mut slot, false, true, 8, 4, 4, 3, &mut seq, usize::MAX - 2);
        let before = [3, 0, 0, 0];
        let signal = [4, 0, 0, 0];
        slot.last = before;
        assert!(observe_wait(
            &mut slot,
            Some(&before),
            0,
            &mut batch,
            &mut open,
            usize::MAX,
            5
        ));
        assert!(slot.acquire && open);
        assert_eq!(slot.acq_until, 4);
        let mut expired = true;
        assert!(!sem_sample(&mut slot, false, 1, 5, &mut expired));
        assert!(!expired);
        assert_eq!(sem_sync(&slot, false, &signal, Some(&before)), Sync::ToGpu);
        open = false;
        assert!(!observe_wait(
            &mut slot, None, 0, &mut batch, &mut open, 1, 5
        ));
        assert!(open && slot.acquire);
        open = false;
        assert!(!observe_wait(
            &mut slot,
            Some(&before),
            0,
            &mut batch,
            &mut open,
            5,
            5
        ));
        assert!(open && slot.acquire);
        open = false;
        assert!(!observe_wait(
            &mut slot,
            Some(&signal),
            0,
            &mut batch,
            &mut open,
            11,
            5
        ));
        assert!(!open && !slot.acquire);
        assert_eq!(batch, 0);
    }

    #[test]
    fn wait_list_skips_unmapped_releases_and_retires_closed_channels() {
        let (mut slots, mut order) = release_fixture();
        let (mut seq, mut batch, mut open) = (0, 0, false);
        for i in [0, 32, 2047] {
            arm_slot(&mut slots[i], true, true, 3, 7, 4, 0, &mut seq, 100);
        }
        arm_slot(&mut slots[32], false, true, 8, 0x4f, 4, 3, &mut seq, 100);
        slots[32].acq_retry.pending = true;
        sem_plan(&slots, &mut order, seq);
        slots[0].used = false;
        sem_retire(&mut slots, 8);
        assert!(!slots[32].acquire && !slots[32].acq_retry.pending);
        assert_eq!(slots[32].open_release(), Some((3, 2)));
        assert_eq!(sem_waiter(&slots, &mut order, &mut 0), 2047);
        assert!(!sem_observe(
            &mut slots,
            2047,
            None,
            -2,
            Progress {
                batch: &mut batch,
                open: &mut open,
                now: 103,
                ticks: 5
            }
        ));
        assert!(!slots[2047].used && !open);
        assert_eq!(sem_waiter(&slots, &mut order, &mut 0), -1);
        sem_plan(&slots, &mut order, seq);
        assert_eq!(sem_waiter(&slots, &mut order, &mut 0), -1);
        assert_eq!(sem_next(&slots, &mut order), 32);
    }

    #[test]
    fn failed_acquire_read_cannot_complete_a_zero_wait() {
        let mut slot = Semaphore::default();
        let (mut seq, mut batch, mut open) = (0, 0, false);
        arm_slot(&mut slot, false, true, 0, 0, 4, 0, &mut seq, 5);
        let mut expired = false;
        for now in [6, 11] {
            assert!(sem_sample(&mut slot, now == 11, now, 5, &mut expired));
            assert_eq!(expired, now == 6);
            assert!(!observe_wait(
                &mut slot,
                expired.then_some(&[0; 4]),
                -5,
                &mut batch,
                &mut open,
                now,
                5
            ));
            assert!(open && slot.acquire && slot.acq_retry.pending);
            assert_eq!(batch, if now == 6 { 0 } else { -5 });
        }
    }

    const SHARED: u64 = 0x20140fff0;

    #[test]
    fn shared_waits_retire_independently() {
        for retired in [8, 12] {
            let (mut slots, mut plan) = release_fixture();
            let root = sem_slot(&mut *slots, SHARED, true) as u32;
            let mut seq = 0;
            for (ch, want) in [(12, 0xe7), (8, 0xe8)] {
                assert_eq!(
                    sem_bind(
                        &mut slots,
                        root,
                        false,
                        true,
                        ch,
                        want,
                        4,
                        3,
                        &mut seq,
                        100 + ch as usize
                    ),
                    0
                );
            }
            sem_plan(&slots, &mut plan, seq);
            assert_eq!(plan.wait_count, 2);
            sem_retire(&mut slots, retired);
            assert!(Semaphore::peer_waits_at(&slots[..], retired, SHARED));
            assert!(!Semaphore::peer_waits_at(&slots[..], 20 - retired, SHARED));
            let mut owner = u32::MAX;
            let i = sem_waiter(&slots, &mut plan, &mut owner);
            assert!(i >= 0);
            assert_eq!(owner, root);
            let active = &slots[i as usize];
            let (ch, want) = if retired == 8 { (12, 0xe7) } else { (8, 0xe8) };
            assert_eq!(
                (active.acq_ch, active.acq_want, active.acq_until),
                (ch, want, 100 + ch as usize)
            );
            assert_eq!(sem_waiter(&slots, &mut plan, &mut owner), -1);
            sem_retire(&mut slots, ch);
            assert_eq!(sem_slot(&mut *slots, SHARED + 4, true), root as i32);
        }
    }

    #[test]
    fn shared_wait_progress_and_rearm() {
        let (mut slots, mut plan) = release_fixture();
        let root = 2047;
        slots[root].va = SHARED;
        slots[root].bytes = 16;
        slots[root].last[0] = 0xe6;
        let (mut seq, mut batch, mut open) = (0, 0, false);
        for (ch, want) in [(12, 0xe7), (8, 0xe8)] {
            assert_eq!(
                sem_bind(
                    &mut slots,
                    root as u32,
                    false,
                    true,
                    ch,
                    want,
                    4,
                    3,
                    &mut seq,
                    5
                ),
                0
            );
        }
        assert_eq!(
            sem_bind(
                &mut slots,
                root as u32,
                true,
                false,
                1,
                0xe9,
                4,
                0,
                &mut seq,
                10
            ),
            0
        );
        assert_eq!(sem_slot(&mut *slots, SHARED, false), root as i32);
        sem_plan(&slots, &mut plan, seq);
        let mut owner = 0;
        while let i @ 0..=i32::MAX = sem_waiter(&slots, &mut plan, &mut owner) {
            assert_eq!(owner, root as u32);
            let report = sem_observe(
                &mut slots,
                i as u32,
                Some(&[0xe7, 0, 0, 0]),
                0,
                Progress {
                    batch: &mut batch,
                    open: &mut open,
                    now: 6,
                    ticks: 5,
                },
            );
            assert_eq!(report, i != root as i32);
        }
        assert!(open && slots[0].acquire && !slots[root].acquire);
        assert_eq!(slots[root].open_release(), Some((1, 1)));
        assert_eq!(slots[root].last[0], 0xe6);
        // Re-arming a secondary channel must reuse its existing record
        // even though the primary wait is now idle.
        assert_eq!(
            sem_bind(
                &mut slots,
                root as u32,
                false,
                true,
                8,
                0xea,
                4,
                3,
                &mut seq,
                15
            ),
            0
        );
        assert_eq!((slots[0].acq_want, slots[root].peers), (0xea, 1));
        open = false;
        assert!(!sem_observe(
            &mut slots,
            0,
            Some(&[0xea, 0, 0, 0]),
            0,
            Progress {
                batch: &mut batch,
                open: &mut open,
                now: 16,
                ticks: 5
            }
        ));
        assert!(!open && !slots[0].used && slots[root].release);
        assert_eq!(slots[root].peers, 0);
    }

    #[test]
    fn shared_wait_exhaustion_and_partial_unmap() {
        let (mut slots, mut order) = release_fixture();
        let mut seq = 0;
        slots[0].va = SHARED;
        slots[0].bytes = 16;
        assert_eq!(
            sem_bind(&mut slots, 0, false, true, 12, 0xe7, 4, 3, &mut seq, 5),
            0
        );
        for slot in &mut slots[1..] {
            slot.used = true;
            slot.release = true;
        }
        assert_eq!(
            sem_bind(&mut slots, 0, false, true, 8, 0xe8, 4, 3, &mut seq, 10),
            -28
        );
        assert_eq!(
            (slots[0].acq_ch, slots[0].acq_want, slots[0].peers),
            (12, 0xe7, 0)
        );
        slots[2047].used = false;
        assert_eq!(
            sem_bind(&mut slots, 0, false, true, 8, 0xe8, 4, 3, &mut seq, 10),
            0
        );
        sem_retire(&mut slots, 12);
        assert_eq!(sem_slot(&mut *slots, SHARED + 16, true), -1);
        sem_plan(&slots, &mut order, seq);
        sem_forget(&mut slots, SHARED + 12, SHARED + 16);
        assert!(!slots[0].used && !slots[2047].used && slots[1].release);
        assert_eq!(sem_waiter(&slots, &mut order, &mut 0), -1);
        assert_eq!(sem_slot(&mut *slots, SHARED, true), 0);
        assert_eq!(slots[0].peers, 0);
    }
    #[test]
    fn release_schedule_skips_retired_records_between_channels() {
        let (mut slots, mut order) = release_fixture();
        let mut seq = 0;
        for (i, ch) in [(0, 1), (1, 1), (2, 2), (3, 3)] {
            slots[i].va = 0x20140ff30 + i as u64 * 16;
            slots[i].bytes = 4;
            arm_slot(&mut slots[i], true, false, ch, 7, 4, 0, &mut seq, 100);
        }
        sem_plan(&slots, &mut order, seq);
        assert_eq!(sem_next(&slots, &mut order), 0);
        sem_forget(&mut slots, 0x20140ff50, 0x20140ff54);
        assert_eq!(sem_next(&slots, &mut order), 3);
        assert_eq!(sem_next(&slots, &mut order), -1);
        assert!(slots[1].release);
    }
    #[test]
    fn missing_release_preserves_overlapping_record_until_unmap() {
        let (mut slots, mut order) = release_fixture();
        let mut seq = 0;
        for (i, bytes) in [(0, 16), (1, 4)] {
            slots[i].va = 0x20140ff30 + i as u64 * 4;
            slots[i].bytes = bytes;
            arm_slot(&mut slots[i], true, true, 1, 7, 4, 0, &mut seq, 100);
        }
        assert_eq!(
            sem_bind(&mut slots, 0, false, true, 8, 7, 4, 0, &mut seq, 100),
            0
        );
        sem_plan(&slots, &mut order, seq);
        assert_eq!(sem_next(&slots, &mut order), 0);
        let mut plan = ReleasePlan::default();
        sem_prepare(&mut slots, 0, &[0; 4], -2, &mut plan);
        assert_eq!(plan, ReleasePlan::default());
        let (mut batch, mut open) = (0, false);
        assert!(!sem_finish(
            &mut slots[0],
            &plan,
            &[0; 4],
            -2,
            false,
            Progress {
                batch: &mut batch,
                open: &mut open,
                now: 101,
                ticks: 5
            }
        ));
        assert!(!open && batch == 0 && !slots[0].used && !slots[2].used);
        assert_eq!(sem_next(&slots, &mut order), 1);
        assert_eq!(sem_waiter(&slots, &mut order, &mut 0), 1);
        assert_eq!(sem_waiter(&slots, &mut order, &mut 0), -1);
        sem_forget(&mut slots, 0x20140ff30, 0x20140ff40);
        assert!(!slots[1].used);
    }

    #[test]
    fn release_copy_errors_preserve_snapshot_and_retry_deadline() {
        let (mut slots, _) = release_fixture();
        let (mut batch, mut open) = (0, false);
        let mut plan = ReleasePlan::default();
        slots[0].bytes = 4;
        arm_slot(&mut slots[0], true, false, 8, 7, 4, 0, &mut 0, 10);
        let value = [7, 0, 0, 0];
        for now in [11, 16] {
            sem_prepare(&mut slots, 0, &value, 0, &mut plan);
            assert!(plan.data && plan.final_value && plan.publish);
            assert!(!sem_finish(
                &mut slots[0],
                &plan,
                &value,
                -5,
                true,
                Progress {
                    batch: &mut batch,
                    open: &mut open,
                    now,
                    ticks: 5
                }
            ));
            assert!(open && slots[0].release && slots[0].retry.pending);
            assert_eq!(slots[0].last[0], 0);
            assert_eq!(batch, if now == 11 { 0 } else { -5 });
        }
    }

    #[test]
    fn release_progress_is_independent_and_visibility_still_drains_data() {
        let (mut slots, _) = release_fixture();
        let mut plan = ReleasePlan::default();
        let mut seq = 0;
        for (i, outstanding) in [(0, false), (1, true)] {
            slots[i].bytes = 4;
            arm_slot(&mut slots[i], true, false, i as u8, 7, 4, 0, &mut seq, 10);
            let mut open = false;
            sem_prepare(&mut slots, i as u32, &[0; 4], 0, &mut plan);
            assert_eq!(plan, ReleasePlan::default());
            assert_eq!(
                sem_finish(
                    &mut slots[i],
                    &plan,
                    &[0; 4],
                    0,
                    outstanding,
                    Progress {
                        batch: &mut 0,
                        open: &mut open,
                        now: 11,
                        ticks: 5
                    }
                ),
                !outstanding
            );
            assert!(open && slots[i].release && slots[i].until == 16);
        }
        for (payload, final_value, publish) in [(5, false, true), (7, true, true), (7, true, false)]
        {
            let value = [payload, 0, 0, 0];
            slots[0].release = true;
            sem_prepare(&mut slots, 0, &value, 0, &mut plan);
            assert_eq!(
                plan,
                ReleasePlan {
                    data: true,
                    final_value,
                    publish
                }
            );
            let mut open = false;
            assert!(!sem_finish(
                &mut slots[0],
                &plan,
                &value,
                0,
                false,
                Progress {
                    batch: &mut 0,
                    open: &mut open,
                    now: 12,
                    ticks: 5
                }
            ));
            assert_eq!(
                (open, slots[0].release, slots[0].last[0]),
                (!final_value, !final_value, payload)
            );
        }
    }

    #[test]
    fn release_owner_survives_conflict_until_publication() {
        let (mut slots, _) = release_fixture();
        let mut seq = 0;
        slots[0].bytes = 4;
        for value in [6, 7] {
            assert_eq!(
                sem_bind(&mut slots, 0, true, false, 8, value, 4, 0, &mut seq, 10),
                0
            );
        }
        assert_eq!(
            sem_bind(&mut slots, 0, false, true, 12, 7, 4, 3, &mut seq, 11),
            0
        );
        assert_eq!(
            sem_bind(&mut slots, 0, true, true, 1, 8, 4, 3, &mut seq, 12),
            -16
        );
        assert_eq!(
            (seq, slots[0].peers, slots[0].want, slots[0].until),
            (2, 0, 7, 10)
        );
        assert_eq!(slots[0].open_release(), Some((8, 2)));
        assert_eq!(slots[0].open_acquire(), Some(12));
        let mut plan = ReleasePlan::default();
        let value = [7, 0, 0, 0];
        sem_prepare(&mut slots, 0, &value, 0, &mut plan);
        assert!(!sem_finish(
            &mut slots[0],
            &plan,
            &value,
            0,
            false,
            Progress {
                batch: &mut 0,
                open: &mut false,
                now: 9,
                ticks: 5
            }
        ));
        assert_eq!(
            sem_bind(&mut slots, 0, true, false, 1, 8, 4, 0, &mut seq, 14),
            0
        );
        assert_eq!(slots[0].open_release(), Some((1, 3)));
        assert_eq!(slots[0].open_acquire(), Some(12));
    }
}
