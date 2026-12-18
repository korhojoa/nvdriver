//! Ordered USB completions. A pass borrows disjoint queue storage under
//! the pump lock. Device operations may latch transport failure in the
//! adapter, so check that state before starting another operation.
use super::usb_dock_pump::{host_status, mapped_failure, mapped_status, Channel, ServiceSlice};
use super::usb_dock_recovery::transfer_failed;
use super::usb_dock_semaphore::{self as sem, ReleasePlan, Schedule, Semaphore, Sync, SEMAPHORES};
use super::usb_dock_writeback::{self as wb, History, Writeback, HISTORY, SLOTS};

// Queue-owned storage matches nv_rs_dock_queue.wb_buffer. Larger guarded
// data samples must not widen the separate release-pair read.
const RESULT_WORDS: usize = 2048;
const RELEASE_SPAN: u64 = 256;

#[repr(C)]
pub struct Completion<'a> {
    channels: &'a [Channel; 256],
    order: &'a mut Schedule,
    slots: &'a mut [Semaphore; SEMAPHORES],
    ranges: &'a mut [Writeback; SLOTS],
    due: &'a mut [u16; SLOTS],
    history: &'a mut [History; HISTORY],
    next: &'a mut u32,
    buffer: &'a mut [u32; RESULT_WORDS],
    latest: u32,
}

enum CompletionItem {
    Release(usize),
    Wait(usize, usize),
    Range(usize),
}
impl Completion<'_> {
    fn next_completion(
        &mut self,
        ranges: &mut core::ops::Range<usize>,
    ) -> Option<(usize, CompletionItem)> {
        let release = sem::sem_next(self.slots, self.order);
        if release >= 0 {
            let i = release as usize;
            return Some((usize::from(self.slots[i].ch), CompletionItem::Release(i)));
        }
        let mut primary = 0;
        let wait = sem::sem_waiter(self.slots, self.order, &mut primary);
        if wait >= 0 {
            return Some((
                self.channels.len() + primary as usize,
                CompletionItem::Wait(wait as usize, primary as usize),
            ));
        }
        let i = ranges.find(|&i| self.ranges[i].used)?;
        Some((
            self.channels.len() + SEMAPHORES + i,
            CompletionItem::Range(i),
        ))
    }
}

pub(crate) trait Memory {
    fn before_gpu(&mut self) -> Result<(), Failure> {
        Ok(())
    }
    fn now(&self) -> usize;
    fn error(&self) -> i32;
    fn peek(&mut self, va: u64, n: u32, dst: &mut [u32], gpu: bool) -> i32;
    fn poke(&mut self, va: u64, n: u32, src: &[u32; 4], gpu: bool) -> i32;
    fn sample_offset(&self, _va: u64) -> Option<u64> {
        None
    }
    fn mapped(&self, va: u64, n: u32) -> bool;
    fn copy(&mut self, s: &Writeback, host_failure: &mut bool) -> i32;
    fn free(&mut self, s: &mut Writeback);
    fn uploaded(&mut self, first: bool);
    fn copied(&mut self, s: &Writeback, late: bool);
    fn released(&mut self, s: &Semaphore);
    fn timeout(
        &mut self,
        va: u64,
        s: &Semaphore,
        value: &[u32; 4],
        bytes: u32,
        c: &Channel,
        acquire: bool,
    );
}

fn sync_semaphore(
    io: &mut impl Memory,
    slots: &mut [Semaphore],
    index: usize,
    joining: Option<u8>,
    first: bool,
    ranges: &[Writeback],
) -> Result<(), Failure> {
    let s = &slots[index];
    // An inline store and a wait on that exact word form a handshake.
    // A larger pending copy cannot supply an independent snapshot yet.
    let mut from_gpu = false;
    for w in ranges {
        if w.lingering || !w.overlaps_range(s.va, s.bytes.into()) {
            continue;
        }
        if w.va != s.va
            || w.bytes != s.bytes
            || w.retry.pending
            || (joining != Some(w.ch) && sem::existing_waiter(slots, index, w.ch).is_none())
        {
            return Ok(());
        }
        from_gpu = first;
    }
    let s = &mut slots[index];
    let (va, n) = (s.va, s.bytes);
    let mut host = [0; 4];
    let mut gpu = [0; 4];
    let action = if from_gpu {
        io.before_gpu()?;
        let rc = io.peek(va, n, &mut gpu, true);
        if rc != 0 {
            return Err(Transfer(rc));
        }
        Sync::ToHost
    } else {
        let rc = io.peek(va, n, &mut host, false);
        if rc != 0 {
            return Err(Reject(rc));
        }
        let action = sem::sem_sync(s, first, &host, None);
        if action == Sync::ReadGpu {
            io.before_gpu()?;
            let rc = io.peek(va, n, &mut gpu, true);
            if rc != 0 {
                return Err(Transfer(rc));
            }
            sem::sem_sync(s, false, &host, Some(&gpu))
        } else {
            action
        }
    };
    let (value, upload) = match action {
        Sync::Hold => return Ok(()),
        Sync::Matched => {
            s.last = host;
            return Ok(());
        }
        Sync::ToHost => (gpu, false),
        Sync::ToGpu => (host, true),
        Sync::ReadGpu => return Err(Transfer(-5)),
    };
    io.before_gpu()?;
    let rc = io.poke(va, n, &value, upload);
    if upload {
        if rc != 0 {
            return Err(Transfer(rc));
        }
        io.uploaded(first);
    } else if rc != 0 {
        return Err(Reject(rc));
    }
    s.last = value;
    Ok(())
}

// Only valid while walking one group of waiters under the pump lock.
// The sync result belongs to all waiters. A device sample (including a
// failed read) belongs only to waiters whose own deadline or retry is due.
#[derive(Default)]
struct WaitSample {
    primary: Option<usize>,
    started: usize,
    sync: Option<Failure>,
    read: Option<i32>,
    words: [u32; 4],
}

impl WaitSample {
    fn begin(
        &mut self,
        io: &mut impl Memory,
        slots: &mut [Semaphore],
        primary: usize,
        ranges: &[Writeback],
    ) {
        if self.primary != Some(primary) {
            self.primary = Some(primary);
            self.read = None;
            self.words = [0; 4];
            // All waiters must have been due before the shared read.
            self.started = io.now();
            self.sync = sync_semaphore(io, slots, primary, None, false, ranges).err();
        }
    }

    fn observe(&mut self, io: &mut impl Memory, root: &mut Semaphore, due: bool) -> i32 {
        if let Some(Reject(rc) | Transfer(rc)) = self.sync {
            return rc;
        }
        if !due {
            return 0;
        }
        if let Some(rc) = self.read {
            return rc;
        }
        // Sample after synchronization, which may have forwarded a CPU store.
        let rc = io.peek(root.va, root.bytes, &mut self.words, true);
        self.read = Some(rc);
        rc
    }
}

pub(crate) struct Pass<'a, M> {
    io: &'a mut M,
    hz: u32,
    retry: usize,
    interval: usize,
    batch: i32,
    host_failure: bool,
    open: bool,
    done: bool,
}

impl<M: Memory> Pass<'_, M> {
    fn error(&self) -> i32 {
        let transport = self.io.error();
        if transport != 0 {
            transport
        } else {
            self.batch
        }
    }

    // A transient failure must never mark a later device error as a
    // client rejection, even if both operations return the same errno.
    fn client_rejection(&self) -> bool {
        self.host_failure && self.batch != 0 && self.io.error() == 0
    }

    fn host_store(&mut self, va: u64, n: u32, value: &[u32; 4]) -> i32 {
        let rc = self.io.poke(va, n, value, false);
        self.host_failure = rc != 0;
        rc
    }

    // A guarded inline write can also be the word a channel waits on.
    // Once the copy succeeds both mirrors have this sample. Comparing
    // against the old value would mistake our own store for a CPU update.
    fn copied_wait(slots: &mut [Semaphore], va: u64, n: u32, value: &[u32; 4]) {
        if let Ok(i) = usize::try_from(sem::sem_slot(slots, va, false)) {
            let slot = &mut slots[i];
            if slot.active_record() && !slot.release && slot.bytes == n {
                sem::copy_sample(&mut slot.last, value, n);
            }
        }
    }

    pub(crate) fn copy_range(
        &mut self,
        q: &mut Completion<'_>,
        i: usize,
        drop: bool,
        span: Option<(u64, u64)>,
    ) -> i32 {
        let s = &mut q.ranges[i];
        let (va, n) = (s.va, s.bytes);
        if drop && s.small() {
            let mut value = [0; 4];
            if let Some((lo, _)) =
                span.filter(|&(lo, hi)| va >= lo && va.saturating_add(u64::from(n)) <= hi)
            {
                let offset = ((va - lo) / 4) as usize;
                sem::copy_sample(&mut value, &q.buffer[offset..], n);
            } else {
                let rc = self.io.peek(va, n, &mut value, true);
                if rc != 0 {
                    return rc;
                }
            }
            let rc = self.host_store(va, n, &value);
            if rc != 0 {
                return rc;
            }
            Self::copied_wait(q.slots, va, n, &value);
            wb::wb_watch(s, q.history, q.next, &value, self.io.now(), self.hz);
        } else {
            let rc = self.io.copy(s, &mut self.host_failure);
            if rc != 0 {
                return rc;
            }
            if drop {
                wb::wb_park(q.ranges, q.slots, i, |slot| self.io.free(slot));
            }
        }
        self.io.copied(&q.ranges[i], false);
        0
    }

    // One mapped span may serve several small copies. It is local to
    // this pass and cannot survive an error, teardown or address reuse.
    fn guarded_data(
        &mut self,
        q: &mut Completion<'_>,
        release: usize,
        value: &[u32; 4],
        reached: bool,
    ) -> i32 {
        let sem = &q.slots[release];
        let (ch, seq) = (sem.ch, sem.seq);
        let (count, span) = wb::wb_plan(
            q.ranges,
            ch,
            seq,
            |w| w.complete(sem, value, reached),
            core::mem::size_of_val(q.buffer) as u32,
            q.due,
        );
        let span =
            if let Some((lo, hi)) = span.filter(|&(lo, hi)| self.io.mapped(lo, (hi - lo) as u32)) {
                let rc = self.io.peek(lo, (hi - lo) as u32, q.buffer, true);
                if rc != 0 {
                    return rc;
                }
                Some((lo, hi))
            } else {
                None
            };
        for j in 0..count {
            let i = q.due[j] as usize;
            let retire = q.ranges[i].complete(&q.slots[release], value, reached);
            let rc = self.copy_range(q, i, retire, span);
            if rc != 0 {
                return rc;
            }
        }
        0
    }

    fn progress(&mut self) -> sem::Progress<'_> {
        sem::Progress {
            batch: &mut self.batch,
            open: &mut self.open,
            now: self.io.now(),
            ticks: self.retry,
        }
    }

    fn guard_missing(&mut self, q: &Completion<'_>, primary: usize, rc: i32) -> bool {
        if rc == -2 && wb::loses_guard(q.ranges, q.slots, |i, _| i == primary) {
            self.batch = super::usb_dock_recovery::ESTALE;
            self.host_failure = true;
            return true;
        }
        false
    }

    // Two channels often release into the same mapped semaphore page.
    // Save only the second sample: guarded data can reuse the buffer.
    // Each channel still drains its own writes before publishing to host.
    fn read_release(
        &mut self,
        q: &mut Completion<'_>,
        i: usize,
        value: &mut [u32; 4],
        saved: &mut Option<(usize, [u32; 4])>,
    ) -> i32 {
        if let Some((index, words)) = saved.take()
            && index == i
        {
            *value = words;
            return 0;
        }
        let s = &q.slots[i];
        if let Some(j) = q.order.next_release() {
            let peer = &q.slots[j];
            let lo = s.va.min(peer.va);
            let len = s.va.abs_diff(peer.va).saturating_add(16);
            if s.ch != peer.ch
                && s.bytes == 16
                && peer.bytes == 16
                && len <= RELEASE_SPAN
                && self.io.mapped(lo, len as u32)
            {
                let rc = self.io.peek(lo, len as u32, q.buffer, true);
                if rc != 0 {
                    return mapped_status(rc);
                }
                let mut other = [0; 4];
                sem::copy_sample(value, &q.buffer[((s.va - lo) / 4) as usize..], s.bytes);
                sem::copy_sample(
                    &mut other,
                    &q.buffer[((peer.va - lo) / 4) as usize..],
                    peer.bytes,
                );
                *saved = Some((j, other));
                return 0;
            }
        }
        self.io.peek(s.va, s.bytes, value, true)
    }

    fn release(&mut self, q: &mut Completion<'_>, i: usize, saved: &mut Option<(usize, [u32; 4])>) {
        let s = &q.slots[i];
        let (va, n, ch) = (s.va, s.bytes, s.ch);
        let mut value = [0; 4];
        let mut rc = self.read_release(q, i, &mut value, saved);
        if self.guard_missing(q, i, rc) {
            return;
        }
        let mut plan = ReleasePlan::default();
        sem::sem_prepare(q.slots, i as u32, &value, rc, &mut plan);
        if plan.data {
            rc = self.guarded_data(q, i, &value, plan.final_value);
        }
        if rc == 0 && plan.publish {
            rc = self.host_store(va, n, &value);
            if rc == 0 {
                self.done = true;
            }
        }
        let c = &q.channels[ch as usize];
        let s = &mut q.slots[i];
        let report = sem::sem_finish(s, &plan, &value, rc, c.outstanding, self.progress());
        if rc == 0 && plan.publish {
            self.io.released(s);
        }
        if report {
            self.io.timeout(va, s, &value, n, c, false);
        }
    }

    fn acquire(
        &mut self,
        q: &mut Completion<'_>,
        i: usize,
        primary: usize,
        shared: &mut WaitSample,
    ) {
        let s = &q.slots[primary];
        let (va, n) = (s.va, s.bytes);
        let c = &q.channels[q.slots[i].acq_ch as usize];
        shared.begin(self.io, q.slots, primary, q.ranges);
        let mut expired = false;
        let sample = sem::sem_sample(
            &mut q.slots[i],
            c.outstanding,
            shared.started,
            self.retry,
            &mut expired,
        );
        let rc = shared.observe(self.io, &mut q.slots[primary], sample);
        self.host_failure = matches!(shared.sync, Some(Reject(_)));
        if self.guard_missing(q, primary, rc) {
            return;
        }
        if sem::sem_observe(
            q.slots,
            i as u32,
            expired.then_some(&shared.words),
            rc,
            self.progress(),
        ) {
            self.io.timeout(va, &q.slots[i], &shared.words, n, c, true);
        }
    }

    fn linger(&mut self, slots: &mut [Semaphore], h: &mut [History; HISTORY], s: &mut Writeback) {
        let start = self.io.now();
        if !wb::wb_due(s, start, self.hz) {
            self.open = true;
            return;
        }
        let (va, n) = (s.va, s.bytes);
        let mut gpu = [0; 4];
        let mut host = [0; 4];
        let mut rc = self.io.peek(va, n, &mut gpu, true);
        if rc == 0 {
            rc = self.io.peek(va, n, &mut host, false);
            self.host_failure = rc != 0;
        }
        let write = rc == 0 && wb::wb_late(s, h, &gpu, &host);
        if write {
            rc = self.host_store(va, n, &gpu);
            if rc == 0 {
                Self::copied_wait(slots, va, n, &gpu);
            }
        }
        if wb::wb_finish(
            s,
            write.then_some(&gpu),
            rc,
            &mut self.batch,
            start,
            self.io.now(),
            self.retry,
        ) {
            self.io.copied(s, true);
            self.done = true;
        }
        self.open |= s.used;
    }

    fn run(&mut self, q: &mut Completion<'_>, started: usize) {
        // The schedule is rebuilt under the queue lock on every pass.
        // Save a lower bound in its sort order, never a borrowed slot:
        // release channels, then wait addresses by primary, then ranges.
        // A final fresh pass covers new records in the skipped prefix.
        let start = usize::from(core::mem::take(&mut q.order.resume_group));
        self.open |= start != 0;
        // Forwarding and comparison already spent part of this RM hold.
        // Always finish one independent group even after a slow submission,
        // so a busy producer cannot starve the release it is waiting on.
        let mut slice = ServiceSlice::new(started, self.interval);
        let mut shared = WaitSample::default();
        let sample = core::mem::take(&mut q.order.sample);
        let mut ranges = 0..SLOTS;
        sem::sem_plan(q.slots, q.order, q.latest);
        let mut saved = q
            .order
            .next_release()
            .filter(|_| start == 0)
            .and_then(|i| sample.observed(i, &q.slots[i], |va| self.io.sample_offset(va)));
        while self.error() == 0 {
            let Some((group, item)) = q.next_completion(&mut ranges) else {
                break;
            };
            if group < start {
                continue;
            }
            if slice.defer_group(group, self.io.now()) {
                q.order.resume_group = group as u16;
                self.open = true;
                return;
            }
            self.host_failure = false;
            let i = match item {
                CompletionItem::Release(i) => {
                    self.release(q, i, &mut saved);
                    continue;
                }
                CompletionItem::Wait(i, primary) => {
                    self.acquire(q, i, primary, &mut shared);
                    continue;
                }
                CompletionItem::Range(i) => i,
            };
            let s = &mut q.ranges[i];
            if s.lingering {
                self.linger(q.slots, q.history, s);
                continue;
            }
            if wb::wb_poll(
                s,
                q.slots,
                q.channels[s.ch as usize].outstanding,
                self.io.now(),
                self.retry,
                &mut self.open,
            ) {
                let rc = self.copy_range(q, i, true, None);
                if transfer_failed(
                    &mut q.ranges[i].retry,
                    &mut self.batch,
                    rc,
                    self.io.now(),
                    self.retry,
                ) {
                    self.open = true;
                } else {
                    self.done = true;
                }
            }
        }
    }
}

// The decoder borrows channels during submission. Only borrow the disjoint
// dependency tables here, never a second reference to the channel array.
#[repr(C)]
struct Tracking<'a> {
    sem: &'a mut [Semaphore; SEMAPHORES],
    wb: &'a mut [Writeback; SLOTS],
    gaps: &'a mut [wb::Gap; SLOTS + 1],
    seq: &'a mut u32,
    want: u64,
    op: u32,
    width: u8,
    channel: u8,
    // Submission batch, see nv_rs_dock_new_batch. 0: always refresh.
    batch: u32,
}

pub(super) fn mapped_copy(copy: impl FnOnce(&mut bool) -> i32) -> Result<(), Failure> {
    let mut host = false;
    let rc = copy(&mut host);
    if host || rc == 0 {
        host_status(rc)
    } else {
        Err(mapped_failure(rc))
    }
}

// The queue takes ownership only after both copies succeed.
fn capture_snapshot(
    buf: *mut u8,
    read: impl FnOnce(*mut u8) -> i32,
    upload: impl FnOnce(*mut u8, &mut bool) -> i32,
    release: impl FnOnce(*mut u8),
) -> Result<*mut u8, Failure> {
    if buf.is_null() {
        return Err(Reject(-12));
    }
    let result = host_status(read(buf))
        .and_then(|()| mapped_copy(|host| upload(buf, host)))
        .map(|()| buf);
    if result.is_err() {
        release(buf);
    }
    result
}

trait Submission: Memory {
    fn lookup(&self, va: u64, bytes: u64, destination: bool) -> i32;
    fn upload(&mut self, va: u64, bytes: u32) -> Result<(), Failure>;
    /// Upload CPU changes since the last agreement inside live pin s.
    fn refresh(&mut self, va: u64, bytes: u32, s: &Writeback) -> Result<(), Failure>;
    fn snapshot(&mut self, va: u64, bytes: u32, token: u64, off: u64) -> Result<*mut u8, Failure>;
    fn deadline(&self) -> usize;
}

use super::usb_dock_method::{ACQUIRE_BIT, READ, RELEASE_BIT, WRITE};
use super::usb_dock_pump::Failure::{self, Reject, Transfer};
const LIMIT: u32 = 256 << 20;
// A full-size pin can share a launch with other pinned arguments.
// Budget their live allocations separately from the transfer size limit.
const SNAPSHOT_BUDGET: u32 = 2 * LIMIT;
struct PiecePlan {
    existing: Option<usize>,
    new_write: bool,
    uploads: usize,
}
impl Tracking<'_> {
    fn refresh_pins(&mut self, io: &mut impl Submission, va: u64, n: u32) -> Result<(), Failure> {
        let end = va.saturating_add(u64::from(n));
        let batch = self.batch as u16;
        for w in self.wb.iter_mut() {
            let live = !w.lingering && w.overlaps_range(va, n.into());
            let parked = w.parked()
                && super::usb_dock_layout::dock_overlap(w.va, w.bytes.into(), va, n.into());
            // Launches decoded from one GP_PUT read follow the same CPU
            // stores, so one whole refresh serves the batch.
            let fresh = batch != 0 && w.refreshed == batch;
            if w.view.is_null() || !(live || parked) || fresh {
                continue;
            }
            // Pins are page ranges, so the word rounding stays inside.
            let limit = w.va.saturating_add(u64::from(w.bytes));
            let lo = va.max(w.va) & !3;
            let hi = (end.min(limit).saturating_add(3) & !3).min(limit);
            if lo < w.va || hi <= lo {
                return Err(Reject(-22));
            }
            // No open release can lie inside: tracking rejects a release
            // over a live write and a write over an open release. A
            // release or wait drops a parked pin, which never parks over
            // an open release.
            io.refresh(lo, (hi - lo) as u32, w)?;
            if lo == w.va && hi == limit {
                w.refreshed = batch;
            }
        }
        Ok(())
    }

    fn plan_piece(
        &mut self,
        va: u64,
        n: u32,
        dir: i32,
        pin: Option<(u64, u64)>,
    ) -> Result<PiecePlan, Failure> {
        let write = dir & WRITE != 0;
        let existing = if write {
            if wb::release_overlaps(self.sem, va, n.into()) {
                return Err(Reject(-16));
            }
            match wb::wb_prepare(
                self.wb,
                va,
                n,
                self.channel,
                pin.is_some(),
                pin.map_or(0, |p| p.0),
            ) {
                -1 => None,
                i if i >= 0 => Some(i as usize),
                rc => return Err(Reject(rc)),
            }
        } else {
            None
        };
        let uploads = if dir & READ != 0 && existing.is_none() {
            usize::try_from(wb::wb_gaps(self.sem, self.wb, va, n, self.gaps))
                .map_err(|_| Reject(-16))?
        } else {
            0
        };
        Ok(PiecePlan {
            existing,
            new_write: write && existing.is_none(),
            uploads,
        })
    }

    fn track_range(
        &mut self,
        io: &mut impl Submission,
        mut va: u64,
        mut bytes: u64,
        dir: i32,
        pin: Option<(u64, u64)>,
    ) -> Result<(), Failure> {
        if va == 0 || bytes == 0 || io.error() != 0 {
            return Ok(());
        }
        // Pinned snapshots must cover the entire mapping in one allocation.
        if pin.is_some() && bytes > LIMIT.into() {
            return Err(Reject(-7));
        }
        match io.lookup(va, bytes, dir & (WRITE | RELEASE_BIT | ACQUIRE_BIT) != 0) {
            -2 => return Ok(()),
            0 => (),
            rc => return Err(Reject(rc)),
        }
        // Each split consumes a distinct destination. Check all pieces
        // before any upload or sequence change. Reuse the gap scratch
        // during execution instead of growing the kernel stack.
        if bytes > u64::from(LIMIT) {
            let mut free = self.wb.iter().filter(|s| s.available()).count();
            let mut off = 0;
            while off < bytes {
                let n = (bytes - off).min(u64::from(LIMIT)) as u32;
                if self.plan_piece(va + off, n, dir, None)?.new_write {
                    free = free.checked_sub(1).ok_or(Reject(-28))?;
                }
                off += u64::from(n);
            }
        }
        while bytes != 0 {
            let n = bytes.min(LIMIT.into()) as u32;
            self.track_piece(io, va, n, dir, pin)?;
            if io.error() != 0 {
                break;
            }
            va += u64::from(n);
            bytes -= u64::from(n);
        }
        Ok(())
    }

    fn track_piece(
        &mut self,
        io: &mut impl Submission,
        va: u64,
        n: u32,
        dir: i32,
        pin: Option<(u64, u64)>,
    ) -> Result<(), Failure> {
        let release = dir & RELEASE_BIT != 0;
        let acquire = dir & ACQUIRE_BIT != 0;
        if (release || acquire) && n <= 16 && va & 3 == 0 {
            let existing = usize::try_from(sem::sem_slot(self.sem, va, false)).ok();
            let active = existing.filter(|&i| self.sem[i].active_record());
            let bytes = active.map_or(n, |i| self.sem[i].bytes.max(n));
            // Different snapshots must never publish through one another.
            // A wider waiter also expands the range of an existing release.
            if self
                .sem
                .iter()
                .any(|s| s.va != va && s.active_record() && s.overlaps(va, bytes.into()))
            {
                return Err(Reject(-16));
            }
            let producer = release || active.is_some_and(|i| self.sem[i].release);
            if producer
                && self
                    .wb
                    .iter()
                    .any(|s| !s.available() && s.overlaps_range(va, bytes.into()))
            {
                return Err(Reject(-16));
            }
            let i = match existing {
                Some(i) => i,
                None => {
                    usize::try_from(sem::sem_slot(self.sem, va, true)).map_err(|_| Reject(-28))?
                }
            };
            let plan = sem::BindingPlan::check(self.sem, i, release, acquire, self.channel)
                .map_err(Reject)?;
            // Semaphore words change on the GPU outside any image.
            wb::wb_drop_parked(self.wb, va, bytes.into(), None, |s| io.free(s));
            let s = &mut self.sem[i];
            let prior = s.bytes;
            let first = existing.is_none() || (active.is_none() && prior != n);
            s.bytes = bytes;
            if let Err(failure) = sync_semaphore(
                io,
                self.sem,
                i,
                acquire.then_some(self.channel),
                first,
                self.wb,
            ) {
                let s = &mut self.sem[i];
                s.bytes = prior;
                if existing.is_none() {
                    s.used = false;
                }
                // Completion needs raw ENOENT for guard retirement. Only
                // submission has already committed to a mapped dependency.
                return Err(match failure {
                    Reject(rc) => Reject(mapped_status(rc)),
                    Transfer(rc) => mapped_failure(rc),
                });
            }
            if producer {
                wb::supersede_watches(self.wb, va, bytes);
            }
            plan.commit(
                self.sem,
                self.want,
                self.width,
                self.op,
                self.seq,
                io.deadline(),
            );
            if release {
                wb::wb_cover(self.wb, self.channel, &self.sem[i], self.want, self.width);
            }
            return Ok(());
        }
        let piece = self.plan_piece(va, n, dir, pin)?;
        // A new launch of a parked pin takes it back with its GPU image.
        let parked = pin
            .filter(|_| piece.new_write)
            .and_then(|(token, _)| wb::wb_find_parked(self.wb, va, n, token));
        if piece.new_write {
            wb::wb_drop_parked(self.wb, va, n.into(), parked, |s| io.free(s));
        }
        let slot = match parked {
            Some(i) => Some(i),
            None if piece.new_write => Some(
                usize::try_from(wb::wb_slot(self.wb, |s| io.free(s))).map_err(|_| Reject(-28))?,
            ),
            None => piece.existing,
        };
        let snapshot = pin.filter(|_| slot.is_some_and(|i| self.wb[i].view.is_null()));
        if snapshot.is_some() && !wb::wb_budget_parked(self.wb, n, SNAPSHOT_BUDGET, |s| io.free(s))
        {
            return Err(Reject(-7));
        }
        for g in &self.gaps[..piece.uploads] {
            io.upload(va + u64::from(g.offset), g.bytes)?;
            io.uploaded(true);
        }
        // Gaps skip live write ranges. A pinned one keeps the bytes host
        // and GPU last agreed on, so CPU stores since then can still reach
        // a reader. A launch that reuses the pin may read any of it.
        if parked.is_some() {
            self.refresh_pins(io, va, n)?;
        }
        if dir & READ != 0 {
            self.refresh_pins(io, va, n)?;
        } else if pin.is_some()
            && let Some(i) = piece.existing
        {
            let (start, bytes) = (self.wb[i].va, self.wb[i].bytes);
            self.refresh_pins(io, start, bytes)?;
        }

        let Some(i) = slot else {
            return Ok(());
        };
        if let Some((token, off)) = snapshot {
            let data = io.snapshot(va, n, token, off)?;
            self.wb[i].attach_snapshot(data, n, token);
            // It holds the host bytes of this batch.
            self.wb[i].refreshed = self.batch as u16;
        }
        wb::wb_register(
            self.wb,
            i as u32,
            va,
            n,
            self.channel,
            self.seq,
            io.deadline(),
        );
        Ok(())
    }
}

#[cfg(not(test))]
pub(super) mod linux {
    use super::super::usb_dock_mirror::transfer::linux::{
        nv_rs_dock_host_copy, refresh_pin, staged_copy,
    };
    use super::super::usb_dock_pump::linux::nv_rs_dock_ticks;
    use super::*;
    use core::ffi::c_void;
    type Ptr = *mut c_void;
    #[repr(C)]
    pub struct Adapter {
        owner: Ptr,
        pci: Ptr,
        error: *mut i32,
        sync: *mut u32,
        acq: *mut u32,
        wb: *mut u32,
        done: *mut u32,
        hz: u32,
        retry: usize,
        interval: usize,
        trace: bool,
        pending: *mut super::super::usb_dock_mirror::transfer::linux::OwnedUpload,
    }
    unsafe extern "C" {
        pub(crate) fn nv_rs_dock_peek(
            owner: Ptr,
            pci: Ptr,
            va: u64,
            n: u32,
            dst: *mut u32,
            gpu: bool,
        ) -> i32;
        fn nv_rs_dock_poke(
            owner: Ptr,
            pci: Ptr,
            va: u64,
            n: u32,
            src: *const u32,
            gpu: bool,
        ) -> i32;
        pub(crate) fn nv_rs_dock_mirror_lookup(owner: Ptr, va: u64, n: u64, out: Ptr) -> i32;
        pub(crate) fn nv_rs_dock_sync_data(
            owner: Ptr,
            pci: Ptr,
            va: u64,
            n: u64,
            upload: bool,
            host_failure: &mut bool,
        ) -> i32;
        fn nv_rs_dock_pin_buffer(n: u32) -> *mut u8;
        pub(crate) fn nv_rs_dock_free_buffer(ptr: *mut u8);
        fn nv_rs_dock_trace_late(s: *const Writeback);
        fn nv_rs_dock_trace_release(s: *const Semaphore);
        fn nv_rs_dock_trace_refresh(va: u64, n: u32, uploaded: u64);
        fn nv_rs_dock_timeout(
            pci: Ptr,
            va: u64,
            s: *const Semaphore,
            value: *const u32,
            n: u32,
            c: *const Channel,
            acquire: bool,
        );
    }
    // SAFETY: Linux holds both locks and keeps the device, client and stage
    // counters alive. Callbacks do not retain borrowed pointers. Raw counters
    // avoid holding references across operations that also update the stage.
    impl Adapter {
        fn bump(p: *mut u32) {
            unsafe { p.write(p.read().wrapping_add(1)) }
        }
        pub(crate) fn pass(&mut self) -> Pass<'_, Self> {
            Pass {
                batch: 0,
                host_failure: false,
                open: false,
                done: false,
                hz: self.hz,
                retry: self.retry,
                interval: self.interval,
                io: self,
            }
        }
    }
    impl Memory for Adapter {
        fn before_gpu(&mut self) -> Result<(), Failure> {
            // SAFETY: only the synchronous final copy callbacks receive
            // this pointer. No other access overlaps the callback.
            if let Some(upload) = unsafe { self.pending.as_mut() } {
                mapped_copy(|host| {
                    upload.drain(self.owner, self.pci, core::ptr::null_mut(), host)
                })?;
            }
            Ok(())
        }
        fn now(&self) -> usize {
            unsafe { nv_rs_dock_ticks() }
        }
        fn error(&self) -> i32 {
            unsafe { self.error.read() }
        }
        fn peek(&mut self, va: u64, n: u32, dst: &mut [u32], gpu: bool) -> i32 {
            if n as usize > core::mem::size_of_val(dst) {
                return -22;
            }
            unsafe { nv_rs_dock_peek(self.owner, self.pci, va, n, dst.as_mut_ptr(), gpu) }
        }
        fn poke(&mut self, va: u64, n: u32, src: &[u32; 4], gpu: bool) -> i32 {
            if n > 16 {
                return -22;
            }
            unsafe { nv_rs_dock_poke(self.owner, self.pci, va, n, src.as_ptr(), gpu) }
        }
        fn sample_offset(&self, va: u64) -> Option<u64> {
            super::super::usb_dock_mirror::transfer::linux::sample_offset(self.owner, va)
        }
        fn mapped(&self, va: u64, n: u32) -> bool {
            self.lookup(va, n.into(), false) == 0
        }
        fn copy(&mut self, s: &Writeback, host_failure: &mut bool) -> i32 {
            unsafe {
                if s.view.is_null() {
                    nv_rs_dock_sync_data(
                        self.owner,
                        self.pci,
                        s.va,
                        s.bytes.into(),
                        false,
                        host_failure,
                    )
                } else {
                    staged_copy(
                        self.owner,
                        self.pci,
                        s.va,
                        s.bytes.into(),
                        false,
                        s.view,
                        s.token,
                        host_failure,
                    )
                }
            }
        }
        fn free(&mut self, s: &mut Writeback) {
            release_snapshot(s)
        }
        fn uploaded(&mut self, first: bool) {
            Self::bump(self.sync);
            if !first {
                Self::bump(self.acq);
            }
        }
        fn copied(&mut self, s: &Writeback, late: bool) {
            Self::bump(self.wb);
            if late && self.trace {
                unsafe { nv_rs_dock_trace_late(s) }
            }
        }
        fn released(&mut self, s: &Semaphore) {
            Self::bump(self.done);
            if self.trace {
                unsafe { nv_rs_dock_trace_release(s) }
            }
        }
        fn timeout(
            &mut self,
            va: u64,
            s: &Semaphore,
            v: &[u32; 4],
            n: u32,
            c: &Channel,
            acquire: bool,
        ) {
            unsafe { nv_rs_dock_timeout(self.pci, va, s, v.as_ptr(), n, c, acquire) }
        }
    }

    impl Submission for Adapter {
        fn lookup(&self, va: u64, n: u64, destination: bool) -> i32 {
            if destination {
                return super::super::usb_dock_mirror::transfer::linux::check_destination(
                    self.owner, va, n,
                );
            }
            unsafe { nv_rs_dock_mirror_lookup(self.owner, va, n, core::ptr::null_mut()) }
        }
        fn deadline(&self) -> usize {
            self.now().wrapping_add(self.retry)
        }
        fn upload(&mut self, va: u64, n: u32) -> Result<(), Failure> {
            if let Some(upload) = unsafe { self.pending.as_mut() }
                && upload.arm(va, n)
            {
                return Ok(());
            }
            self.before_gpu()?;
            mapped_copy(|host| unsafe {
                nv_rs_dock_sync_data(self.owner, self.pci, va, n.into(), true, host)
            })
        }
        fn refresh(&mut self, va: u64, n: u32, s: &Writeback) -> Result<(), Failure> {
            self.before_gpu()?;
            let agreed = s.view.wrapping_add((va - s.va) as usize);
            let mut uploaded = 0;
            mapped_copy(|host| unsafe {
                refresh_pin(
                    self.owner,
                    self.pci,
                    va,
                    n.into(),
                    agreed,
                    s.token,
                    &mut uploaded,
                    host,
                )
            })?;
            if uploaded != 0 {
                self.uploaded(true);
                if self.trace {
                    unsafe { nv_rs_dock_trace_refresh(va, n, uploaded) }
                }
            }
            Ok(())
        }
        fn snapshot(&mut self, va: u64, n: u32, token: u64, off: u64) -> Result<*mut u8, Failure> {
            capture_snapshot(
                unsafe { nv_rs_dock_pin_buffer(n) },
                |buf| unsafe { nv_rs_dock_host_copy(token, off, buf, n.into(), false) },
                |buf, host| unsafe {
                    staged_copy(self.owner, self.pci, va, n.into(), true, buf, token, host)
                },
                |buf| unsafe { nv_rs_dock_free_buffer(buf) },
            )
        }
    }

    pub(crate) fn release_snapshot(s: &mut Writeback) {
        unsafe {
            nv_rs_dock_free_buffer(core::mem::replace(&mut s.snapshot, core::ptr::null_mut()))
        }
    }
    #[unsafe(no_mangle)]
    extern "C" fn nv_rs_usb_track(
        io: &mut Adapter,
        q: &mut Tracking<'_>,
        va: u64,
        n: u64,
        dir: i32,
        pinned: bool,
        token: u64,
        off: u64,
        rejected: *mut bool,
    ) {
        if let Err(failure) = q.track_range(io, va, n, dir, pinned.then_some((token, off))) {
            let rc = match failure {
                Reject(rc) => {
                    // The nested upload may also report a host failure.
                    unsafe { rejected.write(true) };
                    rc
                }
                Transfer(rc) => rc,
            };
            unsafe { io.error.write(rc) }
        }
    }
    #[unsafe(no_mangle)]
    pub extern "C" fn nv_rs_usb_complete(
        io: &mut Adapter,
        q: &mut Completion<'_>,
        done: &mut bool,
        rejected: &mut bool,
        started: usize,
    ) -> bool {
        let mut pass = io.pass();
        pass.run(q, started);
        *done |= pass.done;
        *rejected |= pass.client_rejection();
        unsafe { pass.io.error.write(pass.error()) }
        pass.open
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::usb_dock_semaphore::arm_slot;
    use super::*;
    #[derive(Default)]
    struct Io {
        trace: Vec<(u64, bool)>,
        failed: Option<u64>,
        failed_store: Option<u64>,
        clock: usize,
        rejected: bool,
        published: usize,
        host: u32,
        gpu_error: i32,
        lost: bool,
        read_only: bool,
        read_ticks: usize,
        reports: Vec<u8>,
        sample: u32,
        address_samples: bool,
        gap: bool,
        writes: usize,
        freed: Vec<*mut u8>,
        refreshes: Vec<(u64, u32)>,
    }
    impl Memory for Io {
        fn now(&self) -> usize {
            100 + self.clock + self.trace.len() * self.read_ticks
        }
        fn error(&self) -> i32 {
            0
        }
        fn peek(&mut self, va: u64, n: u32, dst: &mut [u32], gpu: bool) -> i32 {
            self.trace.push((va, false));
            if self.lost {
                return -2;
            }
            if gpu && self.gpu_error != 0 {
                return self.gpu_error;
            }
            if self.failed == Some(va) {
                return -5;
            }
            for (i, word) in dst[..(n / 4) as usize].iter_mut().enumerate() {
                *word = if gpu && self.address_samples {
                    va as u32 + i as u32 * 4
                } else if gpu {
                    self.sample
                } else {
                    self.host
                };
            }
            0
        }
        fn poke(&mut self, va: u64, _: u32, _: &[u32; 4], _: bool) -> i32 {
            self.trace.push((va, true));
            if self.failed_store == Some(va) {
                -5
            } else {
                0
            }
        }
        fn mapped(&self, _: u64, n: u32) -> bool {
            !self.gap || n <= 16
        }
        fn copy(&mut self, s: &Writeback, host_failure: &mut bool) -> i32 {
            self.trace.push((s.va, true));
            *host_failure = self.failed_store == Some(s.va);
            if *host_failure || self.failed == Some(s.va) {
                -5
            } else {
                0
            }
        }
        fn free(&mut self, s: &mut Writeback) {
            self.freed.push(s.snapshot)
        }
        fn uploaded(&mut self, _: bool) {}
        fn copied(&mut self, _: &Writeback, _: bool) {
            self.writes += 1;
        }
        fn released(&mut self, _: &Semaphore) {
            self.published += 1;
        }
        fn timeout(
            &mut self,
            _: u64,
            s: &Semaphore,
            _: &[u32; 4],
            _: u32,
            _: &Channel,
            acquire: bool,
        ) {
            assert!(acquire);
            self.reports.push(s.acq_ch);
        }
    }
    impl Submission for Io {
        fn lookup(&self, va: u64, n: u64, destination: bool) -> i32 {
            if destination && self.read_only {
                return -13;
            }
            if va.checked_add(n).is_some() {
                0
            } else {
                -22
            }
        }
        fn deadline(&self) -> usize {
            110
        }
        fn upload(&mut self, va: u64, _: u32) -> Result<(), Failure> {
            mapped_copy(|_| {
                if self.lost {
                    return -2;
                }
                self.trace.push((va, true));
                0
            })
        }
        fn refresh(&mut self, va: u64, n: u32, _: &Writeback) -> Result<(), Failure> {
            self.refreshes.push((va, n));
            self.trace.push((va, true));
            Ok(())
        }
        fn snapshot(&mut self, _: u64, _: u32, _: u64, _: u64) -> Result<*mut u8, Failure> {
            panic!("unexpected pin")
        }
    }

    struct Tables {
        slots: Box<[Semaphore; SEMAPHORES]>,
        ranges: [Writeback; SLOTS],
        gaps: [wb::Gap; SLOTS + 1],
        seq: u32,
        order: Schedule,
    }
    impl Tables {
        fn new() -> Self {
            let (slots, order) = sem::tests::release_fixture();
            Self {
                slots,
                order,
                ranges: core::array::from_fn(|_| Writeback::default()),
                gaps: [wb::Gap::default(); SLOTS + 1],
                seq: 0,
            }
        }
        fn tracker(&mut self, want: u64, op: u32) -> Tracking<'_> {
            Tracking {
                sem: &mut self.slots,
                wb: &mut self.ranges,
                gaps: &mut self.gaps,
                seq: &mut self.seq,
                want,
                width: 4,
                op,
                channel: 8,
                batch: 0,
            }
        }
        fn complete(&mut self, io: &mut Io) -> (bool, bool, i32) {
            self.complete_since(io, io.now())
        }
        fn complete_since(&mut self, io: &mut Io, started: usize) -> (bool, bool, i32) {
            let mut pass = Pass {
                io,
                hz: 250,
                retry: 1250,
                interval: 13,
                batch: 0,
                host_failure: false,
                open: false,
                done: false,
            };
            pass.run(
                &mut Completion {
                    channels: &core::array::from_fn(|_| Channel::default()),
                    order: &mut self.order,
                    slots: &mut self.slots,
                    ranges: &mut self.ranges,
                    due: &mut [0; SLOTS],
                    history: &mut [History::default(); HISTORY],
                    next: &mut 0,
                    buffer: &mut [0; RESULT_WORDS],
                    latest: self.seq,
                },
                started,
            );
            pass.io.rejected = pass.client_rejection();
            (pass.done, pass.open, pass.batch)
        }
    }

    // Drive the pump's captured write and release through real tracking and
    // completion. Only the hardware samples and memory transfers are modeled.
    pub(crate) struct Handoff {
        state: Tables,
        io: Io,
    }

    impl Handoff {
        pub(crate) fn new(base: u64, bytes: u32, snapshot: &mut [u8]) -> Self {
            Self::pin(base, bytes, snapshot, 0, 0x8109)
        }

        pub(crate) fn pin(
            base: u64,
            bytes: u32,
            snapshot: &mut [u8],
            channel: u8,
            prior: u32,
        ) -> Self {
            let mut state = Tables::new();
            assert_eq!(snapshot.len(), bytes as usize);
            state.seq = prior;
            state.ranges[0].attach_snapshot(snapshot.as_mut_ptr(), bytes, 1);
            wb::wb_register(
                &mut state.ranges,
                0,
                base,
                bytes,
                channel,
                &mut state.seq,
                110,
            );
            Self {
                state,
                io: Io::default(),
            }
        }

        pub(crate) fn reservation(&mut self) -> &mut Writeback {
            &mut self.state.ranges[0]
        }

        pub(crate) fn release_slot(&mut self, va: u64) -> &mut Semaphore {
            self.state
                .slots
                .iter_mut()
                .find(|s| s.used && s.va == va)
                .unwrap()
        }

        pub(crate) fn read_source(
            &mut self,
            channel: u8,
            va: u64,
            n: u64,
            expected: &[(u64, bool)],
        ) {
            self.io.trace.clear();
            let refreshed = self.io.refreshes.len();
            let mut q = self.state.tracker(0, 0);
            q.channel = channel;
            q.track_range(&mut self.io, va, n, READ, None).unwrap();
            // A pin, live or parked, refreshes; elsewhere one gap uploads.
            assert_eq!(self.io.trace, expected);
            if !expected.is_empty() && self.io.refreshes.len() == refreshed {
                assert_eq!((q.gaps[0].offset, q.gaps[0].bytes), (0, n as u32));
            }
        }

        pub(crate) fn submit(
            &mut self,
            channel: u8,
            prior: u32,
            target: u32,
            ranges: &[(u64, u64, i32)],
        ) {
            self.io.host = prior;
            let mut q = self.state.tracker(target.into(), 0);
            q.channel = channel;
            for &(va, n, dir) in ranges {
                if dir & WRITE != 0 {
                    q.track_range(&mut self.io, va, n, dir, None).unwrap();
                }
            }
        }

        pub(crate) fn sample(&mut self, gpu: u32, expected: &[(u64, bool)]) {
            self.io.sample = gpu;
            self.io.trace.clear();
            assert_eq!(self.state.complete(&mut self.io).2, 0);
            assert_eq!(self.io.trace, expected);
        }

        pub(crate) fn check_drained(&self, snapshot: &mut [u8], copies: usize, published: usize) {
            assert_eq!(self.io.writes, copies);
            assert_eq!(self.io.published, published);
            // A completed whole pin parks its snapshot as the GPU image.
            let ptr = snapshot.as_mut_ptr();
            let parked = self.state.ranges.iter().filter(|w| w.parked()).count();
            assert_eq!(parked + self.io.freed.len(), 1);
            assert!(self.io.freed == [ptr] || self.state.ranges.iter().any(|w| w.snapshot == ptr));
            assert!(self.state.ranges.iter().all(|w| !w.used));
        }
    }

    #[test]
    fn missing_guard_stops_before_timed_copy() {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(7, 0);
        q.track_range(&mut io, 4096, 4, WRITE, None).unwrap();
        q.track_range(&mut io, 8192, 4, RELEASE_BIT, None).unwrap();
        io.trace.clear();
        io.lost = true;
        assert_eq!(storage.complete(&mut io), (false, false, -116));
        assert_eq!(io.trace, [(8192, false)]);
        assert!(storage.ranges[0].used);
        assert!(storage.slots.iter().any(|s| s.open_release().is_some()));
    }

    #[test]
    fn partial_unmap_completes_both_live_fragments_before_release() {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let base = 0x7f71600000;
        let release = 0x20140ff30;
        let mut bytes = vec![7u8; 12288];
        let ptr = bytes.as_mut_ptr();
        let mut q = storage.tracker(7, 0);
        q.track_range(&mut io, base, 12288, WRITE, None).unwrap();
        q.wb[0].attach_snapshot(ptr, 12288, 17);
        wb::wb_unmap(q.wb, base + 4096, base + 8192, |_| panic!()).unwrap();
        // Rechecking a live pin must reuse its original upload.
        q.track_range(&mut io, base + 8192, 4096, WRITE, Some((17, 8192)))
            .unwrap();
        q.track_range(&mut io, release, 4, RELEASE_BIT, None)
            .unwrap();
        io.trace.clear();
        io.sample = 7;
        io.failed = Some(base + 8192);
        assert_eq!(storage.complete(&mut io), (false, true, 0));
        assert_eq!(io.published, 0);
        assert!(io.freed.is_empty());
        assert_eq!(storage.ranges[1].snapshot, ptr);
        assert_eq!(storage.ranges[1].view, ptr.wrapping_add(8192));
        io.failed = None;
        io.trace.clear();
        assert_eq!(storage.complete(&mut io), (true, false, 0));
        assert_eq!(
            io.trace,
            [(release, false), (base + 8192, true), (release, true)]
        );
        assert_eq!(io.published, 1);
        assert_eq!(io.freed, [ptr]);
    }

    #[test]
    fn reused_destination_guards_both_releases_across_wrap() {
        let base = 0x7f71600000;
        let first = 0x20140ff30;
        let second = first + 16;
        for bytes in [4, 12288] {
            let mut storage = Tables::new();
            storage.seq = u32::MAX - 1;
            let mut io = Io::default();
            let mut q = storage.tracker(7, 0);
            for release in [first, second] {
                q.track_range(&mut io, base, bytes, WRITE, None).unwrap();
                q.track_range(&mut io, release, 4, RELEASE_BIT, None)
                    .unwrap();
            }
            let split = bytes > 4;
            if split {
                wb::wb_unmap(q.wb, base + 4096, base + 8192, |_| panic!()).unwrap();
            }
            let last = if split { base + 8192 } else { base };
            io.trace.clear();
            io.sample = 7;
            io.failed = Some(last);
            assert_eq!(storage.complete(&mut io), (false, true, 0));
            assert_eq!(io.published, 0);
            io.failed = Some(second);
            io.trace.clear();
            assert_eq!(storage.complete(&mut io), (true, true, 0));
            assert_eq!(io.published, 1);
            assert!(io
                .trace
                .ends_with(&[(last, true), (first, true), (second, false)]));
            let count = if split { 2 } else { 1 };
            assert!(storage.ranges[..count]
                .iter()
                .all(|s| s.used && !s.lingering));
            io.failed = None;
            io.trace.clear();
            assert!(storage.complete(&mut io).0);
            assert_eq!(io.published, 2);
            assert!(io.trace.ends_with(&[(last, true), (second, true)]));
            assert!(storage.ranges[..count]
                .iter()
                .all(|s| !s.used || s.lingering));
        }
    }

    pub(crate) fn expired_release(first_host: bool, last_host: bool, data: bool) -> (i32, bool) {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(7, 0);
        let release = 0x20140ff30;
        if data {
            q.track_range(&mut io, 4096, 64, WRITE, None).unwrap();
        }
        q.track_range(&mut io, release, 4, RELEASE_BIT, None)
            .unwrap();
        io.sample = 7;
        let addr = if data { 4096 } else { release };
        for (clock, host) in [(0, first_host), (1249, first_host), (1250, last_host)] {
            io.clock = clock;
            io.failed_store = host.then_some(addr);
            io.failed = (!host).then_some(addr);
            let (done, open, rc) = storage.complete(&mut io);
            assert!(!done && open);
            assert_eq!(io.published, 0);
            if clock == 1250 {
                return (rc, io.rejected);
            }
            assert_eq!((rc, io.rejected), (0, false));
        }
        unreachable!()
    }

    #[test]
    fn host_failure_on_a_wait_or_late_store_only_rejects_at_expiry() {
        for wait in [false, true] {
            let mut storage = if wait { strata_waits(5) } else { Tables::new() };
            let mut io = Io::default();
            if wait {
                io.failed = Some(0x20140fff0);
            } else {
                storage
                    .tracker(7, 0)
                    .track_range(&mut io, 4096, 4, WRITE, None)
                    .unwrap();
                io.clock = 11;
                assert!(storage.complete(&mut io).0);
                assert!(storage.ranges[0].lingering);
                io.clock += 500;
                io.sample = 1;
                io.failed_store = Some(4096);
            }
            assert_eq!(storage.complete(&mut io).2, 0);
            assert!(!io.rejected);
            io.clock += 1250;
            assert_eq!(storage.complete(&mut io).2, -5);
            assert!(io.rejected);
        }
    }

    #[test]
    fn wrapped_data_retry_publishes_two_releases_once_in_order() {
        let first = 0x20140ff30;
        let second = first + 16;
        for fault in [0, 1, 2] {
            let mut storage = Tables::new();
            storage.seq = u32::MAX - 1;
            let mut io = Io::default();
            let mut q = storage.tracker(7, 0);
            q.track_range(&mut io, 4096, 64, WRITE, None).unwrap();
            for addr in [first, second] {
                q.track_range(&mut io, addr, 4, RELEASE_BIT, None).unwrap();
            }
            assert_eq!((q.wb[0].seq, q.sem[0].seq, q.sem[1].seq), (u32::MAX, 0, 1));
            io.trace.clear();
            io.sample = 7;
            match fault {
                0 => io.failed = Some(first),
                1 => io.failed = Some(4096),
                _ => io.failed_store = Some(first),
            }
            assert_eq!(storage.complete(&mut io), (false, true, 0));
            assert_eq!((io.published, io.writes), (0, usize::from(fault == 2)));
            assert!(!io.trace.iter().any(|&(va, _)| va == second));
            assert!(storage.slots[0].release && storage.slots[1].release);
            assert_eq!(storage.slots[0].last, [0; 4]);
            io.failed = None;
            io.failed_store = None;
            io.trace.clear();
            assert_eq!(storage.complete(&mut io), (true, false, 0));
            assert_eq!((io.published, io.writes), (2, 1));
            assert!(io
                .trace
                .ends_with(&[(first, true), (second, false), (second, true)]));
            assert_eq!(storage.complete(&mut io), (false, false, 0));
            assert_eq!((io.published, io.writes), (2, 1));
        }
    }

    #[test]
    fn split_upload_reuses_covered_tail_only_on_its_channel() {
        let base = 0x200000000;
        let tail = base + u64::from(LIMIT);
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(7, 0);
        q.track_range(&mut io, tail, 4096, WRITE, None).unwrap();
        q.track_range(&mut io, base, u64::from(LIMIT) + 4096, READ | WRITE, None)
            .unwrap();
        assert_eq!(io.trace, [(base, true)]);
        assert_eq!((q.wb[0].va, q.wb[0].bytes, q.wb[0].seq), (tail, 4096, 3));
        assert_eq!((q.wb[1].va, q.wb[1].bytes, q.wb[1].seq), (base, LIMIT, 2));
        assert!(!q.wb[2].used);
    }

    #[test]
    fn rejected_dependencies_leave_the_entire_range_untouched() {
        let mut storage = Tables::new();
        let mut io = Io {
            host: 11,
            ..Default::default()
        };
        let mut q = storage.tracker(7, 0);
        let base = 0x200000000;
        let size = u64::from(LIMIT) + 4096;
        q.track_range(&mut io, base + u64::from(LIMIT), 4096, WRITE, None)
            .unwrap();
        q.channel = 12;
        assert_eq!(
            q.track_range(&mut io, base, size, READ | WRITE, None),
            Err(Reject(-16))
        );
        assert!(io.trace.is_empty() && !q.wb[1].used);
        assert_eq!((*q.seq, q.wb[0].ch), (1, 8));
        for s in &mut q.wb[..SLOTS - 1] {
            s.used = true;
            s.va = 4096;
            s.bytes = 4;
        }
        assert_eq!(
            q.track_range(&mut io, base, size, READ | WRITE, None),
            Err(Reject(-28))
        );
        assert!(io.trace.is_empty() && !q.wb[SLOTS - 1].used);
        q.wb[SLOTS - 1].used = true;
        assert_eq!(
            q.track_range(&mut io, base, 4096, READ | WRITE, None),
            Err(Reject(-28))
        );
        assert!(io.trace.is_empty());
    }
    fn strata_waits(deadline: usize) -> Tables {
        let mut storage = Tables::new();
        // Put a different address between the two recorded waits.
        for (root, ch, want, until) in [(0, 12, 0xe7, 5), (1, 1, 0xe7, 5), (0, 8, 0xe8, deadline)] {
            storage.slots[root].va = 0x20140fff0 - 16 * root as u64;
            storage.slots[root].bytes = 4;
            assert_eq!(
                sem::sem_bind(
                    &mut storage.slots,
                    root as u32,
                    false,
                    true,
                    ch,
                    want,
                    4,
                    3,
                    &mut storage.seq,
                    until
                ),
                0
            );
        }
        storage
    }

    #[test]
    fn interleaved_shared_waits_sample_once_and_retire_independently() {
        let mut storage = strata_waits(5);
        let mut io = Io {
            sample: 0xe7,
            ..Default::default()
        };
        assert_eq!(storage.complete(&mut io), (false, true, 0));
        assert_eq!(io.reports, [8]);
        assert_eq!(storage.slots[2].open_acquire(), Some(8));
        assert_eq!(storage.slots[0].open_acquire(), None);
        assert_eq!(storage.slots[1].open_acquire(), None);
        for va in [0x20140fff0, 0x20140ffe0] {
            assert_eq!(io.trace.iter().filter(|&&(addr, _)| addr == va).count(), 2);
        }
    }

    #[test]
    fn completion_shares_interval_and_preserves_progress_under_continuous_submission() {
        for (elapsed, split) in [(0, false), (10, false), (11, true), (13, true), (100, true)] {
            let mut storage = strata_waits(5);
            let mut io = Io {
                sample: 0xe8,
                read_ticks: 1,
                ..Default::default()
            };
            let started = io.now() - elapsed;
            let (_, open, rc) = storage.complete_since(&mut io, started);
            assert_eq!((open, rc), (split, 0));
            assert_eq!(io.trace.len(), if split { 2 } else { 4 });
            if split {
                let start = io.now() - 100;
                assert_eq!(storage.complete_since(&mut io, start), (false, true, 0));
                assert_eq!(io.trace.len(), 4);
                assert_eq!(storage.complete(&mut io), (false, false, 0));
            }
        }
    }

    #[test]
    fn completion_yield_keeps_shared_waits_together_and_rebuilds_after_unmap() {
        for unmap in [false, true] {
            let mut storage = strata_waits(5);
            let mut io = Io {
                sample: 0xe8,
                read_ticks: 20,
                ..Default::default()
            };
            assert_eq!(storage.complete(&mut io), (false, true, 0));
            assert_eq!(storage.slots[0].open_acquire(), None);
            assert_eq!(storage.slots[2].open_acquire(), None);
            assert_eq!(storage.slots[1].open_acquire(), Some(1));
            assert_eq!(io.trace.len(), 2);
            if unmap {
                sem::sem_forget(&mut storage.slots, 0x20140ffe0, 0x20140ffe4);
            }
            assert_eq!(storage.complete(&mut io), (false, true, 0));
            assert_eq!(io.trace.len(), if unmap { 2 } else { 4 });
            assert_eq!(storage.complete(&mut io), (false, false, 0));
        }
    }

    #[test]
    fn nearby_channel_releases_share_only_the_device_read() {
        let lo = 0x20140ff30;
        let hi = 0x20140ffe0;
        for (first, second, gap, fail) in [
            (hi, lo, false, false),
            (lo, hi, false, false),
            (hi, lo, true, false),
            (hi, lo, false, true),
            (lo, lo + 256, false, false),
        ] {
            let mut storage = Tables::new();
            for (i, va) in [first, second].into_iter().enumerate() {
                let s = &mut storage.slots[i];
                s.va = va;
                s.bytes = 16;
                sem::arm_slot(
                    s,
                    true,
                    false,
                    [1, 12][i],
                    u64::from(va as u32),
                    4,
                    0,
                    &mut storage.seq,
                    1000,
                );
            }
            let mut io = Io {
                address_samples: true,
                gap,
                ..Default::default()
            };
            if fail {
                io.gpu_error = -5;
                storage.complete(&mut io);
                assert_eq!(io.published, 0);
                assert!(storage.slots[0].release && storage.slots[1].release);
                io.trace.clear();
                io.gpu_error = 0;
            }
            assert_eq!(storage.complete(&mut io), (true, false, 0));
            if gap || first.abs_diff(second) >= 256 {
                assert_eq!(
                    io.trace,
                    [
                        (first, false),
                        (first, true),
                        (second, false),
                        (second, true)
                    ]
                );
            } else {
                assert_eq!(io.trace, [(lo, false), (first, true), (second, true)]);
            }
            for s in &storage.slots[..2] {
                assert_eq!(s.last, core::array::from_fn(|i| s.va as u32 + 4 * i as u32));
            }
        }
    }

    #[test]
    fn pending_release_blocks_only_later_samples_on_its_channel() {
        for peer in [1, 12] {
            let mut storage = Tables::new();
            for (i, ch) in [1, peer].into_iter().enumerate() {
                let s = &mut storage.slots[i];
                s.va = 4096 + 16 * i as u64;
                s.bytes = 16;
                sem::arm_slot(s, true, false, ch, 7, 4, 0, &mut storage.seq, 1000);
            }
            storage.slots[0].last = [7; 4];
            let mut io = Io {
                sample: 7,
                ..Default::default()
            };
            storage.complete(&mut io);
            assert!(storage.slots[0].release);
            assert_eq!(storage.slots[1].release, peer == 1);
            if peer == 1 {
                assert_eq!(io.trace, [(4096, false)]);
            } else {
                assert_eq!(io.trace, [(4096, false), (4112, true)]);
            }
        }
    }

    #[test]
    fn completion_yield_services_peers_even_with_a_stuck_first_release() {
        let mut storage = Tables::new();
        let mut io = Io {
            sample: 7,
            read_ticks: 20,
            ..Default::default()
        };
        for (i, ch) in [0, 0, 1, 2].into_iter().enumerate() {
            let s = &mut storage.slots[i];
            s.va = 4096 + 16 * i as u64;
            s.bytes = 4;
            sem::arm_slot(
                s,
                true,
                false,
                ch,
                if ch == 0 { 9 } else { 7 },
                4,
                0,
                &mut storage.seq,
                1000,
            );
        }
        for _ in 0..3 {
            assert!(storage.complete(&mut io).1);
        }
        assert!(storage.slots[0].release && storage.slots[1].release);
        assert!(!storage.slots[2].release && !storage.slots[3].release);
        assert_eq!(storage.order.resume_group, 0);
        assert!(!io.trace.iter().any(|&(va, _)| va == 4112));
    }

    #[test]
    fn completion_yield_drains_ranges_without_replaying_a_copy() {
        let mut storage = Tables::new();
        let mut io = Io {
            read_ticks: 20,
            ..Default::default()
        };
        for i in [0, SLOTS - 1] {
            wb::wb_register(
                &mut storage.ranges,
                i as u32,
                4096 * (i as u64 + 1),
                32,
                0,
                &mut storage.seq,
                5,
            );
        }
        assert_eq!(storage.complete(&mut io), (true, true, 0));
        assert_eq!(io.trace, [(4096, true)]);
        assert_eq!(storage.complete(&mut io), (true, true, 0));
        assert_eq!(storage.complete(&mut io), (false, false, 0));
        assert_eq!(io.trace, [(4096, true), (4096 * SLOTS as u64, true)]);
    }

    #[test]
    fn wait_expiring_during_a_shared_read_requires_a_fresh_sample() {
        let mut storage = strata_waits(101);
        let mut io = Io {
            sample: 0xe8,
            read_ticks: 2,
            ..Default::default()
        };
        assert_eq!(storage.complete(&mut io), (false, true, 0));
        assert_eq!(storage.slots[2].open_acquire(), Some(8));
        assert_eq!(storage.complete(&mut io), (false, false, 0));
        assert_eq!(storage.slots[2].open_acquire(), None);
        assert_eq!(io.trace.len(), 6);
    }

    #[test]
    fn failed_shared_sample_retries_only_due_waits() {
        let mut storage = strata_waits(110);
        let mut io = Io {
            gpu_error: -5,
            ..Default::default()
        };
        assert_eq!(storage.complete(&mut io), (false, true, 0));
        assert_eq!(io.trace.len(), 4);
        io.gpu_error = 0;
        io.sample = 0xe8;
        io.trace.clear();
        assert_eq!(storage.complete(&mut io), (false, true, 0));
        assert_eq!(io.trace.len(), 4);
        assert_eq!(storage.slots[2].open_acquire(), Some(8));
        assert_eq!(storage.slots[0].open_acquire(), None);
        assert!(io.reports.is_empty());
    }

    #[test]
    fn exhausted_shared_wait_does_not_change_the_first_waiter() {
        let mut storage = Tables::new();
        let mut io = Io {
            host: 11,
            ..Default::default()
        };
        let mut q = storage.tracker(0xe8, 3);
        for (i, s) in q.sem.iter_mut().enumerate() {
            s.va = 0x20140fff0 + 16 * i as u64;
            s.bytes = 4;
            arm_slot(s, false, true, 12, 0xe7, 4, 3, q.seq, 110);
        }
        assert_eq!(
            q.track_range(&mut io, 0x20140fff0, 16, READ | ACQUIRE_BIT, None),
            Err(Reject(-28))
        );
        assert!(io.trace.is_empty());
        assert_eq!(
            (q.sem[0].bytes, q.sem[0].last, q.sem[0].open_acquire()),
            (4, [0; 4], Some(12))
        );
        // A free peer slot must survive a failed initial read too.
        q.sem[1].used = false;
        io.failed = Some(0x20140fff0);
        assert_eq!(
            q.track_range(&mut io, 0x20140fff0, 16, READ | ACQUIRE_BIT, None),
            Err(Reject(-5))
        );
        assert_eq!((q.sem[0].bytes, q.sem[1].used), (4, false));
        io.failed = None;
        q.track_range(&mut io, 0x20140fff0, 16, READ | ACQUIRE_BIT, None)
            .unwrap();
        assert_eq!(q.sem[1].open_acquire(), Some(8));
        assert_eq!(q.sem[0].open_acquire(), Some(12));
    }
    #[test]
    fn dependency_lost_after_lookup_cannot_become_device_only() {
        let mut storage = Tables::new();
        let mut io = Io {
            lost: true,
            ..Default::default()
        };
        let mut q = storage.tracker(7, 0);
        for dir in [READ, READ | WRITE, READ | ACQUIRE_BIT, RELEASE_BIT] {
            assert_eq!(
                q.track_range(&mut io, 0x20140fff0, 4, dir, None),
                Err(if dir & (ACQUIRE_BIT | RELEASE_BIT) != 0 {
                    Reject(-116)
                } else {
                    Transfer(-116)
                })
            );
            assert!(!q.sem[0].used && !q.wb[0].used);
            assert_eq!(*q.seq, 0);
        }
    }

    #[test]
    fn read_only_host_dependencies_fail_before_registration_or_sync() {
        let mut storage = Tables::new();
        let mut q = storage.tracker(7, 0);
        let mut io = Io {
            read_only: true,
            ..Default::default()
        };
        for dir in [WRITE, READ | WRITE, READ | ACQUIRE_BIT, RELEASE_BIT] {
            assert_eq!(q.track_range(&mut io, 4096, 4, dir, None), Err(Reject(-13)));
        }
        assert!(io.trace.is_empty() && !q.sem[0].used && !q.wb[0].used);
        assert_eq!(*q.seq, 0);
        q.track_range(&mut io, 4096, 4, READ, None).unwrap();
        assert_eq!(io.trace, [(4096, true)]);
    }

    #[test]
    fn full_size_pin_can_follow_smaller_arguments_with_bounded_total() {
        let mut storage = Tables::new();
        let q = storage.tracker(7, 0);
        // Only accounting is exercised. No snapshot data is accessed.
        let mut byte = 0u8;
        q.wb[0].attach_snapshot(&mut byte, 4_034_560, 17);
        assert!(wb::wb_budget(q.wb, LIMIT, SNAPSHOT_BUDGET));
        q.wb[0].attach_snapshot(&mut byte, LIMIT, 17);
        assert!(wb::wb_budget(q.wb, LIMIT, SNAPSHOT_BUDGET));
        q.wb[0].attach_snapshot(&mut byte, LIMIT + 1, 17);
        assert!(!wb::wb_budget(q.wb, LIMIT, SNAPSHOT_BUDGET));
    }

    #[test]
    fn tracking_limits_and_conflicts_precede_io() {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(7, 0);
        assert_eq!(
            q.track_range(&mut io, 4096, u64::from(LIMIT) + 1, WRITE, Some((4, 0))),
            Err(Reject(-7))
        );
        for i in 0..SLOTS as u64 {
            q.track_range(&mut io, 4096 + 4 * i, 4, WRITE, None)
                .unwrap();
        }
        assert_eq!(
            q.track_range(&mut io, 4096 + 4 * SLOTS as u64, 4, WRITE, None),
            Err(Reject(-28))
        );
        assert_eq!(q.wb[0].va, 4096);
        for i in 0..SEMAPHORES as u64 {
            q.track_range(&mut io, 8192 + 4 * i, 4, RELEASE_BIT, None)
                .unwrap();
        }
        io.trace.clear();
        assert_eq!(
            q.track_range(&mut io, 8192 + 4 * SEMAPHORES as u64, 4, RELEASE_BIT, None),
            Err(Reject(-28))
        );
        q.channel = 12;
        assert_eq!(
            q.track_range(&mut io, 8192, 16, RELEASE_BIT, None),
            Err(Reject(-16))
        );
        assert_eq!((q.sem[0].bytes, q.sem[0].ch), (4, 8));
        assert!(io.trace.is_empty());
    }
    #[test]
    fn guarded_spans_retry_before_publication_without_blocking_a_peer() {
        for stride in [4, 5008] {
            let mut storage = Tables::new();
            let slots = &mut storage.slots;
            storage.seq = 2;
            for (i, va) in [(0, 0x20140ff30), (1, 0x20140ff40)] {
                slots[i].va = va;
                slots[i].bytes = 4;
                arm_slot(
                    &mut slots[i],
                    true,
                    false,
                    i as u8,
                    7,
                    4,
                    0,
                    &mut storage.seq,
                    110,
                );
            }
            let ranges = &mut storage.ranges;
            for (i, s) in ranges[..2].iter_mut().enumerate() {
                s.used = true;
                s.va = 4096 + stride * i as u64;
                s.bytes = 4;
                s.seq = i as u32 + 1;
                s.until = 110;
            }
            let mut io = Io {
                failed: Some(4096),
                sample: 7,
                ..Default::default()
            };
            assert_eq!(storage.complete(&mut io), (true, true, 0));
            assert!(storage.slots[0].release && !storage.slots[1].release);
            assert_eq!(
                io.trace,
                [
                    (0x20140ff30, false),
                    (4096, false),
                    (0x20140ff40, false),
                    (0x20140ff40, true)
                ]
            );
            io.failed = None;
            io.trace.clear();
            assert_eq!(storage.complete(&mut io), (true, true, 0));
            assert_eq!(
                io.trace,
                [
                    (0x20140ff30, false),
                    (4096, false),
                    (4096, true),
                    (4096 + stride, true),
                    (0x20140ff30, true)
                ]
            );
            assert_eq!((io.writes, io.published), (2, 2));
            assert!(!storage.slots[0].release);
        }
    }
    #[test]
    fn pending_release_excludes_uploads_and_producers_in_either_order() {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(6, 3);
        let base = 0x201438000;
        let addr = base + 0x7c44;
        q.track_range(&mut io, addr, 16, RELEASE_BIT, None).unwrap();
        q.channel = 1;
        io.trace.clear();
        for (start, n, dir) in [
            (addr + 4, 4, RELEASE_BIT),
            (addr - 4, 8, READ | ACQUIRE_BIT),
            (base, 0x8000, WRITE),
            (addr + 12, 8, READ | WRITE),
        ] {
            assert_eq!(
                q.track_range(&mut io, start, n, dir, None),
                Err(Reject(-16))
            );
        }
        assert_eq!(*q.seq, 1);
        assert!(io.trace.is_empty());
        q.track_range(&mut io, addr - 4, 24, READ, None).unwrap();
        assert_eq!(io.trace, [(addr - 4, true), (addr + 16, true)]);
        assert_eq!((q.gaps[0].bytes, q.gaps[1].bytes), (4, 4));
        q.track_range(&mut io, addr + 16, 4, WRITE, None).unwrap();
        io.trace.clear();
        assert_eq!(
            q.track_range(&mut io, addr + 16, 4, RELEASE_BIT, None),
            Err(Reject(-16))
        );
        assert!(io.trace.is_empty());
    }

    #[test]
    fn release_growth_and_split_tail_fail_before_any_upload() {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(7, 3);
        let base = 4096;
        let tail = base + u64::from(LIMIT);
        q.track_range(&mut io, tail, 4, RELEASE_BIT, None).unwrap();
        q.track_range(&mut io, tail + 8, 4, RELEASE_BIT, None)
            .unwrap();
        io.trace.clear();
        for dir in [RELEASE_BIT, READ | ACQUIRE_BIT] {
            assert_eq!(
                q.track_range(&mut io, tail, 16, dir, None),
                Err(Reject(-16))
            );
        }
        assert_eq!(
            q.track_range(&mut io, base, tail, READ | WRITE, None),
            Err(Reject(-16))
        );
        assert_eq!((q.sem[0].bytes, *q.seq), (4, 2));
        assert!(io.trace.is_empty());
    }

    #[test]
    fn guarded_inline_copy_updates_wait_snapshot_only_after_host_store() {
        let addr = 0x20143fc44;
        for (host, fail) in [(5, false), (6, false), (0, true)] {
            let mut storage = Tables::new();
            let mut io = Io::default();
            let mut q = storage.tracker(6, 3);
            q.track_range(&mut io, addr, 4, WRITE, None).unwrap();
            q.track_range(&mut io, addr, 4, READ | ACQUIRE_BIT, None)
                .unwrap();
            q.want = 5;
            q.track_range(&mut io, 8192, 4, RELEASE_BIT, None).unwrap();
            io.trace.clear();
            io.host = host;
            io.sample = 5;
            io.failed_store = fail.then_some(addr);
            storage.complete(&mut io);
            let slot = &storage.slots[0];
            assert_eq!(slot.open_acquire(), Some(8));
            // An unchanged mirror needs only the guarded read and the host
            // comparison. A CPU store after publication must win the race.
            assert_eq!(slot.last[0], host);
            if !fail && host == 5 {
                assert_eq!(
                    io.trace
                        .iter()
                        .filter(|&&(va, write)| va == addr && !write)
                        .count(),
                    2
                );
            }
        }
    }

    #[test]
    fn pending_copy_defers_partial_sync_but_preserves_inline_handshake() {
        let mut storage = Tables::new();
        let mut io = Io {
            host: 6,
            sample: 5,
            ..Default::default()
        };
        let addr = 0x20143fc44;
        let mut q = storage.tracker(6, 3);
        q.track_range(&mut io, 0x201438000, 0x8000, WRITE, None)
            .unwrap();
        q.channel = 1;
        q.track_range(&mut io, addr, 4, READ | ACQUIRE_BIT, None)
            .unwrap();
        storage.complete(&mut io);
        assert!(io.trace.is_empty());
        assert_eq!(storage.slots[0].open_acquire(), Some(1));

        let mut storage = Tables::new();
        let mut q = storage.tracker(6, 3);
        q.channel = 1;
        q.track_range(&mut io, addr, 4, WRITE, None).unwrap();
        q.track_range(&mut io, addr, 4, READ | ACQUIRE_BIT, None)
            .unwrap();
        assert_eq!(q.sem[0].last[0], 5);
        storage.complete(&mut io);
        assert_eq!(storage.slots[0].last[0], 6);
    }

    #[test]
    fn exact_peer_wait_cannot_publish_until_writer_joins() {
        let mut storage = Tables::new();
        let mut io = Io {
            host: 6,
            sample: 5,
            ..Default::default()
        };
        let mut q = storage.tracker(6, 3);
        q.track_range(&mut io, 4096, 4, WRITE, None).unwrap();
        q.channel = 1;
        q.track_range(&mut io, 4096, 4, READ | ACQUIRE_BIT, None)
            .unwrap();
        storage.complete(&mut io);
        assert!(io.trace.is_empty());
        let mut q = storage.tracker(6, 3);
        q.track_range(&mut io, 4096, 4, READ | ACQUIRE_BIT, None)
            .unwrap();
        assert_eq!(q.sem[0].last[0], 5);
        storage.complete(&mut io);
        assert_eq!(storage.slots[0].last[0], 6);
    }

    #[test]
    fn release_replaces_watch_only_after_success() {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(6, 3);
        q.track_range(&mut io, 4096, 4, WRITE, None).unwrap();
        q.wb[0].lingering = true;
        q.wb[0].retry.pending = true;
        assert_eq!(
            q.track_range(&mut io, 4096, 4, RELEASE_BIT, None),
            Err(Reject(-16))
        );
        assert!(io.trace.is_empty());
        q.wb[0].retry.pending = false;
        io.failed = Some(4096);
        assert_eq!(
            q.track_range(&mut io, 4096, 4, RELEASE_BIT, None),
            Err(Reject(-5))
        );
        assert!(q.wb[0].used);
        io.failed = None;
        q.track_range(&mut io, 4096, 4, RELEASE_BIT, None).unwrap();
        assert!(!q.wb[0].used);
    }

    #[test]
    fn fragmented_release_gaps_fail_before_upload() {
        let mut storage = Tables::new();
        let mut io = Io::default();
        let mut q = storage.tracker(6, 3);
        for i in 0..=SLOTS {
            q.track_range(&mut io, 4100 + 8 * i as u64, 4, RELEASE_BIT, None)
                .unwrap();
        }
        io.trace.clear();
        assert_eq!(
            q.track_range(&mut io, 4096, 2060, READ, None),
            Err(Reject(-16))
        );
        assert!(io.trace.is_empty());
    }

    #[test]
    fn snapshot_failure_preserves_origin_and_releases_only_owned_storage() {
        let ptr = core::ptr::dangling_mut::<u8>();
        for (buf, host, usb, expected, calls) in [
            (core::ptr::null_mut(), 0, 0, Err(Reject(-12)), (0, 0, 0)),
            (ptr, -2, 0, Err(Reject(-116)), (1, 0, 1)),
            (ptr, -5, 0, Err(Reject(-5)), (1, 0, 1)),
            (ptr, 0, -5, Err(Transfer(-5)), (1, 1, 1)),
            (ptr, 0, -12, Err(Transfer(-12)), (1, 1, 1)),
            (ptr, 0, 0, Ok(ptr), (1, 1, 0)),
        ] {
            let mut observed = (0, 0, 0);
            let result = capture_snapshot(
                buf,
                |_| {
                    observed.0 += 1;
                    host
                },
                |_, _| {
                    observed.1 += 1;
                    usb
                },
                |p| {
                    assert_eq!(p, ptr);
                    observed.2 += 1;
                },
            );
            assert_eq!(result, expected);
            assert_eq!(observed, calls);
        }
    }

    #[test]
    fn failed_semaphore_samples_do_not_advance_the_snapshot() {
        let mut s = Semaphore::default();
        s.bytes = 4;
        let mut io = Io {
            host: 5,
            sample: 7,
            failed: Some(0),
            ..Default::default()
        };
        assert_eq!(
            sync_semaphore(&mut io, core::slice::from_mut(&mut s), 0, None, true, &[]),
            Err(Reject(-5))
        );
        assert_eq!(s.last[0], 0);
        io.failed = None;
        io.failed_store = Some(0);
        assert_eq!(
            sync_semaphore(&mut io, core::slice::from_mut(&mut s), 0, None, true, &[]),
            Err(Transfer(-5))
        );
        assert_eq!(s.last[0], 0);
        io.failed_store = None;
        io.lost = true;
        let mut sample = WaitSample::default();
        sample.begin(&mut io, core::slice::from_mut(&mut s), 0, &[]);
        assert_eq!(sample.observe(&mut io, &mut s, true), -2);
        io.lost = false;
        assert_eq!(
            sync_semaphore(&mut io, core::slice::from_mut(&mut s), 0, None, true, &[]),
            Ok(())
        );
        assert_eq!(s.last[0], 5);
    }

    // [O] Recorded from a CUDA application on the dock: channel 1 passed a pointer into a
    // 2 MiB pin, then released 0x5cd4 at 0x20140ffe0. Later work released
    // up to 0x6182. The GPU showed 0x5f51 when channel 9 read the 31040-byte
    // option mask from that pin. The read was skipped and the GPU used the
    // previous mask. Payloads in between are modeled as one release.
    const TRACED_PIN: u64 = 0x7dd7c00000;
    const TRACED_RELEASE: u64 = 0x20140ffe0;
    const TRACED_MASK: u64 = 0x7dd7dd7200;

    fn traced_handoff(snapshot: &mut [u8], later: u32) -> Handoff {
        let mut q = Handoff::pin(TRACED_PIN, 0x200000, snapshot, 1, 121391);
        let release = [(TRACED_RELEASE, 16, WRITE | RELEASE_BIT)];
        q.submit(1, 0x5cd3, 0x5cd4, &release);
        q.submit(1, 0x5cd3, later, &release);
        q
    }

    #[test]
    fn traced_pin_retires_once_gpu_passes_its_release_and_mask_uploads() {
        let mut snapshot = vec![0; 0x200000];
        let mut q = traced_handoff(&mut snapshot, 0x6182);
        q.sample(
            0x5f51,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        assert!(!q.reservation().used);
        q.read_source(9, TRACED_MASK, 0x7940, &[(TRACED_MASK, true)]);
        q.sample(0x6182, &[(TRACED_RELEASE, false), (TRACED_RELEASE, true)]);
        q.check_drained(&mut snapshot, 1, 2);
    }

    #[test]
    fn intermediate_payload_before_the_pin_release_keeps_the_pin() {
        let mut snapshot = vec![0; 0x200000];
        let mut q = traced_handoff(&mut snapshot, 0x6182);
        // The GPU has not reached the release that follows the pin.
        q.sample(0x5cd3, &[(TRACED_RELEASE, false)]);
        assert!(q.reservation().used);
        // The live pin still receives the CPU stores in the mask.
        q.read_source(9, TRACED_MASK, 0x7940, &[(TRACED_MASK, true)]);
        assert_eq!(q.io.refreshes, [(TRACED_MASK, 0x7940)]);
    }

    #[test]
    fn reads_and_launches_refresh_live_and_parked_pins() {
        let mut snapshot = vec![0; 0x200000];
        let mut q = traced_handoff(&mut snapshot, 0x6182);
        // An unaligned read rounds to whole words inside the pin.
        q.read_source(2, TRACED_PIN + 0x23001, 6, &[(TRACED_PIN + 0x23000, true)]);
        // A launch that reuses the pin may read any byte of it.
        let mut t = q.state.tracker(0, 0);
        t.channel = 1;
        t.track_range(&mut q.io, TRACED_PIN, 0x200000, WRITE, Some((1, 0)))
            .unwrap();
        // A write-only copy destination needs no CPU bytes.
        t.track_range(&mut q.io, TRACED_PIN, 0x200000, WRITE, None)
            .unwrap();
        assert_eq!(
            q.io.refreshes,
            [(TRACED_PIN + 0x23000, 8), (TRACED_PIN, 0x200000)]
        );
        // The relaunch needs a release after it.
        q.sample(
            0x6182,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        assert!(q.reservation().used);
        q.submit(
            1,
            0x6182,
            0x6183,
            &[(TRACED_RELEASE, 16, WRITE | RELEASE_BIT)],
        );
        q.sample(
            0x6183,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        // Retired, the pin keeps its snapshot as the GPU image. A read
        // inside it uploads only CPU changes against that image.
        assert!(q.reservation().parked());
        q.io.refreshes.clear();
        q.read_source(9, TRACED_MASK, 0x7940, &[(TRACED_MASK, true)]);
        assert_eq!(q.io.refreshes, [(TRACED_MASK, 0x7940)]);
        // A new launch takes the image back without a new snapshot
        // (the mock refuses one) and refreshes the whole mapping.
        let mut t = q.state.tracker(0, 0);
        t.channel = 1;
        t.track_range(&mut q.io, TRACED_PIN, 0x200000, WRITE, Some((1, 0)))
            .unwrap();
        assert_eq!(q.io.refreshes[1], (TRACED_PIN, 0x200000));
        assert!(q.reservation().used && q.reservation().snapshot == snapshot.as_mut_ptr());
        // Another GPU writer inside a parked pin drops the image.
        q.submit(
            1,
            0x6183,
            0x6184,
            &[(TRACED_RELEASE, 16, WRITE | RELEASE_BIT)],
        );
        q.sample(
            0x6184,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        assert!(q.reservation().parked());
        let mut t = q.state.tracker(0, 0);
        t.channel = 13;
        t.track_range(&mut q.io, TRACED_MASK, 0x100, WRITE, None)
            .unwrap();
        assert_eq!(q.io.freed, [snapshot.as_mut_ptr()]);
        assert!(!q.reservation().parked());
    }

    #[test]
    fn one_whole_refresh_serves_each_submission_batch() {
        // Strata decoded about ten launches of one live pin per GP_PUT
        // read. Each repeated the whole compare before batches existed.
        let mut snapshot = vec![0; 0x200000];
        let mut q = traced_handoff(&mut snapshot, 0x6182);
        let launch = |q: &mut Handoff, batch: u32| {
            let mut t = q.state.tracker(0, 0);
            (t.channel, t.batch) = (1, batch);
            t.track_range(&mut q.io, TRACED_PIN, 0x200000, WRITE, Some((1, 0)))
                .unwrap();
            t.track_range(&mut q.io, TRACED_MASK, 0x7940, READ, None)
                .unwrap();
        };
        for batch in [5, 5, 5, 6, 6] {
            launch(&mut q, batch);
        }
        let whole = (TRACED_PIN, 0x200000);
        assert_eq!(q.io.refreshes, [whole, whole]);
        // Batch 0 means unknown: always refresh.
        launch(&mut q, 0);
        assert_eq!(q.io.refreshes[2..], [whole, (TRACED_MASK, 0x7940)]);
    }

    #[test]
    fn unordered_payloads_wait_for_the_final_release() {
        let mut snapshot = vec![0; 0x200000];
        // A smaller second payload breaks the order. An intermediate value
        // no longer proves which release the GPU executed.
        let mut q = traced_handoff(&mut snapshot, 0x5c00);
        q.sample(
            0x5f51,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        assert!(q.reservation().used);
        q.sample(
            0x5c00,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        assert!(!q.reservation().used);
    }

    #[test]
    fn registration_after_the_cover_needs_a_later_release() {
        let mut snapshot = vec![0; 0x200000];
        let mut q = Handoff::pin(TRACED_PIN, 0x200000, &mut snapshot, 1, 121391);
        let release = [(TRACED_RELEASE, 16, WRITE | RELEASE_BIT)];
        q.submit(1, 0x5cd3, 0x5cd4, &release);
        // The same pin is written again before the next release.
        q.submit(1, 0x5cd3, 0x5cd4, &[(TRACED_PIN, 0x200000, WRITE)]);
        q.submit(1, 0x5cd3, 0x5cd5, &release);
        q.submit(1, 0x5cd3, 0x5cd6, &release);
        q.sample(
            0x5cd4,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        assert!(q.reservation().used);
        q.sample(
            0x5cd5,
            &[
                (TRACED_RELEASE, false),
                (TRACED_PIN, true),
                (TRACED_RELEASE, true),
            ],
        );
        assert!(!q.reservation().used);
    }

    #[test]
    fn ordered_runs_compare_in_the_payload_width() {
        let mut slots: Box<[Semaphore; sem::SEMAPHORES]> =
            Box::new(core::array::from_fn(|_| Semaphore::default()));
        let s = &mut slots[0];
        s.last = [u32::MAX - 1, 0, 0, 0];
        let mut seq = 40;
        for want in [u64::from(u32::MAX), 0, 1] {
            sem::arm_slot(s, true, false, 1, want, 4, 0, &mut seq, 0);
        }
        // Base u32::MAX - 1, then MAX, 0, 1 across the 32-bit wrap.
        let at = |v: u32| [v, 0, 0, 0];
        assert!(s.passed(41, u64::from(u32::MAX), 4, &at(0)));
        assert!(s.passed(42, 0, 4, &at(0)));
        assert!(!s.passed(43, 1, 4, &at(0)));
        assert!(!s.passed(41, u64::from(u32::MAX), 4, &at(u32::MAX - 1)));
        // A value beyond the last armed payload is not from this run.
        assert!(!s.passed(41, u64::from(u32::MAX), 4, &at(2)));
        // Width and sequence must belong to the run.
        assert!(!s.passed(41, u64::from(u32::MAX), 8, &at(0)));
        assert!(!s.passed(40, u64::from(u32::MAX), 4, &at(0)));
        assert!(!s.passed(44, 1, 4, &at(1)));
    }
}
