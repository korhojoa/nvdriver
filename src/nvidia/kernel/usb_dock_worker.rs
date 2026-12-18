//! A pass runs under the probe lock. Never wait for RM while holding
//! that lock, and never retry a submission after uncertain transport I/O.
use super::usb_dock_layout::{Map, Registry};
use core::ffi::c_void;
type Ptr = *mut c_void;

// Polls run under routes_lock alone. Queue storage and mutable owner
// fields cannot be borrowed here.
#[repr(C)]
#[derive(Default)]
struct PollRoute {
    pump: Ptr,
    client: u32,
    error: i32,
    rung: bool,
    local: bool,
    doorbell: bool,
}

fn poll_routes<K>(
    client: u32,
    routes: impl Iterator<Item = (K, PollRoute)>,
    mut schedule: impl FnMut(K),
) -> i32 {
    let mut first = 0;
    for (key, route) in routes {
        if !route.local || route.doorbell || route.client != client {
            continue;
        }
        if route.error == 0 {
            schedule(key);
        } else if first == 0 {
            first = route.error;
        }
    }
    first
}

const REARM_LIMIT: usize = 8;

// A busy prefix must not starve other clients. Resume at the first
// deferred mapping and wrap once. Only an ordinal survives unlock, so
// removing or reusing a mapping cannot leave a dangling cursor.
fn collect_bells<K, I: Iterator<Item = (K, PollRoute)>>(
    pump: Ptr,
    cursor: &mut usize,
    routes: impl Fn() -> I,
    mut take: impl FnMut(usize, K),
    mut defer: impl FnMut(K),
) -> usize {
    let start = core::mem::take(cursor);
    let mut count = 0;
    for (index, (key, route)) in routes()
        .enumerate()
        .skip(start)
        .chain(routes().enumerate().take(start))
    {
        if route.pump != pump || route.error != 0 || !route.doorbell || !route.rung {
            continue;
        }
        if count == REARM_LIMIT {
            *cursor = index;
            defer(key);
            break;
        }
        take(count, key);
        count += 1;
    }
    count
}

impl Map {
    fn queue_error(&self) -> i32 {
        if self.owner_error != 0 {
            self.owner_error
        } else {
            self.file_error
        }
    }
}

// The debug parameter supplies only a VA. Resolve it once under both
// locks. Never guess which GPU or process owns an ambiguous address.
// A zero write cancels outstanding work. Reads report the pending VA.
pub(super) fn comparison<R: Registry>(
    r: &mut R,
    request: Option<u64>,
    mut lookup: impl FnMut(Ptr, u64) -> i32,
    mut schedule: impl FnMut(R::Key),
) -> Result<u64, i32> {
    let mut target = None;
    let mut next = r.first();
    while let Some(k) = next {
        next = r.next(k);
        let q = r.view(k);
        if q.doorbell || q.count == 0 {
            continue;
        }
        let Some(t) = r.tables(k) else {
            continue;
        };
        if request == Some(0) {
            *t.comparison = 0;
            continue;
        }
        let error = q.queue_error();
        if error != 0 {
            *t.comparison = 0;
        }
        if *t.comparison != 0 {
            return if request.is_none() {
                Ok(*t.comparison)
            } else {
                Err(-16)
            };
        }
        let Some(va) = request else {
            continue;
        };
        match lookup(q.owner, va) {
            -2 => continue,
            0 if error != 0 => return Err(error),
            0 if target.is_none() => target = Some(k),
            0 => return Err(-16),
            rc => return Err(rc),
        }
    }
    let Some(va) = request.filter(|&va| va != 0) else {
        return Ok(0);
    };
    let k = target.ok_or(-2)?;
    *r.tables(k).ok_or(-2)?.comparison = va;
    schedule(k);
    Ok(va)
}

fn check_file(r: &impl Registry, file: Ptr, mm: Ptr, gpu: u32, error: i32) -> i32 {
    if file.is_null() || mm.is_null() {
        return -22;
    }
    if error != 0 {
        return error;
    }
    let mut next = r.first();
    while let Some(k) = next {
        next = r.next(k);
        let m = r.view(k);
        if m.file == file && (m.mm != mm || m.gpu != gpu) {
            return -16;
        }
    }
    0
}

fn wake_files<R: Registry>(
    r: &R,
    pci: Ptr,
    owner: Option<Ptr>,
    rc: i32,
    mut wake: impl FnMut(R::Key, i32),
) {
    let mut next = r.first();
    while let Some(k) = next {
        next = r.next(k);
        let m = r.view(k);
        if m.pci == pci
            && !m.file.is_null()
            && m.file_error == 0
            && owner.is_none_or(|id| m.owner == id)
        {
            wake(k, rc);
        }
    }
}

// The final VMA reference still pins the file and its owner. Once the
// queue disappears there is no place to finish its GET or publish a
// release. Notify before unlink so even a client with only mirrors left
// retains its first error. Closing a bell leaves the queue drainable.
pub(super) fn detach_queue<R: Registry>(r: &mut R, k: R::Key, wake: impl FnMut(R::Key, i32)) {
    let q = r.view(k);
    if q.doorbell || q.owner.is_null() || q.file.is_null() {
        return;
    }
    let rc = q.queue_error();
    if rc == 0 && !r.tables(k).is_some_and(|t| t.unfinished()) {
        return;
    }
    wake_files(
        r,
        q.pci,
        Some(q.owner),
        if rc == 0 {
            super::usb_dock_recovery::ESTALE
        } else {
            rc
        },
        wake,
    );
}

// The probe lock protects queues and their storage, including during
// unmap. The caller pins the owner but drops mirror_lock before this
// walk because notification may take that lock again.
fn forget_pending<R: Registry>(
    r: &mut R,
    owner: Ptr,
    start: u64,
    end: u64,
    mut free: impl FnMut(&mut super::usb_dock_writeback::Writeback),
    wake: impl FnMut(R::Key, i32),
) {
    if end <= start {
        return;
    }
    let mut failure = None;
    let mut next = r.first();
    while let Some(k) = next {
        next = r.next(k);
        let map = r.view(k);
        if map.owner != owner {
            continue;
        }
        if map.owner_error != 0 {
            failure.get_or_insert((map.pci, map.owner_error));
        }
        let Some(mut t) = r.tables(k) else {
            continue;
        };
        if super::usb_dock_layout::dock_overlap(*t.comparison, 4, start, end - start) {
            *t.comparison = 0;
        }
        if let Err(rc) = super::usb_dock_writeback::wb_unmap(t.wb, start, end, &mut free) {
            failure = Some((map.pci, rc));
        }
        if super::usb_dock_writeback::loses_guard(t.wb, t.sem, |_, s| {
            s.overlaps(start, end - start)
        }) {
            failure.get_or_insert((map.pci, super::usb_dock_recovery::ESTALE));
        }
        super::usb_dock_semaphore::sem_forget(t.sem, start, end);
        t.trim_retired();
        for h in t.quiet {
            if (start..end).contains(&h.va) {
                h.va = 0;
            }
        }
    }
    if let Some((pci, rc)) = failure {
        wake_files(r, pci, Some(owner), rc, wake);
    }
}

fn matching_bell<R: Registry>(r: &R, q: &Map) -> Option<R::Key> {
    let mut next = r.first();
    while let Some(k) = next {
        let b = r.view(k);
        if b.doorbell && b.pci == q.pci && b.owner == q.owner {
            return Some(k);
        }
        next = r.next(k);
    }
    None
}

#[derive(Default, Debug, PartialEq, Eq)]
pub(crate) struct Progress {
    pub(crate) open: bool,
    pub(crate) done: bool,
}

pub(crate) trait Actions<K> {
    fn error(&self) -> i32;
    fn rejected(&self) -> bool;
    fn clear_rejection(&mut self);
    fn wake(&mut self, k: K, rc: i32);
    fn now(&self) -> usize;
    fn timeout(&self) -> usize;
    fn try_rm(&mut self) -> bool;
    fn shadow_word(&self, k: K, off: u64) -> u32;
    fn forward(&mut self, k: K, bell: Option<K>) -> bool;
    fn compare(&mut self, q: &Map, va: u64);
    fn writeback(&mut self, k: K, started: usize, done: &mut bool) -> bool;
    fn finish(&mut self, k: K, open: bool);
}

pub(crate) fn worker_queue<R: Registry>(
    r: &mut R,
    io: &mut impl Actions<R::Key>,
    k: R::Key,
    q: &Map,
) -> Progress {
    if q.queue_error() != 0 {
        return Progress::default();
    }
    let bell = matching_bell(r, q);
    let Some(t) = r.tables(k) else {
        return Progress::default();
    };
    if bell.is_none() && !q.pending && *t.comparison == 0 {
        // A later mapping starts a fresh contention interval.
        t.retry.pending = false;
        return Progress::default();
    }
    let acquired = io.try_rm();
    let started = io.now();
    // An RM lock timeout can reject a submission, but it cannot cancel
    // an earlier kick. Preserve its data and release records while a
    // different process holds RM. On reacquisition service those records
    // first, without decoding or ringing a new PUT. Actual I/O failures
    // still use the per-transfer retry windows.
    let drain = if acquired {
        t.retry.pending && t.retry.retry_due(started) && t.completion_pending()
    } else {
        // A mapped doorbell or stale GET alone is not blocked work.
        // The probe lock pins the shadow without MMIO or RM access.
        let completion = t.completion_pending();
        let waiting = completion
            || *t.comparison != 0
            || t.live().iter().any(|c| {
                c.retry_pending()
                    || (bell.is_some()
                        && c.ready
                        && c.queued_put(|off| io.shadow_word(k, off)).is_some())
            });
        if !waiting {
            t.retry.pending = false;
        } else if t.retry.elapsed(started, io.timeout()) && !completion {
            *t.comparison = 0;
            wake_files(r, q.pci, Some(q.owner), -16, |file, rc| io.wake(file, rc));
            return Progress::default();
        }
        return Progress {
            open: true,
            done: false,
        };
    };
    t.retry.pending = false;
    let compare = if drain {
        0
    } else {
        core::mem::take(t.comparison)
    };
    // From here through finish there is no early return. Drain the
    // held batch and release RM even on a failed upload or writeback.
    let mut result = Progress {
        // Even if GET and copy-back both finish, schedule a fresh scan
        // for the submission or comparison deferred by this service pass.
        open: io.forward(k, if drain { None } else { bell }) || drain,
        done: false,
    };
    if compare != 0 && io.error() == 0 {
        io.compare(q, compare);
    }
    if io.error() == 0 {
        result.open |= io.writeback(k, started, &mut result.done);
    }
    io.finish(k, result.open);
    let rc = io.error();
    if rc == 0 {
        if let Some(mut t) = r.tables(k) {
            t.trim_retired();
        }
    } else if io.rejected() {
        wake_files(r, q.pci, Some(q.owner), rc, |file, rc| io.wake(file, rc));
        io.clear_rejection();
        return Progress::default();
    }
    result
}

fn worker_pass<R: Registry>(r: &mut R, io: &mut impl Actions<R::Key>, pump: Ptr) -> Progress {
    let mut result = Progress::default();
    let mut next = r.first();
    while let Some(k) = next {
        if io.error() != 0 {
            break;
        }
        next = r.next(k);
        let q = r.view(k);
        if q.pump != pump || q.doorbell || q.count == 0 {
            continue;
        }
        let p = worker_queue(r, io, k, &q);
        result.open |= p.open;
        result.done |= p.done;
    }
    if io.error() != 0 {
        Progress::default()
    } else {
        result
    }
}

// A long submission can consume the whole 50 ms DOCK_GET_MS service
// interval before the first release check. Give the worker a fresh
// pass after yielding the locks. Ordinary polls keep the tick delay.
fn follow_long_submission(open: bool, error: i32, start: u64, submitted: u64) -> bool {
    open && error == 0 && submitted.saturating_sub(start) >= 50_000_000
}

#[cfg(not(test))]
pub(crate) mod linux {
    use super::super::usb_dock_layout::linux::{
        nv_rs_dock_map_next, nv_rs_dock_registry_lock, nv_rs_dock_registry_unlock, Key, Linux,
    };
    use super::super::usb_dock_pump::linux::nv_rs_dock_ticks;
    use super::super::usb_dock_recovery::Binding;
    use super::*;
    #[repr(C)]
    pub(crate) struct Work {
        busy: *mut u32,
        binding: *mut Binding,
        timeout: usize,
        start: u64,
        submitted: u64,
    }
    #[repr(C)]
    struct Bell {
        mm: Ptr,
        start: usize,
        page: Ptr,
    }
    unsafe extern "C" {
        fn nv_rs_dock_pin_bell(k: Ptr, out: *mut Bell);
        fn nv_rs_dock_unmap_bell(bell: &Bell);
        fn nv_rs_dock_poll_view(k: Ptr, route: &mut PollRoute);
        fn nv_rs_dock_schedule_map(k: Ptr);
        fn nv_rs_dock_wake_file(k: Key, rc: i32);
        fn nv_rs_dock_try_rm(busy: *mut u32) -> bool;
        fn nv_rs_dock_work_forward(k: Key, bell: Ptr, start: *mut u64, submitted: *mut u64)
            -> bool;
        fn nv_rs_dock_work_copy(k: Key, started: usize, done: *mut bool) -> bool;
        fn nv_rs_dock_work_finish(k: Key, start: u64, submitted: u64, open: bool);
    }
    // SAFETY: Linux holds probe_lock, pins the stage, and lends its
    // error fields by pointer. No borrow survives an adapter call.
    impl Actions<Key> for Work {
        fn error(&self) -> i32 {
            unsafe { (*self.binding).failure() }
        }
        fn rejected(&self) -> bool {
            unsafe { (*self.binding).client_rejected() }
        }
        fn clear_rejection(&mut self) {
            unsafe { (*self.binding).clear_client_error() }
        }
        fn wake(&mut self, k: Key, rc: i32) {
            unsafe { nv_rs_dock_wake_file(k, rc) }
        }
        fn now(&self) -> usize {
            unsafe { nv_rs_dock_ticks() }
        }
        fn timeout(&self) -> usize {
            self.timeout
        }
        fn try_rm(&mut self) -> bool {
            unsafe { nv_rs_dock_try_rm(self.busy) }
        }
        fn shadow_word(&self, k: Key, off: u64) -> u32 {
            unsafe {
                super::super::usb_dock_pump::linux::nv_rs_dock_shadow_word(k.raw(), off as u32)
            }
        }
        fn forward(&mut self, k: Key, bell: Option<Key>) -> bool {
            unsafe {
                nv_rs_dock_work_forward(
                    k,
                    bell.map_or(core::ptr::null_mut(), |b| b.raw()),
                    &mut self.start,
                    &mut self.submitted,
                )
            }
        }
        fn compare(&mut self, q: &Map, va: u64) {
            unsafe {
                super::super::usb_dock_mirror::transfer::linux::compare_mirror(q.owner, q.pci, va)
            }
        }
        fn writeback(&mut self, k: Key, started: usize, done: &mut bool) -> bool {
            unsafe { nv_rs_dock_work_copy(k, started, done) }
        }
        fn finish(&mut self, k: Key, open: bool) {
            unsafe { nv_rs_dock_work_finish(k, self.start, self.submitted, open) }
            if follow_long_submission(open, self.error(), self.start, self.submitted) {
                // probe_lock still pins the queue. Queue the same work item,
                // never a parallel pass or a second copy of this submission.
                unsafe { nv_rs_dock_schedule_map(k.raw()) }
            }
        }
    }
    // Caller holds either routes_lock or probe_lock. Expose only pinned
    // identity and the atomic fault and file error flags.
    unsafe fn routes() -> impl Iterator<Item = (Ptr, PollRoute)> {
        let mut prev = core::ptr::null_mut();
        core::iter::from_fn(move || {
            prev = unsafe { nv_rs_dock_map_next(prev) };
            if prev.is_null() {
                return None;
            }
            let mut view = PollRoute::default();
            unsafe { nv_rs_dock_poll_view(prev, &mut view) }
            Some((prev, view))
        })
    }

    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_poll_routes(client: u32) -> i32 {
        poll_routes(client, unsafe { routes() }, |k| unsafe {
            nv_rs_dock_schedule_map(k)
        })
    }

    // Snapshot mappings before scanning PUT. A subsequent write faults
    // again. Never enter mmap_lock under probe_lock (VMA close reverses
    // that order). The caller checks generation before submitting.
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_rearm(
        pump: Ptr,
        generation: *const u64,
        cursor: *mut usize,
    ) -> u64 {
        let mut todo = [const { core::mem::MaybeUninit::<Bell>::uninit() }; REARM_LIMIT];
        unsafe { nv_rs_dock_registry_lock() }
        let stamp = unsafe { generation.read() };
        let n = collect_bells(
            pump,
            unsafe { &mut *cursor },
            || unsafe { routes() },
            |i, k| unsafe { nv_rs_dock_pin_bell(k, todo[i].as_mut_ptr()) },
            |k| unsafe { nv_rs_dock_schedule_map(k) },
        );
        unsafe { nv_rs_dock_registry_unlock() }
        // Let a burst share the writable doorbell before rearming it.
        // No registry lock is held. Pinned pages and the generation
        // check protect against concurrent teardown. Polls do not wait.
        if n != 0 {
            crate::ga10x_gsp::sleep_us(200);
        }
        // The first page stays pinned until lookup finishes, even if close
        // frees the shadow and both addresses are reused in the meantime.
        for bell in &todo[..n] {
            unsafe { nv_rs_dock_unmap_bell(bell.assume_init_ref()) }
        }
        stamp
    }

    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_comparison(va: &mut u64, write: bool) -> i32 {
        // Linux holds probe_lock followed by mirror_lock. A queued
        // request lives in its queue and cannot outlive that mapping.
        match comparison(
            &mut unsafe { Linux::locked() },
            write.then_some(*va),
            |owner, addr| unsafe {
                super::super::usb_dock_mirror::comparison_lookup(owner.cast(), addr)
            },
            |k| unsafe { nv_rs_dock_schedule_map(k.raw()) },
        ) {
            Ok(value) => {
                *va = value;
                0
            }
            Err(rc) => rc,
        }
    }

    // SAFETY: Linux holds probe_lock, before list_del and client_put.
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_detach_queue(k: Key) {
        detach_queue(&mut unsafe { Linux::locked() }, k, |file, rc| unsafe {
            nv_rs_dock_wake_file(file, rc)
        });
    }
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_forget_pending(owner: Ptr, start: u64, end: u64) {
        forget_pending(
            &mut unsafe { Linux::locked() },
            owner,
            start,
            end,
            super::super::usb_dock_completion::linux::release_snapshot,
            |file, rc| unsafe { nv_rs_dock_wake_file(file, rc) },
        );
    }
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_check_file(file: Ptr, mm: Ptr, gpu: u32, error: i32) -> i32 {
        check_file(&unsafe { Linux::locked() }, file, mm, gpu, error)
    }
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_stop(b: &mut Binding, pci: Ptr, removed: bool) -> i32 {
        let rc = b.stop_error(removed);
        if rc == 0 {
            return 0;
        }
        wake_files(
            &unsafe { Linux::locked() },
            pci,
            None,
            rc,
            |file, rc| unsafe { nv_rs_dock_wake_file(file, rc) },
        );
        rc
    }
    #[unsafe(no_mangle)]
    unsafe extern "C" fn nv_rs_usb_worker(work: &mut Work, pump: Ptr, done: &mut bool) -> bool {
        let result = worker_pass(&mut unsafe { Linux::locked() }, work, pump);
        *done = result.done;
        result.open
    }
}

#[cfg(test)]
mod tests {
    use super::super::usb_dock_layout::tests::{Queue, TestBus};
    use super::*;
    #[test]
    fn long_submission_followup_requires_open_healthy_queue() {
        for (start, end, due) in [
            (7, 6, false),
            (1, 50_000_000, false),
            (1, 50_000_001, true),
            (144_000, 449_567_000, true),
        ] {
            assert_eq!(follow_long_submission(true, 0, start, end), due);
            assert!(!follow_long_submission(false, 0, start, end));
            assert!(!follow_long_submission(true, -5, start, end));
        }
    }
    #[derive(Default)]
    struct Io {
        forward_ticks: usize,
        locked: bool,
        put: [u32; 2],
        now: usize,
        batch: i32,
        reject: bool,
        fail: Option<usize>,
        expiry: Option<(i32, bool)>,
        events: Vec<(usize, Option<usize>)>,
        finished: Vec<usize>,
        notified: Vec<(usize, i32)>,
        compared: Vec<(Ptr, u64)>,
    }
    impl Actions<usize> for Io {
        fn error(&self) -> i32 {
            self.batch
        }
        fn rejected(&self) -> bool {
            self.reject
        }
        fn clear_rejection(&mut self) {
            self.reject = false;
            self.batch = 0
        }
        fn wake(&mut self, k: usize, rc: i32) {
            self.notified.push((k, rc))
        }
        fn now(&self) -> usize {
            self.now
        }
        fn timeout(&self) -> usize {
            5
        }
        fn try_rm(&mut self) -> bool {
            !self.locked
        }
        fn shadow_word(&self, k: usize, off: u64) -> u32 {
            assert_eq!(off, 64 * 8 + 0x8c);
            self.put[k]
        }
        fn forward(&mut self, k: usize, bell: Option<usize>) -> bool {
            self.events.push((k, bell));
            self.now = self.now.wrapping_add(self.forward_ticks);
            if self.fail == Some(k) {
                self.batch = -34;
            }
            false
        }
        fn compare(&mut self, q: &Map, va: u64) {
            self.compared.push((q.owner, va))
        }
        fn writeback(&mut self, k: usize, started: usize, done: &mut bool) -> bool {
            assert_eq!(self.now.wrapping_sub(started), self.forward_ticks);
            assert_ne!(self.fail, Some(k));
            if let Some((rc, host)) = self.expiry.take() {
                self.batch = rc;
                self.reject = host;
                return true;
            }
            *done = true;
            true
        }
        fn finish(&mut self, k: usize, _: bool) {
            self.finished.push(k)
        }
    }
    fn id(n: usize) -> Ptr {
        core::ptr::without_provenance_mut(n)
    }
    fn queues() -> TestBus {
        let mut bus = TestBus {
            queues: (0..5).map(|_| Queue::new()).collect(),
            fail: false,
        };
        for (i, q) in bus.queues.iter_mut().enumerate() {
            let m = &mut q.map;
            m.pump = id(1);
            m.pci = id(2);
            m.gpu = 73;
            m.owner = id(if i == 1 || i == 3 { 4 } else { 3 });
            m.file = id(10 + i);
            m.mm = m.owner;
            m.doorbell = i >= 2;

            m.capacity = 64;
        }
        use super::super::usb_dock_layout::tests::{descriptor, CHUNK};
        for i in 0..2 {
            bus.admit_channel(i, &descriptor(4, 0, 64), CHUNK).unwrap();
            bus.bind_token(i, 4, i as u32).unwrap();
        }
        bus
    }
    #[test]
    fn rearm_skips_failed_files_before_charging_the_batch() {
        let mut seen = Vec::new();
        let healthy = 2 * REARM_LIMIT;
        let n = collect_bells(
            id(1),
            &mut 0,
            || {
                (0..=healthy).map(|key| {
                    (
                        key,
                        PollRoute {
                            pump: id(1),
                            rung: true,
                            doorbell: true,
                            error: if key == healthy { 0 } else { -5 },
                            ..Default::default()
                        },
                    )
                })
            },
            |_, key| seen.push(key),
            |_| panic!("unexpected deferral"),
        );
        assert_eq!(n, 1);
        assert_eq!(seen, [healthy]);
    }

    #[test]
    fn rearm_rotates_past_busy_prefix_and_survives_list_shrink() {
        let mut cursor = 0;
        let mut seen = Vec::new();
        let mut deferred = Vec::new();
        for n in [19, 19, 19, 3] {
            let count = collect_bells(
                id(1),
                &mut cursor,
                || {
                    (0..n).map(|i| {
                        (
                            i,
                            PollRoute {
                                pump: id(if i == 9 { 2 } else { 1 }),
                                rung: true,
                                doorbell: i != 10,
                                ..Default::default()
                            },
                        )
                    })
                },
                |_, k| seen.push(k),
                |k| deferred.push(k),
            );
            assert_eq!(count, n.min(REARM_LIMIT));
        }
        assert_eq!(deferred, [8, 18, 7]);
        assert_eq!(
            &seen[..17],
            &[0, 1, 2, 3, 4, 5, 6, 7, 8, 11, 12, 13, 14, 15, 16, 17, 18]
        );
        assert_eq!(&seen[24..], &[0, 1, 2]);
        assert_eq!(cursor, 0);
    }

    #[test]
    fn poll_routes_preserve_first_failure_and_schedule_healthy_peers() {
        let routes = [
            (5, -5, true, false),
            (5, -19, true, false),
            (5, 0, true, false),
            (5, 0, false, false),
            (6, 0, true, false),
            (5, 0, true, true),
        ];
        for reverse in [false, true] {
            let mut scheduled = Vec::new();
            let iter = (0..routes.len()).map(|i| {
                let k = if reverse { routes.len() - i - 1 } else { i };
                let (client, error, local, doorbell) = routes[k];
                (
                    k,
                    PollRoute {
                        client,
                        error,
                        local,
                        doorbell,
                        ..Default::default()
                    },
                )
            });
            assert_eq!(
                poll_routes(5, iter, |k| scheduled.push(k)),
                if reverse { -19 } else { -5 }
            );
            assert_eq!(scheduled, [2]);
        }
    }

    fn request(r: &mut TestBus, va: Option<u64>) -> Result<u64, i32> {
        comparison(
            r,
            va,
            |owner, _| if owner == id(4) { 0 } else { -2 },
            |k| assert_eq!(k, 1),
        )
    }

    #[test]
    fn comparison_selects_one_queue_survives_contention_and_runs_once() {
        let mut r = queues();
        let va = 0x20143fc44;
        r.queues[0].map.pump = id(2);
        let mut io = Io::default();
        assert_eq!(request(&mut r, Some(va)), Ok(va));
        assert_eq!(request(&mut r, Some(va + 8)), Err(-16));
        worker_pass(&mut r, &mut io, id(2));
        assert_eq!(request(&mut r, None), Ok(va));
        io.locked = true;
        assert!(worker_pass(&mut r, &mut io, id(1)).open);
        assert!(io.compared.is_empty());
        assert_eq!(request(&mut r, None), Ok(va));
        io.locked = false;
        worker_pass(&mut r, &mut io, id(1));
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(io.compared, [(id(4), va)]);
        assert_eq!(request(&mut r, None), Ok(0));
    }

    #[test]
    fn comparison_rejects_ambiguous_failed_and_absent_owners() {
        let mut r = queues();
        for (status, rc) in [(0, -16), (-2, -2), (-34, -34)] {
            assert_eq!(
                comparison(&mut r, Some(4096), |_, _| status, |_| unreachable!()),
                Err(rc)
            );
            assert_eq!(request(&mut r, None), Ok(0));
        }
        r.queues[1].map.owner_error = -19;
        assert_eq!(request(&mut r, Some(4096)), Err(-19));
        assert_eq!(request(&mut r, None), Ok(0));
    }

    #[test]
    fn comparison_cannot_escape_unmap_cancel_or_submission_failure() {
        let mut r = queues();
        let mut io = Io::default();
        let va = 0x20143fc44;
        assert_eq!(request(&mut r, Some(va)), Ok(va));
        forget_pending(
            &mut r,
            id(3),
            va,
            va + 4,
            |_| unreachable!(),
            |_, _| unreachable!(),
        );
        assert_eq!(request(&mut r, None), Ok(va));
        forget_pending(
            &mut r,
            id(4),
            va + 3,
            va + 4,
            |_| unreachable!(),
            |_, _| unreachable!(),
        );
        assert_eq!(request(&mut r, None), Ok(0));
        assert_eq!(request(&mut r, Some(va)), Ok(va));
        assert_eq!(request(&mut r, Some(0)), Ok(0));
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(request(&mut r, Some(va)), Ok(va));
        io.fail = Some(1);
        io.reject = true;
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(request(&mut r, None), Ok(0));
        assert!(io.compared.is_empty());
    }

    #[test]
    fn unmap_checks_surviving_guards_after_trimming_data() {
        use super::super::{usb_dock_semaphore::arm_slot, usb_dock_writeback::wb_register};
        for (start, end, fail) in [
            (4096, 12292, false),
            (8192, 8196, false),
            (12288, 12292, true),
            (8192, 12292, true),
        ] {
            let mut r = queues();
            let t = r.tables(0).unwrap();
            let mut seq = u32::MAX - 2;
            for (i, va) in [8192, 12288].into_iter().enumerate() {
                wb_register(t.wb, 0, 4096, 4, 0, &mut seq, 100);
                let s = &mut t.sem[i];
                s.va = va;
                s.bytes = 4;
                arm_slot(s, true, false, 0, 7, 4, 0, &mut seq, 100);
            }
            r.retire_channels(0, 4);
            assert_eq!(r.view(0).count, 1);
            let mut errors = Vec::new();
            forget_pending(
                &mut r,
                id(3),
                start,
                end,
                |_| {},
                |k, rc| errors.push((k, rc)),
            );
            if fail {
                assert_eq!(errors, [(0, -116), (2, -116), (4, -116)]);
            } else {
                assert!(errors.is_empty());
            }
            if start == 4096 {
                assert_eq!(r.view(0).count, 0);
            }
        }
    }

    #[test]
    fn retired_owner_wakes_surviving_files_even_without_pending_copies() {
        let mut r = queues();
        r.queues[2].map.owner_error = -116;
        let mut errors = Vec::new();
        forget_pending(
            &mut r,
            id(3),
            0,
            u64::MAX,
            |_| panic!(),
            |k, rc| errors.push((k, rc)),
        );
        assert_eq!(errors, [(0, -116), (2, -116), (4, -116)]);
    }

    #[test]
    fn partial_unmap_rejects_only_the_owner_when_no_split_slot_remains() {
        let mut r = queues();
        let base = 0x7f71600000;
        for k in [0, 1] {
            let t = r.tables(k).unwrap();
            for (j, s) in t.wb.iter_mut().enumerate() {
                s.used = true;
                s.va = base + 0x10000 + 4 * j as u64;
                s.bytes = 4;
            }
            t.wb[0].va = base;
            t.wb[0].bytes = 3 * 4096;
            t.quiet[0].va = base + 4096;
        }
        let mut errors = Vec::new();
        forget_pending(
            &mut r,
            id(3),
            base + 4096,
            base + 8192,
            |_| panic!(),
            |k, rc| errors.push((k, rc)),
        );
        assert_eq!(errors, [(0, -28), (2, -28), (4, -28)]);
        assert_eq!(r.tables(0).unwrap().quiet[0].va, 0);
        assert_eq!(r.tables(1).unwrap().quiet[0].va, base + 4096);
        assert_eq!(r.tables(1).unwrap().wb[0].bytes, 3 * 4096);
    }

    #[test]
    fn detach_queue_distinguishes_unfinished_work_from_idle_polls() {
        use super::super::{usb_dock_semaphore::arm_slot, usb_dock_writeback::wb_register};
        for scenario in 0..8 {
            let mut r = queues();
            r.queues[0].map.pending = scenario == 0;
            let t = r.tables(0).unwrap();
            let mut seq = 0;
            match scenario {
                0 => {}
                1..=3 => {
                    let i = t.wb.len() - 1;
                    wb_register(t.wb, i as u32, 4096, 4, 0, &mut seq, 100);
                    t.wb[i].lingering = scenario != 1;
                    t.wb[i].retry.pending = scenario == 3;
                }
                4..=6 => {
                    let slot = t.sem.last_mut().unwrap();
                    arm_slot(
                        slot,
                        scenario != 5,
                        scenario == 5,
                        0,
                        7,
                        4,
                        0,
                        &mut seq,
                        100,
                    );
                    if scenario == 6 {
                        r.retire_channels(0, 4);
                    }
                }
                _ => r.queues[0].map.owner_error = -5,
            }
            let mut errors = Vec::new();
            detach_queue(&mut r, 2, |_, _| panic!());
            detach_queue(&mut r, 0, |k, rc| errors.push((k, rc)));
            if matches!(scenario, 0 | 2) {
                assert!(errors.is_empty());
            } else {
                let rc = if scenario == 7 { -5 } else { -116 };
                assert_eq!(errors, [(0, rc), (2, rc), (4, rc)]);
            }
        }
    }

    #[test]
    fn detach_queue_notifies_last_file_and_keeps_peer_runnable() {
        let mut r = queues();
        r.queues[2].map.owner = id(99);
        r.queues[4].map.owner = id(99);
        let t = r.tables(0).unwrap();
        t.wb[0].used = true;
        let mut errors = Vec::new();
        detach_queue(&mut r, 0, |k, rc| errors.push((k, rc)));
        assert_eq!(errors, [(0, -116)]);
        r.queues[0].map.file_error = errors[0].1;
        detach_queue(&mut r, 0, |_, _| panic!());
        let mut io = Io::default();
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(io.finished, [1]);
    }

    #[test]
    fn missing_bell_allows_only_pending_completions() {
        let mut r = queues();
        let mut io = Io::default();
        r.queues[3].map.pci = id(7);
        let a = worker_pass(&mut r, &mut io, id(1));
        assert!(a.done && a.open);
        assert_eq!(io.events, [(0, Some(2))]);
        r.queues[1].map.pending = true;
        io.events.clear();
        let b = worker_pass(&mut r, &mut io, id(1));
        assert!(b.done && b.open);
        assert_eq!(io.events, [(0, Some(2)), (1, None)]);
    }
    #[test]
    fn expired_writeback_protects_peers_only_for_host_faults() {
        use super::super::usb_dock_completion::tests::expired_release;
        for data in [false, true] {
            for first in [false, true] {
                for last in [false, true] {
                    let mut r = queues();
                    let mut io = Io {
                        expiry: Some(expired_release(first, last, data)),
                        ..Default::default()
                    };
                    let result = worker_pass(&mut r, &mut io, id(1));
                    if last {
                        assert!(result.open && result.done);
                        assert_eq!(io.finished, [0, 1]);
                        assert_eq!(io.notified, [(0, -5), (2, -5), (4, -5)]);
                        assert_eq!(io.batch, 0);
                    } else {
                        assert_eq!(result, Progress::default());
                        assert_eq!(io.finished, [0]);
                        assert!(io.notified.is_empty());
                        assert_eq!(io.batch, -5);
                    }
                }
            }
        }
    }

    #[test]
    fn admission_and_failures_follow_their_owners() {
        let mut r = queues();
        assert_eq!(check_file(&r, id(10), id(3), 73, 0), 0);
        assert_eq!(check_file(&r, id(10), id(3), 74, 0), -16);
        assert_eq!(check_file(&r, id(10), id(4), 73, 0), -16);
        assert_eq!(check_file(&r, id(10), id(4), 73, -5), -5);
        let mut io = Io {
            fail: Some(0),
            reject: true,
            ..Default::default()
        };
        let result = worker_pass(&mut r, &mut io, id(1));
        assert!(result.open && result.done);
        assert_eq!(io.finished, [0, 1]);
        assert_eq!(io.notified, [(0, -34), (2, -34), (4, -34)]);
        assert_eq!(io.batch, 0);
        io.finished.clear();
        assert_eq!(worker_pass(&mut r, &mut io, id(1)), Progress::default());
        assert_eq!(io.batch, -34);
        assert_eq!(io.finished, [0]);
    }
    #[test]
    fn each_queue_charges_its_own_forward_time_across_tick_wrap() {
        let mut r = queues();
        let mut io = Io {
            now: usize::MAX - 3,
            forward_ticks: 13,
            ..Default::default()
        };
        let result = worker_pass(&mut r, &mut io, id(1));
        assert!(result.open && result.done);
        assert_eq!(io.finished, [0, 1]);
        assert_eq!(io.now, 22);
    }

    #[test]
    fn held_rm_drains_submitted_work_before_new_put_after_peer_close() {
        let mut r = queues();
        let mut io = Io {
            locked: true,
            put: [0, 2],
            ..Default::default()
        };
        r.queues[1].map.pending = true;
        let t = r.tables(1).unwrap();
        t.sem[0].used = true;
        t.sem[0].release = true;
        t.wb[0].used = true;
        *t.comparison = 4096;
        for tick in [usize::MAX - 2, 2, 5] {
            io.now = tick;
            assert!(worker_pass(&mut r, &mut io, id(1)).open);
            assert!(io.notified.is_empty() && io.events.is_empty());
        }
        r.retire_channels(0, 4);
        io.locked = false;
        let p = worker_pass(&mut r, &mut io, id(1));
        assert!(p.open && p.done);
        assert!(io.compared.is_empty());
        assert_eq!(io.events, [(1, None)]);
        assert_eq!(io.finished, [1]);
        let t = r.tables(1).unwrap();
        assert!(!t.retry.pending);
        t.sem[0].used = false;
        t.wb[0].used = false;
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(io.events, [(1, None), (1, Some(3))]);
        assert_eq!(io.compared, [(id(4), 4096)]);
        assert!(io.notified.is_empty());
    }

    #[test]
    fn cursor_refresh_after_host_release_survives_sibling_teardown() {
        let mut r = queues();
        r.queues[1].map.owner = id(3);
        r.queues[1].map.mm = id(3);
        r.queues[1].channels[0].outstanding = true;
        let mut io = Io {
            locked: true,
            ..Default::default()
        };
        for tick in [0, 5, 10] {
            io.now = tick;
            assert!(worker_pass(&mut r, &mut io, id(1)).open);
            assert!(io.notified.is_empty());
            assert!(r.tables(1).unwrap().unfinished());
        }
        r.retire_channels(0, 4);
        io.locked = false;
        io.put[1] = 2;
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(io.events, [(1, Some(2))]);
        assert_eq!(io.finished, [1]);
    }

    #[test]
    fn idle_poll_cannot_expire_a_client_during_large_mapping() {
        let mut r = queues();
        r.queues[0].map.pending = true;
        let t = r.tables(0).unwrap();
        t.wb[0].used = true;
        t.wb[0].lingering = true;
        let mut io = Io {
            locked: true,
            ..Default::default()
        };
        for tick in [0, 5, 10, 11] {
            io.now = tick;
            assert!(worker_pass(&mut r, &mut io, id(1)).open);
            assert!(io.notified.is_empty() && io.events.is_empty());
            assert!(!r.tables(0).unwrap().retry.pending);
        }
        io.put[1] = 7;
        worker_pass(&mut r, &mut io, id(1));
        io.now = 15;
        worker_pass(&mut r, &mut io, id(1));
        assert!(io.notified.is_empty());
        io.now = 16;
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(io.notified, [(1, -16), (3, -16)]);
        io.locked = false;
        r.queues[1].map.file_error = -16;
        worker_pass(&mut r, &mut io, id(1));
        assert_eq!(io.finished, [0]);
    }

    #[test]
    fn no_bell_breaks_contention_interval_before_remap() {
        let mut r = queues();
        let mut io = Io {
            put: [0, 1],
            locked: true,
            ..Default::default()
        };
        let run = |r: &mut TestBus, io: &mut Io| {
            let q = r.view(1);
            worker_queue(r, io, 1, &q).open
        };
        assert!(run(&mut r, &mut io));
        r.queues[3].map.doorbell = false;
        io.now = 9;
        assert!(!run(&mut r, &mut io));
        r.queues[3].map.doorbell = true;
        assert!(run(&mut r, &mut io));
        assert!(io.notified.is_empty());
        io.now = 14;
        assert!(!run(&mut r, &mut io));
        assert_eq!(io.notified, [(1, -16), (3, -16)]);
        assert!(io.events.is_empty() && io.finished.is_empty());
    }
}
