//! Compile the production dock modules directly for Rust tests and adapter linkage.
mod ga10x_gsp {
    pub fn sleep_us(us: u32) {
        std::thread::sleep(std::time::Duration::from_micros(us.into()));
    }
}
#[path = "../src/heapsort.rs"]
mod heapsort;
#[path = "../kernel/usb_dock_batch.rs"]
mod usb_dock_batch;
use heapsort::heapsort_by_key;
#[allow(dead_code)]
#[path = "../src/le.rs"]
mod le;
#[path = "../kernel/usb_dock_mirror.rs"]
mod usb_dock_mirror;
use usb_dock_mirror as mirror;
#[path = "../kernel/usb_dock_completion.rs"]
mod usb_dock_completion;
#[path = "../kernel/usb_dock_config.rs"]
mod usb_dock_config;
#[path = "usb_dock/io.rs"]
mod usb_dock_io;
#[path = "../kernel/usb_dock_layout.rs"]
mod usb_dock_layout;
#[path = "../kernel/usb_dock_method.rs"]
mod usb_dock_method;
#[path = "../kernel/usb_dock_packet.rs"]
mod usb_dock_packet;
#[path = "../kernel/usb_dock_pump.rs"]
mod usb_dock_pump;
#[path = "../kernel/usb_dock_recovery.rs"]
mod usb_dock_recovery;
#[path = "../kernel/usb_dock_semaphore.rs"]
mod usb_dock_semaphore;
#[path = "../kernel/usb_dock_stage.rs"]
mod usb_dock_stage;
#[cfg(test)]
#[path = "../kernel/usb_dock_tables.rs"]
mod usb_dock_tables;
#[path = "../kernel/usb_dock_transport.rs"]
mod usb_dock_transport;
#[path = "../kernel/usb_dock_upload.rs"]
mod usb_dock_upload;
#[path = "../kernel/usb_dock_worker.rs"]
mod usb_dock_worker;
#[path = "../kernel/usb_dock_writeback.rs"]
mod usb_dock_writeback;

#[test]
fn refused_writes_preserve_batch() {
    use usb_dock_batch::{batch_reserve as reserve, next, Batch};
    let mut plan = Batch::default();
    let (mut rel, mut at, mut more) = (1, 1, 1);
    assert_eq!(reserve(&mut plan, 0, 4, 8), 0);
    for (offset, bytes) in [(4, 8), (0, 4), (u64::MAX - 3, 4)] {
        assert_eq!(reserve(&mut plan, offset, bytes, 8), u32::MAX);
    }
    assert_eq!(reserve(&mut plan, 4, 4, 8), 4);
    assert_eq!(next(&mut plan, false, &mut rel, &mut at, &mut more), 8);
    assert_eq!((rel, at, more), (0, 0, 0));
    assert_eq!(next(&mut plan, false, &mut rel, &mut at, &mut more), 0);
    for i in 0..32 {
        assert_eq!(reserve(&mut plan, 8 * u64::from(i), 4, 512), 4 * i);
    }
    assert_eq!(reserve(&mut plan, 256, 4, 512), u32::MAX);
    assert_eq!(reserve(&mut plan, 252, 4, 512), 128);
    assert_eq!(next(&mut plan, true, &mut rel, &mut at, &mut more), 0);
    assert_eq!(reserve(&mut plan, 0, 4, 4), 0);
}

#[test]
fn partial_mirror_preserves_cpu_stores() {
    let mut host = [1, 8, 3, 7];
    let mut before = [1u8, 2, 3, 4];
    let after = [6u8, 2, 5, 4];
    let merge = |host: &mut [u8; 4], before: &mut [u8; 4]| {
        // SAFETY: all arrays are distinct and have the same size.
        unsafe {
            mirror::nv_rs_usb_dock_merge(
                host.as_mut_ptr(),
                before.as_mut_ptr(),
                after.as_ptr(),
                host.len(),
            )
        }
    };
    merge(&mut host, &mut before);
    assert_eq!(host, [6, 8, 5, 7]);
    assert_eq!(before, after);
    // The CPU reads the published 6 and stores 9. A second copy of the
    // same GPU bytes must not put the old 6 back.
    host[0] = 9;
    merge(&mut host, &mut before);
    assert_eq!(host, [9, 8, 5, 7]);
}

#[test]
fn queue_must_fit_without_aliasing_userd() {
    use usb_dock_layout::ring_bytes as ring;
    let base = 0x10000;
    assert_eq!(ring(base, 0x3000, 65536, base, base + 0x2000, 1024), 8192);
    assert_eq!(ring(base, 0x3000, 65536, base, base + 0x1ffc, 1024), 0);
    assert_eq!(ring(base, 0x3000, 65536, base, base + 0x2000, 1023), 0);
    assert_eq!(ring(base, 0x21ff, 65536, base, base + 0x2000, 1024), 0);
}

#[test]
fn full_writeback_table_retains_snapshot_until_split_can_retry() {
    use usb_dock_writeback::{
        wb_budget, wb_register, wb_retire, wb_slot, wb_unmap, Writeback, SLOTS,
    };

    const BASE: u64 = 0x7f71600000;
    const PAGE: u32 = 4096;
    let hole = BASE + u64::from(PAGE);
    let tail = hole + u64::from(PAGE);
    let mut snapshot = vec![0u8; (3 * PAGE) as usize];
    let mut slots = core::array::from_fn(|_| Writeback::default());
    let mut seq = 0;
    wb_register(&mut slots, 0, BASE, 3 * PAGE, 0, &mut seq, 100);
    slots[0].attach_snapshot(snapshot.as_mut_ptr(), 3 * PAGE, 1);
    for i in 1..SLOTS {
        wb_register(
            &mut slots,
            i as u32,
            BASE + 0x10000 + 4 * i as u64,
            4,
            1,
            &mut seq,
            100,
        );
    }
    assert_eq!(wb_slot(&mut slots, |_| panic!("no parked pin")), -1);
    assert_eq!(
        wb_unmap(&mut slots, hole, tail, |_| panic!("snapshot freed")),
        Err(-28)
    );
    assert_eq!((slots[0].va, slots[0].bytes), (BASE, 3 * PAGE));
    assert!(!wb_budget(&slots, 1, 3 * PAGE));

    let free_slot = SLOTS - 1;
    wb_retire(&mut slots, free_slot, |_| {
        panic!("unsnapshotted write freed")
    });
    wb_unmap(&mut slots, hole, tail, |_| panic!("snapshot freed")).unwrap();
    assert_eq!(wb_slot(&mut slots, |_| panic!("no parked pin")), -1);
    assert_eq!((slots[0].va, slots[0].bytes), (BASE, PAGE));
    assert_eq!((slots[free_slot].va, slots[free_slot].bytes), (tail, PAGE));
    assert_eq!(
        slots[free_slot].view,
        snapshot.as_mut_ptr().wrapping_add((2 * PAGE) as usize)
    );
    wb_retire(&mut slots, 0, |_| panic!("live fragment lost its snapshot"));
    assert!(!wb_budget(&slots, 1, 3 * PAGE));
    let mut frees = 0;
    wb_retire(&mut slots, free_slot, |s| {
        assert_eq!(s.snapshot, snapshot.as_mut_ptr());
        frees += 1;
    });
    assert_eq!(frees, 1);
    assert!(wb_budget(&slots, 3 * PAGE, 3 * PAGE));
}

#[test]
fn full_semaphore_table_reuses_unmapped_primary_and_waiter() {
    use usb_dock_semaphore::{
        existing_waiter, sem_bind, sem_forget, sem_slot, Semaphore, SEMAPHORES,
    };

    const BASE: u64 = 0x20140fff0;
    let mut slots = Box::new(core::array::from_fn::<_, SEMAPHORES, _>(|_| {
        Semaphore::default()
    }));
    let mut seq = 0;
    for i in 0..SEMAPHORES - 1 {
        let va = BASE + 16 * i as u64;
        let slot = sem_slot(slots.as_mut(), va, true);
        assert_eq!(slot, i as i32);
        slots[i].bytes = 16;
        slots[i].last = [i as u32 + 1; 4];
        assert_eq!(
            sem_bind(&mut slots, i as u32, true, false, 1, 7, 4, 0, &mut seq, 100),
            0
        );
    }
    for channel in [2, 3] {
        assert_eq!(
            sem_bind(&mut slots, 0, false, true, channel, 7, 4, 0, &mut seq, 100),
            0
        );
    }
    let fresh = BASE + 16 * SEMAPHORES as u64;
    assert_eq!(sem_slot(slots.as_mut(), fresh, true), -1);
    assert_eq!(existing_waiter(slots.as_ref(), 0, 3), Some(SEMAPHORES - 1));

    sem_forget(&mut slots, BASE + 12, BASE + 16);
    assert_eq!(sem_slot(slots.as_mut(), BASE, false), -1);
    for (va, i) in [(BASE, 0), (fresh, SEMAPHORES - 1)] {
        assert_eq!(sem_slot(slots.as_mut(), va, true), i as i32);
        assert_eq!((slots[i].last, slots[i].bytes), ([0; 4], 0));
        assert_eq!(slots[i].open_release(), None);
        assert_eq!(slots[i].open_acquire(), None);
        assert_eq!(existing_waiter(slots.as_ref(), i, 3), None);
        assert_eq!(
            sem_bind(&mut slots, i as u32, true, false, 4, 8, 4, 0, &mut seq, 100),
            0
        );
    }
    assert_eq!(sem_slot(slots.as_mut(), fresh + 16, true), -1);
    assert_eq!(slots[1].last, [2; 4]);
    assert_eq!(slots[1].open_release(), Some((1, 2)));
}

// Direct method injection is only for the existing Linux adapter fixture.
#[cfg(not(test))]
mod fixture {
    use super::usb_dock_method::{adapter::Port, Decoder};
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn nv_rs_usb_staged(
        owner: *mut core::ffi::c_void,
        pci: *mut core::ffi::c_void,
        va: u64,
        bytes: u64,
        upload: bool,
        snapshot: *mut u8,
        pin: u64,
    ) -> i32 {
        unsafe {
            super::mirror::transfer::linux::staged_copy(
                owner, pci, va, bytes, upload, snapshot, pin, &mut false,
            )
        }
    }

    // Tokens 31 and 32 are the two simulated queues. Token 33 is the
    // split-range test. Their GPU copies are mocked, so only metadata
    // is available. Token 2 deliberately stays stale.
    #[unsafe(no_mangle)]
    pub extern "C" fn nv_rs_usb_fixture_alloc(
        token: u64,
        host: *mut core::ffi::c_void,
        simulated: *mut core::ffi::c_void,
    ) -> *mut core::ffi::c_void {
        match token {
            1 => host,
            31..=33 => simulated,
            _ => core::ptr::null_mut(),
        }
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn nv_rs_usb_method(
        d: &mut Decoder,
        s: &mut Port,
        sub: u32,
        m: u32,
        v: u32,
        sync_pins: bool,
    ) -> i32 {
        d.decode_method(s, sub, m, v, sync_pins).err().unwrap_or(0)
    }
}

#[cfg(not(test))]
#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_fixture_copy(
    io: &mut usb_dock_completion::linux::Adapter,
    q: &mut usb_dock_completion::Completion<'_>,
    i: u32,
    drop: bool,
) -> i32 {
    io.pass().copy_range(q, i as usize, drop, None)
}

#[cfg(not(test))]
/// # Safety
/// The adapter holds the queue lock and supplies its whole semaphore array.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_usb_sem_find(
    slots: *mut usb_dock_semaphore::Semaphore,
    count: u32,
    va: u64,
    create: bool,
) -> i32 {
    // SAFETY: the C array contains count initialized, exclusively held slots.
    usb_dock_semaphore::sem_slot(
        unsafe { core::slice::from_raw_parts_mut(slots, count as usize) },
        va,
        create,
    )
}

#[cfg(not(test))]
mod channel_fixture {
    use super::usb_dock_layout::{
        linux::{Key, Linux},
        Descriptor, Registry,
    };
    use super::usb_dock_pump::Channel;
    use super::usb_dock_semaphore::{Semaphore, SEMAPHORES};
    use super::usb_dock_writeback::{slot_busy, Writeback, SLOTS};
    #[unsafe(no_mangle)]
    extern "C" fn nv_rs_dock_map_reply(_: u32, _: *const core::ffi::c_void) {}
    #[unsafe(no_mangle)]
    extern "C" fn fixture_add(k: Key, c: &Channel, chunk: u32) -> i32 {
        unsafe { Linux::locked() }
            .admit_channel(
                k,
                &Descriptor {
                    parent: c.parent,
                    object: c.object,
                    entries: c.entries,
                    ring: c.ring,
                    userd: c.userd,
                },
                chunk,
            )
            .err()
            .unwrap_or(0)
    }
    #[unsafe(no_mangle)]
    extern "C" fn fixture_free(k: Key, object: u32) {
        unsafe { Linux::locked() }.retire_channels(k, object)
    }
    #[unsafe(no_mangle)]
    extern "C" fn fixture_token(k: Key, object: u32, token: u32) -> i32 {
        unsafe { Linux::locked() }
            .bind_token(k, object, token)
            .err()
            .unwrap_or(0)
    }
    #[unsafe(no_mangle)]
    extern "C" fn fixture_window(k: Key) -> i32 {
        unsafe { Linux::locked() }
            .check_window(k)
            .err()
            .unwrap_or(0)
    }
    #[unsafe(no_mangle)]
    extern "C" fn fixture_pending(
        w: &[Writeback; SLOTS],
        s: &[Semaphore; SEMAPHORES],
        i: u8,
    ) -> bool {
        slot_busy(w, s, i)
    }
}

#[cfg(not(test))]
#[unsafe(no_mangle)]
unsafe extern "C" fn fixture_space(head: *mut mirror::Client, space: u64) -> *mut mirror::Client {
    unsafe { mirror::owner_space(head, space) }
}

#[cfg(not(test))]
#[unsafe(no_mangle)]
unsafe extern "C" fn fixture_queue_with_comparison(
    mut work: usb_dock_worker::linux::Work,
    k: usb_dock_layout::linux::Key,
    done: &mut bool,
) -> bool {
    use usb_dock_layout::Registry;
    let mut r = unsafe { usb_dock_layout::linux::Linux::locked() };
    let q = r.view(k);
    // A comparison is cancellable before it touches the GPU.
    *r.tables(k).unwrap().comparison = 8192;
    let p = usb_dock_worker::worker_queue(&mut r, &mut work, k, &q);
    *done |= p.done;
    p.open
}

#[cfg(not(test))]
#[unsafe(no_mangle)]
extern "C" fn fixture_reset(b: &mut usb_dock_recovery::Binding) {
    b.end_batch();
}

// Each mock page holds a Linux reference count. At address 1 simulate
// close and remap between pin and lookup, reusing even the shadow address.
// Keeping the old page alive forces the replacement to use another page.
#[cfg(not(test))]
#[unsafe(no_mangle)]
extern "C" fn fixture_bell_page(address: usize, backing: &mut [i32; 2]) -> *mut i32 {
    assert!(matches!(backing[0], 0 | 1));
    assert_eq!(backing[1], 0);
    let replaced = address == 1 && backing[0] == 1;
    &mut backing[usize::from(replaced)]
}
