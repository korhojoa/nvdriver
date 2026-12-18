//! Failure lifetime for the USB pump. A client can outlive every queue
//! mapping when its UVM mirrors still hold references.

// Linux transport errors that cannot be retried on this binding.
pub(super) const ENODEV: i32 = -19;
pub(super) const ESHUTDOWN: i32 = -108;
pub(super) const ESTALE: i32 = -116;

// Linux holds probe_lock across each transition, including the interval
// between reserving a mapping and publishing it or undoing the reservation.
// Only a fresh PCI binding may clear a failed SRAM transfer or removal.
#[derive(Default)]
#[repr(C)]
pub(crate) struct Binding {
    maps: usize,
    batch: i32,
    device: i32,
    rejected: bool,
    stopped: bool,
}

impl Binding {
    pub(super) fn failure(&self) -> i32 {
        if self.batch != 0 {
            self.batch
        } else {
            self.device
        }
    }

    pub(super) fn record_batch_error(&mut self, rc: i32) {
        nv_rs_usb_client_failure(&mut self.batch, rc);
    }

    pub(super) fn client_rejected(&self) -> bool {
        self.rejected && self.device == 0
    }

    pub(super) fn clear_client_error(&mut self) {
        self.batch = 0;
        self.rejected = false;
    }

    pub(super) fn end_batch(&mut self) {
        self.clear_client_error();
        self.stopped = false;
    }

    // Only the first transition to stopped wakes waiters. Removal after
    // an earlier fault changes the binding, never the cause for live files.
    pub(super) fn stop_error(&mut self, removed: bool) -> i32 {
        if removed {
            self.device = ENODEV;
        }
        let rc = self.failure();
        if self.stopped || rc == 0 {
            return 0;
        }
        self.batch = rc;
        self.stopped = true;
        rc
    }
}

#[unsafe(no_mangle)]
pub(crate) extern "C" fn nv_rs_usb_map_open(
    b: &mut Binding,
    available: bool,
    attached: bool,
    current: u32,
    requested: u32,
    first: &mut bool,
) -> i32 {
    *first = false;
    let rc = b.failure();
    if rc != 0 {
        return rc;
    }
    if !available {
        return -28;
    }
    if attached != (b.maps != 0) || (attached && current != requested) {
        return ESTALE;
    }
    let Some(count) = b.maps.checked_add(1) else {
        return -75;
    };
    *first = count == 1;
    b.maps = count;
    0
}

#[unsafe(no_mangle)]
pub(crate) extern "C" fn nv_rs_usb_map_close(b: &mut Binding) -> bool {
    let Some(count) = b.maps.checked_sub(1) else {
        return false;
    };
    b.maps = count;
    if count != 0 {
        return false;
    }
    b.end_batch();
    true
}

#[derive(Default, Clone, Copy)]
#[repr(C)]
pub struct Retry {
    until: usize,
    pub(super) pending: bool,
}

pub(super) fn deadline_reached(now: usize, deadline: usize) -> bool {
    now.wrapping_sub(deadline) as isize >= 0
}

impl Retry {
    pub(super) fn retry_due(&self, now: usize) -> bool {
        deadline_reached(now, self.until)
    }

    pub(super) fn elapsed(&mut self, now: usize, ticks: usize) -> bool {
        if !self.pending {
            self.pending = true;
            self.until = now.wrapping_add(ticks);
        }
        self.retry_due(now)
    }
}

/// Keep the first cause until the client is actually destroyed. In
/// particular, closing a failed file does not reset a surviving mirror.
#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_client_failure(error: &mut i32, rc: i32) -> i32 {
    if *error == 0 {
        *error = rc;
    }
    *error
}

/// Only a successful transfer clears its retry window. A previous stage
/// failure always wins, even if a cleanup operation fails differently.
pub(super) fn transfer_failed(
    retry: &mut Retry,
    batch: &mut i32,
    rc: i32,
    now: usize,
    ticks: usize,
) -> bool {
    if rc == 0 {
        retry.pending = false;
        return false;
    }
    if *batch == 0 && (matches!(rc, ESTALE | ENODEV | ESHUTDOWN) || retry.elapsed(now, ticks)) {
        *batch = rc;
    }
    true
}

/// The GPU may still be fetching earlier entries. Only the progress
/// deadline moves with that channel. USB retry deadlines stay fixed.
pub(super) fn progress_expired(
    outstanding: bool,
    until: &mut usize,
    now: usize,
    ticks: usize,
) -> bool {
    if outstanding {
        let later = now.wrapping_add(ticks);
        if later.wrapping_sub(*until) as isize > 0 {
            *until = later;
        }
        return false;
    }
    now.wrapping_sub(*until) as isize > 0
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_final_close_releases_a_failed_batch() {
        let mut b = Binding::default();
        let mut first = false;
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, false, 0, 73, &mut first),
            0
        );
        assert!(first);
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, true, 73, 73, &mut first),
            0
        );
        assert!(!first);
        assert_eq!(b.stop_error(false), 0);
        b.batch = -5;
        assert_eq!(b.stop_error(false), -5);
        assert_eq!(b.stop_error(false), 0);
        assert!(!nv_rs_usb_map_close(&mut b));
        assert_eq!(
            nv_rs_usb_map_open(&mut b, false, false, 0, 73, &mut first),
            -5
        );
        assert!(nv_rs_usb_map_close(&mut b));
        assert!(!b.stopped && b.failure() == 0);
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, false, 0, 74, &mut first),
            0
        );
        assert!(first);
    }

    #[test]
    fn disconnect_preserves_first_failure_and_blocks_reuse() {
        for cause in [0, -5] {
            let mut b = Binding {
                maps: 1,
                batch: cause,
                ..Default::default()
            };
            if cause != 0 {
                assert_eq!(b.stop_error(false), cause);
            }
            assert_eq!(b.stop_error(true), if cause == 0 { ENODEV } else { 0 });
            assert_eq!(b.stop_error(true), 0);
            assert_eq!(b.failure(), if cause == 0 { ENODEV } else { cause });
            assert!(nv_rs_usb_map_close(&mut b));
            assert_eq!(b.failure(), ENODEV);
            assert_eq!(
                nv_rs_usb_map_open(&mut b, true, false, 0, 73, &mut false),
                ENODEV
            );
        }
    }

    #[test]
    fn binding_failure_prevents_client_only_recovery() {
        let mut b = Binding {
            maps: 1,
            ..Default::default()
        };
        b.batch = -34;
        b.rejected = true;
        assert!(b.client_rejected());
        b.device = -5;
        assert!(!b.client_rejected());
        assert_eq!(b.stop_error(false), -34);
        assert!(nv_rs_usb_map_close(&mut b));
        assert_eq!(b.failure(), -5);
        assert!(!nv_rs_usb_map_close(&mut b));
        assert_eq!(b.maps, 0);
    }

    #[test]
    fn failed_reservation_never_consumes_or_retires_a_slot() {
        let mut b = Binding::default();
        let mut first = true;
        assert_eq!(
            nv_rs_usb_map_open(&mut b, false, false, 0, 73, &mut first),
            -28
        );
        assert!(!first);
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, true, 73, 73, &mut first),
            ESTALE
        );
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, false, 0, 73, &mut first),
            0
        );
        assert!(first);
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, true, 73, 74, &mut first),
            ESTALE
        );
        assert!(nv_rs_usb_map_close(&mut b));
        b.maps = usize::MAX;
        assert_eq!(
            nv_rs_usb_map_open(&mut b, true, true, 73, 73, &mut first),
            -75
        );
        assert_eq!(b.maps, usize::MAX);
    }

    #[test]
    fn client_failure_survives_file_replacement() {
        let mut old = 0;
        let mut fresh = 0;
        assert_eq!(nv_rs_usb_client_failure(&mut old, -5), -5);
        assert_eq!(nv_rs_usb_client_failure(&mut old, -19), -5);
        assert_eq!(nv_rs_usb_client_failure(&mut old, 0), -5);
        assert_eq!(nv_rs_usb_client_failure(&mut fresh, 0), 0);
    }
    #[test]
    fn channel_progress_cannot_extend_a_transfer_retry() {
        let mut retry = Retry::default();
        let mut batch = 0;
        let mut until = usize::MAX;
        for now in [usize::MAX - 2, usize::MAX, 0, 1, 2] {
            assert!(transfer_failed(&mut retry, &mut batch, -5, now, 5));
            assert!(!progress_expired(true, &mut until, now, 5));
            assert_eq!(retry.until, 2);
            assert_eq!(batch, if now == 2 { -5 } else { 0 });
        }
        assert_eq!(until, 7);
        assert!(!progress_expired(false, &mut until, 7, 5));
        assert!(progress_expired(false, &mut until, 8, 5));
    }
    #[test]
    fn successful_retry_and_terminal_disconnect() {
        let mut retry = Retry::default();
        let mut batch = 0;
        assert!(transfer_failed(&mut retry, &mut batch, -5, 10, 5));
        assert!(!transfer_failed(&mut retry, &mut batch, 0, 14, 5));
        assert!(transfer_failed(&mut retry, &mut batch, -5, 15, 5));
        assert_eq!((batch, retry.until), (0, 20));
        assert!(transfer_failed(&mut retry, &mut batch, -19, 16, 5));
        assert!(transfer_failed(&mut retry, &mut batch, -5, 20, 5));
        assert_eq!(batch, -19);
    }
}

#[test]
fn first_pipe_error_survives_cancel_and_cleanup() {
    // [O] In a recorded failure, a transfer timed out before the failed drain. A later successful
    // request cannot establish completion of the original transfer.
    let mut error = 0;
    for rc in [-110, -71, 0] {
        assert_eq!(nv_rs_usb_client_failure(&mut error, rc), -110);
    }
}
