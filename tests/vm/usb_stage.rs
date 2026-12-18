//! The PCI EDU fixture has no dock SRAM or copy engine. Its RM adapter
//! still links the shared range callbacks. Reject staging even if an EDU
//! request reaches them. The real transfer code lives in usb_dock_stage.rs.
use core::ffi::c_void;

#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_stage_bytes() -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_pipeline_candidate(_bytes: u64) -> bool {
    false
}

// The pump asks the dock adapter for these firmware features. EDU has no dock.
#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_list_sample() -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_postlude() -> bool {
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn nv_rs_usb_stage_range(
    _pci: *mut c_void,
    _span: *const c_void,
    _times: *mut u64,
    error: &mut i32,
    batch: &mut i32,
    _host_failure: &mut bool,
) -> i32 {
    const ENODEV: i32 = -19;
    *error = ENODEV;
    *batch = ENODEV;
    ENODEV
}

#[test]
fn edu_has_no_usb_window() {
    use core::ptr::{null, null_mut};
    assert_eq!(nv_rs_usb_stage_bytes(), 0);
    assert!(!nv_rs_usb_pipeline_candidate(u64::MAX));
    let (mut error, mut batch) = (0, 0);
    let rc = nv_rs_usb_stage_range(
        null_mut(),
        null(),
        null_mut(),
        &mut error,
        &mut batch,
        &mut false,
    );
    assert_eq!((rc, error, batch), (-19, -19, -19));
}
