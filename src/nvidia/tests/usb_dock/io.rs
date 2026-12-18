//! In-memory staging window for the Linux adapter fixture.
use super::usb_dock_stage::Transport;
use core::ffi::c_void;

#[cfg(not(test))]
unsafe extern "C" {
    static mut device: [u8; 16384];
}

#[cfg(test)]
#[allow(non_upper_case_globals)]
static mut device: [u8; 16384] = [0; 16384];

pub(super) struct Port {
    src: *const u8,
    dst: *mut u8,
    bytes: usize,
}

impl Port {
    #[allow(unused_variables, unused_mut)]
    pub(super) unsafe fn pipeline(
        gpu: u32,
        dst: u64,
        bytes: u64,
        src: *const u8,
        times: &mut [u64; 3],
        postlude: *mut c_void,
        mut fill: impl FnMut(u64, *mut u8, u64) -> i32,
    ) -> Result<u64, i32> {
        Ok(0)
    }
    pub(super) const BYTES: u32 = 16384;
    pub(super) unsafe fn new(
        _: *mut c_void,
        _: u32,
        _: u64,
        n: u32,
        src: *const u8,
        dst: *mut u8,
        _: u64,
    ) -> Self {
        Self {
            src,
            dst,
            bytes: n as usize,
        }
    }
}

impl Transport for Port {
    fn now(&self) -> u64 {
        0
    }
    fn copy(&mut self, _: bool) -> i32 {
        0
    }
    fn arm(&mut self) -> i32 {
        0
    }
    fn write(&mut self) -> i32 {
        assert!(self.bytes <= Self::BYTES as usize);
        // SAFETY: the single-threaded fixture supplies independent buffers.
        unsafe {
            core::ptr::copy_nonoverlapping(self.src, (&raw mut device).cast(), self.bytes);
        }
        0
    }
    fn finish(&mut self, receive: bool) -> i32 {
        if !receive {
            return -5;
        }
        // SAFETY: the validated length fits the simulated staging window.
        unsafe {
            core::ptr::copy_nonoverlapping((&raw const device).cast(), self.dst, self.bytes);
        }
        0
    }
}
