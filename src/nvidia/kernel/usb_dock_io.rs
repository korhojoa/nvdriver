//! Linux USB and copy-engine operations for the dock staging window.
use super::{
    ga10x_gsp::{self, USB_SRAM_BOOT, USB_SRAM_BUS, USB_SRAM_QUEUE},
    gsp_route,
    usb_dock_stage::Transport,
};
use core::ffi::c_void;

unsafe extern "C" {
    fn nv_rs_usb_direct_upload() -> bool;
    fn nv_rs_usb_short_dispatch() -> bool;
    fn nv_rs_usb_dispatch_limit() -> u32;
    fn nv_rs_pci_usb_sram_read_begin(pci: *mut c_void, off: u32, len: u64) -> i32;
    fn nv_rs_pci_usb_sram_read_finish(
        pci: *mut c_void,
        off: u32,
        dst: *mut u8,
        len: u64,
        go: bool,
    ) -> i32;
}

pub(super) struct Port {
    pci: *mut c_void,
    gpu: u32,
    phys: u64,
    bytes: u64,
    windows: u64,
    src: *const u8,
    dst: *mut u8,
}

impl Port {
    /// # Safety
    /// The caller holds the RM and staging locks and preflights both spans.
    pub(super) unsafe fn pipeline(
        gpu: u32,
        dst: u64,
        bytes: u64,
        src: *const u8,
        times: &mut [u64; 3],
        postlude: *mut c_void,
        mut fill: impl FnMut(u64, *mut u8, u64) -> i32,
    ) -> Result<u64, i32> {
        let geom = geometry();
        use super::{
            ga10x, usb_dock_scrub as ce,
            usb_dock_transport::{geometry, sentinel},
        };
        let size = geom.payload as u64;
        let capacity = geom.pipeline_chunks(bytes, false);
        if capacity == 0 {
            return Ok(0);
        }
        let Some(g) = ga10x::get(gpu).filter(|g| g.mem.usb_dock()) else {
            return Ok(0);
        };
        let direct = !src.is_null() && unsafe { nv_rs_usb_direct_upload() };
        let slots = if direct { 2 } else { capacity };
        // The dispatch path stages directly into the USB flights. Keep the two zeroed
        // halves for cancellation without reallocating them on every kick.
        // Any failure or ordinary pipeline use drops the allocation.
        let len = slots * geom.half;
        let mut unused = direct;
        let mut reserve = if direct {
            g.dock_scrub.reserve.take()
        } else {
            None
        };
        if reserve.as_mut().is_some_and(|b| b.get().len() != len) {
            reserve = None;
        }
        let Ok(mut buffer) = reserve.map_or_else(|| ga10x_gsp::Bytes::zeroed(len), Ok) else {
            return Ok(0);
        };
        let mut done = 0;
        let mut ahead = ce::Lookahead::default();
        let limit = if direct {
            unsafe { nv_rs_usb_dispatch_limit() }.min(254)
        } else {
            0
        };
        loop {
            let left = bytes - done;
            let chunks = geom.pipeline_chunks(left, direct);
            if chunks == 0 {
                break;
            }
            let count = ce::pipe_count(g, chunks)?;
            let span = left.min(count as u64 * size);
            if count == 0 {
                break;
            }
            let start = ga10x_gsp::now_ns();
            if limit != 0
                && g.dock_scrub.dispatch_ready()
                && (span == geom.group as u64
                    || (count >= 4 && unsafe { nv_rs_usb_short_dispatch() }))
            {
                let size = span;
                let groups = ((bytes - done) / size).min(u64::from(limit)) as u8;
                unsafe {
                    ce::dispatch_upload(
                        g,
                        dst + done,
                        src.add(done as usize),
                        groups,
                        span as usize,
                        buffer.get(),
                        // Only the final upload may publish. The pump keeps
                        // this optional request live through this call.
                        if groups == 1 && span == left {
                            postlude
                                .cast::<crate::usb_dock_transport::Postlude<'_>>()
                                .as_mut()
                        } else {
                            None
                        },
                    )
                }?;
                done += u64::from(groups) * size;
                times[1] = times[1].wrapping_add(ga10x_gsp::now_ns().wrapping_sub(start));
                continue;
            }
            unused = false;
            let wire = &mut buffer.get()[..count.min(slots) * geom.half];
            for (i, chunk) in wire.chunks_exact_mut(geom.half).enumerate() {
                let at = done + i as u64 * size;
                if src.is_null() {
                    let rc = fill(at, chunk.as_mut_ptr(), size);
                    if rc != 0 {
                        return Err(rc);
                    }
                } else {
                    // SAFETY: disjoint private storage and the pinned range.
                    unsafe {
                        crate::system_memory_ffi::nv_rs_copy_owned(
                            chunk.as_mut_ptr().cast(),
                            src.add(at as usize).cast(),
                            geom.payload,
                        )
                    };
                }
                nv_rs_core::le::idx::put_u32(&mut chunk[..], geom.half - 4, sentinel(i));
            }
            let ready = ga10x_gsp::now_ns();
            times[0] = times[0].wrapping_add(ready.wrapping_sub(start));
            // SAFETY: the preflight covers all count payloads through return.
            let source = if direct {
                unsafe { src.add(done as usize) }
            } else {
                core::ptr::null()
            };
            unsafe {
                ce::pipe_upload(
                    g,
                    dst + done,
                    wire,
                    span as usize,
                    source,
                    &mut ahead,
                    left - span,
                )
            }?;
            times[1] = times[1].wrapping_add(ga10x_gsp::now_ns().wrapping_sub(ready));
            done += span;
        }
        if unused && done != 0 {
            g.dock_scrub.reserve = Some(buffer);
        }
        Ok(done)
    }

    pub(super) const BYTES: u32 = (USB_SRAM_QUEUE - USB_SRAM_BOOT) as u32;

    /// # Safety
    /// The caller pins the PCI object and buffer for one synchronous chunk
    /// and holds the RM lock covering the copy-engine channel.
    pub(super) unsafe fn new(
        pci: *mut c_void,
        gpu: u32,
        phys: u64,
        n: u32,
        src: *const u8,
        dst: *mut u8,
        windows: u64,
    ) -> Self {
        Self {
            pci,
            gpu,
            windows,
            phys,
            bytes: n.into(),
            src,
            dst,
        }
    }
}

impl Transport for Port {
    fn now(&self) -> u64 {
        ga10x_gsp::now_ns()
    }
    fn write(&mut self) -> i32 {
        // SAFETY: upload buffer and PCI object are held through this call.
        unsafe {
            ga10x_gsp::nv_rs_pci_usb_sram_write(
                self.pci,
                USB_SRAM_BOOT as u32,
                self.src,
                self.bytes,
            )
        }
    }
    fn arm(&mut self) -> i32 {
        // SAFETY: the caller holds the PCI object through finish.
        unsafe { nv_rs_pci_usb_sram_read_begin(self.pci, USB_SRAM_BOOT as u32, self.bytes) }
    }
    fn copy(&mut self, upload: bool) -> i32 {
        let sram = USB_SRAM_BUS + USB_SRAM_BOOT;
        if upload {
            gsp_route::dock_copy_range(
                self.gpu,
                self.phys,
                false,
                sram,
                true,
                self.bytes,
                self.windows,
            )
        } else {
            gsp_route::nv_rs_usb_dock_ce_copy_out(self.gpu, sram, self.phys, self.bytes)
        }
    }
    fn finish(&mut self, receive: bool) -> i32 {
        // SAFETY: only called after arm succeeds, with the original buffer.
        unsafe {
            nv_rs_pci_usb_sram_read_finish(
                self.pci,
                USB_SRAM_BOOT as u32,
                self.dst,
                self.bytes,
                receive,
            )
        }
    }
}
