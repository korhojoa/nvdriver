//! Virtual PCI function published by the USB bridge. Only the low
//! command bits and nonvirtual extended registers reach the device.
//! Linux serializes cache access with cfg_lock and drains under io.

use crate::le::idx;
const BARS: usize = 6;
const BAR: usize = 0x10;
const COMMAND: usize = 4;
const ROM: usize = 0x30;
const PENDING: usize = 16;
const ABSENT: i32 = 0x86;
const FAILED: i32 = 0x88;

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
struct Write {
    offset: u16,
    width: u8,
    reserved: u8,
    value: u32,
}

#[repr(C)]
struct Config {
    bytes: [u8; 4096],
    sizes: [u64; BARS],
    flags: [u32; BARS],
    pending: [Write; PENDING],
    count: u32,
    error: i32,
    pm: u8,
    msi: u8,
}

const _: () =
    assert!(core::mem::offset_of!(Config, pm) == 4304 && core::mem::size_of::<Write>() == 8);

// Physical BARs and their virtual-to-physical resource numbers remain
// immutable after publication. USB I/O can read them outside cfg_lock.
#[repr(C)]
#[derive(Default)]
pub(super) struct Bars {
    pub(super) bus: [u64; BARS],
    pub(super) size: [u64; BARS],
    flags: [u32; BARS],
    pub(super) real: [i32; BARS],
}

fn align_bar(base: u64, size: u64) -> Result<u64, i32> {
    if size < 16 || !size.is_power_of_two() {
        return Err(-22);
    }
    let mask = size - 1;
    Ok(base.checked_add(mask).ok_or(-28)? & !mask)
}

impl Bars {
    // Preserve the bridge's two address pools and 2 MiB minimum spacing.
    // Probe each low/high pair in order. Never probe past BAR5.
    fn assign(
        &mut self,
        mut next: [u64; 2],
        mut config: impl FnMut(usize, Option<u32>) -> Result<u32, i32>,
    ) -> Result<(), i32> {
        let mut slot = 0;
        while slot < BARS {
            let at = BAR + slot * 4;
            let info = config(at, None)?;
            if info & 1 != 0 {
                slot += 1;
                continue;
            }
            let wide = info & 6 == 4;
            if wide && slot + 1 == BARS {
                return Err(-22);
            }
            let pool = usize::from(info & 8 != 0);
            let mut probe = |reg| {
                config(reg, Some(u32::MAX))?;
                config(reg, None)
            };
            let lo = probe(at)? & !15;
            let size = if wide {
                ((u64::from(probe(at + 4)?) << 32) | u64::from(lo)).wrapping_neg()
            } else {
                u64::from(lo.wrapping_neg())
            };
            if size != 0 {
                let base = align_bar(next[pool], size)?;
                let end = base.checked_add(size).ok_or(-28)?;
                if !wide && end > 1 << 32 {
                    return Err(-28);
                }
                next[pool] = align_bar(end, 1 << 21)?;
                config(at, Some(base as u32))?;
                if wide {
                    config(at + 4, Some((base >> 32) as u32))?;
                }
                self.bus[slot] = base;
                self.size[slot] = size;
                self.flags[slot] = info & 15;
            }
            slot += 1 + usize::from(wide);
        }
        Ok(())
    }
}

type ConfigIo = unsafe extern "C" fn(*mut core::ffi::c_void, u8, u32, *mut u32, u32, bool) -> i32;

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_assign_bars(
    bars: &mut Bars,
    device: *mut core::ffi::c_void,
    bus: u8,
    mem: u64,
    pref: u64,
    io: ConfigIo,
) -> i32 {
    bars.assign([mem, pref], |reg, write| {
        let mut value = write.unwrap_or(0);
        // SAFETY: probe holds io and owns the unpublished device. The
        // transport uses only its USB buffers and this synchronous word.
        let rc = unsafe { io(device, bus, reg as u32, &mut value, 4, write.is_some()) };
        if rc == 0 {
            Ok(value)
        } else {
            Err(rc)
        }
    })
    .err()
    .unwrap_or(0)
}

pub(super) fn bar_resource(bars: &Bars, slot: i32, offset: u64, len: u64, range_error: i32) -> i32 {
    let Some(&real) = bars.real.get(slot as usize) else {
        return -22;
    };
    let Some(&size) = bars.size.get(real as usize) else {
        return -22;
    };
    if (offset | len) & 3 != 0 {
        return -22;
    }
    if size == 0 || offset > size || len > size - offset {
        return range_error;
    }
    real
}

pub(super) const VIRTUAL_BAR_SLOTS: usize = 2;

impl Config {
    // All virtual memory BARs are 64-bit pairs. Upper halves never
    // resolve to a standalone resource on the physical bus.
    fn publish(&mut self, bars: &mut Bars, mut base: u64, last: u64) -> Result<(), i32> {
        for (slot, source) in bars.real.iter_mut().enumerate() {
            *source = -1;
            self.sizes[slot] = 0;
            self.flags[slot] = 0;
            idx::put_u32(&mut self.bytes, BAR + slot * 4, 0);
        }
        let mut slot = 0;
        for (i, &size) in bars.size.iter().enumerate() {
            if size == 0 {
                continue;
            }
            if slot >= BARS {
                return Err(-28);
            }
            let aligned = align_bar(base, size)?;
            base = aligned.checked_add(size).ok_or(-28)?;
            if base - 1 > last {
                return Err(-28);
            }
            bars.real[slot] = i as i32;
            self.sizes[slot] = size;
            self.flags[slot] = (bars.flags[i] & !6) | 4;
            idx::put_u64(
                &mut self.bytes,
                BAR + 4 * slot,
                aligned | u64::from(self.flags[slot]),
            );
            slot += VIRTUAL_BAR_SLOTS;
        }
        idx::put_u32(&mut self.bytes, ROM, 0);
        self.pm = 0;
        self.msi = 0;
        let mut cap = self.bytes[0x34] & !3;
        for _ in 0..48 {
            if cap < 0x40 {
                break;
            }
            match self.bytes[cap as usize] {
                1 => self.pm = cap,
                5 => self.msi = cap,
                _ => {}
            }
            cap = self.bytes[cap as usize + 1] & !3;
        }
        self.bytes[0x3c] = 0;
        self.bytes[0x3d] = 0;
        Ok(())
    }

    fn access(&self, devfn: u32, offset: i32, width: i32) -> Option<usize> {
        let start = usize::try_from(offset).ok()?;
        (devfn == 0
            && matches!(width, 1 | 2 | 4)
            && start <= self.bytes.len() - width as usize
            && start.is_multiple_of(width as usize))
        .then_some(start)
    }

    fn store_bar(&mut self, offset: usize) {
        let slot = (offset - BAR) / 4;
        let low = slot & !1;
        let address = BAR + 4 * low;
        let value = match self.sizes[low] {
            0 => 0,
            size => {
                (idx::u64(&self.bytes, address) & !(size - 1) & !15) | u64::from(self.flags[low])
            }
        };
        idx::put_u64(&mut self.bytes, address, value);
    }

    fn forward(&self, offset: usize) -> bool {
        let inside = |base: u8, n| base != 0 && offset.wrapping_sub(base as usize) < n;
        offset == COMMAND || (offset >= 0x40 && !inside(self.pm, 8) && !inside(self.msi, 0x18))
    }
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_config_publish(
    c: &mut Config,
    bars: &mut Bars,
    base: u64,
    last: u64,
) -> i32 {
    c.publish(bars, base, last).err().unwrap_or(0)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_config_read(
    c: &Config,
    devfn: u32,
    where_: i32,
    width: i32,
    out: *mut u32,
) -> i32 {
    let start = c.access(devfn, where_, width).filter(|_| c.error == 0);
    let value = start.map_or(u32::MAX, |at| match width {
        1 => u32::from(c.bytes[at]),
        2 => u32::from(idx::u16(&c.bytes, at)),
        _ => idx::u32(&c.bytes, at),
    });
    // SAFETY: PCI supplies one writable word, possibly uninitialized.
    unsafe { out.write(value) };
    if start.is_some() {
        0
    } else {
        ABSENT
    }
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_config_write(
    c: &mut Config,
    devfn: u32,
    where_: i32,
    width: i32,
    value: u32,
) -> i32 {
    let Some(at) = c.access(devfn, where_, width) else {
        return ABSENT;
    };
    let forward = c.forward(at);
    if c.error != 0 || (forward && c.count as usize >= PENDING) {
        return FAILED;
    }
    if (ROM..ROM + 4).contains(&at) {
        return 0;
    }
    match width {
        1 => c.bytes[at] = value as u8,
        2 => idx::put_u16(&mut c.bytes, at, value as u16),
        _ => idx::put_u32(&mut c.bytes, at, value),
    }
    if (BAR..BAR + 4 * BARS).contains(&at) {
        c.store_bar(at)
    }
    if !forward {
        return 0;
    }
    let mut write = Write {
        offset: at as u16,
        width: width as u8,
        reserved: 0,
        value,
    };
    if at == COMMAND {
        write.width = 2;
        write.value = u32::from(idx::u16(&c.bytes, COMMAND) & 6);
    }
    c.pending[c.count as usize] = write;
    c.count += 1;
    0
}

#[unsafe(no_mangle)]
unsafe extern "C" fn nv_rs_usb_config_drain(c: &mut Config, out: *mut Write) -> i32 {
    if c.error != 0 {
        return c.error;
    }
    let n = core::mem::take(&mut c.count);
    // SAFETY: the adapter reserves PENDING stack entries. Detach
    // before USB I/O so later writes stay in the next batch.
    for (i, &write) in c.pending.iter().take(n as usize).enumerate() {
        unsafe { out.add(i).write_volatile(write) }
    }
    n as i32
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_usb_config_fail(c: &mut Config, error: i32) {
    super::usb_dock_recovery::nv_rs_usb_client_failure(&mut c.error, error);
    c.count = 0;
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    pub(in super::super) fn publish(bars: &mut Bars) {
        empty().publish(bars, 0x10000000, 0xffffffff).unwrap();
    }
    fn empty() -> Config {
        // All fields are integers. PCI allocates zeroed instance storage.
        unsafe { core::mem::zeroed() }
    }
    fn read(c: &Config, at: i32, width: i32) -> u32 {
        let mut out = 0;
        assert_eq!(
            unsafe { nv_rs_usb_config_read(c, 0, at, width, &mut out) },
            0
        );
        out
    }

    #[test]
    fn physical_bar_pairs_and_virtual_access_bounds() {
        let mut bars = Bars::default();
        let mut words = [0u32, 12, 0, 12, 0, 1];
        let masks = [0xff000000, 0xf000000c, u32::MAX, 0xfe00000c, u32::MAX, 0];
        let mut writes = Vec::new();
        bars.assign([0x10000000, 1 << 35], |reg, write| {
            let i = (reg - BAR) / 4;
            if let Some(value) = write {
                words[i] = if value == u32::MAX {
                    masks[i]
                } else {
                    writes.push((i, value));
                    value
                };
            }
            Ok(words[i])
        })
        .unwrap();
        assert_eq!(
            writes,
            [(0, 0x10000000), (1, 0), (2, 8), (3, 0x10000000), (4, 8)]
        );
        assert_eq!(bars.size, [1 << 24, 1 << 28, 0, 1 << 25, 0, 0]);
        assert_eq!(
            nv_rs_usb_config_publish(&mut empty(), &mut bars, 1 << 38, (1 << 38) + (1 << 30) - 1),
            0
        );
        assert_eq!(bars.real, [0, -1, 1, -1, 3, -1]);
        let resolve = |slot, offset, len| bar_resource(&bars, slot, offset, len, -34);
        for slot in [-1, 1, 3, 5, 6] {
            assert_eq!(resolve(slot, 0, 4), -22)
        }
        assert_eq!(resolve(4, 0, 4), 3);
        assert_eq!(resolve(2, (1 << 28) - 4, 4), 1);
        assert_eq!(resolve(2, 1 << 28, 4), -34);
        assert_eq!(resolve(2, u64::MAX - 3, 4), -34);
        assert_eq!(resolve(2, 2, 4), -22);
    }

    #[test]
    fn invalid_pair_and_transport_failure_stop_before_another_write() {
        let mut bars = Bars::default();
        let mut accessed = Vec::new();
        assert_eq!(
            bars.assign([0; 2], |reg, write| {
                accessed.push((reg, write));
                Ok(if reg == BAR + 20 { 4 } else { 1 })
            }),
            Err(-22)
        );
        assert_eq!(accessed.len(), 6);
        assert_eq!(accessed.last(), Some(&(BAR + 20, None)));
        assert_eq!(
            bars.assign([0; 2], |reg, write| match (reg, write) {
                (BAR, None) => Ok(4),
                (BAR, Some(u32::MAX)) => Err(-5),
                _ => panic!("continued after transport failure"),
            }),
            Err(-5)
        );
        assert_eq!(bars.size, [0; 6]);
    }
    #[test]
    fn bar_probe_and_capability_ownership() {
        let mut c = empty();
        c.bytes[0x34] = 0x43;
        c.bytes[0x40] = 1;
        c.bytes[0x41] = 0x60;
        c.bytes[0x60] = 5;
        c.bytes[0x61] = 0x40;
        let sizes = [0x1000000, 0, 0x10000000, 0, 0x2000000, 0];
        let flags = [0, 0, 8, 0, 0, 0];
        let mut bars = Bars {
            size: sizes,
            flags,
            ..Default::default()
        };
        assert_eq!(
            nv_rs_usb_config_publish(&mut c, &mut bars, 1 << 35, (1 << 35) + 0x3fffffff),
            0
        );
        assert_eq!(bars.real, [0, -1, 2, -1, 4, -1]);
        assert_eq!((read(&c, 0x18, 4), read(&c, 0x1c, 4)), (0x1000000c, 8));
        for (reg, expected) in [(0x18, 0xf000000c), (0x1c, u32::MAX), (0x30, 0)] {
            assert_eq!(nv_rs_usb_config_write(&mut c, 0, reg, 4, u32::MAX), 0);
            assert_eq!(read(&c, reg, 4), expected);
        }
        for at in [0x40, 0x47, 0x60, 0x77] {
            assert_eq!(nv_rs_usb_config_write(&mut c, 0, at, 1, 7), 0);
            assert_eq!(read(&c, at, 1), 7);
        }
        assert_eq!(c.count, 0);
        assert_eq!(nv_rs_usb_config_write(&mut c, 0, 4, 4, u32::MAX), 0);
        assert_eq!(read(&c, 4, 2), 0xffff);
        assert_eq!(
            (c.pending[0].offset, c.pending[0].width, c.pending[0].value),
            (4, 2, 6)
        );
    }

    #[test]
    fn malformed_access_and_bar_layout_fail_without_publication() {
        let mut c = empty();
        for (dev, at, width) in [
            (1, 0, 4),
            (0, -1, 1),
            (0, i32::MAX, 4),
            (0, 4096, 1),
            (0, 4095, 2),
            (0, 4, 0),
            (0, 4, 3),
            (0, 4, 8),
            (0, 5, 2),
        ] {
            let mut out = 0;
            assert_eq!(
                unsafe { nv_rs_usb_config_read(&c, dev, at, width, &mut out) },
                ABSENT
            );
            assert_eq!(out, u32::MAX);
            assert_eq!(nv_rs_usb_config_write(&mut c, dev, at, width, 42), ABSENT);
        }
        assert_eq!(c.count, 0);
        for (sizes, base, err) in [
            ([4096; 6], 0, -28),
            ([3; 6], 0, -22),
            ([4096; 6], u64::MAX, -28),
        ] {
            assert_eq!(
                nv_rs_usb_config_publish(
                    &mut c,
                    &mut Bars {
                        size: sizes,
                        ..Default::default()
                    },
                    base,
                    u64::MAX
                ),
                err
            );
        }
    }

    #[test]
    fn failed_detached_batch_discards_new_writes_and_stays_terminal() {
        let mut c = empty();
        for i in 0..PENDING {
            assert_eq!(nv_rs_usb_config_write(&mut c, 0, 0x80, 4, i as u32), 0)
        }
        assert_eq!(nv_rs_usb_config_write(&mut c, 0, 0x80, 4, 999), FAILED);
        assert_eq!(read(&c, 0x80, 4), 15);
        let mut batch = [Write::default(); PENDING];
        assert_eq!(
            unsafe { nv_rs_usb_config_drain(&mut c, batch.as_mut_ptr()) },
            16
        );
        assert_eq!(nv_rs_usb_config_write(&mut c, 0, 0x80, 4, 123), 0);
        for (i, w) in batch.iter().enumerate() {
            assert_eq!(w.value, i as u32)
        }
        nv_rs_usb_config_fail(&mut c, -5);
        nv_rs_usb_config_fail(&mut c, -19);
        assert_eq!(c.count, 0);
        assert_eq!(
            unsafe { nv_rs_usb_config_drain(&mut c, batch.as_mut_ptr()) },
            -5
        );
        assert_eq!(nv_rs_usb_config_write(&mut c, 0, 0x40, 4, 1), FAILED);
        assert_eq!(
            unsafe { nv_rs_usb_config_read(&c, 0, 0x80, 4, &mut 0) },
            ABSENT
        );
    }
}
