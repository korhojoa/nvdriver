//! Zeroes video memory with a kernel copy-engine channel when the GPU is behind the USB dock.
//!
//! Over the dock the CPU writes video memory at about 4 MB/s, so a large allocation cannot be zeroed
//! by the CPU. The GPU also cannot reach system memory, so the channel buffer (pushbuffer, GPFIFO and
//! completion semaphore) is in kernel-side video memory (`KchanConfig::channel_in_video`). Each range
//! is one physical memset push (`gv100_ce_scrub::encode_memset_zero_push`, up to 1 GiB) ending with a
//! semaphore release. The CPU writes the push and its GPFIFO entry, then GP_PUT in USERD, then the
//! doorbell, and reads the semaphore until it holds the push's sequence number. The dock delivers no
//! interrupts, so completion is read, not signaled.
//!
//! The same channel copies between video memory and the dock SRAM (`copy`), which the GPU reaches at
//! its bus address. The submission pump moves large mirror ranges that way: the dock takes bulk data
//! into its SRAM much faster than BAR writes or reads.

use crate::ga10x::Ga10xGpu;
use crate::ga10x_gsp;
use crate::ga10x_kchan::{self, KchanConfig, KchanNotes, KernelCeChannel};
use nv_rs_core::gpu::gv100_ce_scrub as ce;
use nv_rs_core::gpu::kchan::{
    kernel_client, Geometry, Handles, Spec, MEMORY_UNCACHED, OS04_FLAGS_CHANNEL_SKIP_SCRUBBER,
};

/// Channel buffer: pushbuffer at 0, GPFIFO at `GPFIFO_OFFSET`, semaphore at `SEM_OFFSET`.
const GPFIFO_OFFSET: u32 = 0x2000;
const GPFIFO_ENTRIES: u32 = 512;
const SEM_OFFSET: u32 = 0x3000;
const PB_VA: u64 = 0x0000_0010_0000_0000;
/// `NVC56F` USERD `GP_PUT` (`clc56f.h`, `Nvc56fControl` offset 0x8c).
const USERD_GP_PUT: u64 = 0x8c;
/// `NV_VIRTUAL_FUNCTION_DOORBELL` (BAR0 0xb80000 + 0x30090): the channel's work-submit token.
const DOORBELL: u32 = 0x00bb_0090;
/// Wait for one push. A 1 GiB memset takes a few milliseconds on the GPU; reads cost about 1 ms each.
const WAIT_NS: u64 = 2_000_000_000;
const MARKER: u32 = 0x5c5c_5c5c;
/// Memsets of a channel whose result is read back (`zero`).
const SELF_CHECKS: u64 = 16;

const SPEC: Spec = Spec {
    handles: Handles {
        client: kernel_client::SCRUB,
        device: 0xcaf0_0010,
        subdevice: 0xcaf0_0011,
        vaspace: 0xbaba_0052,
        channel: 0xbaba_0055,
        copy: 0xbaba_0056,
        group: 0xcaf0_0012,
        error_notifier: 0xbaba_0053,
        userd: 0xbaba_0054,
    },
    request_flags: OS04_FLAGS_CHANNEL_SKIP_SCRUBBER,
    uvm_owned: false,
    extra: None,
    geometry: Geometry {
        channel_pages: 4,
        channel_size: 4 * 0x1000,
        gpfifo_offset: GPFIFO_OFFSET,
        gpfifo_entries: GPFIFO_ENTRIES,
        pb_va: PB_VA,
        notifier_va: 0x0000_0010_0010_0000,
        notifier_size: 0x30,
        zero_word: None,
        channel_cache: MEMORY_UNCACHED,
        userd_page: None,
    },
};

fn slot(g: &mut Ga10xGpu) -> &mut KernelCeChannel {
    &mut g.dock_scrub.ch
}

const CONFIG: KchanConfig = KchanConfig {
    spec: SPEC,
    request_userd_sysmem: false,
    slot,
    pick_ce: ga10x_kchan::pick_first_async_ce,
    notes: KchanNotes {
        copy_engine: b"usb dock scrub: copy engine (type, runlist, PBDMA, GRCE)\0",
        chosen: b"usb dock scrub: chosen copy engine (index, runlist, PBDMA, type)\0",
        rpc: b"usb dock scrub: RPC (step, object, status, errno)\0",
        mapped: b"usb dock scrub: channel buffer mapped (address, runs, pages, cache)\0",
        built: b"usb dock scrub: channel ready (ChID, TSG, token, VA space root)\0",
        userd: b"usb dock scrub: USERD (system memory, address, reason)\0",
        client_free: b"usb dock scrub: client freed (status, errno)\0",
        free_unconfirmed: b"usb dock scrub: client free not confirmed, buffers kept (ChID, TSG)\0",
        tlb_failed: b"usb dock scrub: TLB invalidate failed, buffers kept (ChID, TSG)\0",
        ids_kept: b"usb dock scrub: ids kept (ChID, TSG, instance block)\0",
    },
    channel_in_video: true,
};

/// Scrub channel state of one GPU. Valid all-zero (no channel).
pub(crate) struct DockScrub {
    pub ch: KernelCeChannel,
    ready: bool,
    /// The build failed or a push did not complete: no further use this session.
    broken: bool,
    put: u32,
    seq: u32,
    /// Ranges and bytes zeroed this session (logged at `stop`).
    count: u64,
    bytes: u64,
    /// Copies and bytes copied this session (`copy`, logged at `stop`).
    copies: u64,
    copied: u64,
    /// Time in ns of all pushes: writing the push and GPFIFO entry, the FB flush, GP_PUT and the
    /// doorbell, the wait; and the semaphore reads (logged at `stop`).
    t: [u64; 5],
    /// GPFIFO entries for `COPY_WORDS` pushes, written once (`gp_fixed_all`); `gp_other`: entries
    /// since rewritten for a push of another length.
    gp: [u32; 2 * GPFIFO_ENTRIES as usize],
    gp_other: [u64; GPFIFO_ENTRIES as usize / 64],
    gp_fixed_all: bool,
    /// The word at `ZERO_OFFSET` is written.
    zero_ready: bool,
    /// Push being built (here, not on the stack: a zeroed stack array compiles to `memset`).
    push: [u32; COPY_SLOT_OFFSET as usize / 4],
    pipe_ready: bool,
    // Never contains an application payload. Taken under the staging lock.
    pub(super) reserve: Option<ga10x_gsp::Bytes>,
    fence: u8,
    batches: u64,
    piped: u64,
    // Unpublished slots from the last contiguous BAR1 write, in words.
    prepared: core::ops::Range<usize>,
    drained: bool,
}

/// `NVC56F_DMA_INCR_OPCODE` method header.
const fn method(subch: u32, mthd: u32, count: u32) -> u32 {
    (1 << 29) | (count << 16) | (subch << 13) | (mthd >> 2)
}

/// `NVC56F_DMA_NONINCR_OPCODE` method header: `count` words all to `mthd`.
const fn method_non_inc(subch: u32, mthd: u32, count: u32) -> u32 {
    (3 << 29) | (count << 16) | (subch << 13) | (mthd >> 2)
}

/// Length of every copy push (padded), so that its GPFIFO entries are written only once.
const COPY_WORDS: usize = 32;
/// Copy pushes rotate through `COPY_SLOTS` slots from `COPY_SLOT_OFFSET` of the channel buffer
/// (other pushes, at most 4 KiB, start at 0).
const COPY_SLOT_OFFSET: u32 = 0x1000;
const COPY_SLOTS: u32 = 32;
/// A word kept zero in the channel buffer: the source of the 4-byte write that starts an SRAM read.
const ZERO_OFFSET: u32 = SEM_OFFSET + 0x10;
use crate::usb_dock_transport::DOCK_CQ_BUS;

/// NVC56F_GP_ENTRY0 GET (address 31:2), ENTRY1 GET_HI (7:0) and LENGTH in words (30:10) of a
/// push of `words` at `va`.
const fn gp_entry(va: u64, words: usize) -> [u32; 2] {
    [
        va as u32,
        ((va >> 32) as u32 & 0xff) | ((words as u32) << 10),
    ]
}

/// The channel, built at first use. `false`: none (the build failed, or a push did not complete).
fn channel(g: &mut Ga10xGpu) -> bool {
    if g.dock_scrub.broken {
        return false;
    }
    if !g.dock_scrub.ready {
        if let Err(f) = ga10x_kchan::build(g, &CONFIG) {
            ga10x_gsp::error(
                g.pci,
                b"usb dock scrub: no channel (step, status, errno)\0",
                f.step as u64,
                u64::from(f.status),
                ga10x_kchan::errno_note(Some(f.errno)),
                0,
            );
            g.dock_scrub.broken = true;
            return false;
        }
        g.dock_scrub.ready = true;
    }
    true
}

/// Next semaphore value of the channel (never 0, the value at build).
fn next_seq(g: &mut Ga10xGpu) -> u32 {
    let s = &mut g.dock_scrub;
    s.seq = next_sequence(s.seq);
    s.seq
}

fn next_sequence(seq: u32) -> u32 {
    seq.wrapping_add(1).max(1)
}

/// Where the push of GPFIFO entry `put` goes in the channel buffer: a `COPY_WORDS` push in one of
/// `COPY_SLOTS` slots at `COPY_SLOT_OFFSET` (a push the caller did not wait for is not overwritten
/// before `COPY_SLOTS` more), any other at 0 (those are always waited for).
const fn push_offset(put: u32, words: usize) -> u32 {
    if words == COPY_WORDS {
        COPY_SLOT_OFFSET + (put % COPY_SLOTS) * (COPY_WORDS as u32 * 4)
    } else {
        0
    }
}

/// Writes `push[..words]` and its GPFIFO entry, then GP_PUT and the doorbell; does not wait.
fn submit(g: &mut Ga10xGpu, words: usize, write_words: usize) {
    g.dock_scrub.drained = false;
    let (pb, userd, token) = (
        g.dock_scrub.ch.pb_video,
        g.dock_scrub.ch.userd,
        g.dock_scrub.ch.token,
    );
    let put = g.dock_scrub.put;
    g.dock_scrub.put = (put + 1) % GPFIFO_ENTRIES;
    let next = g.dock_scrub.put;
    let t0 = ga10x_gsp::now_ns();
    // Entries for COPY_WORDS pushes are written once for the whole ring; a push of another length
    // rewrites its entry, which is written again before a fixed-length push uses it.
    let gp = pb + u64::from(GPFIFO_OFFSET);
    if words == COPY_WORDS && !g.dock_scrub.gp_fixed_all {
        let s = &mut g.dock_scrub;
        for (i, e) in s.gp.as_chunks_mut::<2>().0.iter_mut().enumerate() {
            *e = gp_entry(
                PB_VA + u64::from(push_offset(i as u32, COPY_WORDS)),
                COPY_WORDS,
            );
            s.gp_other[i / 64] &= !(1u64 << (i % 64));
        }
        s.gp_fixed_all = true;
        g.mem.wr32_words(gp, &g.dock_scrub.gp);
    }
    let (slot, bit) = (put as usize / 64, 1u64 << (put % 64));
    let at = push_offset(put, words);
    if words != COPY_WORDS || g.dock_scrub.gp_other[slot] & bit != 0 {
        g.mem.wr32_words(
            gp + u64::from(put) * 8,
            &gp_entry(PB_VA + u64::from(at), words),
        );
        if words == COPY_WORDS {
            g.dock_scrub.gp_other[slot] &= !bit;
        } else {
            mark_variable(&mut g.dock_scrub, put);
        }
    }
    if write_words != 0 {
        g.mem
            .wr32_words(pb + u64::from(at), &g.dock_scrub.push[..write_words]);
    }
    let t1 = ga10x_gsp::now_ns();
    // No FB flush: the writes above and below go through BAR1 and BAR0 as posted PCIe writes,
    // one USB request after the other, so they reach the GPU in order, and the host engine reads
    // video memory through the same L2. (Each flush cost about 5 ms over the dock.)
    g.mem.wr32_words(userd + USERD_GP_PUT, &[next]);
    g.mem.regs.wr(DOORBELL, token);
    g.dock_scrub.t[0] += t1 - t0;
    g.dock_scrub.t[2] += ga10x_gsp::now_ns() - t1;
}

/// Runs `push[..words]` (it ends with a release of `seq`) and waits until it completed. `false`: it
/// did not complete in `WAIT_NS` (logged with `what`, `addr` and `bytes`); the channel is not used
/// again.
fn run(
    g: &mut Ga10xGpu,
    words: usize,
    write_words: usize,
    seq: u32,
    what: &'static [u8],
    addr: u64,
    bytes: u64,
) -> bool {
    submit(g, words, write_words);
    wait_release(g, seq, what, addr, bytes)
}

fn wait_release(g: &mut Ga10xGpu, seq: u32, what: &'static [u8], addr: u64, bytes: u64) -> bool {
    let (pb, userd) = (g.dock_scrub.ch.pb_video, g.dock_scrub.ch.userd);
    let start = ga10x_gsp::now_ns();
    while {
        g.dock_scrub.t[4] += 1;
        // BAR1 when the channel buffer is in the kernel pool's window: one read, no window move
        g.mem.rd32_fast(pb + u64::from(SEM_OFFSET)) != seq
    } {
        if ga10x_gsp::now_ns() - start > WAIT_NS {
            ga10x_gsp::error(
                g.pci,
                what,
                addr,
                bytes,
                u64::from(g.mem.rd32(userd + USERD_GP_PUT - 4)),
                u64::from(g.mem.rd32(pb + u64::from(SEM_OFFSET))),
            );
            g.dock_scrub.broken = true;
            return false;
        }
        ga10x_gsp::sleep_us(200);
    }
    g.dock_scrub.drained = true;
    g.dock_scrub.t[3] += ga10x_gsp::now_ns() - start;
    true
}

/// `NVC3B5_SET_SRC_PHYS_MODE_TARGET_COHERENT_SYSMEM` (`clc3b5.h`): a bus address, here the dock SRAM.
const PHYS_MODE_SYSMEM: u32 = 1;

/// Pads `push[..words]` to `COPY_WORDS` with LINE_LENGTH_IN writes at its end (the next launch
/// sets it again) and returns the new length. A pad of one word cannot be made: that push, and a
/// longer one, keep their length.
fn pad(push: &mut [u32], words: usize) -> usize {
    if words + 2 > COPY_WORDS {
        return words;
    }
    let n = (COPY_WORDS - words - 1) as u32;
    push[words] = method_non_inc(ce::SUBCH_CE, ce::METHOD_LINE_LENGTH_IN, n);
    // black_box: as in le::idx::zero, so the fill does not become a memset call
    for w in &mut push[words + 1..COPY_WORDS] {
        *w = core::hint::black_box(0);
    }
    COPY_WORDS
}

/// Starts a copy of `bytes` from video memory `src` to the dock SRAM at bus address `sram`, then a
/// 4-byte write to the dock's completion queue, which makes the dock send the SRAM range the
/// caller armed for reading. Does not wait: the data arriving over USB is the completion. `None`:
/// no channel; `Some(false)`: the push could not be built.
pub(crate) fn copy_out(g: &mut Ga10xGpu, sram: u64, src: u64, bytes: u64) -> Option<bool> {
    if !channel(g) {
        return None;
    }
    let class = g.ce_classes()?.copy;
    if !g.dock_scrub.zero_ready {
        g.mem
            .wr32_words(g.dock_scrub.ch.pb_video + u64::from(ZERO_OFFSET), &[0]);
        g.dock_scrub.zero_ready = true;
    }
    let zero = g.dock_scrub.ch.pb_video + u64::from(ZERO_OFFSET);
    let seq = next_seq(g);
    let s = &mut g.dock_scrub;
    s.push[0] = method(ce::SUBCH_CE, ce::METHOD_SET_OBJECT, 1);
    s.push[1] = class;
    let Some((n, covered)) = ce::encode_memcopy_push(
        sram,
        src,
        bytes,
        PB_VA + u64::from(SEM_OFFSET),
        seq,
        &mut s.push[2..],
    ) else {
        s.broken = true;
        return Some(false);
    };
    if covered != bytes {
        return Some(false);
    }
    // SET_SRC_PHYS_MODE (source, destination): video memory to the SRAM; the trigger copy below
    // uses the same modes (a zero word in video memory to the completion queue).
    s.push[4] = PHYS_MODE_SYSMEM;
    let mut w = n + 2;
    for v in [
        method(ce::SUBCH_CE, ce::METHOD_OFFSET_IN_UPPER, 4),
        ((zero >> 32) as u32) & 0x1_ffff,
        zero as u32,
        ((DOCK_CQ_BUS >> 32) as u32) & 0x1_ffff,
        DOCK_CQ_BUS as u32,
        method(ce::SUBCH_CE, ce::METHOD_LINE_LENGTH_IN, 1),
        4,
        method(ce::SUBCH_CE, ce::METHOD_LAUNCH_DMA, 1),
        ce::LAUNCH_DMA_PHYS_MEMCOPY_FLUSH,
    ] {
        s.push[w] = v;
        w += 1;
    }
    let words = pad(&mut s.push, w);
    s.prepared = 0..0;
    if unsafe { nv_rs_usb_generic() } {
        if post_commands(g, words).is_err() {
            g.dock_scrub.broken = true;
            return Some(false);
        }
    } else {
        submit(g, words, words);
    }
    g.dock_scrub.copies += 1;
    g.dock_scrub.copied += bytes;
    Some(true)
}

struct CopyPush {
    class: u32,
    src: u64,
    src_sys: bool,
    dst_sys: bool,
    bytes: u64,
}

impl CopyPush {
    fn encode(&self, dst: u64, seq: u32, push: &mut [u32]) -> Option<usize> {
        let Self {
            class,
            src,
            src_sys,
            dst_sys,
            bytes,
        } = *self;
        push[0] = method(ce::SUBCH_CE, ce::METHOD_SET_OBJECT, 1);
        push[1] = class;
        let (n, covered) = ce::encode_memcopy_push(
            dst,
            src,
            bytes,
            PB_VA + u64::from(SEM_OFFSET),
            seq,
            &mut push[2..],
        )?;
        if covered != bytes {
            return Some(0);
        }
        // The push starts with SET_SRC_PHYS_MODE (2 words: source, destination), both LOCAL_FB.
        if src_sys {
            push[3] = PHYS_MODE_SYSMEM;
        }
        if dst_sys {
            push[4] = PHYS_MODE_SYSMEM;
        }
        Some(pad(push, n + 2))
    }

    // Only the first slot is published. Each subsequent call must regenerate
    // and match every word before using a prepared slot. A download, memset
    // or channel teardown discards the rest. Never cross the slot boundary
    // or write ahead until a waited push has drained earlier submissions.
    fn stage(
        &self,
        s: &mut DockScrub,
        words: usize,
        windows: u64,
        mut dst: u64,
        mut seq: u32,
    ) -> usize {
        if words == COPY_WORDS && s.drained && self.src_sys && !self.dst_sys && windows != 0 {
            let at = s.prepared.start;
            if at < s.prepared.end
                && s.push[..words]
                    .iter()
                    .zip(&s.push[at..at + words])
                    .all(|(a, b)| a == b)
            {
                s.prepared.start += words;
                return 0;
            }
            let slots = windows.min(u64::from(COPY_SLOTS - s.put % COPY_SLOTS)) as usize;
            let mut end = words;
            for push in s.push[words..].chunks_exact_mut(words).take(slots - 1) {
                let Some(next) = dst.checked_add(self.bytes) else {
                    break;
                };
                dst = next;
                seq = next_sequence(seq);
                if self.encode(dst, seq, push) != Some(words) {
                    break;
                }
                end += words;
            }
            s.prepared = words..end;
            return end;
        }
        s.prepared = 0..0;
        words
    }
}

/// Copies `bytes` from `src` to `dst` (physical addresses; `*_sys`: a bus address outside video
/// memory, the dock SRAM) with the copy engine and waits until it completed. `None`: no channel;
/// `Some(false)`: the copy did not complete.
pub(crate) fn copy(
    g: &mut Ga10xGpu,
    dst: u64,
    dst_sys: bool,
    src: u64,
    src_sys: bool,
    bytes: u64,
    windows: u64,
) -> Option<bool> {
    if !channel(g) {
        return None;
    }
    let class = g.ce_classes()?.copy;
    let seq = next_seq(g);
    let s = &mut g.dock_scrub;
    let cmd = CopyPush {
        class,
        src,
        src_sys,
        dst_sys,
        bytes,
    };
    let Some(words) = cmd.encode(dst, seq, &mut s.push) else {
        s.broken = true;
        return Some(false);
    };
    if words == 0 {
        return Some(false);
    }
    let what = b"usb dock copy: copy not complete (destination, bytes, GP_GET, semaphore)\0";
    if src_sys && !dst_sys && unsafe { nv_rs_usb_generic() } {
        // Match the waited upload path. The list request always carries its own ring
        // entry and exact push. Never reuse a previous prepared range.
        s.prepared = 0..0;
        if post_commands(g, words).is_err() || !wait_release(g, seq, what, dst, bytes) {
            g.dock_scrub.broken = true;
            return Some(false);
        }
    } else {
        let write_words = cmd.stage(s, words, windows, dst, seq);
        if !run(g, words, write_words, seq, what, dst, bytes) {
            return Some(false);
        }
    }
    g.dock_scrub.copies += 1;
    g.dock_scrub.copied += bytes;
    Some(true)
}

use crate::usb_dock_recovery::{ENODEV, ESHUTDOWN};
use crate::usb_dock_transport::{
    drive_pipe, geometry, sentinel, PipeData, FENCE_BUS, HALF, PIPE_MAX,
};
use core::ffi::c_void;
use ga10x_gsp::{USB_SRAM_BOOT, USB_SRAM_BUS, USB_SRAM_QUEUE};
use nv_rs_core::uvm::pushbuffer::{HOST_SEM_ADDR_LO, SUBCH_HOST};

// Three private, uncached system pages in the scrub channel's VA space,
// immediately beyond its four video pages. Only the two marker words
// and the controller's fence are referenced by virtual address.
const PIPE_VA: u64 = PB_VA + 4 * 4096;
const FENCE_VA: u64 = PIPE_VA + 2 * 4096 + (FENCE_BUS & 4095);
const _: () = assert!(
    USB_SRAM_BOOT + 2 * HALF as u64 <= USB_SRAM_QUEUE
        && PIPE_VA + 3 * 4096 <= SPEC.geometry.notifier_va
);

unsafe extern "C" {
    fn nv_rs_usb_generic() -> bool;
    fn nv_rs_pci_usb_pipe(
        pci: *mut c_void,
        ctx: *mut c_void,
        run: unsafe extern "C" fn(*mut c_void, *mut c_void) -> i32,
    ) -> i32;
}

pub(crate) fn pipe_count(g: &mut Ga10xGpu, limit: usize) -> Result<usize, i32> {
    let geom = geometry();
    if !channel(g) {
        return Ok(0);
    }
    if g.dock_scrub.pipe_ready {
        return Ok(limit);
    }
    let root = g.dock_scrub.ch.vas_root;
    for (i, pa) in [
        USB_SRAM_BUS + USB_SRAM_BOOT + geom.half as u64 - 4096,
        USB_SRAM_BUS + USB_SRAM_BOOT + 2 * geom.half as u64 - 4096,
        FENCE_BUS & !4095,
    ]
    .into_iter()
    .enumerate()
    {
        g.mem.map4k(root, PIPE_VA + i as u64 * 4096, pa, true)?;
    }
    g.mem.fb_flush()?;
    g.mem.tlb_invalidate(root)?;
    // Qualify both resident markers and the controller fence before
    // publishing any wait that needs data from a later transfer.
    Ok(2)
}

extern "C" fn pipe_now() -> u64 {
    ga10x_gsp::now_ns()
}

fn pipe_push(
    out: &mut [u32],
    class: u32,
    dst: u64,
    bytes: usize,
    base: u8,
    seq: u32,
) -> Option<usize> {
    let geom = geometry();
    let count = bytes.div_ceil(geom.payload);
    let mut at = 0;
    for i in 0..count {
        let half = (i & 1) as u64;
        let marker = PIPE_VA + half * 4096 + 4092;
        // [D] The same methods as uvm_hal_turing_host_semaphore_acquire in the
        // NVIDIA 580.178.04 UVM driver: ACQ_CIRC_GEQ, 32-bit payload,
        // acquire switch TSG enabled.
        for value in [
            method(SUBCH_HOST, HOST_SEM_ADDR_LO, 5),
            marker as u32 & !3,
            ((marker >> 32) & 255) as u32,
            sentinel(i),
            0,
            0x1003,
            method(ce::SUBCH_CE, ce::METHOD_SET_OBJECT, 1),
            class,
        ] {
            *out.get_mut(at)? = value;
            at += 1;
        }
        let (sem, value) = if i + 1 == count {
            (PB_VA + u64::from(SEM_OFFSET), seq)
        } else {
            (FENCE_VA, u32::from(base.wrapping_add(i as u8 + 1)))
        };
        let len = (bytes - i * geom.payload).min(geom.payload) as u64;
        let (n, covered) = ce::encode_memcopy_push(
            dst.checked_add((i * geom.payload) as u64)?,
            USB_SRAM_BUS + USB_SRAM_BOOT + half * geom.half as u64,
            len,
            sem,
            value,
            out.get_mut(at..)?,
        )?;
        if covered != len {
            return None;
        }
        out[at + 1] = PHYS_MODE_SYSMEM;
        at += n;
    }
    Some(at)
}

// Local to one preflighted range. Only the CPU shadow may be
// overwritten while the GPU reads the current push from VRAM.
#[derive(Default)]
pub(super) struct Lookahead {
    encoded: Option<(u64, usize, u32, u8, u32, usize)>,
}
#[cfg(test)]
use crate::usb_dock_transport::PUSH_WORDS;
use crate::usb_dock_transport::{
    dispatch_addr, dispatch_fence, drive_dispatch, Dispatch, COMMAND_WORDS,
};

fn post_commands(g: &mut Ga10xGpu, words: usize) -> Result<(), i32> {
    use crate::usb_dock_transport::{drive_list, Segment, Submission};
    let s = &mut g.dock_scrub;
    let put = s.put;
    let next = (put + 1) % GPFIFO_ENTRIES;
    let at = push_offset(put, words);
    let entry = gp_entry(PB_VA + u64::from(at), words);
    let pb = s.ch.pb_video;
    let gp = pb + u64::from(GPFIFO_OFFSET) + u64::from(put) * 8;
    // The firmware arms only one SuperSpeed packet for a list request. Stage the unpublished
    // suffix via the regular BAR stream. The short list still contains the
    // ring entry, push header, PUT and doorbell, in that order.
    let push = g
        .mem
        .pt_wc_off(pb + u64::from(at), (words * 4) as u64)
        .ok_or(-22)?;
    let (head, tail) = s.push[..words].split_at(words.min(COPY_WORDS));
    let writes = [
        Segment {
            bar: 1,
            offset: g.mem.pt_wc_off(gp, 8).ok_or(-22)?,
            data: &entry,
        },
        Segment {
            bar: 1,
            offset: push,
            data: head,
        },
        Segment {
            bar: 1,
            offset: g.mem.pt_wc_off(s.ch.userd + USERD_GP_PUT, 4).ok_or(-22)?,
            data: core::slice::from_ref(&next),
        },
        Segment {
            bar: 0,
            offset: u64::from(DOORBELL),
            data: core::slice::from_ref(&s.ch.token),
        },
    ];
    let mut list = Submission {
        tag: s.seq as u8,
        writes: &writes,
        suffix: if tail.is_empty() {
            None
        } else {
            Some(Segment {
                bar: 1,
                offset: push + (head.len() * 4) as u64,
                data: tail,
            })
        },
    };
    s.drained = false;
    // The synchronous callback holds the BAR window and retires its OUT.
    let rc =
        unsafe { nv_rs_pci_usb_pipe(g.pci, core::ptr::from_mut(&mut list).cast(), drive_list) };
    if rc != 0 {
        return Err(rc);
    }
    s.put = next;
    mark_variable(s, put);
    Ok(())
}

struct Packet {
    span: usize,
    class: u32,
    token: u32,
    dst: u64,
    seq: u32,
    put: u32,
    base: u8,
}

impl Packet {
    fn encode(
        &mut self,
        group: u8,
        pb: u64,
        userd: u64,
        bell: u64,
        out: &mut [u32],
    ) -> Result<(), i32> {
        let geom = geometry();
        let chunks = self.span.div_ceil(geom.payload);
        if !(4..=PIPE_MAX).contains(&chunks)
            || (self.span != geom.group && group != 0)
            || out.len() != 16 + chunks * COMMAND_WORDS
            || self.put >= GPFIFO_ENTRIES
        {
            return Err(-22);
        }
        let next = (self.put + 1) % GPFIFO_ENTRIES;
        let seq = next_sequence(self.seq);
        let dst = self
            .dst
            .checked_add(u64::from(group) * geom.group as u64)
            .ok_or(-22)?;
        let base = dispatch_fence(self.base, PIPE_MAX, group);
        let words = pipe_push(&mut out[16..], self.class, dst, self.span, base, seq).ok_or(-5)?;
        if words != chunks * COMMAND_WORDS {
            return Err(-5);
        }
        let entry = gp_entry(PB_VA, words);
        dispatch_addr(
            out,
            0,
            pb + u64::from(GPFIFO_OFFSET) + u64::from(self.put) * 8,
        );
        out[2] = entry[0];
        out[3] = entry[1];
        dispatch_addr(out, 4, pb);
        dispatch_addr(out, 6, userd);
        out[8] = next;
        dispatch_addr(out, 9, bell);
        out[11] = self.token;
        dispatch_addr(out, 12, pb + u64::from(SEM_OFFSET));
        out[14] = seq;
        out[15] = u32::from_le_bytes(if self.span == geom.group {
            [0x53, 2, base, group]
        } else {
            [0x53, 3, base, chunks as u8]
        });
        self.put = next;
        self.seq = seq;
        Ok(())
    }
}

impl DockScrub {
    // A queued download has no waited sequence. Use the existing waited
    // path for the first group after it before allowing chained dispatch.
    pub(super) fn dispatch_ready(&self) -> bool {
        self.pipe_ready && self.drained
    }
}

/// # Safety
/// Caller holds the same staging lock as pipe_upload, and pins all group payloads.
pub(super) unsafe fn dispatch_upload(
    g: &mut Ga10xGpu,
    dst: u64,
    src: *const u8,
    groups: u8,
    span: usize,
    wire: &mut [u8],
    postlude: Option<&mut crate::usb_dock_transport::Postlude<'_>>,
) -> Result<(), i32> {
    let geom = geometry();
    let class = g.ce_classes().ok_or(-5)?.copy;
    let s = &mut g.dock_scrub;
    if !s.dispatch_ready() || wire.len() != 2 * geom.half {
        return Err(-22);
    }
    let pb = g
        .mem
        .pt_wc_off(s.ch.pb_video, u64::from(SEM_OFFSET) + 4)
        .ok_or(-22)?;
    let userd = g.mem.pt_wc_off(s.ch.userd + USERD_GP_PUT, 4).ok_or(-22)?;
    let mut packet = Packet {
        span,
        class,
        token: s.ch.token,
        dst,
        seq: s.seq,
        put: s.put,
        base: s.fence,
    };
    let mut encode = |i, p, u, b, w: &mut [u32]| packet.encode(i, p, u, b, w);
    let mut job = Dispatch {
        pb,
        userd,
        bell: DOORBELL,
        groups,
        span,
        tag: s.fence,
        src,
        now: pipe_now,
        published: 0,
        completed: 0,
        encode: &mut encode,
        postlude,
    };
    s.prepared = 0..0;
    s.drained = false;
    // SAFETY: Linux holds both mutexes and retires all DMA before returning.
    let rc =
        unsafe { nv_rs_pci_usb_pipe(g.pci, core::ptr::from_mut(&mut job).cast(), drive_dispatch) };
    if matches!(rc, ENODEV | ESHUTDOWN) {
        s.broken = true;
        return Err(rc);
    }
    for _ in 0..job.published {
        mark_variable(s, s.put);
        s.put = (s.put + 1) % GPFIFO_ENTRIES;
        s.seq = next_sequence(s.seq);
    }
    s.drained = job.completed == job.published;
    if rc != 0 {
        if !s.drained {
            let seq = s.seq;
            let abort = unsafe { release_waits(g.pci, wire) };
            if abort == 0 {
                wait_release(
                    g,
                    seq,
                    b"usb dock: dispatch drain timeout\0",
                    dst,
                    span as u64,
                );
            }
        }
        g.dock_scrub.broken = true;
        return Err(rc);
    }
    let count = u64::from(groups);
    let chunks = span.div_ceil(geom.payload);
    s.fence = dispatch_fence(s.fence, chunks, groups);
    s.batches += count;
    s.piped += count * span as u64;
    s.copies += count * chunks as u64;
    s.copied += count * span as u64;
    Ok(())
}

unsafe fn release_waits(pci: *mut c_void, wire: &mut [u8]) -> i32 {
    let geom = geometry();
    for end in [geom.half, 2 * geom.half] {
        nv_rs_core::le::idx::put_u32(wire, end - 4, sentinel(PIPE_MAX));
    }
    unsafe {
        ga10x_gsp::nv_rs_pci_usb_sram_write(
            pci,
            USB_SRAM_BOOT as u32,
            wire.as_ptr(),
            (2 * geom.half) as u64,
        )
    }
}

fn mark_variable(s: &mut DockScrub, put: u32) {
    s.gp_other[put as usize / 64] |= 1u64 << (put % 64);
}

/// # Safety
/// A non-null direct source covers span readable bytes until return.
pub(super) unsafe fn pipe_upload(
    g: &mut Ga10xGpu,
    dst: u64,
    wire: &mut [u8],
    span: usize,
    direct: *const u8,
    ahead: &mut Lookahead,
    remaining: u64,
) -> Result<(), i32> {
    let geom = geometry();
    let count = span.div_ceil(geom.payload);
    let slots = if direct.is_null() { count } else { 2 };
    if !(2..=PIPE_MAX).contains(&count) || wire.len() != slots * geom.half {
        return Err(-22);
    }
    let class = g.ce_classes().ok_or(-5)?.copy;
    let seq = next_seq(g);
    let s = &mut g.dock_scrub;
    let base = s.fence;
    let words = match ahead.encoded.take() {
        Some((d, n, c, b, q, w)) if (d, n, c, b, q) == (dst, span, class, base, seq) => w,
        _ => pipe_push(&mut s.push, class, dst, span, base, seq).ok_or(-5)?,
    };
    s.prepared = 0..0;
    let preload = |p: *const u8| unsafe {
        ga10x_gsp::nv_rs_pci_usb_sram_write(g.pci, USB_SRAM_BOOT as u32, p, (2 * geom.half) as u64)
    };
    let rc = preload(wire.as_ptr());
    if rc != 0 {
        return Err(rc);
    }
    if unsafe { nv_rs_usb_generic() } {
        if let Err(rc) = post_commands(g, words) {
            // No replay or SRAM reuse after ambiguous publication.
            g.dock_scrub.broken = true;
            return Err(rc);
        }
    } else {
        submit(g, words, words);
    }
    let bytes = span as u64;
    let next = (remaining / geom.payload as u64).min(PIPE_MAX as u64) as usize;
    let next_fence = dispatch_fence(base, count, 1);
    let mut prepare = || {
        if next < 4 {
            return;
        }
        let Some(target) = dst.checked_add(bytes) else {
            return;
        };
        let q = next_sequence(seq);
        let next = next * geom.payload;
        ahead.encoded = pipe_push(&mut g.dock_scrub.push, class, target, next, next_fence, q)
            .map(|w| (target, next, class, next_fence, q, w));
    };
    let mut batch = PipeData {
        ahead: Some(&mut prepare),
        direct,
        wire: wire.as_ptr(),
        count,
        span,
        offset: USB_SRAM_BOOT as u32,
        base,
        now: pipe_now,
    };
    // SAFETY: Linux calls back synchronously and reaps any in-flight
    // URB before dropping the lock or returning this borrowed pointer.
    let rc =
        unsafe { nv_rs_pci_usb_pipe(g.pci, core::ptr::from_mut(&mut batch).cast(), drive_pipe) };
    if rc != 0 && count > 2 && !matches!(rc, ENODEV | ESHUTDOWN) {
        // All destinations still belong to this failed batch. Release
        // outstanding circular waits, drain, then poison the transfer.
        // Never report these bytes as usable or retry the user request.
        let abort = unsafe { release_waits(g.pci, wire) };
        ga10x_gsp::error(
            g.pci,
            b"usb dock: pipeline failed (status, drain write, count, seq)\0",
            rc as u64,
            abort as u64,
            count as u64,
            u64::from(seq),
        );
    }
    if matches!(rc, ENODEV | ESHUTDOWN)
        || !wait_release(
            g,
            seq,
            b"usb dock: pipeline timeout (destination, bytes, GP_GET, semaphore)\0",
            dst,
            bytes,
        )
        || rc != 0
    {
        g.dock_scrub.broken = true;
        return Err(if rc != 0 { rc } else { -5 });
    }
    let s = &mut g.dock_scrub;
    s.fence = next_fence;
    s.pipe_ready = true;
    s.batches += 1;
    s.piped += bytes;
    s.copies += count as u64;
    s.copied += bytes;
    Ok(())
}

/// Zeroes `[phys, phys + bytes)` with the copy engine. `None`: no scrub channel (it could not be
/// built, or an earlier push did not complete); `Some(false)`: this push did not complete.
pub(crate) fn zero(g: &mut Ga10xGpu, phys: u64, bytes: u64) -> Option<bool> {
    if !channel(g) {
        return None;
    }
    let class = g.ce_classes()?.copy;
    // Self-check on the first memsets of a channel: markers in the first and last words must read
    // zero after the memset. Each marker access costs about 3 ms over the dock (BAR0 window), which
    // made a 2 MiB allocation cost about twice as much; Strata allocates thousands of them.
    let check = g.dock_scrub.count < SELF_CHECKS;
    let last = phys + ((bytes - 4) & !3);
    if check {
        g.mem.wr32(phys, MARKER);
        g.mem.wr32(last, MARKER);
    }
    let mut done = 0u64;
    while done < bytes {
        let seq = next_seq(g);
        let s = &mut g.dock_scrub;
        s.push[0] = method(ce::SUBCH_CE, ce::METHOD_SET_OBJECT, 1);
        s.push[1] = class;
        let Some((n, covered)) = ce::encode_memset_zero_push(
            phys + done,
            bytes - done,
            PB_VA + u64::from(SEM_OFFSET),
            seq,
            &mut s.push[2..],
        ) else {
            s.broken = true;
            return Some(false);
        };
        s.prepared = 0..0;
        if !run(
            g,
            n + 2,
            n + 2,
            seq,
            b"usb dock scrub: memset not complete (address, bytes, GP_GET, semaphore)\0",
            phys + done,
            covered,
        ) {
            return Some(false);
        }
        done += covered;
    }
    let (first, end) = if check {
        (g.mem.rd32(phys), g.mem.rd32(last))
    } else {
        (0, 0)
    };
    if first != 0 || end != 0 {
        ga10x_gsp::error(
            g.pci,
            b"usb dock scrub: memset done but range not zero (address, bytes, first word, last word)\0",
            phys,
            bytes,
            u64::from(first),
            u64::from(end),
        );
        g.dock_scrub.broken = true;
        return Some(false);
    }
    g.dock_scrub.count += 1;
    g.dock_scrub.bytes += bytes;
    Some(true)
}

/// Releases the scrub channel before GSP-RM stops. Pushes always completed or broke the channel, so
/// it is idle unless `broken` after a timeout.
pub(crate) fn stop(g: &mut Ga10xGpu) {
    g.dock_scrub.reserve = None;
    if g.dock_scrub.count != 0 {
        ga10x_gsp::note(
            g.pci,
            b"usb dock scrub: zeroed (ranges, bytes; the first 16 checked)\0",
            g.dock_scrub.count,
            g.dock_scrub.bytes,
            0,
            0,
        );
        g.dock_scrub.count = 0;
        g.dock_scrub.bytes = 0;
    }
    if g.dock_scrub.copies != 0 {
        ga10x_gsp::note(
            g.pci,
            b"usb dock copy: copies through the dock SRAM (count, bytes)\0",
            g.dock_scrub.copies,
            g.dock_scrub.copied,
            0,
            0,
        );
        g.dock_scrub.copies = 0;
        g.dock_scrub.copied = 0;
    }
    let t = g.dock_scrub.t;
    ga10x_gsp::note(
        g.pci,
        b"usb dock scrub: push time in us (write, flush, GP_PUT and doorbell, wait; semaphore reads)\0",
        t[0] / 1000,
        t[1] / 1000,
        ((t[2] / 1000) << 32) | (t[3] / 1000),
        t[4],
    );
    g.dock_scrub.t = [0; 5];
    if g.dock_scrub.ch.is_busy() {
        if g.dock_scrub.broken {
            ga10x_kchan::release(g, &CONFIG);
        } else {
            ga10x_kchan::release_idle(g, &CONFIG, || {});
        }
    }
    if g.dock_scrub.batches != 0 {
        ga10x_gsp::note(
            g.pci,
            b"usb dock: asynchronous uploads (batches, bytes)\0",
            g.dock_scrub.batches,
            g.dock_scrub.piped,
            0,
            0,
        );
    }
    g.dock_scrub.batches = 0;
    g.dock_scrub.piped = 0;
    g.dock_scrub.pipe_ready = false;
    g.dock_scrub.fence = 0;
    g.dock_scrub.drained = false;
    g.dock_scrub.prepared = 0..0;
    g.dock_scrub.ready = false;
    g.dock_scrub.gp_fixed_all = false;
    g.dock_scrub.zero_ready = false;
}

#[test]
fn partial_refill_changes_only_the_last_copy_length() {
    let geom = geometry();
    for bytes in [
        25067520usize,
        11141120,
        22282240,
        25165824,
        2785280,
        21118976,
    ] {
        let span = bytes % geom.group;
        let full = span.div_ceil(geom.payload) * geom.payload;
        let mut a = [0; PUSH_WORDS];
        let mut b = [0; PUSH_WORDS];
        let encode = |out: &mut [u32], n| pipe_push(out, 0xc6b5, 0x30000000, n, 250, 1);
        assert_eq!(encode(&mut a, span), encode(&mut b, full));
        let diffs: std::vec::Vec<_> = a.into_iter().zip(b).filter(|(l, r)| l != r).collect();
        assert_eq!(diffs, [((span % geom.payload) as u32, geom.payload as u32)]);
    }
}

#[test]
fn dispatch_matches_existing_push_across_ring_sequence_and_counter_wrap() {
    let geom = geometry();
    let mut packet = Packet {
        span: geom.group,
        class: 0xc6b5,
        token: 0x20014,
        dst: 0x30000000,
        seq: u32::MAX - 1,
        put: 511,
        base: 250,
    };
    let mut out = [0; 16 + PUSH_WORDS];
    let mut expected = [0; PUSH_WORDS];
    for i in 0..=253u8 {
        let base = 250u8.wrapping_add(i.wrapping_mul(31));
        let seq = if i == 0 { u32::MAX } else { u32::from(i) };
        let put = (511 + u32::from(i)) % 512;
        packet
            .encode(i, 0x8_0010_0000, 0x8_0012_008c, 0x10bb0090, &mut out)
            .unwrap();
        assert_eq!(out[0].swap_bytes(), 0x102000 + put * 8);
        assert_eq!(out[1].swap_bytes(), 8);
        assert_eq!(out[2..4], gp_entry(PB_VA, PUSH_WORDS));
        assert_eq!(out[4].swap_bytes(), 0x100000);
        assert_eq!(out[6].swap_bytes(), 0x12008c);
        assert_eq!(out[8], (put + 1) % 512);
        assert_eq!(out[9].swap_bytes(), 0x10bb0090);
        assert_eq!(out[10], 0);
        assert_eq!(out[11], packet.token);
        assert_eq!(out[12].swap_bytes(), 0x103000);
        assert_eq!(out[14], seq);
        assert_eq!(out[15].to_le_bytes(), [0x53, 2, base, i]);
        assert_eq!(
            pipe_push(
                &mut expected,
                packet.class,
                packet.dst + u64::from(i) * geom.group as u64,
                geom.group,
                base,
                seq
            ),
            Some(PUSH_WORDS)
        );
        assert_eq!(out[16..], expected);
        if i < 2
            && let Ok(dir) = std::env::var("NV_RS_PACKET_DIR")
        {
            let bytes: std::vec::Vec<_> = out.iter().flat_map(|w| w.to_le_bytes()).collect();
            std::fs::write(
                std::path::Path::new(&dir).join(std::format!("group{i}.bin")),
                bytes,
            )
            .unwrap();
        }
    }
    assert!(packet.encode(0, 0, 0, 0, &mut out[..8]).is_err());
}

#[test]
fn variable_dispatch_uses_exact_tail_and_rejects_chaining() {
    let geom = geometry();
    for chunks in 4..=PIPE_MAX {
        let span = if chunks == 7 {
            1 << 20
        } else {
            chunks * geom.payload - 4
        };
        assert_eq!(span.div_ceil(geom.payload), chunks);
        let mut packet = Packet {
            span,
            class: 0xc6b5,
            token: 0x20014,
            dst: 0x30000000,
            seq: u32::MAX - 1,
            put: 511,
            base: 250,
        };
        let mut out = [0; 16 + PUSH_WORDS];
        let out = &mut out[..16 + chunks * COMMAND_WORDS];
        assert!(packet.encode(1, 0, 0, 0, out).is_err());
        packet
            .encode(0, 0x8_0010_0000, 0x8_0012_008c, 0x10bb0090, out)
            .unwrap();
        assert_eq!(out[15].to_le_bytes(), [0x53, 3, 250, chunks as u8]);
        let mut expected = [0; PUSH_WORDS];
        let words =
            pipe_push(&mut expected, packet.class, packet.dst, span, 250, u32::MAX).unwrap();
        assert_eq!(out[2..4], gp_entry(PB_VA, words));
        assert_eq!(out[16..], expected[..words]);
        if let Ok(dir) = std::env::var("NV_RS_PACKET_DIR") {
            let bytes: std::vec::Vec<_> = out.iter().flat_map(|w| w.to_le_bytes()).collect();
            std::fs::write(
                std::path::Path::new(&dir).join(std::format!("short{chunks}.bin")),
                bytes,
            )
            .unwrap();
        }
    }
}
