// SPDX-License-Identifier: GPL-2.0
/*
 * GPU behind tinygrad's ASM2464PD USB3 dock firmware (USB 3801:0001 / add1:0001).
 *
 * The dock forwards single PCIe TLPs through vendor control request 0xF0 (12
 * bytes out: address low, address high, data; 8 bytes in: the completion).
 * This adapter sets the dock's bridges and the GPU BARs up, then publishes the
 * GPU on a virtual PCI root bus so the normal nvidia_rs PCI probe binds it.
 *
 * Config space of the virtual function is a cache read once from the GPU:
 * the PCI core calls config ops under a raw spinlock, where a USB transfer
 * cannot sleep. BARs are emulated at addresses inside an unused iomem window;
 * nothing maps them. Only PCI_COMMAND memory and bus-master bits reach the
 * GPU, queued and sent before the next register access. Register access goes
 * through nv_rs_usb_dock_bar_read32/write32, which sleep.
 */
#include <linux/module.h>
#include <linux/usb.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/delay.h>
#include <linux/ioport.h>
#include <linux/ktime.h>
#include "usb_dock_adapter.h"
#include "usb_dock_error.h"
#include "usb_dock_config.h"
#include "usb_dock_transport.h"
#include "memory_copy.h"

/* Vendor control requests. The stock tinygrad firmware gives the first five.
 * The PIPE firmware (https://github.com/korhojoa/asm2464pd-firmware, branch
 * pipe) adds the stream, dispatch, status and list requests. With them the
 * dock fills its SRAM and starts GPU work itself, so one USB transfer replaces
 * many TLP round trips. The status reply also reports which of these features
 * the firmware has; stock firmware does not answer the status request. */
#define DOCK_REQ_XDATA_READ 0xE4       /* read one byte of dock CPU memory at wValue */
#define DOCK_REQ_XDATA_WRITE 0xE5      /* wValue = address, wIndex low byte = value */
#define DOCK_REQ_TLP 0xF0              /* one PCIe TLP, described above */
#define DOCK_REQ_SRAM 0xF2             /* arm a bulk transfer between USB and dock SRAM */
#define DOCK_REQ_POWER 0xF3            /* wValue 1: PCIe slot power on, 0: off */
#define DOCK_REQ_STREAM 0xF4           /* PIPE: rearm streamed upload slots in dock SRAM */
#define DOCK_REQ_DISPATCH 0xF5         /* PIPE: dock writes GPFIFO entry, GP_PUT, doorbell */
#define DOCK_REQ_STATUS 0xF6           /* PIPE: 40-byte state and first fault, read-only */
#define DOCK_REQ_LIST 0xF7             /* PIPE: apply an ordered list of PCIe writes */
#define DOCK_XDATA_LTSSM 0xB450
#define DOCK_XDATA_USB_MODE 0xCC30     /* 0: USB 2.0 forced, 1: USB 3 allowed */
#define DOCK_XDATA_CPU_RESET 0xCC31    /* 1: restart the dock CPU and enumerate again */
#define DOCK_LTSSM_L0 0x78
#define DOCK_TIMEOUT_MS 5000
#define DOCK_MAX_BUS 6
#define DOCK_MEM_BASE 0x10000000ULL     /* bus address of the 32-bit window */
#define DOCK_PREF_BASE (32ULL << 30)    /* bus address of the 64-bit window */
#define DOCK_WIN_BYTES (1ULL << 30)     /* fake CPU window for the BAR resources */
#define DOCK_EP_BULK_IN 0x81
#define DOCK_EP_BULK_OUT 0x02

struct nv_rs_usb_dock {
    struct usb_device *udev;
    struct usb_interface *intf;
    struct mutex io;            /* one TLP at a time; owns buf */
    struct mutex sram_rd;       /* one SRAM read from its arm to its last bulk IN (taken before io) */
    u8 *buf;
    /* DMA scratch for block reads and writes, owned by io: allocated at probe, because a
     * 1 MiB contiguous allocation can fail later, when the page cache has filled memory */
    struct nv_rs_usb_port port;
    struct nv_rs_usb_plan armed_read;
    int pipe_error;            /* first host pipeline error under io, reset on rebind */
    u8 stream_depth;
    bool gone;
    u8 gpu_bus;
    struct nv_rs_usb_bars bars;
    spinlock_t cfg_lock;
    struct nv_rs_usb_config config;
    struct nv_rs_usb_vector vector;
    struct work_struct flush_work;
    struct delayed_work session_work;
    unsigned long session_deadline;
    bool session_open;
    u8 session_tag;
    int session_error;
    struct nv_rs_usb_bar_cache cache;
    struct resource win;
    struct resource busn;
    struct pci_host_bridge *bridge;
    struct pci_bus *bus;
};

static const struct pci_ops nv_rs_usb_dock_pci_ops;

static int dock_close_session(struct nv_rs_usb_dock *d);

/* ---- TLP transport (process context, dock->io held) ---- */

static int dock_tlp_out(struct nv_rs_usb_dock *d, u8 fmt_type, u8 byte_en, u64 addr, u32 value, u16 mode)
{
    __le32 *w = (__le32 *)d->buf;
    int rc = dock_close_session(d);
    if (rc) return rc;
    w[0] = cpu_to_le32((u32)addr);
    w[1] = cpu_to_le32((u32)(addr >> 32));
    w[2] = cpu_to_le32(value);
    rc = usb_control_msg(d->udev, usb_sndctrlpipe(d->udev, 0), DOCK_REQ_TLP,
                         USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
                         fmt_type | ((u16)byte_en << 8), mode, d->buf, 12, DOCK_TIMEOUT_MS);
    return rc == 12 ? 0 : (rc < 0 ? rc : -EIO);
}

/* Completion of the last read or config write: data, completion status, transport status. */
static int dock_tlp_in(struct nv_rs_usb_dock *d, u32 *data, u8 *cpl, u8 *ret)
{
    int rc = dock_close_session(d);
    if (rc) return rc;
    rc = usb_control_msg(d->udev, usb_rcvctrlpipe(d->udev, 0), DOCK_REQ_TLP,
                             USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
                             0, 0, d->buf, 8, DOCK_TIMEOUT_MS);
    if (rc != 8) return rc < 0 ? rc : -EIO;
    *data = le32_to_cpu(*(__le32 *)d->buf);
    *cpl = (d->buf[4] >> 5) & 7;
    *ret = d->buf[7];
    return 0;
}

static int dock_bulk(struct nv_rs_usb_dock *d, bool read, u32 n, u32 timeout, int *actual)
{
    unsigned int pipe = read ? usb_rcvbulkpipe(d->udev, DOCK_EP_BULK_IN) :
                               usb_sndbulkpipe(d->udev, DOCK_EP_BULK_OUT);

    int rc = dock_close_session(d);
    if (rc) return rc;
    return usb_bulk_msg(d->udev, pipe, d->port.scratch, n, actual, timeout);
}

static void dock_delay(void)
{
    usleep_range(1000, 2000);
}

static int dock_cfg(struct nv_rs_usb_dock *d, u8 bus, unsigned int reg, u32 *value, unsigned int size, bool write)
{ return nv_rs_usb_cfg(&d->port, d->gone, bus, reg, value, size, write); }

static int dock_cfg_rd(struct nv_rs_usb_dock *d, u8 bus, unsigned int reg, unsigned int size, u32 *v)
{ return dock_cfg(d, bus, reg, v, size, false); }
static int dock_cfg_wr(struct nv_rs_usb_dock *d, u8 bus, unsigned int reg, unsigned int size, u32 v)
{ return dock_cfg(d, bus, reg, &v, size, true); }

static int dock_mem_rd(struct nv_rs_usb_dock *d, u64 addr, u32 *v)
{ return nv_rs_usb_memory(&d->port, d->gone, addr, v, false); }
static int dock_xdata_read(struct nv_rs_usb_dock *d, u16 addr, u8 *v)
{
    int rc = dock_close_session(d);
    if (rc) return rc;
    rc = usb_control_msg(d->udev, usb_rcvctrlpipe(d->udev, 0), DOCK_REQ_XDATA_READ,
                             USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE, addr, 0, d->buf, 1, DOCK_TIMEOUT_MS);
    if (rc != 1) return rc < 0 ? rc : -EIO;
    *v = d->buf[0];
    return 0;
}

static int dock_sram_arm(struct nv_rs_usb_dock *d, u16 value, u16 index)
{
    int rc = dock_close_session(d);
    if (rc) return rc;
    rc = usb_control_msg(d->udev, usb_sndctrlpipe(d->udev, 0), DOCK_REQ_SRAM,
                             USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, value, index, NULL, 0, DOCK_TIMEOUT_MS);
    return rc < 0 ? rc : 0;
}

static bool usb_dock_async_download;
module_param(usb_dock_async_download, bool, 0444);
MODULE_PARM_DESC(usb_dock_async_download, "Queue the SRAM prefix and payload before waiting for either");

static bool usb_dock_poll_release;
module_param(usb_dock_poll_release, bool, 0444);
MODULE_PARM_DESC(usb_dock_poll_release, "Sample the GPU release a bounded number of times before the tagged reply (PIPE feature 64)");

static bool usb_dock_session;
module_param(usb_dock_session, bool, 0444);
MODULE_PARM_DESC(usb_dock_session, "Reuse bulk endpoints between checked dispatch replies (PIPE feature 64)");

static bool usb_dock_compact;
module_param(usb_dock_compact, bool, 0444);
MODULE_PARM_DESC(usb_dock_compact, "Compact dispatch commands before the dock preloads them (PIPE feature 32)");

static bool usb_dock_postlude;
module_param(usb_dock_postlude, bool, 0444);
MODULE_PARM_DESC(usb_dock_postlude, "Publish a sampled queue list after one tagged dispatch upload (PIPE feature 16)");
bool nv_rs_usb_postlude(void) { return usb_dock_postlude; }

static bool usb_dock_list_sample;
module_param(usb_dock_list_sample, bool, 0444);
MODULE_PARM_DESC(usb_dock_list_sample, "Read back a tagged BAR1 word after list-request writes (PIPE feature 8)");
bool nv_rs_usb_list_sample(void) { return usb_dock_list_sample; }

static bool usb_dock_generic;
module_param(usb_dock_generic, bool, 0444);
MODULE_PARM_DESC(usb_dock_generic, "Publish upload and download commands as bounded list requests (PIPE firmware)");
bool nv_rs_usb_generic(void) { return usb_dock_generic; }

static int dock_receive(struct nv_rs_usb_dock *, u32, u32);
#include "usb_dock_bus.inc"

bool nv_rs_usb_dock_is(struct pci_dev *pdev) { return dock_of(pdev) != NULL; }

/* Linux lifetime and DMA boundary for the Rust SRAM producer. The caller
 * runs synchronously. Two disjoint portions of port.scratch alternate. */
struct dock_flight {
    struct nv_rs_usb_dock *dock;
    struct urb *urb;
    struct completion done;
    bool pending;
};

/* Upload options. stream_depth, dispatch and the options above that name a
 * PIPE feature need the PIPE firmware; the driver refuses one that the status
 * reply does not report. */
static bool usb_dock_direct_upload;
module_param(usb_dock_direct_upload, bool, 0444);
MODULE_PARM_DESC(usb_dock_direct_upload, "Prepare pinned payloads during the previous USB transfer");
bool nv_rs_usb_direct_upload(void) { return usb_dock_direct_upload; }

static bool usb_dock_prepare_push;
module_param(usb_dock_prepare_push, bool, 0444);
MODULE_PARM_DESC(usb_dock_prepare_push, "Encode the next GPU push while USB is active");
static unsigned int usb_dock_stream_depth;
module_param(usb_dock_stream_depth, uint, 0444);
MODULE_PARM_DESC(usb_dock_stream_depth, "Streamed uploads: 0 off (stock SRAM request), 1 the dock rearms its upload slots, 2 the same with two queued URBs");
static unsigned int usb_dock_dispatch;
module_param(usb_dock_dispatch, uint, 0444);
MODULE_PARM_DESC(usb_dock_dispatch, "Let the dock submit GPU work: one dispatch group per transfer (PIPE feature 1; 0 disables, no chaining)");
static bool usb_dock_short_dispatch;
module_param(usb_dock_short_dispatch, bool, 0444);
MODULE_PARM_DESC(usb_dock_short_dispatch, "Single variable-length dispatch uploads (PIPE feature 2)");
static bool usb_dock_bulk_reply;
module_param(usb_dock_bulk_reply, bool, 0444);
MODULE_PARM_DESC(usb_dock_bulk_reply, "Tagged bulk IN completion for dispatch uploads (PIPE feature 4)");
unsigned int nv_rs_usb_dispatch_limit(void) { return usb_dock_dispatch; }
bool nv_rs_usb_short_dispatch(void) { return usb_dock_short_dispatch; }

static unsigned int usb_dock_half_slots = 10;
module_param(usb_dock_half_slots, uint, 0444);
MODULE_PARM_DESC(usb_dock_half_slots, "16 KiB slots per SRAM half (6..10)");
unsigned int nv_rs_usb_half_slots(void) { return usb_dock_half_slots; }

static bool usb_dock_sample;
module_param(usb_dock_sample, bool, 0444);
MODULE_PARM_DESC(usb_dock_sample, "Sample stream wait states every 256 polls");

static bool usb_dock_auto_features = true;
module_param(usb_dock_auto_features, bool, 0444);
MODULE_PARM_DESC(usb_dock_auto_features, "Use the features that the dock firmware reports in its status reply, unless a PIPE option is given (default: 1)");

static u16 dock_stream_index(void)
{
    return 0x6052 | (usb_dock_half_slots << 8) | (usb_dock_sample << 12);
}

/* Read only at probe or on explicit request. Caller owns d->io. */
static int dock_snapshot(struct nv_rs_usb_dock *d, bool probe)
{
    u8 *b = d->buf;
    int rc = dock_close_session(d);
    if (rc) return rc;
    rc = usb_control_msg(d->udev, usb_rcvctrlpipe(d->udev, 0), DOCK_REQ_STATUS,
                             USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
                             0, 0x5352, b, 40, 500);
    if (rc < 0) return rc;
    if (rc != 40) return -EPROTO;
    rc = nv_rs_usb_snapshot(b, usb_dock_half_slots, usb_dock_generic, probe);
    if (rc == -EIO) dev_err(&d->intf->dev, "SRAM fault %u recorded at chunk %u, recovery required\n", b[8], b[11]);
    return rc;
}

static ssize_t usb_dock_stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct nv_rs_usb_dock *d = usb_get_intfdata(to_usb_interface(dev));
    int rc;
    if (!d || (!d->stream_depth && !usb_dock_generic)) return -EOPNOTSUPP;
    mutex_lock(&d->io);
    rc = dock_snapshot(d, false);
    if (!rc) {
        u8 *b = d->buf;
        unsigned long flags;
        int host_error;
        spin_lock_irqsave(&d->cfg_lock, flags);
        host_error = d->pipe_error ? d->pipe_error : d->config.cfg_error;
        spin_unlock_irqrestore(&d->cfg_lock, flags);
        rc = sysfs_emit(buf, "v=%u flags=%x slots=%u state=%u sampling=%u fault=%u at=%u group=%u chunk=%u dma=%u fence=%u pcie=%u base=%u wait=%u armed=%u busy=%u packet=%u release=%u host_error=%d\n",
                        b[1], b[2], b[5], b[6], b[7], b[8], b[9], b[10], b[11],
                        b[12], b[13], b[14], b[15], le32_to_cpup((__le32 *)(b + 20)),
                        le32_to_cpup((__le32 *)(b + 24)), le32_to_cpup((__le32 *)(b + 28)),
                        le32_to_cpup((__le32 *)(b + 32)), le32_to_cpup((__le32 *)(b + 36)), host_error);
    }
    mutex_unlock(&d->io);
    return rc;
}
static DEVICE_ATTR_RO(usb_dock_stats);
static struct attribute *dock_attrs[] = { &dev_attr_usb_dock_stats.attr, NULL };
ATTRIBUTE_GROUPS(dock);

static int dock_control(struct nv_rs_usb_dock *d, u8 count, u8 base, u8 op, u16 index)
{
    int rc = dock_close_session(d);
    if (rc) return rc;
    rc = usb_control_msg(d->udev, usb_rcvctrlpipe(d->udev, 0), op,
                             USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
                             count | ((u16)base << 8), index, d->buf, 4, 500);
    if (rc < 0) return rc;
    if (rc != 4 || d->buf[0] != 0x53 || d->buf[1] != 1 || d->buf[2] != base)
        return -EPROTO;
    return d->buf[3];
}

static int dock_stream_control(struct nv_rs_usb_dock *d, u8 count, u8 base)
{
    return dock_control(d, count, base, DOCK_REQ_STREAM, dock_stream_index());
}

static int dock_dispatch_request(struct nv_rs_usb_dock *d, u8 count, u8 base, u16 index)
{
    int rc = usb_control_msg(d->udev, usb_rcvctrlpipe(d->udev, 0), DOCK_REQ_DISPATCH,
                              USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
                              count | ((u16)base << 8), index, d->buf, 6, 500);
    bool valid = rc == 6 && d->buf[0] == 0x53 && d->buf[1] == 2 && d->buf[2] == base;
    /* An idle state alone does not recover the firmware from a truncated OUT
     * transfer. Keep the emergency marker drain only for a known outstanding
     * GPU wait. */
    if (count == 255 && (!valid || d->buf[3] || d->buf[4] != d->buf[5] + 1))
        dock_stop_io(d, -EIO);
    if (rc < 0) return rc;
    if (!valid)
        return -EPROTO;
    return d->buf[3] | (d->buf[4] << 8) | (d->buf[5] << 16);
}

static int dock_dispatch(struct nv_rs_usb_dock *d, u8 count, u8 base)
{
    int rc = dock_close_session(d);
    if (rc) return rc;
    return dock_dispatch_request(d, count, base, dock_stream_index());
}

static int dock_compact(struct nv_rs_usb_dock *d, u8 count, u8 base)
{
    if (count == 1 && d->session_open && base == d->session_tag &&
        time_before(jiffies, d->session_deadline)) {
        d->session_open = false;
        cancel_delayed_work(&d->session_work);
        return 7; /* PIPE_PACKET, already armed by the completed IN */
    }
    if (count && dock_close_session(d)) return d->session_error;
    return dock_dispatch_request(d, count, base, (dock_stream_index() & 0xff00) | 0x54);
}

/* io serializes the timeout, endpoint handoff and every USB submission.
 * Clear ownership before the close request. A failed close is terminal,
 * including for cancellation and recovery traffic on this binding. */
static int dock_close_session(struct nv_rs_usb_dock *d)
{
    int rc;
    if (!d->session_open) return d->session_error;
    d->session_open = false;
    cancel_delayed_work(&d->session_work);
    rc = dock_compact(d, 0, d->session_tag);
    if (!rc) return 0;
    d->session_error = rc < 0 ? rc : -EPROTO;
    dock_stop_io(d, d->session_error);
    return d->session_error;
}

static void dock_session_timeout(struct work_struct *work)
{
    struct nv_rs_usb_dock *d = container_of(to_delayed_work(work), struct nv_rs_usb_dock, session_work);
    mutex_lock(&d->io);
    if (!d->gone && time_after_eq(jiffies, d->session_deadline))
        dock_close_session(d);
    mutex_unlock(&d->io);
}

static void dock_retain_session(struct nv_rs_usb_dock *d, u8 tag)
{
    unsigned long delay = msecs_to_jiffies(8);
    d->session_tag = tag;
    d->session_open = true;
    d->session_deadline = jiffies + delay;
    mod_delayed_work(system_wq, &d->session_work, delay);
}

static void dock_end_io(struct nv_rs_usb_dock *d)
{
    dock_quiesce(d);
    cancel_delayed_work_sync(&d->session_work);
    mutex_lock(&d->io);
    dock_close_session(d);
    mutex_unlock(&d->io);
}

static int dock_list_command(struct nv_rs_usb_dock *d, u8 count, u8 tag, u16 index)
{
    int rc = dock_control(d, count, tag, DOCK_REQ_LIST, index);
    if (count == 255) dock_stop_io(d, -EIO);
    return rc;
}

static int dock_list_control(struct nv_rs_usb_dock *d, u8 count, u8 tag)
{
    return dock_list_command(d, count, tag, 0x5352);
}

static int dock_sample_control(struct nv_rs_usb_dock *d, u8 count, u8 tag)
{
    return dock_list_command(d, count, tag, 0x5353);
}

struct dock_pipe_ops {
    int (*list)(struct nv_rs_usb_dock *, u8, u8);
    struct nv_rs_usb_port *port;
    struct dock_flight *flight;
    nv_rs_usb_arm_fn arm;
    int (*xdata)(struct nv_rs_usb_dock *, u16, u8 *);
    int (*send)(struct dock_flight *, u32, u32);
    int (*reap)(struct dock_flight *);
    struct dock_flight *second;
    int (*control)(struct nv_rs_usb_dock *, u8, u8);
    void (*cancel)(struct dock_flight *);
    u8 depth;
    bool prepare;
    int (*dispatch)(struct nv_rs_usb_dock *, u8, u8);
    const struct nv_rs_usb_bars *bars;
    u64 base, length;
    int (*receive)(struct dock_flight *, u32, u32);
    int (*sample)(struct nv_rs_usb_dock *, u8, u8);
    int (*sample_receive)(struct dock_flight *, u32, u32);
    u64 sample_base, sample_length;
    bool postlude;
    bool poll_release;
    int (*compact)(struct nv_rs_usb_dock *, u8, u8);
    void (*retain)(struct nv_rs_usb_dock *, u8);
};

static void dock_bulk_done(struct urb *urb)
{
    struct dock_flight *f = urb->context;
    complete(&f->done);
}

static int dock_bulk_queue(struct dock_flight *f, u32 offset, u32 bytes, bool read)
{
    struct nv_rs_usb_dock *d = f->dock;
    int rc;
    rc = dock_close_session(d);
    if (rc) return rc;
    if (f->pending || !bytes || (u64)offset + bytes > nv_rs_usb_stream_bytes()) return -EINVAL;
    reinit_completion(&f->done);
    usb_fill_bulk_urb(f->urb, d->udev, read ? usb_rcvbulkpipe(d->udev, DOCK_EP_BULK_IN) :
                      usb_sndbulkpipe(d->udev, DOCK_EP_BULK_OUT),
                      d->port.scratch + offset, bytes, dock_bulk_done, f);
    rc = usb_submit_urb(f->urb, GFP_KERNEL);
    f->pending = !rc;
    return rc;
}

static int dock_bulk_send(struct dock_flight *f, u32 offset, u32 bytes)
{
    return dock_bulk_queue(f, offset, bytes, false);
}

static int dock_bulk_receive(struct dock_flight *f, u32 offset, u32 bytes)
{
    return dock_bulk_queue(f, offset, bytes, true);
}

static int dock_bulk_reap(struct dock_flight *f)
{
    int rc;
    if (!f->pending) return 0;
    f->pending = false;
    if (!wait_for_completion_timeout(&f->done, msecs_to_jiffies(DOCK_TIMEOUT_MS))) {
        usb_kill_urb(f->urb);
        return -ETIMEDOUT;
    }
    rc = f->urb->status;
    if (!rc && f->urb->actual_length != f->urb->transfer_buffer_length) rc = -EIO;
    return rc;
}

static void dock_bulk_cancel(struct dock_flight *f)
{
    if (!f->pending) return;
    usb_kill_urb(f->urb);
    f->pending = false;
}

static int dock_flight_init(struct dock_flight *f, struct nv_rs_usb_dock *d)
{
    f->dock = d;
    f->urb = usb_alloc_urb(0, GFP_KERNEL);
    if (!f->urb) return -ENOMEM;
    init_completion(&f->done);
    return 0;
}

/* Called under io and sram_rd after the GPU launch. Both INs must
 * retire before scratch is published or reused, including disconnect. */
static int dock_receive(struct nv_rs_usb_dock *d, u32 split, u32 wire)
{
    struct dock_flight f[2] = { 0 };
    int rc = dock_flight_init(&f[0], d);
    if (!rc) rc = dock_flight_init(&f[1], d);
    if (!rc) rc = dock_bulk_queue(&f[0], 0, split, true);
    if (!rc) rc = dock_bulk_queue(&f[1], split, wire - split, true);
    if (!rc) rc = dock_bulk_reap(&f[0]);
    if (!rc) rc = dock_bulk_reap(&f[1]);
    dock_bulk_cancel(&f[0]);
    dock_bulk_cancel(&f[1]);
    usb_free_urb(f[1].urb);
    usb_free_urb(f[0].urb);
    if (rc) dock_stop_io(d, rc);
    return rc;
}

int nv_rs_usb_dock_pipe(struct pci_dev *pdev, u64 base, u64 length, u64 sample_base, u64 sample_length, void *ctx, int (*run)(void *, void *))
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    struct dock_flight f[2] = { 0 };
    struct dock_pipe_ops ops;
    int rc = 0, i, allocated = 0;
    if (!d) return -ENODEV;
    for (i = 0; i < (d->stream_depth == 2 ? 2 : 1); ++i) {
        rc = dock_flight_init(&f[i], d);
        if (rc) goto out;
        ++allocated;
    }
    ops = (struct dock_pipe_ops){ dock_list_control, &d->port, &f[0], dock_sram_arm, dock_xdata_read,
                                  dock_bulk_send, dock_bulk_reap, &f[1],
                                  dock_stream_control, dock_bulk_cancel, d->stream_depth,
                                  usb_dock_prepare_push, dock_dispatch, &d->bars, base, length, NULL, NULL, NULL, sample_base, sample_length, false, false, NULL, NULL };
    mutex_lock(&d->io);
    /* A split SRAM download owns the IN endpoint across its kick. In that
     * case use the control completions of the dispatch and list requests
     * without waiting on sram_rd. */
    if (!d->armed_read.read) {
        if (usb_dock_bulk_reply) ops.receive = dock_bulk_receive;
        if (usb_dock_session) ops.retain = dock_retain_session;
        if (usb_dock_compact) ops.compact = dock_compact;
        if (usb_dock_list_sample) {
            ops.sample = dock_sample_control;
            ops.sample_receive = dock_bulk_receive;
            ops.postlude = usb_dock_postlude;
            ops.poll_release = usb_dock_poll_release;
        }
    }
    rc = dock_flush_locked(d);
    if (!rc) rc = run(ctx, &ops);
    for (i = 0; i < allocated; ++i) {
        int drain = dock_bulk_reap(&f[i]);
        if (!rc) rc = drain;
    }
    if (rc) nv_rs_usb_client_failure(&d->pipe_error, rc);
    mutex_unlock(&d->io);
out:
    while (allocated) usb_free_urb(f[--allocated].urb);
    return rc;
}

int nv_rs_usb_dock_sram_write(struct pci_dev *pdev, u32 off, const void *src, size_t n)
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    int rc;

    if (!d) return -ENODEV;
    mutex_lock(&d->io);
    rc = nv_rs_usb_sram_start(&d->port, d, NULL, off, src, n, dock_flush_locked, dock_sram_arm);
    mutex_unlock(&d->io);
    if (rc) dev_warn_ratelimited(&pdev->dev, "usb dock: SRAM write of %zu bytes at %#x failed (%d)\n", n, off, rc);
    return rc;
}

/* SRAM [off, off + n) to `dst`; the dock always sends from SRAM 0, so [0, off + n) crosses USB. It sends
 * once a completion-queue write arrives: the GPU makes one with its software interrupt vector, routed
 * by nv_rs_usb_dock_msi_arm (tinygrad's sync_queues). */
int nv_rs_usb_dock_sram_read(struct pci_dev *pdev, u32 off, void *dst, size_t n)
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    u32 retries;
    int rc;

    if (!d) return -ENODEV;
    mutex_lock(&d->sram_rd);
    mutex_lock(&d->io);
    retries = d->vector.retries;
    rc = nv_rs_usb_vector_read(&d->vector, &d->port, d->bars.bus[0], off, dst, n, dock_flush_locked, dock_sram_arm, dock_stop_io);
    if (retries != d->vector.retries)
        dev_info_ratelimited(&pdev->dev, "usb dock: software vector retry after empty SRAM timeout (%u times)\n",
                             d->vector.retries);
    mutex_unlock(&d->io);
    mutex_unlock(&d->sram_rd);
    if (rc) dev_warn_ratelimited(&pdev->dev, "usb dock: SRAM read of %zu bytes at %#x failed (%d)\n", n, off, rc);
    return rc;
}

/* tinygrad NV_GSP.init_hw: interrupts off except software vector 129 (leaf 4 bit 1, top bit 2), whose MSI
 * writes zero to the dock's completion queue. `on` false turns it off again (fini_hw). */
int nv_rs_usb_dock_msi_arm(struct pci_dev *pdev, bool on)
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    int rc;
    if (!d) return -ENODEV;
    mutex_lock(&d->io);
    rc = nv_rs_usb_vector_route(&d->vector, &d->port, d->bars.bus[0], d->gpu_bus, on, dock_flush_locked(d));
    mutex_unlock(&d->io);
    dev_info(&pdev->dev, "usb dock: GPU interrupt to the dock %s (%d)\n", on ? "armed" : "off", rc);
    return rc;
}

int nv_rs_usb_dock_gsp_stream(struct pci_dev *pdev, u32 ring_off, u32 ring_bytes, size_t total_bytes,
                              bool (*fill)(void *ctx, size_t off, u8 *dst, size_t n), void *ctx,
                              u32 start_off, u32 start_val)
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    struct nv_rs_usb_image image = {
        .ctx = ctx, .fill = fill, .now = ktime_get_ns, .arm = dock_sram_arm,
        .xdata = dock_xdata_read, .bytes = total_bytes, .ring = ring_off,
        .capacity = ring_bytes, .start = start_off, .value = start_val,
    };
    u64 t0 = ktime_get_ns();
    int rc;

    if (!d) return -ENODEV;
    mutex_lock(&d->io);
    rc = nv_rs_usb_image_stream(&d->port, &d->bars, d->gpu_bus, &image, dock_flush_locked);
    mutex_unlock(&d->io);
    dev_info(&pdev->dev, "usb dock: GSP image streamed (%zu of %zu slots, %llu ms, %d)\n",
             image.sent, image.total, (ktime_get_ns() - t0) / NSEC_PER_MSEC, rc);
    return rc;
}

static int dock_bar_access(struct pci_dev *pdev, int res, u64 off, void *buf, size_t n, bool word, bool write)
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    int rc;

    if (!d) return -EINVAL;
    if (irqs_disabled() || in_interrupt() || (IS_ENABLED(CONFIG_PREEMPT_COUNT) && in_atomic())) {
        dev_warn_ratelimited(&pdev->dev, "usb dock: BAR%d %s 0x%llx in atomic context from %pS; refused\n",
                             res, write ? "write" : "read", off, __builtin_return_address(1));
        return -EIO;
    }
    mutex_lock(&d->io);
    rc = nv_rs_usb_bar_access(&d->port, &d->bars, &d->cache, &d->vector, res, off, buf, n, word, write, dock_flush_locked);
    mutex_unlock(&d->io);
    if (rc) dev_warn_ratelimited(&pdev->dev, "usb dock: BAR%d %s 0x%llx failed (%d)\n", res, write ? "write" : "read", off, rc);
    return rc;
}

int nv_rs_usb_dock_bar_write_block(struct pci_dev *pdev, int res, u64 off, const void *src, size_t n)
{ return dock_bar_access(pdev, res, off, (void *)src, n, false, true); }

int nv_rs_usb_dock_bar_read_block(struct pci_dev *pdev, int res, u64 off, void *dst, size_t n)
{ return dock_bar_access(pdev, res, off, dst, n, false, false); }

int nv_rs_usb_dock_bar_read32(struct pci_dev *pdev, int res, u64 off, u32 *v)
{ return dock_bar_access(pdev, res, off, v, sizeof(*v), true, false); }

int nv_rs_usb_dock_bar_write32(struct pci_dev *pdev, int res, u64 off, u32 v)
{ return dock_bar_access(pdev, res, off, &v, sizeof(v), true, true); }

int nv_rs_usb_dock_bar_fill32(struct pci_dev *pdev, u64 off, u32 value, u32 count)
{
    u32 *buf = count ? kvmalloc(nv_rs_usb_cache_bytes(), GFP_KERNEL) : NULL;
    int rc = nv_rs_usb_fill32(pdev, off, value, count, buf, nv_rs_usb_dock_bar_write_block, nv_rs_usb_dock_bar_read32);

    kvfree(buf);
    return rc;
}

static void dock_flush_work(struct work_struct *w)
{
    struct nv_rs_usb_dock *d = container_of(w, struct nv_rs_usb_dock, flush_work);
    mutex_lock(&d->io);
    dock_flush_locked(d);
    mutex_unlock(&d->io);
}

static const struct pci_ops nv_rs_usb_dock_pci_ops = { .read = dock_pci_read, .write = dock_pci_write };

/* ---- dock setup ---- */

static int dock_link_up(struct nv_rs_usb_dock *d)
{
    int rc, i;
    for (i = 0; i < 2; i++) {
        rc = usb_control_msg(d->udev, usb_rcvctrlpipe(d->udev, 0), DOCK_REQ_XDATA_READ,
                             USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE, DOCK_XDATA_LTSSM, 0, d->buf, 1, DOCK_TIMEOUT_MS);
        if (rc != 1) return rc < 0 ? rc : -EIO;
        if (d->buf[0] == DOCK_LTSSM_L0) return 0;
        dev_info(&d->intf->dev, "PCIe link not up (LTSSM 0x%02x); powering the slot on\n", d->buf[0]);
        rc = usb_control_msg(d->udev, usb_sndctrlpipe(d->udev, 0), DOCK_REQ_POWER,
                             USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, 1, 0, NULL, 0, 10000);
        if (rc < 0) return rc;
    }
    return -ENODEV;
}

/* No function reset reaches the GPU through the dock: cutting the slot's power (the firmware holds PERST#)
 * clears WPR2 and every falcon, so each bind starts from a cold GPU. */
static int dock_power_cycle(struct nv_rs_usb_dock *d)
{
    int rc, i;
    rc = usb_control_msg(d->udev, usb_sndctrlpipe(d->udev, 0), DOCK_REQ_POWER,
                         USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, 0, 0, NULL, 0, 10000);
    if (rc < 0) return rc;
    msleep(1000);
    rc = usb_control_msg(d->udev, usb_sndctrlpipe(d->udev, 0), DOCK_REQ_POWER,
                         USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, 1, 0, NULL, 0, 10000);
    if (rc < 0) return rc;
    for (i = 0; i < 200; i++) {
        u8 st = 0;
        rc = dock_xdata_read(d, DOCK_XDATA_LTSSM, &st);
        if (rc) return rc;
        if (st == DOCK_LTSSM_L0) { msleep(500); return 0; }
        msleep(50);
    }
    return -ETIMEDOUT;
}

static int dock_find_gpu(struct nv_rs_usb_dock *d)
{
    u32 id;
    int bus, rc;
    for (bus = 0; bus < DOCK_MAX_BUS; bus++) {
        rc = dock_cfg_rd(d, bus, PCI_VENDOR_ID, 4, &id);
        if (rc) return rc;
        if ((id & 0xffff) == PCI_VENDOR_ID_NVIDIA) { d->gpu_bus = bus; return 0; }
        rc = dock_cfg_wr(d, bus, PCI_PRIMARY_BUS, 4, ((bus + 1) << 8) | (DOCK_MAX_BUS << 16));
        if (rc) return rc;
    }
    return -ENODEV;
}

/* tinygrad's System.pci_setup_usb_bars without resizable BAR: windows on each bridge, BARs packed at 2 MiB. */
static int dock_setup_bars(struct nv_rs_usb_dock *d)
{
    int bus, slot, rc = 0;
    for (bus = 0; bus < d->gpu_bus && !rc; bus++) {
        rc = rc ?: dock_cfg_wr(d, bus, PCI_PRIMARY_BUS, 4, ((bus + 1) << 8) | (d->gpu_bus << 16));
        rc = rc ?: dock_cfg_wr(d, bus, PCI_MEMORY_BASE, 2, (DOCK_MEM_BASE >> 16) & 0xffff);
        rc = rc ?: dock_cfg_wr(d, bus, PCI_MEMORY_LIMIT, 2, 0xffff);
        rc = rc ?: dock_cfg_wr(d, bus, PCI_PREF_MEMORY_BASE, 2, (DOCK_PREF_BASE >> 16) & 0xffff);
        rc = rc ?: dock_cfg_wr(d, bus, PCI_PREF_MEMORY_LIMIT, 2, 0xffff);
        rc = rc ?: dock_cfg_wr(d, bus, PCI_PREF_BASE_UPPER32, 4, DOCK_PREF_BASE >> 32);
        rc = rc ?: dock_cfg_wr(d, bus, PCI_PREF_LIMIT_UPPER32, 4, 0xffffffff);
        rc = rc ?: dock_cfg_wr(d, bus, PCI_COMMAND, 1, PCI_COMMAND_IO | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
    }
    rc = rc ?: nv_rs_usb_assign_bars(&d->bars, d, d->gpu_bus, DOCK_MEM_BASE, DOCK_PREF_BASE, dock_cfg);
    for (slot = 0; slot < 6 && !rc; slot++)
        if (d->bars.size[slot])
            dev_info(&d->intf->dev, "GPU BAR slot %d: bus 0x%llx size 0x%llx%s%s\n", slot,
                     d->bars.bus[slot], d->bars.size[slot],
                     (d->bars.flags[slot] & PCI_BASE_ADDRESS_MEM_TYPE_MASK) == PCI_BASE_ADDRESS_MEM_TYPE_64 ? " 64-bit" : "",
                     d->bars.flags[slot] & PCI_BASE_ADDRESS_MEM_PREFETCH ? " prefetchable" : "");
    /* Memory decode on for the probe's identification reads; the PCI core's enable keeps it. */
    return rc ?: dock_cfg_wr(d, d->gpu_bus, PCI_COMMAND, 2, PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
}

static int dock_snapshot_cfg(struct nv_rs_usb_dock *d)
{
    int reg, rc;
    for (reg = 0; reg < DOCK_CFG_BYTES; reg += 4) {
        u32 v = 0;
        rc = dock_cfg_rd(d, d->gpu_bus, reg, 4, &v);
        if (rc && reg < 0x100) return rc;
        if (rc) v = 0;  /* extended config that does not answer reads as zero */
        *(__le32 *)&d->config.cfg[reg] = cpu_to_le32(v);
    }
    return nv_rs_usb_config_publish(&d->config, &d->bars, d->win.start, d->win.end);
}

/* The fake BAR windows of bound docks: nothing answers there, so no CPU mapping may point into one. */
#define DOCK_MAX_WINDOWS 4
static DEFINE_SPINLOCK(dock_windows_lock);
static struct resource *dock_windows[DOCK_MAX_WINDOWS];

static void dock_window_track(struct resource *win, bool add)
{
    unsigned long flags;
    int i;
    spin_lock_irqsave(&dock_windows_lock, flags);
    for (i = 0; i < DOCK_MAX_WINDOWS; i++) {
        if (add && !dock_windows[i]) { dock_windows[i] = win; break; }
        if (!add && dock_windows[i] == win) { dock_windows[i] = NULL; break; }
    }
    spin_unlock_irqrestore(&dock_windows_lock, flags);
}

bool nv_rs_usb_dock_owns_phys(u64 phys)
{
    unsigned long flags;
    bool owns = false;
    int i;
    spin_lock_irqsave(&dock_windows_lock, flags);
    for (i = 0; i < DOCK_MAX_WINDOWS; i++)
        if (dock_windows[i] && phys >= dock_windows[i]->start && phys <= dock_windows[i]->end) owns = true;
    spin_unlock_irqrestore(&dock_windows_lock, flags);
    return owns;
}

static int dock_publish(struct nv_rs_usb_dock *d)
{
    struct pci_host_bridge *bridge;
    int rc;
    d->win.name = "nvidia_rs usb dock (not mapped)";
    d->win.flags = IORESOURCE_MEM;
    rc = allocate_resource(&iomem_resource, &d->win, DOCK_WIN_BYTES, 0x4000000000ULL, 0x7fffffffffULL,
                           DOCK_WIN_BYTES, NULL, NULL);
    if (rc) return rc;
    dock_window_track(&d->win, true);
    rc = dock_snapshot_cfg(d);
    if (rc) goto fail_win;
    bridge = pci_alloc_host_bridge(0);
    if (!bridge) { rc = -ENOMEM; goto fail_win; }
    d->busn.name = "nvidia_rs usb dock bus";
    d->busn.start = 0;
    d->busn.end = 0;
    d->busn.flags = IORESOURCE_BUS;
    pci_add_resource(&bridge->windows, &d->win);
    pci_add_resource(&bridge->windows, &d->busn);
    bridge->dev.parent = &d->intf->dev;
    bridge->sysdata = d;
    bridge->busnr = 0;
    bridge->ops = (struct pci_ops *)&nv_rs_usb_dock_pci_ops;
    rc = pci_scan_root_bus_bridge(bridge);
    if (rc) { pci_free_host_bridge(bridge); goto fail_win; }
    d->bridge = bridge;
    d->bus = bridge->bus;
    pci_bus_claim_resources(d->bus);
    pci_bus_add_devices(d->bus);
    dev_info(&d->intf->dev, "GPU published as PCI %04x:00:00.0 (dock bus %u)\n", pci_domain_nr(d->bus), d->gpu_bus);
    return 0;
fail_win:
    dock_window_track(&d->win, false);
    release_resource(&d->win);
    return rc;
}

static bool usb_dock_power_cycle = true;
module_param(usb_dock_power_cycle, bool, 0444);
MODULE_PARM_DESC(usb_dock_power_cycle, "Power-cycle the dock's PCIe slot before binding its GPU (default: 1)");

/* The firmware falls back to USB 2.0 when the USB 3 link does not train at its start, and then keeps
 * XDATA 0xCC30 (USB mode) at 0, which forces USB 2.0 until a power cycle. Setting it to 1 and restarting
 * the dock CPU (XDATA 0xCC31 = 1) enumerates the dock again, at 5 Gbit/s. Only done while the mode is 0,
 * so a dock that comes back at USB 2.0 with the mode at 1 is not restarted again. True: restarted. */
static bool dock_force_usb3(struct usb_device *udev, struct usb_interface *intf)
{
    u8 *b;
    int rc;
    bool restarted = false;
    if (udev->speed >= USB_SPEED_SUPER) return false;
    b = kmalloc(1, GFP_KERNEL);
    if (!b) return false;
    rc = usb_control_msg(udev, usb_rcvctrlpipe(udev, 0), DOCK_REQ_XDATA_READ,
                         USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE, DOCK_XDATA_USB_MODE, 0, b, 1, DOCK_TIMEOUT_MS);
    if (rc == 1 && b[0] == 0) {
        rc = usb_control_msg(udev, usb_sndctrlpipe(udev, 0), DOCK_REQ_XDATA_WRITE,
                             USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, DOCK_XDATA_USB_MODE, 1, NULL, 0, DOCK_TIMEOUT_MS);
        if (rc >= 0) {
            dev_info(&intf->dev, "dock at USB 2.0 with USB 3 disabled: enabling it and restarting the dock\n");
            /* the dock drops off USB as it restarts, so this request may fail */
            usb_control_msg(udev, usb_sndctrlpipe(udev, 0), DOCK_REQ_XDATA_WRITE,
                            USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, DOCK_XDATA_CPU_RESET, 1, NULL, 0, DOCK_TIMEOUT_MS);
            restarted = true;
        }
    } else {
        dev_info(&intf->dev, "dock at USB 2.0 (USB mode %d, read %d); not restarting it\n", rc == 1 ? b[0] : -1, rc);
    }
    kfree(b);
    return restarted;
}

static int dock_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
    struct usb_device *udev = interface_to_usbdev(intf);
    struct nv_rs_usb_dock *d;
    u32 boot0 = 0;
    int rc;
    if (!udev->product || strncmp(udev->product, "custom", 6)) {
        dev_info(&intf->dev, "skipping dock (product \"%s\" is not tinygrad's custom firmware)\n", udev->product ?: "");
        return -ENODEV;
    }
    if (dock_force_usb3(udev, intf)) return -EAGAIN;
    d = kzalloc(sizeof(*d), GFP_KERNEL);
    if (!d) return -ENOMEM;
    d->buf = kmalloc(64, GFP_KERNEL);
    d->cache.prom = kmalloc(nv_rs_usb_cache_bytes(), GFP_KERNEL);
    d->port = (struct nv_rs_usb_port) {
        .device = d, .scratch = kmalloc(nv_rs_usb_stream_bytes(), GFP_KERNEL),
        .out = dock_tlp_out, .input = dock_tlp_in, .bulk = dock_bulk,
        .delay = dock_delay, .copy = nv_rs_copy_owned,
    };
    if (!d->buf || !d->cache.prom || !d->port.scratch) {
        kfree(d->buf); kfree(d->cache.prom); kfree(d->port.scratch); kfree(d);
        return -ENOMEM;
    }
    d->udev = usb_get_dev(udev);
    d->intf = intf;
    mutex_init(&d->io);
    mutex_init(&d->sram_rd);
    spin_lock_init(&d->cfg_lock);
    INIT_WORK(&d->flush_work, dock_flush_work);
    INIT_DELAYED_WORK(&d->session_work, dock_session_timeout);
    usb_set_intfdata(intf, d);
    mutex_lock(&d->io);
    {
        struct nv_rs_usb_dock_options o = {
            usb_dock_stream_depth, usb_dock_dispatch, usb_dock_half_slots,
            usb_dock_direct_upload, usb_dock_async_download, usb_dock_generic, usb_dock_sample,
            usb_dock_short_dispatch, usb_dock_bulk_reply, usb_dock_list_sample, usb_dock_postlude,
            usb_dock_compact, usb_dock_session, usb_dock_poll_release,
        };
        unsigned int requested = usb_dock_stream_depth;
        bool superspeed = udev->speed >= USB_SPEED_SUPER;
        bool answered = false;
        /* Ask the firmware for its features. Stock firmware does not answer
         * the status request: it times out and the dock keeps working. */
        if (superspeed) {
            rc = usb_control_msg(udev, usb_rcvctrlpipe(udev, 0), DOCK_REQ_STATUS,
                                 USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
                                 0, 0x5352, d->buf, 40, 500);
            answered = rc == 40;
        }
        if (answered)
            dev_info(&intf->dev, "dock firmware features 0x%02x 0x%02x, state %u, first fault %u\n",
                     d->buf[2], d->buf[18], d->buf[6], d->buf[8]);
        else
            dev_info(&intf->dev, "dock firmware reports no features (%d); using stock requests\n",
                     superspeed ? rc : -EOPNOTSUPP);
        rc = nv_rs_usb_dock_admit(answered ? d->buf : NULL, superspeed, usb_dock_auto_features, &o);
        if (!rc) {
            usb_dock_stream_depth = o.stream_depth;
            usb_dock_dispatch = o.dispatch;
            usb_dock_direct_upload = o.direct_upload;
            usb_dock_async_download = o.async_download;
            usb_dock_generic = o.generic;
            usb_dock_short_dispatch = o.short_dispatch;
            usb_dock_bulk_reply = o.bulk_reply;
            usb_dock_list_sample = o.list_sample;
            usb_dock_postlude = o.postlude;
        }
        if (!rc && (o.stream_depth || o.generic)) {
            rc = dock_stream_control(d, 0, 0);
            if (rc > 0) rc = -EBUSY;
        }
        if (rc) {
            dev_err(&intf->dev, "dock options need features the firmware does not report (%d)\n", rc);
            mutex_unlock(&d->io);
            goto fail;
        }
        d->stream_depth = usb_dock_stream_depth;
        dev_info(&intf->dev, "SRAM stream depth %u (requested %u), dispatch %u, direct upload %d, "
                 "queued download %d, generic %d, short %d, bulk reply %d, list sample %d, postlude %d\n",
                 d->stream_depth, requested, usb_dock_dispatch, usb_dock_direct_upload,
                 usb_dock_async_download, usb_dock_generic, usb_dock_short_dispatch,
                 usb_dock_bulk_reply, usb_dock_list_sample, usb_dock_postlude);
    }
    if (usb_dock_power_cycle) {
        rc = dock_power_cycle(d);
        dev_info(&intf->dev, "PCIe slot power cycled (%d)\n", rc);
    } else {
        dev_info(&intf->dev, "skipping PCIe slot power cycle (usb_dock_power_cycle=0)\n");
    }
    rc = dock_link_up(d);
    rc = rc ?: dock_find_gpu(d);
    rc = rc ?: dock_setup_bars(d);
    if (!rc && d->bars.size[0]) rc = dock_mem_rd(d, d->bars.bus[0], &boot0);
    mutex_unlock(&d->io);
    if (rc) { dev_err(&intf->dev, "dock setup failed (%d)\n", rc); goto fail; }
    dev_info(&intf->dev, "dock %s: GPU on dock bus %u, PMC_BOOT_0 0x%08x\n", udev->product, d->gpu_bus, boot0);
    rc = dock_publish(d);
    if (rc) { dev_err(&intf->dev, "virtual PCI bus not created (%d)\n", rc); goto fail; }
    return 0;
fail:
    dock_end_io(d);
    usb_set_intfdata(intf, NULL);
    usb_put_dev(d->udev);
    kfree(d->port.scratch);
    kfree(d->cache.prom);
    kfree(d->buf);
    kfree(d);
    return rc;
}

static void dock_disconnect(struct usb_interface *intf)
{
    struct nv_rs_usb_dock *d = usb_get_intfdata(intf);
    if (!d) return;
    dock_end_io(d);
    if (d->bus) {
        pci_lock_rescan_remove();
        pci_stop_root_bus(d->bus);
        pci_remove_root_bus(d->bus);
        pci_unlock_rescan_remove();
    }
    dock_window_track(&d->win, false);
    release_resource(&d->win);
    usb_set_intfdata(intf, NULL);
    usb_put_dev(d->udev);
    kfree(d->port.scratch);
    kfree(d->cache.prom);
    kfree(d->buf);
    kfree(d);
}

static const struct usb_device_id dock_ids[] = {
    { USB_DEVICE_INTERFACE_NUMBER(0x3801, 0x0001, 0) },
    { USB_DEVICE_INTERFACE_NUMBER(0xadd1, 0x0001, 0) },
    { }
};
/* No MODULE_DEVICE_TABLE: nvidia_rs carries no device aliases and loads only on request. */

static struct usb_driver nv_rs_usb_dock_driver = {
    .name = "nvidia_rs_usb_dock",
    .probe = dock_probe,
    .disconnect = dock_disconnect,
    .id_table = dock_ids,
    .dev_groups = dock_groups,
};

static bool usb_dock = true;
module_param(usb_dock, bool, 0444);
MODULE_PARM_DESC(usb_dock, "Bind GPUs behind tinygrad's ASM2464PD USB3 dock firmware (default: 1)");

int nv_rs_usb_dock_register(void)
{
    if (!usb_dock) { pr_info("nvidia_rs: skipping USB dock driver (usb_dock=0)\n"); return 0; }
    return usb_register(&nv_rs_usb_dock_driver);
}

void nv_rs_usb_dock_unregister(void)
{
    if (usb_dock) usb_deregister(&nv_rs_usb_dock_driver);
}
