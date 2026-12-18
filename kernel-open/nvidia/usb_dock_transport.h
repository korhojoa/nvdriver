// SPDX-License-Identifier: GPL-2.0
#ifndef NV_RS_USB_DOCK_TRANSPORT_H
#define NV_RS_USB_DOCK_TRANSPORT_H
struct nv_rs_usb_dock;
struct nv_rs_usb_port {
    struct nv_rs_usb_dock *device;
    u8 *scratch;
    int (*out)(struct nv_rs_usb_dock *, u8, u8, u64, u32, u16);
    int (*input)(struct nv_rs_usb_dock *, u32 *, u8 *, u8 *);
    int (*bulk)(struct nv_rs_usb_dock *, bool, u32, u32, int *);
    void (*delay)(void);
    void (*copy)(void *, const void *, size_t);
};
typedef int (*nv_rs_usb_arm_fn)(struct nv_rs_usb_dock *, u16, u16);
struct nv_rs_usb_image {
    void *ctx;
    bool (*fill)(void *, size_t, u8 *, size_t);
    u64 (*now)(void);
    nv_rs_usb_arm_fn arm;
    int (*xdata)(struct nv_rs_usb_dock *, u16, u8 *);
    size_t bytes, sent, total;
    u32 ring, capacity, start, value;
};
extern int nv_rs_usb_image_stream(const struct nv_rs_usb_port *, const struct nv_rs_usb_bars *,
                                  u8, struct nv_rs_usb_image *, int (*)(struct nv_rs_usb_dock *));
struct nv_rs_usb_plan {
    u32 offset, len, wire, slot;
    bool read;
};
extern size_t nv_rs_usb_stream_bytes(void);
extern int nv_rs_usb_snapshot(const u8 *, u8, bool, bool);
/* The load-time dock options; layout shared with Rust DockOptions. */
struct nv_rs_usb_dock_options {
    u32 stream_depth, dispatch, half_slots;
    bool direct_upload, async_download, generic, sample, short_dispatch, bulk_reply,
         list_sample, postlude, compact, session, poll_release;
};
extern int nv_rs_usb_dock_admit(const u8 *, bool, bool, struct nv_rs_usb_dock_options *);
extern int nv_rs_usb_memory(const struct nv_rs_usb_port *, bool, u64, u32 *, bool);
extern int nv_rs_usb_cfg(const struct nv_rs_usb_port *, bool, u8, u32, u32 *, u32, bool);
extern int nv_rs_usb_sram_start(const struct nv_rs_usb_port *, struct nv_rs_usb_dock *, struct nv_rs_usb_plan *,
                                u32, const void *, size_t, int (*)(struct nv_rs_usb_dock *),
                                nv_rs_usb_arm_fn);
extern int nv_rs_usb_sram_finish(struct nv_rs_usb_plan *, const struct nv_rs_usb_port *, u32, void *, size_t,
                                 bool, bool, int, int (*)(struct nv_rs_usb_dock *, u32, u32));
struct nv_rs_usb_vector {
    u32 retries;
    bool armed, enabled;
};
extern int nv_rs_usb_vector_route(struct nv_rs_usb_vector *, const struct nv_rs_usb_port *, u64, u8, bool, int);
extern int nv_rs_usb_vector_read(struct nv_rs_usb_vector *, const struct nv_rs_usb_port *, u64,
                                 u32, void *, size_t, int (*)(struct nv_rs_usb_dock *),
                                 nv_rs_usb_arm_fn, void (*)(struct nv_rs_usb_dock *, int));
struct nv_rs_usb_bar_cache {
    u8 *prom;
    u64 base;
    bool valid;
};
extern size_t nv_rs_usb_cache_bytes(void);
extern int nv_rs_usb_bar_access(const struct nv_rs_usb_port *, const struct nv_rs_usb_bars *,
                                struct nv_rs_usb_bar_cache *, struct nv_rs_usb_vector *, int, u64,
                                void *, size_t, bool, bool, int (*)(struct nv_rs_usb_dock *));
extern int nv_rs_usb_fill32(struct pci_dev *, u64, u32, u32, u32 *,
                            int (*)(struct pci_dev *, int, u64, const void *, size_t),
                            int (*)(struct pci_dev *, int, u64, u32 *));
#endif
