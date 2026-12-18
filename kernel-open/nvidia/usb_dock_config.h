// SPDX-License-Identifier: GPL-2.0
#define DOCK_CFG_BYTES 4096
#define DOCK_PENDING 16

struct nv_rs_usb_write {
    u16 where;
    u8 size, reserved;
    u32 val;
};
struct nv_rs_usb_config {
    u8 cfg[DOCK_CFG_BYTES];
    u64 sizes[6];
    u32 flags[6];
    struct nv_rs_usb_write pending[DOCK_PENDING];
    u32 npending;
    int cfg_error;
    u8 pm_cap, msi_cap;
};
_Static_assert(offsetof(struct nv_rs_usb_config, pm_cap) == 4304, "Rust PCI config layout");
_Static_assert(sizeof(struct nv_rs_usb_write) == 8, "Rust PCI write layout");
struct nv_rs_usb_dock;
struct nv_rs_usb_bars {
    u64 bus[6], size[6];
    u32 flags[6];
    int real[6];
};
extern int nv_rs_usb_assign_bars(struct nv_rs_usb_bars *, struct nv_rs_usb_dock *, u8, u64, u64,
                                 int (*)(struct nv_rs_usb_dock *, u8, unsigned int, u32 *, unsigned int, bool));
extern int nv_rs_usb_config_publish(struct nv_rs_usb_config *, struct nv_rs_usb_bars *, u64, u64);
extern int nv_rs_usb_config_read(const struct nv_rs_usb_config *, unsigned int, int, int, u32 *);
extern int nv_rs_usb_config_write(struct nv_rs_usb_config *, unsigned int, int, int, u32);
extern int nv_rs_usb_config_drain(struct nv_rs_usb_config *, struct nv_rs_usb_write *);
extern void nv_rs_usb_config_fail(struct nv_rs_usb_config *, int);
