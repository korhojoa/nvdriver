/* SPDX-License-Identifier: GPL-2.0 */
#ifndef NV_RS_USB_DOCK_ADAPTER_H
#define NV_RS_USB_DOCK_ADAPTER_H
#include <linux/types.h>
struct pci_dev;
/* True for the GPU function published by the USB dock adapter: its BARs are not mapped. */
bool nv_rs_usb_dock_is(struct pci_dev *pdev);
/* Sleeping 32-bit access at `off` in PCI resource `res`; refused in atomic context. */
int nv_rs_usb_dock_bar_read32(struct pci_dev *pdev, int res, u64 off, u32 *v);
int nv_rs_usb_dock_bar_write32(struct pci_dev *pdev, int res, u64 off, u32 v);
int nv_rs_usb_dock_bar_fill32(struct pci_dev *pdev, u64 off, u32 value, u32 count);
/* Streams `n` bytes (multiple of 4) to offset `off` of PCI resource `res` (a 64-bit BAR) with posted writes. */
int nv_rs_usb_dock_bar_write_block(struct pci_dev *pdev, int res, u64 off, const void *src, size_t n);
int nv_rs_usb_dock_bar_read_block(struct pci_dev *pdev, int res, u64 off, void *dst, size_t n);
/* The dock's 512 KiB SRAM is the only memory the GPU reaches as system memory, at bus address
 * NV_RS_USB_SRAM_BUS; the host writes it in 16 KiB slots. GSP boot layout (tinygrad's): */
#define NV_RS_USB_SRAM_BUS 0x200000ULL
/* The SRAM layout of a GSP boot lives in ga10x_gsp.rs (USB_SRAM_*). */
bool nv_rs_usb_direct_upload(void);
unsigned int nv_rs_usb_half_slots(void);
bool nv_rs_usb_generic(void);
bool nv_rs_usb_list_sample(void);
bool nv_rs_usb_postlude(void);
bool nv_rs_usb_short_dispatch(void);
unsigned int nv_rs_usb_dispatch_limit(void);
int nv_rs_usb_dock_pipe(struct pci_dev *pdev, u64 base, u64 length, u64 sample_base, u64 sample_length, void *ctx, int (*run)(void *, void *));
int nv_rs_usb_dock_sram_write(struct pci_dev *pdev, u32 off, const void *src, size_t n);
int nv_rs_usb_dock_sram_read(struct pci_dev *pdev, u32 off, void *dst, size_t n);
int nv_rs_usb_dock_sram_read_begin(struct pci_dev *pdev, u32 off, size_t n);
int nv_rs_usb_dock_sram_read_finish(struct pci_dev *pdev, u32 off, void *dst, size_t n, bool go);
int nv_rs_usb_dock_msi_arm(struct pci_dev *pdev, bool on);
int nv_rs_usb_dock_gsp_stream(struct pci_dev *pdev, u32 ring_off, u32 ring_bytes, size_t total_bytes,
                              bool (*fill)(void *ctx, size_t off, u8 *dst, size_t n), void *ctx,
                              u32 start_off, u32 start_val);
/* True when `phys` lies in a bound dock's fake BAR window, which no CPU mapping may use. */
bool nv_rs_usb_dock_owns_phys(u64 phys);
int nv_rs_usb_dock_register(void);
void nv_rs_usb_dock_unregister(void);
#endif
