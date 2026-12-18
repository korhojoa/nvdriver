/* SPDX-License-Identifier: MIT */
#ifndef NV_RS_PCI_ADAPTER_H
#define NV_RS_PCI_ADAPTER_H
#ifndef NV_RS_PCI_HOST_FIXTURE
#include <linux/types.h>
#endif
struct pci_dev;
struct device;
struct task_struct;
struct nv_rs_pci;
/* Called only by this driver's PCI probe, after Linux has assigned ownership.
 * Does not initialize engines or claim CUDA readiness. */
int nv_rs_pci_open(struct pci_dev *pdev, struct nv_rs_pci **out);
/* Linux resource index of GPU BAR0 (0), BAR1 (1) or BAR3 (2); see pci_adapter.c. */
int nv_rs_pci_bar_index(struct pci_dev *pdev, unsigned int bar);
bool nv_rs_pci_get(struct nv_rs_pci *pci);
void nv_rs_pci_put(struct nv_rs_pci *pci);
struct device *nv_rs_pci_device(struct nv_rs_pci *pci);
void *nv_rs_pci_pdev(struct nv_rs_pci *pci);
bool nv_rs_pci_is_removed(struct nv_rs_pci *pci);
bool nv_rs_pci_is_suspended(struct nv_rs_pci *pci);
/* GPU behind the USB dock (usb_dock_adapter.c): video memory and the dock's SRAM. */
/* Owned by the PCI instance. The USB pump lock serializes access. */
struct nv_rs_dock_stats {
    u32 sync, wb, skip, done, acq;
    /* BAR writes and reads (count, bytes, ns), kicks (count, entries, ns)
     * and GP_GET reads (count, ns). */
    u64 bar[2][3], kick[3], get[2], fwd_ns, wb_ns, runs;
};
struct nv_rs_dock_binding {
    unsigned long maps;
    int batch_error, error;
    bool client_rejected, stopped;
};
struct nv_rs_dock_stage {
    struct nv_rs_dock_stats stats;
    struct nv_rs_dock_binding binding;
    struct nv_rs_dock_wc *wc;
    void *buf;
    u32 copies, busy;
};
struct nv_rs_dock_stage *nv_rs_pci_usb_stage(struct nv_rs_pci *pci);
bool nv_rs_pci_is_usb(struct nv_rs_pci *pci);
int nv_rs_pci_usb_vram_write(struct nv_rs_pci *pci, u64 vram_off, const u8 *src, u64 len);
int nv_rs_pci_usb_queue(struct nv_rs_pci *pci, void *ctx, int (*run)(void *, void *));
int nv_rs_pci_usb_pipe(struct nv_rs_pci *pci, void *ctx, int (*run)(void *, void *));
int nv_rs_pci_usb_sram_write(struct nv_rs_pci *pci, u32 off, const u8 *src, u64 len);
int nv_rs_pci_usb_sram_read(struct nv_rs_pci *pci, u32 off, u8 *dst, u64 len);
/* An SRAM read the GPU starts (usb_dock_adapter.c): begin arms it; finish always ends it. */
int nv_rs_pci_usb_sram_read_begin(struct nv_rs_pci *pci, u32 off, u64 len);
int nv_rs_pci_usb_sram_read_finish(struct nv_rs_pci *pci, u32 off, u8 *dst, u64 len, bool go);
int nv_rs_pci_usb_msi_arm(struct nv_rs_pci *pci, bool on);
int nv_rs_pci_usb_bar_rw32(struct nv_rs_pci *pci, int bar, u64 off, u32 *v, bool write);
int nv_rs_pci_usb_wc_window(struct nv_rs_pci *pci, u64 *base, u64 *bytes);
int nv_rs_pci_usb_wc_block(struct nv_rs_pci *pci, u64 rel, void *buf, u64 n, bool write);
/* Internal mapping metadata only. Caller retains the PCI lease throughout use;
 * mapped is this driver's kernel mapping, never a userspace-visible address. */
int nv_rs_pci_bar0_info(struct nv_rs_pci *,u64 *mapped,u64 *physical,u64 *bytes);
/* Caller quiesces engines/IRQs first; leases retain OS resources until drained. */
void nv_rs_pci_mark_removed(struct nv_rs_pci *pci);
int nv_rs_pci_power_get(struct nv_rs_pci *pci);
void nv_rs_pci_power_put(struct nv_rs_pci *pci);
void nv_rs_pci_pm_resume_enter(struct nv_rs_pci *pci);
void nv_rs_pci_pm_resume_leave(struct nv_rs_pci *pci);
bool nv_rs_pci_is_pm_resuming_current(struct nv_rs_pci *pci);
bool nv_rs_pci_is_pm_resume_caller(struct nv_rs_pci *pci);
void nv_rs_pci_pm_resume_set_rt_task(struct nv_rs_pci *pci, struct task_struct *task);
void nv_rs_pci_pm_runtime_err_schedule(struct nv_rs_pci *pci,
                                       bool (*can_retry)(struct pci_dev *pdev));
void nv_rs_pci_pm_runtime_err_flush(struct nv_rs_pci *pci);
void nv_rs_pci_pm_runtime_err_stop(struct nv_rs_pci *pci);
int nv_rs_pci_negotiate_dma(struct nv_rs_pci *pci, unsigned int bits);
int nv_rs_pci_dma_acquire(struct nv_rs_pci *pci, unsigned int bits);
int nv_rs_pci_widen_dma(struct nv_rs_pci *pci, unsigned int bits);
void nv_rs_pci_dma_release(struct nv_rs_pci *pci);
/* Enable returns -EIO only after attempting to set PCI_COMMAND_MASTER. */
int nv_rs_pci_bus_master(struct nv_rs_pci *pci, bool enable);
int nv_rs_pci_bus_master_disable_for_gen(struct nv_rs_pci *pci, u64 expected_gen);
/* Revoke Bus Master enable authority and clear PCI_COMMAND_MASTER under p->access
 * on lost-device PM suspend so no concurrent boot worker can re-enable Bus Master. */
void nv_rs_pci_revoke_bus_master_for_suspend(struct nv_rs_pci *pci);
bool nv_rs_pci_clear_suspend_dma_revoked(struct nv_rs_pci *pci);
bool nv_rs_pci_is_suspend_dma_revoked(struct nv_rs_pci *pci);
u64 nv_rs_pci_suspend_dma_gen(struct nv_rs_pci *pci);
void nv_rs_pci_advance_suspend_dma_gen(struct nv_rs_pci *pci);
/* Process-context metadata lookup only; acquires/releases the target PCI ref.
 * Inputs stay wide until validated, before PCI_DEVFN can truncate them. */
/* Disable bus mastering, verify it in PCI config, and drain pending transactions. */
int nv_rs_pci_quiesce_dma(struct nv_rs_pci *pci);
int nv_rs_pci_quiesce_retained_dma(struct nv_rs_pci *pci);
int nv_rs_pci_save_state_master_disabled(struct pci_dev *pdev);
void nv_rs_pci_retain_devinit_dma(struct nv_rs_pci *pci);
int nv_rs_pci_drain_removed_dma(struct nv_rs_pci *pci);
/* Takes a PCI reference for the deferred LiveEngine DMA handoff. */
void nv_rs_pci_retain_removed_dma(struct nv_rs_pci *pci);
int nv_rs_pci_function_present(struct nv_rs_pci *pci, u32 domain, u32 bus,
                               u32 slot, u32 function, bool *present);
/* Read-only target config access. Missing target is ENOENT, disconnected owner
 * or target ENODEV, PCI read failure EIO. A successful ffffffff is a value. */
int nv_rs_pci_read_config32(struct nv_rs_pci *pci, u32 domain, u32 bus,
                           u32 slot, u32 function, u32 offset, u32 *value);
int nv_rs_pci_bar2_map(struct nv_rs_pci *pci, u64 bytes);
void nv_rs_pci_bar2_unmap(struct nv_rs_pci *pci);
int nv_rs_pci_bar2_read32(struct nv_rs_pci *pci, u64 offset, u32 *value);
int nv_rs_pci_bar2_write32(struct nv_rs_pci *pci, u64 offset, u32 value);
int nv_rs_pci_bar1_bytes(struct nv_rs_pci *pci, u64 *bytes);
int nv_rs_pci_bar1_map(struct nv_rs_pci *pci, u64 offset, u64 bytes);
void nv_rs_pci_bar1_unmap(struct nv_rs_pci *pci);
int nv_rs_pci_bar1_read32(struct nv_rs_pci *pci, u64 offset, u32 *value);
int nv_rs_pci_bar1_write32(struct nv_rs_pci *pci, u64 offset, u32 value);
int nv_rs_pci_bar1_zero_wc(struct nv_rs_pci *pci, u64 offset, u64 bytes);
int nv_rs_pci_bar1_zero(struct nv_rs_pci *pci, u64 offset, u64 bytes);
int nv_rs_pci_bar1_wc_map(struct nv_rs_pci *pci, u64 offset, u64 bytes);
void nv_rs_pci_bar1_wc_unmap(struct nv_rs_pci *pci);
int nv_rs_pci_bar1_wc_read64(struct nv_rs_pci *pci, u64 rel_off, u64 *value);
int nv_rs_pci_usb_wc_read32(struct nv_rs_pci *pci, u64 rel, u32 *value);
int nv_rs_pci_bar1_wc_write64(struct nv_rs_pci *pci, u64 rel_off, u64 value);
int nv_rs_pci_bar1_wc_write_words(struct nv_rs_pci *pci, u64 rel_off, const u32 *words, u32 count);
int nv_rs_pci_bar1_wc_fill32(struct nv_rs_pci *pci, u64 rel_off, u32 value, u32 count);
int nv_rs_pci_bar1_wc_write_vram_ptes(struct nv_rs_pci *pci, u64 rel_off, u64 phys_start,
                                      u64 step_bytes, u64 flags, u32 count);
int nv_rs_pci_bar1_wc_write_sysmem_ptes(struct nv_rs_pci *pci, u64 rel_off, const u64 *dmas,
                                        u64 flags, u32 count);
int nv_rs_pci_read32(struct nv_rs_pci *pci, u64 offset, u32 *value);
int nv_rs_pci_write32(struct nv_rs_pci *pci, u64 offset, u32 value);
/* BAR0 32-bit write serialized under p->access against suspend DMA revocation. */
int nv_rs_pci_write32_unless_suspend_revoked(struct nv_rs_pci *pci, u64 offset, u32 value);
/* Execute a non-sleeping callback under p->access iff the PCI lease is neither
 * removed (-ENODEV) nor suspend-DMA-revoked (-EIO). */
int nv_rs_pci_call_unless_suspend_revoked(struct nv_rs_pci *pci,
                                          void (*fn)(void *),
                                          void *ctx);
/* Perform a release store `*dst = value` under p->access iff the PCI lease is
 * neither removed (-ENODEV) nor suspend-DMA-revoked (-EIO), serializing shared
 * queue write-pointer commits against suspend DMA revocation. */
int nv_rs_pci_store_u32_release_unless_suspend_revoked(struct nv_rs_pci *pci,
                                                       u32 *dst,
                                                       u32 value);
/* Publish session state under p->access only for the current live DMA generation. */
int nv_rs_pci_store_u32_release_for_gen(struct nv_rs_pci *pci, u32 *dst,
                                       u32 value, u64 generation);
int nv_rs_pci_bar0_read64(struct nv_rs_pci *pci, u64 offset, u64 *value);
int nv_rs_pci_bar0_write64(struct nv_rs_pci *pci, u64 offset, u64 value);
int nv_rs_pci_bar0_is_zero64(struct nv_rs_pci *pci, u64 offset, u32 count, bool *all_zero);
int nv_rs_pci_bar0_fill32(struct nv_rs_pci *pci, u64 offset, u32 value, u32 count);
int nv_rs_pci_bar0_write_vram_ptes(struct nv_rs_pci *pci, u64 offset, u64 phys_start,
                                   u64 step_bytes, u64 flags, u32 count);
int nv_rs_pci_bar0_write_sysmem_ptes(struct nv_rs_pci *pci, u64 offset, const u64 *dmas,
                                     u64 flags, u32 count);
/* Hardirq callers hold a PCI lease; close/synchronize IRQs before remove.
 * No sleeping or register-RMW serialization is provided by these primitives. */
int nv_rs_pci_read32_irq(struct nv_rs_pci *pci, u64 offset, u32 *value);
int nv_rs_pci_write32_irq(struct nv_rs_pci *pci, u64 offset, u32 value);
unsigned long nv_rs_pci_timer_irq_lock(struct nv_rs_pci *pci);
void nv_rs_pci_timer_irq_unlock(struct nv_rs_pci *pci, unsigned long flags);
unsigned long nv_rs_pci_fifo_irq_lock(struct nv_rs_pci *pci);
void nv_rs_pci_fifo_irq_unlock(struct nv_rs_pci *pci, unsigned long flags);
void nv_rs_pci_context_wc_flush(void);
unsigned long nv_rs_pci_context_irq_lock(struct nv_rs_pci *pci);
void nv_rs_pci_context_irq_unlock(struct nv_rs_pci *pci, unsigned long flags);
unsigned long nv_rs_pci_pmu_mutex_lock(struct nv_rs_pci *pci);
void nv_rs_pci_pmu_mutex_unlock(struct nv_rs_pci *pci, unsigned long flags);
unsigned long nv_rs_pci_pmu_dmem_lock(struct nv_rs_pci *pci);
void nv_rs_pci_pmu_dmem_unlock(struct nv_rs_pci *pci, unsigned long flags);
int nv_rs_pci_flush32(struct nv_rs_pci *pci, u64 offset, u32 *value);
#endif
