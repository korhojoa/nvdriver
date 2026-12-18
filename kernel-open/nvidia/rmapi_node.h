/* SPDX-License-Identifier: MIT */
#ifndef NV_RS_RMAPI_NODE_H
#define NV_RS_RMAPI_NODE_H
struct device;
struct pci_dev;
struct nv_rs_gpu_owner;
struct nv_rs_pci;
struct nv_rs_dock_client;
struct mm_struct;
struct nv_rs_dock_client *nv_rs_dock_alloc_owner(struct mm_struct *mm);
void nv_rs_dock_drop_owner(struct nv_rs_dock_client *owner);
unsigned long *nv_rs_dock_alloc_words(u32 words);
struct nv_rs_dock_queue;
struct nv_rs_dock_mirror;
struct nv_rs_dock_wb;
struct nv_rs_dock_sem;
struct nv_rs_dock_channel;
struct nv_rs_dock_submit;
struct nv_rs_dock_mapping;
void nv_rs_dock_map_reply(u32 fd, const struct nv_rs_dock_mapping *m);
void nv_rs_dock_registry_lock(void);
void nv_rs_dock_registry_unlock(void);
void nv_rs_dock_reply_trace(u32 cmd, u32 size, const u8 *top);
int nv_rs_dock_probe_submit(u32 client);
struct nv_rs_dock_wc *nv_rs_dock_held(struct nv_rs_pci *pci);
int nv_rs_dock_flush(struct nv_rs_pci *pci);
int nv_rs_dock_bar(struct nv_rs_pci *pci, u64 rel, void *buf, u64 n, bool write, bool hold);
int nv_rs_dock_host_copy(u64 token, u64 off, void *buf, u64 len, bool to_host);
int nv_rs_dock_stage_range(struct nv_rs_pci *pci, const struct nv_rs_dock_mirror *m, u64 rel, u64 bytes,
                           void *buf, u8 *snapshot, bool upload, bool direct, bool fallback, bool *host_failure, void *postlude);
bool nv_rs_dock_sram_enabled(void);
u8 *nv_rs_dock_stage_buffer(struct nv_rs_pci *pci);
u8 *nv_rs_dock_scratch(u32 bytes);
int nv_rs_dock_bar_xfer(struct nv_rs_pci *pci, u64 rel, void *buf, u64 n, bool write, u32 pieces);
struct nv_rs_dock_shadow;
struct nv_rs_dock_bell;
void nv_rs_dock_pin_bell(struct nv_rs_dock_shadow *s, struct nv_rs_dock_bell *out);
void nv_rs_dock_unmap_bell(const struct nv_rs_dock_bell *bell);
struct nv_rs_dock_poll_route;
void nv_rs_dock_poll_view(struct nv_rs_dock_shadow *map, struct nv_rs_dock_poll_route *route);
void nv_rs_dock_schedule_map(struct nv_rs_dock_shadow *map);
struct nv_rs_dock_view;
struct nv_rs_dock_storage;
void nv_rs_dock_wake_file(struct nv_rs_dock_shadow *map, int rc);
bool nv_rs_dock_try_rm(u32 *busy);
bool nv_rs_dock_work_forward(struct nv_rs_dock_shadow *q, struct nv_rs_dock_shadow *bell, u64 *start, u64 *submitted);
bool nv_rs_dock_work_copy(struct nv_rs_dock_shadow *q, unsigned long started, bool *done);
void nv_rs_dock_work_finish(struct nv_rs_dock_shadow *q, u64 start, u64 submitted, bool open);
void nv_rs_dock_new_batch(struct nv_rs_dock_shadow *q);
struct nv_rs_dock_shadow *nv_rs_dock_map_next(struct nv_rs_dock_shadow *prev);
void nv_rs_dock_map_view(struct nv_rs_dock_shadow *q, struct nv_rs_dock_view *view, struct nv_rs_dock_storage *storage);
int nv_rs_dock_map_reserve(struct nv_rs_dock_shadow *q, u32 entries, u32 bytes);
void nv_rs_dock_channel_trace(u32 event, u32 slot, u32 object, u32 token, u64 ring, u32 entries, u64 userd);
int nv_rs_dock_mirror_lookup(struct nv_rs_dock_client *owner, u64 va, u64 len, struct nv_rs_dock_mirror *out);
bool nv_rs_dock_mirror_find(struct nv_rs_dock_client *owner, u64 va, u64 len, struct nv_rs_dock_mirror *out);
int nv_rs_dock_peek(struct nv_rs_dock_client *owner, struct nv_rs_pci *pci, u64 va, u32 len, void *buf, bool gpu);
int nv_rs_dock_poke(struct nv_rs_dock_client *owner, struct nv_rs_pci *pci, u64 va, u32 len, const void *buf, bool gpu);
void nv_rs_dock_free_buffer(u8 *ptr);
void nv_rs_dock_trace_late(const struct nv_rs_dock_wb *s);
void nv_rs_dock_trace_release(const struct nv_rs_dock_sem *s);
void nv_rs_dock_trace_refresh(u64 va, u32 bytes, u64 uploaded);
void nv_rs_dock_timeout(struct nv_rs_pci *pci, u64 va, const struct nv_rs_dock_sem *s, const u32 *value,
                        u32 n, const struct nv_rs_dock_channel *c, bool acquire);
unsigned long nv_rs_dock_ticks(void);
u32 nv_rs_dock_shadow_word(struct nv_rs_dock_shadow *queue, u32 offset);
void nv_rs_dock_shadow_store(struct nv_rs_dock_submit *io, u32 offset, u32 value);
int nv_rs_dock_lookup_entry(struct nv_rs_dock_submit *io, u64 va, u64 bytes);
int nv_rs_dock_upload_entry(struct nv_rs_dock_submit *io, u64 va, u32 bytes, u32 *segment);
int nv_rs_dock_submit_flush(struct nv_rs_dock_submit *io);
bool nv_rs_dock_submit_bases(struct nv_rs_dock_submit *io, u64 *queue, u64 *bell);
int nv_rs_dock_submit_list(struct nv_rs_dock_submit *io, void *ctx, int (*run)(void *, void *));
int nv_rs_dock_submit_ring(struct nv_rs_dock_submit *io, u64 offset, const u32 *words, u32 bytes);
int nv_rs_dock_submit_put(struct nv_rs_dock_submit *io, u64 offset, u32 put);
int nv_rs_dock_submit_token(struct nv_rs_dock_submit *io, u32 token);
int nv_rs_dock_submit_get(struct nv_rs_dock_submit *io, u64 offset, u32 *get);
void nv_rs_dock_submit_profile(struct nv_rs_dock_submit *io, u32 token, u32 count, u32 put, int rc);
void nv_rs_dock_trace_entry(struct nv_rs_dock_submit *io, u32 i, u64 va, u32 words, u32 lo, u32 hi);
void nv_rs_dock_conflict(u32 index, u64 va, u64 bytes, u64 arg, bool all);
void nv_rs_dock_method_log(u32 ch, u32 entry, u32 offset, u32 method, u32 value);
void nv_rs_dock_trace_words(struct nv_rs_dock_submit *io, u32 i, u64 va, u32 words, const u32 *seg);
int nv_rs_dock_sync_data(struct nv_rs_dock_client *owner, struct nv_rs_pci *pci, u64 va, u64 bytes, bool upload, bool *host_failure);
u8 *nv_rs_dock_pin_buffer(u32 bytes);
void nv_rs_dock_stopped(struct nv_rs_dock_submit *io);
void nv_rs_dock_report_entry(struct nv_rs_dock_submit *io, u32 get, u32 index, u64 va, u32 words, int rc,
                             const u32 *preview, u32 len);
void nv_rs_dock_report_payload(bool high, u32 value);
void nv_rs_dock_host_execution(u32 ch, u32 entry, u32 word, u64 address, u64 payload, u32 execute);
void nv_rs_dock_report_execution(u64 va, u32 value, u32 op, const u32 *h, const u32 *g, int hr, int gr);
u32 *nv_rs_dock_diff_buffer(u32 bytes);
void nv_rs_dock_diff(u64 va, u32 host, u32 gpu);
void nv_rs_dock_diff_result(u64 va, u64 bytes, u64 count, int rc);
void nv_rs_dock_note_replaced(u64 off, u64 bytes, u64 count, u64 total);
void nv_rs_dock_note_image(u64 va, u32 bytes, u64 count, u64 total);
void nv_rs_dock_range(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, u64 va, u64 bytes, int dir, const char *what, void *pending);
void *nv_rs_dock_hold_upload(u64 token);
void nv_rs_dock_put_upload(void *a);
void nv_rs_dock_table_pointer(struct nv_rs_dock_client *owner, u64 base, u32 bytes, u64 target);
void nv_rs_dock_pin_lock(void);
void nv_rs_dock_pin_unlock(void);
bool nv_rs_dock_pin_writable(const struct nv_rs_dock_mirror *m);
bool nv_rs_dock_visit_pin(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, const struct nv_rs_dock_mirror *m);
void nv_rs_dock_launch_pins(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, u64 argument);
void nv_rs_dock_trace_inline(struct nv_rs_dock_queue *state, u32 index, u64 base, u32 word);
int nv_rs_dock_host_transfer(u64 token, u64 off, void *buf, u64 len, bool to_host, u8 *before);

/* Bus-agnostic GPU identity and BAR/IRQ descriptor for PCIe or SoC platform GPUs. */
struct nv_rs_rmapi_gpu_desc {
    struct device *dev;
    u32 domain;
    u8 bus;
    u8 slot;
    u8 function;
    u16 vendor;
    u16 device;
    u16 subsystem_vendor;
    u16 subsystem;
    u8 revision;
    u32 pci_class; /* pdev->class: base, sub, programming interface */
    u32 irq;
    u64 bar0;
    u64 bar0_size;
    u64 bar1;
    u64 bar1_size;
    u64 bar2;
    u64 bar2_size;
    u32 boot0;
    u8 dma_bits;
    /* PDB_PROP_GPU_PRIMARY_DEVICE: the boot VGA device or the GPU of a firmware framebuffer console
     * (bit 0 of nv_rs_rmapi_gpu.reserved, the BOOT_MASTER bit of the GPU id info). */
    u8 primary;
    int (*read32)(void *cookie, u64 offset, u32 *value);
    void (*release)(void *cookie);
    void *cookie;
};
/* RM API nodes of the Rust driver: the control node /dev/nvidia-rs-rmapi-ctl and one device
 * node /dev/nvidia-rs-rmapi-gpu<minor> per listed GPU. They speak the escape protocol of the
 * original's nodes as far as the implementation notes say; they do not use the original's
 * names or major number. Process context only. */
/* nv->primary_vga (nv-pci.c): the GPU's ROM resource is the shadowed boot VGA ROM (IORESOURCE_ROM_SHADOW). */
bool nv_rs_rmapi_primary_vga(struct pci_dev *pdev);
/* nv_get_screen_info's fbSize: the size of a firmware framebuffer console mapped on this GPU, 0 without one. */
u64 nv_rs_rmapi_console_size(struct pci_dev *pdev);

int nv_rs_rmapi_node_init(void);
void nv_rs_rmapi_node_exit(void);
void nv_rs_rmapi_stop_backing_reclaim(void);
/* Query after RM node initialization, before publishing UVM compatibility names. */
bool nv_rs_rmapi_owns_standard_nodes(void);
/* A PCI function this driver has bound becomes visible to NV_ESC_CARD_INFO and the
 * probed-GPU controls and gets its device node. `boot0` is PMC_BOOT_0 as the probe read
 * it. Returns the minor number assigned to it or a negative errno. */
int nv_rs_rmapi_node_gpu_add(struct pci_dev *pdev, u32 boot0);
/* Register access for the listed GPU: `read32(cookie, offset, &value)` reads one BAR0
 * register. It is called under the node lock, only at the first open of the GPU's device
 * node, for the read-only registers the Rust side names (the Jtag word 0x1373a0 and the
 * display fuse word 0x21c04 of a GV100). `release(cookie)` is called once, outside the lock,
 * when the GPU leaves the node (nv_rs_rmapi_node_gpu_remove or node exit). */
int nv_rs_rmapi_node_gpu_reader(struct pci_dev *pdev,
                                int (*read32)(void *cookie, u64 offset, u32 *value),
                                void (*release)(void *cookie), void *cookie);
int nv_rs_rmapi_node_gpu_add_desc(const struct nv_rs_rmapi_gpu_desc *desc);
int nv_rs_rmapi_node_gpu_reader_by_bdf(u32 domain, u8 bus, u8 slot,
                                       int (*read32)(void *cookie, u64 offset, u32 *value),
                                       void (*release)(void *cookie), void *cookie);
int nv_rs_rmapi_node_gpu_runtime(struct pci_dev *pdev, struct nv_rs_gpu_owner *owner);
void nv_rs_rmapi_node_gpu_remove_by_bdf(u32 domain, u8 bus, u8 slot);
void nv_rs_rmapi_node_gpu_remove(struct pci_dev *pdev, struct nv_rs_gpu_owner *owner);
void nv_rs_rmapi_unmap_pci_dma(struct nv_rs_pci *pci);
#ifndef NV_RS_PCI_TEST_EDU
void nv_rs_rmapi_retire_pci_dma(struct nv_rs_pci *pci);
bool nv_rs_rmapi_defer_pci_dma_unmap(struct nv_rs_pci *pci);
#endif
bool nv_rs_rmapi_gp104_ce_config(u32 gpu_id, u32 *value);
void nv_rs_rmapi_revoke_runtime_userd(u32 gpu_id, bool pm_lost);
void nv_rs_rmapi_runtime_userd_ready(u32 gpu_id, bool verified_pm_resume);
struct device *nv_rs_rmapi_gpu_device_get(u32 gpu_id);
void nv_rs_rmapi_file_post(u64 owner);
unsigned int nv_rs_rmapi_gpu_dma_bits(u32 gpu_id);
void nv_rs_rmapi_gpu_negotiate_dma(u32 gpu_id, unsigned int bits);
bool nv_rs_rmapi_gpu_is_suspend_dma_revoked(u32 gpu_id);
#ifndef NV_RS_PCI_TEST_EDU
void nv_rs_rmapi_engine_events_later(void);
u64 nv_rs_rmapi_pgraph_rc_reserve_slot(u32 gpu_id, bool mark_poll_retry);
void nv_rs_rmapi_pgraph_rc_release_slots(u32 gpu_id, u64 reservation_epoch, u32 slots);
void nv_rs_rmapi_pgraph_rc_request_poll(u32 gpu_id);
void nv_rs_rmapi_schedule_pgraph_rc_fault(u32 gpu_id, u64 runtime_gen, u64 inst_ptr,
                                          u32 xid_code, u32 ex_mask, u32 detail, u32 warp_esr,
                                          u64 reservation_epoch);
void nv_rs_rmapi_purge_pgraph_rc_gpu(u32 gpu_id);
void nv_rs_rmapi_cancel_pgraph_rc_faults_for_inst(u32 gpu_id, u64 inst_ptr);
#else
static inline void nv_rs_rmapi_engine_events_later(void) {}
#endif
void nv_rs_rmapi_update_power_telemetry(u32 gpu_id, u8 idle_mode, u64 transitions,
                                        u64 idle_secs, u32 power_cap_mw);
void nv_rs_rmapi_set_power_cap_mw(u32 gpu_id, u32 power_cap_mw);
void nv_rs_rmapi_set_tensor_fp32_rate(u32 gpu_id, u8 rate);
u32 nv_rs_rmapi_handle_rc_fault(u32 gpu_id, u64 inst_ptr, u64 fault_va, u32 xid_code);
u64 nv_rs_rmapi_os_ctl_fd_owner(s32 descriptor);
u32 nv_rs_rmapi_os_ns_pid(u32 pid);
u32 nv_rs_rmapi_os_acquire_cap(u32 expected_minor, s32 fd, u64 *token_out);
void nv_rs_rmapi_os_release_cap(u64 token);
int nv_rs_rmapi_kernel_open_gpu(u32 gpu_id);
void nv_rs_rmapi_kernel_close_gpu(u32 gpu_id);
#endif
