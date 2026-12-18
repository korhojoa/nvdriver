/* SPDX-License-Identifier: MIT */
#ifndef NV_RS_UVM_NODE_H
#define NV_RS_UVM_NODE_H
#include <linux/types.h>
int nv_rs_uvm_dock_offset(u32 client, u32 memory, u64 va, u64 bytes, u64 *offset);
struct device;
int nv_rs_uvm_node_init(void);
void nv_rs_uvm_node_exit(void);
void nv_rs_uvm_unmap_gpu_dev(struct device *dev);
void nv_rs_uvm_retire_pci_dma(struct device *dev);
void nv_rs_uvm_schedule_deferred_drain(void);
#endif
