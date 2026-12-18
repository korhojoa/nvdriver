// SPDX-License-Identifier: MIT
#include "memory_copy.h"

/* Borrow allocation metadata only while the registry lock is held. */
struct nv_rs_dock_host {
    void *kernel, *coherent, **pages;
    u64 count, coherent_bytes;
    u32 shift;
    bool external, writable;
};
extern int nv_rs_usb_host_transfer(const struct nv_rs_dock_host *, u64, void *, u64, bool, u8 *,
                                   void *(*)(void *), void (*)(void *), void (*)(void *, const void *, size_t));

static void *dock_map_page(void *page) { return kmap_local_page((struct page *)page); }
static void dock_unmap_page(void *addr) { kunmap_local(addr); }

/* before: the bytes host and GPU last agreed on; a merge advances it. */
int nv_rs_dock_host_transfer(u64 token, u64 off, void *buf, u64 len, bool to_host, u8 *before)
{
    struct nv_rs_rmapi_alloc *a;
    struct nv_rs_dock_host view;
    int rc;

    mutex_lock(&nv_rs_rmapi_alloc_lock);
    a = nv_rs_rmapi_alloc_find(token);
    if (a)
        view = (struct nv_rs_dock_host){ a->kernel, a->coherent_cpu, (void **)a->pages,
            a->count, a->coherent_bytes, PAGE_SHIFT, a->external_dma, a->writable };
    rc = nv_rs_usb_host_transfer(a ? &view : NULL, off, buf, len, to_host, before,
                                 dock_map_page, dock_unmap_page, nv_rs_copy_owned);
    mutex_unlock(&nv_rs_rmapi_alloc_lock);
    return rc;
}

int nv_rs_dock_host_copy(u64 token, u64 off, void *buf, u64 len, bool to_host)
{
    return nv_rs_dock_host_transfer(token, off, buf, len, to_host, NULL);
}

/* Mirror copies to the GPU (pushbuffers and the data ranges their work reads) are held until the next
 * other GPU access and then sent sorted by address, adjacent pieces as one block: each block is a USB
 * control transfer with a fixed cost ([O] about 0.6 ms per transfer on a 5 Gbit/s link, almost independent
 * of its size), and the pushbuffer pieces of one decode step follow each other in memory (for example
 * 8 GPFIFO entries in one 4 KiB run) with data ranges between them. Nothing the GPU runs reads these bytes before the kick that follows,
 * so their order among themselves does not matter; every other access (reads, semaphore writes, the
 * kick) sends them first (nv_rs_dock_flush), and a piece that overlaps a held one too.
 * Caller holds nv_rs_dock_probe_lock. */
extern size_t nv_rs_usb_dock_batch_size(void);
extern int nv_rs_usb_bar(struct nv_rs_pci *, struct nv_rs_dock_binding *, struct nv_rs_dock_wc *,
                         u64, void *, u64, bool, bool);

struct nv_rs_dock_wc *nv_rs_dock_held(struct nv_rs_pci *pci)
{
    struct nv_rs_dock_stage *stage = nv_rs_pci_usb_stage(pci);

    lockdep_assert_held(&nv_rs_dock_probe_lock);
    return stage->binding.error || stage->binding.batch_error ? NULL : stage->wc;
}

int nv_rs_dock_flush(struct nv_rs_pci *pci)
{
    struct nv_rs_dock_stage *stage = nv_rs_pci_usb_stage(pci);

    return nv_rs_usb_bar(pci, &stage->binding, stage->wc, 0, NULL, 0, false, false);
}

int nv_rs_dock_bar(struct nv_rs_pci *pci, u64 rel, void *buf, u64 n, bool write, bool hold)
{
    struct nv_rs_dock_stage *stage = nv_rs_pci_usb_stage(pci);

    if (write && hold && !stage->wc)
        stage->wc = kvzalloc(nv_rs_usb_dock_batch_size(), GFP_KERNEL);
    return nv_rs_usb_bar(pci, &stage->binding, stage->wc, rel, buf, n, write, hold);
}

static void nv_rs_dock_queue_free(struct nv_rs_dock_queue *state)
{
    int i;

    if (!state)
        return;
    for (i = 0; i < DOCK_WRITEBACKS; i++)
        kvfree(state->wb[i].snapshot);
    kvfree(state->segment);
    kvfree(state);
}

extern struct nv_rs_dock_client *nv_rs_usb_unmap(struct nv_rs_dock_client *, u64, u64, u64,
                                                  struct nv_rs_dock_mirror *, u64 *);
extern void nv_rs_usb_forget_pending(struct nv_rs_dock_client *, u64, u64);

/* Drain the current pump pass, including its final BAR flush, before
 * returning physical memory to UVM. Same lock order as shadow close. */
bool nv_rs_usb_mirror_take(u64 space, u64 va, u64 len, u64 *phys, u64 *bytes, u32 *gpu_id);
bool nv_rs_usb_mirror_take(u64 space, u64 va, u64 len, u64 *phys, u64 *bytes, u32 *gpu_id)
{
    struct nv_rs_dock_mirror released = { 0 };
    struct nv_rs_dock_client *owner;
    u64 end;

    mutex_lock(&nv_rs_dock_probe_lock);
    mutex_lock(&nv_rs_dock_mirror_lock);
    owner = nv_rs_usb_unmap(nv_rs_dock_clients, space, va, len, &released, &end);
    if (owner) {
        mutex_unlock(&nv_rs_dock_mirror_lock);
        nv_rs_usb_forget_pending(owner, va, end);
        mutex_lock(&nv_rs_dock_mirror_lock);
        if (released.used) {
            *phys = released.phys;
            *bytes = released.len;
            *gpu_id = released.gpu_id;
            nv_rs_dock_client_put(owner);
        }
    }
    mutex_unlock(&nv_rs_dock_mirror_lock);
    mutex_unlock(&nv_rs_dock_probe_lock);
    return released.used;
}

extern u32 nv_rs_usb_stage_bytes(void);
extern bool nv_rs_usb_pipeline_candidate(u64 bytes);
struct nv_rs_dock_span {
    u64 phys, page, token, rel, bytes;
    void *buffer;
    u8 *snapshot; /* upload source, or the agreed bytes a readback advances */
    u32 gpu;
    bool upload, direct, fallback;
    void *postlude;
};
extern int nv_rs_usb_stage_range(struct nv_rs_pci *, const struct nv_rs_dock_span *, u64 *, int *, int *, bool *);

static void nv_rs_rmapi_alloc_put(struct nv_rs_rmapi_alloc *);
static pgprot_t nv_rs_rmapi_kernel_prot(const struct nv_rs_rmapi_alloc *);

void *nv_rs_dock_hold_upload(u64 token)
{
    struct nv_rs_rmapi_alloc *a;
    mutex_lock(&nv_rs_rmapi_alloc_lock);
    a = nv_rs_alloc_reg_retain(token);
    mutex_unlock(&nv_rs_rmapi_alloc_lock);
    return a;
}

void nv_rs_dock_put_upload(void *a)
{
    nv_rs_rmapi_alloc_put(a);
}

/* A private view of the pages for this synchronous upload. The registry's
 * kernel mapping can be unmapped separately, so never borrow that address.
 * No allocation lock is held during USB I/O or completion waits. */
static struct nv_rs_rmapi_alloc *dock_map_upload(struct nv_rs_dock_span *range, void **mapping)
{
    struct nv_rs_rmapi_alloc *a;
    u64 off, end, first, last, i;

    if (!range->upload || range->direct || range->snapshot || !nv_rs_usb_direct_upload() ||
        !nv_rs_usb_pipeline_candidate(range->bytes) ||
        range->page > (U64_MAX - range->rel) / 4096)
        return NULL;
    off = range->page * 4096 + range->rel;
    if (range->bytes > U64_MAX - off)
        return NULL;
    end = off + range->bytes;
    first = off >> PAGE_SHIFT;
    last = (end - 1) >> PAGE_SHIFT;
    if (last - first >= UINT_MAX)
        return NULL;

    a = nv_rs_dock_hold_upload(range->token);
    if (!a)
        return NULL;
    if (!a->external_dma && !a->coherent_cpu && last < a->count) {
        for (i = first; i <= last; i++)
            if (!a->pages[i])
                goto fallback;
        *mapping = vmap(a->pages + first, last - first + 1, VM_MAP, nv_rs_rmapi_kernel_prot(a));
        if (*mapping) {
            range->snapshot = (u8 *)*mapping + offset_in_page(off);
            return a;
        }
    }
fallback:
    nv_rs_rmapi_alloc_put(a);
    return NULL;
}

int nv_rs_dock_stage_range(struct nv_rs_pci *pci, const struct nv_rs_dock_mirror *m, u64 rel, u64 bytes,
                                  void *buf, u8 *snapshot, bool upload, bool direct, bool fallback, bool *host_failure, void *postlude)
{
    struct nv_rs_dock_stage *stage = nv_rs_pci_usb_stage(pci);
    struct nv_rs_dock_span range = {
        .phys = m->phys, .page = m->start_page, .token = m->token, .rel = rel, .bytes = bytes,
        .buffer = buf, .snapshot = snapshot, .gpu = m->gpu_id,
        .upload = upload, .direct = direct, .fallback = fallback, .postlude = postlude,
    };
    u64 start = ktime_get_ns(), t[3] = { 0 };
    struct nv_rs_rmapi_alloc *held;
    void *mapping = NULL;
    int rc;

    lockdep_assert_held(&nv_rs_rmapi_lock);
    held = dock_map_upload(&range, &mapping);
    rc = nv_rs_usb_stage_range(pci, &range, t, &stage->binding.error, &stage->binding.batch_error, host_failure);
    if (held) {
        vunmap(mapping);
        nv_rs_rmapi_alloc_put(held);
    }
    if (!rc && !direct)
        stage->copies++;

    if (stage->binding.error)
        pr_err("nvidia_rs: usb dock: SRAM transfer failed (%d), rebind required\n", rc);
    if (!direct && usb_dock_trace && bytes >= (1U << 20))
        pr_info("nvidia_rs: usb dock: SRAM copy %s of %llu bytes: %llu us (host memory %llu, USB %llu, copy engine %llu)\n",
                upload ? "to the GPU" : "to the host", bytes, (ktime_get_ns() - start) / 1000, t[0] / 1000,
                t[1] / 1000, t[2] / 1000);
    return rc;
}

bool nv_rs_dock_sram_enabled(void)
{
    return usb_dock_sram_copy;
}

u8 *nv_rs_dock_stage_buffer(struct nv_rs_pci *pci)
{
    struct nv_rs_dock_stage *stage = nv_rs_pci_usb_stage(pci);

    if (!stage->buf)
        stage->buf = vmalloc(nv_rs_usb_stage_bytes());
    return stage->buf;
}

u8 *nv_rs_dock_scratch(u32 bytes)
{
    return kvmalloc(bytes, GFP_KERNEL);
}
