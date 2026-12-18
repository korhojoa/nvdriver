// SPDX-License-Identifier: MIT
static struct nv_rs_dock_client *nv_rs_dock_clients;

extern int nv_rs_usb_check_file(const void *, const void *, u32, int);
extern int nv_rs_usb_owner_get(struct nv_rs_dock_client **, struct nv_rs_pci *, struct mm_struct *, u32, bool, bool,
                               const struct nv_rs_dock_mirror *, struct nv_rs_dock_client **);
extern void nv_rs_usb_owner_put(struct nv_rs_dock_client **, struct nv_rs_dock_client *);

struct nv_rs_dock_client *nv_rs_dock_alloc_owner(struct mm_struct *mm)
{
    struct nv_rs_dock_client *owner = kvzalloc(sizeof(*owner), GFP_KERNEL_ACCOUNT);

    if (owner) {
        mmgrab(mm);
        owner->mm = mm;
    }
    return owner;
}

void nv_rs_dock_drop_owner(struct nv_rs_dock_client *owner)
{
    kvfree(owner->uploads);
    mmdrop(owner->mm);
    kvfree(owner);
}

unsigned long *nv_rs_dock_alloc_words(u32 words)
{
    return kvcalloc(words, sizeof(unsigned long), GFP_KERNEL_ACCOUNT);
}

static int nv_rs_dock_client_get(struct nv_rs_pci *pci, struct mm_struct *mm, u32 gpu_id, const struct nv_rs_dock_mirror *mirror,
                                 struct nv_rs_dock_client **out)
{
    return nv_rs_usb_owner_get(&nv_rs_dock_clients, pci, mm, gpu_id, usb_dock_multi_client,
                               nv_rs_dock_probe_enabled(), mirror, out);
}

static void nv_rs_dock_client_put(struct nv_rs_dock_client *owner)
{
    nv_rs_usb_owner_put(&nv_rs_dock_clients, owner);
}

static struct nv_rs_dock_pump *nv_rs_dock_pump_slot(struct nv_rs_pci *pci)
{
    struct nv_rs_dock_pump *idle = NULL;
    unsigned int i;

    for (i = 0; i < ARRAY_SIZE(nv_rs_dock_pumps); i++) {
        struct nv_rs_dock_pump *pump = &nv_rs_dock_pumps[i];

        if (pump->pci == pci)
            return pump;
        if (!pump->pci && !idle)
            idle = pump;
    }
    return idle;
}

static void nv_rs_dock_pump_attach(struct nv_rs_dock_pump *pump, struct nv_rs_pci *pci, u32 gpu_id)
{
    if (!pump->initialized) {
        INIT_DELAYED_WORK(&pump->work, nv_rs_dock_pump_work_fn);
        pump->initialized = true;
    }
    pump->pci = pci;
    pump->gpu_id = gpu_id;
}

static void nv_rs_dock_pump_cancel(struct nv_rs_dock_pump *pump)
{
    pump->generation++;
    cancel_delayed_work(&pump->work);
}

static void nv_rs_dock_pump_retire(struct nv_rs_dock_pump *pump)
{
    pump->pci = NULL;
    nv_rs_dock_pump_cancel(pump);
}

/* The pump owns a complete queue and rearms a doorbell at its original
 * address. A split would rebase fault indices and leave part of the map
 * armed at the wrong address. Ordinary untracked shadows can still move. */
static int nv_rs_dock_shadow_move(struct vm_area_struct *vma)
{
    struct nv_rs_dock_shadow *s = vma->vm_private_data;

    return s && s->pci ? -EINVAL : 0;
}

static int nv_rs_dock_shadow_split(struct vm_area_struct *vma, unsigned long addr)
{
    return nv_rs_dock_shadow_move(vma);
}

/* Fault-driven USERD and dynamic BAR1 mappings have no coherent USB
 * implementation. Reject them instead of aliasing unrelated device pages. */
static vm_fault_t nv_rs_rmapi_io_fault(struct vm_fault *vmf, const char *what, u64 phys)
{
    if (!(phys >> PAGE_SHIFT) || nv_rs_rmapi_dock_refuse(what, phys, PAGE_SIZE))
        return VM_FAULT_SIGBUS;
    return vmf_insert_pfn_prot(vmf->vma, vmf->address, phys >> PAGE_SHIFT, vmf->vma->vm_page_prot);
}

/* USB UVM mappings use 4 KiB pages. The backing allocation is indivisible,
 * even when UVM trims a prefix or punches a hole. Reserve the bitmap at
 * map time: unmap has already changed the page table and cannot allocate. */
#define DOCK_NO_BAR1 (~0ULL)
#define DOCK_PAGE_SHIFT 12
extern int nv_rs_usb_lookup(const struct nv_rs_dock_client *, u64, u64, struct nv_rs_dock_mirror *);
extern bool nv_rs_usb_pin_eligible(const struct nv_rs_dock_mirror *, bool, bool, bool, u64);
extern bool nv_rs_usb_index_pin(struct nv_rs_dock_client *, u64, u32, u64, u32);
struct nv_rs_dock_queue;
extern void nv_rs_usb_launch_pins(struct nv_rs_dock_client *, u64, u32, struct nv_rs_dock_queue *, struct nv_rs_pci *);

int nv_rs_usb_mirror_add(struct nv_rs_pci *pci, u64 space, u32 gpu_id, u64 va, u64 len, u64 token, u64 start_page, u64 phys, u64 wc_off);
int nv_rs_usb_mirror_add(struct nv_rs_pci *pci, u64 space, u32 gpu_id, u64 va, u64 len, u64 token, u64 start_page, u64 phys, u64 wc_off)
{
    const struct nv_rs_dock_mirror request = { .space = space, .va = va, .len = len, .token = token,
        .start_page = start_page, .phys = phys, .wc_off = wc_off, .gpu_id = gpu_id };
    struct nv_rs_dock_client *owner;
    int rc;

    mutex_lock(&nv_rs_dock_mirror_lock);
    rc = nv_rs_dock_client_get(pci, current->mm, gpu_id, &request, &owner);
    mutex_unlock(&nv_rs_dock_mirror_lock);
    if (rc || usb_dock_trace)
        pr_info("nvidia_rs: usb dock: mirror (GPU VA, bytes, video memory, host token, page, rc) %#llx %#llx %#llx %#llx %llu %d\n",
            va, len, phys, token, start_page, rc);
    return rc;
}

/* Only a disjoint range can be treated as device-only. Reject a partial
 * mirror before publishing any segment, including a range starting below it.
 * Validate the range before the half-open interval comparisons. */
int nv_rs_dock_mirror_lookup(struct nv_rs_dock_client *owner, u64 va, u64 len, struct nv_rs_dock_mirror *out)
{
    int rc;

    mutex_lock(&nv_rs_dock_mirror_lock);
    rc = nv_rs_usb_lookup(owner, va, len, out);
    mutex_unlock(&nv_rs_dock_mirror_lock);
    return rc;
}

bool nv_rs_dock_mirror_find(struct nv_rs_dock_client *owner, u64 va, u64 len, struct nv_rs_dock_mirror *out)
{
    return !nv_rs_dock_mirror_lookup(owner, va, len, out);
}
