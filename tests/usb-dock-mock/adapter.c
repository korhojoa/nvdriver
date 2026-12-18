/* Linux and transport fault injection for the production USB adapters. */
#include <assert.h>
#include <stddef.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#include "pci_adapter.h"
#define U64_MAX UINT64_MAX
#define U32_MAX UINT32_MAX
#define time_after_eq(a,b) ((a)>=(b))
#define time_after(a,b) ((a)>(b))
#define time_before(a,b) ((a)<(b))
#define msecs_to_jiffies(x) (x)
#define HZ 1000
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define min(x,y) ((x)<(y)?(x):(y))
#define max(x,y) ((x)>(y)?(x):(y))
#define min_t(t,x,y) min((t)(x),(t)(y))
#define max_t(t,x,y) max((t)(x),(t)(y))
#define pr_info(...) ((void)0)
#define pr_err(...) ((void)0)
#define pr_info_ratelimited(...) ((void)0)
#define ktime_get_ns() 0
#define kvfree free
#define kvzalloc(n,gfp) calloc(1,n)
#define kfree free
#define krealloc_array(p,n,s,g) realloc(p,(n)*(s))
static bool fail_segment;
#define kvmalloc(n,flags) (fail_segment ? NULL : calloc(1,n))
#define kcalloc(a,b,c) calloc(a,b)
#define nv_rs_dock_fault_regs(...) ((void)0)
#define WRITE_ONCE(v,x) ((v)=(x))
struct work_struct { int dummy; };
struct delayed_work { struct work_struct work; int scheduled, cancelled, initialized; };
#define to_delayed_work(w) ((struct delayed_work *)(w))
#define container_of(p,type,member) ((type *)(p))
#define schedule_delayed_work(w,d) ((w)->scheduled++)
static u32 posted_gpu,posts;
#define nv_rs_rmapi_fast_post_nonstall(id,mask) (posted_gpu=(id),posts++)
#define INIT_DELAYED_WORK(w,fn) ((w)->initialized++)
#define cancel_delayed_work(w) ((w)->cancelled++)
struct nv_rs_rmapi_file { int dock_error, wait, events; };
struct file { void *private_data; int f_flags; };
typedef int poll_table;
typedef unsigned int __poll_t;
#define poll_wait(...) ((void)0)
#define smp_mb() ((void)0)
#define test_bit(bit,val) (*(val)&1)
#define test_and_clear_bit(bit,val) ((*(val))--)
#define EPOLLPRI 2
#define EPOLLIN 1
#define O_NONBLOCK 04000
#define EPOLLERR 8
#define wake_up_interruptible_poll(w,e) (*(w)+=(e))

#define nv_rs_dock_write(...) ((void)0)
#define READ_ONCE(v) (v)
#define usb_dock_sync_pins 0
struct mm_struct { int pins; };
struct page { int pins; };
static struct { struct mm_struct *mm; } task, *current=&task;
#define mmgrab(mm) ((mm)->pins++)
#define mmdrop(mm) ((mm)->pins--)
static pthread_mutex_t nv_rs_dock_probe_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t nv_rs_dock_mirror_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t nv_rs_dock_routes_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t nv_rs_rmapi_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t nv_rs_rmapi_alloc_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_barrier_t drain;
static _Thread_local pthread_mutex_t *expected_busy;
static void mutex_lock(pthread_mutex_t *lock) {
    if (lock==expected_busy) {
        assert(pthread_mutex_trylock(lock)==EBUSY);
        pthread_barrier_wait(&drain);
    }
    assert(!pthread_mutex_lock(lock));
}
#define mutex_unlock(lock) assert(!pthread_mutex_unlock(lock))
#define VM_FAULT_SIGBUS 2
#define PAGE_SHIFT 12
#define nv_rs_rmapi_dock_refuse(what,phys,n) ((phys)==0x2000)
#define vmf_insert_pfn_prot(...) 0
typedef int vm_fault_t;
struct vm_fault { int unused; };
struct nv_rs_pci {
    bool primary, usb, usb_wc, removed;
    u64 usb_wc_off, bar1_wc_length;
    pthread_mutex_t access;
};
#define nv_rs_pci_is_removed(p) ((p)->removed)

static unsigned long jiffies = 100;
static int usb_dock_trace;
static bool usb_dock_multi_client, configured_uid=true;
#define nv_rs_dock_probe_enabled() configured_uid
static bool fail_bitmap;
#define kvcalloc(n,s,gfp) (fail_bitmap ? NULL : calloc(n,s))

#include "usb_dock_window.inc"
static struct nv_rs_dock_stage stage, other;
extern void fixture_reset(struct nv_rs_dock_binding *);
struct nv_rs_dock_stage *nv_rs_pci_usb_stage(struct nv_rs_pci *p) { return p && !p->primary ? &other : &stage; }
#include "usb_dock_state.h"
enum failure { OK, COPY, HELD, DATA, SEM, READ, GET, ACQUIRE, TRUNCATED, UNKNOWN, PARTIAL, RING, WRAPPED, PUT, BELL };
static enum failure fail;
static u32 put, gpu, pub, writes, bells, gets, copies, data, reads;
struct nv_rs_dock_shadow {
    struct nv_rs_rmapi_file *context;
    struct nv_rs_dock_mapping mapping;
    struct nv_rs_dock_queue *state;
    struct nv_rs_dock_pump *pump;
    struct nv_rs_dock_client *owner;
    u32 count;
    struct nv_rs_pci *pci;
    u64 bar_offset;
    bool doorbell, rung;
    unsigned long bell_start;
    struct mm_struct *mm;
    struct nv_rs_dock_shadow *next;
    struct page backing[2];
};
struct vm_area_struct {
    void *vm_private_data;
    const void *vm_ops;
    unsigned long vm_start, vm_end;
};
extern struct nv_rs_dock_client *fixture_space(struct nv_rs_dock_client *, u64);
#define nv_rs_dock_space(space) fixture_space(nv_rs_dock_clients,space)
static struct nv_rs_dock_shadow *maps;
extern int fixture_add(struct nv_rs_dock_shadow *, const struct nv_rs_dock_channel *, u32);
extern void fixture_free(struct nv_rs_dock_shadow *, u32);
extern int fixture_token(struct nv_rs_dock_shadow *, u32, u32);
extern int fixture_window(struct nv_rs_dock_shadow *);
extern bool fixture_pending(const struct nv_rs_dock_wb *, const struct nv_rs_dock_sem *, u8);
#define fixture_admit(q,c) fixture_add(q,c,DOCK_SYNC_MAX)
#define fixture_busy(q,i) fixture_pending((q)->wb,(q)->sem,i)
static struct vm_area_struct areas[17];
static int nv_rs_dock_bell_vm_ops, deferred, zapped;
#define list_first_entry_or_null(h,t,l) maps
#define list_is_last(p,h) (!prev->next)
#define list_next_entry(p,l) ((p)->next)
#define list_for_each_entry(s,h,l) for ((s)=maps; (s); (s)=(s)->next)
#define xchg(p,x) (*(p)=(x))
#define mod_delayed_work(q,w,d) ((w)->scheduled++,++deferred)
extern struct page *fixture_bell_page(unsigned long, struct page *);
#define nv_rs_dock_first_page(s) fixture_bell_page((s)->bell_start, (s)->backing)
#define get_page mmgrab
#define put_page mmdrop
#define mmget_not_zero(mm) ((mm)->pins>0)
#define mmap_read_lock(mm) ((void)0)
#define mmap_read_unlock(mm) ((void)0)
#define mmput(mm) ((void)0)
#define vma_lookup(mm,start) (&areas[start])
#define zap_vma_ptes(...) (++zapped)
#include "usb_dock_mapping.inc"
enum { TEST_ENTRIES = 32, TEST_RING = 0x1800, TEST_USERD = 0x400, TEST_TOKEN = 0x20017 };
int nv_rs_uvm_dock_offset(u32 client, u32 memory, u64 va, u64 bytes, u64 *offset) {
    if (client!=0xc1d00019 || memory!=0x5c000014 || va!=0x200200000ull || bytes!=8192)
        return -ENOENT;
    *offset=0;
    return 0;
}
static u32 probe(u32 off) {
    if (off == TEST_USERD + 0x8c) return put;
    assert(off >= TEST_RING && off < TEST_RING + 8 * TEST_ENTRIES);
    if (off % 8) return (fail==PARTIAL ? 2049 : 1) << 10;
    if (fail==PARTIAL) return 0x1000;
    return ++reads == 1 ? 0x1000 : 0x2000;
}
#define nv_rs_dock_probe_read(q,o) probe(o)
static u32 sync_calls;
static int nv_rs_dock_sync(struct nv_rs_dock_client *owner,struct nv_rs_pci *pci,u64 va,u64 n,
                           bool write,u32 *buf,const struct nv_rs_dock_mirror *m) {
    assert(m && va>=m->va && va+n<=m->va+m->len);
    sync_calls++;
    memset(buf,0,n);
    *buf=fail==TRUNCATED ? 0x20010000 : fail==UNKNOWN ? 0x40000000 : 0;
    return fail==COPY ? -EIO : 0;
}
static u8 bar_data[64];
static int bar_calls;
extern u8 device[16384];
/* BAR offsets map GPU memory as on the card. Writes are also recorded. */
int nv_rs_dock_bar_xfer(struct nv_rs_pci *pci, u64 rel, void *buf, u64 n, bool write, u32 pieces) {
    bar_calls++;
    if (fail==HELD) return -EIO;
    assert(rel+n<=sizeof(device));
    if (!write) {
        memcpy(buf,device+rel,n);
        return 0;
    }
    assert(rel+n<=sizeof(bar_data));
    memcpy(bar_data+rel,buf,n);
    memcpy(device+rel,buf,n);
    return 0;
}
static int publish_ring(u64 off,const void *buf,u64 bytes) {
    assert(bytes==8 && *(const u32 *)buf==(fail==WRAPPED && writes ? 0x2000 : 0x1000));
    if (fail==WRAPPED)
        assert(off==TEST_RING + (writes ? 0 : (TEST_ENTRIES-1)*8));
    writes++;
    return fail==RING || (fail==WRAPPED && writes==2) ? -EIO : 0;
}
bool nv_rs_usb_generic(void) { return false; }
bool nv_rs_usb_list_sample(void) { return false; }
bool nv_rs_usb_postlude(void) { return false; }
#define nv_rs_pci_usb_queue(...) (-EIO)
#define nv_rs_pci_usb_vram_write(p,o,b,n) publish_ring(o,b,n)
#define nv_rs_pci_usb_bar_rw32(...) (pub++,fail==PUT ? -EIO : 0)
#define nv_rs_pci_write32_unless_suspend_revoked(p,o,t) (assert((t)==TEST_TOKEN),bells++,fail==BELL ? -EIO : 0)
#define nv_rs_dock_read_get(p,o,g) (gets++, *(g)=put, fail==GET ? -EIO : 0)
static u32 peer_gpu[2], peer_host[2];
static unsigned peer_index(struct nv_rs_dock_client *owner,u64 va,u32 n) {
    struct nv_rs_dock_mirror m;
    assert(nv_rs_dock_mirror_find(owner,va,n,&m));
    assert(m.token==31 || m.token==32);
    assert(m.phys==(m.token-30)*0x10000);
    return m.token-31;
}
int nv_rs_dock_peek(struct nv_rs_dock_client *owner,struct nv_rs_pci *pci,u64 va,u32 n,void *buf,bool device_side) {
    if (fail==READ) return -EIO;
    u32 value=!device_side && fail==ACQUIRE ? gpu+1 : gpu;
    if (usb_dock_multi_client) {
        unsigned i=peer_index(owner,va,n);
        value=device_side ? peer_gpu[i] : peer_host[i];
    }
    memset(buf,0,n);
    memcpy(buf,&value,min(n,4u));
    return 0;
}
int nv_rs_dock_poke(struct nv_rs_dock_client *owner,struct nv_rs_pci *pci,u64 va,u32 n,const void *buf,bool device_side) {
    if (fail==SEM || fail==ACQUIRE) return -EIO;
    if (usb_dock_multi_client) {
        unsigned i=peer_index(owner,va,n);
        assert(!device_side && n==4);
        memcpy(&peer_host[i],buf,n);
    }
    copies++;
    return 0;
}
#define nv_rs_dock_sync_range(...) (fail==DATA ? -EIO : (data++,0))
#define usb_dock_sram_copy 1
#define vmalloc malloc
#define mutex_trylock(lock) (!pthread_mutex_trylock(lock))
#define lockdep_assert_held(lock) ((void)0)
#define PAGE_SIZE (1UL << PAGE_SHIFT)
#define PAGE_MASK (~(PAGE_SIZE-1))
static int mapped_pages, lookups;
#define kmap_local_page(page) (++mapped_pages,(page))
#define kunmap_local(addr) ((void)(addr))
struct nv_rs_rmapi_alloc {
    bool user_pinned,writable;
    u64 pinned_va,count,coherent_bytes;
    void *kernel,*coherent_cpu;
    u8 **pages;
    bool external_dma;
};
static struct nv_rs_rmapi_alloc alloc, simulated = { .count=65537, .writable=true };
extern struct nv_rs_rmapi_alloc *nv_rs_usb_fixture_alloc(u64, struct nv_rs_rmapi_alloc *, struct nv_rs_rmapi_alloc *);
static struct nv_rs_rmapi_alloc *nv_rs_rmapi_alloc_find(u64 token) {
    lookups++;
    return nv_rs_usb_fixture_alloc(token,&alloc,&simulated);
}
static u8 host[4096];
u8 device[16384];
#define SZ_1M (1U << 20)
#define VM_MAP 1
#define offset_in_page(n) ((n) & (PAGE_SIZE-1))
typedef int pgprot_t;
static int held_views;
static bool map_error;
static unsigned int half_slots = 10, expected_pages = 257;
unsigned int nv_rs_usb_half_slots(void) { return half_slots; }
static bool nv_rs_usb_direct_upload(void) { return true; }
static pgprot_t nv_rs_rmapi_kernel_prot(const struct nv_rs_rmapi_alloc *a) { return 0; }
static struct nv_rs_rmapi_alloc *nv_rs_alloc_reg_retain(u64 token) {
    struct nv_rs_rmapi_alloc *a = nv_rs_rmapi_alloc_find(token);
    if (a) held_views++;
    return a;
}
static void nv_rs_rmapi_alloc_put(struct nv_rs_rmapi_alloc *a) {
    assert(a && held_views==1);
    held_views--;
}
static void *vmap(u8 **pages, unsigned count, int flags, pgprot_t prot) {
    assert(held_views==1 && count==expected_pages && flags==VM_MAP);
    return map_error ? NULL : pages[0];
}
static void vunmap(void *p) { assert(p && held_views==1); }
#include "usb_dock_memory.inc"
#include "usb_dock_submit.inc"
#include <linux/types.h>
#include <linux/pci_regs.h>
#define spin_lock_irqsave(l,f) ((f)=0)
#define spin_unlock_irqrestore(l,f) ((void)(f))
#define schedule_work(w) ((void)0)
static int cancelled;
#define cancel_work_sync(w) (++cancelled)
#define dev_err(...) ((void)0)
#define PCIBIOS_SUCCESSFUL 0
#define PCIBIOS_SET_FAILED 0x88
#define PCIBIOS_DEVICE_NOT_FOUND 0x86
#define le16_to_cpu(v) (v)
#include "usb_dock_adapter.h"
#include "usb_dock_config.h"
#include "usb_dock_transport.h"
static int sent, fault;
#define dock_cfg_wr(...) (++sent==fault ? -EIO : 0)
static int nv_rs_usb_dock_pci_ops;
struct pci_bus { void *sysdata; int *ops; };
struct pci_dev { struct pci_bus *bus; };
#define ALIGN(n,a) (((n)+(a)-1)&~((size_t)(a)-1))
#define dev_warn_ratelimited(...) ((void)0)
static int arms;
static int dock_sram_arm(struct nv_rs_usb_dock *d, u16 value, u16 index)
{ return ++arms,0; }
struct nv_rs_usb_dock {
    pthread_mutex_t io, sram_rd;
    int gone;
    struct nv_rs_usb_config config;
    struct nv_rs_usb_port port;
    struct nv_rs_usb_plan armed_read;
};
static bool usb_dock_async_download;
static int dock_receive(struct nv_rs_usb_dock *d, u32 split, u32 wire)
{ assert(0); return -EIO; }
#include "usb_dock_bus.inc"
static void rearm_test(void) {
    struct mm_struct mm={0};
    struct nv_rs_pci pci={0}, second={0};
    struct nv_rs_dock_pump *pump=nv_rs_dock_pump_slot(&pci);
    assert(pump);
    nv_rs_dock_pump_attach(pump,&pci,73);
    struct nv_rs_dock_pump *peer=nv_rs_dock_pump_slot(&second);
    assert(peer && peer!=pump && nv_rs_dock_pump_slot(&pci)==pump);
    nv_rs_dock_pump_attach(peer,&second,82);
    struct nv_rs_dock_shadow bells[ARRAY_SIZE(areas)]={0};
    for (unsigned i=0;i<ARRAY_SIZE(areas);i++) {
        bells[i].doorbell=bells[i].rung=true;
        bells[i].mm=&mm;
        bells[i].pump=pump;
        bells[i].bell_start=i;
        bells[i].next=maps;
        maps=&bells[i];
        areas[i].vm_ops=&nv_rs_dock_bell_vm_ops;
        areas[i].vm_private_data=maps;
    }
    assert(!nv_rs_dock_shadow_move(&areas[0]));
    bells[0].pci=&pci;
    assert(nv_rs_dock_shadow_move(&areas[0])==-EINVAL);
    assert(nv_rs_dock_shadow_split(&areas[0],1)==-EINVAL);
    nv_rs_dock_bell_rearm(pump);
    assert(zapped==8 && deferred==1 && bells[8].rung && !mm.pins);
    nv_rs_dock_bell_rearm(pump);
    assert(zapped==15 && deferred==2 && bells[0].rung && !mm.pins);
    nv_rs_dock_bell_rearm(pump);
    assert(zapped==16 && deferred==2 && !bells[0].rung && !mm.pins);
    bells[0].pump=peer;
    bells[0].rung=true;
    u64 generation=nv_rs_dock_bell_rearm(pump);
    assert(bells[0].rung && zapped==16);
    nv_rs_dock_bell_rearm(peer);
    assert(!bells[0].rung && zapped==17);
    maps=NULL;
    nv_rs_dock_pump_retire(pump);
    assert(generation!=pump->generation && pump->work.cancelled==1);
    assert(!peer->work.cancelled && peer->gpu_id==82);
    assert(nv_rs_dock_pump_slot(&second)==peer);
    nv_rs_dock_pump_attach(pump,&pci,91);
    assert(pump->work.initialized==1 && pump->gpu_id==91);
    nv_rs_dock_pump_retire(pump);
    nv_rs_dock_pump_retire(peer);
    puts("PASS per-device work, doorbell routing, retirement and generation change");
    puts("PASS tracked split and move refusal, deferred doorbells and address reuse");
}
static void *disconnect_during_read(void *arg) {
    struct nv_rs_usb_dock *d=arg;
    expected_busy=&d->sram_rd;
    dock_quiesce(d);
    return NULL;
}
static void check_quiesce(struct nv_rs_usb_dock *d, int go) {
    struct pci_bus bus={.sysdata=d,.ops=&nv_rs_usb_dock_pci_ops};
    struct pci_dev dev={.bus=&bus};
    u8 byte=42;
    int before=cancelled;
    assert(!pthread_mutex_init(&d->io,NULL));
    assert(!pthread_mutex_init(&d->sram_rd,NULL));
    if (go<0) {
        dock_quiesce(d);
    } else {
        pthread_t thread;
        assert(!nv_rs_usb_dock_sram_read_begin(&dev,0,1));
        assert(!dock_pci_write(&bus,0,0x80,4,42) && d->config.npending==1);
        assert(!pthread_barrier_init(&drain,NULL,2));
        assert(!pthread_create(&thread,NULL,disconnect_during_read,d));
        pthread_barrier_wait(&drain);
        assert(d->gone && !d->config.npending && cancelled==before);
        assert(nv_rs_usb_dock_sram_read_finish(&dev,0,&byte,1,go)==-ENODEV);
        assert(!pthread_join(thread,NULL));
        assert(!pthread_barrier_destroy(&drain));
        assert(byte==42);
    }
    assert(cancelled==before+1);
    assert(nv_rs_usb_dock_sram_read_begin(&dev,0,1)==-ENODEV);
    assert(!pthread_mutex_destroy(&d->io));
    assert(!pthread_mutex_destroy(&d->sram_rd));
}
static unsigned vector_reads, vector_writes;
static int vector_timeout(struct nv_rs_usb_dock *d, bool read, u32 n, u32 wait, int *actual)
{
    assert(read && n==73728 && ++vector_reads<=2);
    assert(wait==(vector_reads==1 ? 100 : 5000));
    *actual=0;
    return -ETIMEDOUT;
}
static int vector_write(struct nv_rs_usb_dock *d, u8 fmt, u8 mask, u64 addr, u32 data, u16 mode)
{
    assert(!d->config.cfg_error);
    vector_writes++;
    return 0;
}
static void vector_stop_test(void)
{
    struct nv_rs_usb_dock d={.port={.device=&d,.out=vector_write,.bulk=vector_timeout}};
    struct nv_rs_usb_vector v={.armed=true,.enabled=true};
    struct pci_bus bus={.sysdata=&d,.ops=&nv_rs_usb_dock_pci_ops};
    struct pci_dev dev={.bus=&bus};
    static u8 dst[73728];
    int initial=arms;
    assert(!pthread_mutex_init(&d.io,NULL));
    assert(!pthread_mutex_init(&d.sram_rd,NULL));
    mutex_lock(&d.sram_rd);
    mutex_lock(&d.io);
    assert(nv_rs_usb_vector_read(&v,&d.port,0x10000000,0,dst,0,dock_flush_locked,dock_sram_arm,dock_stop_io)==-EINVAL);
    assert(!d.config.cfg_error && arms==initial);
    assert(nv_rs_usb_vector_read(&v,&d.port,0x10000000,0,dst,sizeof(dst),dock_flush_locked,dock_sram_arm,dock_stop_io)==-ETIMEDOUT);
    assert(v.retries==1 && vector_reads==2 && vector_writes==8);
    assert(d.config.cfg_error==-ETIMEDOUT);
    /* All pipe callbacks pass this gate before any submission. */
    assert(dock_flush_locked(&d)==-ETIMEDOUT);
    assert(nv_rs_usb_vector_read(&v,&d.port,0x10000000,0,dst,sizeof(dst),dock_flush_locked,dock_sram_arm,dock_stop_io)==-ETIMEDOUT);
    assert(nv_rs_usb_sram_start(&d.port,&d,NULL,0,dst,512,dock_flush_locked,dock_sram_arm)==-ETIMEDOUT);
    assert(nv_rs_usb_vector_route(&v,&d.port,0x10000000,0,false,dock_flush_locked(&d))==-ETIMEDOUT);
    mutex_unlock(&d.io);
    mutex_unlock(&d.sram_rd);
    assert(nv_rs_usb_dock_sram_read_begin(&dev,0x14000,344064)==-ETIMEDOUT);
    assert(!d.armed_read.read && arms==initial+1 && vector_reads==2 && vector_writes==8);
    assert(dock_pci_write(&bus,0,0x80,4,42)==PCIBIOS_SET_FAILED);
    dock_quiesce(&d);
    assert(d.gone && d.config.cfg_error==-ETIMEDOUT);
    assert(!pthread_mutex_destroy(&d.io));
    assert(!pthread_mutex_destroy(&d.sram_rd));
    puts("PASS terminal vector timeout blocks competing arms after one empty retry and cleanup");
}
static void config_test(void) {
    struct nv_rs_usb_dock d={.config={.pm_cap=0x40,.msi_cap=0x60}};
    struct pci_bus bus={.sysdata=&d};
    u32 value;
    for (int i=0;i<DOCK_PENDING;i++)
        assert(!dock_pci_write(&bus,0,0x80,4,i));
    assert(dock_pci_write(&bus,0,0x80,4,0xff)==PCIBIOS_SET_FAILED);
    assert(!dock_pci_read(&bus,0,0x80,4,&value) && value==DOCK_PENDING-1);
    assert(!dock_pci_write(&bus,0,d.config.pm_cap,1,1));
    assert(!dock_pci_write(&bus,0,d.config.msi_cap,1,1));
    assert(!dock_flush_locked(&d) && sent==DOCK_PENDING && !d.config.npending);
    assert(!dock_pci_write(&bus,0,PCI_COMMAND,2,0xffff));
    assert(d.config.pending[0].val==(PCI_COMMAND_MEMORY|PCI_COMMAND_MASTER));
    assert(!dock_pci_write(&bus,0,0x80,4,1));
    fault=sent+1;
    assert(dock_flush_locked(&d)==-EIO && sent==fault);
    assert(dock_flush_locked(&d)==-EIO && sent==fault);
    assert(dock_pci_read(&bus,0,0x80,4,&value)==PCIBIOS_DEVICE_NOT_FOUND && value==~0U);
    assert(dock_pci_write(&bus,0,0x80,4,2)==PCIBIOS_SET_FAILED);
    check_quiesce(&d,-1);
    assert(d.config.cfg_error==-EIO && d.gone && cancelled==1);
    d=(struct nv_rs_usb_dock){0};
    assert(!dock_pci_write(&bus,0,0x80,4,42) && d.config.npending==1);
    check_quiesce(&d,-1);
    assert(d.gone && !d.config.npending && cancelled==2);
    assert(dock_pci_read(&bus,0,0x80,4,&value)==PCIBIOS_DEVICE_NOT_FOUND);
    assert(dock_pci_write(&bus,0,0x80,4,43)==PCIBIOS_SET_FAILED);
    assert(dock_flush_locked(&d)==-ENODEV && sent==fault);
    for (int go=0;go<=1;go++) {
        d=(struct nv_rs_usb_dock){0};
        check_quiesce(&d,go);
        assert(arms==go+1 && sent==fault);
    }
    puts("PASS disconnect drains armed SRAM read on completion and cancellation without stale I/O");
    puts("PASS disconnect with queued config work, refusal after teardown");
    puts("PASS config overflow, virtual-only writes, command mask and failed flush");
}
extern int nv_rs_usb_fixture_copy(struct nv_rs_dock_feedback *, struct nv_rs_dock_completion *, u32, bool);
static int nv_rs_dock_wb_copy(struct nv_rs_dock_queue *q,struct nv_rs_pci *pci,int i,bool drop) {
    struct nv_rs_dock_feedback io=nv_rs_dock_feedback(q,pci);
    struct nv_rs_dock_completion pass=nv_rs_dock_completion(q);
    return nv_rs_usb_fixture_copy(&io,&pass,i,drop);
}
static struct nv_rs_dock_queue fixture, *state=&fixture;
static void reset_fixture(void) {
    fixture_reset(&stage.binding);
    for (int i=0;i<DOCK_WRITEBACKS;i++)
        free(state->wb[i].snapshot);
    memset(state->wb,0,sizeof(state->wb));
    memset(state->sem,0,sizeof(state->sem));
    memset(state->quiet,0,sizeof(state->quiet));
    state->wb_seq=state->quiet_next=0;
}
static void admission_test(void) {
    struct mm_struct a={0}, b={0};
    struct nv_rs_dock_client *one=NULL, *two=NULL;
    struct nv_rs_dock_mirror m;
    u64 phys, bytes;
    u32 gpu_id;
    assert(!nv_rs_dock_client_get(NULL, &a,1,NULL,&one));
    current->mm=&b;
    assert(nv_rs_usb_mirror_add(NULL, 1,1,4096,4096,1,0,0,0)==-EBUSY);
    current->mm=&a;
    for (int i=1;i<=DOCK_MIRRORS;i++)
        assert(!nv_rs_usb_mirror_add(NULL, 1,1,i*4096,4096,1,0,0,0));
    assert(nv_rs_usb_mirror_add(NULL, 1,1,0,4096,1,0,0,0)==-ENOSPC);
    assert(one->refs==DOCK_MIRRORS+1);
    nv_rs_dock_client_put(one);
    assert(a.pins==1 && !b.pins);
    assert(nv_rs_usb_mirror_add(NULL, 3,1,4096,4096,1,0,0,0)==-EBUSY);
    current->mm=&b;
    assert(nv_rs_usb_mirror_add(NULL, 1,2,4096,4096,2,0,0,0)==-EBUSY);
    assert(!nv_rs_usb_mirror_add(NULL, 2,2,4096,4096,2,0,0x8000,0));
    assert(!nv_rs_dock_client_get(NULL, &b,2,NULL,&two));
    assert(nv_rs_dock_client_get(NULL, &a,2,NULL,&two)==-EBUSY);
    assert(nv_rs_dock_mirror_find(one,4096,1,&m) && m.token==1 && m.gpu_id==1);
    assert(nv_rs_dock_mirror_find(two,4096,1,&m) && m.token==2 && m.gpu_id==2);
    nv_rs_dock_table_pointer(one,0x71400000,16,4096);
    assert(one->uploads && !two->uploads);
    while (nv_rs_usb_mirror_take(1,0,U64_MAX,&phys,&bytes,&gpu_id)) assert(gpu_id==1);
    assert(!a.pins && b.pins==1 && !nv_rs_dock_space(1));
    assert(nv_rs_dock_mirror_find(two,4096,1,&m) && m.phys==0x8000);
    nv_rs_dock_client_put(two);
    assert(nv_rs_usb_mirror_take(2,4096,4096,&phys,&bytes,&gpu_id));
    assert(!b.pins && !nv_rs_dock_clients);
    assert(nv_rs_rmapi_io_fault(NULL,"test",0x2000)==VM_FAULT_SIGBUS);
    assert(!nv_rs_rmapi_io_fault(NULL,"test",0x3000));
    puts("PASS isolated GPU mirrors at equal addresses, upload ownership, capacity and teardown");
}
extern int nv_rs_usb_staged(struct nv_rs_dock_client *, struct nv_rs_pci *, u64, u64, bool, u8 *, u64);
extern int nv_rs_usb_method(struct nv_rs_dock_dec *dec, struct nv_rs_dock_port *port,
                            u32 sub, u32 method, u32 value, bool sync_pins);

extern int nv_rs_usb_sem_find(struct nv_rs_dock_sem *, u32, u64, bool);
static void nv_rs_dock_reject(struct nv_rs_dock_stage *stage, int rc)
{
    if (!stage->binding.batch_error) {
        stage->binding.batch_error = rc;
        stage->binding.client_rejected = true;
    }
}

static void nv_rs_dock_method(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, struct nv_rs_dock_dec *d, u32 sub, u32 m, u32 v)
{
    struct nv_rs_dock_port port = { state, pci, state->owner, &state->cur_want, &state->cur_want_len, &state->cur_op, &nv_rs_pci_usb_stage(pci)->binding.batch_error, NULL };
    int rc = nv_rs_usb_method(d, &port, sub, m, v, READ_ONCE(usb_dock_sync_pins));

    if (rc) {
        nv_rs_dock_reject(nv_rs_pci_usb_stage(pci), rc);
        pr_info_ratelimited("nvidia_rs: usb dock: method %#x value %#x rejected (%d)\n", m, v, rc);
    }
}

static void decoder_test(void) {
    struct nv_rs_dock_dec dec={0};
    dec.cls[0]=0xc0;
    fail=READ;
    nv_rs_dock_method(state, NULL,&dec,0,0x2b4,16);
    assert(stage.binding.batch_error==-EIO);
    fail=OK;
    reset_fixture();
    puts("PASS failed descriptor read");
}
static void range_test(void) {
    u64 base=0x10000000, size=DOCK_RANGE_MAX+4096, phys, bytes;
    u32 gpu_id;
    assert(!nv_rs_usb_mirror_add(NULL, 1,1,base,size,33,0,0,0));
    assert(nv_rs_usb_mirror_add(NULL, 1,1,base-4,8,3,0,0,0)==-EEXIST);
    assert(nv_rs_usb_mirror_add(NULL, 1,1,base+size-4,8,3,0,0,0)==-EEXIST);
    assert(nv_rs_usb_mirror_add(NULL, 1,1,base+4,4,3,0,0,0)==-EEXIST);
    assert(nv_rs_dock_mirror_lookup(state->owner,base-4,4,NULL)==-ENOENT);
    assert(nv_rs_dock_mirror_lookup(state->owner,base-4,8,NULL)==-ERANGE);
    assert(nv_rs_dock_mirror_lookup(state->owner,base+size-4,8,NULL)==-ERANGE);
    nv_rs_dock_range(state, NULL,base-4,size+4,DOCK_WRITE,"partial",NULL);
    assert(stage.binding.batch_error==-ERANGE && stage.binding.client_rejected && !state->wb[0].used);
    reset_fixture();
    nv_rs_dock_range(state, NULL,U64_MAX-7,16,DOCK_READ,"overflow",NULL);
    assert(stage.binding.batch_error==-EINVAL && stage.binding.client_rejected);
    reset_fixture();
    nv_rs_dock_range(state, NULL,base,size,DOCK_WRITE,"split",NULL);
    assert(!stage.binding.batch_error && state->wb[0].va==base);
    assert(state->wb[0].bytes==DOCK_RANGE_MAX && state->wb[1].bytes==4096);
    assert(state->wb[1].va==base+DOCK_RANGE_MAX && !state->wb[2].used);
    reset_fixture();
    data=0;
    nv_rs_dock_range(state, NULL,base,size,DOCK_READ,"split",NULL);
    assert(!stage.binding.batch_error && data==2);
    assert(nv_rs_usb_mirror_take(1,base,size,&phys,&bytes,&gpu_id) && bytes==size);
    puts("PASS overlapping mirrors, partial and wrapping ranges, split 256 MiB plus one page");
}
static void partial_unmap_test(void) {
    struct nv_rs_dock_client *owner=state->owner;
    unsigned long refs=owner->refs;
    u64 base=0x10000000, size=68*4096, phys=0,bytes=0;
    u32 gpu_id;
    struct nv_rs_dock_mirror slice;
    fail_bitmap=true;
    assert(nv_rs_usb_mirror_add(NULL, 1,1,base,size,7,3,0x100000,0x200000)==-ENOMEM);
    assert(owner->refs==refs);
    fail_bitmap=false;
    assert(!nv_rs_usb_mirror_add(NULL, 1,1,base,size,7,3,0x100000,0x200000));
    u64 hole=base+63*4096;
    assert(!nv_rs_usb_mirror_take(1,hole,2*4096,&phys,&bytes,&gpu_id));
    assert(!nv_rs_usb_mirror_take(1,hole,2*4096,&phys,&bytes,&gpu_id));
    assert(!phys && !bytes && owner->refs==refs+1);
    assert(nv_rs_dock_mirror_lookup(owner,hole,8192,NULL)==-ENOENT);
    assert(nv_rs_dock_mirror_lookup(owner,hole-4,8,NULL)==-ERANGE);
    assert(nv_rs_dock_mirror_lookup(owner,hole+8192-4,8,NULL)==-ERANGE);
    assert(nv_rs_dock_mirror_find(owner,base,63*4096,&slice) && slice.len==63*4096);
    assert(nv_rs_dock_mirror_find(owner,hole+8192,3*4096,&slice));
    assert(slice.phys==0x100000+65*4096 && slice.wc_off==0x200000+65*4096 && slice.start_page==68);
    assert(!nv_rs_usb_mirror_add(NULL, 1,1,hole,8192,9,0,0x400000,DOCK_NO_BAR1));
    assert(!nv_rs_usb_mirror_take(1,hole,4096,&phys,&bytes,&gpu_id));
    assert(nv_rs_dock_mirror_find(owner,hole+4096,4096,&slice) && slice.token==9);
    assert(slice.wc_off==DOCK_NO_BAR1 && slice.phys==0x401000 && slice.start_page==1);
    assert(nv_rs_usb_mirror_take(1,hole+4096,4096,&phys,&bytes,&gpu_id));
    assert(phys==0x400000 && bytes==8192 && owner->refs==refs+1);
    assert(!nv_rs_usb_mirror_take(1,base+4096,size-8192,&phys,&bytes,&gpu_id));
    assert(nv_rs_dock_mirror_find(owner,base,4096,&slice) && slice.len==4096);
    assert(nv_rs_dock_mirror_find(owner,base+size-4096,4096,&slice));
    assert(!nv_rs_usb_mirror_take(1,base+size-4096,4096,&phys,&bytes,&gpu_id));
    assert(nv_rs_usb_mirror_take(1,base,4096,&phys,&bytes,&gpu_id));
    assert(phys==0x100000 && bytes==size && owner->refs==refs);
    assert(!nv_rs_usb_mirror_take(1,base,size,&phys,&bytes,&gpu_id));
    puts("PASS partial unmap, cross-word hole, remap, trimmed BAR and SRAM offsets, single final free");
}
static void held_test(void) {
    struct nv_rs_pci second={0};
    u32 a=1,b=2,c=3;
    fail=OK;
    assert(!nv_rs_dock_bar(NULL,4,&b,4,true,true));
    assert(!nv_rs_dock_bar(&second,12,&c,4,true,true));
    assert(!nv_rs_dock_bar(NULL,0,&a,4,true,true));
    assert(!bar_calls && stage.wc!=other.wc);
    assert(!nv_rs_dock_flush(NULL) && bar_calls==1);
    assert(!memcmp(bar_data,&a,4) && !memcmp(bar_data+4,&b,4));
    assert(!nv_rs_dock_flush(&second) && bar_calls==2 && !memcmp(bar_data+12,&c,4));
    assert(!nv_rs_dock_bar(NULL,0,&a,4,true,true));
    assert(!nv_rs_dock_bar(NULL,8,&c,4,true,true));
    fail=HELD;
    assert(nv_rs_dock_bar(NULL,0,&b,4,true,true)==-EIO);
    assert(nv_rs_dock_bar(NULL,16,&c,4,true,true)==-EIO);
    fail=OK;
    assert(!nv_rs_dock_bar(&second,16,&c,4,true,true));
    assert(!nv_rs_dock_flush(&second) && bar_calls==4 && !other.binding.batch_error);
    assert(nv_rs_dock_flush(NULL)==-EIO);
    reset_fixture();
    assert(!nv_rs_dock_flush(NULL) && bar_calls==4);
    puts("PASS distinct device buffers, sorted merge and stop after failed overlap flush");
    int before=bar_calls;
    assert(!nv_rs_dock_bar(NULL,0,&a,4,true,true));
    assert(!nv_rs_dock_bar(NULL,0,&b,4,true,true));
    assert(bar_calls==before+1 && !memcmp(bar_data,&a,4));
    assert(!nv_rs_dock_flush(NULL) && bar_calls==before+2 && !memcmp(bar_data,&b,4));
    puts("PASS overlapping writes flush the older data first");
}
static void transfer_test(void) {
    reset_fixture();
    u64 phys,bytes;
    u32 gpu_id;
    static u8 snapshot[16384];
    assert(!nv_rs_usb_mirror_add(NULL, 1,1,0x10000,sizeof(snapshot),2,0,0x20000,0x20000));
    snapshot[0]=42;
    snapshot[sizeof(snapshot)-1]=17;
    assert(!stage.buf);
    assert(!nv_rs_usb_staged(state->owner,NULL,0x10000,sizeof(snapshot),true,snapshot,0));
    assert(!stage.buf && !memcmp(device,snapshot,sizeof(snapshot)));
    assert(nv_rs_usb_mirror_take(1,0x10000,sizeof(snapshot),&phys,&bytes,&gpu_id));
    puts("PASS pushbuffer snapshot uses SRAM without allocating a readback buffer");
}
static void mapped_test(void) {
    static u8 backing[SZ_1M+2*PAGE_SIZE];
    u8 *view[258];
    for (unsigned i=0;i<258;i++) view[i]=backing+i*PAGE_SIZE;
    alloc=(struct nv_rs_rmapi_alloc){.count=258,.pages=view};
    struct nv_rs_dock_span r={.token=1,.page=1,.rel=3,.bytes=SZ_1M,.upload=true};
    void *base=NULL;
    view[257]=NULL;
    assert(!dock_map_upload(&r,&base) && !held_views && !r.snapshot);
    view[257]=backing+257*PAGE_SIZE;
    map_error=true;
    assert(!dock_map_upload(&r,&base) && !held_views && !r.snapshot);
    map_error=false;
    for (half_slots=6;half_slots<=10;half_slots++) {
        const u64 threshold=4*(half_slots*16384-512);
        r.bytes=threshold-1;
        assert(!dock_map_upload(&r,&base) && !held_views && !r.snapshot);
        const u64 lengths[]={threshold,655360,688128,950272,SZ_1M};
        for (unsigned i=0;i<sizeof(lengths)/sizeof(lengths[0]);i++) {
            r.bytes=lengths[i];
            expected_pages=(r.rel+r.bytes+PAGE_SIZE-1)/PAGE_SIZE;
            struct nv_rs_rmapi_alloc *held=dock_map_upload(&r,&base);
            assert(held==&alloc && r.snapshot==backing+PAGE_SIZE+3);
            vunmap(base);
            nv_rs_rmapi_alloc_put(held);
            assert(!dock_map_upload(&r,&base) && !held_views);
            r.snapshot=NULL;
        }
    }
    half_slots=10;
    r.rel=U64_MAX;
    assert(!dock_map_upload(&r,&base) && !held_views);
    puts("PASS private USB mapping offset, last page, mapping failure, snapshot and overflow");
    u8 before[8]={0}, after[]={1,2,0,0,3,0,0,4};
    u8 pages[2][PAGE_SIZE]={{0}};
    u8 *page_list[]={pages[0],pages[1]};
    alloc=(struct nv_rs_rmapi_alloc){.count=2,.pages=page_list,.writable=true};
    page_list[1]=NULL;
    assert(nv_rs_dock_host_transfer(1,PAGE_SIZE-4,after,8,true,before)==-ERANGE);
    assert(!pages[0][PAGE_SIZE-4]);
    page_list[1]=pages[1];
    pages[0][PAGE_SIZE-1]=9;
    lookups=mapped_pages=0;
    assert(!nv_rs_dock_host_transfer(1,PAGE_SIZE-4,after,8,true,before));
    assert(lookups==1 && mapped_pages==2);
    assert(pages[0][PAGE_SIZE-1]==9 && pages[0][PAGE_SIZE-4]==1);
    assert(!memcmp(pages[1],after+4,4));
    /* Published bytes become the agreed snapshot. */
    assert(!memcmp(before,after,8));
    memset(before,0,sizeof(before));
    assert(nv_rs_dock_host_copy(2,0,after,8,false)==-ESTALE);
    alloc.external_dma=true;
    assert(nv_rs_dock_host_transfer(1,0,after,8,true,before)==-ESTALE);
    alloc=(struct nv_rs_rmapi_alloc){.coherent_cpu=host,.coherent_bytes=sizeof(host),.writable=true};
    host[3]=9;
    assert(nv_rs_dock_host_transfer(1,sizeof(host)-7,after,8,true,before)==-ERANGE);
    assert(!nv_rs_dock_host_transfer(1,0,after,8,true,before));
    after[3]=9;
    assert(!memcmp(host,after,8));
    puts("PASS one allocation lookup across two pages, selective writeback, stale token and coherent bounds");
    struct nv_rs_dock_mirror pin;
    assert(nv_rs_usb_mirror_add(NULL, 1,1,U64_MAX-7,8,1,0,0,0)==-EINVAL);
    assert(nv_rs_usb_mirror_add(NULL, 1,1,4096,0,1,0,0,0)==-EINVAL);
    assert(!nv_rs_dock_mirror_find(state->owner,U64_MAX-7,8,&pin));
    assert(!nv_rs_dock_mirror_find(state->owner,4096,0,&pin));
    assert(!nv_rs_dock_mirror_find(state->owner,8191,2,&pin));
    assert(nv_rs_dock_mirror_find(state->owner,8191,1,&pin));
    assert(nv_rs_dock_mirror_find(state->owner,4096,4096,&pin));
    host[0]=42;
    assert(nv_rs_usb_staged(state->owner,NULL,4096,4096,true,host,0)==-EAGAIN);
    assert(nv_rs_usb_staged(state->owner,NULL,4096,4096,true,host,2)==-ESTALE);
    alloc=(struct nv_rs_rmapi_alloc){.user_pinned=true,.pinned_va=4096,.count=1,.kernel=host};
    nv_rs_dock_launch_pins(state, NULL,0);
    assert(!state->wb[0].used);
    alloc.writable=true;
    alloc.pinned_va=4096;
    struct nv_rs_dock_dec dec={.i2m_len=48,.i2m_out=0x7f71400000ULL};
    nv_rs_dock_method(state, NULL,&dec,0,0x1b0,1);
    const u32 table[]={0x71400010,0x7f,0x71400020,0x7f,1,0,4096,0,2,0,6144,0};
    for (unsigned j=0;j<ARRAY_SIZE(table);j++)
        nv_rs_dock_method(state, NULL,&dec,0,0x1b4,table[j]);
    nv_rs_dock_launch_pins(state, NULL,0x7f71401000ULL);
    assert(!stage.copies && !state->wb[0].used);
    nv_rs_dock_track_range(state, NULL,4100,4,DOCK_WRITE,"partial",NULL,NULL);
    nv_rs_dock_launch_pins(state, NULL,0);
    assert(stage.binding.batch_error==-EBUSY && !stage.copies);
    reset_fixture();
    alloc.pinned_va=8192;
    dec.i2m_out=0x7f86220000ULL;
    dec.i2m_len=0x160;
    nv_rs_dock_method(state, NULL,&dec,0,0x1b0,1);
    dec.i2m_out+=0x160;
    dec.i2m_len=8;
    nv_rs_dock_method(state, NULL,&dec,0,0x1b0,1);
    nv_rs_dock_method(state, NULL,&dec,0,0x1b4,0x71400000);
    nv_rs_dock_method(state, NULL,&dec,0,0x1b4,0x7f);
    assert(!stage.binding.batch_error && device[0]==42);
    device[0]*=2;
    host[3]=11;
    bar_calls=0;
    nv_rs_dock_track_range(state, NULL,4096,4096,DOCK_WRITE,"argument",&pin,NULL);
    assert(device[0]==84 && stage.copies==1);
    /* The relaunch may read the pin: the CPU store reaches the GPU in the
     * same word as the GPU's own change, which stays. */
    assert(!nv_rs_dock_flush(NULL) && bar_calls==2);
    assert(bar_data[0]==84 && bar_data[3]==11);
    state->wb[0].token=2;
    state->wb[0].va=state->wb[0].bytes=4096;
    assert(nv_rs_dock_wb_copy(state, NULL,0,true)==-ESTALE);
    state->wb[0].token=1;
    assert(state->wb[0].snapshot);
    fail=OK;
    /* The whole pin parks its snapshot as the GPU image. */
    assert(!nv_rs_dock_wb_copy(state, NULL,0,true) && !state->wb[0].used && state->wb[0].snapshot);
    assert(host[0]==84 && host[3]==11);
    reset_fixture();
    dec.i2m_out=0x7f86230000ULL;
    dec.i2m_len=0x160;
    nv_rs_dock_method(state, NULL,&dec,0,0x1b0,1);
    dec.i2m_out+=0x160; /* argument block as long as a header */
    nv_rs_dock_method(state, NULL,&dec,0,0x1b0,1);
    nv_rs_dock_method(state, NULL,&dec,0,0x1b4,4096);
    nv_rs_dock_method(state, NULL,&dec,0,0x1b4,0);
    assert(!stage.binding.batch_error && state->wb[0].snapshot && device[0]==84);
    reset_fixture();
    free(stage.buf);
    stage.buf=NULL;
    state->wb[0].snapshot=malloc(4096);
    reset_fixture();
    assert(!state->wb[0].snapshot);
    puts("PASS indirect pin selection, overlap refusal, mapped dirty bytes, unrelated CPU write, stale pin, retry and teardown");
}
static void *unmap_during_pump(void *unused) {
    u64 phys,bytes;
    u32 gpu_id;
    expected_busy=&nv_rs_dock_probe_lock;
    assert(nv_rs_usb_mirror_take(11,4096,8192,&phys,&bytes,&gpu_id));
    assert(gpu_id==73 && phys==0x10000 && bytes==8192);
    return NULL;
}
static void queue_isolation_test(void) {
    struct nv_rs_dock_shadow queues[2]={0};
    struct mm_struct clients[2]={0}, *saved=current->mm;
    u64 phys,bytes;
    u32 gpu_id;
    struct nv_rs_dock_channel channel={.parent=3,.object=4,.ring=TEST_RING,
                                      .userd=TEST_USERD,.entries=TEST_ENTRIES};
    struct nv_rs_pci devices[2]={{.primary=true},{0}};
    struct nv_rs_dock_shadow bells[2]={0};
    struct nv_rs_dock_pump pumps[2]={0};
    fail=OK;
    gpu=0;
    for (unsigned i=0;i<2;i++) {
        nv_rs_dock_pump_attach(&pumps[i],&devices[i],73+i);
        current->mm=&clients[i];
        assert(!nv_rs_usb_mirror_add(&devices[i], 11+i,73+i,4096,8192,31+i,0,0x10000*(i+1),0));
        assert(!nv_rs_dock_client_get(&devices[i], current->mm,73+i,NULL,&queues[i].owner));
        bells[i].owner=queues[i].owner;
        queues[i].mapping.bytes=0x200000;
        queues[i].pci=bells[i].pci=&devices[i];
        queues[i].pump=bells[i].pump=&pumps[i];
        queues[i].mm=bells[i].mm=current->mm;
        bells[i].doorbell=true;
        bells[i].next=&queues[i];
        queues[i].next=maps;
        maps=&bells[i];
        assert(!fixture_admit(&queues[i],&channel));
        struct nv_rs_dock_queue *q=queues[i].state;
        q->wb_seq=UINT32_MAX-1;
        nv_rs_dock_range(q,&devices[i],4096,64,DOCK_WRITE,"data",NULL);
        q->cur_want=7+i;
        q->cur_want_len=4;
        nv_rs_dock_range(q,&devices[i],8192,4,DOCK_SEM,"done",NULL);
        assert(!stage.binding.batch_error && q->wb[0].seq==UINT32_MAX && !q->sem[0].seq);
        assert(q->sem[0].release && fixture_busy(q,0));
    }
    struct nv_rs_dock_queue *first=queues[0].state,*second=queues[1].state;
    current->mm=saved;
    assert(first->owner!=second->owner);
    assert(first!=second && first->sem[0].want==7 && second->sem[0].want==8);
    fail=READ;
    nv_rs_dock_pump_work_fn(&pumps[0].work.work);
    assert(!posts && pumps[0].work.scheduled==1 && !pumps[1].work.scheduled);
    assert(stage.stats.runs==1 && !other.stats.runs);
    assert(first->sem[0].retry.pending && !second->sem[0].retry.pending);
    first->wb[0].snapshot=malloc(64);
    first->quiet[0].va=4096;
    first->sem[0].acquire=true;
    first->sem[1].used=true;
    first->sem[1].va=12288;
    pthread_t thread;
    assert(!pthread_barrier_init(&drain,NULL,2));
    mutex_lock(&nv_rs_dock_probe_lock);
    assert(!pthread_create(&thread,NULL,unmap_during_pump,NULL));
    pthread_barrier_wait(&drain);
    assert(first->wb[0].snapshot && first->sem[0].release);
    mutex_unlock(&nv_rs_dock_probe_lock);
    assert(!pthread_join(thread,NULL));
    assert(!pthread_barrier_destroy(&drain));
    assert(!first->wb[0].used && !first->wb[0].snapshot && !first->quiet[0].va);
    assert(!first->sem[0].used && !first->sem[0].acquire && !first->sem[0].release);
    assert(first->sem[1].used && second->sem[0].release && second->wb[0].used);
    current->mm=&clients[0];
    assert(!nv_rs_usb_mirror_add(&devices[0], 11,73,4096,8192,91,0,0x30000,0));
    current->mm=saved;
    assert(nv_rs_usb_sem_find(first->sem,DOCK_SEMS,8192,false)==-1 && !fixture_busy(first,0));
    puts("PASS unmap and VA reuse discard only retired mirror completions and snapshots");
    queues[1].next=NULL;
    nv_rs_dock_pump_retire(&pumps[0]);
    nv_rs_dock_queue_free(first);
    nv_rs_dock_client_put(queues[0].owner);
    assert(nv_rs_usb_mirror_take(11,4096,8192,&phys,&bytes,&gpu_id));
    assert(gpu_id==73 && phys==0x30000 && !clients[0].pins && clients[1].pins);
    nv_rs_dock_pump_work_fn(&pumps[0].work.work);
    assert(!posts && !other.stats.runs);
    fail=OK;
    gpu=8;
    copies=data=0;
    nv_rs_dock_pump_work_fn(&pumps[1].work.work);
    assert(posts==1 && posted_gpu==74 && stage.stats.runs==1 && other.stats.runs==1);
    assert(copies==1 && data==1 && !fixture_busy(second,0));
    maps=NULL;
    nv_rs_dock_pump_retire(&pumps[1]);
    nv_rs_dock_queue_free(second);
    nv_rs_dock_client_put(queues[1].owner);
    assert(nv_rs_usb_mirror_take(12,4096,8192,&phys,&bytes,&gpu_id));
    assert(gpu_id==74 && phys==0x20000 && !clients[1].pins);
    gpu=copies=data=0;
    puts("PASS same channel slot and addresses, retry isolation, teardown and surviving GPU notification");
}
/* Use the production registry with the same GPU, VAs and slot numbers.
 * Each process must see its own semaphore and its own terminal errors. */
extern bool fixture_queue_with_comparison(struct nv_rs_dock_work, struct nv_rs_dock_shadow *, bool *);
static void shared_worker_test(enum failure scenario) {
    bool contention=scenario==HELD;
    int failure=contention ? -EBUSY : -ERANGE;
    struct nv_rs_pci pci={.usb=true,.access=PTHREAD_MUTEX_INITIALIZER};
    struct nv_rs_dock_pump pump={0};
    struct nv_rs_dock_shadow queue[2]={0},bell[2]={0},alias={0};
    struct mm_struct *saved=current->mm;
    struct nv_rs_dock_client *probe_owner=NULL;
    u64 phys,bytes;
    u32 gpu_id;
    struct nv_rs_rmapi_file files[2]={0};
    struct mm_struct mm[2]={0};
    struct nv_rs_dock_channel channel={.parent=3,.object=4,.ring=TEST_RING,
                                      .userd=TEST_USERD,.entries=TEST_ENTRIES};
    usb_dock_multi_client=true;
    configured_uid=false;
    assert(nv_rs_dock_client_get(&pci, &mm[0],73,NULL,&probe_owner)==-EACCES);
    configured_uid=true;
    nv_rs_dock_pump_attach(&pump,&pci,73);
    for (unsigned i=0;i<2;i++) {
        queue[i].context=bell[i].context=&files[i];
        current->mm=queue[i].mm=bell[i].mm=&mm[i];
        if (i) {
            assert(nv_rs_dock_file_get(&pci, &files[0],current->mm,73,&probe_owner)==-EBUSY);
            assert(nv_rs_dock_file_get(&pci, &files[0],&mm[0],74,&probe_owner)==-EBUSY);
            assert(!probe_owner && !mm[1].pins);
        }
        assert(!nv_rs_dock_file_get(&pci, &files[i],current->mm,73,&queue[i].owner));
        assert(!nv_rs_dock_file_get(&pci, &files[i],current->mm,73,&bell[i].owner));
        if (i) {
            assert(nv_rs_usb_mirror_add(&pci, 11,73,4096,8192,32,0,0x20000,0x402000)==-EBUSY);
            assert(nv_rs_usb_mirror_add(&pci, 99,73,4096,8192,31,0,0x20000,0x402000)==-EBUSY);
            assert(nv_rs_usb_mirror_add(&pci, 99,73,4096,8192,32,0,0x11fff,0x402000)==-EBUSY);
            assert(nv_rs_usb_mirror_add(&pci, 99,73,4096,8192,32,0,0x20000,0x401fff)==-EBUSY);
            assert(!queue[i].owner->has_space && queue[i].owner->refs==2);
        }
        assert(!nv_rs_usb_mirror_add(&pci, 11+i,73,4096,8192,31+i,0,0x10000*(i+1),0x400000+8192*i));
        assert(queue[i].owner==bell[i].owner && queue[i].owner==nv_rs_dock_space(11+i));
        queue[i].pci=bell[i].pci=&pci;
        queue[i].pump=bell[i].pump=&pump;
        queue[i].mapping.bytes=0x200000;
        queue[i].bar_offset=i*0x200000;
        assert(!fixture_window(&queue[i]));
        assert(!fixture_admit(&queue[i],&channel));
        queue[i].next=maps;
        maps=&queue[i];
        bell[i].doorbell=true;
        struct nv_rs_dock_queue *q=queue[i].state;
        q->sem[0].release=q->sem[0].used=true;
        q->sem[0].va=8192;
        q->sem[0].bytes=q->sem[0].want_len=4;
        q->sem[0].want=peer_gpu[i]=8+i;
    }
    assert(queue[0].owner!=queue[1].owner);
    assert(!nv_rs_dock_file_get(&pci, &files[0],&mm[0],73,&probe_owner));
    assert(probe_owner==queue[0].owner);
    nv_rs_dock_client_put(probe_owner);
    queue[1].bar_offset--;
    assert(fixture_window(&queue[0])==-EBUSY && fixture_window(&queue[1])==-EBUSY);
    queue[1].bar_offset++;
    assert(!fixture_window(&queue[1]));
    alias=bell[0];
    alias.next=&bell[0];
    bell[0].next=maps;
    maps=&alias;
    u64 runs=other.stats.runs;
    unsigned long start=jiffies;
    mutex_lock(&nv_rs_rmapi_lock);
    nv_rs_dock_pump_work_fn(&pump.work.work);
    mutex_unlock(&nv_rs_rmapi_lock);
    assert(jiffies==start && other.stats.runs==runs && queue[0].state->rm_retry.pending);
    assert(!queue[1].state->rm_retry.pending && pump.work.scheduled==1);
    fail=READ;
    nv_rs_dock_pump_work_fn(&pump.work.work);
    assert(!queue[0].state->rm_retry.pending);
    puts("PASS RM contention defers before decode and resumes without polling");
    assert(other.stats.runs==runs+1 && queue[0].state->sem[0].retry.pending);
    assert(!queue[1].state->sem[0].retry.pending);
    bell[1].next=maps;
    maps=&bell[1];
    fail=OK;

    posts=copies=0;
    nv_rs_dock_pump_work_fn(&pump.work.work);
    assert(other.stats.runs==runs+3 && copies==2 && posts==1 && posted_gpu==73);
    assert(peer_host[0]==8 && peer_host[1]==9);
    puts("PASS same-device admission, UID and backing checks, distinct releases at the same VA");
    /* Queue 1 is visited first. Neither a lock timeout nor invalid
     * GP_PUT may suppress the completion of queue 0. */
    if (contention) {
        bool done=false;
        mutex_lock(&nv_rs_rmapi_lock);
        assert(fixture_queue_with_comparison(nv_rs_dock_work(&other),&queue[1],&done));
        jiffies+=DOCK_WRITEBACK_MS;
        assert(!fixture_queue_with_comparison(nv_rs_dock_work(&other),&queue[1],&done));
        mutex_unlock(&nv_rs_rmapi_lock);
        assert(!other.binding.batch_error && !done && other.stats.runs==runs+3);
        assert(files[1].dock_error==failure && !files[0].dock_error);
    }
    assert(!fixture_token(&queue[1],4,0));
    assert(!fixture_token(&queue[1],4,0));
    assert(fixture_token(&queue[0],4,0)==-EBUSY);
    assert(!queue[0].state->channels[0].ready);
    runs+=contention ? 4 : 5; /* A timed-out queue never reached decode. */
    fail=scenario==PARTIAL ? PARTIAL : OK;
    put=contention ? 0 : fail==PARTIAL ? 1 : TEST_ENTRIES;
    u32 calls=sync_calls;
    queue[0].state->sem[0].release=true;
    queue[0].state->sem[0].want=peer_gpu[0]=10;
    copies=posts=0;
    nv_rs_dock_pump_work_fn(&pump.work.work);
    assert(files[1].dock_error==failure && files[1].wait==EPOLLERR);
    assert(sync_calls==calls && !queue[1].state->channels[0].forwarded_put);
    if (fail==PARTIAL)
        puts("PASS partial pushbuffer isolated before first upload, peer completes once");
    fail=OK;
    assert(!files[0].dock_error && !files[0].wait && !other.binding.batch_error && !other.binding.stopped);
    assert(posts==1 && copies==1 && other.stats.runs==runs);
    assert(peer_host[0]==10 && peer_host[1]==9);
    assert(nv_rs_dock_client_get(&pci, &mm[1],73,NULL,&probe_owner)==failure);
    put=0;
    nv_rs_dock_pump_work_fn(&pump.work.work);
    assert(other.stats.runs==runs+1 && posts==1 && copies==1);
    puts(contention ? "PASS lock timeout isolated before decode, peer completes once" :
         "PASS invalid queue wakes only its owner and the other queue completes once");
    /* Release the failed client with the survivor queued, from a
     * different task. None of its mappings may remain in the pump. */
    current->mm=&mm[0];
    maps=&alias;
    bell[0].next=&queue[0];
    assert(nv_rs_usb_mirror_take(12,0,U64_MAX,&phys,&bytes,&gpu_id));
    assert(phys==0x20000 && gpu_id==73 && bytes==8192);
    nv_rs_dock_queue_free(queue[1].state);
    nv_rs_dock_client_put(queue[1].owner);
    nv_rs_dock_client_put(bell[1].owner);
    assert(!mm[1].pins && mm[0].pins && !nv_rs_dock_space(12));
    assert(nv_rs_dock_file_get(&pci, &files[1],&mm[1],73,&probe_owner)==failure);
    assert(!mm[1].pins);
    puts("PASS mapping file aliases rejected across processes and GPUs, failed file stays terminal");
    assert(!fixture_token(&queue[0],4,0));
    puts("PASS duplicate doorbell token rejected until the peer retires");
    queue[0].state->sem[0].release=true;
    queue[0].state->sem[0].want=peer_gpu[0]=11;
    nv_rs_dock_pump_work_fn(&pump.work.work);
    assert(peer_host[0]==11 && peer_host[1]==9 && posts==2 && copies==2);
    /* The same errno from I/O still stops the whole device. */
    other.binding.batch_error=failure;
    nv_rs_dock_pump_work_fn(&pump.work.work);
    assert(other.binding.stopped && files[0].dock_error==failure && files[0].wait==EPOLLERR);
    assert(other.stats.runs==runs+2 && posts==2 && copies==2);
    fixture_reset(&other.binding);
    maps=NULL;
    nv_rs_dock_queue_free(queue[0].state);
    nv_rs_dock_client_put(queue[0].owner);
    nv_rs_dock_client_put(bell[0].owner);
    assert(nv_rs_dock_file_get(&pci, &(struct nv_rs_rmapi_file){0},&mm[0],73,&probe_owner)==failure && nv_rs_usb_mirror_take(11,0,U64_MAX,&phys,&bytes,&gpu_id));
    assert(!mm[0].pins && !nv_rs_dock_space(11));
    current->mm=saved;
    usb_dock_multi_client=false;
    nv_rs_dock_pump_retire(&pump);
    assert(!pthread_mutex_destroy(&pci.access));
    gpu=copies=posts=0;
    puts("PASS shared worker, BAR alias refusal, duplicate and absent bells, two pending queues");
}
static void channel_reply_test(void) {
    struct nv_rs_pci pci={.usb=true,.usb_wc=true,.usb_wc_off=0x6200000,
                          .bar1_wc_length=0x7e00000,.access=PTHREAD_MUTEX_INITIALIZER};
    struct nv_rs_dock_shadow queue={ .pci=&pci, .mm=current->mm, .mapping={ .client=0xc1d00019,
        .memory=0x5c000014, .bytes=0x200000 } };
    struct nv_rs_dock_shadow unrelated={ .mm=current->mm, .next=&queue, .mapping=queue.mapping };
    u32 alloc[12]={0xc1d00019,0x5c000012,0x5c000019,0xc56f};
    u32 token[8]={alloc[0],alloc[2],0xc36f0108};
    _Alignas(8) u32 params[92]={0,0x5c000014,0x200000,2,1024,[8]=0x5c000014,[16]=0x2000};
    u32 value=8;
    maps=&unrelated;
    assert(nv_rs_dock_channel_reply(0x2b,alloc,sizeof(alloc),params,sizeof(params))==-EBUSY);
    unrelated.mapping.memory++;
    assert(nv_rs_dock_channel_reply(0x2b,alloc,sizeof(alloc),params,0)==-EOPNOTSUPP);
    queue.bar_offset=0x6e00000; /* captured 4 MiB mirror */
    assert(nv_rs_dock_channel_reply(0x2b,alloc,sizeof(alloc),params,sizeof(params))==-EBUSY);
    assert(!queue.count && !queue.state);
    queue.bar_offset=0x6000000;
    assert(!fixture_window(&queue));
    queue.bar_offset++;
    assert(fixture_window(&queue)==-EBUSY);
    queue.bar_offset=0xe000000;
    assert(!fixture_window(&queue));
    queue.bar_offset--;
    assert(fixture_window(&queue)==-EBUSY);
    pci.usb_wc=false;
    assert(!fixture_window(&queue));
    pci.usb_wc=true;
    pci.removed=true;
    assert(fixture_window(&queue)==-ENODEV);
    pci.removed=false;
    queue.bar_offset=0xe800000;
    puts("PASS captured BAR1 kernel pool, mirror and queue, boundary overlap and device removal");
    assert(!nv_rs_dock_channel_reply(0x2b,alloc,sizeof(alloc),params,sizeof(params)));
    assert(queue.count==1 && !unrelated.count && !queue.state->channels[0].ready);
    /* Reverse list order. Last queue has the client but a different channel. */
    struct nv_rs_pci peer_pci={0};
    struct nv_rs_dock_channel peer=queue.state->channels[0];
    unrelated.pci=&peer_pci;
    unrelated.next=NULL;
    queue.next=&unrelated;
    maps=&queue;
    assert(!fixture_admit(&unrelated,&peer));
    assert(nv_rs_dock_channel_reply(0x2a,token,sizeof(token),&value,sizeof(value))==-EBUSY);
    assert(!queue.state->channels[0].ready && !unrelated.state->channels[0].ready);
    unrelated.state->channels[0].object++;
    assert(!fixture_token(&unrelated,unrelated.state->channels[0].object,value));
    assert(!nv_rs_dock_channel_reply(0x2a,token,sizeof(token),&value,sizeof(value)));
    assert(queue.state->channels[0].ready && queue.state->channels[0].token==8);
    alloc[3]=0;
    assert(!nv_rs_dock_channel_reply(0x29,alloc,16,NULL,0));
    assert(!queue.count);
    assert(unrelated.state->channels[0].ready && unrelated.count==1);
    assert(!pthread_mutex_destroy(&pci.access));
    nv_rs_dock_queue_free(unrelated.state);
    nv_rs_dock_queue_free(queue.state);
    maps=NULL;
    puts("PASS same-client token routing across GPUs and ambiguous channel refusal");
    puts("PASS captured GA102 allocation, ambiguous map refusal, token and teardown");
}
static void writeback_error_test(void) {
    struct mm_struct stranger={0}, *mm=current->mm;
    struct nv_rs_rmapi_file file={0};
    struct nv_rs_dock_shadow queue={ .owner=&(struct nv_rs_dock_client){0}, .mm=mm, .context=&file, .mapping={ .client=5 } };
    bool done=false;
    maps=&queue;
    reset_fixture();
    state->wb[0].used=true;
    state->wb[0].bytes=4;
    state->wb[0].last[0]=7;
    gpu=8;
    fail=SEM;
    u32 count=stage.stats.wb;
    u32 peer_count=other.stats.wb;
    assert(nv_rs_dock_wb_copy(state, NULL,0,true)==-EIO);
    assert(state->wb[0].last[0]==7 && !state->wb[0].lingering);
    assert(count==stage.stats.wb);
    fail=OK;
    assert(!nv_rs_dock_wb_copy(state, NULL,0,true));
    assert(state->wb[0].last[0]==8 && state->wb[0].lingering);
    assert(stage.stats.wb==count+1 && other.stats.wb==peer_count);
    fail=READ;
    jiffies+=100;
    assert(nv_rs_dock_writeback(state,NULL,&done,jiffies) && !done && state->wb[0].used);
    assert(state->wb[0].retry.pending);
    jiffies+=DOCK_WRITEBACK_MS;
    assert(nv_rs_dock_writeback(state,NULL,&done,jiffies) && stage.binding.batch_error==-EIO);
    struct nv_rs_pci second={0};
    struct nv_rs_rmapi_file unaffected={0};
    struct nv_rs_dock_shadow peer={.owner=&(struct nv_rs_dock_client){0},.pci=&second,.mm=mm,.context=&unaffected,.mapping={.client=6}};
    struct nv_rs_dock_pump a={0},b={0};
    queue.pump=&a;
    peer.pump=&b;
    queue.next=&peer;
    nv_rs_dock_stop(NULL,false);
    nv_rs_dock_stop(NULL,false);
    assert(stage.binding.stopped && !other.binding.stopped);
    assert(!unaffected.wait && !unaffected.dock_error);
    assert(file.dock_error==-EIO && file.wait==EPOLLERR);
    struct file fd={.private_data=&file};
    file.events=1;
    assert(nv_rs_rmapi_poll(&fd,NULL)==EPOLLERR && file.events==1);
    struct nv_rs_rmapi_file healthy={.events=1};
    fd.private_data=&healthy;
    assert(nv_rs_rmapi_poll(&fd,NULL)==(EPOLLIN|EPOLLPRI) && !healthy.events);
    assert(nv_rs_dock_probe_submit(5)==-EIO);
    assert(!nv_rs_dock_probe_submit(6));
    assert(!a.work.scheduled && b.work.scheduled==1);
    current->mm=&stranger;
    assert(!nv_rs_dock_probe_submit(5));
    assert(!nv_rs_dock_probe_submit(6));
    assert(!a.work.scheduled && b.work.scheduled==1);
    current->mm=mm;
    struct nv_rs_dock_pump *active=nv_rs_dock_pump_slot(&second);
    assert(active);
    nv_rs_dock_pump_attach(active,&second,82);
    peer.pump=active;
    struct nv_rs_rmapi_file idle={0};
    struct nv_rs_dock_shadow bell={.owner=peer.owner,.pci=&second,.pump=active,.context=&idle,.doorbell=true};
    peer.next=&bell;
    u64 generation=active->generation;
    int cancelled_before=active->work.cancelled;
    nv_rs_dock_disconnect(&second);
    assert(idle.dock_error==-ENODEV && idle.wait==EPOLLERR);
    assert(active->generation!=generation && active->work.cancelled==cancelled_before+1);
    assert(active->pci==&second && nv_rs_dock_pump_slot(&second)==active);
    nv_rs_dock_pump_work_fn(&active->work.work);
    assert(other.binding.error==-ENODEV && !a.work.cancelled);
    assert(other.binding.stopped && nv_rs_dock_probe_submit(6)==-ENODEV);
    assert(nv_rs_dock_probe_submit(5)==-EIO && unaffected.wait==EPOLLERR);
    fixture_reset(&stage.binding);
    assert(state->wb[0].used);
    assert(!stage.binding.stopped && nv_rs_dock_probe_submit(6)==-ENODEV);
    nv_rs_dock_pump_retire(active);
    fixture_reset(&other.binding);
    assert(other.binding.error==-ENODEV);
    other.binding.error=0; /* simulate a fresh binding */
    reset_fixture();
    assert(!other.binding.stopped && !other.binding.batch_error);
    puts("PASS removal wakes idle files, cancels work and retains the slot through last close");
    maps=NULL;
    assert(!nv_rs_dock_probe_submit(5));
    fail=ACQUIRE;
    count=stage.stats.acq;
    state->sem[0].bytes=4;
    state->sem[0].last[0]=gpu;
    state->sem[0].acquire=state->sem[0].used=true;
    assert(nv_rs_dock_writeback(state,NULL,&done,jiffies) && state->sem[0].acquire);
    jiffies+=DOCK_WRITEBACK_MS;
    assert(nv_rs_dock_writeback(state,NULL,&done,jiffies) && stage.binding.batch_error==-EIO);
    assert(!done && state->sem[0].acquire);
    assert(stage.stats.acq==count && state->sem[0].last[0]==gpu);
    for(fail=DATA;fail<=READ;fail++) {
        reset_fixture();
        state->wb[0].used=true;
        state->wb[0].bytes=64;
        state->sem[0].release=state->sem[0].used=true;
        state->sem[0].seq=1;
        state->sem[0].bytes=state->sem[0].want_len=4;
        state->sem[0].want=gpu;
        count=stage.stats.done;
        assert(nv_rs_dock_writeback(state,NULL,&done,jiffies) && !stage.binding.batch_error);
        jiffies+=DOCK_WRITEBACK_MS;
        assert(nv_rs_dock_writeback(state,NULL,&done,jiffies) && stage.binding.batch_error==-EIO);
        assert(!done && state->sem[0].release && !state->sem[0].last[0]);
        assert(count==stage.stats.done);
    }
    reset_fixture();
    fail=OK;
    puts("PASS bounded writeback errors, independent device counters, wakes and teardown");
}
int main(void) {
    rearm_test();
    config_test();
    vector_stop_test();
    admission_test();
    struct mm_struct owner={0};
    current->mm=&owner;
    assert(!nv_rs_usb_mirror_add(NULL, 1,1,4096,4096,1,0,0,0));
    state->owner=nv_rs_dock_space(1);
    decoder_test();
    range_test();
    partial_unmap_test();
    held_test();
    mapped_test();
    queue_isolation_test();
    shared_worker_test(PUT);
    shared_worker_test(HELD);
    shared_worker_test(PARTIAL);
    channel_reply_test();
    writeback_error_test();
    struct nv_rs_dock_shadow q = { .owner=state->owner, .mapping = { .client=1, .memory=2, .bytes=0x200000 } };
    struct nv_rs_dock_channel c = { .parent=3, .object=4, .ring=TEST_RING,
                                    .userd=TEST_USERD, .entries=TEST_ENTRIES };
    assert(!fixture_admit(&q,&c));
    state=q.state;
    c.object++;
    c.ring=0x800;
    c.userd=0x1000;
    c.entries=64;
    u32 *segment=q.state->segment;
    fail_segment=true;
    assert(fixture_admit(&q,&c)==-ENOMEM);
    assert(q.count==1 && q.state->segment==segment && q.state->capacity==TEST_ENTRIES);
    fail_segment=false;
    assert(!fixture_admit(&q,&c) && q.state->capacity==64);
    puts("PASS failed segment growth preserves the previous queue");
    assert(!fixture_token(&q,4,TEST_TOKEN));
    put=1;
    enum failure errors[]={COPY,HELD,TRUNCATED,UNKNOWN,PARTIAL};
    for (unsigned i=0;i<sizeof(errors)/sizeof(*errors);i++) {
        reset_fixture();
        fail=errors[i];
        if (fail==HELD) assert(!nv_rs_dock_bar(NULL,0,&put,4,true,true));
        reads=0;
        nv_rs_dock_pump_locked(&q,&q);
        assert(stage.binding.batch_error && !writes && !pub && !bells && !q.state->channels[0].forwarded_put);
    }
    for (fail=RING;fail<=BELL;fail++) {
        u32 first=fail==WRAPPED ? TEST_ENTRIES-1 : 0;
        reset_fixture();
        q.state->channels[0].forwarded_put=first;
        reads=writes=pub=bells=0;
        nv_rs_dock_pump_locked(&q,&q);
        assert(stage.binding.batch_error==-EIO && q.state->channels[0].forwarded_put==first && !gets);
        assert(writes==(fail==WRAPPED ? 2 : 1));
        assert(pub==(fail==PUT || fail==BELL) && bells==(fail==BELL));
    }
    puts("PASS failed ring, second wrapped span, GP_PUT and doorbell stop publication");
    writes=pub=bells=0;
    reset_fixture();
    for (unsigned i=0;i<3;i++) {
        put=0;
        q.state->channels[0].gp_get=q.state->channels[0].forwarded_put=TEST_ENTRIES-1;
        fail=GET;
        reads=0;
        jiffies+=100;
        nv_rs_dock_pump_locked(&q,&q);
        assert(!q.state->channels[0].forwarded_put && state->get_due && bells==i+1 && pub==bells && writes==bells);
        fail=OK;
        state->get_due=false;
        jiffies+=100;
        nv_rs_dock_pump_locked(&q,&q);
        assert(!q.state->channels[0].gp_get && !state->get_due && gets==2*i+2);
    }
    fixture_free(&q,3);
    assert(!q.state->channels[0].ready && !q.state->channels[0].outstanding);
    assert(!q.state->channels[0].gp_get && !q.state->channels[0].forwarded_put);
    puts("PASS adapter reflects GET after wrap and clears retired channel");
    reset_fixture();
    nv_rs_dock_queue_free(q.state);
    state=&fixture;
    free(stage.wc);
    free(other.wc);
    stage.wc=other.wc=NULL;
    transfer_test();
    u64 phys, bytes;
    u32 gpu_id;
    assert(nv_rs_usb_mirror_take(1,4096,4096,&phys,&bytes,&gpu_id));
    assert(!owner.pins);
}
