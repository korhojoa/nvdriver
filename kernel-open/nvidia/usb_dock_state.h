// SPDX-License-Identifier: MIT
#include "usb_dock_error.h"
/* [O] Addresses that the 580.178.04 CUDA library uses for a new context (RTX 3090 on the dock). */
#define DOCK_PROBE_DOORBELL  0x90
/* Writebacks and semaphore dependencies carry an 8-bit slot index. */
#define DOCK_CHANNEL_LIMIT 256

/* Pushbuffer decoder state of one channel: the class bound to each subchannel and the address and
 * size methods that a later launch or trigger method uses. */
struct nv_rs_dock_dec {
    u32 cls[8];
    u64 host_sem, host_payload;
    u64 ce_sem, ce_in, ce_out;
    u32 ce_pitch_in, ce_pitch_out, ce_len, ce_count, ce_remap;
    u64 cs_sem, i2m_out;
    u32 i2m_len, i2m_count, i2m_pitch, i2m_traced;
    /* An inline-to-memory launch whose data has not followed yet, and the parameters of the macro
     * call being decoded (CALL_MME_MACRO(j) 0x3800 + 8j, CALL_MME_DATA(j) 0x3804 + 8j). */
    bool i2m_pending, inline_args;
    u64 arg_start;
    u32 arg_low;
    u32 mme_n, mme_p[2];
    u32 ce_payload, cs_payload;
};

struct nv_rs_dock_retry {
    unsigned long until;
    bool pending;
};

struct nv_rs_dock_channel {
    struct nv_rs_dock_retry get_retry, producer_retry;
    struct nv_rs_dock_dec dec;
    u32 parent, object, entries, token;
    u32 gp_get, forwarded_put;
    u64 ring, userd;
    unsigned long next_get, since;
    bool ready, dumped, outstanding, yielding;
};
#if __SIZEOF_LONG__ == 8
static_assert(sizeof(struct nv_rs_dock_channel) == 264);
#endif

struct nv_rs_dock_mapping {
    u32 client, memory;
    u64 phys, offset, bytes;
};

struct nv_rs_dock_uploads;

#define DOCK_MIRRORS 256
struct nv_rs_dock_mirror {
    u64 space, va, len, token, start_page, phys, wc_off;
    unsigned long *holes;
    u32 gpu_id, pages;
    bool used, partial;
};

struct nv_rs_dock_client {
    struct nv_rs_dock_client *next;
    struct nv_rs_pci *pci;
    struct mm_struct *mm;
    unsigned long refs;
    u32 gpu_id;
    struct nv_rs_dock_uploads *uploads;
    bool sync_all, has_space;
    int error; /* Terminal until the last mirror and shadow close. */
    u64 space;
    struct nv_rs_dock_mirror mirrors[DOCK_MIRRORS];
};
#if __SIZEOF_LONG__ == 8
static_assert(sizeof(struct nv_rs_dock_mirror) == 80);
static_assert(sizeof(struct nv_rs_dock_client) == 20544);
#endif

/* Work slots outlive all VMAs. Last close runs with mmap_lock held and
 * cannot wait for a worker rearming a doorbell under that same lock.
 * A generation change invalidates a pass that dropped the probe lock. */
#define NV_RS_RMAPI_MAX_GPUS 32
struct nv_rs_dock_pump {
    struct delayed_work work;
    struct nv_rs_pci *pci;
    u64 generation;
    unsigned long cursor;
    u32 gpu_id;
    bool initialized;
};
static struct nv_rs_dock_pump nv_rs_dock_pumps[NV_RS_RMAPI_MAX_GPUS];

#define DOCK_SYNC_MAX 0x10000

/* Read GP_GET at the channel deadline. A deferred read keeps its queue scheduled. */
#define DOCK_GET_MS 50

/* Completion tracking for forwarded work. The dock delivers no engine interrupt, so completion is seen by
 * reading semaphores on the GPU side while forwarded releases are open.
 *
 * Data ranges the GPU writes into mirrored host memory (copy and inline-to-memory destinations) are copied
 * back when a later release of the same channel is seen, and dropped when that release is complete.
 *
 * Semaphores in mirrored host memory are kept by address. `last` is the value both sides held at the last
 * copy in either direction. While work is forwarded the GPU copy is the semaphore: a host value is copied
 * to the GPU only when it differs from `last` (the CPU wrote it) and the GPU still holds `last`. A release
 * stays open until the GPU value equals the payload of the last release forwarded for that address (any
 * change when the payload is not known); each value on the way is copied back, data first. An acquire is
 * followed until completion or teardown so that a CPU release made after forwarding reaches the GPU.
 * A slow GPU is distinct from a failed transfer. Bound consecutive transfer
 * failures independently of the GPU progress deadline.
 *
 * A kernel's own completion write (a launch descriptor release, which the pump cannot read: the
 * descriptors are in video memory) can reach memory after the channel's next release is visible. So a
 * small data range (counters and flags, up to DOCK_LINGER_BYTES) is watched for two seconds after
 * its final copy-back: a later GPU change goes to host memory too, unless the CPU changed the host
 * value in between. */
#define DOCK_WRITEBACKS 256
/* Open releases at once. [O] Triton's kernel timing records hundreds of events before it waits; with a limit
 * of 64, releases were lost and the application waited without end. */
#define DOCK_SEMS 2048
#define DOCK_WRITEBACK_MS 5000
#define DOCK_LINGER_BYTES 16
#define DOCK_RANGE_MAX (256u << 20)
#define DOCK_QUIET_VAS 32


struct nv_rs_dock_sem {
    u64 va, want, acq_want;
    u32 bytes, seq, op, last[4];
    u16 owner, peers;
    struct nv_rs_dock_retry retry, acq_retry;
    unsigned long until, acq_until;
    u8 ch, acq_ch, want_len, acq_len;
    bool used, release, acquire, acq_reported;
    u8 sample_depth;
    bool ordered; /* payloads armed since base only increase */
    u32 run_seq;
    u64 base;
};
#if __SIZEOF_LONG__ == 8
_Static_assert(sizeof(struct nv_rs_dock_sem) == 128, "Rust semaphore layout");
#endif

struct nv_rs_dock_sample {
    u64 va, offset, want;
    u32 last[4], value[4], seq;
    u16 index;
    u8 ch, width;
};
_Static_assert(sizeof(struct nv_rs_dock_sample) == 64, "Rust release sample");

struct nv_rs_dock_schedule {
    u16 slots[DOCK_SEMS], count, cursor;
    u16 waits[DOCK_SEMS], wait_count, wait_cursor, resume_group;
    struct nv_rs_dock_sample sample;
};

struct nv_rs_dock_wb {
    u64 va;
    struct nv_rs_dock_retry retry;
    u32 bytes, seq, last[DOCK_LINGER_BYTES / 4];
    unsigned long until, next; /* next: a lingering range's next check (USB reads back off) */
    u16 step_ms;
    u8 ch;
    bool used, lingering;
    u8 cover_len; /* first release after the last registration, 0: none */
    u16 refreshed; /* refresh_gen of the last whole-pin refresh, 0: none */
    u8 *snapshot;
    u64 token;
    u8 *view;
    u32 offset, charge, first_seq, cover_seq;
    u64 cover_va, cover_want;
};
struct nv_rs_dock_history { u64 va; u8 quiet; bool late; };
#if __SIZEOF_LONG__ == 8
_Static_assert(sizeof(struct nv_rs_dock_wb) == 128, "Rust writeback layout");
#endif
_Static_assert(DOCK_SEMS == 2048 && DOCK_WRITEBACKS == 256 && DOCK_QUIET_VAS == 32, "Rust table lengths");
struct nv_rs_dock_gap { u32 offset, bytes; };

/* Owned by the queue mapping. The probe lock protects every access until
 * the mapping leaves the pump list. Never share completion slots by VA. */
struct nv_rs_dock_queue {
    struct nv_rs_dock_client *owner;
    u32 capacity, *segment;
    struct nv_rs_dock_channel channels[DOCK_CHANNEL_LIMIT];
    struct nv_rs_dock_schedule order;
    struct nv_rs_dock_retry rm_retry;
    bool get_due, poll_due;
    u8 resume_channel;
    u64 comparison;
    struct nv_rs_dock_wb wb[DOCK_WRITEBACKS];
    u16 due[DOCK_WRITEBACKS];
    struct nv_rs_dock_gap gaps[DOCK_WRITEBACKS + 1];
    struct nv_rs_dock_sem sem[DOCK_SEMS];
    u32 wb_seq;
    u32 refresh_gen; /* submission batches, each after a new GP_PUT read */
    u8 cur_ch; /* channel whose pushbuffer is being decoded */
    /* The semaphore method being decoded, set before range: the value a release writes or an
     * acquire waits for, its length in bytes (0: not known, as for a reduction), and the acquire operation. */
    u64 cur_want;
    u8 cur_want_len;
    u32 cur_op;

    struct nv_rs_dock_history quiet[DOCK_QUIET_VAS];
    u32 quiet_next;

    u32 wb_buffer[2048];
};

enum { DOCK_READ = 1, DOCK_WRITE = 2, DOCK_SEM = 4, DOCK_ACQ = 8 };
