// SPDX-License-Identifier: MIT
/* probe_lock serializes file admission with notification and VMA close.
 * A shared file has just one terminal error and one poll wait queue. */
static int nv_rs_dock_file_get(struct nv_rs_pci *pci, struct nv_rs_rmapi_file *ctx, struct mm_struct *mm,
                               u32 gpu_id, struct nv_rs_dock_client **owner)
{
    int rc = nv_rs_usb_check_file(ctx, mm, gpu_id, ctx ? READ_ONCE(ctx->dock_error) : 0);

    if (rc)
        return rc;
    mutex_lock(&nv_rs_dock_mirror_lock);
    rc = nv_rs_dock_client_get(pci, mm, gpu_id, NULL, owner);
    mutex_unlock(&nv_rs_dock_mirror_lock);
    return rc;
}

/* Borrow only the queue fields used by the completion pass. */
struct nv_rs_dock_completion {
    struct nv_rs_dock_channel *channels;
    struct nv_rs_dock_schedule *order;
    struct nv_rs_dock_sem *sem;
    struct nv_rs_dock_wb *wb;
    u16 *due;
    struct nv_rs_dock_history *quiet;
    u32 *next, *buffer;
    u32 seq;
};

struct nv_rs_dock_feedback {
    struct nv_rs_dock_client *owner;
    struct nv_rs_pci *pci;
    int *error;
    u32 *sync, *acq, *wb, *done, hz;
    unsigned long retry, interval;
    bool trace;
    void *pending;
};

static struct nv_rs_dock_feedback nv_rs_dock_feedback(struct nv_rs_dock_queue *q, struct nv_rs_pci *pci)
{
    struct nv_rs_dock_stage *s = nv_rs_pci_usb_stage(pci);

    return (struct nv_rs_dock_feedback){ q->owner, pci, &s->binding.batch_error, &s->stats.sync, &s->stats.acq,
        &s->stats.wb, &s->stats.done, HZ, msecs_to_jiffies(DOCK_WRITEBACK_MS), msecs_to_jiffies(DOCK_GET_MS), usb_dock_trace, NULL };
}

static struct nv_rs_dock_completion nv_rs_dock_completion(struct nv_rs_dock_queue *q)
{
    return (struct nv_rs_dock_completion){ q->channels, &q->order, q->sem, q->wb, q->due,
        q->quiet, &q->quiet_next, q->wb_buffer, q->wb_seq };
}

extern bool nv_rs_usb_complete(struct nv_rs_dock_feedback *, struct nv_rs_dock_completion *, bool *, bool *, unsigned long);

struct nv_rs_dock_tracking {
    struct nv_rs_dock_sem *sem;
    struct nv_rs_dock_wb *wb;
    struct nv_rs_dock_gap *gaps;
    u32 *seq;
    u64 want;
    u32 op;
    u8 width, channel;
    u32 batch;
};

/* Each submission batch follows a new GP_PUT read, so CPU stores before
 * it can be new to a pin. Stamps of 0 mean none, so skip 0 on wrap. */
void nv_rs_dock_new_batch(struct nv_rs_dock_shadow *q)
{
    struct nv_rs_dock_queue *state = q->state;
    int i;

    if (++state->refresh_gen & 0xffff)
        return;
    for (i = 0; i < DOCK_WRITEBACKS; i++)
        state->wb[i].refreshed = 0;
    state->refresh_gen++;
}

extern void nv_rs_usb_track(struct nv_rs_dock_feedback *, struct nv_rs_dock_tracking *, u64, u64, int, bool, u64, u64, bool *);

int nv_rs_dock_sync_data(struct nv_rs_dock_client *owner, struct nv_rs_pci *pci, u64 va, u64 bytes, bool upload, bool *host_failure)
{
    return nv_rs_dock_sync_range(owner, pci, va, bytes, upload, host_failure);
}

u8 *nv_rs_dock_pin_buffer(u32 bytes)
{
    return kvmalloc(bytes, GFP_KERNEL_ACCOUNT);
}

static void nv_rs_dock_track_range(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, u64 va, u64 bytes, int dir, const char *what,
                                   const struct nv_rs_dock_mirror *pin, void *pending)
{
    struct nv_rs_dock_feedback io = nv_rs_dock_feedback(state, pci);
    struct nv_rs_dock_tracking fields = { state->sem, state->wb, state->gaps, &state->wb_seq,
        state->cur_want, state->cur_op, state->cur_want_len, state->cur_ch, state->refresh_gen };

    if (usb_dock_trace)
        pr_info("nvidia_rs: usb dock trace: channel %u %s %#llx +%#llx (%s%s%s%s), value %#llx/%u, operation %#x\n",
                state->cur_ch, what, va, bytes, dir & DOCK_READ ? "read " : "", dir & DOCK_WRITE ? "write " : "",
                dir & DOCK_SEM ? "release" : "", dir & DOCK_ACQ ? "acquire" : "", state->cur_want,
                state->cur_want_len, state->cur_op);
    io.pending = pending;
    nv_rs_usb_track(&io, &fields, va, bytes, dir, pin != NULL, pin ? pin->token : 0,
                    pin ? pin->start_page << DOCK_PAGE_SHIFT : 0, &nv_rs_pci_usb_stage(pci)->binding.client_rejected);
}

void nv_rs_dock_range(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, u64 va, u64 bytes, int dir, const char *what, void *pending)
{
    nv_rs_dock_track_range(state, pci, va, bytes, dir, what, NULL, pending);
}

void nv_rs_dock_free_buffer(u8 *ptr) { kvfree(ptr); }

void nv_rs_dock_trace_late(const struct nv_rs_dock_wb *s)
{
    pr_info("nvidia_rs: usb dock: range %#llx +%#x of channel %u changed on the GPU after its release: %*phN\n",
            s->va, s->bytes, s->ch, (int)s->bytes, s->last);
}

void nv_rs_dock_trace_release(const struct nv_rs_dock_sem *s)
{
    pr_info("nvidia_rs: usb dock trace: release %#llx of channel %u (seq %u) to host memory: %*phN\n",
            s->va, s->ch, s->seq, (int)s->bytes, s->last);
}

void nv_rs_dock_trace_refresh(u64 va, u32 bytes, u64 uploaded)
{
    pr_info("nvidia_rs: usb dock trace: live pin %#llx +%#x: %llu bytes of CPU stores to the GPU\n",
            va, bytes, uploaded);
}

void nv_rs_dock_timeout(struct nv_rs_pci *pci, u64 va, const struct nv_rs_dock_sem *s, const u32 *value,
                        u32 n, const struct nv_rs_dock_channel *c, bool acquire)
{
    if (acquire) {
        pr_info("nvidia_rs: usb dock: channel %u waited on %#llx for %#llx (operation %#x) for %u ms: GPU %*phN, GP_GET %u of %u\n",
                s->acq_ch, va, s->acq_want, s->op, DOCK_WRITEBACK_MS, (int)n, value, c->gp_get, c->forwarded_put);
    } else {
        pr_info("nvidia_rs: usb dock: semaphore %#llx of channel %u: GPU value %*phN, release of %#llx forwarded %u ms ago not seen (GP_GET %u of %u)\n",
                va, s->ch, (int)n, value, s->want, DOCK_WRITEBACK_MS, c->gp_get, c->forwarded_put);
        nv_rs_dock_fault_regs(pci, s->ch);
    }
}

static bool nv_rs_dock_writeback(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, bool *done, unsigned long started)
{
    struct nv_rs_dock_feedback io = nv_rs_dock_feedback(state, pci);
    struct nv_rs_dock_completion pass = nv_rs_dock_completion(state);

    return nv_rs_usb_complete(&io, &pass, done, &nv_rs_pci_usb_stage(pci)->binding.client_rejected, started);
}

void nv_rs_dock_pin_lock(void) { mutex_lock(&nv_rs_dock_mirror_lock); }
void nv_rs_dock_pin_unlock(void) { mutex_unlock(&nv_rs_dock_mirror_lock); }

bool nv_rs_dock_pin_writable(const struct nv_rs_dock_mirror *m)
{
    struct nv_rs_rmapi_alloc *a;
    bool track;

    mutex_lock(&nv_rs_rmapi_alloc_lock);
    a = nv_rs_rmapi_alloc_find(m->token);
    track = a && nv_rs_usb_pin_eligible(m, a->user_pinned, a->writable, a->external_dma, a->pinned_va);
    mutex_unlock(&nv_rs_rmapi_alloc_lock);
    return track;
}

bool nv_rs_dock_visit_pin(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, const struct nv_rs_dock_mirror *m)
{
    nv_rs_dock_track_range(state, pci, m->va, m->len, DOCK_WRITE, "mapped argument", m, NULL);
    return !nv_rs_pci_usb_stage(pci)->binding.batch_error;
}

void nv_rs_dock_table_pointer(struct nv_rs_dock_client *owner, u64 base, u32 bytes, u64 target)
{
    mutex_lock(&nv_rs_dock_mirror_lock);
    if (!nv_rs_usb_index_pin(owner, base, bytes, target, DOCK_PAGE_SHIFT))
        pr_info_ratelimited("nvidia_rs: usb dock: inline index full at table %#llx +%#x to %#llx, syncing all pins\n",
                            base, bytes, target);
    mutex_unlock(&nv_rs_dock_mirror_lock);
}

void nv_rs_dock_launch_pins(struct nv_rs_dock_queue *state, struct nv_rs_pci *pci, u64 argument)
{
    mutex_lock(&nv_rs_dock_mirror_lock);
    if (!nv_rs_pci_usb_stage(pci)->binding.batch_error)
        nv_rs_usb_launch_pins(state->owner, argument, DOCK_PAGE_SHIFT, state, pci);
    mutex_unlock(&nv_rs_dock_mirror_lock);
}

void nv_rs_dock_trace_inline(struct nv_rs_dock_queue *state, u32 index, u64 base, u32 word)
{
    if (usb_dock_trace)
        pr_info("nvidia_rs: usb dock trace: channel %u inline word %u to %#llx: %#x\n",
                state->cur_ch, index, base, word);
}

struct nv_rs_dock_port {
    struct nv_rs_dock_queue *state;
    struct nv_rs_pci *pci;
    struct nv_rs_dock_client *owner;
    u64 *want;
    u8 *len;
    u32 *op;
    int *error;
    void *pending;
};

/* Borrow Linux list entries and queue storage only under probe_lock. */
struct nv_rs_dock_view {
    struct nv_rs_pci *pci;
    struct nv_rs_dock_client *owner;
    u64 bar, base, bytes;
    u32 client, memory, count, capacity;
    bool doorbell, local;
    struct nv_rs_dock_pump *pump;
    struct nv_rs_rmapi_file *file;
    struct mm_struct *mm;
    u32 gpu;
    int owner_error, file_error;
    bool pending;
};

struct nv_rs_dock_storage {
    struct nv_rs_dock_channel *channels;
    struct nv_rs_dock_sem *sem;
    struct nv_rs_dock_wb *wb;
    struct nv_rs_dock_history *quiet;
    u32 *count;
    struct nv_rs_dock_retry *retry;
    u64 *comparison;
};

struct nv_rs_dock_shadow *nv_rs_dock_map_next(struct nv_rs_dock_shadow *prev)
{
    if (!prev)
        return list_first_entry_or_null(&nv_rs_dock_probe_maps, struct nv_rs_dock_shadow, probe_link);
    return list_is_last(&prev->probe_link, &nv_rs_dock_probe_maps) ? NULL : list_next_entry(prev, probe_link);
}

void nv_rs_dock_map_view(struct nv_rs_dock_shadow *q, struct nv_rs_dock_view *view, struct nv_rs_dock_storage *storage)
{
    struct nv_rs_dock_queue *s = q->state;

    *view = (struct nv_rs_dock_view){ q->pci, q->owner, q->bar_offset, q->mapping.offset, q->mapping.bytes,
        q->mapping.client, q->mapping.memory, q->count, s ? s->capacity : 0, q->doorbell, q->mm == current->mm,
        q->pump, q->context, q->mm, q->owner ? q->owner->gpu_id : 0, q->owner ? q->owner->error : 0,
        q->context ? READ_ONCE(q->context->dock_error) : 0, s && s->poll_due };
    if (s)
        *storage = (struct nv_rs_dock_storage){ s->channels, s->sem, s->wb, s->quiet, &q->count, &s->rm_retry, &s->comparison };
}

int nv_rs_dock_map_reserve(struct nv_rs_dock_shadow *q, u32 entries, u32 bytes)
{
    u32 *segment = kvmalloc(bytes, GFP_KERNEL_ACCOUNT | __GFP_ZERO);

    if (!segment)
        return -ENOMEM;
    if (!q->state) {
        q->state = kvzalloc(sizeof(*q->state), GFP_KERNEL_ACCOUNT);
        if (!q->state) {
            kvfree(segment);
            return -ENOMEM;
        }
        q->state->owner = q->owner;
    }
    kvfree(q->state->segment);
    q->state->segment = segment;
    q->state->capacity = entries;
    return 0;
}

void nv_rs_dock_channel_trace(u32 event, u32 slot, u32 object, u32 token, u64 ring, u32 entries, u64 userd)
{
    if (!usb_dock_trace)
        return;
    if (!event)
        pr_info("nvidia_rs: usb dock: allocated slot %u object %#x ring %#llx entries %u USERD %#llx\n",
                slot, object, ring, entries, userd);
    else if (event == 1)
        pr_info("nvidia_rs: usb dock: registered slot %u object %#x token %#x\n", slot, object, token);
    else
        pr_info("nvidia_rs: usb dock: retired slot %u object %#x\n", slot, object);
}

extern int nv_rs_usb_reply(u32, const void *, size_t, const void *, size_t, u32, bool, bool);

void nv_rs_dock_registry_lock(void)
{
    mutex_lock(&nv_rs_dock_probe_lock);
}

void nv_rs_dock_registry_unlock(void)
{
    mutex_unlock(&nv_rs_dock_probe_lock);
}

void nv_rs_dock_reply_trace(u32 cmd, u32 size, const u8 *top)
{
    u32 w[16] = { 0 };
    memcpy(w, top, min_t(size_t, size, sizeof(w)));
    pr_info("nvidia_rs: usb dock trace: esc 0x%x size 0x%x pid %d %s: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
            cmd, size, task_pid_nr(current), current->comm,
            w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9], w[10], w[11], w[12], w[13], w[14], w[15]);
}

static int nv_rs_dock_channel_reply(u32 cmd, const u32 *w, size_t size, const u32 *p, size_t len)
{
    bool enabled = nv_rs_dock_probe_enabled();
    int rc;

    if (!enabled && !usb_dock_trace)
        return 0;
    rc = nv_rs_usb_reply(cmd, w, size, p, len, DOCK_SYNC_MAX, enabled, usb_dock_trace);
    if (rc)
        pr_err("nvidia_rs: usb dock: reply rejected for client %#x cmd %#x (%d)\n", w[0], cmd, rc);
    return rc;
}

/* The pump owns the channel state. These callbacks access Linux mappings,
 * timed PCI transfers and trace output under the caller's existing locks. */
struct nv_rs_dock_submit {
    struct nv_rs_dock_shadow *queue, *bell;
    struct nv_rs_dock_stage *stage;
    struct nv_rs_dock_mirror mirror;
    u64 kick_ns;
};

unsigned long nv_rs_dock_ticks(void) { return jiffies; }

u32 nv_rs_dock_shadow_word(struct nv_rs_dock_shadow *queue, u32 offset)
{
    return nv_rs_dock_probe_read(queue, offset);
}

void nv_rs_dock_shadow_store(struct nv_rs_dock_submit *io, u32 offset, u32 value)
{
    nv_rs_dock_write(io->queue, offset, value);
}

int nv_rs_dock_lookup_entry(struct nv_rs_dock_submit *io, u64 va, u64 bytes)
{
    return nv_rs_dock_mirror_lookup(io->queue->owner, va, bytes, &io->mirror);
}

int nv_rs_dock_upload_entry(struct nv_rs_dock_submit *io, u64 va, u32 bytes, u32 *segment)
{
    return nv_rs_dock_sync(io->queue->owner, io->queue->pci, va, bytes, true, segment, &io->mirror);
}

int nv_rs_dock_submit_flush(struct nv_rs_dock_submit *io)
{
    int rc = nv_rs_dock_flush(io->queue->pci);

    io->kick_ns = ktime_get_ns();
    return rc;
}

bool nv_rs_dock_submit_bases(struct nv_rs_dock_submit *io, u64 *queue, u64 *bell)
{
    if (!nv_rs_usb_generic()) return false;
    if (nv_rs_usb_postlude()) io->kick_ns = ktime_get_ns();
    *queue = io->queue->bar_offset;
    *bell = io->bell->bar_offset + DOCK_PROBE_DOORBELL;
    return true;
}

int nv_rs_dock_submit_list(struct nv_rs_dock_submit *io, void *ctx, int (*run)(void *, void *))
{
    return nv_rs_pci_usb_queue(io->queue->pci, ctx, run);
}

int nv_rs_dock_submit_ring(struct nv_rs_dock_submit *io, u64 offset, const u32 *words, u32 bytes)
{
    return nv_rs_pci_usb_vram_write(io->queue->pci, io->queue->bar_offset + offset, (const u8 *)words, bytes);
}

int nv_rs_dock_submit_put(struct nv_rs_dock_submit *io, u64 offset, u32 put)
{
    return nv_rs_pci_usb_bar_rw32(io->queue->pci, 1, io->queue->bar_offset + offset, &put, true);
}

int nv_rs_dock_submit_token(struct nv_rs_dock_submit *io, u32 token)
{
    return nv_rs_pci_write32_unless_suspend_revoked(io->queue->pci, io->bell->bar_offset + DOCK_PROBE_DOORBELL, token);
}

int nv_rs_dock_submit_get(struct nv_rs_dock_submit *io, u64 offset, u32 *get)
{
    return nv_rs_dock_read_get(io->queue->pci, io->queue->bar_offset + offset, get);
}

void nv_rs_dock_submit_profile(struct nv_rs_dock_submit *io, u32 token, u32 count, u32 put, int rc)
{
    io->stage->stats.kick[0]++;
    io->stage->stats.kick[1] += count;
    io->stage->stats.kick[2] += ktime_get_ns() - io->kick_ns;
    if (usb_dock_trace && !rc)
        pr_info("nvidia_rs: usb dock: channel %u token %#x: %u entries forwarded, GP_PUT %u\n",
                io->queue->state->cur_ch, token, count, put);
}

void nv_rs_dock_trace_entry(struct nv_rs_dock_submit *io, u32 i, u64 va, u32 words, u32 lo, u32 hi)
{
    pr_info("nvidia_rs: usb dock trace: channel %u entry %u: %#llx, %u words, entry words %#x %#x\n",
            io->queue->state->cur_ch, i, va, words, lo, hi);
}

void nv_rs_dock_trace_words(struct nv_rs_dock_submit *io, u32 i, u64 va, u32 words, const u32 *seg)
{
    unsigned int k = io->queue->state->cur_ch;

    if (!seg) {
        pr_info("nvidia_rs: usb dock trace: channel %u pushbuffer %#llx +%u words has no mirror\n", k, va, words);
        return;
    }
    pr_info("nvidia_rs: usb dock trace: channel %u entry %u words %*ph\n", k, i, (int)min(words * 4, 64u), seg);
    if (words > 16)
        pr_info("nvidia_rs: usb dock trace: channel %u entry %u words from 16: %*ph\n", k, i,
                (int)min(words * 4 - 64, 64u), seg + 16);
}

void nv_rs_dock_conflict(u32 index, u64 va, u64 bytes, u64 arg, bool all)
{
    pr_err("nvidia_rs: usb dock: peer timeout entry %u range %#llx +%#llx argument %#llx full %u\n",
           index, va, bytes, arg, all);
}

void nv_rs_dock_method_log(u32 ch, u32 entry, u32 offset, u32 method, u32 value)
{
    pr_info("nvidia_rs: usb dock: channel %u entry %u word %u method %#x value %#x\n",
            ch, entry, offset, method, value);
}

void nv_rs_dock_stopped(struct nv_rs_dock_submit *io)
{
    nv_rs_dock_fault_regs(io->queue->pci, io->queue->state->cur_ch);
}

void nv_rs_dock_report_entry(struct nv_rs_dock_submit *io, u32 get, u32 index, u64 va, u32 words, int rc,
                             const u32 *preview, u32 len)
{
    pr_info("nvidia_rs: usb dock: channel %u stalled at GP_GET %u: entry %u pushbuffer %#llx, %u words (%d)%s%*ph\n",
            io->queue->state->cur_ch, get, index, va, words, rc, rc ? "" : ": ", (int)len, preview);
}

void nv_rs_dock_report_payload(bool high, u32 value)
{
    pr_info("nvidia_rs: usb dock:   semaphore payload %s %#x\n", high ? "hi" : "lo", value);
}

void nv_rs_dock_host_execution(u32 ch, u32 entry, u32 word, u64 address, u64 payload, u32 execute)
{
    pr_info("nvidia_rs: usb dock: channel %u entry %u word %u host push semaphore %#llx payload %#llx execute %#x\n",
            ch, entry, word, address, payload, execute);
}

void nv_rs_dock_report_execution(u64 va, u32 value, u32 op, const u32 *h, const u32 *g, int hr, int gr)
{
    pr_info("nvidia_rs: usb dock:   semaphore %#llx execute %#x (operation %u): host %#x %#x (%d), GPU %#x %#x (%d)\n",
            va, value, op, h[0], h[1], hr, g[0], g[1], gr);
}

u32 *nv_rs_dock_diff_buffer(u32 bytes)
{
    return kvzalloc(bytes, GFP_KERNEL);
}

void nv_rs_dock_diff(u64 va, u32 host, u32 gpu)
{
    pr_info("nvidia_rs: usb dock compare: %#llx host %08x GPU %08x\n", va, host, gpu);
}

void nv_rs_dock_note_replaced(u64 off, u64 bytes, u64 count, u64 total)
{
    pr_info_ratelimited("nvidia_rs: usb dock: copy to host at allocation offset %#llx +%#llx replaced %llu CPU-changed bytes (%llu in all)\n",
                        off, bytes, count, total);
}

void nv_rs_dock_note_image(u64 va, u32 bytes, u64 count, u64 total)
{
    pr_info_ratelimited("nvidia_rs: usb dock: pushbuffer %#llx +%#x: %llu bytes of pin images were behind the GPU (%llu in all)\n",
                        va, bytes, count, total);
}

void nv_rs_dock_diff_result(u64 va, u64 bytes, u64 count, int rc)
{
    pr_info("nvidia_rs: usb dock compare: mirror %#llx +%#llx: %llu words differ (rc %d)\n", va, bytes, count, rc);
}

extern int nv_rs_usb_pump(struct nv_rs_dock_submit *, struct nv_rs_dock_shadow *, struct nv_rs_dock_port *, struct nv_rs_dock_channel *,
                          u32, u32 *, u32, u32, u8 *, const struct nv_rs_dock_sem *, const struct nv_rs_dock_wb *,
                          const int *, bool *, bool *, u8 *, u32, unsigned long, unsigned long, bool, bool, bool,
                          const u32 *, struct nv_rs_dock_sample *);

static void nv_rs_dock_pump_locked(struct nv_rs_dock_shadow *bell, struct nv_rs_dock_shadow *queue)
{
    struct nv_rs_dock_queue *state = queue->state;
    struct nv_rs_dock_stage *stage = nv_rs_pci_usb_stage(queue->pci);
    struct nv_rs_dock_port port = { state, queue->pci, state->owner, &state->cur_want, &state->cur_want_len, &state->cur_op, &stage->binding.batch_error, NULL };
    struct nv_rs_dock_submit io = { .queue = queue, .bell = bell, .stage = stage };

    stage->binding.batch_error = nv_rs_usb_pump(&io, queue, &port, state->channels, queue->count, state->segment,
                                        DOCK_SYNC_MAX / sizeof(u32), state->capacity, &state->cur_ch, state->sem, state->wb,
                                        &stage->binding.batch_error, &stage->binding.client_rejected, &state->get_due, &state->resume_channel, HZ,
                                        msecs_to_jiffies(DOCK_GET_MS), msecs_to_jiffies(DOCK_WRITEBACK_MS),
                                        READ_ONCE(usb_dock_sync_pins), usb_dock_trace, bell != NULL,
                                        &state->wb_seq, &state->order.sample);
    if (stage->binding.batch_error)
        pr_err("nvidia_rs: usb dock: channel %u submission failed (%d)\n", state->cur_ch, stage->binding.batch_error);
}

struct nv_rs_dock_bell {
    struct mm_struct *mm;
    unsigned long start;
    struct page *page;
};

void nv_rs_dock_pin_bell(struct nv_rs_dock_shadow *s, struct nv_rs_dock_bell *out)
{
    xchg(&s->rung, false);
    mmgrab(s->mm);
    *out = (struct nv_rs_dock_bell){ s->mm, s->bell_start, nv_rs_dock_first_page(s) };
    get_page(out->page);
}

void nv_rs_dock_unmap_bell(const struct nv_rs_dock_bell *bell)
{
    struct vm_area_struct *vma;

    if (mmget_not_zero(bell->mm)) {
        mmap_read_lock(bell->mm);
        vma = vma_lookup(bell->mm, bell->start);
        if (vma && vma->vm_ops == &nv_rs_dock_bell_vm_ops &&
            vma->vm_private_data &&
            nv_rs_dock_first_page((struct nv_rs_dock_shadow *)vma->vm_private_data) == bell->page)
            zap_vma_ptes(vma, vma->vm_start, vma->vm_end - vma->vm_start);
        mmap_read_unlock(bell->mm);
        mmput(bell->mm);
    }
    put_page(bell->page);
    mmdrop(bell->mm);
}

extern u64 nv_rs_usb_rearm(struct nv_rs_dock_pump *, const u64 *, unsigned long *);

static u64 nv_rs_dock_bell_rearm(struct nv_rs_dock_pump *pump)
{
    return nv_rs_usb_rearm(pump, &pump->generation, &pump->cursor);
}

/* The pump runs when a doorbell write faults (and at libcuda's service-interrupt poll). It forwards new
 * GPFIFO entries, then looks at the semaphores the forwarded work releases. While one is open it runs
 * again on the next tick: the dock does not deliver the engines' interrupts, so completion is seen by
 * reading the semaphore on the GPU side. Each release copied back posts a non-stall event, which wakes a
 * client that waits for the engine interrupt. */

/* The worker holds probe_lock, and every VMA pins its file through close. */
void nv_rs_dock_wake_file(struct nv_rs_dock_shadow *map, int rc)
{
    struct nv_rs_rmapi_file *ctx = map->context;

    mutex_lock(&nv_rs_dock_mirror_lock);
    WRITE_ONCE(ctx->dock_error, nv_rs_usb_client_failure(&map->owner->error, rc));
    mutex_unlock(&nv_rs_dock_mirror_lock);
    wake_up_interruptible_poll(&ctx->wait, EPOLLERR);
}

struct nv_rs_dock_work {
    u32 *busy;
    struct nv_rs_dock_binding *binding;
    unsigned long timeout;
    u64 start, submitted;
};

static struct nv_rs_dock_work nv_rs_dock_work(struct nv_rs_dock_stage *s)
{
    return (struct nv_rs_dock_work){ &s->busy, &s->binding,
                                    msecs_to_jiffies(DOCK_WRITEBACK_MS), 0, 0 };
}

bool nv_rs_dock_try_rm(u32 *busy)
{
    if (mutex_trylock(&nv_rs_rmapi_lock))
        return true;
    (*busy)++;
    return false;
}

bool nv_rs_dock_work_forward(struct nv_rs_dock_shadow *q, struct nv_rs_dock_shadow *bell, u64 *start, u64 *submitted)
{
    *start = ktime_get_ns();
    nv_rs_dock_pump_locked(bell, q);
    *submitted = ktime_get_ns();
    return q->state->get_due;
}

bool nv_rs_dock_work_copy(struct nv_rs_dock_shadow *q, unsigned long started, bool *done)
{
    return nv_rs_dock_writeback(q->state, q->pci, done, started);
}

void nv_rs_dock_work_finish(struct nv_rs_dock_shadow *q, u64 start, u64 submitted, bool open)
{
    struct nv_rs_dock_stage *stage = nv_rs_pci_usb_stage(q->pci);

    nv_rs_dock_flush(q->pci);
    mutex_unlock(&nv_rs_rmapi_lock);
    q->state->poll_due = open;
    stage->stats.fwd_ns += submitted - start;
    stage->stats.wb_ns += ktime_get_ns() - submitted;
    stage->stats.runs++;
}

extern bool nv_rs_usb_worker(struct nv_rs_dock_work *, struct nv_rs_dock_pump *, bool *);
extern int nv_rs_usb_stop(struct nv_rs_dock_binding *, struct nv_rs_pci *, bool);

static void nv_rs_dock_stop(struct nv_rs_pci *pci, bool removed)
{
    int rc = nv_rs_usb_stop(&nv_rs_pci_usb_stage(pci)->binding, pci, removed);

    if (rc)
        pr_err("nvidia_rs: usb dock: pump stopped with transfer error %d\n", rc);
}

/* Removal can happen while all clients are asleep. Drain an active
 * pass and wake every mapping before RM teardown. Keep the work slot
 * reserved until last close, since doorbell VMAs still refer to it. */
static void nv_rs_dock_disconnect(struct nv_rs_pci *pci)
{
    struct nv_rs_dock_pump *pump;

    mutex_lock(&nv_rs_dock_probe_lock);
    nv_rs_dock_stop(pci, true);
    pump = nv_rs_dock_pump_slot(pci);
    if (pump && pump->pci == pci)
        nv_rs_dock_pump_cancel(pump);
    mutex_unlock(&nv_rs_dock_probe_lock);
}

static void nv_rs_dock_pump_work_fn(struct work_struct *work)
{
    struct nv_rs_dock_pump *pump = container_of(to_delayed_work(work), struct nv_rs_dock_pump, work);
    struct nv_rs_dock_work pass;
    struct nv_rs_dock_stage *stage;
    struct nv_rs_dock_stats stats = {0};
    u32 gpu_id, copies = 0, busy = 0;
    bool open = false, done = false;
    u64 generation = nv_rs_dock_bell_rearm(pump);

    mutex_lock(&nv_rs_dock_probe_lock);
    if (!pump->pci || generation != pump->generation) {
        mutex_unlock(&nv_rs_dock_probe_lock);
        return;
    }
    gpu_id = pump->gpu_id;
    stage = nv_rs_pci_usb_stage(pump->pci);
    pass = nv_rs_dock_work(stage);
    open = nv_rs_usb_worker(&pass, pump, &done);
    nv_rs_dock_stop(pump->pci, false);
    if (usb_dock_trace) {
        stats = stage->stats;
        copies = stage->copies;
        busy = stage->busy;
    }
    if (open)
        schedule_delayed_work(&pump->work, 1);
    mutex_unlock(&nv_rs_dock_probe_lock);
    if (stats.runs) {
        pr_info_ratelimited("nvidia_rs: usb dock: pump (synced to GPU, copied back, releases, host releases forwarded, not followed, through SRAM, lock busy) %u %u %u %u %u %u %u\n",
                            stats.sync, stats.wb, stats.done, stats.acq,
                            stats.skip, copies, busy);
        pr_info_ratelimited("nvidia_rs: usb dock: pump profile (runs; forwarding, copy-back and release checks ms; BAR1 writes, KiB, ms; BAR1 reads, KiB, ms) %llu; %llu %llu; %llu %llu %llu; %llu %llu %llu\n",
                            stats.runs, stats.fwd_ns / 1000000, stats.wb_ns / 1000000,
                            stats.bar[0][0], stats.bar[0][1] >> 10,
                            stats.bar[0][2] / 1000000, stats.bar[1][0],
                            stats.bar[1][1] >> 10, stats.bar[1][2] / 1000000);
        pr_info_ratelimited("nvidia_rs: usb dock: pump profile (kicks, entries, ms; GP_GET reads, ms) %llu %llu %llu; %llu %llu\n",
                            stats.kick[0], stats.kick[1], stats.kick[2] / 1000000,
                            stats.get[0], stats.get[1] / 1000000);
    }
    if (done)
        nv_rs_rmapi_fast_post_nonstall(gpu_id, ~0U);
}

struct nv_rs_dock_poll_route {
    struct nv_rs_dock_pump *pump;
    u32 client;
    int error;
    bool rung, local, doorbell;
};

void nv_rs_dock_poll_view(struct nv_rs_dock_shadow *map, struct nv_rs_dock_poll_route *route)
{
    *route = (struct nv_rs_dock_poll_route){ map->pump, map->mapping.client,
        map->context ? READ_ONCE(map->context->dock_error) : 0, READ_ONCE(map->rung),
        map->mm == current->mm, map->doorbell };
}

void nv_rs_dock_schedule_map(struct nv_rs_dock_shadow *map)
{
    mod_delayed_work(system_wq, &map->pump->work, 0);
}

extern int nv_rs_usb_poll_routes(u32 client);

int nv_rs_dock_probe_submit(u32 client)
{
    int rc;

    if (!nv_rs_dock_probe_enabled())
        return 0;
    mutex_lock(&nv_rs_dock_routes_lock);
    rc = nv_rs_usb_poll_routes(client);
    mutex_unlock(&nv_rs_dock_routes_lock);
    return rc;
}

static __poll_t nv_rs_rmapi_poll(struct file *file, poll_table *wait)
{
    struct nv_rs_rmapi_file *context = file->private_data;
    if (!(file->f_flags & O_NONBLOCK) && wait) {
        poll_wait(file, &context->wait, wait);
        /* Order waitqueue insertion before the lock-free pending check below on all kernels
         * (Linux v6.0..v6.12 poll_wait lacks a full barrier before upstream cacd9ae4bf80). */
        smp_mb();
    }
    if (READ_ONCE(context->dock_error))
        return EPOLLERR;
    /* Fast-skip atomic LOCK BTR when no dataless event is pending (memory-ordered after poll_wait). */
    if (!test_bit(0, &context->events))
        return 0;
    /* Report a posted dataless event once, matching stock `nvidia_poll`. */
    if (test_and_clear_bit(0, &context->events))
        return EPOLLPRI | EPOLLIN;
    return 0;
}
