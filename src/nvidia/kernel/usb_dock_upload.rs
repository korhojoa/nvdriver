//! Inline upload references belong to one client. The adapter holds the
//! mirror lock from lookup until the last returned address is consumed.
//! Keep old edges across overwrites because earlier work can still be queued.

const LIMIT: usize = 32768;
const BUCKETS: usize = 4096;
const VISITS: usize = 128;
// Allow a dense source and other ranges to coexist in a bounded chain.
const CHAIN: usize = VISITS * 8;

// Each pointer occupies a slot on every page of the source. Keep a
// large table from exhausting the index for unrelated small arrays.
// Collapsing a source retains its exact range and highest target.
fn source_limit(bytes: u32) -> usize {
    let pages = bytes.div_ceil(4096).max(1) as usize;
    (VISITS / pages).max(1)
}
// Valid targets have at most 49 bits. A tagged edge retains the maximum
// discarded target for exactly one source, even after a target unmap.
const DISCARDED: u64 = 1 << 63;

#[derive(Clone, Copy)]
struct Edge {
    base: u64,
    target: u64,
    bytes: u32,
    next: u32,
}

// Conservatively cover all discarded sources, including later additions.
// A valid upload has a nonzero, nonwrapping exclusive end.
#[derive(Clone, Copy)]
struct UploadSpan {
    start: u64,
    end: u64,
    highest_target: u64,
}

impl UploadSpan {
    fn include_upload(&mut self, base: u64, bytes: u32, target: u64) {
        self.highest_target = self.highest_target.max(target & !DISCARDED);
        if self.end == 0 || base < self.start {
            self.start = base;
        }
        self.end = self.end.max(base + u64::from(bytes));
    }
}

/// Zeroed, aligned kernel allocation. Slot zero terminates a chain.
#[derive(Clone, Copy)]
pub struct Uploads {
    edges: [Edge; LIMIT + 1],
    heads: [u32; BUCKETS],
    overflow: [UploadSpan; BUCKETS],
    pending: [u64; VISITS],
    used: u32,
    free: u32,
    lowest_source: u64,
}

fn upload_bucket(page: u64) -> usize {
    (page ^ (page >> 12) ^ (page >> 24)) as usize % BUCKETS
}

impl Uploads {
    fn recycle(&mut self, slot: u32) {
        self.edges[slot as usize].next = self.free;
        self.free = slot;
    }

    // An incomplete bucket must stay conservative until this client
    // retires. Its old edges are now redundant. Reuse those slots for
    // unrelated pages instead of disabling indexing across the client.
    fn saturate(&mut self, bucket: usize, base: u64, bytes: u32, target: u64) {
        self.overflow[bucket].include_upload(base, bytes, target);
        let mut slot = core::mem::take(&mut self.heads[bucket]);
        while slot != 0 {
            let edge = &self.edges[slot as usize];
            self.overflow[bucket].include_upload(edge.base, edge.bytes, edge.target);
            let next = edge.next;
            self.recycle(slot);
            slot = next;
        }
    }

    fn collapse_source(&mut self, bucket: usize, base: u64, bytes: u32, mut target: u64) {
        let mut slot = self.heads[bucket];
        let mut keep = 0;
        while slot != 0 {
            let edge = self.edges[slot as usize];
            if edge.base == base && edge.bytes == bytes {
                target = target.max(edge.target);
                self.recycle(slot);
            } else {
                self.edges[slot as usize].next = keep;
                keep = slot;
            }
            slot = edge.next;
        }
        // The matching slots were just returned to the free list.
        let marker = self.free;
        self.free = self.edges[marker as usize].next;
        self.edges[marker as usize] = Edge {
            base,
            bytes,
            target: target | DISCARDED,
            next: keep,
        };
        self.heads[bucket] = marker;
    }

    fn add_page(&mut self, bucket: usize, base: u64, bytes: u32, target: u64) {
        // used is a high-water mark. Keep the lower bound across unmaps and
        // slot recycling, including sources now represented only by a span.
        if self.used == 0 || base < self.lowest_source {
            self.lowest_source = base;
        }

        if self.overflow[bucket].end != 0 {
            self.overflow[bucket].include_upload(base, bytes, target);
            return;
        }
        let head = self.heads[bucket];
        let mut slot = head;
        let mut matches = 0;
        for _ in 0..CHAIN {
            if slot == 0 {
                if matches >= source_limit(bytes) {
                    break;
                }
                let fresh = if self.free != 0 {
                    let free = self.free;
                    self.free = self.edges[free as usize].next;
                    free
                } else {
                    if self.used as usize == LIMIT {
                        self.saturate(bucket, base, bytes, target);
                        return;
                    }
                    self.used += 1;
                    self.used
                };
                self.edges[fresh as usize] = Edge {
                    base,
                    bytes,
                    target,
                    next: head,
                };
                self.heads[bucket] = fresh;
                return;
            }
            let edge = &mut self.edges[slot as usize];
            if edge.base == base && edge.bytes == bytes {
                if edge.target & DISCARDED != 0 {
                    edge.target = edge.target.max(target | DISCARDED);
                    return;
                }
                if edge.target == target {
                    return;
                }
                matches += 1;
            }
            slot = edge.next;
        }
        if matches >= source_limit(bytes) {
            self.collapse_source(bucket, base, bytes, target);
        } else {
            self.saturate(bucket, base, bytes, target);
        }
    }
}

pub(super) fn upload_valid(base: u64, bytes: u32, target: u64) -> bool {
    bytes != 0 && base.checked_add(u64::from(bytes)).is_some() && target != 0 && target >> 49 == 0
}

fn upload_pages(base: u64, bytes: u32, shift: u32) -> Option<core::ops::RangeInclusive<u64>> {
    let end = base.checked_add(u64::from(bytes))?.checked_sub(1)?;
    let first = base.checked_shr(shift)?;
    let last = end.checked_shr(shift)?;
    (last.checked_sub(first)? < VISITS as u64).then_some(first..=last)
}

/// Index every page so an argument can refer to an interior byte.
pub(super) fn upload_add(
    index: &mut Uploads,
    base: u64,
    bytes: u32,
    target: u64,
    shift: u32,
) -> bool {
    if !upload_valid(base, bytes, target) {
        return true;
    }
    let Some(pages) = upload_pages(base, bytes, shift) else {
        return false;
    };
    for page in pages {
        index.add_page(upload_bucket(page), base, bytes, target);
    }
    true
}

/// Unlink dead targets so repeated pin/unpin cycles cannot consume all slots.
pub(super) fn upload_forget(index: &mut Uploads, start: u64, end: u64) {
    for bucket in 0..BUCKETS {
        let mut prev = 0;
        let mut slot = index.heads[bucket];
        while slot != 0 {
            let edge = &index.edges[slot as usize];
            let next = edge.next;
            if edge.target & DISCARDED == 0 && (start..end).contains(&edge.target) {
                if prev == 0 {
                    index.heads[bucket] = next;
                } else {
                    index.edges[prev as usize].next = next;
                }
                index.recycle(slot);
            } else {
                prev = slot;
            }
            slot = next;
        }
    }
}

// Keep speculative edges out of the live graph. A table written in
// this kick can refer to a committed table and vice versa. Use the same
// traversal budget for both sources, counting only matching sources.
pub(super) struct Pending {
    // The argument itself consumes one visit. Fit in one 4 KiB page.
    edges: [Edge; VISITS - 1],
    used: usize,
    pending: [u64; VISITS],
}

const _: () = assert!(core::mem::size_of::<Pending>() <= 4096);

impl Pending {
    pub(super) fn stage_target(&mut self, base: u64, bytes: u32, target: u64, shift: u32) -> bool {
        let Some(pages) = upload_pages(base, bytes, shift) else {
            return false;
        };
        for page in pages {
            let bucket = upload_bucket(page) as u32;
            if self.edges[..self.used].iter().any(|e| {
                e.next == bucket && e.base == base && e.bytes == bytes && e.target == target
            }) {
                continue;
            }
            // A multi-page source can collapse before the staging page
            // fills, even with no live index. Replay before that happens.
            if self.used >= source_limit(bytes) {
                return false;
            }
            let Some(edge) = self.edges.get_mut(self.used) else {
                return false;
            };
            *edge = Edge {
                base,
                bytes,
                target,
                next: bucket,
            };
            self.used += 1;
        }
        true
    }

    // Each pending edge already records its page bucket. Replay it in
    // insertion order, including any pages staged before the spill.
    pub(super) fn replay_into(&self, index: &mut Uploads) {
        for edge in &self.edges[..self.used] {
            index.add_page(edge.next as usize, edge.base, edge.bytes, edge.target);
        }
    }

    // Replay before selection if committing could collapse a source or
    // exhaust storage. The normal combined walk cannot simulate either.
    pub(super) fn needs_replay(&self, live: &Uploads) -> bool {
        if live.used as usize + self.used > LIMIT {
            return true;
        }
        self.edges[..self.used].iter().any(|e| {
            let bucket = e.next as usize;
            if live.overflow[bucket].end != 0 {
                return true;
            }
            let mut slot = live.heads[bucket];
            for _ in self.used..source_limit(e.bytes) {
                if slot == 0 {
                    return false;
                }
                let edge = &live.edges[slot as usize];
                if edge.target & DISCARDED != 0 && edge.base == e.base && edge.bytes == e.bytes {
                    return true;
                }
                slot = edge.next;
            }
            slot != 0
        })
    }

    pub(super) fn resolve_pending(
        &mut self,
        live: Option<&Uploads>,
        argument: u64,
        shift: u32,
        lowest_pin: u64,
    ) -> Option<&[u64]> {
        let staged = &self.edges[..self.used];
        let floor = staged.iter().fold(lowest_pin, |low, e| low.min(e.base));
        resolve_targets(
            live.map(|u| (&u.edges[..], &u.heads, &u.overflow)),
            staged,
            &mut self.pending,
            argument,
            shift,
            live.map_or(floor, |u| floor.min(u.lowest_source)),
        )
    }
}

/// Return None to select all writable pins when the graph exceeds the budget.
/// Deduplication bounds cycles and works in either upload order.
pub(super) fn upload_targets(
    index: &mut Uploads,
    argument: u64,
    shift: u32,
    lowest_pin: u64,
) -> Option<&[u64]> {
    resolve_targets(
        Some((&index.edges, &index.heads, &index.overflow)),
        &[],
        &mut index.pending,
        argument,
        shift,
        lowest_pin.min(index.lowest_source),
    )
}

type Graph<'a> = (&'a [Edge], &'a [u32; BUCKETS], &'a [UploadSpan; BUCKETS]);
fn resolve_targets<'a>(
    live: Option<Graph<'_>>,
    staged: &[Edge],
    pending: &'a mut [u64; VISITS],
    argument: u64,
    shift: u32,
    floor: u64,
) -> Option<&'a [u64]> {
    if shift >= 64 || argument == 0 {
        return None;
    }
    pending[0] = argument;
    let mut count = 1;
    let mut pos = 0;
    let mut visits = 0;
    while pos < count {
        let va = pending[pos];
        pos += 1;
        let bucket = upload_bucket(va >> shift);
        if live.is_some_and(|(_, _, overflow)| {
            let span = &overflow[bucket];
            span.highest_target >= floor && (span.start..span.end).contains(&va)
        }) {
            return None;
        }
        let mut slot = live.map_or(0, |(_, heads, _)| heads[bucket]);
        let committed = core::iter::from_fn(|| {
            if slot == 0 {
                return None;
            }
            let edge = &live?.0[slot as usize];
            slot = edge.next;
            Some(edge)
        });
        for edge in committed.chain(staged.iter().filter(|e| e.next as usize == bucket)) {
            // Each lookup scans at most CHAIN live and VISITS - 1
            // staged entries. Collisions consume no dependency budget.
            // Below every mirror and every upload source this value can
            // neither name a pin nor lead to one. Filter only at lookup:
            // a later low mapping or table must make it reachable again.
            if edge.target & !DISCARDED < floor
                || va < edge.base
                || va - edge.base >= u64::from(edge.bytes)
            {
                continue;
            }
            if edge.target & DISCARDED != 0 {
                return None;
            }
            visits += 1;
            if visits > VISITS {
                return None;
            }
            if pending[..count].contains(&edge.target) {
                continue;
            }
            if count == VISITS {
                return None;
            }
            pending[count] = edge.target;
            count += 1;
        }
    }
    Some(&pending[..count])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn large_tables_leave_room_for_the_observed_small_pointer_array() {
        let mut u = unsafe { Box::<Uploads>::new_zeroed().assume_init() };
        let table = 0x7de4467600;
        let dense = 0x7ddd6b0300;
        let floor = 0x200400000;
        for i in 0..98 {
            assert!(upload_add(&mut u, table, 784, 0x7dc8c8b000 + i * 256, 12));
        }
        let bytes = 61440;
        for i in 0..=source_limit(bytes) {
            assert!(upload_add(&mut u, dense, bytes, floor + i as u64, 12));
        }
        assert!(upload_targets(&mut u, dense, 12, floor).is_none());
        assert_eq!(upload_targets(&mut u, table, 12, floor).unwrap().len(), 99);
    }

    #[test]
    fn unrelated_upload_survives_dense_collision() {
        // inference6.log recorded the bounds and floor, not the individual
        // uploads. Model a multi-page source ending at that upper bound.
        let small = 0x7f4e007e80;
        let large = 0x7f65027000;
        let bytes = 0x35e00 - 0x27000;
        let inside = large + 0x5000;
        let floor = 0x200400000;
        assert_eq!(upload_bucket(small >> 12), upload_bucket(inside >> 12));
        for first in [false, true] {
            let mut u = unsafe { Box::<Uploads>::new_zeroed().assume_init() };
            let mut staged = unsafe { Box::<Pending>::new_zeroed().assume_init() };
            if first {
                assert!(upload_add(&mut u, small, 16, floor, 12));
            }
            for i in 1..=VISITS + 1 {
                assert!(upload_add(&mut u, large, bytes, floor + i as u64, 12));
            }
            assert!(staged.stage_target(small, 16, floor, 12));
            let expected = Some(&[small, floor][..]);
            assert_eq!(staged.resolve_pending(Some(&u), small, 12, floor), expected);
            assert_eq!(staged.resolve_pending(Some(&u), inside, 12, floor), None);
            staged.replay_into(&mut u);
            assert_eq!(upload_targets(&mut u, small, 12, floor), expected);
            for address in [large, inside, large + u64::from(bytes) - 1] {
                assert_eq!(upload_targets(&mut u, address, 12, floor), None);
            }
        }
    }

    #[test]
    fn pin_reuse_at_capacity() {
        // All fields are integers or bools. Mirror the adapter's zeroed allocation.
        let mut u = unsafe { Box::<Uploads>::new_zeroed().assume_init() };
        for round in 1..=3 {
            for j in 0..LIMIT {
                assert!(upload_add(&mut u, (j as u64) << 12, 8, round, 12));
            }
            assert!(upload_add(&mut u, 4096, 8, round, 12));

            upload_forget(&mut u, round, round + 1);
            assert_eq!(upload_targets(&mut u, 4096, 12, 0), Some(&[4096][..]));
        }
    }

    #[test]
    fn collision_scope() {
        let mut u = unsafe { Box::<Uploads>::new_zeroed().assume_init() };
        let mut staged = unsafe { Box::<Pending>::new_zeroed().assume_init() };
        // Addresses and upload extent from the reverse-order CUDA trace.
        let pin = 0x7f98800000;
        let other = 0x7f99800a00;
        let table = 0x7f98600000;
        assert_eq!(
            upload_bucket(pin >> 12),
            upload_bucket((other + 0x600) >> 12)
        );
        assert!(upload_add(&mut u, table, 16, pin, 12));
        assert!(staged.stage_target(table, 16, pin + 2048, 12));
        for n in 1..=VISITS + 1 {
            assert!(upload_add(&mut u, other, 0x900, n as u64, 12));
            assert_eq!(
                staged.resolve_pending(Some(&u), table, 12, 0),
                Some(&[table, pin, pin + 2048][..])
            );
        }
        assert_eq!(
            upload_targets(&mut u, table, 12, 0),
            Some(&[table, pin][..])
        );
        assert_eq!(upload_targets(&mut u, other + 0x8ff, 12, 0), None);
        assert!(upload_add(&mut u, pin, 16, 123, 12));
        assert_eq!(
            upload_targets(&mut u, table, 12, 0),
            Some(&[table, pin, 123][..])
        );
        assert_eq!(upload_targets(&mut u, other, 12, 0), None);
    }

    #[test]
    fn bucket_overflow_is_local() {
        let mut u = unsafe { Box::<Uploads>::new_zeroed().assume_init() };
        for j in 1..=VISITS + 1 {
            assert!(upload_add(&mut u, 4096, 8, j as u64, 12));
        }
        assert_eq!(upload_targets(&mut u, 4096, 12, 0), None);
        assert_eq!(upload_targets(&mut u, 8192, 12, 0), Some(&[8192][..]));
    }

    #[test]
    fn full_index_recovers_space_without_losing_cross_page_dependencies() {
        let mut u = unsafe { Box::<Uploads>::new_zeroed().assume_init() };
        for j in 0..LIMIT {
            assert!(upload_add(&mut u, (j as u64) << 12, 8, 1, 12));
        }
        // The first page fills its bucket. The second can immediately
        // use the recycled entries. Both halves must still cover the pin.
        assert!(upload_add(&mut u, 8191, 2, 77, 12));
        assert_eq!(upload_targets(&mut u, 8191, 12, 0), None);
        assert!(upload_targets(&mut u, 8192, 12, 0).unwrap().contains(&77));
        assert!(upload_add(&mut u, 12288, 8, 4096, 12));
        assert_eq!(upload_targets(&mut u, 12288, 12, 0), None);
        upload_forget(&mut u, 1, 4097);
        assert_eq!(upload_targets(&mut u, 8191, 12, 0), None);
        assert_eq!(upload_targets(&mut u, 8192, 12, 0), Some(&[8192][..]));
    }

    #[test]
    fn walk_limit_never_returns_a_truncated_dependency_set() {
        let mut u = unsafe { Box::<Uploads>::new_zeroed().assume_init() };
        for i in 1..=VISITS as u64 {
            assert!(upload_add(&mut u, i << 12, 8, (i + 1) << 12, 12));
        }
        assert_eq!(upload_targets(&mut u, 4096, 12, 0), None);
        assert_eq!(upload_targets(&mut u, 8192, 12, 0).unwrap().len(), VISITS);
    }
}
