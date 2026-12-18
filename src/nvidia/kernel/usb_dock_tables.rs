//! Table walks already have a stable 4 KiB shadow per page. Unlike mirror
//! uploads these stores must never be sorted, merged across pages or replayed.
//! Retain only the indices, so growth of the page vector cannot move a borrow.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct TableSpan {
    pub table: usize,
    pub start: u32,
    pub end: u32,
}

pub(crate) struct TableWrites {
    combining: core::cell::Cell<bool>,
    pending: core::cell::Cell<Option<TableSpan>>,
}

impl TableWrites {
    pub(crate) const fn new() -> Self {
        Self {
            combining: core::cell::Cell::new(false),
            pending: core::cell::Cell::new(None),
        }
    }

    pub(crate) fn begin(&self) {
        self.combining.set(true);
    }

    pub(crate) fn drain(&self, send: impl FnOnce(TableSpan) -> bool) -> bool {
        self.pending.take().is_none_or(send)
    }

    pub(crate) fn end(&self) {
        self.combining.set(false);
    }

    // Flush before changing the shadow on a gap, overlap or directory
    // write. On failure the caller poisons this tree until retirement.
    pub(crate) fn store(
        &self,
        table: usize,
        offset: u32,
        leaf: bool,
        stage: impl FnOnce(),
        mut send: impl FnMut(TableSpan) -> bool,
    ) -> bool {
        if offset > 4096 - 8 || !offset.is_multiple_of(8) {
            self.pending.set(None);
            return false;
        }
        let hold = leaf && self.combining.get();
        let mut span = TableSpan {
            table,
            start: offset,
            end: offset + 8,
        };
        if let Some(old) = self.pending.take() {
            if hold && old.table == table && old.end == offset {
                span.start = old.start;
            } else if !send(old) {
                return false;
            }
        }
        stage();
        if hold && span.end < 4096 {
            self.pending.set(Some(span));
            true
        } else {
            send(span)
        }
    }
}

#[cfg(test)]
mod table_tests {
    use super::{TableSpan, TableWrites};

    #[test]
    fn captured_large_allocation_with_small_pages_and_short_tail() {
        // Worst case for the recorded 0x10001000-byte mirror if every
        // directory already has a subtable and refuses the large mapping.
        let batch = TableWrites::new();
        let mut writes = std::vec::Vec::new();
        let mut send = |s| {
            writes.push(s);
            true
        };
        batch.begin();
        for i in 0..0x10001usize {
            assert!(batch.store(i / 512, (i % 512) as u32 * 8, true, || {}, &mut send));
        }
        batch.end();
        assert!(batch.drain(send));
        assert_eq!(writes.len(), 129);
        for (i, s) in writes.into_iter().enumerate() {
            assert_eq!(
                s,
                TableSpan {
                    table: i,
                    start: 0,
                    end: if i == 128 { 8 } else { 4096 }
                }
            );
        }
    }

    #[test]
    fn ordered_shadow_gaps_overwrites_directories_and_barriers() {
        let batch = TableWrites::new();
        let shadow = core::cell::Cell::new(0);
        let mut writes = std::vec::Vec::new();
        let mut send = |s: TableSpan| {
            writes.push((s.table, s.start, s.end, shadow.get()));
            true
        };
        batch.begin();
        for (i, (table, off, leaf)) in [
            (1, 8, true),
            (1, 16, true),
            (1, 16, true),
            (1, 40, true),
            (2, 0, true),
            (0, 0, false),
            (2, 8, true),
        ]
        .into_iter()
        .enumerate()
        {
            assert!(batch.store(table, off, leaf, || shadow.set(i + 1), &mut send));
        }
        assert!(batch.drain(&mut send));
        assert!(batch.store(2, 16, true, || shadow.set(8), &mut send));
        batch.end();
        assert!(batch.drain(&mut send));
        assert!(batch.store(2, 24, true, || shadow.set(9), send));
        assert_eq!(
            writes,
            [
                (1, 8, 24, 2),
                (1, 16, 24, 3),
                (1, 40, 48, 4),
                (2, 0, 8, 5),
                (0, 0, 8, 6),
                (2, 8, 16, 7),
                (2, 16, 24, 8),
                (2, 24, 32, 9)
            ]
        );
    }

    #[test]
    fn failed_table_run_never_stages_successor_or_replays_prefix() {
        let batch = TableWrites::new();
        batch.begin();
        assert!(batch.store(0, 0, true, || {}, |_| panic!()));
        assert!(!batch.store(1, 0, true, || panic!(), |_| false));
        batch.end();
        assert!(batch.drain(|_| panic!()));
        for off in [1, 4096, u32::MAX] {
            assert!(!batch.store(0, off, true, || panic!(), |_| panic!()));
        }
    }
}
