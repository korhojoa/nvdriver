//! Packet framing for the dock's copied pushbuffer. State spans USB
//! chunks within one entry. The pump dispatches complete method words.

#[derive(Default)]
pub struct Packet {
    pub(super) method: u32,
    pub(super) sub: u32,
    pub(super) value: u32,
    pending: u32,
    next: u32,
    op: u32,
}

#[derive(Debug, PartialEq)]
pub enum Action {
    Skip,
    Dispatch,
    Immediate,
    End,
    Truncated,
    Unsupported,
}

/// `following` counts all remaining words in the entry, including
/// subsequent chunks. Reject short packets before the first method.
pub(super) fn decode_packet(packet: &mut Packet, word: u32, following: u32) -> Action {
    if packet.pending != 0 {
        packet.pending -= 1;
        packet.method = packet.next;
        packet.value = word;
        if packet.op == 1 || packet.op == 5 {
            packet.next = packet.next.wrapping_add(4);
            if packet.op == 5 {
                packet.op = 3;
            }
        }
        return Action::Dispatch;
    }
    let count = (word >> 16) & 0x1fff;
    packet.sub = (word >> 13) & 7;
    packet.next = (word & 0xfff) << 2;
    packet.op = word >> 29;
    match packet.op {
        1 | 3 | 5 if count > following => Action::Truncated,
        1 | 3 | 5 => {
            packet.pending = count;
            Action::Skip
        }
        4 => {
            packet.method = packet.next;
            packet.value = count;
            Action::Immediate
        }
        7 => Action::End,
        _ if word == 0 => Action::Skip,
        _ => Action::Unsupported,
    }
}

#[cfg(test)]
mod tests {
    use super::{decode_packet as decode, Action, Packet};

    #[test]
    fn packet_actions() {
        let mut packet = Packet::default();
        let immediate = (4 << 29) | (123 << 16) | (7 << 13) | 4;
        assert_eq!(decode(&mut packet, immediate, 0), Action::Immediate);
        assert_eq!((packet.value, packet.method, packet.sub), (123, 16, 7));
        assert_eq!(decode(&mut packet, 7 << 29, 0), Action::End);
        let short = (1 << 29) | (3 << 16);
        assert_eq!(decode(&mut packet, short, 2), Action::Truncated);
        assert_eq!(packet.pending, 0);
        assert_eq!(decode(&mut packet, 2 << 29, 0), Action::Unsupported);
    }

    #[test]
    fn packet_method_sequence() {
        for (op, methods) in [(1, [92, 96, 100]), (3, [92; 3]), (5, [92, 96, 96])] {
            let mut packet = Packet::default();
            let header = (op << 29) | (3 << 16) | (92 >> 2);
            assert_eq!(decode(&mut packet, header, 3), Action::Skip);
            for (method, word) in methods.into_iter().zip([0x56, 0x1234, 0x78]) {
                assert_eq!(decode(&mut packet, word, 0), Action::Dispatch);
                assert_eq!((packet.method, packet.value), (method, word));
            }
            assert_eq!(packet.pending, 0);
        }
    }
}
