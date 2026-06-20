//! Closed-loop adaptive duplex: rate negotiation + ACK-driven targeted repair.
//!
//! The default streaming path is **open-loop**: the sender guesses a fixed
//! `repair_per_block` margin up front and never hears back, so it must
//! provision for the worst-case loss it might encounter. When a reverse link is
//! available (point-to-point), this module closes the loop:
//!
//! 1. **Rate negotiation.** The initiator plays a sounding signal; the receiver
//!    measures SNR and picks the fastest decodable rung
//!    ([`select_from_sounding`](crate::auto::select_from_sounding)). Both ends
//!    build at that rung. (Reused as-is from [`crate::auto`].)
//! 2. **Targeted repair.** The sender transmits its source symbols plus a small
//!    initial repair margin. After each round the receiver returns a tiny
//!    [`AckFrame`] saying either "complete" or "still need N more symbols". The
//!    sender then emits *exactly* that many additional repair symbols. Because
//!    RaptorQ is rateless, the receiver completes after receiving any sufficient
//!    number of distinct symbols, so the loop converges with **less total
//!    airtime** than the open-loop margin it would otherwise have to guess.
//!
//! Everything here is sans-IO and deterministic: it operates on packet streams
//! (a [`LossModel`] stands in for the channel), so it is exhaustively testable
//! and equally drivable over real audio by a transport that owns the hops.

use sonance_transport::{MultiTransportReceiver, TransportSender};

/// A compact reverse-link feedback frame. Either the transfer is complete, or
/// the receiver still needs `needed` additional distinct symbols to decode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AckFrame {
    /// Reassembly finished and integrity-verified; stop sending.
    Complete,
    /// Still missing this many distinct symbols to decode.
    NeedMore { needed: u32 },
}

impl AckFrame {
    /// Serialize to a tiny on-wire frame: `[tag][needed:u32 LE]` (5 bytes).
    pub fn serialize(&self) -> [u8; 5] {
        let mut out = [0u8; 5];
        match self {
            AckFrame::Complete => out[0] = 0,
            AckFrame::NeedMore { needed } => {
                out[0] = 1;
                out[1..5].copy_from_slice(&needed.to_le_bytes());
            }
        }
        out
    }

    /// Parse a frame produced by [`serialize`](Self::serialize).
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < 5 {
            return None;
        }
        match bytes[0] {
            0 => Some(AckFrame::Complete),
            1 => {
                let needed = u32::from_le_bytes(bytes[1..5].try_into().ok()?);
                Some(AckFrame::NeedMore { needed })
            }
            _ => None,
        }
    }
}

/// Outcome of a closed-loop transfer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DuplexOutcome {
    /// The reconstructed payload (verified).
    pub payload: Vec<u8>,
    /// Total transport packets *transmitted* by the sender (the airtime cost).
    pub packets_sent: usize,
    /// Number of feedback rounds (ACKs) the receiver sent.
    pub rounds: usize,
}

/// A deterministic channel-loss model for the forward link: given the 0-based
/// index of a transmitted packet (counted across the whole transfer), decide
/// whether it is lost. Stands in for the acoustic channel in tests; a real
/// deployment replaces it with the PHY round-trip.
pub trait LossModel {
    /// Returns `true` if the packet at global index `idx` is lost.
    fn drops(&self, idx: usize) -> bool;
}

/// Drops every `period`-th packet (a simple, reproducible burst-free loss).
pub struct EveryNth {
    pub period: usize,
}

impl LossModel for EveryNth {
    fn drops(&self, idx: usize) -> bool {
        self.period != 0 && idx % self.period == (self.period - 1)
    }
}

/// Run a closed-loop transfer of `payload` over `loss`, negotiating repair in
/// rounds. The sender provisions `initial_repair` repair symbols per block, then
/// tops up by exactly what the receiver reports missing each round, up to
/// `max_rounds`.
///
/// Returns the outcome (payload + total packets sent) or `None` if the transfer
/// did not complete within `max_rounds` (e.g. pathological loss).
pub fn run_closed_loop<L: LossModel>(
    payload: &[u8],
    mtu: u16,
    source_id: u16,
    initial_repair: u32,
    max_rounds: usize,
    loss: &L,
) -> Option<DuplexOutcome> {
    let sender = TransportSender::new_with_source(payload, mtu, source_id);
    let mut rx = MultiTransportReceiver::new();

    // We grow the repair budget monotonically and re-materialize the packet set;
    // RaptorQ produces a stable source prefix, so we only transmit the *newly
    // exposed* tail each round (no re-sending already-sent packets).
    let mut repair = initial_repair;
    let mut sent_so_far = 0usize; // how many packets we've already transmitted
    let mut global_idx = 0usize; // index into the loss model across all tx
    let mut packets_sent = 0usize;
    let mut rounds = 0usize;

    for round in 0..max_rounds {
        let all = sender.packets(repair);
        // Transmit only packets we haven't sent yet.
        for pkt in all.iter().skip(sent_so_far) {
            let lost = loss.drops(global_idx);
            global_idx += 1;
            packets_sent += 1;
            if lost {
                continue;
            }
            if let Some((_sid, done)) = rx.push(pkt) {
                return Some(DuplexOutcome {
                    payload: done,
                    packets_sent,
                    rounds,
                });
            }
        }
        sent_so_far = all.len();

        // End-of-round feedback. If complete we'd have returned above; otherwise
        // the receiver reports a *measured* converging upper bound on how many
        // more distinct symbols it still needs (see
        // `TransportReceiver::symbols_needed`). The sender tops up by exactly
        // that count — no synthesized guess, no open-loop worst-case margin.
        rounds = round + 1;
        let needed = rx.symbols_needed(source_id);
        let ack = if needed == 0 {
            AckFrame::Complete
        } else {
            // `u32::MAX` (not yet bootstrapped — every packet so far was lost)
            // degrades gracefully to a small probe so the loop still advances.
            let top_up = if needed == u32::MAX { 2 } else { needed };
            AckFrame::NeedMore { needed: top_up }
        };
        match ack {
            AckFrame::Complete => break,
            AckFrame::NeedMore { needed } => repair += needed,
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::auto::{select_from_sounding, sounding_signal};
    use crate::profile::Profile;
    use sonance_sim::Channel;

    fn payload(n: usize) -> Vec<u8> {
        (0..n)
            .map(|i| (i as u8).wrapping_mul(37).wrapping_add(5))
            .collect()
    }

    #[test]
    fn ack_frame_round_trips() {
        assert_eq!(
            AckFrame::parse(&AckFrame::Complete.serialize()),
            Some(AckFrame::Complete)
        );
        let nm = AckFrame::NeedMore { needed: 12345 };
        assert_eq!(AckFrame::parse(&nm.serialize()), Some(nm));
        assert!(AckFrame::parse(&[]).is_none());
    }

    #[test]
    fn rate_negotiation_picks_faster_rung_at_higher_snr() {
        // The closed loop reuses auto.rs negotiation: more SNR => a rung at
        // least as fast (monotonic), and a high-SNR link beats a low-SNR one.
        let profile = Profile::Auto;
        let sounding = sounding_signal(profile);

        let lo = select_from_sounding(profile, &Channel::awgn(6.0, 1).process(&sounding));
        let hi = select_from_sounding(profile, &Channel::awgn(34.0, 1).process(&sounding));

        assert!(
            hi.rung.qam.bits_per_symbol() >= lo.rung.qam.bits_per_symbol(),
            "higher SNR should not select a slower QAM: hi={:?} lo={:?}",
            hi.rung,
            lo.rung
        );
    }

    #[test]
    fn closed_loop_completes_under_loss() {
        let data = payload(3000);
        let loss = EveryNth { period: 3 }; // drop ~33% of packets
                                           // Start with a deliberately thin margin so loss forces feedback rounds.
        let outcome = run_closed_loop(&data, 180, 9, 1, 24, &loss)
            .expect("closed loop should converge under 33% loss");
        assert_eq!(outcome.payload, data);
        assert!(
            outcome.rounds >= 1,
            "a thin initial margin under 33% loss should force a feedback round"
        );
    }

    #[test]
    fn closed_loop_uses_fewer_packets_than_open_loop_worst_case() {
        // Open loop must guess a fixed worst-case repair margin up front and
        // send all of it regardless. Closed loop sends a small initial margin
        // and tops up only what loss actually requires, so for a link that is
        // *better* than the worst case it provisions for, it transmits strictly
        // fewer packets.
        let data = payload(4000);
        let loss = EveryNth { period: 8 }; // mild 12.5% loss

        // Open-loop worst-case: provision a heavy fixed repair margin and send
        // every packet once (no feedback).
        let open_worst_case_repair = 60u32;
        let open_loop_packets = TransportSender::new_with_source(&data, 180, 1)
            .packets(open_worst_case_repair)
            .len();

        let closed =
            run_closed_loop(&data, 180, 1, 4, 16, &loss).expect("closed loop should converge");
        assert_eq!(closed.payload, data);
        assert!(
            closed.packets_sent < open_loop_packets,
            "closed loop sent {} packets, open-loop worst case would send {}",
            closed.packets_sent,
            open_loop_packets
        );
    }
}
