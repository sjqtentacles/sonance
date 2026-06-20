//! Auto-negotiation tests — M4. The `Auto` profile probes the channel SNR from
//! a sounding signal, selects a rung off the rate ladder, and both ends build
//! their codec at that rung. These tests verify the closed loop converges to a
//! *decodable* rung and that a payload then round-trips at that operating point.
//!
//! The library negotiation API is channel-agnostic (it works on samples); the
//! test owns the simulated channel and wires the sounding round-trip.

use sonance::auto::{select_from_sounding, sounding_signal, AutoSession};
use sonance::codec::{Decoder, Encoder, Event};
use sonance::profile::Profile;
use sonance_link::rate::{select_rung, RateRung, LADDER};
use sonance_sim::Channel;

/// Run the full closed loop over a channel: TX emits a sounding signal, RX
/// probes it and picks a rung, then a payload is sent at that rung.
fn negotiate(chan: &Channel) -> AutoSession {
    let sounding = sounding_signal(Profile::Auto);
    let heard = chan.process(&sounding);
    select_from_sounding(Profile::Auto, &heard)
}

fn round_trip_at(rung: RateRung, payload: &[u8], chan: &Channel) -> bool {
    let enc = Encoder::with_rate(Profile::Auto, rung.qam, rung.code);
    let mut dec = Decoder::with_rate(Profile::Auto, rung.qam, rung.code);
    let tx = enc.encode(payload);
    let rx = chan.process(&tx);
    dec.push(&rx);
    dec.flush();
    while let Some(ev) = dec.next_event() {
        if let Event::Decoded(msg) = ev {
            if msg == payload {
                return true;
            }
        }
    }
    false
}

#[test]
fn negotiation_converges_to_a_decodable_rung() {
    let payload = b"sonance auto-rate negotiation closed-loop test payload";
    for &snr in &[8.0f32, 12.0, 18.0, 24.0, 30.0] {
        let chan = Channel::awgn(snr, 0xA0 + snr as u64);
        let session = negotiate(&chan);
        assert!(
            round_trip_at(session.rung, payload, &chan),
            "negotiated rung {:?} failed to round-trip at {snr} dB (probed {:.1} dB)",
            session.rung,
            session.probed_snr_db
        );
    }
}

#[test]
fn higher_snr_negotiates_at_least_as_fast() {
    let mut last_eff = f32::MIN;
    for &snr in &[6.0f32, 10.0, 16.0, 22.0, 28.0, 34.0] {
        let chan = Channel::awgn(snr, 0x500 + snr as u64);
        let session = negotiate(&chan);
        let eff = session.rung.spectral_efficiency();
        assert!(
            eff >= last_eff - 1e-6,
            "negotiated efficiency dropped as SNR rose to {snr} dB: {eff} < {last_eff}"
        );
        last_eff = eff;
    }
}

#[test]
fn probe_is_close_to_truth_so_selection_matches() {
    for &snr in &[12.0f32, 18.0, 24.0] {
        let chan = Channel::awgn(snr, 0x900 + snr as u64);
        let session = negotiate(&chan);
        let oracle = select_rung(snr).spectral_efficiency();
        let got = session.rung.spectral_efficiency();
        assert!(
            got <= oracle + 1e-6 && got >= oracle * 0.3,
            "negotiated {got} bits/sym vs oracle {oracle} at {snr} dB (probe {:.1})",
            session.probed_snr_db
        );
    }
}

#[test]
fn session_exposes_negotiated_parameters() {
    let chan = Channel::awgn(20.0, 1);
    let session: AutoSession = negotiate(&chan);
    assert!(session.probed_snr_db.is_finite());
    assert!(
        session.rung.required_snr_db() <= session.probed_snr_db + 1e-3
            || session.rung == LADDER[0]
    );
}
