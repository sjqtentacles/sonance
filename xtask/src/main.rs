//! xtask — repo automation: BER/SNR sweeps, report generation, header gen.
//!
//! Run via `cargo run -p xtask -- <task>`. Sweep runner lands with M1's BER
//! gates; report generation and header generation arrive in later milestones.

fn main() {
    let task = std::env::args().nth(1).unwrap_or_else(|| "help".into());
    if task == "ber-sweep" {
        eprintln!("xtask: ber-sweep lands with M1's BER gates.");
    } else {
        eprintln!("xtask: available tasks — ber-sweep (M1+), gen-header (M4)");
    }
}
