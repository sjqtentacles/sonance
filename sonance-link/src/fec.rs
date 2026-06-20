//! Forward error correction: soft-decision LDPC via `labrador-ldpc`.
//!
//! This is the inner code that turns a noisy, faded acoustic channel into a
//! near-error-free bit pipe. We use the CCSDS TM family (k=1024 information
//! bits = 128 bytes per codeword) at three fixed rates — these are the rungs
//! the `Auto` profile (M4) combines with QAM order to form a fine rate ladder:
//!
//!   - rate 1/2  (TM2048, most robust)
//!   - rate 2/3  (TM1536)
//!   - rate 4/5  (TM1280, highest throughput)
//!
//! Decoding is soft-decision min-sum (`decode_ms`), which is ~2 dB better than
//! hard bit-flipping and is the whole reason we carried LLRs through the demod.
//!
//! ## Bit ordering contract
//! The FEC works in *codeword bit order*: encode emits the `n` codeword bits as
//! a `Vec<u8>` of 0/1 in the exact order `decode_ms`/`hard_to_llrs` expect (MSB
//! first within each byte of the labrador codeword). Everything downstream
//! (interleaver, QAM mapper) treats these as an opaque bit stream, and the
//! receiver feeds LLRs back in the same order, so the convention is internal
//! and self-consistent.

use labrador_ldpc::LDPCCode;

/// LDPC code rate. Maps to a concrete CCSDS TM code (all k=1024 bits).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodeRate {
    /// r = 1/2 — most robust (TM2048).
    Half,
    /// r = 2/3 (TM1536).
    TwoThirds,
    /// r = 4/5 — highest throughput (TM1280).
    FourFifths,
}

impl CodeRate {
    fn code(self) -> LDPCCode {
        match self {
            CodeRate::Half => LDPCCode::TM2048,
            CodeRate::TwoThirds => LDPCCode::TM1536,
            CodeRate::FourFifths => LDPCCode::TM1280,
        }
    }

    /// Information bytes per codeword (k/8). Always 128 for the TM family here.
    pub fn data_bytes_per_block(self) -> usize {
        self.code().k() / 8
    }

    /// Transmitted bits per codeword (n).
    pub fn coded_bits_per_block(self) -> usize {
        self.code().n()
    }

    /// Effective code rate as a fraction (information bits / coded bits), e.g.
    /// ~0.5 for `Half`. Used for spectral-efficiency / goodput math.
    pub fn code_ratio(self) -> f32 {
        (self.data_bytes_per_block() * 8) as f32 / self.coded_bits_per_block() as f32
    }

    /// All rates in ascending throughput (descending robustness) — the code-rate
    /// rungs the adaptive ladder combines with QAM order.
    pub const ALL: [CodeRate; 3] = [CodeRate::Half, CodeRate::TwoThirds, CodeRate::FourFifths];

    /// Stable wire id so the header can carry the chosen rate.
    pub fn wire_id(self) -> u8 {
        match self {
            CodeRate::Half => 0,
            CodeRate::TwoThirds => 1,
            CodeRate::FourFifths => 2,
        }
    }

    pub fn from_wire_id(id: u8) -> Option<Self> {
        Some(match id {
            0 => CodeRate::Half,
            1 => CodeRate::TwoThirds,
            2 => CodeRate::FourFifths,
            _ => return None,
        })
    }
}

/// Encode arbitrary bytes into a stream of coded bits (0/1, codeword order).
///
/// The input is split into `k/8`-byte blocks (zero-padded on the last block);
/// each block becomes `n` coded bits. The caller is responsible for recording
/// the original byte length out-of-band (our frame header does this) so the
/// receiver can strip padding.
pub fn encode_bits(rate: CodeRate, data: &[u8]) -> Vec<u8> {
    let code = rate.code();
    let kb = code.k() / 8; // info bytes per block
    let nb = code.n() / 8; // coded bytes per block
    let n = code.n();

    let mut out = Vec::new();
    let mut offset = 0usize;
    while offset < data.len() || offset == 0 && data.is_empty() {
        let mut block_in = vec![0u8; kb];
        let take = (data.len() - offset).min(kb);
        block_in[..take].copy_from_slice(&data[offset..offset + take]);

        let mut codeword = vec![0u8; nb];
        code.copy_encode(&block_in, &mut codeword);

        // Expand the n codeword bits MSB-first within each byte.
        for bit in 0..n {
            let byte = codeword[bit / 8];
            out.push((byte >> (7 - (bit % 8))) & 1);
        }

        offset += kb;
        if data.is_empty() {
            break;
        }
    }
    out
}

/// Number of coded bits `encode_bits` will produce for `data_len` input bytes.
pub fn coded_bits_len(rate: CodeRate, data_len: usize) -> usize {
    let kb = rate.data_bytes_per_block();
    let blocks = if data_len == 0 {
        1
    } else {
        data_len.div_ceil(kb)
    };
    blocks * rate.coded_bits_per_block()
}

/// Decode soft LLRs (codeword order, positive => bit 0) back into `data_len`
/// information bytes. Runs min-sum for up to `max_iters` iterations per block.
/// Returns the recovered bytes (truncated to `data_len`). Bit errors that the
/// code can't fix surface later as a payload-CRC failure, never silently.
pub fn decode_llrs(rate: CodeRate, llrs: &[f32], data_len: usize, max_iters: usize) -> Vec<u8> {
    let code = rate.code();
    let kb = code.k() / 8;
    let n = code.n();

    let blocks = if data_len == 0 {
        1
    } else {
        data_len.div_ceil(kb)
    };

    let mut working = vec![0f32; code.decode_ms_working_len()];
    let mut working_u8 = vec![0u8; code.decode_ms_working_u8_len()];
    let mut output = vec![0u8; code.output_len()];

    let mut out = Vec::with_capacity(blocks * kb);
    for b in 0..blocks {
        let start = b * n;
        let end = start + n;
        if end > llrs.len() {
            break;
        }
        let block_llrs = &llrs[start..end];
        for o in output.iter_mut() {
            *o = 0;
        }
        code.decode_ms(
            block_llrs,
            &mut output,
            &mut working,
            &mut working_u8,
            max_iters,
        );
        // The first k bits of the systematic codeword are the data. `output`
        // holds them MSB-first within each byte; the first kb bytes are data.
        out.extend_from_slice(&output[..kb]);
    }
    out.truncate(data_len);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits_to_llrs(bits: &[u8]) -> Vec<f32> {
        // positive => bit 0, negative => bit 1 (matches our demap convention).
        bits.iter()
            .map(|&b| if b == 0 { 4.0 } else { -4.0 })
            .collect()
    }

    #[test]
    fn clean_round_trip_all_rates() {
        for rate in [CodeRate::Half, CodeRate::TwoThirds, CodeRate::FourFifths] {
            let data: Vec<u8> = (0..300u32).map(|i| (i * 7 + 1) as u8).collect();
            let bits = encode_bits(rate, &data);
            assert_eq!(bits.len(), coded_bits_len(rate, data.len()));
            let llrs = bits_to_llrs(&bits);
            let got = decode_llrs(rate, &llrs, data.len(), 50);
            assert_eq!(got, data, "clean LDPC round-trip failed for {rate:?}");
        }
    }

    #[test]
    fn corrects_bit_errors_below_capacity() {
        // Flip a handful of coded bits; rate-1/2 LDPC must still recover.
        let rate = CodeRate::Half;
        let data: Vec<u8> = (0..128u32).map(|i| (i * 3) as u8).collect();
        let bits = encode_bits(rate, &data);
        let mut llrs = bits_to_llrs(&bits);
        // Corrupt ~3% of the LLRs by flipping their sign (hard bit errors).
        let mut rng = sonance_testutil::Lcg::new(12345);
        let n_flip = bits.len() * 3 / 100;
        for _ in 0..n_flip {
            let idx = rng.next_index(llrs.len());
            llrs[idx] = -llrs[idx];
        }
        let got = decode_llrs(rate, &llrs, data.len(), 80);
        assert_eq!(got, data, "LDPC failed to correct sub-capacity errors");
    }

    #[test]
    fn empty_input_round_trips() {
        let rate = CodeRate::Half;
        let bits = encode_bits(rate, &[]);
        assert_eq!(bits.len(), rate.coded_bits_per_block());
        let llrs = bits_to_llrs(&bits);
        let got = decode_llrs(rate, &llrs, 0, 50);
        assert_eq!(got, Vec::<u8>::new());
    }

    #[test]
    fn rate_wire_ids_round_trip() {
        for rate in [CodeRate::Half, CodeRate::TwoThirds, CodeRate::FourFifths] {
            assert_eq!(CodeRate::from_wire_id(rate.wire_id()), Some(rate));
        }
    }
}
