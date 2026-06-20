#pragma once

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

/**
 * Modulation profile selector for the C ABI.
 */
typedef enum SonanceProfile {
  /**
   * OFDM + conservative QAM, audible ~1–9 kHz. The default.
   */
  Balanced = 0,
  /**
   * Chirp spread spectrum: survives heavy noise/range/reverb.
   */
  Robust = 1,
  /**
   * Full-band OFDM over a cable: the high-rate showcase.
   */
  Cable = 2,
  /**
   * Inaudible ~17–20 kHz, low-rate/short-range.
   */
  Ultrasonic = 3,
  /**
   * Adaptive rate (duplex negotiation).
   */
  Auto = 4,
  /**
   * Higher goodput on a good link: shorter CP + preamble, same ~1–9 kHz band.
   */
  Fast = 5,
  /**
   * Like Fast, but with the active band extended upward (~1–14 kHz) for more
   * subcarriers/bits-per-symbol. Close-range/low-reverb, stays audible.
   */
  FastWide = 6,
} SonanceProfile;

/**
 * Opaque one-shot decoder handle. Create with [`sonance_decoder_new`].
 */
typedef struct SonanceDecoder SonanceDecoder;

/**
 * Opaque multi-source streaming decoder: demultiplexes concurrent senders by
 * `source_id` and reconstructs each independently. Mirrors the WASM
 * `WasmMultiStreamDecoder`.
 */
typedef struct SonanceMultiStreamDecoder SonanceMultiStreamDecoder;

/**
 * Opaque streaming (fountain) decoder handle.
 */
typedef struct SonanceStreamDecoder SonanceStreamDecoder;

/**
 * A completed transfer popped from a [`SonanceMultiStreamDecoder`]: the sender
 * `source_id` plus an owned payload buffer the caller must release with
 * [`sonance_free_bytes`] (`payload` / `payload_len`).
 */
typedef struct SonanceCompletedTransfer {
  /**
   * Sender id stamped via [`sonance_stream_encode_from`].
   */
  uint16_t source_id;
  /**
   * Newly-allocated payload buffer (NULL if no transfer was ready).
   */
  unsigned char *payload;
  /**
   * Length of `payload` in bytes.
   */
  uintptr_t payload_len;
} SonanceCompletedTransfer;

#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

/**
 * The fixed codec/playback sample rate (Hz). Open your audio device at this
 * rate so encoded PCM plays back at the pitch the decoder expects.
 */
uint32_t sonance_sample_rate(void);

/**
 * Normalized chirp matched-filter peak of `pcm` against `profile`'s preamble,
 * in `[0, 1]` — high (> ~0.5) when a real frame's chirp is present, low
 * (< ~0.2) on unrelated noise. Mirrors the WASM `chirp_strength`, so a C
 * consumer can drive the same "signal present" meter. Returns 0 on bad args.
 *
 * # Safety
 * `pcm` must point to `len` readable floats (or be NULL iff `len == 0`).
 */
float sonance_chirp_strength(enum SonanceProfile profile, const float *pcm, uintptr_t len);

/**
 * Encode a short message into PCM samples to play out the speaker.
 *
 * Returns a newly-allocated `float*` of length `*out_len` (release with
 * [`sonance_free_samples`]), or NULL on bad arguments.
 *
 * # Safety
 * `bytes` must point to `len` readable bytes (or be NULL iff `len == 0`);
 * `out_len` must be a valid writable pointer.
 */
float *sonance_encode(enum SonanceProfile profile,
                      const unsigned char *bytes,
                      uintptr_t len,
                      uintptr_t *out_len);

/**
 * Fountain-encode `bytes` into a flat PCM buffer of concatenated frames (each
 * transport packet separated by a short silent gap), ready to play in one go.
 * `repair_per_block` extra repair symbols buy tolerance to lost/garbled frames.
 *
 * Returns a newly-allocated `float*` of length `*out_len` (release with
 * [`sonance_free_samples`]), or NULL on bad arguments.
 *
 * # Safety
 * As [`sonance_encode`]. `mtu` must be > 0.
 */
float *sonance_stream_encode(enum SonanceProfile profile,
                             const unsigned char *bytes,
                             uintptr_t len,
                             uint32_t repair_per_block,
                             uint16_t mtu,
                             uintptr_t *out_len);

/**
 * Like [`sonance_stream_encode`], but stamps every transport packet with
 * `source_id` so multiple devices can transmit at once and a
 * [`SonanceMultiStreamDecoder`] can attribute each reconstructed payload to
 * its sender. Mirrors the WASM `encode_stream_from`.
 *
 * Returns a newly-allocated `float*` of length `*out_len` (release with
 * [`sonance_free_samples`]), or NULL on bad arguments.
 *
 * # Safety
 * As [`sonance_stream_encode`].
 */
float *sonance_stream_encode_from(enum SonanceProfile profile,
                                  const unsigned char *bytes,
                                  uintptr_t len,
                                  uint32_t repair_per_block,
                                  uint16_t mtu,
                                  uint16_t source_id,
                                  uintptr_t *out_len);

/**
 * Encrypted variant of [`sonance_stream_encode_from`]: if `key` is non-NULL it
 * must point to 32 readable bytes (a session key, e.g. from an acoustic
 * handshake or a shared passphrase). The payload is sealed with
 * XChaCha20-Poly1305 before fountain coding; the matching decoder must be given
 * the same key via [`sonance_stream_decoder_set_key`]. A NULL `key` behaves
 * exactly like [`sonance_stream_encode_from`].
 *
 * Only available when the crate is built with `--features encryption`.
 *
 * Returns a newly-allocated `float*` of length `*out_len` (release with
 * [`sonance_free_samples`]), or NULL on bad arguments.
 *
 * # Safety
 * As [`sonance_stream_encode_from`]; `key` is NULL or points to 32 bytes.
 */
float *sonance_stream_encode_from_encrypted(enum SonanceProfile profile,
                                            const unsigned char *bytes,
                                            uintptr_t len,
                                            uint32_t repair_per_block,
                                            uint16_t mtu,
                                            uint16_t source_id,
                                            const unsigned char *key,
                                            uintptr_t *out_len);

/**
 *
 * # Safety
 * `ptr`/`len` must be a buffer returned by this library and not freed already.
 */
void sonance_free_samples(float *ptr, uintptr_t len);

/**
 * Free a `unsigned char*` buffer returned by a decode function.
 *
 * # Safety
 * `ptr`/`len` must be a buffer returned by this library and not freed already.
 */
void sonance_free_bytes(unsigned char *ptr, uintptr_t len);

/**
 * Create a one-shot message decoder. Release with [`sonance_decoder_free`].
 */
struct SonanceDecoder *sonance_decoder_new(enum SonanceProfile profile);

/**
 * Feed captured PCM (any chunking) into the decoder. Drains decoded messages
 * and per-frame failures into internal queues for the `take_*` calls.
 *
 * # Safety
 * `dec` must be a live handle from [`sonance_decoder_new`]; `pcm`/`len` a
 * readable buffer (or NULL iff `len == 0`).
 */
void sonance_decoder_push(struct SonanceDecoder *dec, const float *pcm, uintptr_t len);

/**
 * Take the next fully decoded message, if any. Returns a newly-allocated
 * `unsigned char*` of length `*out_len` (release with [`sonance_free_bytes`]),
 * or NULL if no message is ready.
 *
 * # Safety
 * `dec` must be a live handle; `out_len` a valid writable pointer.
 */
unsigned char *sonance_decoder_take_message(struct SonanceDecoder *dec, uintptr_t *out_len);

/**
 * Take the next frame-decode *failure* description (e.g. `"PayloadCrc"`) as a
 * newly-allocated UTF-8 buffer of length `*out_len` (release with
 * [`sonance_free_bytes`]), or NULL if none. Not NUL-terminated — `*out_len` is
 * authoritative. A failure means a chirp was acquired but the frame didn't
 * decode — surfacing it lets a C consumer say "heard a frame but couldn't
 * decode" instead of looking dead, matching the WASM binding.
 *
 * # Safety
 * `dec` must be a live handle; `out_len` a valid writable pointer.
 */
unsigned char *sonance_decoder_take_failure(struct SonanceDecoder *dec, uintptr_t *out_len);

/**
 * Total frames the decoder has acquired (decoded + failed) since construction
 * — a "did I hear anything at all" counter. Returns 0 for a NULL handle.
 *
 * # Safety
 * `dec` must be a live handle from [`sonance_decoder_new`].
 */
uint32_t sonance_decoder_frames_detected(const struct SonanceDecoder *dec);

/**
 * Release a decoder handle. Safe to call with NULL.
 *
 * # Safety
 * `dec` must be a handle from [`sonance_decoder_new`] not already freed.
 */
void sonance_decoder_free(struct SonanceDecoder *dec);

/**
 * Create a streaming file decoder. Release with [`sonance_stream_decoder_free`].
 */
struct SonanceStreamDecoder *sonance_stream_decoder_new(enum SonanceProfile profile);

/**
 * Set the 32-byte session key the streaming decoder uses to open (decrypt) the
 * reassembled payload, matching [`sonance_stream_encode_from_encrypted`]. Call
 * this immediately after [`sonance_stream_decoder_new`] and before pushing any
 * PCM (it resets reassembly state). A NULL `key` clears it back to plaintext.
 *
 * Only available when built with `--features encryption`.
 *
 * # Safety
 * `dec` must be a live handle; `key` is NULL or points to 32 readable bytes.
 */
void sonance_stream_decoder_set_key(struct SonanceStreamDecoder *dec, const unsigned char *key);

/**
 * Feed captured PCM into the streaming decoder, advancing reconstruction.
 *
 * # Safety
 * As [`sonance_decoder_push`].
 */
void sonance_stream_decoder_push(struct SonanceStreamDecoder *dec, const float *pcm, uintptr_t len);

/**
 * Whether the streaming decoder has reconstructed the full payload (1) or not
 * (0). Returns 0 for a NULL handle.
 *
 * # Safety
 * `dec` must be a live handle from [`sonance_stream_decoder_new`].
 */
int sonance_stream_decoder_is_complete(const struct SonanceStreamDecoder *dec);

/**
 * Take the reconstructed payload once complete. Returns a newly-allocated
 * `unsigned char*` of length `*out_len` (release with [`sonance_free_bytes`]),
 * or NULL if not complete.
 *
 * # Safety
 * `dec` must be a live handle; `out_len` a valid writable pointer.
 */
unsigned char *sonance_stream_decoder_take(struct SonanceStreamDecoder *dec, uintptr_t *out_len);

/**
 * Release a streaming decoder handle. Safe to call with NULL.
 *
 * # Safety
 * `dec` must be a handle from [`sonance_stream_decoder_new`] not already freed.
 */
void sonance_stream_decoder_free(struct SonanceStreamDecoder *dec);

/**
 * Create a multi-source streaming decoder. Release with
 * [`sonance_multi_stream_decoder_free`].
 */
struct SonanceMultiStreamDecoder *sonance_multi_stream_decoder_new(enum SonanceProfile profile);

/**
 * Feed captured PCM, advancing every active sender's reconstruction. Completed
 * transfers queue for [`sonance_multi_stream_decoder_take_completed`].
 *
 * # Safety
 * As [`sonance_decoder_push`].
 */
void sonance_multi_stream_decoder_push(struct SonanceMultiStreamDecoder *dec,
                                       const float *pcm,
                                       uintptr_t len);

/**
 * Number of distinct senders currently mid-transfer. Returns 0 for NULL.
 *
 * # Safety
 * `dec` must be a live handle.
 */
uintptr_t sonance_multi_stream_decoder_active_sources(const struct SonanceMultiStreamDecoder *dec);

/**
 * Pop the next completed transfer. On success `out->payload` is a newly-
 * allocated buffer (release with [`sonance_free_bytes`]); when none is ready
 * `out->payload` is NULL and `out->payload_len` is 0.
 *
 * # Safety
 * `dec` must be a live handle; `out` a valid writable pointer.
 */
void sonance_multi_stream_decoder_take_completed(struct SonanceMultiStreamDecoder *dec,
                                                 struct SonanceCompletedTransfer *out);

/**
 * Total frames acquired (decoded + failed) since construction. 0 for NULL.
 *
 * # Safety
 * `dec` must be a live handle.
 */
uint32_t sonance_multi_stream_decoder_frames_detected(const struct SonanceMultiStreamDecoder *dec);

/**
 * Release a multi-source streaming decoder handle. Safe to call with NULL.
 *
 * # Safety
 * `dec` must be a handle from [`sonance_multi_stream_decoder_new`] not freed.
 */
void sonance_multi_stream_decoder_free(struct SonanceMultiStreamDecoder *dec);

#ifdef __cplusplus
}  // extern "C"
#endif  // __cplusplus
