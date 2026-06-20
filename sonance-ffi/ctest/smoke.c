/* Tiny C smoke test for the sonance C ABI.
 *
 * Encodes a message with sonance_encode(), feeds the PCM back into a decoder in
 * device-sized blocks, and asserts the recovered bytes match the input — i.e. a
 * full encode -> decode round-trip across the FFI boundary, driven from C the
 * way a real ggwave-style consumer would. Exits 0 on success, nonzero on any
 * mismatch or allocation failure.
 *
 * Built and run by the `c_smoke_test` integration test (which links it against
 * the staticlib), so it runs in CI wherever a C compiler is available. */

#include <stdio.h>
#include <string.h>
#include "sonance.h"

int main(void) {
    if (sonance_sample_rate() != 48000u) {
        fprintf(stderr, "unexpected sample rate\n");
        return 1;
    }

    const unsigned char msg[] = "round-trip across the C ABI";
    const size_t msg_len = sizeof(msg) - 1; /* drop NUL */

    size_t pcm_len = 0;
    float *pcm = sonance_encode(Balanced, msg, msg_len, &pcm_len);
    if (pcm == NULL || pcm_len == 0) {
        fprintf(stderr, "encode failed\n");
        return 2;
    }

    SonanceDecoder *dec = sonance_decoder_new(Balanced);
    if (dec == NULL) {
        fprintf(stderr, "decoder_new failed\n");
        return 3;
    }

    /* Feed in 4096-sample blocks, like an audio callback would. */
    const size_t BLOCK = 4096;
    for (size_t off = 0; off < pcm_len; off += BLOCK) {
        size_t n = (pcm_len - off < BLOCK) ? (pcm_len - off) : BLOCK;
        sonance_decoder_push(dec, pcm + off, n);
    }

    size_t got_len = 0;
    unsigned char *got = sonance_decoder_take_message(dec, &got_len);
    int rc = 0;
    if (got == NULL) {
        fprintf(stderr, "no message decoded over the ABI\n");
        rc = 4;
    } else if (got_len != msg_len || memcmp(got, msg, msg_len) != 0) {
        fprintf(stderr, "decoded bytes do not match input\n");
        rc = 5;
    } else {
        printf("C smoke test OK: recovered %zu bytes\n", got_len);
    }

    if (got != NULL) {
        sonance_free_bytes(got, got_len);
    }
    sonance_decoder_free(dec);
    sonance_free_samples(pcm, pcm_len);
    return rc;
}
