import { test } from "node:test";
import assert from "node:assert/strict";
import { feedStreamBuffer } from "./decode-loop.js";

// Fake stream decoder that mirrors the real WasmStreamDecoder + stopRecv()
// lifecycle: it reconstructs after `completeAfter` pushes, and once a completion
// handler "frees" it, any further push() throws — exactly like calling .push()
// on the nulled recvDecoder in the browser (the TypeError that broke encrypted
// file transfers and left Stop frozen).
function makeHarness({ totalBlocks, completeAfter }) {
  const state = {
    live: true,
    freed: false,
    pushes: 0,
    completed: 0,
    pushAfterFree: 0,
  };
  let reconstructed = false;

  const decoder = {
    push() {
      if (state.freed) {
        // Real wasm-bindgen object after free() would throw on use; the demo
        // hits this as `recvDecoder.push` on null -> TypeError.
        state.pushAfterFree++;
        throw new TypeError("push() called on a freed/null decoder");
      }
      state.pushes++;
      if (state.pushes >= completeAfter) reconstructed = true;
    },
    isComplete() {
      return reconstructed;
    },
  };

  // Stand-in for finishEncrypted()/finishStream() -> stopRecv(): on completion
  // it tears the decoder down (frees + marks not-live), once.
  function pump() {
    if (decoder.isComplete() && state.live) {
      state.completed++;
      state.live = false;
      state.freed = true;
    }
  }

  const buf = new Float32Array(totalBlocks * 4096); // content irrelevant
  return { state, decoder, pump, buf };
}

test("feedStreamBuffer stops feeding once a completing transfer frees the decoder", () => {
  // Transfer completes well before the buffer ends (like an encrypted file
  // finishing mid-buffer), so there are blocks left after teardown.
  const h = makeHarness({ totalBlocks: 8, completeAfter: 3 });

  feedStreamBuffer(h.buf, {
    push: (b) => h.decoder.push(b),
    pump: h.pump,
    isLive: () => h.state.live,
  });

  assert.equal(h.state.completed, 1, "transfer should complete exactly once");
  assert.equal(
    h.state.pushAfterFree,
    0,
    "must never push into a freed/torn-down decoder after completion",
  );
});

test("buffers that complete on the final block do not over-feed", () => {
  // A tiny payload finishing on the last block (like short encrypted text) must
  // also be clean — this case happened to escape the original bug.
  const h = makeHarness({ totalBlocks: 4, completeAfter: 4 });

  feedStreamBuffer(h.buf, {
    push: (b) => h.decoder.push(b),
    pump: h.pump,
    isLive: () => h.state.live,
  });

  assert.equal(h.state.completed, 1);
  assert.equal(h.state.pushAfterFree, 0);
});

test("a transfer that never completes feeds every block (no early break)", () => {
  const h = makeHarness({ totalBlocks: 5, completeAfter: 999 });

  feedStreamBuffer(h.buf, {
    push: (b) => h.decoder.push(b),
    pump: h.pump,
    isLive: () => h.state.live,
  });

  assert.equal(h.state.pushes, 5, "all blocks fed when transfer stays in flight");
  assert.equal(h.state.completed, 0);
});
