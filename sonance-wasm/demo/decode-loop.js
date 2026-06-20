// Pure, dependency-free decode-loop helper shared by the demo glue (app.js)
// and its unit tests. Kept free of DOM/WASM/BroadcastChannel so the one
// fragile invariant it encodes — "stop feeding the decoder the instant a
// transfer completes and tears the decoder down" — can be tested directly.

// Feed one posted PCM buffer into a stream decoder in browser-sized blocks,
// pumping after each block. Dependencies are injected via `deps`:
//   - push(block):   hand a block to the decoder
//   - pump():        drain/route decoder output (may complete + free things)
//   - onBlock(block) (optional): side effects per block (e.g. visualization)
//   - isLive()       (optional): false once the decoder was torn down by a
//                    completion handler; when present, stop feeding immediately.
//   - blockSize      (optional, default 4096)
export function feedStreamBuffer(buf, deps) {
  const { blockSize = 4096, onBlock, push, pump, isLive } = deps;
  for (let i = 0; i < buf.length; i += blockSize) {
    const block = buf.subarray(i, Math.min(i + blockSize, buf.length));
    if (onBlock) onBlock(block);
    push(block);
    pump();
    // Stop the instant a completion handler tore the decoder down (e.g.
    // finishEncrypted()/finishStream() -> stopRecv() frees+nulls it). Without
    // this, the next iteration pushes into a freed/null decoder -> TypeError,
    // which is what broke encrypted file transfers and froze Stop.
    if (isLive && !isLive()) break;
  }
}
