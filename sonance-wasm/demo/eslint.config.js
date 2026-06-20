import js from "@eslint/js";

export default [
  {
    ignores: ["pkg/", "node_modules/"],
  },
  js.configs.recommended,
  {
    // Browser glue (app.js) + the pure helper it imports.
    files: ["app.js", "decode-loop.js"],
    languageOptions: {
      ecmaVersion: "latest",
      sourceType: "module",
      globals: {
        window: "readonly",
        document: "readonly",
        navigator: "readonly",
        console: "readonly",
        setTimeout: "readonly",
        clearTimeout: "readonly",
        setInterval: "readonly",
        clearInterval: "readonly",
        requestAnimationFrame: "readonly",
        performance: "readonly",
        AudioContext: "readonly",
        webkitAudioContext: "readonly",
        BroadcastChannel: "readonly",
        Blob: "readonly",
        File: "readonly",
        FileReader: "readonly",
        DataTransfer: "readonly",
        URL: "readonly",
        TextEncoder: "readonly",
        TextDecoder: "readonly",
        Uint8Array: "readonly",
        Float32Array: "readonly",
        fetch: "readonly",
      },
    },
    rules: {
      "no-unused-vars": ["warn", { argsIgnorePattern: "^_", caughtErrorsIgnorePattern: "^_" }],
      // Intentional best-effort teardown uses empty `catch {}`; allow it there.
      "no-empty": ["error", { allowEmptyCatch: true }],
    },
  },
  {
    // Node test harness.
    files: ["**/*.test.js"],
    languageOptions: {
      ecmaVersion: "latest",
      sourceType: "module",
      globals: {
        process: "readonly",
        console: "readonly",
        Uint8Array: "readonly",
      },
    },
  },
];
