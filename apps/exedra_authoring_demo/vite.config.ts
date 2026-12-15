import { defineConfig } from "vite";
import { fileURLToPath } from "node:url";
import { sampleSourcePlugin } from "./scripts/sample-source-plugin.mjs";

export default defineConfig({
  plugins: [
    sampleSourcePlugin(),
    {
      // Vite emits the npm loader's default Wasm before Rollup drops the
      // unused loader. The demo passes its own initialized module instead.
      name: "omit-unused-layerstack-wasm",
      apply: "build",
      generateBundle(_, bundle) {
        for (const asset of Object.values(bundle)) {
          if (
            asset.type !== "asset" ||
            !asset.names.includes("layerstack_bg.wasm")
          )
            continue;
          const used = Object.values(bundle).some(
            (chunk) =>
              chunk.type === "chunk" && chunk.code.includes(asset.fileName),
          );
          if (!used) delete bundle[asset.fileName];
        }
      },
    },
  ],
  server: {
    fs: { allow: [fileURLToPath(new URL("../../", import.meta.url))] },
  },
  build: {
    rollupOptions: {
      input: {
        main: fileURLToPath(new URL("./index.html", import.meta.url)),
        scene: fileURLToPath(new URL("./scene.html", import.meta.url)),
      },
    },
  },
});
