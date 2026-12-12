import { defineConfig } from "vite";

export default defineConfig({
  base: "./",
  // the settings files sit outside web/: config/ here and configs/ at the top of the repo
  server: { fs: { allow: ["../../../..", "."] } },
});
