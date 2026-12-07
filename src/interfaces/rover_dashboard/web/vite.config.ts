import { defineConfig } from "vite";

export default defineConfig({
  base: "./",
  // the settings files sit outside web/
  server: { fs: { allow: ["../..", "."] } },
});
