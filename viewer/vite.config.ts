import { defineConfig } from 'vitest/config';
import { fileURLToPath } from 'node:url';
import react from '@vitejs/plugin-react';

// `twin view` and `twin record` serve this build and answer `/api`; in dev, proxy it to them.
// `vitest/config` so the `test` block type-checks.
export default defineConfig({
  plugins: [react()],
  resolve: { alias: { '@': fileURLToPath(new URL('./src', import.meta.url)) } },
  server: { port: 5174, proxy: { '/api': 'http://127.0.0.1:4780' } },
  // three.js is most of it, and it comes from this computer: the size is no problem here
  build: { chunkSizeWarningLimit: 1200 },
  test: { environment: 'node', css: true, include: ['src/**/*.test.ts'] },
});
