import react from '@vitejs/plugin-react';
import type { Plugin } from 'vite';
import { defineConfig } from 'vitest/config';

// Strict CSP for the production build only (the dev server needs inline scripts for HMR).
const csp: Plugin = {
  name: 'cea-csp',
  apply: 'build',
  transformIndexHtml: () => [
    {
      tag: 'meta',
      attrs: {
        'http-equiv': 'Content-Security-Policy',
        content:
          "default-src 'self'; connect-src 'self' ws://127.0.0.1:* ws://localhost:*; img-src 'self' data:; style-src 'self' 'unsafe-inline'; script-src 'self'",
      },
      injectTo: 'head-prepend',
    },
  ],
};

// Dev server binds loopback only; the Studio server (cea-studio-server) allows the 5173 origins.
export default defineConfig({
  plugins: [react(), csp],
  server: { host: '127.0.0.1', port: 5173, strictPort: true },
  build: { sourcemap: true, chunkSizeWarningLimit: 900 },
  test: {
    projects: [
      {
        plugins: [react()],
        test: {
          name: 'unit',
          environment: 'jsdom',
          include: ['src/**/*.test.{ts,tsx}'],
          setupFiles: ['src/test/setup.ts'],
        },
      },
      {
        test: {
          name: 'integration',
          environment: 'node',
          include: ['tests/**/*.test.ts'],
          testTimeout: 30000,
          hookTimeout: 30000,
        },
      },
    ],
  },
});
