import { defineConfig } from 'vite';

// Ports are driven by env so parallel worktrees don't collide:
//   VITE_PORT     — defaults to 5173 (overridden by spiderpig/tools/dev.py with a
//                   per-worktree hash-derived port; user can pin via
//                   mise.local.toml [env] VITE_PORT = "...")
//   VITE_API_PORT — FastAPI port we proxy /api and /ws to (default 8000).
//   VITE_ALLOWED_HOSTS — comma-separated extra Host names to accept (e.g.
//                   ".ts.net" behind `tailscale serve`); unset, only localhost/IPs.
// strictPort=false so a stale process on the chosen port doesn't crash
// startup — Vite picks the next free one and prints the real URL.
// (``process`` via globalThis: the viewer's tsconfig has no @types/node.)
const env = (globalThis as { process?: { env: Record<string, string | undefined> } })
  .process?.env ?? {};
const port = Number(env.VITE_PORT) || 5173;
const apiPort = Number(env.VITE_API_PORT) || 8000;
const allowedHosts = env.VITE_ALLOWED_HOSTS?.split(',').filter(Boolean);

// The build lands inside the Python package (``spiderpig/viewer/dist``, git-ignored):
// it ships as package data, and ``spiderpig view`` / ``spiderpig.server.app`` serve it
// without Node on the user's machine. ``viewer/`` itself (sources, node_modules) never ships.
export default defineConfig({
  root: '.',
  build: {
    outDir: '../spiderpig/viewer/dist',
    emptyOutDir: true,
    target: 'es2022',
    // four pages: the viewer, the decanting cradle page (decant.html), the pourer forms
    // compared (forms.html, on public/pourer-forms.json) and the Fork's field assembly and
    // packing (fork.html, on public/fork.json)
    rollupOptions: {
      input: { main: 'index.html', decant: 'decant.html', forms: 'forms.html', fork: 'fork.html', easel: 'easel.html' },
    },
  },
  server: {
    port,
    strictPort: false,
    allowedHosts,
    proxy: {
      '/api': `http://127.0.0.1:${apiPort}`,
      '/ws': { target: `ws://127.0.0.1:${apiPort}`, ws: true },
    },
  },
});
