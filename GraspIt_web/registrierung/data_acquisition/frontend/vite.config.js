import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

export default defineConfig({
  plugins: [react()],
  server: {
    proxy: {
      '/api': 'http://localhost:5000',
    },
  },
  build: {
    // Build straight into the path the backend serves as static files. The
    // data_acquisition_api service in the top-level docker-compose.yml rebuilds the
    // frontend from this directory on every container start/restart (after its bind
    // mount shadows whatever the image baked in), so this output is always current —
    // no manual host-side build step needed.
    outDir: '../data_acquisition/static/dist',
    emptyOutDir: true,
  },
});
