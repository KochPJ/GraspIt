import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

// `npm run dev` against the services running on the host, the way the web service's nginx
// forwards to them (nginx/default.conf.template): /api/<service>/* -> <service>'s /api/*.
const service = (target, prefix) => ({
  target,
  rewrite: (path) => path.replace(prefix, '/api'),
});
const KIT_HTTP = process.env.KIT_HTTP || 'http://localhost:8211';

export default defineConfig({
  plugins: [react()],
  server: {
    proxy: {
      '/api/sampler': service(process.env.SAMPLER_API || 'http://localhost:5050', /^\/api\/sampler/),
      '/api/graspsim': service(process.env.GRASPSIM_API || 'http://localhost:8300', /^\/api\/graspsim/),
      '/api/demo': service(process.env.DEMO_API || 'http://localhost:8301', /^\/api\/demo/),
      '/api/spheres': service(process.env.SPHERES_API || 'http://localhost:5070', /^\/api\/spheres/),
      '/api/registrierung': service(process.env.REGISTRIERUNG_API || 'http://localhost:8302', /^\/api\/registrierung/),
      // The livestream player's share of Kit's HTTP server (public/livestream/index.html).
      '/livestream/js': {
        target: KIT_HTTP,
        rewrite: (path) => path.replace(/^\/livestream\/js/, '/streaming/webrtc-demo/js'),
      },
      '/streaming': KIT_HTTP,
    },
  },
  build: {
    // One bundle of about 1.6 MB (three.js + MUI + the pages), served from the same machine - no
    // point in splitting it.
    chunkSizeWarningLimit: 2000,
  },
});
