import axios from 'axios';

// One client per service. The web service's nginx forwards /api/<service>/* to that service's
// /api/* (web/nginx/default.conf.template), `npm run dev` does the same (vite.config.js).
export const createApi = (service) => axios.create({ baseURL: `/api/${service}` });

// The backend's own message (HTTPException detail) where there is one.
export const errorMessage = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;
