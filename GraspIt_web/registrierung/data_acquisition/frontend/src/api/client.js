import axios from 'axios';

export const api = axios.create({
  baseURL: '/api',
});

export const buildApiUrl = (path) => `/api${path}`;
