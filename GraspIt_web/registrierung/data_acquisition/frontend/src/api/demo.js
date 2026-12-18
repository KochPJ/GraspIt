import { api } from './client';

// --- demo tab ------------------------------------------------------------------------------
// Only served when the backend runs with DATA_ACQUIS_DEMO=1 (features.demo on /api/status).

// { cameras: [{ name, label }], policy: { available, backend, model, executing, ... } }
export const getDemoConfig = () => api.get('/demo/config').then((r) => r.data);

// { tcp: { available, position_m, trail_m, trail_gripper, trail_mode, trail_seconds, reason? },
//   skeleton: { available, points_m, reason? }, gripper: { available, closed_01 }, policy: {...} }
// Polled a few times a second while the demo tab is open.
export const getDemoLive = () => api.get('/demo/live').then((r) => r.data);

// Switch diffusion-policy execution on or off. Idempotent (a set, not a toggle), so a double click
// cannot flip it back. 409 while the robot is software-stopped.
export const setPolicyExecuting = (executing) =>
  api.put('/demo/policy', { executing }).then((r) => r.data);

// { models: [{ id, ckpt_path, tags, eval_mse, ... }], recommended_id }. Fetched once when the tab
// opens, not polled - a picker is fine going stale until the page is reloaded.
export const getDemoModels = () => api.get('/demo/models').then((r) => r.data);

// Start hot-swapping the loaded checkpoint. Returns immediately (the switch runs in the
// background); poll policy.switching via getDemoLive() for progress.
export const setDemoModel = (ckptPath) =>
  api.put('/demo/model', { ckpt_path: ckptPath }).then((r) => r.data);
