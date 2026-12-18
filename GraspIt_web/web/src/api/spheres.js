import { createApi } from './client';

const api = createApi('spheres');

// The robot configs - cuRobo's (configs/robot/*.yml) and graspsim's (robot_configs/curobo/*.yml):
// { roots: [{ id: curobo|graspsim, label, path }], configs: [{ id, name, root, sphere_file,
// spheres, collision_links } or { id, name, root, error }] }. An id is the file name, with
// "graspsim:" in front for graspsim's.
export const getConfigs = () => api.get('/configs').then((r) => r.data);

// "graspsim:franka.yml" as the page writes it.
export const configLabel = (id) => (id?.startsWith('graspsim:') ? `${id.slice('graspsim:'.length)} (graspsim)` : id);

// One config as the sphere editor needs it: its URDF, what of its kinematics the view and the
// self-collision check use, its spheres per link and where they are saved (source).
export const getConfig = (id, signal) => api
  .get('/config', { params: { name: id }, signal })
  .then((r) => r.data);

// Writes the spheres back into their YAML - only the collision_spheres block. `version` is the
// one the config was loaded with: a file changed since then is not overwritten (409).
export const saveSpheres = (id, version, spheres) => api
  .post('/spheres', { name: id, version, spheres })
  .then((r) => r.data);

// A file below cuRobo's assets/ (URDF, meshes) by its own path, so that relative references in it
// (a Collada file's textures) resolve next to it.
export const assetUrl = (path) => `/api/spheres/asset/${path.split('/').map(encodeURIComponent).join('/')}`;

export const getAssetText = (path, signal) => api
  .get(`/asset/${path.split('/').map(encodeURIComponent).join('/')}`, { signal, responseType: 'text' })
  .then((r) => r.data);
