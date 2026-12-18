import { createApi } from './client';

const api = createApi('sampler');

// main.py's argparse options: [{ dest, flags, kind: int|float|str|flag, default, help, choices }].
// { options, roots: [{ path, host }] (/share and /share/assets), scene_dirs: ['/share/scenes_3', ...] }
export const getOptions = () => api.get('/options').then((r) => r.data);

// The scene.yaml files main.py would process for these two options, in its order, each with the
// status of the current run (or null), the mtime of the grasps file of `gripper` (or null) and by
// gripper which it has (grasps_by_gripper); and the directory as the sampler sees it (a host path
// under SCENES_DIR or ASSETS_DIR comes back as /share/...).
export const getScenes = (scenesPath, indices, gripper, signal) => api
  .get('/scenes', { params: { scenes_path_yml: scenesPath, indices, gripper }, signal })
  .then((r) => r.data);

// `meshDetail`: the meshes as the sampler's --mesh_detail picks them - 'simplified' takes each
// object's simplified copy where there is one already (main.py makes missing ones in a run).
export const getSceneGeometry = (path, signal, meshDetail = 'full') => api
  .get('/scene/geometry', { params: { path, mesh_detail: meshDetail }, signal })
  .then((r) => r.data);

// The scene's table, which the sampler leaves out (the demo's placement view): { name, color,
// bounds: [[x, y, z] min, max], vertices, faces } - unmoved, at its scale, as Isaac Sim loads it.
export const getSceneTable = (path, signal) => api
  .get('/scene/table', { params: { path }, signal })
  .then((r) => r.data);

// The grasps of `gripper`: { source: file|live, from, total, objects: { name: base64 float32 poses } }
// - `after` grasps already held are left out of a live answer (`from` says how many it did leave out).
export const getSceneGrasps = (path, after, gripper, signal) => api
  .get('/scene/grasps', { params: { path, after, gripper }, signal })
  .then((r) => r.data);

// One object's surface points for num_points, and a contact pair found the way the sampler finds
// it - preferably one `gripper` could hold.
// `normalRadius` [mm]: the contact normals averaged as the sampler's --normal_radius averages them;
// `contactPoint`: how it finds the second contact (--contact_point: sampled or exact).
export const getObjectPreview = (
  path, index, numPoints, seed, gripper, signal, meshDetail = 'full', normalRadius = 0, contactPoint = 'sampled',
) => api
  .get('/scene/object_preview', {
    params: {
      path, index, num_points: numPoints, seed, gripper, mesh_detail: meshDetail, normal_radius: normalRadius,
      contact_point: contactPoint,
    },
    signal,
  })
  .then((r) => r.data);

export const getSceneLog = (path, signal) => api
  .get('/scene/log', { params: { path }, signal, responseType: 'text' })
  .then((r) => r.data);

// Each gripper main.py samples for: { franka: { label, width, mesh, grasps (its grasps file),
// model, simple }, hand_e: ... } - model the collision mesh, simple the cylinder model, each
// { vertices, faces, offset } in its own frame - and each of `variants`, grippers with longer
// fingers (handE.js: gripperVariant, hand_e_finger20mm), their models stretched.
export const getGrippers = (variants = []) => api
  .get('/grippers', { params: new URLSearchParams(variants.map((key) => ['variant', key])) })
  .then((r) => r.data);

export const startRun = (options) => api.post('/run', { options }).then((r) => r.data);
export const stopRun = () => api.post('/stop').then((r) => r.data);

// `after`: the last output line already held; only newer ones come back.
export const getStatus = (after) => api.get('/status', { params: { after } }).then((r) => r.data);
