import { createApi } from './client';

const api = createApi('demo');

// demo_setup.py's argparse options: { options: [{ dest, flags, kind, choices, default, help, group }],
// scenes: ['/share/scenes_3/scene_0', ...], cameras: ['cameras/realsense_1280x720.json', ...],
// sphere_configs: { franka: 'graspsim:franka.yml', ur5e: 'ur5e.yml' }, robots: { franka: { label,
// base_inset, home: { joint: position }, flange }, ... }, setups: [{ name, robot, robot_yaw, table_anchor,
// table_offset, home } or { name, error }] } - sphere_configs the cuRobo config of each robot's
// collision spheres, graspsim's, named the way the sphere editor does (api/spheres.js); robots what
// the placement view draws them with; setups what --setup takes (setups/*.json).
export const getOptions = () => api.get('/options').then((r) => r.data);

// A real camera's file, as the demo recorder reads it (demo_recorder/real_camera.py): { file,
// resolution: [w, h], intrinsics: K, model, coeffs, hand_eye: { position, orientation_xyzw } | null,
// collision: its "collision" (graspsim/camera_mount.py) | null, fixed_pose: { frame, position,
// orientation_xyzw } | null - a camera next to the robot, calibrated (fixedCamera.js: filePose) }.
export const getRealCamera = (file, signal) => api
  .get('/real_camera', { params: { file }, signal })
  .then((r) => r.data);

// The camera files in cameras/: { cameras: [{ file, path, info (as getRealCamera) | undefined, mount
// (a setup can name it as a camera on the hand), error }], camera_mounts: [file, ...] }.
export const getCameras = (signal) => api.get('/cameras', { signal }).then((r) => r.data);

// The spheres graspsim plans a setup's camera on the hand with (graspsim/camera_mount.py), in the
// flange's frame: { spheres: [{ center, radius }] }. `spheres` of the argument: the robot config's by
// link (spheres.js getConfig).
export const getCameraSpheres = ({ camera, robot, fingerAxis, spheres }, signal) => api
  .post('/camera_spheres', {
    camera, robot, finger_axis: fingerAxis, spheres,
  }, { signal })
  .then((r) => r.data);

// Saves a setup (graspsim/setups.py) to setups/<name>.json - a new one or over one of the same name:
// { message, setup, setups }.
export const saveSetup = (setup) => api.post('/setups', { setup }).then((r) => r.data);

// The scenes of the form's scene directory, as a recording goes through them: { directory, setup,
// scenes: [{ name, path, object_names, problem, graspsim: (graspsim.js getScenes' results),
// objects: [names recorded], candidates, grasps, left_out: { turned, partners, unsafe, curved }
// (grasps not driven straight to), lower: { object: lowest test planned } (objects going down a test),
// demos: { episodes, complete, current } | undefined,
// run: { state, reason, episodes, failed } | null }] }.
export const getScenes = (options, signal) => api
  .post('/scenes', { options }, { signal })
  .then((r) => r.data);

export const startRun = (options) => api.post('/run', { options }).then((r) => r.data);
export const stopRun = () => api.post('/stop').then((r) => r.data);

// `after`: the last output line already held; only newer ones come back.
export const getStatus = (after, signal) => api
  .get('/status', { params: { after }, signal })
  .then((r) => r.data);

// A scene camera's latest image (rgb | depth) - of the camera of that name, without one the main
// camera; `frame` makes each new frame a new URL.
export const cameraImageUrl = (name, frame, camera = '') => `/api/demo/camera/${name}.png?${
  new URLSearchParams({ frame, ...(camera && { camera }) })}`;

// The episodes recorded for a scene with the form's setup and output directory: { directory, scene,
// setup, complete, episodes: [{ file, path, object, trajectory, grasp_index, graspsim_stage, lift,
// steps, duration, missing }], failed: [{ object, trajectory, graspsim_stage, reason, lift }] }.
export const getEpisodes = (options, scene, signal) => api
  .post('/episodes', { options, scene }, { signal })
  .then((r) => r.data);

// Deletes one episode of a scene (its bag, its entry in summary.json and index.json): { message,
// ...getEpisodes' answer as it is then }. 409 while the recording is at that scene.
export const deleteEpisode = (options, scene, path) => api
  .post('/episode/delete', { options, scene, path })
  .then((r) => r.data);

// The folders with bags of "Demo-Aufnahme (Real)": { directory, tasks: [{ task, episodes }] } - task ''
// the bags recorded without one, episodes how many.
export const getRealTasks = (signal) => api.get('/real/tasks', { signal }).then((r) => r.data);

// A task's bags, the latest first: { directory, task, episodes: [{ path, file, object, object_index,
// result, duration, recorded_at }] } - object and result only with predefined grasp poses.
export const getRealEpisodes = (task, signal) => api
  .get('/real/episodes', { params: { task }, signal })
  .then((r) => r.data);

// Moves a bag to the recordings' .trash/: { message, ...getRealEpisodes' answer as it is then }.
export const deleteRealEpisode = (path) => api.post('/real/episode/delete', { path }).then((r) => r.data);

// One episode (demo_recorder/demo_dataset.py, a real one's: real_episode.py): { path, version, steps,
// width, height, depth_range, cameras: [{ name, steps, width, height, frames, depth_range, info, poses }]
// (the main one first; name '' in an episode recorded before there could be several; frames: which of
// rgb, depth, mask it has; poses null where the bag does not say), meta, values: { time,
// 'obs/joint_pos', ..., 'action/gripper' } } - a real one without what nothing recorded.
export const getEpisode = (path, signal) => api
  .get('/episode', { params: { path }, signal })
  .then((r) => r.data);

// A camera frame of an episode: rgb, depth (in colour) or mask (transparent but the target object)
// - of the camera of that name (getEpisode's cameras), without one the main camera. `version`
// changes when the file is recorded again - the browser keeps the frames meanwhile.
export const episodeFrameUrl = (path, version, step, kind, camera = '') => `/api/demo/episode/frame?${
  new URLSearchParams({
    path, step, kind, v: version, ...(camera && { camera }),
  })}`;

// The depth of one frame of a camera as points in the robot's base frame (binary, lib/episodes.js
// parseCloud).
export const getEpisodeCloud = (path, version, step, signal, camera = '') => api
  .get('/episode/cloud', {
    params: {
      path, step, v: version, ...(camera && { camera }),
    },
    responseType: 'arraybuffer',
    signal,
  })
  .then((r) => r.data);
