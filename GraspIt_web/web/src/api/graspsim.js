import { createApi } from './client';

const api = createApi('graspsim');

// graspsim.py's argparse options: { options: [{ dest, flags, kind: flag|choice|int|float|str,
// choices, default, help }], robot_configs: ['robot_configs/config.toml', ...],
// robot_config_info: { 'robot_configs/ur5e.toml': { robot: 'ur5e', sphere_config: 'ur5e.yml' }, ... },
// robot_defaults: { franka: 'graspsim:franka.yml', ur5e: 'ur5e.yml' }, gpus: [{ index, name,
// memory_total_mb, memory_used_mb }] } - sphere_config and robot_defaults name configs the way the
// sphere editor does (api/spheres.js); gpus are the container's, as nvidia-smi counts them (--gpu);
// test_sets: the standard and those in test_sets/ ({ name, tests, builtin } or { name, error }),
// test_spec: their types and parameters (graspsim/test_sets.py: spec).
export const getOptions = () => api.get('/options').then((r) => r.data);

// The scenes of the form's scene directory in graspsim's order: { directory, robot, setup, scenes:
// [{ name, path, object_names, done (the file that makes it done for a run like this, or null),
// planned: [trajectory files], results: { dataset, trajectories, tested, test_set, tests: [{ name,
// type }], stages: { <test name>: passed }, objects: { index: stages } } | null, problem,
// run: { state } | null }] } - the results of the form's test set (--tests).
export const getScenes = (options, signal) => api
  .post('/scenes', { options }, { signal })
  .then((r) => r.data);

export const startRun = (options) => api.post('/run', { options }).then((r) => r.data);

// A test set from the editor (graspsim/test_sets.py), saved as test_sets/<name>.json.
export const saveTestSet = (testSet) => api.post('/test_sets', { test_set: testSet }).then((r) => r.data);

// For a trial run: a scene's objects in graspsim's order with their grasp poses and the
// trajectories a trial of `grasps` would test - { planned (file or null), objects: [{ index, name,
// poses, trajectories }] } for the form's options (its setup).
export const getTrialObjects = ({ options, scene, grasps }, signal) => api
  .post('/trial_objects', { options, scene, grasps }, { signal })
  .then((r) => r.data);

// A trial run of the editor's draft: the form's options, the draft (not saved), one scene's
// object (graspsim's index) and how many of its trajectories - nothing written.
export const startTrial = ({
  options, testSet, scene, object, grasps,
}) => api.post('/trial', {
  options, test_set: testSet, scene, object, grasps,
}).then((r) => r.data);
export const stopRun = () => api.post('/stop').then((r) => r.data);

// A scene's best grasps in the UR controller's Base frame (graspsim's pendant_export.py) for the
// form's setup and test set: { data: { objects: [{ name, grasps: [{ rank, tests_passed, slip_mm,
// slip_deg, tcp_p, flange_p, ... }] }], tests, tcp_p, warnings, ... }, csv, files } - both files
// are written next to the scene's dataset as well.
// `tcpMm`: the pendant's TCP along the flange's z [mm] where it is not the setup's (only the flange
// poses depend on it); empty: the setup's.
// `simHeightMm`: each grasp's height above the table from the simulation plus this [mm], in place of
// the registration's; null: the registration's.
export const exportPendant = ({
  options, scene, perObject, allTests, tcpMm, simHeightMm = null,
}) => api.post('/pendant_export', {
  options,
  scene,
  per_object: perObject,
  all_tests: allTests,
  tcp_mm: tcpMm === '' ? null : tcpMm,
  sim_height_mm: simHeightMm,
}).then((r) => r.data);

// `after`: the last output line already held; only newer ones come back.
export const getStatus = (after, signal) => api
  .get('/status', { params: { after }, signal })
  .then((r) => r.data);
