import { api, buildApiUrl } from './client';

// --- calibration-capture tab -----------------------------------------------------------------
// Only served when the backend runs with DATA_ACQUIS_CALIB=1 (features.calib on /api/status).

// { camera, ready: { move, freedrive, snapshot, joints }, freedrive: { active, busy }, tcp,
//   trajectory: { name, count, dirty }, replay: { state, current, total, next_index, message,
//   run_dir, ... }, message, moving, halted }. Polled while the tab is open.
export const getCalibState = () => api.get('/calib/state').then((r) => r.data);

export const setFreedrive = (active) =>
  api.post('/calib/freedrive', { active }).then((r) => r.data);

export const recordPose = () => api.post('/calib/poses').then((r) => r.data);
export const clearPoses = () => api.delete('/calib/poses').then((r) => r.data);

// [{ name, poses, modified, error }], newest first.
export const getTrajectories = () =>
  api.get('/calib/trajectories').then((r) => r.data.trajectories ?? []);

// [{ name, modified, images: [pose index, ...] }], newest first: the run folders under captures/
// that hold colour photos.
export const getCaptures = () =>
  api.get('/calib/captures').then((r) => r.data.captures ?? []);

// A run's colour photo of one pose, as the replay stored it (full sensor frame, PNG).
export const captureImageUrl = (run, index) =>
  buildApiUrl(`/calib/captures/${encodeURIComponent(run)}/image/${index}`);

// { saved, exists, name }. exists=true and saved=false: ask, then send overwrite=true.
export const saveTrajectory = (name, overwrite = false) =>
  api.post('/calib/trajectory/save', { name, overwrite }).then((r) => r.data);

export const loadTrajectory = (name) =>
  api.post('/calib/trajectory/load', { name }).then((r) => r.data);

// start and end are 0-based list indices, end inclusive. photos=false only drives there: no
// photos, no capture folder. labels ({ objects: [key], suggested: [key], suggest_range: [min, max],
// notes }) with photos: written as captures/<run>/metadata.json; null: no metadata.json.
export const startReplay = (start, end, photos = true, labels = null) =>
  api.post('/calib/replay/start', {
    start, end, photos, labels,
  }).then((r) => r.data);

// The object catalog for "Objekte wählen": { root, available, objects: [{ key, label }],
// duplicates: [label] }. key is the image path below the catalog, e.g. "Tasse_1/Tasse_1.jpg".
export const getCalibObjects = () => api.get('/calib/objects').then((r) => r.data);

// A small JPEG of one catalog image.
export const calibObjectThumbUrl = (key) =>
  buildApiUrl(`/calib/objects/thumb?key=${encodeURIComponent(key)}`);
export const resumeReplay = () => api.post('/calib/replay/resume').then((r) => r.data);
export const pauseReplay = () => api.post('/calib/replay/pause').then((r) => r.data);

// --- grasp poses from a pendant dataset: drive onto one, without gripping ---------------------

// [{ name, modified, objects, error }], newest first; name is the path under calib_data.
export const getGraspFiles = () =>
  api.get('/calib/grasps/files').then((r) => r.data.files ?? []);

// { file, created, tcp: [x, y, z, rx, ry, rz] | null, note, highest_flange_z, tool_z_offset,
//   objects: [{ index, name, grasps: [{ rank, tests_passed, slip_mm, slip_deg, flange, tcp }] }] }
export const getGrasps = (file) =>
  api.get('/calib/grasps', { params: { file } }).then((r) => r.data);

// Straight up to the travel plane, across, straight down onto the grasp. Returns the calib state.
// tcp: null drives the file's flange poses as they are; [x, y, z, rx, ry, rz] (m, rad) drives the
// file's TCP poses with that TCP instead.
export const gotoGrasp = (file, object, rank, clearanceM, tcp) =>
  api.post('/calib/grasps/goto', {
    file, object, rank, clearance_m: clearanceM, tcp,
  }).then((r) => r.data);

// Only the straight rise to the travel plane (which depends on the TCP too).
export const liftFromGrasp = (file, clearanceM, tcp) =>
  api.post('/calib/grasps/lift', { file, clearance_m: clearanceM, tcp }).then((r) => r.data);

// Every object's rank-1 grasp in file order: onto it, grip, straight up, across at the plane until
// the grasp point is above base (dropXM, dropYM) - the same point for all - release. Returns the
// calib state; progress in state.grasp.
export const pickAllGrasps = (file, clearanceM, tcp, dropXM, dropYM) =>
  api.post('/calib/grasps/pick_all', {
    file, clearance_m: clearanceM, tcp, drop_x_m: dropXM, drop_y_m: dropYM,
  }).then((r) => r.data);

// Open the jaws (e.g. after a stopped pick and place). Returns the calib state.
export const openGripper = () => api.post('/calib/gripper/open').then((r) => r.data);

// --- grasp recordings: "Start Recording" for an acquisition task with predefined grasp poses ---
// The run's settings come from the selected task (tasks.json grasp_run), not from here. Progress
// in state.grasp.record: { task, file, total, number, name, phase ('vorbereiten' | 'aufnahme' |
// 'warten' | 'weiter' | 'fertig'), results: [{ object, name, rank, result, bag }], finishing,
// wait_s }. All three return the calib state.
export const startGraspRecording = () => api.post('/calib/grasps/record').then((r) => r.data);
// Only while the run waits for the object to be taken (phase 'warten').
export const releaseGraspRecording = () =>
  api.post('/calib/grasps/record/release').then((r) => r.data);
// No further object after the current one.
export const finishGraspRecording = () =>
  api.post('/calib/grasps/record/finish').then((r) => r.data);

// --- the teleop controller's upright alignment -------------------------------------------------

// { node, threshold_m (null while unknown), min_m, max_m, constraints, message }. Below
// threshold_m (TCP z, base frame) moveit_servo_il_controller turns the gripper upright.
export const getAlignment = () => api.get('/calib/alignment').then((r) => r.data);

// Live, until that container restarts. Returns the same shape as getAlignment.
export const setAlignment = (thresholdM) =>
  api.post('/calib/alignment', { threshold_m: thresholdM }).then((r) => r.data);

// --- registration of a capture (RegistrationPipeline: SAM-6D, then Isaac Sim) -----------------
// Only served with DATA_ACQUIS_REGISTRATION=1 (features.registration on /api/status).

// { drive: { path, mounted }, compose_file, compose_found, containers: { registration|simulation:
//   { state, exit_code, status } }, docker_error, running: [service], external, job: { state, run,
//   scene_index, started, finished, ok, message }, run: null | { name, check: { views, labels,
//   problems, warnings }, scene_index, scene_dir, status, started, finished, message, current,
//   log: [line], run_log: [line], results: null | [{ name, fitness, rmse_mm }],
//   drift: null | { name: { translation_mm, rotation_deg } } } }
export const getRegistration = (run) =>
  api.get('/calib/registration', { params: run ? { run } : {} }).then((r) => r.data);

// Copies captures/<run> to the drive as scene_<NNNN> and starts the pipeline on it.
export const startRegistration = (run) =>
  api.post('/calib/registration/start', { run }).then((r) => r.data);

// Stops the pipeline's containers, also when they were started from a shell.
export const stopRegistration = () =>
  api.post('/calib/registration/stop').then((r) => r.data);
