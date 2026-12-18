import { createApi } from './client';

// The Registrierung page's backend: the registrierung service (data_acquisition's api_server with
// only its calibration routes on, registrierung/ - see docker-compose.yml). nginx forwards
// /api/registrierung/* to its /api/*, so everything below is that server's /api/... as the
// data_acquisition GUI of cali_demo calls it (calib.js and the shared part of dataAcquis.js there).
const api = createApi('registrierung');

const buildApiUrl = (path) => `/api/registrierung${path}`;

// --- the backend as a whole (dataAcquis.js) ----------------------------------------------------

// { features: { calib, registration, robot, ... }, cameras: [{ name, stale }], halted, paused,
//   moving, ... }. Polled while the page is open.
export const getStatus = (signal) => api.get('/status', { signal }).then((r) => r.data);

// The software stop: halts every arm motion this backend drives. Not a safety function - the
// pendant e-stop is. continue clears it, cancel clears it and drops what was interrupted.
export const stopRobot = () => api.post('/robot/stop').then((r) => r.data);
export const continueRobot = () => api.post('/robot/continue').then((r) => r.data);
export const cancelRobot = () => api.post('/robot/cancel').then((r) => r.data);

// One camera of DATA_ACQUIS_CAMERAS as MJPEG, for an <img>.
export const buildCameraStreamUrl = (name) => buildApiUrl(`/camera/${encodeURIComponent(name)}/stream`);
// Its latest frame, one JPEG (503 while there is none) - for small views that fetch it again and
// again: a browser keeps only six connections to one host, so not every camera can hold a stream.
export const buildCameraFrameUrl = (name, n) =>
  buildApiUrl(`/camera/${encodeURIComponent(name)}/frame?n=${n}`);

// The tab's chip in the app bar (App.jsx): a replay or a grasp run that drives the arm is 'running'
// - not a grasp recording, which is the "Demo-Aufnahme (Real)" tab's (getDemoRealTabStatus).
export const getTabStatus = () => api.get('/calib/state').then((r) => {
  const s = r.data;
  const running = s?.replay?.state === 'running' || (s?.grasp?.state === 'running' && !s?.grasp?.record);
  return { state: running ? 'running' : 'idle' };
});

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

// [{ name, modified, objects, error, source }], newest first. source 'calib_data': name is the
// path under calib_data; 'graspsim': GraspSim's pendant export of a registered scene, name
// "real_scenes/scene_<k>/setups/<setup>/pendant_dataset.<test set>.json".
export const getGraspFiles = () =>
  api.get('/calib/grasps/files').then((r) => r.data.files ?? []);

// GraspSim's pendant export of a registered scene (`path` as graspsim's /pendant_export response
// names it: /share/real_scenes/scene_<k>/...) copied into the capture registered as that scene,
// captures/<run>/ - an earlier copy of the same name is replaced. { run, name }: name as
// getGraspFiles lists it.
export const copyGraspsToCapture = (path) =>
  api.post('/calib/grasps/to_capture', { path }).then((r) => r.data);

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
// The arm's fixed start position (the one "Demo-Aufnahme (Real)" drives to), one PTP over the
// joints. Refused while the gripper is still down at a grasp. Returns the calib state.
export const driveToStartPosition = () => api.post('/calib/start_position').then((r) => r.data);
// Close the jaws where the arm stands. Returns the calib state; its message says whether they
// stopped on an object.
export const closeGripper = () => api.post('/calib/gripper/close').then((r) => r.data);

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

// --- "Demo-Aufnahme (Real)": the data_acquisition GUI's recording tab ---------------------------
// Bags through the recorder service (docker-compose.yml), one task at a time: its topics, its
// stages, and optionally predefined grasp poses (grasp_run), for which "Aufnahme starten" runs
// startGraspRecording above instead of a plain recording.

export const startRecording = () => api.post('/recording/start').then((r) => r.data);
export const stopRecording = () => api.post('/recording/stop').then((r) => r.data);

// The task's waypoints, one after the other / its start position. Answer once the arm is there.
export const moveToStartPosition = () => api.post('/robot/move_to_start').then((r) => r.data);
export const followTrajectory = () => api.post('/robot/follow_trajectory').then((r) => r.data);
// { pendant_equivalent: { x_mm, y_mm, z_mm, rx_rad, ry_rad, rz_rad }, ... }
export const getCurrentPose = () => api.get('/robot/current_pose').then((r) => r.data);

// { topics: [{ name, types, live, default }], selected: [name] }
export const getTopics = () => api.get('/topics').then((r) => r.data);

// { <name>: { topics, stage_labels, waypoints, grasp_run, ... } }
export const getTasks = () => api.get('/tasks').then((r) => r.data);
// graspRun: { file, clearance_m, tcp } for predefined grasp poses, null for none, undefined to
// leave the task's as they are. Returns all tasks.
export const saveTask = (name, topics, stageLabels, waypoints, graspRun) =>
  api.post('/tasks', {
    name,
    topics,
    stage_labels: stageLabels,
    waypoints,
    ...(graspRun === undefined ? {} : { grasp_run: graspRun }),
  }).then((r) => r.data);
// Makes it the current task and hands its topics and name to the recorder.
export const loadTask = (name) =>
  api.post(`/tasks/${encodeURIComponent(name)}/load`).then((r) => r.data);

// Deletes the task, not its recordings; the current task is then none. Returns the remaining tasks.
export const deleteTask = (name) =>
  api.delete(`/tasks/${encodeURIComponent(name)}`).then((r) => r.data);

export const getWaypoints = () => api.get('/waypoints').then((r) => r.data.waypoints ?? []);

// { current_stage, log: [{ stage, timestamp }], known_labels }
export const getStage = () => api.get('/stage').then((r) => r.data);
export const selectStage = (stage) => api.post('/stage', { stage }).then((r) => r.data);

// The tab's chip: a recording or a grasp recording run is 'running'.
export const getDemoRealTabStatus = () => Promise.all([
  api.get('/status').then((r) => r.data),
  api.get('/calib/state').then((r) => r.data).catch(() => null),
]).then(([status, calib]) => {
  const graspRecording = calib?.grasp?.state === 'running' && !!calib?.grasp?.record;
  return { state: status?.recording || graspRecording ? 'running' : 'idle' };
});
