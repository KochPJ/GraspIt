import { api, buildApiUrl } from './client';

export const getStatus = (signal) => api.get('/status', { signal }).then((r) => r.data);

export const startRecording = () => api.post('/recording/start').then((r) => r.data);
export const stopRecording = () => api.post('/recording/stop').then((r) => r.data);

export const moveToStartPosition = () => api.post('/robot/move_to_start').then((r) => r.data);
export const followTrajectory = () => api.post('/robot/follow_trajectory').then((r) => r.data);
export const getCurrentPose = () => api.get('/robot/current_pose').then((r) => r.data);

// SOFTWARE stop - not a safety function; the pendant e-stop is. Stop halts every arm motion the
// backend drives and answers at once: `arm.success` false means ur_mover did not confirm it.
// Continue re-runs a paused voice chain from the interrupted step; cancel drops it. Click-to-move
// and Follow Trajectory are cancelled by a stop, never resumed.
export const stopRobot = () => api.post('/robot/stop').then((r) => r.data);
export const continueRobot = () => api.post('/robot/continue').then((r) => r.data);
export const cancelRobot = () => api.post('/robot/cancel').then((r) => r.data);

export const getCameras = () => api.get('/cameras').then((r) => r.data.cameras ?? []);
export const buildCameraStreamUrl = (name) => buildApiUrl(`/camera/${encodeURIComponent(name)}/stream`);

// The work-plane height pixel_to_base_node is using RIGHT NOW, in metres, plus the height
// it was launched with as `configured_plane_z`. Returns { plane_z: null } when the node has
// not been reached - show "node default", do not invent a number, because this is the
// height the tool descends to.
export const getPlaneZ = () => api.get('/vision/plane_z').then((r) => r.data);

// Move the work plane, in metres. Nothing moves now, but this is where the tool will come
// down next - for a click here, and equally for a spoken command nobody is watching, since
// both read this one parameter. Objects already detected keep positions computed on the old
// plane, so re-detect afterwards. Rejected (400) if the value is not plausibly metres.
export const setPlaneZ = (planeZ) =>
  api.put('/vision/plane_z', { plane_z: planeZ }).then((r) => r.data);

// Reproject a pixel in the CirLog image onto the work plane. Read-only, nothing moves.
// u/v are pixels in the *published* image, not in the scaled-to-fit <img> element — see
// pixelFromClick() in CameraStreamCard.jsx.
export const pixelToBase = (u, v, planeZ) =>
  api.post('/vision/pixel_to_base', { u, v, plane_z: planeZ ?? null }).then((r) => r.data);

// THIS MOVES THE ROBOT. Keep the option names in sync with MoveToPixelIn in api_server.py.
// descend:false travels over the target in X/Y at the tool's current height; descend:true
// does that and then lowers to the work plane. Neither retreats afterwards.
//
// graspAngle is GraspRect.angle in radians, straight from detectGrasp(). Pass it and the
// wrist turns so the jaws close along the grasp and the tool goes exactly vertical; leave
// it out and orientation behaves exactly as it did before grasp detection existed.
//
// toolDown without a graspAngle puts the tool exactly vertical but keeps its current yaw —
// a manual click that was not dragged.
export const moveToPixel = (u, v, { planeZ, gripper, descend, graspAngle, toolDown } = {}) =>
  api
    .post('/vision/move_to_pixel', {
      u,
      v,
      plane_z: planeZ ?? null,
      gripper: gripper ?? 'none',
      descend: descend !== false,
      grasp_angle: graspAngle ?? null,
      tool_down: Boolean(toolDown),
    })
    .then((r) => r.data);

// Dry run: which wrist yaw would this grasp angle command? Nothing moves. Used to show
// the operator the orientation before committing, and to calibrate grasp_yaw_offset_rad.
export const graspYaw = (u, v, graspAngle, planeZ) =>
  api
    .post('/vision/grasp_yaw', { u, v, grasp_angle: graspAngle, plane_z: planeZ ?? null })
    .then((r) => r.data);

// --- instrument detection (the CirLog camera's own detector) ----------------------
// Start the camera's live-detection pipeline over `roi`, given in published-image pixels
// like every other rectangle here. imageWidth/imageHeight are the stream's natural size;
// the backend needs them to normalise the region for the camera's own API.
export const startInstruments = (roi, imageWidth, imageHeight) =>
  api
    .post('/vision/instruments/start', {
      roi: roi ?? null,
      image_width: imageWidth,
      image_height: imageHeight,
    })
    .then((r) => r.data);

export const stopInstruments = () => api.post('/vision/instruments/stop').then((r) => r.data);

// One detection cycle: which instruments are on the tray and where. No grasps.
export const detectInstruments = ({ waitForNext } = {}) =>
  api
    .post('/vision/instruments/detect', { wait_for_next: waitForNext !== false })
    .then((r) => r.data);

// Detect instruments, then grasp rectangles inside each one. Returns
// { instruments: [{ detection, grasps, error }], ... }. Slow — one grasp pass per object,
// each waiting on a fresh 0.5 Hz frame.
export const instrumentGrasps = ({ waitForNext, numGrasps, qThreshold } = {}) =>
  api
    .post('/vision/instruments/grasps', {
      wait_for_next: waitForNext !== false,
      num_grasps: numGrasps ?? 0,
      q_threshold: qThreshold ?? null,
    })
    .then((r) => r.data);

// Detect grasp rectangles in the current CirLog frame. Read-only, nothing moves.
// `roi` is {x, y, width, height} in published-image pixels and narrows where the detector
// looks — without it, it happily locks onto cables and the robot arm. Returned grasp
// centres are FULL-FRAME pixels regardless of the ROI, so they can be handed straight to
// pixelToBase()/moveToPixel() with no offset arithmetic.
export const detectGrasp = (roi, { numGrasps, qThreshold } = {}) =>
  api
    .post('/vision/detect_grasp', {
      roi: roi ?? null,
      num_grasps: numGrasps ?? 0,
      q_threshold: qThreshold ?? null,
    })
    .then((r) => r.data);

export const getTopics = () => api.get('/topics').then((r) => r.data);
export const setSelectedTopics = (topics) =>
  api.post('/topics/selected', { topics }).then((r) => r.data);

export const getTasks = () => api.get('/tasks').then((r) => r.data);
// graspRun: { file, clearance_m, tcp } for predefined grasp poses, null for none, undefined to
// leave the task's as they are.
export const saveTask = (name, topics, stageLabels, waypoints, graspRun) =>
  api.post('/tasks', {
    name,
    topics,
    stage_labels: stageLabels,
    waypoints,
    ...(graspRun === undefined ? {} : { grasp_run: graspRun }),
  }).then((r) => r.data);
export const loadTask = (name) =>
  api.post(`/tasks/${encodeURIComponent(name)}/load`).then((r) => r.data);

export const getWaypoints = () => api.get('/waypoints').then((r) => r.data.waypoints ?? []);
export const setWaypoints = (waypoints) =>
  api.put('/waypoints', { waypoints }).then((r) => r.data.waypoints ?? []);

export const getStage = () => api.get('/stage').then((r) => r.data);
export const selectStage = (stage) => api.post('/stage', { stage }).then((r) => r.data);
export const setStageLabels = (labels) => api.post('/stage/labels', { labels }).then((r) => r.data);

// --- scene: detected objects + operator-defined containers (Ablageorte) ------------
// The scene is the system's memory of the bench. Detection results used to live only in this
// component's state and vanish on reload; containers did not exist at all. Both are now stored
// backend-side and are also readable over ROS (/scene/get_scene, latched /scene/state), so the
// GUI is one reader among several rather than the only place the information exists.

// Everything at once: objects + containers. Instant — it serves what is stored and does not
// touch the camera.
export const getScene = () => api.get('/scene').then((r) => r.data);

// Re-detect, re-grasp, re-reproject and store. Slow (seconds) for the same reason
// instrumentGrasps() is: one grasp pass per object against a 0.5 Hz camera.
export const refreshScene = ({ waitForNext, numGrasps, qThreshold } = {}) =>
  api
    .post('/scene/refresh', {
      wait_for_next: waitForNext !== false,
      num_grasps: numGrasps ?? 0,
      q_threshold: qThreshold ?? null,
    })
    .then((r) => r.data);

// The stored detection: the same objects the GUI's own "Detect instruments" produces, but
// readable by anything. Polled by App.jsx when /api/status reports a new objects_revision, which is
// how a detection triggered elsewhere — by a voice command, say — reaches the operator's screen.
export const getSceneObjects = () => api.get('/scene/objects').then((r) => r.data);

// Discard the stored detection. Shared state — every reader of the scene, ROS included,
// stops seeing those objects. Containers and the held object are untouched.
export const clearSceneObjects = () => api.delete('/scene/objects').then((r) => r.data);

// --- detection region ------------------------------------------------------------
// The rectangle the camera's instrument detector searches. It describes the physical work area,
// so it changes rarely — but it used to live ONLY in this browser's localStorage, which meant
// nothing on the robot could start a detection by itself and the first voice command after a
// restart always failed. The server copy is now the authoritative one.
export const getDetectionRegion = () =>
  api.get('/scene/detection_region').then((r) => r.data.detection_region ?? null);

// Records where to look. Starts nothing and moves nothing — dragging a box says where the work
// area is, it does not ask for a round of inference. (Pressing Detect instruments records it too,
// via /vision/instruments/start, so either route teaches the robot the same thing.)
export const saveDetectionRegion = (roi, imageWidth, imageHeight) =>
  api
    .put('/scene/detection_region', {
      roi: roi ?? null,
      image_width: imageWidth,
      image_height: imageHeight,
    })
    .then((r) => r.data.detection_region ?? null);

// --- instrument names ------------------------------------------------------------
// The catalogue code -> spoken name table ("BT266R" -> "Schere"). The camera reports codes, and a
// code is a poor thing to say out loud or to hand to Whisper, so this is what makes a voice
// command sound like German. A code that is NOT in the table keeps working and is spoken as the
// code itself — an empty table is the supported default, not a broken state.
// Returns { names, placements }: what to call each catalogue code, and which Ablageort that kind
// of instrument belongs in. Both optional per code and independent — a code can be named without
// being assigned a place, or assigned one without being named.
export const getInstrumentNames = () => api.get('/scene/names').then((r) => r.data);

// Replaces the WHOLE table in one request, which is why the panel edits locally and saves once.
// The backend relabels everything already in the scene and bumps the objects stamp, so the
// overlay and the spoken vocabulary change without waiting for another detection — and any voice
// command interpreted against the old names is refused rather than silently re-pointed.
export const setInstrumentNames = (names, placements) =>
  api.put('/scene/names', { names, placements }).then((r) => r.data);

export const getContainers = () => api.get('/scene/containers').then((r) => r.data.containers ?? []);

// Create (omit id) or update (pass it) a container from four corners drawn on the stream.
//
// `polygon` is four {u, v} points in published-image pixels — the same convention as every click
// and the search region. Four free points rather than a box because a rectangle ON THE BENCH
// arrives on screen as a trapezoid: the camera looks at the work surface from an angle, so only
// free corners can trace the real shape. That is also what makes the backend's "longest edge"
// meaningful, which is the direction instruments get laid down in.
//
// imageWidth/imageHeight are the stream's naturalWidth/naturalHeight: the corners only mean
// something against the resolution they were drawn at.
//
// The backend reprojects the corners and the centre onto the work plane, so this needs the
// camera and pixel_to_base_node alive. A partly-failed reprojection still saves, with `warning`.
export const saveContainer = ({ id, name, polygon, imageWidth, imageHeight, placeHeightM }) =>
  api
    .post('/scene/containers', {
      id: id ?? null,
      name,
      polygon,
      image_width: imageWidth,
      image_height: imageHeight,
      place_height_m: placeHeightM,
    })
    .then((r) => r.data);

export const deleteContainer = (id) =>
  api.delete(`/scene/containers/${encodeURIComponent(id)}`).then((r) => r.data);

// Re-derive every container's base-frame geometry from its stored rectangle. For after the
// camera is recalibrated or moved: the rectangles are still right, the metres are not.
export const reprojectContainers = () =>
  api.post('/scene/containers/reproject').then((r) => r.data.containers ?? []);
