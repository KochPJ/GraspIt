// A setup's fixed cameras (graspsim/setups.py: fixed_cameras) - cameras standing still next to the
// robot, perhaps only in the simulation. Each one's pose is its optical frame (OpenCV: x right,
// y down, z along the view) from the robot's origin (base_link on the table top) along the world's
// axes - not turned with the robot's yaw - in metres, with orientation_xyzw. The page edits the
// orientation as three angles (fixedAngles, fixedOrientation):
//   pan  - which way it looks, from +x towards +y [deg]
//   tilt - how far it looks down from level [deg], 90 straight down
//   roll - how far its picture is turned about the view [deg], 0 upright (its x level)

export const MAX_FIXED_CAMERAS = 4;
// graspsim/setups.py: SCATTER_POSITION_MAX [m], SCATTER_ANGLE_MAX [deg]
export const SCATTER_POSITION_MAX = 0.2;
export const SCATTER_ANGLE_MAX = 30;
// A new camera: across the table from the robot, looking back at AIM_POINT - both from the robot's
// origin along the world's axes (the setups' robots look about along +x: robot_yaw -15°)
export const AIM_POINT = [0.45, 0, 0];
const NEW_POSITION = [1.1, 0, 0.7];
const NEW_SCATTER = { position: 0.02, angle: 3 };
// graspsim/setups.py: NAME_RE - also the camera's name in an episode
export const CAMERA_NAME = /^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$/;

const RAD = Math.PI / 180;
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const scale = (a, s) => a.map((v) => v * s);
const add = (a, b) => a.map((v, i) => v + b[i]);
const norm = (a) => Math.sqrt(dot(a, a));

// The rotation matrix (rows) of a quaternion [x, y, z, w].
export function quatMatrix([x, y, z, w]) {
  const n = Math.sqrt(x * x + y * y + z * z + w * w) || 1;
  [x, y, z, w] = [x / n, y / n, z / n, w / n];
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

// The quaternion [x, y, z, w] of a rotation matrix (rows), w >= 0.
export function matrixQuat(m) {
  const trace = m[0][0] + m[1][1] + m[2][2];
  let q;
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    q = [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, s / 4];
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    const s = Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2;
    q = [s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s];
  } else if (m[1][1] > m[2][2]) {
    const s = Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2;
    q = [(m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s];
  } else {
    const s = Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2;
    q = [(m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4, (m[1][0] - m[0][1]) / s];
  }
  const n = Math.sqrt(q.reduce((sum, v) => sum + v * v, 0));
  return q.map((v) => ((q[3] < 0 ? -v : v) / n) + 0);
}

// The level axes of a view towards `pan` [deg] tilted down by `tilt`: its direction, and its
// picture's x and y without roll.
function levelAxes(pan, tilt) {
  const p = pan * RAD;
  const t = tilt * RAD;
  const z = [Math.cos(t) * Math.cos(p), Math.cos(t) * Math.sin(p), -Math.sin(t)];
  const x0 = [Math.sin(p), -Math.cos(p), 0];
  return { z, x0, y0: cross(z, x0) };
}

// orientation_xyzw of { pan, tilt, roll } [deg].
export function fixedOrientation({ pan, tilt, roll }) {
  const { z, x0, y0 } = levelAxes(pan, tilt);
  const r = roll * RAD;
  const x = add(scale(x0, Math.cos(r)), scale(y0, Math.sin(r)));
  const y = add(scale(x0, -Math.sin(r)), scale(y0, Math.cos(r)));
  return matrixQuat([0, 1, 2].map((i) => [x[i], y[i], z[i]]));
}

// { pan, tilt, roll } [deg] of an orientation_xyzw (fixedOrientation turned round). Straight down
// or up the pan is what roll 0 has.
export function fixedAngles(q) {
  const m = quatMatrix(q);
  const col = (j) => [m[0][j], m[1][j], m[2][j]];
  const [x, , z] = [col(0), col(1), col(2)];
  const tilt = Math.asin(Math.min(1, Math.max(-1, -z[2]))) / RAD;
  const level = Math.hypot(z[0], z[1]) > 1e-6;
  const pan = level ? Math.atan2(z[1], z[0]) / RAD : Math.atan2(x[0], -x[1]) / RAD;
  const { x0, y0 } = levelAxes(pan, tilt);
  const roll = level ? Math.atan2(dot(x, y0), dot(x, x0)) / RAD : 0;
  return { pan: pan + 0, tilt: tilt + 0, roll: roll + 0 };
}

// { pan, tilt } of a camera at `position` looking at `point` (both from the robot's origin along
// the world's axes).
export function aimAt(position, point) {
  const d = point.map((v, i) => v - position[i]);
  const length = norm(d);
  if (length < 1e-6) return null;
  return { pan: Math.atan2(d[1], d[0]) / RAD, tilt: Math.asin(-d[2] / length) / RAD };
}

// A name not yet taken among `taken`: fixed_1, fixed_2 ...
export function freeName(taken) {
  for (let i = 1; ; i += 1) {
    if (!taken.includes(`fixed_${i}`)) return `fixed_${i}`;
  }
}

// A new fixed camera with the lens of `file`: where `pose` ({ position, orientation_xyzw } - the
// file's calibrated one, filePose) puts it, without one across the table from the robot, aimed at
// AIM_POINT.
export function newFixedCamera(name, file, pose = null) {
  const { pan, tilt } = aimAt(NEW_POSITION, AIM_POINT);
  return {
    name,
    file,
    position: pose ? [...pose.position] : [...NEW_POSITION],
    orientation_xyzw: pose ? [...pose.orientation_xyzw] : fixedOrientation({ pan, tilt, roll: 0 }),
    scatter: { ...NEW_SCATTER },
  };
}

const round = (v, digits) => Number(Number(v).toFixed(digits)) + 0;

// As the setup file has it (graspsim/setups.py: FixedCamera.to_dict), rounded - for saving and for
// telling whether the page changed it.
export function fixedCameraEntry(camera) {
  const entry = {
    name: camera.name,
    file: camera.file,
    position: camera.position.map((v) => round(v, 5)),
    orientation_xyzw: camera.orientation_xyzw.map((v) => round(v, 6)),
  };
  const position = round(camera.scatter?.position || 0, 4);
  const angle = round(camera.scatter?.angle || 0, 3);
  if (position || angle) entry.scatter = { position, angle };
  return entry;
}

// What is wrong with the fixed cameras, each one's in a list (null: nothing) - `handNames`: the
// names of the setup's cameras on the hand, `files`: the camera files in cameras/ (getCameras).
export function fixedCameraProblems(cameras, handNames, files) {
  const names = [...handNames, ...cameras.map((c) => c.name)];
  return cameras.map((camera) => {
    if (!CAMERA_NAME.test(camera.name || '')) return 'Name: Buchstaben, Ziffern, _ . - (nicht mit . oder - am Anfang)';
    if (names.filter((n) => n === camera.name).length > 1) return `Den Namen ${camera.name} hat schon eine andere Kamera.`;
    const file = files.find((f) => f.file === camera.file);
    if (!file) return `${camera.file || 'Keine Kameradatei'} – gibt es nicht in cameras/.`;
    if (!file.info) return `${camera.file}: ${file.error || 'keine lesbaren Intrinsics'}`;
    if (![...camera.position, ...camera.orientation_xyzw].every(Number.isFinite)) return 'Pose: keine Zahl.';
    const { position = 0, angle = 0 } = camera.scatter || {};
    if (!(position >= 0 && position <= SCATTER_POSITION_MAX + 1e-9)) return `Streuung Position: 0 bis ${SCATTER_POSITION_MAX * 100} cm`;
    if (!(angle >= 0 && angle <= SCATTER_ANGLE_MAX + 1e-9)) return `Streuung Winkel: 0 bis ${SCATTER_ANGLE_MAX}°`;
    return null;
  });
}

// Frames a camera file's calibrated pose may be in (demo_recorder/real_camera.py: FIXED_POSE_FRAMES):
// the setup's own (the robot's origin along the world's axes), the robot's base frame (base_link,
// as Isaac Sim, cuRobo, the URDF and the episodes have it) or the UR controller's "base" - base_link
// turned by 180° about z. The two of the robot are turned by its yaw into the setup's.
export const POSE_FRAMES = {
  world: 'Roboterursprung, Weltachsen (wie gespeichert)',
  base_link: 'base_link (URDF / Episoden) – mit der Roboterdrehung',
  ur_base: 'base (UR-Steuerung, 180° um z) – mit der Roboterdrehung',
};

/**
 * { position, orientation_xyzw } of a camera's optical frame in `frame` (POSE_FRAMES) as the
 * setup has it: one of the robot's frames turned by `yawDeg` (robot_yaw) into the setup's - the
 * robot's origin along the world's axes. orientation_xyzw a unit quaternion, w >= 0.
 */
export function poseInSetup({ position, orientation_xyzw: orientation }, frame = 'base_link', yawDeg = 0) {
  let p = position.map(Number);
  let quat = orientation.map(Number);
  if (frame === 'ur_base') {
    // base_link = base turned by 180° about z: x and y change sign
    p = [-p[0], -p[1], p[2]];
    const [x, y, z, w] = quat;
    quat = [-y, x, w, -z];  // (0, 0, 1, 0) * q
  }
  if (frame !== 'world') {
    // base_link into the world's axes: turned by the robot's yaw about z
    const c = Math.cos(yawDeg * RAD);
    const s = Math.sin(yawDeg * RAD);
    const turn = [[c, -s, 0], [s, c, 0], [0, 0, 1]];
    p = turn.map((row) => dot(row, p));
    const m = quatMatrix(quat);
    quat = matrixQuat(turn.map((row) => [0, 1, 2].map((j) => dot(row, [m[0][j], m[1][j], m[2][j]]))));
  }
  const sign = quat[3] < 0 ? -1 : 1;
  return { position: p.map((v) => v + 0), orientation_xyzw: quat.map((v) => v * sign + 0) };
}

/**
 * A camera file's calibrated pose next to the robot (demo_recorder/real_camera.py: fixed_pose,
 * { frame, position, orientation_xyzw }; `info` as getCameras has it) as the setup has it, turned
 * by the robot's yaw `yawDeg` - null where the file has none (or one in a frame not known here).
 */
export function filePose(info, yawDeg = 0) {
  const pose = info?.fixed_pose;
  if (!pose || !(pose.frame in POSE_FRAMES) || pose.position?.length !== 3 || pose.orientation_xyzw?.length !== 4) {
    return null;
  }
  return poseInSetup(pose, pose.frame, yawDeg);
}

// Whether a fixed camera stands where `pose` puts it - to about what the setup file keeps
// (fixedCameraEntry: 5 and 6 digits); q and -q are the same turn.
export function samePose(camera, pose) {
  if (!pose) return false;
  const close = (a, b, tolerance) => a.every((v, i) => Math.abs(v - b[i]) < tolerance);
  const q = pose.orientation_xyzw;
  return close(camera.position, pose.position, 1e-4)
    && (close(camera.orientation_xyzw, q, 1e-5) || close(camera.orientation_xyzw, q.map((v) => -v), 1e-5));
}

// "1280×720 · fx 652.5 · 89° × 58°" - a camera file's lens and its field of view.
export function lensText(info) {
  if (!info?.resolution) return '';
  const [width, height] = info.resolution;
  const fx = info.intrinsics[0][0];
  const fy = info.intrinsics[1][1];
  const fov = (size, f) => Math.round((2 * Math.atan(size / 2 / f)) / RAD);
  return `${width}×${height} · fx ${fx.toFixed(1)} · ${fov(width, fx)}° × ${fov(height, fy)}°`;
}
