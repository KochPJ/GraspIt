// The demo recorder's episodes (demo_recorder/demo_dataset.py) for the episode view: poses as
// matrices, the point cloud's buffer, the step at a time, and the plots' series.
import * as THREE from 'three';

// Poses are x, y, z, qw, qx, qy, qz - in the robot's base frame.
export function poseMatrix(pose) {
  const [x, y, z, qw, qx, qy, qz] = pose;
  return new THREE.Matrix4().compose(
    new THREE.Vector3(x, y, z),
    new THREE.Quaternion(qx, qy, qz, qw).normalize(),
    new THREE.Vector3(1, 1, 1),
  );
}

// demo_episodes.cloud: uint32 N, N x 3 float32 positions, N x 3 uint8 colours, N uint8 target.
export function parseCloud(buffer) {
  const count = new DataView(buffer).getUint32(0, true);
  const positions = new Float32Array(buffer, 4, count * 3);
  const colors = new Uint8Array(buffer, 4 + count * 12, count * 3);
  const target = new Uint8Array(buffer, 4 + count * 15, count);
  return {
    count, positions, colors, target,
  };
}

// The last step at or before `t` [s].
export function stepAt(times, t) {
  let lo = 0;
  let hi = times.length - 1;
  if (hi < 0 || t <= times[0]) return 0;
  while (lo < hi) {
    const mid = Math.ceil((lo + hi) / 2);
    if (times[mid] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

// Joint name -> position of one step.
export const jointsAt = (names, row) => Object.fromEntries(names.map((name, i) => [name, row[i]]));

// "shoulder_pan_joint" -> "shoulder_pan", "panda_joint3" -> "Gelenk 3"
export function jointLabel(name) {
  const panda = /^panda_joint(\d+)$/.exec(name);
  if (panda) return `Gelenk ${panda[1]}`;
  return name.replace(/_joint$/, '');
}

export const JOINT_COLORS = ['#1971C2', '#E03131', '#2F9E44', '#F08C00', '#7048E8', '#0C8599', '#C2255C'];
export const GRIPPER_CLOSED_COLOR = '#F76707';
export const TARGET_COLOR = '#FF00C8';      // the target object: the mask's colour (demo_episodes.MASK_RGBA)
export const OTHER_OBJECT_COLOR = '#ADB5BD';
export const TCP_COLOR = '#1971C2';
export const OBJECT_PATH_COLOR = '#2F9E44';

const deg = (rad) => (rad * 180) / Math.PI;
const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

// Where the gripper was commanded closed: [[from, to]] in seconds.
function closedBands(times, gripper) {
  const bands = [];
  let start = null;
  gripper.forEach((value, i) => {
    if (value && start === null) start = times[i];
    if (!value && start !== null) {
      bands.push([start, times[i]]);
      start = null;
    }
  });
  if (start !== null) bands.push([start, times[times.length - 1]]);
  return bands;
}

/**
 * The plots of an episode: [{ key, title, unit, digits, series: [{ label, color, values, times?,
 * dashed }] }] and the bands where the gripper was commanded closed. The action of step t is the
 * arm's target for step t+1 (demo_dataset.py) - drawn there, where it should have been reached.
 * A real episode has no targets, and may be without joints, gripper or object: only what it has.
 */
export function episodePlots(episode) {
  const { meta, values } = episode;
  const times = values.time;
  const steps = times.length;
  const names = meta.joint_names || [];
  const arm = meta.arm_joint_names || [];
  const armIndex = arm.map((name) => names.indexOf(name));
  const obs = values['obs/joint_pos'];
  const action = values['action/joint_pos'];
  const dt = steps > 1 ? times[1] - times[0] : 1 / (meta.record_hz || 15);
  const nextTimes = times.map((t, i) => (i + 1 < steps ? times[i + 1] : t + dt));

  const joints = (obs ? arm : []).map((name, j) => ({
    label: jointLabel(name),
    color: JOINT_COLORS[j % JOINT_COLORS.length],
    values: obs.map((row) => deg(row[armIndex[j]])),
  }));
  const targets = obs && action ? arm.map((name, j) => ({
    label: `${jointLabel(name)} Soll`,
    color: JOINT_COLORS[j % JOINT_COLORS.length],
    values: action.map((row) => deg(row[j])),
    times: nextTimes,
    dashed: true,
    legend: false,
  })) : [];
  // How far the arm stayed from its target: at step t+1, the largest joint's
  const error = obs && action ? action.map((row, t) => (t + 1 < steps
    ? Math.max(...row.map((q, j) => Math.abs(deg(q - obs[t + 1][armIndex[j]]))))
    : NaN)) : [];

  const tcp = values['obs/tcp_pose'];
  const object = values['obs/object_pose'];
  const width = values['obs/gripper_width'];
  const plots = [
    obs && {
      key: 'joints',
      title: action ? 'Gelenkwinkel – Ist (durchgezogen), Soll (gestrichelt, eingetragen beim Zielschritt)' : 'Gelenkwinkel',
      unit: '°',
      digits: 1,
      series: [...joints, ...targets],
    },
    obs && action && {
      key: 'error',
      title: 'Soll − Ist (größte Gelenkabweichung)',
      unit: '°',
      digits: 2,
      series: [{ label: 'Abweichung', color: '#495057', values: error, times: nextTimes }],
    },
    width && {
      key: 'gripper',
      title: 'Greifer: Abstand der Fingerspitzen',
      unit: 'mm',
      digits: 1,
      series: [{ label: 'Öffnung', color: GRIPPER_CLOSED_COLOR, values: width.map((w) => w * 1000) }],
    },
    tcp && {
      key: 'heights',
      title: object ? 'Höhe über dem Tisch und Abstand TCP – Objekt' : 'Höhe über der Roboterbasis',
      unit: 'cm',
      digits: 1,
      series: [
        { label: 'TCP', color: TCP_COLOR, values: tcp.map((p) => p[2] * 100) },
        ...(object ? [
          { label: 'Objekt', color: OBJECT_PATH_COLOR, values: object.map((p) => p[2] * 100) },
          {
            label: 'Abstand', color: TARGET_COLOR, values: tcp.map((p, i) => distance(p, object[i]) * 100), dashed: true,
          },
        ] : []),
      ],
    },
  ].filter(Boolean);
  return { plots, bands: closedBands(times, values['action/gripper'] || []) };
}

export function formatNumber(value, digits) {
  return Number.isFinite(value)
    ? value.toLocaleString('de-DE', { minimumFractionDigits: digits, maximumFractionDigits: digits })
    : '–';
}

// The depth images' colours, near to far (demo_dataset.py: DEPTH_RAMP), as a CSS gradient.
export const DEPTH_GRADIENT = `linear-gradient(to right, ${[
  [122, 4, 3], [229, 74, 21], [251, 185, 56], [164, 252, 60], [26, 228, 182], [62, 155, 254], [48, 18, 59],
].map(([r, g, b]) => `rgb(${r}, ${g}, ${b})`).join(', ')})`;
