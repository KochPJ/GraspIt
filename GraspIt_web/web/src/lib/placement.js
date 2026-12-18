// Where the robot stands at the table - graspsim/placement.py, the same here for the placement
// view. The robot stands on the table top; a setup (graspsim/setups.py) says which way it looks
// (robot_yaw, degrees from +x towards +y) and where on the table it stands (table_anchor,
// table_offset). The demo recorder keeps the robot at the world origin and moves the scene - table
// and objects - until that spot is there; so does the view.

export const DEFAULT_YAW_DEG = 135;
export const AUTO = 'auto';

// -1, 0, +1 for the table top's smallest x, its middle, its largest x - and the same for y.
export const ANCHORS = {
  xmax_ymin: [1, -1],
  xmax: [1, 0],
  xmax_ymax: [1, 1],
  ymax: [0, 1],
  xmin_ymax: [-1, 1],
  xmin: [-1, 0],
  xmin_ymin: [-1, -1],
  ymin: [0, -1],
  center: [0, 0],
};

const sign = (v) => (v > 0 ? '+' : '−');

// "Ecke +x/−y", "Kante +x", "Mitte" - as the page names an anchor.
export function anchorLabel(anchor) {
  const value = ANCHORS[anchor];
  if (!value) return anchor;
  const [ax, ay] = value;
  if (ax && ay) return `Ecke ${sign(ax)}x/${sign(ay)}y`;
  if (ax) return `Kante ${sign(ax)}x`;
  if (ay) return `Kante ${sign(ay)}y`;
  return 'Mitte';
}

// "−x/+y" for a direction of 135°: the axes it leans along, "≈" when it is none of the eight.
export function directionLabel(yawDeg) {
  const rad = (yawDeg * Math.PI) / 180;
  const lean = Math.sin(Math.PI / 8);
  const parts = [];
  if (Math.abs(Math.cos(rad)) > lean) parts.push(`${sign(Math.cos(rad))}x`);
  if (Math.abs(Math.sin(rad)) > lean) parts.push(`${sign(Math.sin(rad))}y`);
  const exact = Math.abs(yawDeg / 45 - Math.round(yawDeg / 45)) < 1e-6;
  return `${exact ? '' : '≈ '}${parts.join('/')}`;
}

// The corner or edge behind the robot: its working direction turned round, to the nearest 45°.
export function autoAnchor(yawDeg) {
  const sector = (((Math.floor((yawDeg + 180) / 45 + 0.5)) % 8) + 8) % 8;
  const angle = (sector * Math.PI) / 4;
  const key = [Math.round(Math.cos(angle)), Math.round(Math.sin(angle))].map((v) => v + 0);
  return Object.keys(ANCHORS).find((name) => ANCHORS[name][0] === key[0] && ANCHORS[name][1] === key[1]);
}

// The robot `inset` inside each edge its anchor lies on.
export function defaultOffset(anchor, inset) {
  return ANCHORS[anchor].map((a) => -a * inset + 0);
}

// A setup's name (graspsim/setups.py: NAME_RE): its file is setups/<name>.json.
export const SETUP_NAME = /^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$/;

// The view's values without a setup: what demo_setup.py does then.
// home: null - the robot's own start joints (demo_recorder/robot_specs.py: home)
export const standardDraft = (robot) => ({
  robot, robot_yaw: DEFAULT_YAW_DEG, table_anchor: AUTO, table_offset: '', finger_axis: 'y', finger_extension: 0, cameras: [], approach: 0,
  approach_mode: 'two_plans', approach_speed: 0, home: null, fixed_cameras: [],
});

/**
 * The start joints a draft stands for [rad, by joint name]: the robot's own (`standard`, its
 * robot_specs.py home - every joint of its articulation, the fingers too), each replaced by the
 * draft's where it has a number for it. Joints the robot does not have are left out.
 */
export function resolveHome(home, standard) {
  if (!standard) return null;
  return Object.fromEntries(Object.entries(standard).map(([joint, value]) => {
    const own = Number(home?.[joint]);
    return [joint, home && home[joint] != null && Number.isFinite(own) ? own : value];
  }));
}

// Whether two start poses (resolveHome) are the same, to a micro-radian.
export function sameHome(a, b) {
  if (!a || !b) return a === b;
  const keys = new Set([...Object.keys(a), ...Object.keys(b)]);
  return [...keys].every((joint) => Math.abs((a[joint] ?? NaN) - (b[joint] ?? NaN)) < 1e-6);
}

// graspsim/setups.py: MAX_CAMERAS - the most cameras on the hand a setup takes
export const MAX_CAMERAS = 4;

// A setup's cameras on the hand, as files in cameras/ (graspsim/camera_mount.py): one as "camera",
// several as "cameras" (graspsim/setups.py).
export function setupCameras(setup) {
  if (setup?.cameras) return setup.cameras.map((c) => c.file);
  return setup?.camera ? [setup.camera.file] : [];
}

// A camera file's name without .json: what the demo recorder calls its images (camera_mount.py: name).
export const cameraName = (file) => file.split('/').pop().replace(/\.json$/, '');

// graspsim/setups.py: APPROACH_MAX - the longest straight approach a setup takes [m]
export const APPROACH_MAX = 0.3;
// graspsim/setups.py: APPROACH_SPEED_MAX - the fastest straight way in a setup asks for [m/s]
export const APPROACH_SPEED_MAX = 0.5;

// A setup's values as the view edits them. Its offset is always given; where it is the robot's own
// distance from the edges (`inset`), the view keeps it so - a new anchor then gets its own.
export function setupDraft(setup, inset) {
  const anchor = setup.table_anchor === AUTO ? autoAnchor(setup.robot_yaw) : setup.table_anchor;
  const standard = defaultOffset(anchor, inset).every((v, i) => Math.abs(v - setup.table_offset[i]) < 1e-6);
  return {
    robot: setup.robot,
    robot_yaw: setup.robot_yaw,
    table_anchor: setup.table_anchor,
    table_offset: standard ? '' : formatOffset(setup.table_offset),
    // graspsim/setups.py: along which axis of the flange the fingers close - y where left out
    finger_axis: setup.finger_axis || 'y',
    // and how much longer the fingers are [mm] - 0 where left out
    finger_extension: setup.finger_extension || 0,
    // and the cameras on the hand, files in cameras/ (graspsim/camera_mount.py) - none: []
    cameras: setupCameras(setup),
    // and the straight approach into each grasp [m] - 0 (none, direct) where left out
    approach: setup.approach || 0,
    // and how: two plans (pre-grasp, then in) where left out, or one plan
    approach_mode: setup.approach_mode || 'two_plans',
    // and, with two plans, the way in's mean speed [m/s] - 0 (cuRobo's timing) where left out
    approach_speed: setup.approach_speed || 0,
    // and the start joints [rad, by joint name] - every setup has them
    home: setup.home ? { ...setup.home } : null,
    // and the cameras standing still next to the robot (fixedCamera.js) - none: []
    fixed_cameras: (setup.fixed_cameras || []).map((c) => ({
      ...c, position: [...c.position], orientation_xyzw: [...c.orientation_xyzw], scatter: { position: 0, angle: 0, ...c.scatter },
    })),
  };
}

// The names of a setup's fixed cameras (graspsim/setups.py: fixed_cameras), in its order.
export const setupFixedCameras = (setup) => (setup?.fixed_cameras || []).map((c) => c.name);

// "-0.15,0.1" -> [-0.15, 0.1]; null for an empty or broken value.
export function parseOffset(text) {
  if (text == null || String(text).trim() === '') return null;
  const parts = String(text).split(',').map((v) => Number(v.trim()));
  return parts.length === 2 && parts.every(Number.isFinite) ? parts : null;
}

export const formatOffset = ([dx, dy]) => `${+dx.toFixed(3)},${+dy.toFixed(3)}`;

/**
 * The placement of the view's values (setupDraft, standardDraft): { yaw (deg), anchor (resolved),
 * auto (anchor was auto), offset [dx, dy], ownOffset (offset was given) }. `inset`: the robot's
 * base_inset, the offset without one.
 */
export function resolvePlacement(values, inset) {
  const yaw = values.robot_yaw === '' || values.robot_yaw == null || !Number.isFinite(Number(values.robot_yaw))
    ? DEFAULT_YAW_DEG : Number(values.robot_yaw);
  const auto = !values.table_anchor || values.table_anchor === AUTO || !ANCHORS[values.table_anchor];
  const anchor = auto ? autoAnchor(yaw) : values.table_anchor;
  const given = parseOffset(values.table_offset);
  return {
    yaw, anchor, auto, offset: given || defaultOffset(anchor, inset), ownOffset: !!given,
  };
}

// The table top's anchor point in x and y; table: { min: [x, y, z], max: [x, y, z] }.
export function anchorPoint(table, anchor) {
  const [ax, ay] = ANCHORS[anchor];
  return [0, 1].map((i) => (table.min[i] + table.max[i]) / 2 + ([ax, ay][i] * (table.max[i] - table.min[i])) / 2);
}

// The (dx, dy) the scene moves by so that the anchor point plus the offset comes to the origin.
export function sceneShift(table, placement) {
  const point = anchorPoint(table, placement.anchor);
  return [-point[0] - placement.offset[0] + 0, -point[1] - placement.offset[1] + 0];
}
