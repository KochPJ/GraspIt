import * as THREE from 'three';

// A URDF as the sphere editor needs it - links with their visual and collision geometry, joints
// with origin, axis, limits and mimic - and the tree cuRobo builds from it: from base_link down,
// with cuRobo's extra_links as fixed joints on top. Forward kinematics is the scene graph's
// (robotRenderer.js): parent link → joint origin → joint motion → child link.

export const MOVABLE = new Set(['revolute', 'continuous', 'prismatic']);

const childrenNamed = (el, name) => [...el.children].filter((c) => c.localName === name);
const childNamed = (el, name) => childrenNamed(el, name)[0] || null;

function numbers(text, count, fallback) {
  if (text == null) return fallback;
  const values = text.trim().split(/\s+/).map(Number);
  return values.length === count && values.every(Number.isFinite) ? values : fallback;
}

// <origin xyz rpy>: rpy turns about the fixed x, y and z axes in that order, R = Rz Ry Rx -
// three's Euler order 'ZYX'.
function originMatrix(el) {
  const origin = el && childNamed(el, 'origin');
  const xyz = numbers(origin?.getAttribute('xyz'), 3, [0, 0, 0]);
  const rpy = numbers(origin?.getAttribute('rpy'), 3, [0, 0, 0]);
  return new THREE.Matrix4().compose(
    new THREE.Vector3(...xyz),
    new THREE.Quaternion().setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX')),
    new THREE.Vector3(1, 1, 1),
  );
}

function geometryOf(el) {
  const shape = childNamed(el, 'geometry')?.children[0];
  switch (shape?.localName) {
    case 'mesh':
      return {
        type: 'mesh',
        filename: shape.getAttribute('filename') || '',
        scale: numbers(shape.getAttribute('scale'), 3, [1, 1, 1]),
      };
    case 'box':
      return { type: 'box', size: numbers(shape.getAttribute('size'), 3, [0, 0, 0]) };
    case 'cylinder':
      return { type: 'cylinder', radius: Number(shape.getAttribute('radius')) || 0, length: Number(shape.getAttribute('length')) || 0 };
    case 'sphere':
      return { type: 'sphere', radius: Number(shape.getAttribute('radius')) || 0 };
    default:
      return null;
  }
}

// <visual> or <collision> elements of a link; a colour where the URDF gives one (inline or by
// the name of a material defined at the top).
function elementsOf(link, tag, colors) {
  return childrenNamed(link, tag).map((el) => {
    const material = childNamed(el, 'material');
    const rgba = material
      && (numbers(childNamed(material, 'color')?.getAttribute('rgba'), 4, null) || colors.get(material.getAttribute('name')));
    return { origin: originMatrix(el), geometry: geometryOf(el), color: rgba || null };
  }).filter((element) => element.geometry);
}

export function parseUrdf(text) {
  const doc = new DOMParser().parseFromString(text, 'application/xml');
  const error = doc.getElementsByTagName('parsererror')[0];
  if (error) throw new Error(`Das URDF ist kein gültiges XML: ${error.textContent.trim().split('\n')[0]}`);
  const robot = doc.documentElement;
  if (robot.localName !== 'robot') throw new Error('Das URDF hat kein <robot>.');

  const colors = new Map();
  childrenNamed(robot, 'material').forEach((material) => {
    const rgba = numbers(childNamed(material, 'color')?.getAttribute('rgba'), 4, null);
    if (rgba) colors.set(material.getAttribute('name'), rgba);
  });
  const links = new Map(childrenNamed(robot, 'link').map((link) => {
    const name = link.getAttribute('name');
    return [name, { name, visuals: elementsOf(link, 'visual', colors), collisions: elementsOf(link, 'collision', colors) }];
  }));
  const joints = childrenNamed(robot, 'joint').map((joint) => {
    const limit = childNamed(joint, 'limit');
    const mimic = childNamed(joint, 'mimic');
    const axis = new THREE.Vector3(...numbers(childNamed(joint, 'axis')?.getAttribute('xyz'), 3, [1, 0, 0]));
    return {
      name: joint.getAttribute('name'),
      type: joint.getAttribute('type'),
      parent: childNamed(joint, 'parent')?.getAttribute('link'),
      child: childNamed(joint, 'child')?.getAttribute('link'),
      origin: originMatrix(joint),
      axis: axis.lengthSq() > 0 ? axis.normalize() : new THREE.Vector3(1, 0, 0),
      lower: Number(limit?.getAttribute('lower') ?? 0),
      upper: Number(limit?.getAttribute('upper') ?? 0),
      mimic: mimic && {
        joint: mimic.getAttribute('joint'),
        multiplier: Number(mimic.getAttribute('multiplier') ?? 1),
        offset: Number(mimic.getAttribute('offset') ?? 0),
      },
    };
  });
  return { links, joints };
}

/**
 * The robot cuRobo builds from a config: the links and joints below `base_link` (which sits at
 * the origin), tree order (parents first), and cuRobo's extra_links as fixed joints -
 * fixed_transform is cuRobo's pose [x, y, z, qw, qx, qy, qz] in the parent link's frame.
 */
export function robotModel(urdf, config) {
  const links = new Map(urdf.links);
  const joints = [...urdf.joints];
  const warnings = [];
  Object.entries(config.extra_links || {}).forEach(([key, extra]) => {
    const name = extra?.link_name || key;
    const t = Array.isArray(extra?.fixed_transform) && extra.fixed_transform.length === 7
      ? extra.fixed_transform.map(Number) : [0, 0, 0, 1, 0, 0, 0];
    links.set(name, { name, visuals: [], collisions: [], extra: true });
    joints.push({
      name: extra?.joint_name || `${name}_joint`,
      type: 'fixed',
      parent: extra?.parent_link_name,
      child: name,
      origin: new THREE.Matrix4().compose(
        new THREE.Vector3(t[0], t[1], t[2]),
        new THREE.Quaternion(t[4], t[5], t[6], t[3]).normalize(),
        new THREE.Vector3(1, 1, 1),
      ),
      axis: new THREE.Vector3(1, 0, 0),
      lower: 0,
      upper: 0,
      mimic: null,
    });
    if (extra?.joint_type && extra.joint_type !== 'FIXED') {
      warnings.push(`extra_links: ${name} ist ${extra.joint_type} – hier als fest verbunden gezeigt.`);
    }
  });

  const below = new Map();
  joints.forEach((joint) => {
    if (!below.has(joint.parent)) below.set(joint.parent, []);
    below.get(joint.parent).push(joint);
  });
  const children = new Set(joints.map((j) => j.child));
  const root = [...links.keys()].find((name) => !children.has(name));
  let base = config.base_link;
  if (!links.has(base)) {
    warnings.push(`base_link ${base} steht nicht im URDF – gezeigt ab ${root}.`);
    base = root;
  }

  const order = [];
  const treeJoints = [];
  const visit = (name) => {
    order.push(name);
    (below.get(name) || []).forEach((joint) => {
      if (!links.has(joint.child) || order.includes(joint.child)) return;
      treeJoints.push(joint);
      visit(joint.child);
    });
  };
  if (base) visit(base);
  return { links, joints: treeJoints, base, order: order.filter((name) => links.has(name)), warnings };
}

// The range a joint's slider covers: its limits, a full turn for a continuous joint (or a revolute
// one without limits).
export function jointRange(joint) {
  if (joint.upper > joint.lower && joint.type !== 'continuous') return [joint.lower, joint.upper];
  return joint.type === 'prismatic' ? [-0.1, 0.1] : [-Math.PI, Math.PI];
}

// The joints the user moves: movable and not following another one.
export const drivenJoints = (model) => model.joints.filter((j) => MOVABLE.has(j.type) && !j.mimic);

// Joint positions to start from: cuRobo's retract_config for its cspace joints, lock_joints for
// the locked ones, 0 (or the nearest limit) for any other.
export function startPositions(model, config, { retract = true } = {}) {
  const values = {};
  drivenJoints(model).forEach((joint) => {
    const [lo, hi] = jointRange(joint);
    values[joint.name] = Math.min(hi, Math.max(lo, 0));
  });
  if (retract) {
    const { joint_names: names = [], retract_config: positions = [] } = config.cspace || {};
    names.forEach((name, i) => {
      if (name in values && Number.isFinite(positions[i])) values[name] = positions[i];
    });
  }
  Object.entries(config.lock_joints || {}).forEach(([name, value]) => {
    if (name in values) values[name] = value;
  });
  return values;
}

// Every joint's position: the driven ones as given, a mimic joint as multiplier × its joint + offset.
export function jointPositions(model, values) {
  const byName = new Map(model.joints.map((j) => [j.name, j]));
  const position = (joint, depth = 0) => {
    if (!joint.mimic || depth > 8) return values[joint.name] ?? 0;
    const leader = byName.get(joint.mimic.joint);
    return joint.mimic.multiplier * (leader ? position(leader, depth + 1) : 0) + joint.mimic.offset;
  };
  return Object.fromEntries(model.joints.map((joint) => [joint.name, position(joint)]));
}

// A joint's motion at position q, into `matrix`.
export function jointMotion(joint, q, matrix) {
  if (joint.type === 'prismatic') return matrix.makeTranslation(joint.axis.x * q, joint.axis.y * q, joint.axis.z * q);
  if (joint.type === 'revolute' || joint.type === 'continuous') return matrix.makeRotationAxis(joint.axis, q);
  return matrix.identity();
}

// A mesh file name of the URDF as a path below cuRobo's assets: relative to asset_root_path, as
// cuRobo's join_path(asset_root_path, filename) has it. package://<package>/ is taken to mean
// asset_root_path itself; an absolute path is not reachable from here (null).
export function meshPath(filename, assetRoot) {
  const name = filename.replace(/^file:\/\//, '').replace(/^package:\/\/[^/]+\//, '');
  if (!name || name.startsWith('/')) return null;
  const parts = [];
  `${assetRoot}/${name}`.split('/').forEach((part) => {
    if (part === '..') parts.pop();
    else if (part && part !== '.') parts.push(part);
  });
  return parts.join('/');
}
