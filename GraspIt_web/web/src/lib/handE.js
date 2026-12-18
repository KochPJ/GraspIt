import * as THREE from 'three';
import { meshGeometry } from './viewport';

// The Robotiq Hand-E, which the UR5e always carries in GraspSim and the demo recorder
// (graspsim/robot.py: UR5E_SPEC), for the page's 3D views: its meshes and finger joints from the
// Isaac Sim asset - public/models/hand_e.json, made by web/scripts/export_hand_e.py.
const MODEL_URL = `${import.meta.env.BASE_URL}models/hand_e.json`;

// How Isaac Sim mounts it (UR5E_SPEC: gripper_offset, gripper_orientation): its base_link at UR's
// tool0 - z out of the flange - moved 0.09165 m along z and turned 90° about x, so the fingers
// close along tool0's y.
const ON_TOOL0 = new THREE.Matrix4().makeTranslation(0, 0, 0.09165)
  .multiply(new THREE.Matrix4().makeRotationX(Math.PI / 2));

/**
 * How far a setup (graspsim/setups.py) turns the gripper about its approach axis, tool0's z [deg]:
 * finger_axis "x" 90 - the fingers then close along tool0's x - else 0.
 */
export const gripperYaw = (setup) => (setup?.finger_axis === 'x' ? 90 : 0);

// Longer fingers (graspsim/fingers.py, whose numbers these are): a setup's finger_extension [mm]
// stretches what of the fingers sticks out of the housing along the approach - in the Hand-E's own
// frame its y beyond FINGER_BASE_Y (fingers.FINGER_BASE less the mount's 0.09165 m) - so that the
// tips move out by it. GraspSim, the demo recorder and the grasp sampler stretch them alike.
const FINGER_BASE_Y = 0.10475 - 0.09165;
const FINGER_LENGTH = 0.047;
export const FINGER_EXTENSION_MIN = -20;
export const FINGER_EXTENSION_MAX = 100;
export const fingerScale = (mm) => (FINGER_LENGTH + (mm || 0) / 1000) / FINGER_LENGTH;

/**
 * Where the Hand-E is along its approach, in tool0's frame - z from the flange [m]: the front of
 * its housing, where the fingers come out (fingers.FINGER_BASE), and the fingertips, `mm` further
 * out with longer fingers (fingers.FINGER_TIP + finger_extension).
 */
export const handEDimensions = (mm = 0) => ({
  fingerBase: 0.10475,
  tip: 0.10475 + FINGER_LENGTH + (mm || 0) / 1000,
});

/** A setup's fingers: how much longer [mm] (graspsim/setups.py: finger_extension, 0 where left out). */
export const fingerExtension = (setup) => (Number.isFinite(setup?.finger_extension) ? setup.finger_extension : 0);

/**
 * The grasp sampler's name of a gripper with its fingers `mm` longer (grasp_sampler/sampler/gripper.py:
 * variant_key) - hand_e_finger20mm, its grasps in grasps_hand_e_finger20mm.hdf5; `gripper` itself at 0.
 */
export const gripperVariant = (gripper, mm) => (mm ? `${gripper}_finger${mm}mm` : gripper);

// "Hand-E, Finger +20 mm" for a variant's key, null for any other.
export function variantLabel(key) {
  const match = /^hand_e_finger(-?\d+)mm$/.exec(key || '');
  if (!match) return null;
  const mm = Number(match[1]);
  return `Hand-E, Finger ${mm > 0 ? '+' : ''}${mm} mm`;
}

let pending = null;

export function loadHandE() {
  if (!pending) {
    pending = fetch(MODEL_URL)
      .then((response) => {
        if (!response.ok) throw new Error(`${MODEL_URL}: HTTP ${response.status}`);
        return response.json();
      })
      .catch((e) => {
        pending = null;
        throw e;
      });
  }
  return pending;
}

/**
 * Where a URDF robot carries the Hand-E: { link, toTool0 } - toTool0 the turn from that link's
 * frame to tool0's - or null. A UR (its wrist_3_joint, and no fingers of its own) carries it on its
 * flange link, turned to UR's tool0 as the URDF's flange-tool0 joint turns it - without that joint's
 * offset: the page's UR5e has its tool0 0.145 m out, at the TCP (graspsim/robot.py: tcp_offset).
 */
export function handEMount(model) {
  const joints = model.joints || [];
  if (!joints.some((j) => j.name === 'wrist_3_joint') || joints.some((j) => j.type === 'prismatic')) return null;
  const toTool0 = joints.find((j) => j.parent === 'flange' && j.child === 'tool0');
  if (toTool0) return { link: 'flange', toTool0: new THREE.Matrix4().extractRotation(toTool0.origin) };
  return model.links.has('tool0') ? { link: 'tool0', toTool0: new THREE.Matrix4() } : null;
}

/**
 * The Hand-E's base_link in the mount link's frame (handEMount), turned by `yawDeg` about tool0's
 * z as a setup turns it (gripperYaw) - as graspsim's RobotSpec.with_gripper_yaw mounts it.
 */
export function handEMatrix({ toTool0 }, yawDeg = 0) {
  return toTool0.clone()
    .multiply(new THREE.Matrix4().makeRotationZ((yawDeg * Math.PI) / 180))
    .multiply(ON_TOOL0);
}

/**
 * The Hand-E as a three.js group in its base_link's frame, its fingers on their sliders
 * (Slider_1, Slider_2: 0 = 50 mm apart, 0.025 = 100 mm; GraspSim closes them to -0.025).
 * `addMaterial(material)`: the robot's, so the hand turns see-through with it.
 */
export class HandE extends THREE.Group {
  constructor(data, addMaterial) {
    super();
    this.name = 'hand_e';
    this.sliders = new Map();
    this.fingerGeometries = [];     // [{ geometry, original: Float32Array }] of the finger bodies
    data.bodies.forEach((body) => {
      const group = new THREE.Group();
      group.name = body.name;
      body.meshes.forEach((mesh) => {
        const material = new THREE.MeshStandardMaterial({
          color: new THREE.Color().setRGB(...mesh.color, THREE.SRGBColorSpace), roughness: 0.55, metalness: 0.15,
        });
        addMaterial?.(material);
        const geometry = meshGeometry(mesh);
        if (body.joint) this.fingerGeometries.push({ geometry, original: geometry.attributes.position.array.slice() });
        group.add(new THREE.Mesh(geometry, material));
      });
      if (body.joint) this.sliders.set(body.joint.name, { group, axis: new THREE.Vector3(...body.joint.axis) });
      this.add(group);
    });
  }

  // The fingers `mm` longer (fingerExtension): beyond FINGER_BASE_Y stretched along y. A body's
  // frame is base_link's at joint 0, and its slider moves it along z: y is the approach for both.
  setFingerExtension(mm) {
    const scale = fingerScale(mm);
    this.fingerGeometries.forEach(({ geometry, original }) => {
      const positions = geometry.attributes.position.array;
      for (let i = 1; i < positions.length; i += 3) {
        const y = original[i];
        positions[i] = y > FINGER_BASE_Y ? FINGER_BASE_Y + (y - FINGER_BASE_Y) * scale : y;
      }
      geometry.attributes.position.needsUpdate = true;
      geometry.computeVertexNormals();
      geometry.computeBoundingSphere();
    });
  }

  // values: joint name -> position; the sliders' are taken, missing ones at 0.
  setJointPositions(values) {
    this.sliders.forEach(({ group, axis }, name) => {
      group.position.copy(axis).multiplyScalar(values?.[name] ?? 0);
    });
  }
}
