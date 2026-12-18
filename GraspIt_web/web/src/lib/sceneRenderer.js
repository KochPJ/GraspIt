import * as THREE from 'three';
import Viewport, { disposeTree, meshGeometry } from './viewport';

const GRASP_COLOR = '#37B24D';   // green, as in plot_grasps.py

/**
 * A scene and its grasps. Grasps arrive in batches - all at once from a grasps.hdf5, or a few at
 * a time while a run finds them - and are kept per object as poses; each object draws them with
 * one InstancedMesh of the current gripper model, grown (by doubling) as more arrive.
 */
export default class SceneRenderer extends Viewport {
  constructor(container) {
    super(container);
    this.content = new THREE.Group();
    this.scene.add(this.content);
    this.axes = new THREE.AxesHelper(0.1);
    this.scene.add(this.axes);

    this.objects = new Map();     // name -> THREE.Group holding the object and its grasps
    this.grasps = new Map();      // name -> { poses: Float32Array (spare capacity), count, mesh }
    this.gripper = null;          // { geometry, offset }
    this.graspMaterial = new THREE.MeshStandardMaterial({ color: GRASP_COLOR, roughness: 0.5 });
    this.graspLimit = Infinity;
    this.graspsVisible = true;
    this.matrix = new THREE.Matrix4();
  }

  // ---- scene --------------------------------------------------------------------------------

  // Replaces the objects. Grasps already received stay and are put onto the new objects - they
  // may well have arrived before the geometry did.
  setScene(geometry) {
    this.detachGraspMeshes();
    disposeTree(this.content);
    this.content.clear();
    this.objects.clear();

    geometry.objects.forEach((obj) => {
      const group = new THREE.Group();
      group.add(new THREE.Mesh(
        meshGeometry(obj),
        new THREE.MeshStandardMaterial({ color: obj.color, roughness: 0.65, metalness: 0.05, flatShading: true }),
      ));
      this.content.add(group);
      this.objects.set(obj.name, group);
    });
    this.content.add(new THREE.Mesh(
      meshGeometry(geometry.plane),
      new THREE.MeshStandardMaterial({ color: geometry.plane.color, transparent: true, opacity: 0.35, roughness: 0.9 }),
    ));

    const [lo, hi] = geometry.bounds;
    const box = new THREE.Box3(new THREE.Vector3(...lo), new THREE.Vector3(...hi));
    this.setBounds(box);
    this.axes.position.set(lo[0], lo[1], geometry.table_height);
    this.axes.scale.setScalar(Math.max(0.02, box.getSize(new THREE.Vector3()).length() * 0.15) / 0.1);

    this.grasps.forEach((entry, name) => this.drawGrasps(name, entry, 0));
    this.requestRender();
  }

  // Objects and grasps both - for switching to another scene.
  clearScene() {
    this.clearGrasps();
    disposeTree(this.content);
    this.content.clear();
    this.objects.clear();
    this.requestRender();
  }

  setObjectVisible(name, visible) {
    const group = this.objects.get(name);
    if (group) group.visible = visible;
    this.requestRender();
  }

  setAxesVisible(visible) {
    this.axes.visible = visible;
    this.requestRender();
  }

  // ---- grasps -------------------------------------------------------------------------------

  // gripper: one model of /api/grippers - its mesh in its own frame, and the shift along the
  // approach axis that puts it onto a grasp pose.
  setGripper(gripper) {
    this.detachGraspMeshes();
    this.gripper?.geometry.dispose();
    this.gripper = gripper ? { geometry: meshGeometry(gripper), offset: gripper.offset } : null;
    this.grasps.forEach((entry, name) => this.drawGrasps(name, entry, 0));
    this.requestRender();
  }

  clearGrasps() {
    this.detachGraspMeshes();
    this.grasps.clear();
    this.requestRender();
  }

  // byObject: object name -> Float32Array of 4x4 poses, column-major, appended to what is there.
  addGrasps(byObject) {
    Object.entries(byObject).forEach(([name, poses]) => {
      const added = poses.length / 16;
      if (!added) return;
      let entry = this.grasps.get(name);
      if (!entry) {
        entry = { poses: new Float32Array(0), count: 0, mesh: null };
        this.grasps.set(name, entry);
      }
      const needed = (entry.count + added) * 16;
      if (entry.poses.length < needed) {
        const grown = new Float32Array(Math.max(needed, entry.poses.length * 2, 64 * 16));
        grown.set(entry.poses.subarray(0, entry.count * 16));
        entry.poses = grown;
      }
      entry.poses.set(poses, entry.count * 16);
      const first = entry.count;
      entry.count += added;
      this.drawGrasps(name, entry, first);
    });
    this.requestRender();
  }

  graspCounts() {
    return Object.fromEntries([...this.grasps].map(([name, entry]) => [name, entry.count]));
  }

  // How many grasps to draw per object (Infinity: all) - the first ones found, which the sampler
  // finds in random surface order, so they are spread over the object already.
  setGraspLimit(limit) {
    this.graspLimit = limit;
    this.grasps.forEach((entry) => {
      if (entry.mesh) entry.mesh.count = Math.min(limit, entry.count);
    });
    this.requestRender();
  }

  setGraspsVisible(visible) {
    this.graspsVisible = visible;
    this.grasps.forEach((entry) => {
      if (entry.mesh) entry.mesh.visible = visible;
    });
    this.requestRender();
  }

  // Puts grasps first..count of one object into its InstancedMesh, replacing the mesh with a
  // bigger one when they no longer fit.
  drawGrasps(name, entry, first) {
    const group = this.objects.get(name);
    if (!group || !this.gripper) return;
    let from = first;
    const capacity = entry.poses.length / 16;
    if (!entry.mesh || entry.mesh.instanceMatrix.count < entry.count) {
      if (entry.mesh) {
        group.remove(entry.mesh);
        entry.mesh.dispose();
      }
      entry.mesh = new THREE.InstancedMesh(this.gripper.geometry, this.graspMaterial, capacity);
      // Grasps keep arriving, so a bounding sphere computed once would soon cull the new ones.
      entry.mesh.frustumCulled = false;
      group.add(entry.mesh);
      from = 0;
    }
    const { offset } = this.gripper;
    const e = this.matrix.elements;
    for (let i = from; i < entry.count; i += 1) {
      this.matrix.fromArray(entry.poses, i * 16);
      // pose = T(offset * approach) @ grasp, approach being the grasp's z axis (column 2).
      e[12] += offset * e[8];
      e[13] += offset * e[9];
      e[14] += offset * e[10];
      entry.mesh.setMatrixAt(i, this.matrix);
    }
    entry.mesh.instanceMatrix.needsUpdate = true;
    entry.mesh.count = Math.min(this.graspLimit, entry.count);
    entry.mesh.visible = this.graspsVisible;
  }

  detachGraspMeshes() {
    this.grasps.forEach((entry) => {
      if (!entry.mesh) return;
      entry.mesh.parent?.remove(entry.mesh);
      entry.mesh.dispose();
      entry.mesh = null;
    });
  }

  dispose() {
    this.detachGraspMeshes();
    this.gripper?.geometry.dispose();
    this.graspMaterial.dispose();
    super.dispose();
  }
}
