import * as THREE from 'three';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { selfCollisions } from './spheres';
import UrdfRobot from './urdfRobot';
import Viewport from './viewport';

const MESH_COLOR = '#CED4DA';
const SELECTED_COLOR = '#FAB005';
const COLLISION_COLOR = '#E03131';
const FRAME_SIZE = 0.06;
const ACTIVE_FRAME_SIZE = 0.12;
// Below this a sphere would vanish on screen (cuRobo itself makes a radius in (-1, 0] 1 mm).
const MIN_DRAWN_RADIUS = 0.001;
// A press that moves less than this is a click, not a turn of the view.
const CLICK_SLOP_PX = 5;

const sphereKey = (link, index) => `${link}\n${index}`;

/**
 * A robot from a URDF (robotModel in urdf.js, drawn by UrdfRobot) with its cuRobo collision
 * spheres, for editing them.
 *
 * Each link's group - in its own frame - holds, beside its visual and its collision meshes, a group
 * with its spheres and a small axes helper: the spheres' frame, the link's own - for the link that
 * carries the gripper (the config's ee_link) turned with it as a setup mounts it (setGripperYaw).
 *
 * The page talks to it through `handlers.current` (a React ref, so it always calls the latest):
 * onSelect(link, index | null) for a click on a sphere, on a link's mesh (index null) or on nothing
 * (link null), onAddAt(link, point, normal) for a double click on a mesh (both in the link's frame),
 * onMove / onMoveEnd(link, index, center) while and after the gizmo drags a sphere, onMeshes(progress)
 * and onCollisions(hits).
 */
export default class RobotRenderer extends Viewport {
  constructor(container, handlers) {
    super(container);
    this.handlers = handlers;
    this.robot = null;              // UrdfRobot

    this.links = new Map();         // name -> { group, visual, collision, spheres, axes, meshes: [] }
    this.model = null;

    this.sphereGeometry = new THREE.SphereGeometry(1, 32, 16);
    this.linkMaterials = new Map();
    this.selectedMaterial = this.sphereMaterial(SELECTED_COLOR);
    this.collisionMaterial = this.sphereMaterial(COLLISION_COLOR);
    this.selection = null;
    this.colliding = new Set();
    this.collisionRules = null;
    this.radiusOffset = () => 0;
    this.meshMode = 'visual';
    this.robotOpacity = 1;
    this.sphereOpacity = 0.45;
    this.framesVisible = false;
    this.hidden = new Set();
    this.gripperYaw = { yaw: 0, link: null };

    this.activeAxes = new THREE.AxesHelper(ACTIVE_FRAME_SIZE);
    this.activeAxes.material.depthTest = false;
    this.activeAxes.renderOrder = 2;

    this.transform = new TransformControls(this.camera, this.renderer.domElement);
    this.transform.setSize(0.75);
    this.transform.setSpace('local');
    this.transform.addEventListener('change', () => this.requestRender());
    this.transform.addEventListener('dragging-changed', (e) => {
      this.controls.enabled = !e.value;
      this.dragging = e.value;
      const mesh = this.transform.object;
      if (!e.value && mesh) this.handlers.current.onMoveEnd?.(mesh.userData.link, mesh.userData.index, mesh.position.toArray());
    });
    this.transform.addEventListener('objectChange', () => {
      const mesh = this.transform.object;
      if (!mesh) return;
      this.updateCollisions();
      this.handlers.current.onMove?.(mesh.userData.link, mesh.userData.index, mesh.position.toArray());
    });
    this.scene.add(this.transform.getHelper());

    this.raycaster = new THREE.Raycaster();
    this.pointer = new THREE.Vector2();
    this.down = null;
    const canvas = this.renderer.domElement;
    // After TransformControls' own listeners: at pointerdown it already knows whether the press is on the gizmo.
    this.onPointerDown = (e) => {
      this.down = { x: e.clientX, y: e.clientY, button: e.button, gizmo: this.transform.dragging || this.transform.axis !== null };
    };
    this.onPointerUp = (e) => this.click(e);
    this.onDoubleClick = (e) => this.doubleClick(e);
    canvas.addEventListener('pointerdown', this.onPointerDown);
    canvas.addEventListener('pointerup', this.onPointerUp);
    canvas.addEventListener('dblclick', this.onDoubleClick);
  }

  // ---- robot --------------------------------------------------------------------------------

  setRobot(model, assetRoot) {
    this.clearRobot();
    this.model = model;
    this.robot = new UrdfRobot(model, assetRoot, {
      onMeshes: (progress) => this.handlers.current.onMeshes?.(progress),
      onChange: () => this.requestRender(),
    });
    this.robot.links.forEach((link, name) => {
      const spheres = new THREE.Group();
      const axes = new THREE.AxesHelper(FRAME_SIZE);
      axes.visible = this.framesVisible;
      spheres.add(axes);
      link.group.add(spheres);
      this.links.set(name, {
        ...link, spheres, axes, meshes: [],
      });
    });
    this.scene.add(this.robot);
    this.robot.setOpacity(this.robotOpacity);
    this.setMeshMode(this.meshMode);
    this.applyGripperYaw();
  }

  /**
   * The gripper turned about its approach axis [deg] (handE.js: gripperYaw), and with it the
   * spheres of `link` - the config's ee_link, which carries the gripper's: graspsim turns them alike
   * (controller.py). Their centres stay as the config has them, for the gripper mounted as usual.
   */
  setGripperYaw(yawDeg, link) {
    this.gripperYaw = { yaw: yawDeg || 0, link };
    this.applyGripperYaw();
  }

  applyGripperYaw() {
    const { yaw, link } = this.gripperYaw;
    this.robot?.setGripperYaw(yaw);
    this.links.forEach((entry, name) => entry.spheres.rotation.set(0, 0, name === link ? (yaw * Math.PI) / 180 : 0));
    this.robot?.updateMatrixWorld(true);
    this.updateCollisions();
    this.requestRender();
  }

  clearRobot() {
    this.transform.detach();
    this.activeAxes.removeFromParent();
    this.links.forEach((link) => link.meshes.forEach((mesh) => mesh.removeFromParent()));
    if (this.robot) {
      this.robot.removeFromParent();
      this.robot.dispose();
      this.robot = null;
    }
    this.links.clear();
    this.model = null;
  }

  setJointPositions(values) {
    if (!this.robot) return;
    this.robot.setJointPositions(values);
    this.updateCollisions();
    this.requestRender();
  }

  // ---- meshes -------------------------------------------------------------------------------

  // 'visual', 'collision' or 'none': which of the URDF's meshes show.
  setMeshMode(mode) {
    this.meshMode = mode;
    this.robot?.setMeshMode(mode);
    this.requestRender();
  }

  // See-through robot: the spheres inside it show.
  setRobotOpacity(opacity) {
    this.robotOpacity = opacity;
    this.robot?.setOpacity(opacity);
    this.requestRender();
  }

  setFramesVisible(visible) {
    this.framesVisible = visible;
    this.links.forEach((link) => { link.axes.visible = visible; });
    this.requestRender();
  }

  // The link being edited shows the frame its sphere centres are given in.
  setActiveLink(name) {
    this.activeAxes.removeFromParent();
    this.links.get(name)?.spheres.add(this.activeAxes);
    this.requestRender();
  }

  // The centre of a link's meshes in its spheres' frame (the origin while none are loaded).
  linkCenter(name) {
    const link = this.links.get(name);
    if (!link) return [0, 0, 0];
    this.robot?.updateMatrixWorld(true);
    const toLink = link.spheres.matrixWorld.clone().invert();
    const box = new THREE.Box3();
    (this.meshMode === 'collision' ? link.collision : link.visual).traverse((node) => {
      if (!node.isMesh) return;
      if (!node.geometry.boundingBox) node.geometry.computeBoundingBox();
      box.union(node.geometry.boundingBox.clone().applyMatrix4(toLink.clone().multiply(node.matrixWorld)));
    });
    return box.isEmpty() ? [0, 0, 0] : box.getCenter(new THREE.Vector3()).toArray();
  }

  // ---- spheres ------------------------------------------------------------------------------

  sphereMaterial(color) {
    return new THREE.MeshStandardMaterial({
      color, roughness: 0.45, transparent: true, opacity: this.sphereOpacity ?? 0.45, depthWrite: false,
    });
  }

  /**
   * spheres: {link: [{center, radius}]}; colors: {link: css colour}. Meshes are kept and moved
   * rather than built anew, so the gizmo stays on its sphere.
   */
  setSpheres(spheres, colors) {
    this.links.forEach((link, name) => {
      const items = spheres[name] || [];
      while (link.meshes.length > items.length) link.meshes.pop().removeFromParent();
      let material = this.linkMaterials.get(name);
      if (!material) {
        material = this.sphereMaterial(colors[name]);
        this.linkMaterials.set(name, material);
      }
      material.color.set(colors[name] || MESH_COLOR);
      items.forEach((sphere, index) => {
        let mesh = link.meshes[index];
        if (!mesh) {
          mesh = new THREE.Mesh(this.sphereGeometry, material);
          mesh.userData = { link: name, index };
          link.spheres.add(mesh);
          link.meshes.push(mesh);
        }
        mesh.userData.radius = sphere.radius;
        // The sphere the gizmo is dragging is where the gizmo put it.
        if (!(this.dragging && this.transform.object === mesh)) mesh.position.set(...sphere.center);
        mesh.scale.setScalar(Math.max(MIN_DRAWN_RADIUS, sphere.radius + this.radiusOffset(name)));
      });
    });
    this.robot?.updateMatrixWorld(true);
    this.applySelection();
    this.updateCollisions();
    this.requestRender();
  }

  // Spheres drawn bigger by a link's collision_sphere_buffer (offset(link)), or as they are (null).
  setRadiusOffset(offset) {
    this.radiusOffset = offset || (() => 0);
    this.links.forEach((link, name) => link.meshes.forEach((mesh) => {
      mesh.scale.setScalar(Math.max(MIN_DRAWN_RADIUS, mesh.userData.radius + this.radiusOffset(name)));
    }));
    this.requestRender();
  }

  setSphereOpacity(opacity) {
    this.sphereOpacity = opacity;
    [...this.linkMaterials.values(), this.collisionMaterial].forEach((m) => { m.opacity = opacity; });
    this.selectedMaterial.opacity = Math.min(1, opacity + 0.25);
    this.requestRender();
  }

  setHiddenLinks(hidden) {
    this.hidden = hidden;
    this.links.forEach((link, name) => { link.spheres.visible = !hidden.has(name); });
    this.applySelection();
    this.requestRender();
  }

  // { link, index } or null: the sphere the gizmo sits on.
  select(selection) {
    this.selection = selection;
    this.applySelection();
  }

  setGizmoSpace(space) {
    this.transform.setSpace(space);
  }

  applySelection() {
    const s = this.selection;
    const mesh = s ? this.links.get(s.link)?.meshes[s.index] : null;
    if (mesh && !this.hidden.has(s.link)) {
      if (this.transform.object !== mesh) this.transform.attach(mesh);
    } else if (this.transform.object) {
      this.transform.detach();
    }
    this.links.forEach((link, name) => link.meshes.forEach((m, index) => {
      if (m === mesh) m.material = this.selectedMaterial;
      else if (this.colliding.has(sphereKey(name, index))) m.material = this.collisionMaterial;
      else m.material = this.linkMaterials.get(name);
      m.renderOrder = m === mesh ? 1 : 0;
    }));
    this.requestRender();
  }

  // cuRobo's self-collision rules (collisionRules in spheres.js), or null for no check.
  setCollisionRules(rules) {
    this.collisionRules = rules;
    this.updateCollisions();
  }

  updateCollisions() {
    let hits = [];
    if (this.collisionRules) {
      this.robot?.updateMatrixWorld(true);
      const spheres = [];
      this.links.forEach((link, name) => link.meshes.forEach((mesh, index) => spheres.push({
        link: name, index, position: mesh.getWorldPosition(new THREE.Vector3()), radius: mesh.userData.radius,
      })));
      hits = selfCollisions(spheres, this.collisionRules);
    }
    this.colliding = new Set(hits.flatMap((h) => [sphereKey(h.a.link, h.a.index), sphereKey(h.b.link, h.b.index)]));
    this.applySelection();
    this.handlers.current.onCollisions?.(hits);
  }

  // ---- view ---------------------------------------------------------------------------------

  // Frames the robot: its link origins and spheres (meshes may still be loading).
  fitRobot(direction) {
    this.robot?.updateMatrixWorld(true);
    const box = new THREE.Box3();
    this.links.forEach((link) => {
      box.expandByPoint(link.group.getWorldPosition(new THREE.Vector3()));
      link.meshes.forEach((mesh) => box.expandByObject(mesh));
    });
    if (box.isEmpty()) box.setFromCenterAndSize(new THREE.Vector3(0, 0, 0.5), new THREE.Vector3(1, 1, 1));
    box.expandByScalar(0.05);
    this.setBounds(box);
    this.fit(direction);
  }

  setProjection(kind) {
    super.setProjection(kind);
    this.transform.camera = this.camera;
  }

  // ---- picking ------------------------------------------------------------------------------

  ray(e) {
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointer.set(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(this.pointer, this.camera);
    return this.raycaster;
  }

  pickSphere(e) {
    const meshes = [];
    this.links.forEach((link, name) => { if (!this.hidden.has(name)) meshes.push(...link.meshes); });
    const hit = this.ray(e).intersectObjects(meshes, false)[0];
    return hit ? hit.object.userData : null;
  }

  // The link mesh under the pointer: link, point and outward normal in its spheres' frame.
  pickMesh(e) {
    if (this.meshMode === 'none') return null;
    const groups = [...this.links.values()].map((link) => (this.meshMode === 'visual' ? link.visual : link.collision));
    const raycaster = this.ray(e);
    const hit = raycaster.intersectObjects(groups, true)[0];
    if (!hit) return null;
    let node = hit.object;
    while (node && !node.userData.link) node = node.parent;
    const link = node && this.links.get(node.userData.link);
    if (!link) return null;
    const normal = hit.face
      ? hit.face.normal.clone().transformDirection(hit.object.matrixWorld)
      : raycaster.ray.direction.clone().negate();
    if (normal.dot(raycaster.ray.direction) > 0) normal.negate();
    const toLink = link.spheres.getWorldQuaternion(new THREE.Quaternion()).invert();
    return {
      link: node.userData.link,
      point: link.spheres.worldToLocal(hit.point.clone()).toArray(),
      normal: normal.applyQuaternion(toLink).toArray(),
    };
  }

  click(e) {
    const { down } = this;
    this.down = null;
    if (!down || down.button !== 0 || down.gizmo) return;
    if (Math.hypot(e.clientX - down.x, e.clientY - down.y) > CLICK_SLOP_PX) return;
    const sphere = this.pickSphere(e);
    if (sphere) {
      this.handlers.current.onSelect?.(sphere.link, sphere.index);
      return;
    }
    this.handlers.current.onSelect?.(this.pickMesh(e)?.link ?? null, null);
  }

  doubleClick(e) {
    const hit = this.pickMesh(e);
    if (hit) this.handlers.current.onAddAt?.(hit.link, hit.point, hit.normal);
  }

  dispose() {
    const canvas = this.renderer.domElement;
    canvas.removeEventListener('pointerdown', this.onPointerDown);
    canvas.removeEventListener('pointerup', this.onPointerUp);
    canvas.removeEventListener('dblclick', this.onDoubleClick);
    this.transform.detach();
    this.transform.dispose();
    this.transform.getHelper().removeFromParent();
    this.clearRobot();
    this.activeAxes.dispose();
    this.sphereGeometry.dispose();
    [...this.linkMaterials.values(), this.selectedMaterial, this.collisionMaterial].forEach((m) => m.dispose());
    super.dispose();
  }
}
