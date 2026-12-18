import * as THREE from 'three';
import { ColladaLoader } from 'three/addons/loaders/ColladaLoader.js';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { assetUrl } from '../api/spheres';
import {
  HandE, handEMatrix, handEMount, loadHandE,
} from './handE';
import { jointMotion, jointPositions, meshPath } from './urdf';

const MESH_COLOR = '#CED4DA';

export function disposeObject(root) {
  root.traverse((node) => {
    node.geometry?.dispose();
    (Array.isArray(node.material) ? node.material : [node.material]).forEach((m) => m?.dispose());
  });
}

/**
 * A robot from a URDF (robotModel in urdf.js) as a three.js group, in the frame of its base link -
 * for the sphere editor (robotRenderer.js) and the demo's placement view (placementRenderer.js).
 *
 * Each link is a group in its own frame holding its visual and its collision meshes (`links`:
 * name -> { group, visual, collision }); joints are an origin group with a motion group below.
 * Meshes load in the background (Collada, STL, OBJ from cuRobo's assets), each kind the first time
 * it is shown. onMeshes(progress) says how far they are, onChange() that the picture changed.
 * A UR carries the Hand-E on its flange, as in Isaac Sim (handE.js) - among the visual meshes, its
 * fingers on the joints Slider_1 and Slider_2 of setJointPositions, turned about its approach axis
 * by setGripperYaw as a setup mounts it, its fingers as long as setFingerExtension has them.
 */
export default class UrdfRobot extends THREE.Group {
  constructor(model, assetRoot, { onMeshes, onChange } = {}) {
    super();
    this.model = model;
    this.assetRoot = assetRoot;
    this.onMeshes = onMeshes;
    this.onChange = onChange;
    this.links = new Map();
    this.joints = [];               // [{ joint, motion }]
    this.meshCache = new Map();     // asset path -> Promise of a template object
    this.loadedKinds = new Set();
    this.materials = new Set();
    this.colorMaterials = new Map();
    this.meshMode = 'visual';
    this.opacity = 1;
    this.disposed = false;

    const addLink = (name) => {
      const group = new THREE.Group();
      const visual = new THREE.Group();
      const collision = new THREE.Group();
      visual.userData.link = name;
      collision.userData.link = name;
      group.add(visual, collision);
      this.links.set(name, { group, visual, collision });
      return group;
    };
    this.attachments = [];
    this.jointValues = {};
    this.gripperYaw = 0;
    this.fingerExtension = 0;
    this.handMount = null;
    this.handHolder = null;
    this.add(addLink(model.base));
    model.joints.forEach((joint) => {
      const origin = new THREE.Group();
      origin.matrixAutoUpdate = false;
      origin.matrix.copy(joint.origin);
      const motion = new THREE.Group();
      motion.matrixAutoUpdate = false;
      this.links.get(joint.parent).group.add(origin);
      origin.add(motion);
      motion.add(addLink(joint.child));
      this.joints.push({ joint, motion });
    });
    this.updateMatrixWorld(true);
    const hand = handEMount(model);
    if (hand) this.attachHandE(hand);
  }

  attachHandE(mount) {
    this.handMount = mount;
    loadHandE()
      .then((data) => {
        if (this.disposed) return;
        const hand = new HandE(data, (material) => this.addMaterial(material));
        const holder = new THREE.Group();
        holder.matrixAutoUpdate = false;
        holder.matrix.copy(handEMatrix(mount, this.gripperYaw));
        holder.add(hand);
        this.handHolder = holder;
        this.links.get(mount.link).visual.add(holder);
        hand.setJointPositions(this.jointValues);
        hand.setFingerExtension(this.fingerExtension);
        this.hand = hand;
        this.attachments.push(hand);
        this.updateMatrixWorld(true);
        this.onChange?.();
      })
      .catch((e) => console.warn(`Hand-E nicht geladen: ${e.message}`));
  }

  // The gripper turned about its approach axis [deg] (handE.js: gripperYaw) - a robot without the
  // Hand-E has nothing to turn.
  setGripperYaw(yawDeg) {
    this.gripperYaw = yawDeg || 0;
    if (!this.handHolder) return;
    this.handHolder.matrix.copy(handEMatrix(this.handMount, this.gripperYaw));
    this.updateMatrixWorld(true);
    this.onChange?.();
  }

  /**
   * The flange's frame in the world (z out of the flange), as a wrist camera's hand-eye calibration
   * is relative to it (demo_recorder/robot_specs.py: flange) - null while it is not known. A UR's is
   * its tool0 as Isaac Sim has it, the Hand-E's mount (handEMount): the page's URDF has its own tool0
   * at the TCP. Any other robot's is its link `name` (Franka: panda_link8). As of the last
   * updateMatrixWorld.
   */
  flangeMatrixWorld(name) {
    if (this.handMount) {
      const link = this.links.get(this.handMount.link);
      return link ? link.group.matrixWorld.clone().multiply(this.handMount.toTool0) : null;
    }
    const link = name && this.links.get(name);
    return link ? link.group.matrixWorld.clone() : null;
  }

  // The Hand-E's fingers `mm` longer (handE.js: fingerExtension) - nothing to stretch without it.
  setFingerExtension(mm) {
    this.fingerExtension = mm || 0;
    if (!this.hand) return;
    this.hand.setFingerExtension(this.fingerExtension);
    this.onChange?.();
  }

  setJointPositions(values) {
    this.jointValues = values;
    const positions = jointPositions(this.model, values);
    this.joints.forEach(({ joint, motion }) => jointMotion(joint, positions[joint.name] ?? 0, motion.matrix));
    this.attachments.forEach((attachment) => attachment.setJointPositions(values));
    this.updateMatrixWorld(true);
  }

  // 'visual', 'collision' or 'none': which of the URDF's meshes show. Each kind loads the first
  // time it is shown.
  setMeshMode(mode) {
    this.meshMode = mode;
    this.links.forEach((link) => {
      link.visual.visible = mode === 'visual';
      link.collision.visible = mode === 'collision';
    });
    if (mode !== 'none') this.loadMeshes(mode);
  }

  loadMeshes(kind) {
    if (this.loadedKinds.has(kind)) return;
    this.loadedKinds.add(kind);
    const elements = this.model.order.flatMap((name) => {
      const link = this.model.links.get(name);
      return (kind === 'visual' ? link.visuals : link.collisions).map((element) => [name, element]);
    });
    const progress = { kind, total: elements.length, loaded: 0, failed: [] };
    const report = () => this.onMeshes?.({ ...progress, failed: [...progress.failed] });
    report();
    elements.forEach(([name, element]) => {
      const holder = new THREE.Group();
      holder.matrixAutoUpdate = false;
      holder.matrix.copy(element.origin);
      this.links.get(name)[kind].add(holder);
      this.elementObject(element)
        .then((object) => {
          if (this.disposed) return;
          holder.add(object);
          holder.updateMatrixWorld(true);
          progress.loaded += 1;
          report();
          this.onChange?.();
        })
        .catch((e) => {
          if (this.disposed) return;
          progress.failed.push(e.message);
          report();
        });
    });
  }

  async elementObject({ geometry, color }) {
    switch (geometry.type) {
      case 'box':
        return new THREE.Mesh(new THREE.BoxGeometry(...geometry.size), this.colorMaterial(color));
      case 'sphere':
        return new THREE.Mesh(new THREE.SphereGeometry(geometry.radius, 24, 16), this.colorMaterial(color));
      case 'cylinder': {
        const mesh = new THREE.Mesh(
          new THREE.CylinderGeometry(geometry.radius, geometry.radius, geometry.length, 24),
          this.colorMaterial(color),
        );
        mesh.rotation.x = Math.PI / 2;    // a URDF cylinder runs along z, three's along y
        return mesh;
      }
      default: {
        const path = meshPath(geometry.filename, this.assetRoot);
        if (!path) throw new Error(`${geometry.filename} (nicht unter cuRobos assets)`);
        const template = await this.loadMesh(path);
        const object = template.clone(true);
        // STL and OBJ have no colours of their own: the URDF's, else grey.
        if (!template.userData.ownMaterials) {
          object.traverse((node) => { if (node.isMesh) node.material = this.colorMaterial(color); });
        }
        const scaled = new THREE.Group();
        scaled.scale.set(...geometry.scale);
        scaled.add(object);
        return scaled;
      }
    }
  }

  loadMesh(path) {
    if (!this.meshCache.has(path)) this.meshCache.set(path, this.fetchMesh(path));
    return this.meshCache.get(path);
  }

  async fetchMesh(path) {
    const url = assetUrl(path);
    const response = await fetch(url);
    if (!response.ok) throw new Error(`${path} (${response.status === 404 ? 'fehlt' : `HTTP ${response.status}`})`);
    const extension = path.split('.').pop().toLowerCase();
    if (extension === 'stl') {
      return new THREE.Mesh(new STLLoader().parse(await response.arrayBuffer()));
    }
    if (extension === 'obj') {
      return new OBJLoader().parse(await response.text());
    }
    if (extension === 'dae') {
      // URDF tools take a Collada file's vertices as they are, in the link's frame (so do
      // urdf-loader and cuRobo's trimesh); ColladaLoader would stand a Z_UP file up for a Y-up scene.
      const text = (await response.text()).replace(/<up_axis>[^<]*<\/up_axis>/, '');
      const collada = new ColladaLoader().parse(text, url.slice(0, url.lastIndexOf('/') + 1));
      if (!collada) throw new Error(`${path} (kein lesbares Collada)`);
      const { scene } = collada;
      scene.userData.ownMaterials = true;
      scene.traverse((node) => {
        if (!node.isMesh) return;
        (Array.isArray(node.material) ? node.material : [node.material]).forEach((m) => this.addMaterial(m));
      });
      return scene;
    }
    throw new Error(`${path} (Format .${extension} wird hier nicht gezeigt)`);
  }

  colorMaterial(rgba) {
    const key = rgba ? rgba.join(' ') : '';
    if (!this.colorMaterials.has(key)) {
      const material = new THREE.MeshStandardMaterial({
        color: rgba ? new THREE.Color(rgba[0], rgba[1], rgba[2]) : MESH_COLOR, roughness: 0.6, metalness: 0.1,
      });
      this.colorMaterials.set(key, material);
      this.addMaterial(material);
    }
    return this.colorMaterials.get(key);
  }

  addMaterial(material) {
    this.materials.add(material);
    this.styleMaterial(material);
  }

  styleMaterial(material) {
    const see = this.opacity < 1;
    Object.assign(material, { transparent: see, opacity: this.opacity, depthWrite: !see });
    material.needsUpdate = true;
  }

  // See-through robot: what is inside it shows.
  setOpacity(opacity) {
    this.opacity = opacity;
    this.materials.forEach((m) => this.styleMaterial(m));
  }

  // Meshes still loading are dropped when they arrive.
  dispose() {
    this.disposed = true;
    disposeObject(this);
    this.materials.forEach((m) => m.dispose());
    this.materials.clear();
    this.colorMaterials.clear();
    this.meshCache.clear();
  }
}
