import * as THREE from 'three';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { fingerExtension, gripperYaw } from './handE';
import PlacementRenderer from './placementRenderer';
import { disposeTree } from './viewport';
import {
  GRIPPER_CLOSED_COLOR, OBJECT_PATH_COLOR, OTHER_OBJECT_COLOR, TARGET_COLOR, TCP_COLOR, jointsAt, poseMatrix,
} from './episodes';

const PATH_WIDTH = 3;              // px
const FRUSTUM_DEPTH = 0.08;        // m
const FRUSTUM_COLOR = '#5F3DC4';
const BODY_OPACITY = 0.45;
const POINT_SIZE = 0.006;          // m
const TABLE_OPACITY = 0.3;

const setPose = (node, matrix) => matrix.decompose(node.position, node.quaternion, node.scale);

/**
 * One recorded demo episode (demo_recorder/demo_dataset.py) replayed without Isaac Sim: the setup
 * as PlacementRenderer draws it - table, scene and robot - with the robot at the episode's base
 * pose and in its recorded joint positions (the UR5e's Hand-E too: urdfRobot.js), the object it grasps moved by its recorded pose (in
 * the mask's colour; where it stood in the scene it is hidden, the others grey), the TCP's path (open, then closed
 * after the gripper's command) and the object's, the TCP and its target of the step, the camera
 * as a frustum with its housing as a block (setCameraBody), and on demand the step's depth as
 * points (setCloud). All poses of the episode are
 * in the robot's base frame - the group `base`.
 *
 * A real episode (demo_recorder/real_episode.py) is drawn the same way, with what it has: the scene's
 * objects moved to where they were registered on the real table (meta.object_poses), no target. Its
 * table is see-through under the point cloud: the cameras measure the real one's top a few millimetres
 * below where it is drawn.
 */
export default class EpisodeRenderer extends PlacementRenderer {
  constructor(container, handlers) {
    super(container, handlers);
    this.arrow.visible = false;

    this.base = new THREE.Group();
    this.scene.add(this.base);
    this.paths = new THREE.Group();
    this.base.add(this.paths);
    this.tcp = new THREE.AxesHelper(0.05);
    this.base.add(this.tcp);
    this.target = new THREE.Mesh(
      new THREE.SphereGeometry(0.008, 16, 12),
      new THREE.MeshBasicMaterial({ color: GRIPPER_CLOSED_COLOR, wireframe: true }),
    );
    this.base.add(this.target);
    // Not `frustum`: PlacementRenderer's is the hand camera's, which its draw() hides without one
    this.cameraFrustum = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: FRUSTUM_COLOR }));
    this.base.add(this.cameraFrustum);
    // In the frustum's frame - the optical frame - and shown with it
    this.body = new THREE.Group();
    this.cameraFrustum.add(this.body);
    this.cloud = new THREE.Points(
      new THREE.BufferGeometry(),
      new THREE.PointsMaterial({ size: POINT_SIZE, vertexColors: true }),
    );
    this.base.add(this.cloud);
    this.cloudData = null;
    this.tintTarget = true;

    this.moving = null;
    this.episode = null;
    this.basePose = null;
    this.step = 0;
    this.layers = { paths: true, camera: true, cloud: false };
    this.applyLayers();
  }

  // ---- episode ------------------------------------------------------------------------------

  // episode: as /api/demo/episode has it.
  setEpisode(episode) {
    this.episode = episode;
    this.shownCamera = null;
    const { meta, values } = episode;
    const [px, py, pz] = meta.base?.position || [0, 0, 0];
    const [qw, qx, qy, qz] = meta.base?.orientation || [1, 0, 0, 0];
    // Another episode's robot may stand on a table of another height: the view goes with it
    if (this.basePose) {
      const moved = new THREE.Vector3(px, py, pz).sub(this.basePose.position);
      this.camera.position.add(moved);
      this.controls.target.add(moved);
      this.controls.update();
    }
    this.basePose = {
      position: new THREE.Vector3(px, py, pz),
      quaternion: new THREE.Quaternion(qx, qy, qz, qw).normalize(),
    };
    const matrices = (name) => values[name]?.map(poseMatrix) || null;
    this.poses = {
      tcp: matrices('obs/tcp_pose'),
      target: matrices('action/tcp_pose'),
      camera: matrices('obs/camera_pose'),
      object: matrices('obs/object_pose'),
    };
    this.buildPaths();
    this.buildFrustum();
    this.setCloud(null);
    this.setPlacement({ yaw: meta.setup_definition?.robot_yaw ?? 0, shift: meta.scene_offset || [0, 0], anchor: null });
    this.setGripperYaw(gripperYaw(meta.setup_definition));
    this.setFingerExtension(fingerExtension(meta.setup_definition));
    this.placeObjects();
    this.attachTarget();
    this.applyLayers();
    this.showStep(0);
  }

  // The robot and the axes stand at the episode's base pose, not at the placement's.
  applyPlacement() {
    super.applyPlacement();
    if (!this.basePose) return;
    [this.base, this.mount, this.axes].forEach((node) => {
      node.position.copy(this.basePose.position);
      node.quaternion.copy(this.basePose.quaternion);
    });
    this.requestRender();
  }

  setScene(table, objects) {
    super.setScene(table, objects);
    this.placeObjects();
    this.attachTarget();
    this.applyLayers();
  }

  // The scene's objects where they lay on the real table (meta.object_poses: each one's pose in the
  // scene and there), in a simulated episode where the scene has them.
  placeObjects() {
    const placed = this.episode?.meta.object_poses || {};
    this.content.children.forEach((node) => {
      if (!node.isMesh || !node.name) return;
      const poses = placed[node.name];
      node.matrixAutoUpdate = false;
      node.matrix.identity();
      if (poses) node.matrix.copy(poseMatrix(poses.real)).multiply(poseMatrix(poses.scene).invert());
      node.matrixWorldNeedsUpdate = true;
    });
  }

  clearScene() {
    this.detachTarget();
    super.clearScene();
  }

  setRobot(model, assetRoot, joints) {
    super.setRobot(model, assetRoot, joints);
    this.showStep(this.step);
  }

  detachTarget() {
    if (!this.moving) return;
    this.moving.removeFromParent();
    this.moving.material.dispose();
    this.moving = null;
    this.movingFrom = null;
  }

  // The episode's object, moved as recorded - its mesh where the scene has it stays hidden; the
  // other objects grey. Without its poses it stays there, in the same colour.
  attachTarget() {
    this.detachTarget();
    const name = this.episode?.meta.object;
    this.content.children.forEach((node) => {
      if (!node.isMesh || !node.name) return;
      node.visible = true;
      if (name) node.material.color.set(OTHER_OBJECT_COLOR);
    });
    const mesh = name ? this.content.getObjectByName(name) : null;
    if (!mesh) return;
    if (!this.poses?.object) {
      mesh.material.color.set(TARGET_COLOR);
      return;
    }
    mesh.visible = false;
    this.movingFrom = mesh;
    this.moving = new THREE.Mesh(mesh.geometry, new THREE.MeshStandardMaterial({
      color: TARGET_COLOR, roughness: 0.6, metalness: 0.05, flatShading: true,
    }));
    this.moving.matrixAutoUpdate = false;
    this.scene.add(this.moving);
    this.showStep(this.step);
  }

  // ---- what is drawn ------------------------------------------------------------------------

  pathLine(poses, colorOf) {
    const positions = [];
    const colors = [];
    for (let i = 1; i < poses.length; i += 1) {
      const a = poses[i - 1];
      const b = poses[i];
      const c = colorOf(i - 1);
      positions.push(a[0], a[1], a[2], b[0], b[1], b[2]);
      colors.push(c.r, c.g, c.b, c.r, c.g, c.b);
    }
    if (!positions.length) return null;
    const material = new LineMaterial({ linewidth: PATH_WIDTH, vertexColors: true });
    material.resolution.set(this.container.clientWidth, this.container.clientHeight);
    return new LineSegments2(new LineSegmentsGeometry().setPositions(positions).setColors(colors), material);
  }

  // The TCP's path - blue while open, orange once the gripper is commanded closed - and the object's.
  buildPaths() {
    disposeTree(this.paths);
    this.paths.clear();
    const { values } = this.episode;
    const gripper = values['action/gripper'] || [];
    const open = new THREE.Color(TCP_COLOR);
    const closed = new THREE.Color(GRIPPER_CLOSED_COLOR);
    const green = new THREE.Color(OBJECT_PATH_COLOR);
    [
      this.pathLine(values['obs/tcp_pose'] || [], (i) => (gripper[i] ? closed : open)),
      this.pathLine(values['obs/object_pose'] || [], () => green),
    ].forEach((line) => line && this.paths.add(line));
  }

  // The camera shown - its frustum and poses: one of the episode's cameras (/api/demo/episode:
  // cameras, with its poses and info), until then its main camera. Without poses: not drawn.
  setCamera(camera) {
    if (!this.episode || !camera) return;
    this.shownCamera = camera;
    this.poses.camera = camera.poses?.map(poseMatrix) || null;
    this.buildFrustum();
    this.applyLayers();
    this.showStep(this.step || 0);
  }

  // The camera's frustum, FRUSTUM_DEPTH deep, with a tick on the image's top edge.
  buildFrustum() {
    const shown = this.shownCamera;
    const { meta } = this.episode;
    const width = shown?.width || this.episode.width;
    const height = shown?.height || this.episode.height;
    const k = shown?.info?.intrinsics || meta.camera?.intrinsics;
    this.cameraFrustum.geometry.dispose();
    this.cameraFrustum.geometry = new THREE.BufferGeometry();
    if (!k) return;
    const at = (u, v) => new THREE.Vector3(
      ((u - k[0][2]) / k[0][0]) * FRUSTUM_DEPTH,
      ((v - k[1][2]) / k[1][1]) * FRUSTUM_DEPTH,
      FRUSTUM_DEPTH,
    );
    const o = new THREE.Vector3();
    const c = [at(0, 0), at(width, 0), at(width, height), at(0, height)];
    const tick = [at(width * 0.42, 0), at(width / 2, -height * 0.12), at(width * 0.58, 0)];
    this.cameraFrustum.geometry.setFromPoints([
      o, c[0], o, c[1], o, c[2], o, c[3],
      c[0], c[1], c[1], c[2], c[2], c[3], c[3], c[0],
      tick[0], tick[1], tick[1], tick[2],
    ]);
  }

  // The camera's housing as a block: `collision` as graspsim plans around it (graspsim/
  // camera_mount.py: body_size along the optical frame's axes, body_center in it), or null - none.
  setCameraBody(collision) {
    disposeTree(this.body);
    this.body.clear();
    const size = collision?.body_size;
    if (Array.isArray(size) && size.length === 3 && size.every((v) => v > 0)) {
      const geometry = new THREE.BoxGeometry(...size);
      const block = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({
        color: FRUSTUM_COLOR, roughness: 0.7, transparent: true, opacity: BODY_OPACITY, depthWrite: false,
      }));
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geometry), new THREE.LineBasicMaterial({ color: FRUSTUM_COLOR }));
      const center = collision.body_center?.length === 3 ? collision.body_center : [0, 0, 0];
      [block, edges].forEach((node) => {
        node.position.fromArray(center);
        this.body.add(node);
      });
    }
    this.requestRender();
  }

  // ---- step ---------------------------------------------------------------------------------

  showStep(step) {
    if (!this.episode) return;
    const { values, meta } = this.episode;
    const t = Math.max(0, Math.min(step, values.time.length - 1));
    this.step = t;
    if (this.robot && values['obs/joint_pos']) {
      this.robot.setJointPositions(jointsAt(meta.joint_names || [], values['obs/joint_pos'][t]));
    }
    if (this.poses.tcp) setPose(this.tcp, this.poses.tcp[t]);
    if (this.poses.target) this.target.position.setFromMatrixPosition(this.poses.target[t]);
    if (this.poses.camera) setPose(this.cameraFrustum, this.poses.camera[t]);
    if (this.moving) {
      // From where the scene has it, by how the recorded pose moved since the first step
      this.base.updateMatrixWorld(true);
      this.content.updateMatrixWorld(true);
      const start = this.base.matrixWorld.clone().multiply(this.poses.object[0]).invert();
      this.moving.matrix.copy(this.base.matrixWorld).multiply(this.poses.object[t]).multiply(start)
        .multiply(this.movingFrom.matrixWorld);
      this.moving.matrixWorldNeedsUpdate = true;
    }
    this.requestRender();
  }

  // cloud: lib/episodes.js parseCloud, or null. tint: the target object's points in its colour.
  setCloud(cloud, tint = this.tintTarget) {
    this.cloudData = cloud;
    this.tintTarget = tint;
    const geometry = new THREE.BufferGeometry();
    if (cloud) {
      const colors = new Uint8Array(cloud.colors);
      if (tint) {
        const target = new THREE.Color(TARGET_COLOR);
        const rgb = [target.r * 255, target.g * 255, target.b * 255];
        for (let i = 0; i < cloud.count; i += 1) {
          if (cloud.target[i]) {
            for (let c = 0; c < 3; c += 1) colors[i * 3 + c] = Math.round(0.4 * colors[i * 3 + c] + 0.6 * rgb[c]);
          }
        }
      }
      geometry.setAttribute('position', new THREE.BufferAttribute(cloud.positions, 3));
      geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3, true));
    }
    this.cloud.geometry.dispose();
    this.cloud.geometry = geometry;
    this.requestRender();
  }

  // { paths, camera, cloud }: which of them show.
  setLayers(layers) {
    this.layers = { ...this.layers, ...layers };
    this.applyLayers();
  }

  applyLayers() {
    this.paths.visible = this.layers.paths;
    this.tcp.visible = !!this.poses?.tcp;
    this.target.visible = this.layers.paths && !!this.poses?.target;
    this.cameraFrustum.visible = this.layers.camera && !!this.poses?.camera;
    this.cloud.visible = this.layers.cloud;
    // The table's mesh is the one without a name (PlacementRenderer.setScene)
    const through = this.layers.cloud && this.episode?.meta.format === 'real';
    this.content.children.filter((node) => node.isMesh && !node.name).forEach(({ material }) => {
      Object.assign(material, { transparent: through, opacity: through ? TABLE_OPACITY : 1, depthWrite: !through });
      material.needsUpdate = true;
    });
    this.requestRender();
  }

  // ---- view ---------------------------------------------------------------------------------

  // Frames the robot's base and what moved: the TCP's and the object's paths.
  fitEpisode(direction) {
    if (!this.episode) {
      this.fitAll(direction);
      return;
    }
    this.base.updateMatrixWorld(true);
    const box = new THREE.Box3();
    const add = (p) => box.expandByPoint(new THREE.Vector3(p[0], p[1], p[2]).applyMatrix4(this.base.matrixWorld));
    add([0, 0, 0]);
    add([0, 0, 0.3]);
    (this.episode.values['obs/tcp_pose'] || []).forEach(add);
    (this.episode.values['obs/object_pose'] || []).forEach(add);
    box.expandByScalar(0.1);
    this.setBounds(box);
    this.fit(direction);
  }

  // The wide lines need the canvas' size.
  resize() {
    super.resize();
    this.paths?.traverse((node) => {
      if (node.material?.isLineMaterial) node.material.resolution.set(this.container.clientWidth, this.container.clientHeight);
    });
  }

  dispose() {
    this.detachTarget();
    super.dispose();
  }
}
