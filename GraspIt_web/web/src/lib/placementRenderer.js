import * as THREE from 'three';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { handEDimensions } from './handE';
import UrdfRobot from './urdfRobot';
import Viewport, { disposeTree, meshGeometry } from './viewport';

const AXIS_COLORS = { x: '#E03131', y: '#2F9E44', z: '#1971C2' };
const ARROW_COLOR = '#F76707';
const ANCHOR_COLOR = '#F76707';
const FLOOR_SIZE = 4;            // m, cells of 0.1 m
const LABEL_HEIGHT = 0.05;       // m
const ROTATION_SNAP = THREE.MathUtils.degToRad(5);
const FRUSTUM_COLOR = '#7048E8';
const FRUSTUM_DEPTH = 0.08;      // m: how far the hand camera's drawn view reaches
const FIXED_FRUSTUM_DEPTH = 0.15; // m: a fixed camera's, further from what it sees
const FIXED_LABEL_HEIGHT = 0.035; // m
const CAMERA_SPHERE_COLOR = '#e91e8c';
// The gripper's dimensions (setGripperDimensions): lines beside it along its approach, this far from
// its axis towards the flange's -y (clear of the housing's 37.5 mm), their labels this high [m]
const DIMENSION_COLOR = '#343A40';
const DIMENSION_OFFSETS = [0.05, 0.066];
const DIMENSION_TICK = 0.005;
const DIMENSION_LABEL_HEIGHT = 0.008;
// demo_recorder/scene_camera.py: CLIPPING_RANGE
const HAND_NEAR = 0.01;
const HAND_FAR = 10;
// Beside the picture where the canvas has another aspect ratio
const HAND_BARS = '#343A40';
// three.js cameras look along their -z, y up; the optical frame (OpenCV) along +z, y down.
const OPTICAL_TO_THREE = new THREE.Matrix4().makeRotationX(Math.PI);

/**
 * The demo recorder's camera on the hand (scene_camera.py, view hand) for a real camera's
 * file (/api/demo/real_camera: real_camera.py's info()) - null without its hand-eye calibration.
 * As Isaac Sim renders it: the real camera's resolution, fx and principal point (cx, cy: its lens
 * shifted), square pixels. `resolution`: the demo options' for this camera (text "WIDTHxHEIGHT" -
 * resolutions.js: resolutionOf; empty: the real
 * camera's) - at another aspect ratio the middle of the real camera's picture (real_camera.py:
 * render_fx, render_principal_point). `local`: the optical frame (OpenCV axes) in the flange's.
 */
export function handCamera(info, resolution) {
  const handEye = info?.hand_eye;
  if (!handEye) return null;
  return cameraLens(info, resolution, handEye);
}

/**
 * A setup's fixed camera (fixedCamera.js; scene_camera.py, view fixed) through the lens of its
 * file (`info`) - null without one. `local`: its optical frame from the robot's origin along the
 * world's axes, as `camera` has it (unscattered); `base`: true; `scatter`: its scatter of the
 * position [m].
 */
export function fixedCamera(info, resolution, camera) {
  const lens = cameraLens(info, resolution, camera);
  return lens && { ...lens, base: true, scatter: Number(camera.scatter?.position) || 0 };
}

// The lens as handCamera says, `pose` ({ position, orientation_xyzw }) its `local`.
function cameraLens(info, resolution, pose) {
  if (!info?.resolution || !info.intrinsics) return null;
  const [realWidth, realHeight] = info.resolution;
  const asked = /^\s*(\d+)\s*x\s*(\d+)\s*$/i.exec(resolution || '');
  const [width, height] = asked ? [Number(asked[1]), Number(asked[2])] : [realWidth, realHeight];
  const scale = Math.max(width / realWidth, height / realHeight);
  const fx = info.intrinsics[0][0] * scale;
  const cx = width / 2 + (info.intrinsics[0][2] - realWidth / 2) * scale;
  const cy = height / 2 + (info.intrinsics[1][2] - realHeight / 2) * scale;
  const [x, y, z, w] = pose.orientation_xyzw;
  const local = new THREE.Matrix4().compose(
    new THREE.Vector3(...pose.position), new THREE.Quaternion(x, y, z, w), new THREE.Vector3(1, 1, 1),
  );
  return {
    width, height, fx, cx, cy, local,
  };
}

// A text label that always faces the camera, `height` high [m].
export function labelSprite(text, color, height = LABEL_HEIGHT) {
  const canvas = document.createElement('canvas');
  const ctx = canvas.getContext('2d');
  const font = 'bold 56px sans-serif';
  ctx.font = font;
  canvas.width = Math.ceil(ctx.measureText(text).width) + 24;
  canvas.height = 76;
  ctx.font = font;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 10;
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.9)';
  ctx.strokeText(text, canvas.width / 2, canvas.height / 2);
  ctx.fillStyle = color;
  ctx.fillText(text, canvas.width / 2, canvas.height / 2);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthTest: false }));
  sprite.scale.set((height * canvas.width) / canvas.height, height, 1);
  sprite.renderOrder = 4;
  return sprite;
}

// Always drawn on top: the axes go through the robot's base and the table.
const overlay = (material) => Object.assign(material, { depthTest: false, transparent: true });

/**
 * The demo setup as demo_setup.py builds it, without Isaac Sim: the robot (its URDF in its start
 * pose) at the world origin on the table top, turned to its working direction, and the scene -
 * table and objects - moved until the robot's spot on the table is there (placement.js). The world
 * axes run through the robot's base, both ways and labelled; the floor (z = 0) is a grid.
 *
 * The table can be dragged in x and y and the robot turned about z with a gizmo (setDragMode).
 * The page hears of it through `handlers.current`: onShift([dx, dy], done) while and after the
 * table is dragged, onYaw(deg, done) for the robot, onMeshes(progress) for its meshes.
 *
 * The cameras on the robot's hand (setHandCameras: handCamera each) show where they are as frustums,
 * and what each one sees in a canvas of its own (attachHandView) - the robot, its fingers, table and
 * objects, none of the view's helpers.
 */
export default class PlacementRenderer extends Viewport {
  constructor(container, handlers) {
    super(container);
    this.handlers = handlers;
    this.gripperYaw = 0;
    this.fingerExtension = 0;

    const floor = new THREE.GridHelper(FLOOR_SIZE, FLOOR_SIZE * 10, '#ADB5BD', '#DEE2E6');
    floor.rotation.x = Math.PI / 2;
    this.scene.add(floor);
    this.floor = floor;

    // The scene's table and objects, in the scene.yaml's coordinates, moved by the shift.
    this.content = new THREE.Group();
    this.scene.add(this.content);
    this.table = null;                  // { min, max } of the unmoved table
    this.anchorMarker = new THREE.Mesh(
      new THREE.RingGeometry(0.012, 0.02, 32),
      overlay(new THREE.MeshBasicMaterial({ color: ANCHOR_COLOR, side: THREE.DoubleSide })),
    );
    this.anchorMarker.renderOrder = 3;
    this.anchorMarker.visible = false;
    this.scene.add(this.anchorMarker);
    this.offsetLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      overlay(new THREE.LineDashedMaterial({ color: ANCHOR_COLOR, dashSize: 0.015, gapSize: 0.01 })),
    );
    this.offsetLine.renderOrder = 3;
    this.offsetLine.visible = false;
    this.scene.add(this.offsetLine);

    // The robot on the table top at the origin, turned by its yaw; its working direction an arrow.
    this.mount = new THREE.Group();
    this.scene.add(this.mount);
    this.robot = null;
    this.arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.004), 0.35, ARROW_COLOR, 0.07, 0.04);
    this.arrow.traverse((node) => { if (node.material) overlay(node.material); node.renderOrder = 3; });
    this.mount.add(this.arrow);

    this.axes = new THREE.Group();
    this.scene.add(this.axes);
    this.axisLength = 0;
    this.buildAxes(0.6);

    this.shift = [0, 0];
    this.yaw = 0;
    this.anchor = null;
    this.height = 0;

    // The gizmo: on a handle at the middle of the table top (the table's own origin is on the
    // floor, under it), or on the robot.
    this.handle = new THREE.Object3D();
    this.scene.add(this.handle);
    this.dragMode = 'none';
    this.transform = new TransformControls(this.camera, this.renderer.domElement);
    this.transform.setSize(0.8);
    this.transform.setRotationSnap(ROTATION_SNAP);
    this.transform.addEventListener('change', () => this.requestRender());
    this.transform.addEventListener('dragging-changed', (e) => {
      this.controls.enabled = !e.value;
      if (!e.value) this.dragged(true);
    });
    this.transform.addEventListener('objectChange', () => this.dragged(false));
    this.scene.add(this.transform.getHelper());

    // The hand cameras: their frustums here, each one's picture in a canvas of its own; a light
    // only on for those pictures, the view's head lights off meanwhile.
    this.hands = new Map();             // name -> handCamera()
    this.handFlange = null;
    this.handViews = new Map();         // name -> { renderer, camera, observer }
    this.frustums = new THREE.Group();
    this.frustumMaterial = new THREE.LineBasicMaterial({ color: FRUSTUM_COLOR });
    this.scene.add(this.frustums);
    // The spheres graspsim plans the camera and its holder with (setCameraSpheres)
    this.cameraSpheres = new THREE.Group();
    this.cameraSpheres.matrixAutoUpdate = false;
    this.cameraSpheres.visible = false;
    this.cameraSphereFlange = null;
    this.cameraSphereGeometry = new THREE.SphereGeometry(1, 24, 12);
    this.cameraSphereMaterial = new THREE.MeshStandardMaterial({
      color: CAMERA_SPHERE_COLOR, transparent: true, opacity: 0.4, depthWrite: false,
    });
    this.scene.add(this.cameraSpheres);
    // The gripper's dimensions along its approach (setGripperDimensions), on the flange
    this.dimensions = new THREE.Group();
    this.dimensions.matrixAutoUpdate = false;
    this.dimensions.visible = false;
    this.dimensionsShown = false;
    this.scene.add(this.dimensions);
    this.handLight = new THREE.DirectionalLight('#ffffff', 0);
    this.scene.add(this.handLight, this.handLight.target);
    this.headLights = [this.perspective, this.orthographic].flatMap((camera) => camera.children.filter((n) => n.isDirectionalLight));
  }

  // ---- hand cameras -------------------------------------------------------------------------

  // `cameras`: [{ name, hand: handCamera() or fixedCamera() }] - none: []; `flange`: the flange
  // link the hand cameras are calibrated to (demo_recorder/robot_specs.py: flange - a UR's is the
  // Hand-E's mount, UrdfRobot.flangeMatrixWorld). The fixed ones stand from the robot's origin along
  // the world's axes - not turned with it - with their name beside them and their scatter as a ball.
  setHandCameras(cameras, flange) {
    this.hands = new Map(cameras.map(({ name, hand }) => [name, hand]));
    this.handFlange = flange || null;
    this.clearFrustums();
    cameras.forEach(({ name, hand }) => {
      // From the camera's centre to its picture's corners at the frustum's depth, the picture's
      // edges, and a triangle on its top edge.
      // The image's edges through its principal point (cx, cy) at that depth
      const d = hand.base ? FIXED_FRUSTUM_DEPTH : FRUSTUM_DEPTH;
      const at = (u, v) => new THREE.Vector3(((u - hand.cx) / hand.fx) * d, ((v - hand.cy) / hand.fx) * d, d);
      const corners = [at(0, 0), at(hand.width, 0), at(hand.width, hand.height), at(0, hand.height)];
      const origin = new THREE.Vector3();
      const points = [];
      corners.forEach((corner, i) => points.push(origin, corner, corner, corners[(i + 1) % 4]));
      const apex = at(hand.width / 2, -hand.height * 0.15);
      points.push(at(hand.width * 0.35, 0), apex, apex, at(hand.width * 0.65, 0));
      const frustum = new THREE.Group();
      frustum.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(points), this.frustumMaterial));
      if (hand.base) {
        // Above the camera in its picture's up (-y)
        const label = labelSprite(name, FRUSTUM_COLOR, FIXED_LABEL_HEIGHT);
        label.position.set(0, -0.04, 0);
        frustum.add(label);
        if (hand.scatter > 0) {
          const ball = new THREE.Mesh(
            new THREE.SphereGeometry(hand.scatter, 20, 12),
            new THREE.MeshBasicMaterial({
              color: FRUSTUM_COLOR, transparent: true, opacity: 0.15, depthWrite: false,
            }),
          );
          frustum.add(ball);
        }
      }
      frustum.matrixAutoUpdate = false;
      frustum.name = name;
      this.frustums.add(frustum);
    });
    this.requestRender();
  }

  clearFrustums() {
    this.frustums.traverse((node) => {
      node.geometry?.dispose();
      if (node.material && node.material !== this.frustumMaterial) {
        node.material.map?.dispose();
        node.material.dispose();
      }
    });
    this.frustums.clear();
  }

  // `spheres`: [{ center, radius }] in the frame of `flange` (graspsim/camera_mount.py, the frame of
  // the hand camera's calibration), drawn on it.
  setCameraSpheres(spheres, flange) {
    this.cameraSpheres.clear();
    this.cameraSphereFlange = flange || null;
    spheres.forEach(({ center, radius }) => {
      const mesh = new THREE.Mesh(this.cameraSphereGeometry, this.cameraSphereMaterial);
      mesh.position.set(...center);
      mesh.scale.setScalar(radius);
      this.cameraSpheres.add(mesh);
    });
    this.requestRender();
  }

  // ---- gripper dimensions -------------------------------------------------------------------

  // Whether the Hand-E's lengths show beside it: the fingers, and flange to the fingertips - along
  // its approach, as long as the setup has the fingers (setFingerExtension).
  setGripperDimensions(shown) {
    this.dimensionsShown = !!shown;
    this.buildDimensions();
  }

  buildDimensions() {
    this.dimensions.traverse((node) => node.material?.map?.dispose());
    disposeTree(this.dimensions);
    this.dimensions.clear();
    if (!this.dimensionsShown || !this.robot?.handMount) {
      this.requestRender();
      return;
    }
    const { fingerBase, tip } = handEDimensions(this.fingerExtension);
    const mm = (m) => `${(m * 1000).toFixed(1).replace('.', ',')} mm`;
    // Each from - to along z, its label at `at` (staggered, so that the labels do not overlap)
    [
      { from: fingerBase, to: tip, at: (fingerBase + tip) / 2, text: `Finger ${mm(tip - fingerBase)}` },
      { from: 0, to: tip, at: fingerBase / 2, text: `Flansch – Spitze ${mm(tip)}` },
    ].forEach(({
      from, to, at, text,
    }, i) => {
      const y = -DIMENSION_OFFSETS[i];
      const t = DIMENSION_TICK;
      const points = [
        [0, y, from], [0, y, to],
        [-t, y, from], [t, y, from], [-t, y, to], [t, y, to],
      ].map(([px, py, pz]) => new THREE.Vector3(px, py, pz));
      const line = new THREE.LineSegments(
        new THREE.BufferGeometry().setFromPoints(points),
        overlay(new THREE.LineBasicMaterial({ color: DIMENSION_COLOR })),
      );
      line.renderOrder = 5;
      this.dimensions.add(line);
      // Light lines across to the gripper's axis at both ends, where the measures are taken
      const ends = new THREE.LineSegments(
        new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(0, -0.03, from), new THREE.Vector3(0, y, from),
          new THREE.Vector3(0, -0.03, to), new THREE.Vector3(0, y, to),
        ]),
        overlay(new THREE.LineDashedMaterial({
          color: DIMENSION_COLOR, dashSize: 0.002, gapSize: 0.002, opacity: 0.5,
        })),
      );
      ends.computeLineDistances();
      ends.renderOrder = 5;
      this.dimensions.add(ends);
      const label = labelSprite(text, DIMENSION_COLOR, DIMENSION_LABEL_HEIGHT);
      label.center.set(0, 0.5);
      label.position.set(0, y - 0.004, at);
      label.renderOrder = 6;
      this.dimensions.add(label);
    });
    this.requestRender();
  }

  // The picture of the hand camera `name` in `container` (its size: the container's).
  attachHandView(name, container) {
    this.detachHandView(name);
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(window.devicePixelRatio);
    renderer.domElement.style.display = 'block';
    container.appendChild(renderer.domElement);
    const camera = new THREE.PerspectiveCamera(50, 1, HAND_NEAR, HAND_FAR);
    camera.matrixAutoUpdate = false;
    const observer = new ResizeObserver(() => {
      renderer.setSize(Math.max(1, container.clientWidth), Math.max(1, container.clientHeight));
      this.requestRender();
    });
    observer.observe(container);
    this.handViews.set(name, { renderer, camera, observer });
    this.requestRender();
  }

  detachHandView(name) {
    const view = this.handViews.get(name);
    if (!view) return;
    const { renderer, observer } = view;
    observer.disconnect();
    renderer.dispose();
    renderer.forceContextLoss();
    renderer.domElement.remove();
    this.handViews.delete(name);
  }

  // The optical frame (OpenCV axes) of the camera `name` in the world, as of the last
  // updateMatrixWorld - on the hand, or fixed from the robot's origin along the world's axes - or
  // null.
  handPose(name) {
    const hand = this.hands.get(name);
    if (!hand) return null;
    if (hand.base) {
      const origin = new THREE.Vector3().setFromMatrixPosition(this.mount.matrixWorld);
      return new THREE.Matrix4().makeTranslation(origin.x, origin.y, origin.z).multiply(hand.local);
    }
    if (!this.robot) return null;
    const flange = this.robot.flangeMatrixWorld(this.handFlange);
    return flange ? flange.multiply(hand.local) : null;
  }

  draw() {
    this.scene.updateMatrixWorld();
    this.frustums.children.forEach((frustum) => {
      const pose = this.handPose(frustum.name);
      frustum.visible = !!pose;
      if (pose) frustum.matrix.copy(pose);
    });
    const dimensionsOn = this.dimensions.children.length ? this.robot?.flangeMatrixWorld(null) : null;
    this.dimensions.visible = !!dimensionsOn;
    if (dimensionsOn) {
      this.dimensions.matrix.copy(dimensionsOn);
      this.dimensions.updateMatrixWorld(true);
    }
    const spheresOn = this.cameraSpheres.children.length ? this.robot?.flangeMatrixWorld(this.cameraSphereFlange) : null;
    this.cameraSpheres.visible = !!spheresOn;
    if (spheresOn) {
      this.cameraSpheres.matrix.copy(spheresOn);
      this.cameraSpheres.updateMatrixWorld(true);
    }
    super.draw();
    this.handViews.forEach((view, name) => this.drawHand(view, this.hands.get(name), this.handPose(name)));
  }

  drawHand({ renderer, camera }, hand, pose) {
    renderer.setScissorTest(false);
    // Again each time: the scene's background is the clear colour after a render.
    renderer.setClearColor(HAND_BARS);
    renderer.clear();
    if (!pose || !hand) return;
    // The principal point off the middle: the picture a part of a larger one centred on it
    // (three.js' view offset) - as Isaac Sim's shifted lens renders it.
    const fullWidth = 2 * Math.max(hand.cx, hand.width - hand.cx);
    const fullHeight = 2 * Math.max(hand.cy, hand.height - hand.cy);
    Object.assign(camera, {
      fov: THREE.MathUtils.radToDeg(2 * Math.atan(fullHeight / 2 / hand.fx)), aspect: fullWidth / fullHeight,
    });
    camera.setViewOffset(fullWidth, fullHeight, fullWidth / 2 - hand.cx, fullHeight / 2 - hand.cy, hand.width, hand.height);
    camera.updateProjectionMatrix();
    // The picture as large as it fits, in the camera's aspect ratio; bars beside or above it.
    const size = renderer.getSize(new THREE.Vector2());
    const aspect = hand.width / hand.height;
    const width = Math.min(size.x, size.y * aspect);
    const height = width / aspect;
    const left = (size.x - width) / 2;
    const bottom = (size.y - height) / 2;
    renderer.setViewport(left, bottom, width, height);
    renderer.setScissor(left, bottom, width, height);
    renderer.setScissorTest(true);
    camera.matrix.copy(pose).multiply(OPTICAL_TO_THREE);
    camera.updateMatrixWorld(true);
    // A head light of its own, along its view.
    this.handLight.position.setFromMatrixPosition(pose);
    this.handLight.target.position.copy(new THREE.Vector3(0, 0, 1).applyMatrix4(pose));
    this.handLight.updateMatrixWorld();
    this.handLight.target.updateMatrixWorld();

    // What a real camera would not see.
    const helpers = [this.transform.getHelper(), this.axes, this.arrow, this.anchorMarker, this.offsetLine, this.floor, this.frustums, this.cameraSpheres, this.dimensions];
    const shown = helpers.map((node) => node.visible);
    helpers.forEach((node) => { node.visible = false; });
    const intensities = this.headLights.map((light) => light.intensity);
    this.headLights.forEach((light) => { light.intensity = 0; });
    this.handLight.intensity = 1.4;
    renderer.render(this.scene, camera);
    renderer.setScissorTest(false);
    this.handLight.intensity = 0;
    this.headLights.forEach((light, i) => { light.intensity = intensities[i]; });
    helpers.forEach((node, i) => { node.visible = shown[i]; });
  }

  // ---- axes ---------------------------------------------------------------------------------

  // Both ways along x, y and z through the robot's base: the positive half solid, the negative dashed.
  buildAxes(length) {
    if (Math.abs(length - this.axisLength) < 1e-3) return;
    this.axisLength = length;
    this.axes.traverse((node) => node.material?.map?.dispose());
    disposeTree(this.axes);
    this.axes.clear();
    ['x', 'y', 'z'].forEach((axis, i) => {
      const direction = new THREE.Vector3().setComponent(i, 1);
      const color = AXIS_COLORS[axis];
      [1, -1].forEach((side) => {
        const end = direction.clone().multiplyScalar(side * length);
        const line = new THREE.Line(
          new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), end]),
          overlay(side > 0
            ? new THREE.LineBasicMaterial({ color })
            : new THREE.LineDashedMaterial({
              color, dashSize: 0.03, gapSize: 0.02, opacity: 0.7,
            })),
        );
        line.computeLineDistances();
        line.renderOrder = 3;
        this.axes.add(line);
        const label = labelSprite(`${side > 0 ? '+' : '−'}${axis}`, color);
        label.position.copy(end).addScaledVector(direction, side * 0.04);
        this.axes.add(label);
      });
      const cone = new THREE.Mesh(
        new THREE.ConeGeometry(0.012, 0.04, 16),
        overlay(new THREE.MeshBasicMaterial({ color })),
      );
      cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
      cone.position.copy(direction).multiplyScalar(length - 0.02);
      cone.renderOrder = 3;
      this.axes.add(cone);
    });
    const origin = labelSprite('0', '#495057');
    origin.position.set(-0.03, -0.03, 0);
    this.axes.add(origin);
  }

  // ---- scene --------------------------------------------------------------------------------

  // table: { mesh (vertices, faces as /api/sampler/scene/table), color, bounds [[min], [max]] };
  // objects: as /api/sampler/scene/geometry has them - each mesh named as its object.
  setScene(table, objects) {
    this.clearScene();
    const [min, max] = table.bounds;
    this.table = { min, max };
    this.content.add(new THREE.Mesh(
      meshGeometry(table),
      new THREE.MeshStandardMaterial({ color: table.color, roughness: 0.85, metalness: 0.02 }),
    ));
    // The table top's edges.
    const outline = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints([
        [min[0], min[1]], [max[0], min[1]], [max[0], max[1]], [min[0], max[1]],
      ].map(([x, y]) => new THREE.Vector3(x, y, max[2] + 0.001))),
      new THREE.LineBasicMaterial({ color: '#495057' }),
    );
    this.content.add(outline);
    objects.forEach((obj) => {
      const mesh = new THREE.Mesh(
        meshGeometry(obj),
        new THREE.MeshStandardMaterial({
          color: obj.color, roughness: 0.65, metalness: 0.05, flatShading: true,
        }),
      );
      mesh.name = obj.name;
      this.content.add(mesh);
    });
    this.buildAxes(Math.max(0.5, 0.45 * Math.max(max[0] - min[0], max[1] - min[1])));
    this.applyPlacement();
  }

  clearScene() {
    disposeTree(this.content);
    this.content.clear();
    this.table = null;
    this.applyPlacement();
  }

  // ---- robot --------------------------------------------------------------------------------

  setRobot(model, assetRoot, joints) {
    this.clearRobot();
    this.robot = new UrdfRobot(model, assetRoot, {
      onMeshes: (progress) => this.handlers.current.onMeshes?.(progress),
      onChange: () => this.requestRender(),
    });
    this.robot.setGripperYaw(this.gripperYaw);
    this.robot.setFingerExtension(this.fingerExtension);
    this.robot.setJointPositions(joints);
    this.robot.setMeshMode('visual');
    this.mount.add(this.robot);
    this.attachGizmo();
    this.buildDimensions();
  }

  // The robot drawn in other joint positions [rad, by name] - the hand cameras' views follow.
  setRobotJoints(joints) {
    if (!this.robot) return;
    this.robot.setJointPositions(joints);
    this.requestRender();
  }

  // Where the flange is in the robot's base frame (base_link on the table top, as graspsim and
  // the episodes have it): { position [x, y, z] m, tilt deg - its z axis, the gripper's approach
  // axis, against straight down } - or null.
  flangeInBase(flange) {
    if (!this.robot) return null;
    this.scene.updateMatrixWorld();
    const world = this.robot.flangeMatrixWorld(flange);
    if (!world) return null;
    const local = this.mount.matrixWorld.clone().invert().multiply(world);
    const position = new THREE.Vector3().setFromMatrixPosition(local);
    const axis = new THREE.Vector3().setFromMatrixColumn(local, 2).normalize();
    return {
      position: [position.x, position.y, position.z],
      tilt: THREE.MathUtils.radToDeg(Math.acos(Math.min(1, Math.max(-1, -axis.z)))),
    };
  }

  // The gripper turned about its approach axis as the setup mounts it [deg] (handE.js: gripperYaw).
  setGripperYaw(yawDeg) {
    this.gripperYaw = yawDeg || 0;
    this.robot?.setGripperYaw(this.gripperYaw);
    this.requestRender();
  }

  // The Hand-E's fingers as much longer as the setup has them [mm] (handE.js: fingerExtension).
  setFingerExtension(mm) {
    this.fingerExtension = mm || 0;
    this.robot?.setFingerExtension(this.fingerExtension);
    this.buildDimensions();
    this.requestRender();
  }

  clearRobot() {
    if (!this.robot) return;
    this.robot.removeFromParent();
    this.robot.dispose();
    this.robot = null;
    this.requestRender();
  }

  // ---- placement ----------------------------------------------------------------------------

  // yaw: deg; shift: [dx, dy] of the scene; anchor: [x, y] of the robot's anchor point on the
  // unmoved table (or null).
  setPlacement({ yaw, shift, anchor }) {
    this.yaw = yaw;
    this.shift = shift;
    this.anchor = anchor;
    this.applyPlacement();
  }

  applyPlacement() {
    const { table } = this;
    this.height = table ? table.max[2] : 0;
    this.content.position.set(this.shift[0], this.shift[1], 0);
    this.mount.position.set(0, 0, this.height);
    this.axes.position.set(0, 0, this.height);
    // The gizmo follows unless it is the one moving them.
    if (!this.transform.dragging) this.mount.rotation.set(0, 0, THREE.MathUtils.degToRad(this.yaw));
    if (table && !(this.transform.dragging && this.dragMode === 'table')) {
      this.handle.position.set(
        (table.min[0] + table.max[0]) / 2 + this.shift[0],
        (table.min[1] + table.max[1]) / 2 + this.shift[1],
        this.height,
      );
    }
    const anchorShown = !!(table && this.anchor);
    this.anchorMarker.visible = anchorShown;
    this.offsetLine.visible = anchorShown;
    if (anchorShown) {
      const point = new THREE.Vector3(this.anchor[0] + this.shift[0], this.anchor[1] + this.shift[1], this.height + 0.002);
      this.anchorMarker.position.copy(point);
      this.offsetLine.geometry.setFromPoints([point, new THREE.Vector3(0, 0, this.height + 0.002)]);
      this.offsetLine.computeLineDistances();
    }
    this.attachGizmo();
    this.requestRender();
  }

  // 'table' (move it in x and y), 'robot' (turn it about z) or 'none'.
  setDragMode(mode) {
    this.dragMode = mode;
    this.attachGizmo();
  }

  attachGizmo() {
    const target = { table: this.table && this.handle, robot: this.robot && this.mount }[this.dragMode];
    if (!target) {
      if (this.transform.object) this.transform.detach();
      this.requestRender();
      return;
    }
    if (this.transform.object !== target) this.transform.attach(target);
    const table = this.dragMode === 'table';
    this.transform.setMode(table ? 'translate' : 'rotate');
    this.transform.setSpace(table ? 'world' : 'local');
    Object.assign(this.transform, { showX: table, showY: table, showZ: !table });
    this.requestRender();
  }

  dragged(done) {
    if (this.dragMode === 'table' && this.table) {
      const { min, max } = this.table;
      const shift = [
        this.handle.position.x - (min[0] + max[0]) / 2,
        this.handle.position.y - (min[1] + max[1]) / 2,
      ];
      this.handlers.current.onShift?.(shift, done);
    } else if (this.dragMode === 'robot') {
      // Rotations about z only: the gizmo shows no other ring.
      const yaw = THREE.MathUtils.radToDeg(new THREE.Euler().setFromQuaternion(this.mount.quaternion, 'ZYX').z);
      this.handlers.current.onYaw?.(Math.round(yaw * 10) / 10, done);
    }
  }

  // ---- view ---------------------------------------------------------------------------------

  // Frames table and robot (about a metre above its base), and the axes.
  fitAll(direction) {
    const box = new THREE.Box3();
    if (this.table) {
      const { min, max } = this.table;
      box.expandByPoint(new THREE.Vector3(min[0] + this.shift[0], min[1] + this.shift[1], 0));
      box.expandByPoint(new THREE.Vector3(max[0] + this.shift[0], max[1] + this.shift[1], max[2]));
    }
    box.expandByPoint(new THREE.Vector3(-this.axisLength, -this.axisLength, this.height));
    box.expandByPoint(new THREE.Vector3(this.axisLength, this.axisLength, this.height + 0.9));
    this.setBounds(box);
    this.fit(direction);
  }

  setProjection(kind) {
    super.setProjection(kind);
    this.transform.camera = this.camera;
  }

  dispose() {
    [...this.handViews.keys()].forEach((name) => this.detachHandView(name));
    this.clearFrustums();
    this.frustumMaterial.dispose();
    this.dimensions.traverse((node) => node.material?.map?.dispose());
    disposeTree(this.dimensions);
    this.transform.detach();
    this.transform.dispose();
    this.transform.getHelper().removeFromParent();
    this.clearRobot();
    this.cameraSphereGeometry.dispose();
    this.cameraSphereMaterial.dispose();
    super.dispose();
  }
}
