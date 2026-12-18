import * as THREE from 'three';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import PlacementRenderer, { labelSprite } from './placementRenderer';
import { disposeTree } from './viewport';
import {
  REACH, TYPE_COLORS, directionVector, previewSegments,
} from './testSets';

const OUTSIDE_COLOR = '#E03131';
const MARKER_RADIUS = 0.018;
const TRIAD_LENGTH = 0.06;
// The paths are drawn in pieces this long, each coloured by whether it is within reach [m] - this
// many pixels wide.
const PIECE = 0.01;
const LINE_WIDTH = 4;

// Always drawn on top of the robot and the table.
const onTop = (material) => Object.assign(material, { depthTest: false, transparent: true });

/**
 * graspsim's tests seen without Isaac Sim: the setup's robot and the scene as the placement view
 * shows them (PlacementRenderer, nothing to drag), and on top the TCP's path through the test set
 * from an object of the scene - each test in its colour, numbered, red where the flange would be
 * beyond the arm's reach (the shell: REACH, the hand assumed pointing down) - and a marker that
 * plays it: the TCP along the paths, its axes turning for rotate, the robot's joint swinging for
 * the pendulum (at the robot's start pose; in the test it swings at the lifted grasp).
 *
 * `handlers.current.onProgress({ index, time, duration })` hears where the playback is.
 */
export default class TestPreviewRenderer extends PlacementRenderer {
  constructor(container, handlers) {
    super(container, handlers);
    this.setDragMode('none');
    this.objectBoxes = [];
    this.homeJoints = null;
    this.robotName = null;
    this.tests = [];
    this.segments = [];
    this.start = null;
    this.showReach = true;

    this.paths = new THREE.Group();
    this.scene.add(this.paths);
    this.reach = new THREE.Group();
    this.scene.add(this.reach);

    this.marker = new THREE.Mesh(
      new THREE.SphereGeometry(MARKER_RADIUS, 20, 14),
      onTop(new THREE.MeshBasicMaterial({ color: '#212529' })),
    );
    this.marker.renderOrder = 6;
    this.marker.visible = false;
    this.scene.add(this.marker);
    // The TCP's axes (x red, y green, z blue), the hand assumed pointing down
    this.triad = new THREE.Group();
    ['#E03131', '#2F9E44', '#1971C2'].forEach((color, i) => {
      const end = new THREE.Vector3().setComponent(i, TRIAD_LENGTH);
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), end]),
        onTop(new THREE.LineBasicMaterial({ color })),
      );
      line.renderOrder = 6;
      this.triad.add(line);
    });
    this.triad.visible = false;
    this.scene.add(this.triad);

    this.playing = false;
    this.frame = null;
    this.time = 0;
  }

  // ---- scene and robot ------------------------------------------------------------------------

  setScene(table, objects) {
    super.setScene(table, objects);
    // The table's mesh and its outline come first, then the objects in their order.
    this.objectBoxes = this.content.children.slice(2).map((mesh) => {
      mesh.geometry.computeBoundingBox();
      return mesh.geometry.boundingBox.clone();
    });
    this.rebuild();
  }

  clearScene() {
    this.objectBoxes = [];
    super.clearScene();
  }

  setRobot(model, assetRoot, joints, robotName) {
    super.setRobot(model, assetRoot, joints);
    this.homeJoints = { ...joints };
    this.robotName = robotName;
    this.rebuild();
  }

  applyPlacement() {
    super.applyPlacement();
    if (this.objectBoxes) this.rebuild();
  }

  // ---- tests ----------------------------------------------------------------------------------

  // tests: the draft's (numbers as text are fine); object: the index of the object they start at.
  setTests(tests, object) {
    this.tests = tests;
    this.object = object;
    this.rebuild();
  }

  setReachVisible(visible) {
    this.showReach = visible;
    this.reach.visible = visible;
    this.requestRender();
  }

  // The TCP at the grasp: the top of the object's bounding box, a little into it (world).
  objectStart() {
    const box = this.objectBoxes?.[this.object];
    if (!box) return null;
    const depth = Math.min(0.02, (box.max.z - box.min.z) / 2);
    return [
      (box.min.x + box.max.x) / 2 + this.shift[0],
      (box.min.y + box.max.y) / 2 + this.shift[1],
      box.max.z - depth,
    ];
  }

  get base() {
    return [0, 0, this.height];
  }

  // Whether the flange, the hand pointing down, is beyond the arm's reach with the TCP at `point`.
  outside(point) {
    const reach = REACH[this.robotName];
    if (!reach) return false;
    const shoulder = [0, 0, this.height + reach.shoulder];
    const flange = [point[0], point[1], point[2] + reach.tcp];
    return Math.hypot(...flange.map((v, i) => v - shoulder[i])) > reach.reach;
  }

  rebuild() {
    if (!this.paths) return;
    this.stop();
    this.paths.traverse((node) => node.material?.map?.dispose());
    disposeTree(this.paths);
    this.paths.clear();
    this.buildReach();
    this.start = this.objectStart();
    this.segments = this.start ? previewSegments(this.tests, this.start, this.base) : [];
    this.segments.forEach((segment) => this.drawSegment(segment));
    this.showAt(0);
    this.requestRender();
  }

  buildReach() {
    disposeTree(this.reach);
    this.reach.clear();
    const reach = REACH[this.robotName];
    if (!reach) return;
    const center = new THREE.Vector3(0, 0, this.height + reach.shoulder);
    // The upper half: what is below the table does not matter.
    const shell = new THREE.Mesh(
      new THREE.SphereGeometry(reach.reach, 48, 24, 0, Math.PI * 2, 0, Math.PI / 2 + 0.2),
      new THREE.MeshBasicMaterial({
        color: '#1971C2', transparent: true, opacity: 0.07, depthWrite: false, side: THREE.DoubleSide,
      }),
    );
    shell.rotation.x = Math.PI / 2;
    shell.position.copy(center);
    this.reach.add(shell);
    // Where the flange can get at table height, a little above it: a circle on the table top
    const rise = reach.tcp - reach.shoulder + 0.03;
    const radius = Math.sqrt(Math.max(0, reach.reach ** 2 - rise ** 2));
    const ring = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(Array.from({ length: 96 }, (_v, i) => {
        const a = (i / 96) * Math.PI * 2;
        return new THREE.Vector3(Math.cos(a) * radius, Math.sin(a) * radius, this.height + 0.002);
      })),
      new THREE.LineDashedMaterial({ color: '#1971C2', dashSize: 0.03, gapSize: 0.02 }),
    );
    ring.computeLineDistances();
    this.reach.add(ring);
    this.reach.visible = this.showReach;
  }

  drawSegment(segment) {
    const color = new THREE.Color(TYPE_COLORS[segment.test.type] || '#495057');
    const red = new THREE.Color(OUTSIDE_COLOR);
    const positions = [];
    const colors = [];
    for (let i = 1; i < segment.points.length; i += 1) {
      const a = new THREE.Vector3(...segment.points[i - 1]);
      const b = new THREE.Vector3(...segment.points[i]);
      const pieces = Math.max(1, Math.ceil(a.distanceTo(b) / PIECE));
      for (let k = 0; k < pieces; k += 1) {
        const p = a.clone().lerp(b, k / pieces);
        const q = a.clone().lerp(b, (k + 1) / pieces);
        const c = this.outside(q.toArray()) ? red : color;
        positions.push(p.x, p.y, p.z, q.x, q.y, q.z);
        colors.push(c.r, c.g, c.b, c.r, c.g, c.b);
      }
    }
    if (positions.length) {
      const geometry = new LineSegmentsGeometry().setPositions(positions).setColors(colors);
      const material = onTop(new LineMaterial({ linewidth: LINE_WIDTH, vertexColors: true }));
      material.resolution.set(this.container.clientWidth, this.container.clientHeight);
      const lines = new LineSegments2(geometry, material);
      lines.renderOrder = 5;
      this.paths.add(lines);
      // Arrow heads at the end of each leg
      for (let i = 1; i < segment.points.length; i += 1) {
        const a = new THREE.Vector3(...segment.points[i - 1]);
        const b = new THREE.Vector3(...segment.points[i]);
        if (a.distanceTo(b) < 1e-4) continue;
        const cone = new THREE.Mesh(
          new THREE.ConeGeometry(0.008, 0.022, 12),
          onTop(new THREE.MeshBasicMaterial({ color: this.outside(b.toArray()) ? red : color })),
        );
        cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
        cone.position.copy(b);
        cone.renderOrder = 5;
        this.paths.add(cone);
      }
    }
    // Its number beside where it starts
    const label = labelSprite(String(segment.index + 1), `#${color.getHexString()}`);
    label.scale.multiplyScalar(0.8);
    label.position.set(...segment.points[0]).add(new THREE.Vector3(0.025, 0.025, 0.02 + 0.02 * (segment.index % 3)));
    this.paths.add(label);
  }

  // The wide lines need the canvas' size.
  resize() {
    super.resize();
    this.paths?.traverse((node) => {
      if (node.material?.isLineMaterial) node.material.resolution.set(this.container.clientWidth, this.container.clientHeight);
    });
  }

  // ---- playback -------------------------------------------------------------------------------

  get duration() {
    return this.segments.reduce((total, s) => total + s.duration, 0);
  }

  play() {
    if (!this.segments.length) return;
    if (this.time >= this.duration) this.time = 0;
    this.playing = true;
    let last = performance.now();
    const tick = (now) => {
      if (!this.playing) return;
      this.time += (now - last) / 1000;
      last = now;
      if (this.time >= this.duration) {
        this.time = this.duration;
        this.playing = false;
      }
      this.showAt(this.time);
      if (this.playing) this.frame = requestAnimationFrame(tick);
      else this.handlers.current.onPlaying?.(false);
    };
    this.frame = requestAnimationFrame(tick);
    this.handlers.current.onPlaying?.(true);
  }

  pause() {
    this.playing = false;
    if (this.frame) cancelAnimationFrame(this.frame);
    this.frame = null;
    this.handlers.current.onPlaying?.(false);
  }

  stop() {
    this.pause();
    this.time = 0;
  }

  seek(time) {
    this.time = Math.min(Math.max(0, time), this.duration);
    this.showAt(this.time);
  }

  // Marker, TCP axes and robot as they are `time` seconds into the test set.
  showAt(time) {
    let left = time;
    let current = null;
    let local = 0;
    for (const segment of this.segments) {
      current = segment;
      local = left;
      if (left <= segment.duration) break;
      left -= segment.duration;
    }
    const joints = this.homeJoints && { ...this.homeJoints };
    this.triad.visible = false;
    if (!current || !this.start) {
      this.marker.visible = false;
    } else {
      const { point, angle } = current.at(Math.min(local, current.duration));
      this.marker.visible = true;
      this.marker.position.set(...point);
      this.marker.material.color.set(TYPE_COLORS[current.test.type] || '#212529');
      if (current.test.type === 'rotate') this.showTriad(point, current.test.axis, angle);
      if (current.test.type === 'pendulum' && joints) {
        const settings = current.test.robots?.[this.robotName];
        if (settings && settings.joint in joints) {
          const center = settings.center === '' || settings.center == null
            ? joints[settings.joint] : (Number(settings.center) * Math.PI) / 180;
          joints[settings.joint] = center + angle;
        }
      }
      this.handlers.current.onProgress?.({ index: current.index, time, duration: this.duration });
    }
    if (joints && this.robot) this.robot.setJointPositions(joints);
    this.requestRender();
  }

  // The TCP's axes at `point` - z down, x away from the robot - turned about `axis` by `angle`.
  showTriad(point, axis, angle) {
    const x = new THREE.Vector3(...directionVector('+x', 'robot', this.base, point));
    const z = new THREE.Vector3(0, 0, -1);
    const y = new THREE.Vector3().crossVectors(z, x);
    const basis = new THREE.Matrix4().makeBasis(x, y, z);
    const turn = new THREE.Matrix4().makeRotationAxis(
      new THREE.Vector3().setComponent({ x: 0, y: 1, z: 2 }[axis] ?? 2, 1), angle,
    );
    this.triad.matrixAutoUpdate = false;
    this.triad.matrix.copy(new THREE.Matrix4().setPosition(...point).multiply(basis).multiply(turn));
    this.triad.matrixWorldNeedsUpdate = true;
    this.triad.visible = true;
  }

  dispose() {
    this.pause();
    disposeTree(this.paths);
    disposeTree(this.reach);
    super.dispose();
  }
}
