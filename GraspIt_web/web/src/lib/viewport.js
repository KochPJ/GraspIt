import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// What both 3D views share - the scene view and the num_points/friction preview: a canvas in a
// container, a perspective and an orthographic camera, orbit controls, and rendering only when
// something changed (orbit, resize, new data) rather than every frame.
//
// The sampler's world is Z-up (table plane at the bottom of the scene), so the cameras are too.

const BACKGROUND = '#F1F3F5';
const FOV = 40;

// Directions the camera looks FROM, relative to the centre. "Oben" is a hair off the pole:
// OrbitControls cannot orbit when the view direction is exactly its up axis.
export const VIEWS = {
  iso: [1, -1.3, 0.9],
  top: [0, -0.0001, 1],
  front: [0, -1, 0.0001],
  side: [1, 0, 0.0001],
};

export function decodeBase64(b64, Type) {
  const binary = atob(b64);
  const bytes = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i += 1) bytes[i] = binary.charCodeAt(i);
  return new Type(bytes.buffer);
}

export function meshGeometry({ vertices, faces }) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(decodeBase64(vertices, Float32Array), 3));
  geometry.setIndex(new THREE.BufferAttribute(decodeBase64(faces, Uint32Array), 1));
  geometry.computeVertexNormals();
  geometry.computeBoundingSphere();
  return geometry;
}

export function disposeTree(root) {
  root.traverse((node) => {
    node.geometry?.dispose();
    node.material?.dispose();
  });
}

export default class Viewport {
  constructor(container) {
    this.container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.domElement.style.display = 'block';
    container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(BACKGROUND);
    this.scene.add(new THREE.HemisphereLight('#ffffff', '#8D99AE', 1.6));

    this.perspective = new THREE.PerspectiveCamera(FOV, 1, 0.0005, 100);
    this.orthographic = new THREE.OrthographicCamera(-1, 1, 1, -1, -100, 100);
    [this.perspective, this.orthographic].forEach((camera) => {
      camera.up.set(0, 0, 1);
      // A head light: whichever side the scene is turned to is the lit one.
      const light = new THREE.DirectionalLight('#ffffff', 1.4);
      light.position.set(0.3, 0.5, 1);
      camera.add(light);
      this.scene.add(camera);
    });
    this.camera = this.perspective;

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.screenSpacePanning = true;
    this.controls.addEventListener('change', () => this.requestRender());

    this.bounds = null;
    this.renderPending = false;
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(container);
    this.resize();
  }

  requestRender() {
    if (this.renderPending) return;
    this.renderPending = true;
    requestAnimationFrame(() => {
      this.renderPending = false;
      this.draw();
    });
  }

  // One picture - a subclass may draw more with it (placementRenderer.js: the hand camera's).
  draw() {
    this.renderer.render(this.scene, this.camera);
  }

  resize() {
    const width = Math.max(1, this.container.clientWidth);
    const height = Math.max(1, this.container.clientHeight);
    this.renderer.setSize(width, height);
    this.perspective.aspect = width / height;
    this.perspective.updateProjectionMatrix();
    this.updateOrthoFrustum(this.orthoHalfHeight ?? 0.3);
    this.requestRender();
  }

  updateOrthoFrustum(halfHeight) {
    this.orthoHalfHeight = halfHeight;
    const aspect = this.perspective.aspect;
    Object.assign(this.orthographic, {
      left: -halfHeight * aspect, right: halfHeight * aspect, top: halfHeight, bottom: -halfHeight,
    });
    this.orthographic.updateProjectionMatrix();
  }

  // What fit() frames - a THREE.Box3.
  setBounds(box) {
    this.bounds = box;
    this.controls.target.copy(box.getCenter(new THREE.Vector3()));
  }

  // Frames the bounds from `direction` (one of VIEWS), or from where the camera looks now.
  fit(direction) {
    if (!this.bounds) return;
    const center = this.bounds.getCenter(new THREE.Vector3());
    const radius = Math.max(0.005, this.bounds.getBoundingSphere(new THREE.Sphere()).radius);
    const dir = direction
      ? new THREE.Vector3(...direction).normalize()
      : this.camera.position.clone().sub(this.controls.target).normalize();
    const minHalfFov = Math.min(
      THREE.MathUtils.degToRad(FOV / 2),
      Math.atan(Math.tan(THREE.MathUtils.degToRad(FOV / 2)) * this.perspective.aspect),
    );
    const distance = (radius / Math.sin(minHalfFov)) * 1.05;

    this.controls.target.copy(center);
    this.perspective.position.copy(center).addScaledVector(dir, distance);
    this.orthographic.position.copy(center).addScaledVector(dir, radius * 4);
    this.orthographic.zoom = 1;
    this.updateOrthoFrustum((radius * 1.05) / Math.min(1, this.perspective.aspect));
    this.camera.lookAt(center);
    this.controls.update();
    this.requestRender();
  }

  // Swaps the camera, keeping where it looks from and how much of the scene it shows.
  setProjection(kind) {
    const next = kind === 'orthographic' ? this.orthographic : this.perspective;
    if (next === this.camera) return;
    const target = this.controls.target;
    const offset = this.camera.position.clone().sub(target);
    const tanHalf = Math.tan(THREE.MathUtils.degToRad(FOV / 2));
    if (next === this.orthographic) {
      this.updateOrthoFrustum(offset.length() * tanHalf);
      this.orthographic.zoom = 1;
      this.orthographic.position.copy(target).addScaledVector(offset.normalize(), this.orthoHalfHeight * 8);
    } else {
      const visibleHalfHeight = this.orthoHalfHeight / this.orthographic.zoom;
      this.perspective.position.copy(target).addScaledVector(offset.normalize(), visibleHalfHeight / tanHalf);
    }
    next.lookAt(target);
    this.camera = next;
    this.controls.object = next;
    this.controls.update();
    this.requestRender();
  }

  dispose() {
    this.resizeObserver.disconnect();
    this.controls.dispose();
    disposeTree(this.scene);
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}
