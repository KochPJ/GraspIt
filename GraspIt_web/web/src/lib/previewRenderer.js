import * as THREE from 'three';
import Viewport, { disposeTree } from './viewport';

const VALID_COLOR = '#2F9E44';
const INVALID_COLOR = '#E03131';
const LINE_COLOR = '#212529';

// The angle between each contact's outward normal and the line out of the object through it -
// exactly what GraspSampler._is_antipodal compares with arctan(friction): the pair passes when
// both angles are below it.
export function contactAngles(pair) {
  const p1 = new THREE.Vector3(...pair.p1);
  const p2 = new THREE.Vector3(...pair.p2);
  const angle = (normal, from, to) => new THREE.Vector3(...normal).angleTo(from.clone().sub(to));
  return { a1: angle(pair.n1, p1, p2), a2: angle(pair.n2, p2, p1), distance: p1.distanceTo(p2) };
}

function cylinderBetween(a, b, radius, material) {
  const length = a.distanceTo(b);
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length, 12), material);
  mesh.position.copy(a).add(b).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
  return mesh;
}

/**
 * One object as a point cloud (what sample_surface draws on it for num_points), and a contact
 * pair with its two friction cones and the line through both contacts. Each cone has its apex
 * at the contact and opens into the object along the inward normal, with half-angle
 * arctan(friction) - so its radius is height x friction, and the coefficient opens and closes it
 * directly. A cone is green while the line runs inside it, red when it leaves it. Cones, line and
 * contacts are drawn over the cloud, which at a few ten thousand points would hide them.
 */
export default class PreviewRenderer extends Viewport {
  constructor(container) {
    super(container);
    this.cloud = new THREE.Group();
    this.pairGroup = new THREE.Group();
    this.overlay = (material) => Object.assign(material, { depthTest: false });
    this.scene.add(this.cloud, this.pairGroup);
    this.pair = null;
    this.friction = 0.4;
    this.objectSize = 0.1;
  }

  setPoints(positions, color) {
    disposeTree(this.cloud);
    this.cloud.clear();
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.computeBoundingBox();
    this.cloud.add(new THREE.Points(geometry, new THREE.PointsMaterial({ color, size: 3, sizeAttenuation: false })));
    this.setBounds(geometry.boundingBox.clone());
    // Contacts and line are sized by the object, not by the pair, so a narrow pair stays visible.
    this.objectSize = geometry.boundingBox.getSize(new THREE.Vector3()).length();
    this.drawPair();
    this.requestRender();
  }

  setPair(pair) {
    this.pair = pair;
    this.drawPair();
  }

  setFriction(friction) {
    this.friction = friction;
    this.drawPair();
  }

  drawPair() {
    disposeTree(this.pairGroup);
    this.pairGroup.clear();
    if (this.pair) {
      const p1 = new THREE.Vector3(...this.pair.p1);
      const p2 = new THREE.Vector3(...this.pair.p2);
      const distance = p1.distanceTo(p2);
      const height = distance * 0.5;
      const mu = Math.max(0, this.friction);
      const halfAngle = Math.atan(mu);
      const { a1, a2 } = contactAngles(this.pair);

      [[p1, this.pair.n1, a1], [p2, this.pair.n2, a2]].forEach(([apex, normal, angle]) => {
        const geometry = new THREE.ConeGeometry(height * mu, height, 64, 1, true);
        geometry.translate(0, -height / 2, 0);           // apex at the origin, opening towards -Y
        const cone = new THREE.Mesh(geometry, this.overlay(new THREE.MeshStandardMaterial({
          color: angle < halfAngle ? VALID_COLOR : INVALID_COLOR,
          transparent: true,
          opacity: 0.4,
          side: THREE.DoubleSide,
          depthWrite: false,
        })));
        cone.position.copy(apex);
        // +Y onto the outward normal, so the opening (-Y) points into the object.
        cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(...normal).normalize());
        this.pairGroup.add(cone);

        const dot = new THREE.Mesh(
          new THREE.SphereGeometry(this.objectSize * 0.008, 16, 12),
          this.overlay(new THREE.MeshStandardMaterial({ color: LINE_COLOR })),
        );
        dot.position.copy(apex);
        this.pairGroup.add(dot);
      });

      // The connecting line, run on past both contacts so it visibly goes through them.
      const dir = p2.clone().sub(p1).normalize();
      this.pairGroup.add(cylinderBetween(
        p1.clone().addScaledVector(dir, -distance * 0.35),
        p2.clone().addScaledVector(dir, distance * 0.35),
        this.objectSize * 0.0025,
        this.overlay(new THREE.MeshStandardMaterial({ color: LINE_COLOR })),
      ));
      this.pairGroup.traverse((node) => { node.renderOrder = 1; });
    }
    this.requestRender();
  }
}
