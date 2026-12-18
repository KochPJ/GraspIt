import { useRef, useState } from 'react';

// Small 3D helpers shared by the bag trajectory view (annotation tab) and the live view (demo tab):
// an orthographic projection with the robot's Z up, an equal-scale bounding cube, the gripper colour
// scale, and drag-to-orbit. Plain SVG, no WebGL library — the robot PC is not reliably online and a
// few hundred points do not need one.

// Looking at the cell the way an operator stands in front of it: the robot base at the back, the
// gripper reaching towards the viewer, +X to the right and Z up. Only the starting point — the view
// is dragged from here.
export const DEFAULT_VIEW = { az: 0.65, el: 0.5 };

const OPEN_RGB = [0, 147, 116];      // theme primary — open
const CLOSED_RGB = [241, 90, 89];    // theme secondary — closed

export function gripperColor(closed01) {
  if (closed01 === null || closed01 === undefined) return '#ADB5BD';
  const rgb = OPEN_RGB.map((open, i) => Math.round(open + (CLOSED_RGB[i] - open) * closed01));
  return `rgb(${rgb.join(',')})`;
}

// Turn about the base Z axis by az, then tilt by el. Z stays up on screen; sy is already flipped for
// SVG's downward y.
export function project([x, y, z], { az, el }) {
  const x1 = x * Math.cos(az) - y * Math.sin(az);
  const y1 = x * Math.sin(az) + y * Math.cos(az);
  return {
    sx: x1,
    sy: -(z * Math.cos(el) + y1 * Math.sin(el)),
    depth: y1 * Math.cos(el) - z * Math.sin(el),
  };
}

// Equal scale on every axis: a 2 mm wobble must not look like the same motion as a 200 mm reach.
export function fitCube(points, minHalf = 5) {
  const lo = [Infinity, Infinity, Infinity];
  const hi = [-Infinity, -Infinity, -Infinity];
  points.forEach((p) => {
    for (let i = 0; i < 3; i += 1) {
      if (p[i] < lo[i]) lo[i] = p[i];
      if (p[i] > hi[i]) hi[i] = p[i];
    }
  });
  const center = lo.map((v, i) => (v + hi[i]) / 2);
  const half = Math.max(minHalf, ...hi.map((v, i) => (v - lo[i]) / 2)) * 1.1;
  return { center, half };
}

// A projector for a cube of half-size `half` around `center`, fitted into the -100..100 viewBox,
// plus the cube's wireframe and an X/Y/Z triad on its near-bottom corner.
export function cubeScene(center, half, view) {
  const scale = 88 / (half * Math.sqrt(3));
  const toScreen = (p) => {
    const q = project([p[0] - center[0], p[1] - center[1], p[2] - center[2]], view);
    return { x: q.sx * scale, y: q.sy * scale, depth: q.depth };
  };
  const corner = (sx, sy, sz) => toScreen([center[0] + sx * half, center[1] + sy * half, center[2] + sz * half]);
  const edges = [];
  [-1, 1].forEach((a) => [-1, 1].forEach((b) => {
    edges.push([corner(-1, a, b), corner(1, a, b)]);
    edges.push([corner(a, -1, b), corner(a, 1, b)]);
    edges.push([corner(a, b, -1), corner(a, b, 1)]);
  }));
  const origin = corner(-1, -1, -1);
  const axes = [
    { label: 'X', color: '#E03131', end: corner(1, -1, -1) },
    { label: 'Y', color: '#2F9E44', end: corner(-1, 1, -1) },
    { label: 'Z', color: '#1C7ED6', end: corner(-1, -1, 1) },
  ];
  return { toScreen, edges, origin, axes, edgeMm: half * 2 };
}

export const polylinePoints = (pts) => pts.map((p) => `${p.x.toFixed(2)},${p.y.toFixed(2)}`).join(' ');

// Drag to turn, double-click to reset. Spread `handlers` onto the element that holds the SVG.
export function useOrbit(initial = DEFAULT_VIEW) {
  const [view, setView] = useState(initial);
  const drag = useRef(null);
  const release = (event) => {
    drag.current = null;
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
  };
  const handlers = {
    onPointerDown: (event) => {
      drag.current = { x: event.clientX, y: event.clientY, view };
      event.currentTarget.setPointerCapture(event.pointerId);
    },
    onPointerMove: (event) => {
      if (!drag.current) return;
      const dx = event.clientX - drag.current.x;
      const dy = event.clientY - drag.current.y;
      setView({
        az: drag.current.view.az - dx * 0.01,
        el: Math.max(-1.45, Math.min(1.45, drag.current.view.el + dy * 0.01)),
      });
    },
    onPointerUp: release,
    onPointerCancel: release,
    onDoubleClick: () => setView(initial),
  };
  return { view, handlers };
}

// The cube wireframe and axis triad, as SVG children.
export function CubeFrame({ scene }) {
  return (
    <>
      {scene.edges.map(([a, b], i) => (
        // eslint-disable-next-line react/no-array-index-key
        <line key={i} x1={a.x} y1={a.y} x2={b.x} y2={b.y} stroke="#DEE2E6" strokeWidth={0.4} />
      ))}
      {scene.axes.map((axis) => (
        <g key={axis.label}>
          <line x1={scene.origin.x} y1={scene.origin.y} x2={axis.end.x} y2={axis.end.y} stroke={axis.color} strokeWidth={0.8} />
          <text x={axis.end.x} y={axis.end.y} fontSize={6} fill={axis.color} dx={2} dy={-2}>{axis.label}</text>
        </g>
      ))}
    </>
  );
}
