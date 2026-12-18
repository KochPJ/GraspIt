import React from 'react';

/**
 * Where the <img> actually paints inside its box.
 *
 * The stream is rendered with objectFit:'contain', so the picture is scaled by the
 * smaller axis ratio and centred, leaving letterbox bars. Everything drawn on top has to
 * line up with the *picture*, not the box, or the overlay drifts away from the image at
 * any aspect ratio but the stream's own.
 *
 * Returns null until the image has loaded and has a size.
 */
export function renderedRect(img) {
  if (!img) return null;
  const { naturalWidth, naturalHeight } = img;
  if (!naturalWidth || !naturalHeight) return null;

  const rect = img.getBoundingClientRect();
  if (!rect.width || !rect.height) return null;

  const scale = Math.min(rect.width / naturalWidth, rect.height / naturalHeight);
  const width = naturalWidth * scale;
  const height = naturalHeight * scale;
  return {
    left: (rect.width - width) / 2,
    top: (rect.height - height) / 2,
    width,
    height,
    naturalWidth,
    naturalHeight,
    scale,
  };
}

/** Clamp a rectangle to the image and normalise it to positive width/height. */
export function normaliseRoi(a, b, naturalWidth, naturalHeight) {
  const x0 = Math.max(0, Math.min(a.u, b.u));
  const y0 = Math.max(0, Math.min(a.v, b.v));
  const x1 = Math.min(naturalWidth, Math.max(a.u, b.u));
  const y1 = Math.min(naturalHeight, Math.max(a.v, b.v));
  const width = Math.round(x1 - x0);
  const height = Math.round(y1 - y0);
  if (width < 8 || height < 8) return null; // a stray click, not a drag
  return { x: Math.round(x0), y: Math.round(y0), width, height };
}

// One hue per detected object. Grasps inherit their parent instrument's hue, so colour
// answers "which object is this grasp for" while SHAPE answers "what kind of thing is
// this": a thin axis-aligned box is a detection, a rotated polygon with heavy end bars is
// a grasp, and a dashed cyan rectangle is the search region. Three visual languages that
// stay apart even when they overlap, which they routinely do.
const GRASP_COLORS = ['#ff5252', '#ffab40', '#69f0ae', '#ea80fc',
                      '#40c4ff', '#ffd740', '#b388ff', '#64ffda'];

// Containers get one fixed colour rather than a per-item hue, because unlike detections they are
// not a set to be told apart at a glance — they are named, and the name chip is how you tell them
// apart. One colour also keeps them from being mistaken for a detection, which the per-object
// hues would invite.
const CONTAINER_COLOR = '#00c853';

/**
 * A centred line along the polygon's longest edge, showing which way instruments will lie.
 * Returns null for a degenerate shape.
 */
export function longestEdgeIndicator(points) {
  if (!points || points.length < 2) return null;
  let best = null;
  let bestLen = 0;
  for (let i = 0; i < points.length; i += 1) {
    const a = points[i];
    const b = points[(i + 1) % points.length];
    const len = Math.hypot(b.u - a.u, b.v - a.v);
    if (len > bestLen) { bestLen = len; best = { a, b }; }
  }
  if (!best || bestLen <= 0) return null;
  const cu = points.reduce((sum, p) => sum + p.u, 0) / points.length;
  const cv = points.reduce((sum, p) => sum + p.v, 0) / points.length;
  // 40% of the edge length either side of the centre: long enough to read the angle, short
  // enough not to be mistaken for the outline.
  const dx = (best.b.u - best.a.u) * 0.4;
  const dy = (best.b.v - best.a.v) * 0.4;
  return { x1: cu - dx, y1: cv - dy, x2: cu + dx, y2: cv + dy };
}
const CONTAINER_WARN_COLOR = '#ff9100';

// A manual aim is yellow; a SAVED grasping pose is the same shape in teal, so what Execute will do
// stays tellable apart when a new aim is dragged next to it.
const AIM_COLOR = '#ffea00';
const SAVED_AIM_COLOR = '#1de9b6';

/**
 * The pressed point, and once dragged, the jaws where they will be: a dashed stroke along the
 * dragged direction with a heavy bar either side of it, parallel to it — the finger faces, spaced
 * across the closing direction. Same heavy-bar language as a detected grasp's finger faces.
 */
function AimMarks({ aim, color, scale }) {
  const mark = 8 / scale;
  const hasDir = typeof aim.angle === 'number';
  // (cos, sin) is the closing direction; the drag, and so each jaw, runs along (sin, -cos).
  const cos = hasDir ? Math.cos(aim.angle) : 0;
  const sin = hasDir ? Math.sin(aim.angle) : 0;
  const reach = Math.max(aim.length || 0, 20 / scale);
  const gap = Math.max(reach * 0.35, 10 / scale);
  const jaws = [1, -1].map((s) => ({ u: aim.u + s * gap * cos, v: aim.v + s * gap * sin }));
  return (
    <g style={{ pointerEvents: 'none' }}>
      {hasDir && (
        <>
          <line
            x1={aim.u + reach * sin} y1={aim.v - reach * cos}
            x2={aim.u - reach * sin} y2={aim.v + reach * cos}
            stroke={color} strokeWidth={2} strokeDasharray="6 4"
            vectorEffect="non-scaling-stroke"
          />
          {jaws.map((e, i) => (
            <line
              key={`jaw-${i}`}
              x1={e.u + reach * sin} y1={e.v - reach * cos}
              x2={e.u - reach * sin} y2={e.v + reach * cos}
              stroke={color} strokeWidth={5} vectorEffect="non-scaling-stroke"
            />
          ))}
        </>
      )}
      <line
        x1={aim.u - mark} y1={aim.v} x2={aim.u + mark} y2={aim.v}
        stroke={color} strokeWidth={2} vectorEffect="non-scaling-stroke"
      />
      <line
        x1={aim.u} y1={aim.v - mark} x2={aim.u} y2={aim.v + mark}
        stroke={color} strokeWidth={2} vectorEffect="non-scaling-stroke"
      />
    </g>
  );
}

/**
 * Draws the search region, the detected grasp rectangles and the operator's containers over the
 * stream.
 *
 * Four things share this picture and must stay tellable apart without a legend:
 *   dashed cyan rectangle       the search region  — where the detector looks
 *   thin coloured box + top chip  a detection      — an object the camera found
 *   rotated polygon, heavy ends   a grasp          — how to close the jaws on one
 *   solid green box + bottom chip a container      — an Ablageort, where to put things down
 * Shape carries the kind, colour carries the identity, and the chips sit on opposite edges
 * because containers routinely have detections inside them.
 *
 * The SVG is sized to the rendered picture and given a viewBox in source-image pixels,
 * so every coordinate here is just the pixel value the backend returned — no scaling
 * arithmetic, and it stays correct when the card is resized. Strokes use
 * vectorEffect="non-scaling-stroke" so lines stay hairline-thin instead of being blown
 * up by the viewBox scale.
 */
export default function GraspRoiOverlay({
  geom,
  roi,
  dragRoi,
  instruments = [],
  grasps = [],
  selectedIndex = -1,
  onSelectGrasp,
  containers = [],
  selectedContainerId = '',
  // Corners placed so far while drawing a new Ablageort, plus wherever the cursor is. Drawn as
  // its own preview so the operator sees the shape close as they click.
  draftPolygon = null,
  draftCursor = null,
  // Fires when a corner handle is grabbed; absent means handles are not interactive.
  onCornerDown,
  onBodyDown,
  // Manual click-and-drag: { u, v, angle, length }. angle is the grasp (closing) angle, a quarter
  // turn from the drag, and null until the drag is long enough to mean a direction; length is the
  // drag in source-image pixels.
  aim = null,
  // The saved grasping pose, same shape as `aim`.
  savedAim = null,
}) {
  if (!geom) return null;

  const labelSize = 14 / geom.scale; // keep text a constant size on screen
  const shown = dragRoi || roi;

  return (
    <svg
      width={geom.width}
      height={geom.height}
      viewBox={`0 0 ${geom.naturalWidth} ${geom.naturalHeight}`}
      preserveAspectRatio="none"
      style={{
        position: 'absolute',
        left: geom.left,
        top: geom.top,
        // Let clicks through to the <img> underneath; individual grasps opt back in.
        pointerEvents: 'none',
        overflow: 'visible',
      }}
    >
      {shown && (
        <>
          <rect
            x={shown.x}
            y={shown.y}
            width={shown.width}
            height={shown.height}
            fill="rgba(0, 229, 255, 0.08)"
            stroke="#00e5ff"
            strokeDasharray="6 4"
            strokeWidth={2}
            vectorEffect="non-scaling-stroke"
          />
          <text
            x={shown.x + 4 / geom.scale}
            y={shown.y - 6 / geom.scale}
            fill="#00e5ff"
            fontSize={labelSize}
            fontFamily="monospace"
          >
            {`search region ${shown.width}x${shown.height}`}
          </text>
        </>
      )}

      {containers.map((c) => {
        const pts = c.polygon_px;
        if (!pts || pts.length < 3) return null;
        // Bounding box only for placing the name chip; the shape itself is the polygon below.
        const minU = Math.min(...pts.map((pt) => pt.u));
        const minV = Math.min(...pts.map((pt) => pt.v));
        const maxV = Math.max(...pts.map((pt) => pt.v));
        const b = { x: minU, y: minV };
        // A rescaled or partly-unreprojected container is still shown — it is where the operator
        // drew it — but in the warning colour and dashed, so "there is a box here" and "trust
        // these coordinates" stay separate claims.
        const color = c.warning ? CONTAINER_WARN_COLOR : CONTAINER_COLOR;
        const selected = c.id === selectedContainerId;
        const chipH = labelSize * 1.35;
        const chipW = (c.name.length * labelSize * 0.62) + labelSize * 0.6;
        // Chip at the BOTTOM-left: a detection's chip sits above its box, and containers
        // routinely contain detections, so putting both on top would stack them illegibly.
        const chipY = maxV + 2 / geom.scale + chipH > geom.naturalHeight
          ? maxV - chipH - 2 / geom.scale
          : maxV + 2 / geom.scale;
        // The longest DRAWN edge. The robot aligns to the longest REPROJECTED edge, which under
        // perspective can be a different side — so this is a hint, not the authority. The two
        // agree whenever the four corners trace a real rectangle on the bench, which is what
        // free corners are for.
        const longEdge = longestEdgeIndicator(pts);
        return (
          // The outline itself is NOT interactive: a container fills a large area of the
          // picture, and a clickable fill would swallow the clicks that place the next corner of
          // a new one. Selection happens in the <img> handler instead (CameraStreamCard's
          // handleMouseUp). The exceptions are the handles and the move-area below, which exist
          // only on the SELECTED container and opt back in individually.
          <g key={`container-${c.id}`} style={{ pointerEvents: 'none' }}>
            <polygon
              points={pts.map((pt) => `${pt.u},${pt.v}`).join(' ')}
              fill={selected ? 'rgba(0, 200, 83, 0.18)' : 'rgba(0, 200, 83, 0.07)'}
              stroke={color}
              strokeWidth={selected ? 4 : 2.5}
              strokeDasharray={c.warning ? '8 5' : undefined}
              vectorEffect="non-scaling-stroke"
            />
            {longEdge && (
              // The direction an instrument ends up lying in: along the container's longest
              // edge. Drawn through the middle rather than on the edge itself so it reads as
              // "things end up pointing this way" instead of as part of the outline.
              <line
                x1={longEdge.x1} y1={longEdge.y1} x2={longEdge.x2} y2={longEdge.y2}
                stroke={color}
                strokeWidth={1.5}
                strokeDasharray="10 6"
                opacity={0.75}
                vectorEffect="non-scaling-stroke"
              />
            )}
            <rect x={b.x} y={chipY} width={chipW} height={chipH} fill={color} rx={2 / geom.scale} />
            <text
              x={b.x + labelSize * 0.3}
              y={chipY + chipH * 0.75}
              fill="#111"
              fontSize={labelSize}
              fontFamily="monospace"
              fontWeight="bold"
            >
              {c.name}
            </text>

            {selected && onBodyDown && (
              // An invisible grab area over the shape, so dragging anywhere inside moves the
              // whole Ablageort. Only on the SELECTED one: an always-grabbable fill would
              // swallow the clicks that select a different container or target a pixel.
              <polygon
                points={pts.map((pt) => `${pt.u},${pt.v}`).join(' ')}
                fill="transparent"
                style={{ pointerEvents: 'visiblePainted', cursor: 'move' }}
                onMouseDown={(e) => { e.stopPropagation(); onBodyDown(c.id, e); }}
              />
            )}
            {selected && onCornerDown && pts.map((pt, index) => (
              <circle
                key={`handle-${index}`}
                cx={pt.u}
                cy={pt.v}
                // Constant size on screen, and generous: a 6 px target at this zoom is a
                // frustrating thing to hit with a mouse.
                r={7 / geom.scale}
                fill="#fff"
                stroke={color}
                strokeWidth={2.5}
                vectorEffect="non-scaling-stroke"
                style={{ pointerEvents: 'visiblePainted', cursor: 'grab' }}
                onMouseDown={(e) => { e.stopPropagation(); onCornerDown(c.id, index, e); }}
              />
            ))}
          </g>
        );
      })}

      {(() => {
        if (!draftPolygon || !draftPolygon.length) return null;
        // Rubber band to the cursor, and a closing line back to the first corner once there are
        // enough points for the shape to be readable. Both dashed, so a shape being drawn never
        // looks like one that exists.
        const live = draftCursor ? [...draftPolygon, draftCursor] : draftPolygon;
        const handle = 5 / geom.scale;
        return (
          <g style={{ pointerEvents: 'none' }}>
            <polyline
              points={live.map((pt) => `${pt.u},${pt.v}`).join(' ')}
              fill="none"
              stroke={CONTAINER_COLOR}
              strokeWidth={2}
              strokeDasharray="7 5"
              vectorEffect="non-scaling-stroke"
            />
            {live.length > 2 && (
              <line
                x1={live[live.length - 1].u} y1={live[live.length - 1].v}
                x2={live[0].u} y2={live[0].v}
                stroke={CONTAINER_COLOR}
                strokeWidth={1.5}
                strokeDasharray="4 6"
                opacity={0.6}
                vectorEffect="non-scaling-stroke"
              />
            )}
            {draftPolygon.map((pt, i) => (
              <circle
                key={`draft-${i}`}
                cx={pt.u} cy={pt.v} r={handle}
                fill={CONTAINER_COLOR}
                stroke="#111"
                strokeWidth={1}
                vectorEffect="non-scaling-stroke"
              />
            ))}
            <text
              x={live[live.length - 1].u + 10 / geom.scale}
              y={live[live.length - 1].v - 10 / geom.scale}
              fill={CONTAINER_COLOR}
              fontSize={labelSize}
              fontFamily="monospace"
            >
              {`${draftPolygon.length}/4`}
            </text>
          </g>
        );
      })()}

      {instruments.map((inst, i) => {
        const d = inst.detection || inst;
        const b = d.bbox;
        if (!b) return null;
        const color = GRASP_COLORS[i % GRASP_COLORS.length];
        const conf = Number.isFinite(d.confidence) ? d.confidence.toFixed(2) : '?';
        // `label` is the exact word a voice command uses for THIS object — display_name plus a
        // discriminator letter when the scene holds more than one of them ("Schere A"). It is the
        // whole point of drawing a name here: with two Scheren on the tray, "Schere" on both
        // boxes tells the operator nothing about which one the robot will take.
        //
        // Derived once in the backend and shipped with the object, never re-derived here — two
        // implementations of the lettering is how the box comes to say "Schere B" while the
        // interpreter resolves "Schere A" and the arm picks the other one.
        const name = d.label || d.display_name || d.class_name || 'OBJECT';
        // `covered` means the camera could only see part of the instrument — the box is
        // real but a poor grasp target. Say so on the chip and dash the box, so it reads
        // as "detected, but not a good pick" without needing a legend.
        const covered = d.state === 'covered';
        const label = `${i + 1}. ${name} ${conf}` + (covered ? ' covered' : '');
        // Chip sized from the string because SVG has no text metrics before layout;
        // 0.62em per character is a safe overestimate for monospace.
        const chipH = labelSize * 1.35;
        const chipW = (label.length * labelSize * 0.62) + labelSize * 0.6;
        // Keep the chip inside the picture when the box sits against the top edge.
        const chipY = b.y - chipH - 2 / geom.scale < 0
          ? b.y + 2 / geom.scale
          : b.y - chipH - 2 / geom.scale;
        return (
          <g key={`inst-${d.id || i}`}>
            <rect
              x={b.x}
              y={b.y}
              width={b.width}
              height={b.height}
              fill={inst.error ? 'rgba(255,82,82,0.10)' : 'rgba(255,255,255,0.06)'}
              stroke={color}
              strokeWidth={1.5}
              strokeDasharray={covered ? '5 4' : undefined}
              vectorEffect="non-scaling-stroke"
            />
            <rect
              x={b.x}
              y={chipY}
              width={chipW}
              height={chipH}
              fill={color}
              rx={2 / geom.scale}
            />
            <text
              x={b.x + labelSize * 0.3}
              y={chipY + chipH * 0.75}
              fill="#111"
              fontSize={labelSize}
              fontFamily="monospace"
              fontWeight="bold"
            >
              {label}
            </text>
            {inst.error && (
              <text
                x={b.x + labelSize * 0.3}
                y={b.y + b.height + labelSize * 1.2}
                fill="#ff5252"
                fontSize={labelSize * 0.9}
                fontFamily="monospace"
              >
                no grasp
              </text>
            )}
          </g>
        );
      })}

      {grasps.map((g, i) => {
        // Colour by parent instrument when there is one, so a grasp and its object match.
        const colorIndex = Number.isInteger(g.instrumentIndex) ? g.instrumentIndex : i;
        const color = GRASP_COLORS[colorIndex % GRASP_COLORS.length];
        const selected = i === selectedIndex;
        const pts = g.corners.map((c) => `${c.u},${c.v}`).join(' ');
        // corners[0]->[1] and [2]->[3] are the finger faces; drawing them heavier makes
        // the opening direction readable at a glance.
        const [c0, c1, c2, c3] = g.corners;
        return (
          <g
            key={i}
            style={{ pointerEvents: 'visiblePainted', cursor: 'pointer' }}
            onClick={(e) => {
              e.stopPropagation();
              onSelectGrasp?.(i);
            }}
          >
            <polygon
              points={pts}
              fill={selected ? 'rgba(255,255,255,0.18)' : 'transparent'}
              stroke={color}
              strokeWidth={selected ? 3 : 2}
              vectorEffect="non-scaling-stroke"
            />
            <line
              x1={c1.u} y1={c1.v} x2={c2.u} y2={c2.v}
              stroke={color} strokeWidth={5} vectorEffect="non-scaling-stroke"
            />
            <line
              x1={c3.u} y1={c3.v} x2={c0.u} y2={c0.v}
              stroke={color} strokeWidth={5} vectorEffect="non-scaling-stroke"
            />
            <line
              x1={g.u - 8 / geom.scale} y1={g.v} x2={g.u + 8 / geom.scale} y2={g.v}
              stroke={color} strokeWidth={2} vectorEffect="non-scaling-stroke"
            />
            <line
              x1={g.u} y1={g.v - 8 / geom.scale} x2={g.u} y2={g.v + 8 / geom.scale}
              stroke={color} strokeWidth={2} vectorEffect="non-scaling-stroke"
            />
            <text
              x={g.u + 10 / geom.scale}
              y={g.v - 10 / geom.scale}
              fill={color}
              fontSize={labelSize}
              fontFamily="monospace"
            >
              {Number.isInteger(g.instrumentIndex)
                ? `${g.instrumentIndex + 1}.${(g.graspIndex ?? 0) + 1} q=${g.quality.toFixed(2)}`
                : `#${i + 1} q=${g.quality.toFixed(2)}`}
            </text>
          </g>
        );
      })}

      {/* Saved first, so a fresh aim dragged over it stays on top. */}
      {savedAim && <AimMarks aim={savedAim} color={SAVED_AIM_COLOR} scale={geom.scale} />}
      {aim && <AimMarks aim={aim} color={AIM_COLOR} scale={geom.scale} />}
    </svg>
  );
}
