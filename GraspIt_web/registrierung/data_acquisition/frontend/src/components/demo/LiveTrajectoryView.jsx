import React, { useMemo, useRef } from 'react';
import { Box, Typography } from '@mui/material';
import {
  CubeFrame,
  cubeScene,
  fitCube,
  gripperColor,
  polylinePoints,
  useOrbit,
} from '../scene3d';

const ROBOT_COLOR = '#495057';
const TRAIL_BUCKETS = 4;
// Same colours as the axis triad drawn in the cube (scene3d's CubeFrame), so a number below the
// graph reads as "that axis" at a glance.
const AXIS_COLORS = { x: '#E03131', y: '#2F9E44', z: '#1C7ED6' };

function XyzReadout({ label, point }) {
  if (!point) return null;
  return (
    <Box sx={{ display: 'flex', alignItems: 'baseline', gap: 0.75 }}>
      <Typography variant="caption" color="text.secondary">{label}</Typography>
      {['x', 'y', 'z'].map((axis, i) => (
        <Typography
          key={axis}
          variant="caption"
          sx={{ fontWeight: 700, color: AXIS_COLORS[axis], fontVariantNumeric: 'tabular-nums' }}
        >
          {axis} {point[i].toFixed(0)}
        </Typography>
      ))}
      <Typography variant="caption" color="text.secondary">mm</Typography>
    </Box>
  );
}

// Consecutive samples with the same (rounded) gripper state become one polyline, so a path of a
// thousand points is a handful of SVG elements, and a grasp shows as a change of colour along it.
function trailRuns(points, grippers) {
  const runs = [];
  let current = null;
  points.forEach((point, i) => {
    const g = grippers[i];
    const bucket = g === null || g === undefined ? -1 : Math.round(g * TRAIL_BUCKETS);
    if (!current || current.bucket !== bucket) {
      const previous = current ? current.points[current.points.length - 1] : null;
      current = { bucket, gripper: g ?? null, points: previous ? [previous] : [] };
      runs.push(current);
    }
    current.points.push(point);
  });
  return runs.filter((run) => run.points.length > 1);
}

function describeWindow(tcp) {
  if (!tcp) return '';
  if (tcp.trail_mode === 'recording') {
    const s = Math.max(0, Math.round(tcp.trail_seconds));
    return `path since recording started · ${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
  }
  return `path of the last ${Math.round(tcp.trail_seconds)} s`;
}

/**
 * The live view of what is being recorded: a stick figure of the arm, the TCP path (the whole
 * demonstration while recording), coloured by how closed the gripper was, and the TCP now.
 * Base frame, millimetres. Drag to turn, double-click to reset.
 */
export default function LiveTrajectoryView({ live, error }) {
  const { view, handlers } = useOrbit();
  const tcp = live?.tcp;
  const skeleton = live?.skeleton;

  // Fit the cube once, from the robot's first reported pose, and never again from live data.
  // Refitting on every poll - as the trail grows or the TCP moves - re-centers the whole scene,
  // which makes the base (a fixed point, always (0, 0, 0) in this frame) visibly drift on screen.
  // The arm's own reach already makes a generous box, so later trail points simply stay within it.
  // Falls back to the first TCP sample if the skeleton is never available (no robot_state_publisher).
  const fitRef = useRef(null);
  if (!fitRef.current) {
    const toMm = (p) => p.map((v) => v * 1000);
    if (skeleton?.available) fitRef.current = fitCube(skeleton.points_m.map(toMm), 150);
    else if (tcp?.available) fitRef.current = fitCube([toMm(tcp.position_m)], 150);
  }

  const scene = useMemo(() => {
    if (!fitRef.current) return null;
    const toMm = (p) => p.map((v) => v * 1000);
    const trail = (tcp?.trail_m ?? []).map(toMm);
    const robot = skeleton?.available ? skeleton.points_m.map(toMm) : [];
    const current = tcp?.available ? toMm(tcp.position_m) : null;
    const { center, half } = fitRef.current;
    const cube = cubeScene(center, half, view);
    const { toScreen } = cube;
    return {
      cube,
      robot: robot.map(toScreen),
      runs: trailRuns(trail.map(toScreen), tcp?.trail_gripper ?? []),
      current: current ? toScreen(current) : null,
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [tcp, skeleton, view, fitRef.current]);

  const gripper = live?.gripper?.available ? live.gripper.closed_01 : null;
  let message = '';
  if (error) message = error;
  else if (!live) message = 'Connecting…';
  else if (!scene) message = tcp?.reason || skeleton?.reason || 'No robot pose yet';

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', height: '100%', minHeight: 0, gap: 1 }}>
      <Box
        {...handlers}
        sx={{
          flex: 1,
          minHeight: 260,
          position: 'relative',
          cursor: scene ? 'grab' : 'default',
          touchAction: 'none',
          userSelect: 'none',
        }}
      >
        {scene ? (
          <svg viewBox="-100 -100 200 200" width="100%" height="100%" style={{ position: 'absolute', inset: 0 }}>
            <CubeFrame scene={scene.cube} />
            {scene.runs.map((run, i) => (
              <polyline
                // eslint-disable-next-line react/no-array-index-key
                key={i}
                points={polylinePoints(run.points)}
                fill="none"
                stroke={gripperColor(run.gripper)}
                strokeWidth={1.3}
                strokeLinejoin="round"
                strokeLinecap="round"
              />
            ))}
            {scene.robot.length > 1 && (
              <>
                <polyline
                  points={polylinePoints(scene.robot)}
                  fill="none"
                  stroke={ROBOT_COLOR}
                  strokeWidth={3.2}
                  strokeLinejoin="round"
                  strokeLinecap="round"
                  opacity={0.85}
                />
                {scene.robot.map((joint, i) => (
                  // eslint-disable-next-line react/no-array-index-key
                  <circle key={i} cx={joint.x} cy={joint.y} r={i === 0 ? 3 : 1.8} fill="#fff" stroke={ROBOT_COLOR} strokeWidth={0.9} />
                ))}
              </>
            )}
            {scene.current && (
              <circle cx={scene.current.x} cy={scene.current.y} r={3.6} fill={gripperColor(gripper)} stroke="#212529" strokeWidth={0.9}>
                <title>TCP now</title>
              </circle>
            )}
            <text x={-96} y={95} fontSize={5} fill="#6C757D">
              {`cube edge ${scene.cube.edgeMm.toFixed(0)} mm · robot base frame`}
            </text>
          </svg>
        ) : (
          <Typography
            variant="body2"
            color="text.secondary"
            sx={{ position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center', px: 3, textAlign: 'center' }}
          >
            {message}
          </Typography>
        )}
      </Box>

      <Box sx={{ display: 'flex', alignItems: 'center', flexWrap: 'wrap', columnGap: 2, rowGap: 0.5 }}>
        <Typography variant="caption" color="text.secondary" sx={{ flex: 1, minWidth: 160 }}>
          {describeWindow(tcp)}
        </Typography>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75 }}>
          <Typography variant="caption" color="text.secondary">gripper open</Typography>
          <Box
            sx={{
              width: 64,
              height: 6,
              borderRadius: 3,
              background: `linear-gradient(90deg, ${gripperColor(0)}, ${gripperColor(1)})`,
            }}
          />
          <Typography variant="caption" color="text.secondary">closed</Typography>
        </Box>
      </Box>

      <XyzReadout label="TCP" point={tcp?.available ? tcp.position_m.map((v) => v * 1000) : null} />
    </Box>
  );
}
