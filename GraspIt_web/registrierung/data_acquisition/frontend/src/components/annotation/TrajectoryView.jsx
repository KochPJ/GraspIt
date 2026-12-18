import React, { useMemo } from 'react';
import {
  Box,
  LinearProgress,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import {
  CubeFrame,
  cubeScene,
  fitCube,
  gripperColor,
  polylinePoints,
  useOrbit,
} from '../scene3d';
import { gripperAt, trajectoryWindow } from './motion';

const OBSERVATION_COLOR = '#3B82F6';
const ACTION_COLOR = '#F59E0B';

function GripperGauge({ value, reason }) {
  return (
    <Box>
      <Box sx={{ display: 'flex', justifyContent: 'space-between' }}>
        <Typography variant="caption" color="text.secondary">Gripper</Typography>
        <Typography variant="caption" sx={{ fontWeight: 600, fontVariantNumeric: 'tabular-nums' }}>
          {reason ? 'not recorded' : value === null ? '–' : `${Math.round(value * 100)}% closed`}
        </Typography>
      </Box>
      <Tooltip title={reason || 'Robotiq gPO: 0% = fully open, 100% = fully closed'}>
        <LinearProgress
          variant="determinate"
          value={(value ?? 0) * 100}
          sx={{
            height: 8,
            borderRadius: 4,
            bgcolor: 'grey.200',
            '& .MuiLinearProgress-bar': { bgcolor: gripperColor(value), borderRadius: 4 },
          }}
        />
      </Tooltip>
      <Box sx={{ display: 'flex', justifyContent: 'space-between' }}>
        <Typography variant="caption" color="text.disabled">open</Typography>
        <Typography variant="caption" color="text.disabled">closed</Typography>
      </Box>
    </Box>
  );
}

/**
 * The TCP around the playhead, as the policy sees it: the last observations (blue) and the
 * pred_horizon future action targets (orange), each point coloured by how closed the gripper is.
 * Relative shows it in the playhead's own TCP frame, like the training data; absolute shows it in
 * the robot base frame together with the whole path of the bag. Drag to turn, double-click to reset.
 */
export default function TrajectoryView({ motion, motionError, cursorS, mode, onModeChange }) {
  const { view, handlers } = useOrbit();

  const trajectory = useMemo(() => trajectoryWindow(motion, cursorS, mode), [motion, cursorS, mode]);
  const gripper = motion ? gripperAt(motion.gripper, cursorS, motion.config?.gripper_sync_s ?? 0.12) : null;
  const gripperReason = motion && !motion.gripper?.available ? motion.gripper?.reason : '';

  const scene = useMemo(() => {
    if (!trajectory?.reference) return null;
    const windowPoints = [
      trajectory.reference,
      ...trajectory.observations.map((s) => s.xyz),
      ...trajectory.actions.map((s) => s.xyz),
    ];
    const fitPoints = mode === 'relative' || !trajectory.context.length
      ? windowPoints
      : [...trajectory.context, ...windowPoints];
    const { center, half } = fitCube(fitPoints);
    const cube = cubeScene(center, half, view);
    const { toScreen } = cube;
    return {
      cube,
      points: [...trajectory.observations, ...trajectory.actions]
        .map((s) => ({ ...s, screen: toScreen(s.xyz) }))
        .sort((a, b) => b.screen.depth - a.screen.depth),
      reference: toScreen(trajectory.reference),
      observationLine: trajectory.observations.map((s) => toScreen(s.xyz)),
      actionLine: [toScreen(trajectory.reference), ...trajectory.actions.map((s) => toScreen(s.xyz))],
      context: mode === 'relative' ? [] : trajectory.context.map(toScreen),
    };
  }, [trajectory, mode, view]);

  let message = '';
  if (motionError) message = motionError;
  else if (!motion) message = 'Loading the TCP track…';
  else if (!motion.tcp?.available) message = motion.tcp?.reason || 'No TCP track in this bag';
  else if (!trajectory?.reference) message = 'No TCP pose at this moment';

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', gap: 1, height: '100%', minHeight: 0 }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
        <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>Trajectory</Typography>
        <ToggleButtonGroup
          size="small"
          exclusive
          value={mode}
          onChange={(_e, value) => value && onModeChange(value)}
        >
          {/* Tooltips go inside the buttons: ToggleButtonGroup hands its selection props to its direct
              children, and a Tooltip in between would swallow them. */}
          <ToggleButton value="relative">
            <Tooltip title="Offsets from the current TCP, in the current TCP frame — what the policy trains on">
              <span>Relative</span>
            </Tooltip>
          </ToggleButton>
          <ToggleButton value="absolute">
            <Tooltip title="Robot base frame, with the whole path of the bag">
              <span>Absolute</span>
            </Tooltip>
          </ToggleButton>
        </ToggleButtonGroup>
      </Box>

      <Box
        {...handlers}
        sx={{
          flex: 1,
          minHeight: 220,
          position: 'relative',
          bgcolor: 'grey.50',
          border: '1px solid',
          borderColor: 'divider',
          borderRadius: 1,
          cursor: scene ? 'grab' : 'default',
          touchAction: 'none',
          userSelect: 'none',
        }}
      >
        {scene ? (
          <svg viewBox="-100 -100 200 200" width="100%" height="100%" style={{ position: 'absolute', inset: 0 }}>
            <CubeFrame scene={scene.cube} />
            {scene.context.length > 1 && (
              <polyline points={polylinePoints(scene.context)} fill="none" stroke="#ADB5BD" strokeWidth={0.6} />
            )}
            {scene.observationLine.length > 1 && (
              <polyline points={polylinePoints(scene.observationLine)} fill="none" stroke={OBSERVATION_COLOR} strokeWidth={1.4} />
            )}
            {scene.actionLine.length > 1 && (
              <polyline points={polylinePoints(scene.actionLine)} fill="none" stroke={ACTION_COLOR} strokeWidth={1.4} />
            )}
            {scene.points.map((point) => (
              <circle
                key={`${point.kind}-${point.index}`}
                cx={point.screen.x}
                cy={point.screen.y}
                r={point.kind === 'observation' ? 2.6 : 2.1}
                fill={gripperColor(point.gripper)}
                stroke={point.kind === 'observation' ? OBSERVATION_COLOR : ACTION_COLOR}
                strokeWidth={0.7}
              >
                <title>
                  {`${point.kind === 'observation' ? 'observation' : 'action'} ${point.index}`
                    + ` · ${point.dtMs >= 0 ? '+' : ''}${point.dtMs} ms`
                    + ` · gripper ${point.gripper === null ? 'unknown' : `${Math.round(point.gripper * 100)}% closed`}`
                    + ` · (${point.xyz.map((v) => v.toFixed(1)).join(', ')}) mm`}
                </title>
              </circle>
            ))}
            <polygon
              points={`${scene.reference.x},${scene.reference.y - 3.5} ${scene.reference.x + 3.5},${scene.reference.y} ${scene.reference.x},${scene.reference.y + 3.5} ${scene.reference.x - 3.5},${scene.reference.y}`}
              fill="#212529"
            >
              <title>current TCP</title>
            </polygon>
            <text x={-96} y={95} fontSize={5.5} fill="#6C757D">
              {`cube edge ${scene.cube.edgeMm.toFixed(0)} mm · ${mode === 'relative' ? 'TCP frame' : 'base frame'}`}
            </text>
          </svg>
        ) : (
          <Typography
            variant="caption"
            color="text.secondary"
            sx={{ position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center', px: 2, textAlign: 'center' }}
          >
            {message}
          </Typography>
        )}
      </Box>

      <Box sx={{ display: 'flex', flexWrap: 'wrap', columnGap: 1.5, rowGap: 0.25, alignItems: 'center' }}>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
          <Box sx={{ width: 12, height: 2, bgcolor: OBSERVATION_COLOR }} />
          <Typography variant="caption" color="text.secondary">observations</Typography>
        </Box>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
          <Box sx={{ width: 12, height: 2, bgcolor: ACTION_COLOR }} />
          <Typography variant="caption" color="text.secondary">
            {trajectory?.reference
              ? `future actions ${trajectory.actions.length}/${trajectory.predHorizon} · ${trajectory.actionDtMs} ms steps`
              : 'future actions'}
          </Typography>
        </Box>
      </Box>

      <GripperGauge value={gripper} reason={gripperReason} />
    </Box>
  );
}
