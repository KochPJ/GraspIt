import React, { useMemo, useRef } from 'react';
import { Box, Tooltip, Typography } from '@mui/material';
import { stageColor } from './stageColors';
import { toSeconds } from './segments';

const BAR_HEIGHT = 30;
const GRIPPER_HEIGHT = 22;

// A step outline: the gripper holds its state between messages, so a sloped line between two
// samples would invent a slow close that never happened.
function gripperPath(gripper, span) {
  const times = gripper?.times_s;
  if (!gripper?.available || !times?.length) return '';
  const x = (t) => ((t / span) * 1000).toFixed(1);
  const y = (v) => (100 - v * 92).toFixed(1);
  let d = `M${x(times[0])} 100 L${x(times[0])} ${y(gripper.closed_01[0])}`;
  for (let i = 1; i < times.length; i += 1) {
    d += ` H${x(times[i])} V${y(gripper.closed_01[i])}`;
  }
  return `${d} H${x(times[times.length - 1])} V100 Z`;
}

/**
 * The bag's time axis: the stage segments as coloured blocks, the gripper's closed state under
 * them, the stage clicks recorded with the bag as ticks, and the playhead. Click or drag anywhere
 * on it to seek.
 *
 * Segments come from the editor's *draft*, not from the saved annotation, so a boundary moves on
 * the bar as it is typed.
 */
export default function BagTimeline({
  durationS,
  cursorS,
  segments,
  markers,
  gripper,
  vocabulary,
  onSeek,
}) {
  const trackRef = useRef(null);
  const dragging = useRef(false);
  const span = durationS > 0 ? durationS : 1;
  const pct = (t) => Math.min(100, Math.max(0, (t / span) * 100));

  const blocks = useMemo(
    () => (segments || [])
      .map((s) => ({ ...s, start: toSeconds(s.t_start_s), end: toSeconds(s.t_end_s) }))
      .filter((s) => Number.isFinite(s.start) && Number.isFinite(s.end) && s.end > s.start),
    [segments],
  );
  const gripperD = useMemo(() => gripperPath(gripper, span), [gripper, span]);

  const seekFromEvent = (event) => {
    const rect = trackRef.current?.getBoundingClientRect();
    if (!rect || rect.width <= 0) return;
    const fraction = Math.min(1, Math.max(0, (event.clientX - rect.left) / rect.width));
    onSeek(fraction * span);
  };

  const handlePointerDown = (event) => {
    if (event.button !== 0) return;
    dragging.current = true;
    event.currentTarget.setPointerCapture(event.pointerId);
    seekFromEvent(event);
  };
  const handlePointerMove = (event) => {
    if (dragging.current) seekFromEvent(event);
  };
  const handlePointerUp = (event) => {
    dragging.current = false;
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
  };

  const ticks = [0, 0.25, 0.5, 0.75, 1];

  return (
    <Box>
      <Box
        ref={trackRef}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={handlePointerUp}
        onPointerCancel={handlePointerUp}
        sx={{
          position: 'relative',
          userSelect: 'none',
          touchAction: 'none',
          cursor: 'ew-resize',
          border: '1px solid',
          borderColor: 'divider',
          borderRadius: 1,
          overflow: 'hidden',
          bgcolor: 'grey.50',
        }}
      >
        <Box sx={{ position: 'relative', height: BAR_HEIGHT }}>
          {blocks.length === 0 && (
            <Typography
              variant="caption"
              color="text.disabled"
              sx={{ position: 'absolute', left: 8, top: '50%', transform: 'translateY(-50%)' }}
            >
              No stages yet
            </Typography>
          )}
          {blocks.map((block) => (
            <Tooltip
              key={block._key}
              title={`${block.stage || 'no stage'}: ${block.start.toFixed(2)}–${block.end.toFixed(2)} s`}
            >
              <Box
                sx={{
                  position: 'absolute',
                  top: 0,
                  bottom: 0,
                  left: `${pct(block.start)}%`,
                  width: `${Math.max(0, pct(block.end) - pct(block.start))}%`,
                  bgcolor: stageColor(block.stage, vocabulary),
                  opacity: 0.9,
                  borderRight: '1px solid #fff',
                  display: 'flex',
                  alignItems: 'center',
                  px: 0.5,
                  overflow: 'hidden',
                }}
              >
                <Typography variant="caption" noWrap sx={{ color: '#fff', fontWeight: 600 }}>
                  {block.stage}
                </Typography>
              </Box>
            </Tooltip>
          ))}
        </Box>

        {gripper?.available && (
          <Box sx={{ position: 'relative', height: GRIPPER_HEIGHT, borderTop: '1px solid', borderColor: 'divider' }}>
            <svg
              viewBox="0 0 1000 100"
              preserveAspectRatio="none"
              width="100%"
              height={GRIPPER_HEIGHT}
              style={{ display: 'block' }}
            >
              <path
                d={gripperD}
                fill="rgba(241, 90, 89, 0.28)"
                stroke="#F15A59"
                strokeWidth={1}
                vectorEffect="non-scaling-stroke"
              />
            </svg>
            <Typography
              variant="caption"
              color="text.secondary"
              sx={{ position: 'absolute', left: 6, top: 0, lineHeight: `${GRIPPER_HEIGHT}px`, pointerEvents: 'none' }}
            >
              gripper closed
            </Typography>
          </Box>
        )}

        {(markers || []).map((marker, i) => (
          <Tooltip key={`${marker.t_s}-${i}`} title={`Recorded stage click: ${marker.stage} @ ${marker.t_s.toFixed(2)} s`}>
            <Box
              sx={{
                position: 'absolute',
                top: 0,
                height: BAR_HEIGHT,
                left: `${pct(marker.t_s)}%`,
                width: 3,
                transform: 'translateX(-1px)',
                bgcolor: 'text.primary',
                opacity: 0.45,
              }}
            />
          </Tooltip>
        ))}

        <Box
          sx={{
            position: 'absolute',
            top: 0,
            bottom: 0,
            left: `${pct(cursorS)}%`,
            width: 2,
            transform: 'translateX(-1px)',
            bgcolor: 'error.main',
            pointerEvents: 'none',
          }}
        />
      </Box>

      <Box sx={{ position: 'relative', height: 18 }}>
        {ticks.map((fraction) => (
          <Typography
            key={fraction}
            variant="caption"
            color="text.secondary"
            sx={{
              position: 'absolute',
              left: `${fraction * 100}%`,
              transform: fraction === 0 ? 'none' : fraction === 1 ? 'translateX(-100%)' : 'translateX(-50%)',
              fontVariantNumeric: 'tabular-nums',
            }}
          >
            {(fraction * span).toFixed(1)} s
          </Typography>
        ))}
      </Box>
    </Box>
  );
}
