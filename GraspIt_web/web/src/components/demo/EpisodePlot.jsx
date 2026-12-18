import React, { useEffect, useRef, useState } from 'react';
import { Box, Typography } from '@mui/material';
import { formatNumber, GRIPPER_CLOSED_COLOR, stepAt } from '../../lib/episodes';

const MARGIN = {
  left: 44, right: 8, top: 6, bottom: 18,
};
const GRID = '#E9ECEF';
const AXIS_TEXT = '#868E96';
const CURSOR = '#212529';

// About `count` round steps between lo and hi: { values, digits } - as many decimals as the step needs.
function ticks(lo, hi, count) {
  const span = hi - lo;
  if (!(span > 0)) return { values: [lo], digits: 0 };
  const raw = span / count;
  const magnitude = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * magnitude).find((s) => s >= raw) || raw;
  const values = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) values.push(Math.abs(v) < 1e-12 ? 0 : v);
  let digits = 0;
  while (digits < 3 && Math.abs(step * 10 ** digits - Math.round(step * 10 ** digits)) > 1e-6) digits += 1;
  return { values, digits };
}

function range(series) {
  let lo = Infinity;
  let hi = -Infinity;
  series.forEach((s) => s.values.forEach((v) => {
    if (Number.isFinite(v)) {
      lo = Math.min(lo, v);
      hi = Math.max(hi, v);
    }
  }));
  if (!Number.isFinite(lo)) return [0, 1];
  const pad = Math.max((hi - lo) * 0.08, Math.abs(hi) * 1e-3, 1e-3);
  return [lo - pad, hi + pad];
}

/**
 * One plot of an episode over time (lib/episodes.js episodePlots): its series, the bands where the
 * gripper was commanded closed, and the current step as a line - a click or drag seeks there.
 * The legend gives each series' value at the step.
 */
export default function EpisodePlot({
  plot, times, bands, step, onSeek,
}) {
  const boxRef = useRef(null);
  const canvasRef = useRef(null);
  const [size, setSize] = useState({ width: 0, height: 0 });

  useEffect(() => {
    const observer = new ResizeObserver(([entry]) => {
      const { width, height } = entry.contentRect;
      setSize({ width: Math.floor(width), height: Math.floor(height) });
    });
    observer.observe(boxRef.current);
    return () => observer.disconnect();
  }, []);

  const t0 = times[0] ?? 0;
  const t1 = Math.max(times[times.length - 1] ?? 1, t0 + 1e-3);
  const [lo, hi] = range(plot.series);
  const x = (t) => MARGIN.left + ((t - t0) / (t1 - t0)) * (size.width - MARGIN.left - MARGIN.right);
  const y = (v) => MARGIN.top + (1 - (v - lo) / (hi - lo)) * (size.height - MARGIN.top - MARGIN.bottom);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !size.width || !size.height) return;
    const ratio = window.devicePixelRatio || 1;
    canvas.width = size.width * ratio;
    canvas.height = size.height * ratio;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, size.width, size.height);
    const bottom = size.height - MARGIN.bottom;
    const right = size.width - MARGIN.right;

    // The gripper commanded closed
    ctx.fillStyle = `${GRIPPER_CLOSED_COLOR}1A`;
    bands.forEach(([a, b]) => ctx.fillRect(x(a), MARGIN.top, Math.max(1, x(b) - x(a)), bottom - MARGIN.top));

    // Grid and axes' numbers
    ctx.font = '10px sans-serif';
    ctx.fillStyle = AXIS_TEXT;
    ctx.strokeStyle = GRID;
    ctx.lineWidth = 1;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    const yTicks = ticks(lo, hi, 4);
    yTicks.values.forEach((v) => {
      const py = Math.round(y(v)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(MARGIN.left, py);
      ctx.lineTo(right, py);
      ctx.stroke();
      ctx.fillText(formatNumber(v, yTicks.digits), MARGIN.left - 4, py);
    });
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    const xTicks = ticks(t0, t1, Math.max(2, Math.floor(size.width / 70)));
    xTicks.values.forEach((t) => {
      const px = Math.round(x(t)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(px, MARGIN.top);
      ctx.lineTo(px, bottom);
      ctx.stroke();
      ctx.fillText(`${formatNumber(t, xTicks.digits)} s`, px, bottom + 3);
    });

    // The series
    plot.series.forEach((s) => {
      const ts = s.times || times;
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.dashed ? 1.2 : 1.6;
      ctx.setLineDash(s.dashed ? [4, 3] : []);
      ctx.globalAlpha = s.dashed && s.legend === false ? 0.75 : 1;
      ctx.beginPath();
      let drawing = false;
      s.values.forEach((v, i) => {
        if (!Number.isFinite(v)) {
          drawing = false;
          return;
        }
        if (drawing) ctx.lineTo(x(ts[i]), y(v));
        else ctx.moveTo(x(ts[i]), y(v));
        drawing = true;
      });
      ctx.stroke();
    });
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;

    // The current step
    const cx = Math.round(x(times[step] ?? t0)) + 0.5;
    ctx.strokeStyle = CURSOR;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx, MARGIN.top);
    ctx.lineTo(cx, bottom);
    ctx.stroke();
    plot.series.forEach((s) => {
      if (s.dashed || !Number.isFinite(s.values[step])) return;
      ctx.fillStyle = s.color;
      ctx.beginPath();
      ctx.arc(x((s.times || times)[step]), y(s.values[step]), 2.5, 0, 2 * Math.PI);
      ctx.fill();
    });
  }); // eslint-disable-line react-hooks/exhaustive-deps

  const seek = (event) => {
    const rect = canvasRef.current.getBoundingClientRect();
    const fraction = (event.clientX - rect.left - MARGIN.left) / (rect.width - MARGIN.left - MARGIN.right);
    onSeek(stepAt(times, t0 + Math.min(1, Math.max(0, fraction)) * (t1 - t0)));
  };

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', minWidth: 0, height: '100%' }}>
      <Typography variant="caption" sx={{ fontWeight: 600, lineHeight: 1.3 }} noWrap title={plot.title}>
        {plot.title}
      </Typography>
      <Box sx={{
        display: 'flex', flexWrap: 'wrap', columnGap: 1, rowGap: 0, minHeight: 18,
      }}
      >
        {plot.series.filter((s) => s.legend !== false).map((s) => (
          <Typography
            key={s.label}
            variant="caption"
            sx={{
              color: s.color, fontVariantNumeric: 'tabular-nums', whiteSpace: 'nowrap', lineHeight: 1.4,
            }}
          >
            {`${s.label} ${formatNumber(s.values[step], plot.digits)} ${plot.unit}`}
          </Typography>
        ))}
      </Box>
      <Box ref={boxRef} sx={{ flex: 1, minHeight: 60, position: 'relative' }}>
        <canvas
          ref={canvasRef}
          style={{
            position: 'absolute', inset: 0, width: '100%', height: '100%', cursor: 'crosshair', touchAction: 'none',
          }}
          onPointerDown={(e) => {
            e.currentTarget.setPointerCapture(e.pointerId);
            seek(e);
          }}
          onPointerMove={(e) => {
            if (e.buttons % 2 === 1) seek(e);
          }}
        />
      </Box>
    </Box>
  );
}
