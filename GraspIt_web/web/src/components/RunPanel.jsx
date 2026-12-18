import React, { useEffect, useState } from 'react';
import {
  Box,
  Button,
  Card,
  CardContent,
  Chip,
  LinearProgress,
  Typography,
} from '@mui/material';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import StopIcon from '@mui/icons-material/Stop';

export const RUN_STATE = {
  idle: { label: 'bereit', color: 'default' },
  running: { label: 'läuft', color: 'info' },
  finished: { label: 'fertig', color: 'success' },
  failed: { label: 'fehlgeschlagen', color: 'error' },
  stopped: { label: 'gestoppt', color: 'warning' },
};

export function formatDuration(seconds) {
  const s = Math.max(0, Math.round(seconds));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const pad = (n) => String(n).padStart(2, '0');
  return h ? `${h}:${pad(m)}:${pad(s % 60)}` : `${m}:${pad(s % 60)}`;
}

export default function RunPanel({ status, busy, canStart, onStart, onStop }) {
  const running = status?.state === 'running';
  const [now, setNow] = useState(Date.now() / 1000);
  useEffect(() => {
    if (!running) return undefined;
    const id = setInterval(() => setNow(Date.now() / 1000), 1000);
    return () => clearInterval(id);
  }, [running]);

  const counts = status?.counts || {};
  const total = status?.total || 0;
  const finished = (counts.done || 0) + (counts.skipped || 0) + (counts.error || 0);
  const state = RUN_STATE[status?.state] || RUN_STATE.idle;
  const end = running ? now : status?.finished_at;

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>Sampling</Typography>
          <Chip size="small" color={state.color} label={state.label} />
        </Box>
        <Box sx={{ display: 'flex', gap: 1 }}>
          <Button
            fullWidth
            variant="contained"
            startIcon={<PlayArrowIcon />}
            disabled={running || busy || !canStart}
            onClick={onStart}
          >
            Start
          </Button>
          <Button
            fullWidth
            variant="outlined"
            color="error"
            startIcon={<StopIcon />}
            disabled={!running || busy}
            onClick={onStop}
          >
            Stopp
          </Button>
        </Box>
        {status?.state && status.state !== 'idle' && (
          <>
            <Box>
              <Box sx={{ display: 'flex', justifyContent: 'space-between', mb: 0.5 }}>
                <Typography variant="caption">{finished} / {total} Szenen</Typography>
                {status.started_at && (
                  <Typography variant="caption" sx={{ fontVariantNumeric: 'tabular-nums' }}>
                    {formatDuration(end - status.started_at)}
                  </Typography>
                )}
              </Box>
              <LinearProgress
                variant={running && !finished && !counts.running ? 'indeterminate' : 'determinate'}
                value={total ? (finished / total) * 100 : 0}
                sx={{ height: 8, borderRadius: 4 }}
              />
            </Box>
            <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 0.5 }}>
              {counts.running > 0 && <Chip size="small" color="info" label={`${counts.running} läuft`} />}
              {counts.done > 0 && <Chip size="small" color="success" label={`${counts.done} fertig`} />}
              {counts.skipped > 0 && <Chip size="small" color="warning" label={`${counts.skipped} übersprungen`} />}
              {counts.error > 0 && <Chip size="small" color="error" label={`${counts.error} Fehler`} />}
              {counts.pending > 0 && <Chip size="small" label={`${counts.pending} wartet`} />}
              {counts.cancelled > 0 && <Chip size="small" label={`${counts.cancelled} abgebrochen`} />}
            </Box>
            {status.progress && (
              <Typography variant="caption" color="text.secondary" sx={{ fontFamily: 'monospace', wordBreak: 'break-all' }}>
                {status.progress}
              </Typography>
            )}
          </>
        )}
      </CardContent>
    </Card>
  );
}
