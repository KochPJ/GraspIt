import React, { useEffect, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  Checkbox,
  Chip,
  FormControlLabel,
  LinearProgress,
  Tooltip,
  Typography,
} from '@mui/material';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import StopIcon from '@mui/icons-material/Stop';
import { RUN_STATE, formatDuration } from '../RunPanel';

// Where a run is, from what graspsim printed so far.
function phase(status) {
  if (status.state !== 'running') return null;
  if (!status.app_ready) return 'Isaac Sim startet …';
  if (status.scenes_total == null) return 'Szenen werden geladen …';
  if (status.scene_current) return `Simuliert ${status.scene_current}`;
  return 'Schließt ab …';
}

// What Start does with the scenes done already, by the checkboxes below it
function startTitle(rerun, retest) {
  if (rerun) return 'Auch fertige Szenen: neu geplant und getestet, ihre Trajektorien und Ergebnisse werden ersetzt';
  if (retest) return 'Auch fertige Szenen: mit ihren geplanten Trajektorien neu getestet, ihre Ergebnisse werden ersetzt';
  return '';
}

/**
 * Start, stop and what graspsim printed - with `retest` the scenes done already too, tested anew
 * with their trajectories, with `rerun` planned anew as well: their checkboxes below the buttons
 * when `onRetest` / `onRerun` are given.
 */
export default function GraspsimRunPanel({
  status, reachable, busy, canStart, rerun, onRerun, retest, onRetest, onStart, onStop,
}) {
  const running = status?.state === 'running';
  const [now, setNow] = useState(Date.now() / 1000);
  useEffect(() => {
    if (!running) return undefined;
    const id = setInterval(() => setNow(Date.now() / 1000), 1000);
    return () => clearInterval(id);
  }, [running]);

  const state = RUN_STATE[status?.state] || RUN_STATE.idle;
  const end = running ? now : status?.finished_at;
  const total = status?.scenes_total;
  const done = status?.scenes_done || 0;
  const current = status ? phase(status) : null;

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>Simulation</Typography>
          <Chip size="small" color={state.color} label={state.label} />
        </Box>
        <Box sx={{ display: 'flex', gap: 1 }}>
          <Tooltip title={startTitle(rerun, retest)}>
            <span style={{ flex: 1, display: 'flex' }}>
              <Button
                fullWidth
                variant="contained"
                startIcon={<PlayArrowIcon />}
                disabled={running || busy || !canStart}
                onClick={onStart}
              >
                Start
              </Button>
            </span>
          </Tooltip>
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
        {(onRetest || onRerun) && (
          <Box sx={{ alignSelf: 'flex-end', display: 'flex', flexDirection: 'column', mt: -1 }}>
            {onRetest && (
              <Tooltip
                title={rerun
                  ? 'Mit „Fertige Szenen neu planen“ werden sie ohnehin neu getestet.'
                  : 'Szenen, die mit diesen Optionen schon fertig sind, nicht überspringen, sondern mit ihren geplanten Trajektorien neu testen: nur ihre Ergebnisse werden ersetzt – etwa nachdem GraspSim den Schlupf anders misst. Szenen ohne Trajektorien werden wie sonst geplant. Welche Szenen: Szenen-Indizes in den Optionen.'}
              >
                <FormControlLabel
                  sx={{ mr: 0, my: -0.5 }}
                  control={(
                    <Checkbox
                      size="small"
                      checked={!!(retest || rerun)}
                      onChange={(e) => onRetest(e.target.checked)}
                      disabled={running || !!rerun}
                    />
                  )}
                  label={<Typography variant="body2">Fertige Szenen neu testen</Typography>}
                />
              </Tooltip>
            )}
            {onRerun && (
              <Tooltip title="Szenen, die mit diesen Optionen schon fertig sind, nicht überspringen, und keine geplanten Trajektorien übernehmen: jede Szene wird neu geplant und getestet, ihre Trajektorien und Ergebnisse ersetzt – etwa nach neu gesampelten Griffen, die GraspSim unter demselben Dateinamen nicht bemerkt. Welche Szenen: Szenen-Indizes in den Optionen.">
                <FormControlLabel
                  sx={{ mr: 0, my: -0.5 }}
                  control={(
                    <Checkbox
                      size="small"
                      checked={!!rerun}
                      onChange={(e) => onRerun(e.target.checked)}
                      disabled={running}
                    />
                  )}
                  label={<Typography variant="body2">Fertige Szenen neu planen</Typography>}
                />
              </Tooltip>
            )}
          </Box>
        )}
        {!reachable && (
          <Alert severity="warning">
            graspsim-Dienst nicht erreichbar. Läuft der Container? <code>docker compose ps graspsim</code>
          </Alert>
        )}
        {status?.state && status.state !== 'idle' && (
          <>
            <Box>
              <Box sx={{ display: 'flex', justifyContent: 'space-between', mb: 0.5 }}>
                <Typography variant="caption">
                  {total != null ? `${done} / ${total} Szenen` : 'Szenen: –'}
                </Typography>
                {status.started_at && (
                  <Typography variant="caption" sx={{ fontVariantNumeric: 'tabular-nums' }}>
                    {formatDuration(end - status.started_at)}
                  </Typography>
                )}
              </Box>
              <LinearProgress
                variant={running && !total ? 'indeterminate' : 'determinate'}
                value={total ? (done / total) * 100 : 0}
                sx={{ height: 8, borderRadius: 4 }}
              />
            </Box>
            <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 0.5, alignItems: 'center' }}>
              {current && <Typography variant="caption" color="text.secondary" sx={{ flex: 1 }}>{current}</Typography>}
              {status.robot && <Chip size="small" variant="outlined" label={`Roboter: ${status.robot}`} />}
              {status.return_code != null && status.return_code !== 0 && (
                <Chip size="small" color="error" variant="outlined" label={`Exit-Code ${status.return_code}`} />
              )}
            </Box>
            {status.state === 'failed' && status.error && (
              <Alert severity="error" sx={{ wordBreak: 'break-word' }}>{status.error}</Alert>
            )}
          </>
        )}
      </CardContent>
    </Card>
  );
}
