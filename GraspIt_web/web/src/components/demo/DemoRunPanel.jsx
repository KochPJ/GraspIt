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
  Table,
  TableBody,
  TableCell,
  TableRow,
  Tooltip,
  Typography,
} from '@mui/material';
import FiberManualRecordIcon from '@mui/icons-material/FiberManualRecord';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import StopIcon from '@mui/icons-material/Stop';
import { RUN_STATE, formatDuration } from '../RunPanel';
import { anchorLabel } from '../../lib/placement';
import { stageLabel } from '../../lib/testSets';

// Where the setup or the recording is, from what demo_setup.py reported so far.
function phase(status) {
  if (status.state !== 'running') return null;
  if (!status.app_ready) return 'Isaac Sim startet …';
  const rec = status.recording;
  if (rec) {
    const episode = rec.episode;
    if (episode && !episode.done) {
      return `Nimmt auf: ${rec.scene_current || ''} · ${episode.object} · Griff ${episode.trajectory} (${stageLabel(episode.stage)})`;
    }
    if (rec.scene_current) return `Baut ${rec.scene_current} auf …`;
    return 'Szenen werden geprüft …';
  }
  if (status.phase !== 'ready') return 'Szene wird aufgebaut …';
  return 'Setup steht – der Roboter hält seine Startpose.';
}

const fmt = (values, digits = 2) => values.map((v) => v.toFixed(digits)).join(', ');

function Names({ names }) {
  if (!names.length) return '0';
  return (
    <Tooltip title={names.join(', ')}>
      <span style={{ textDecoration: 'underline dotted' }}>{names.length}</span>
    </Tooltip>
  );
}

// What demo_setup.py built: robot and where it stands, table and objects.
function SetupSummary({ setup }) {
  const { table } = setup;
  const rows = [
    ['Roboter', setup.robot_label],
    ['Aufstellung', setup.setup || 'Standard (ohne)'],
    ['Standpunkt', setup.table_anchor
      ? `${anchorLabel(setup.table_anchor)} · Versatz ${fmt(setup.table_offset, 3)} m`
      : 'Tischecke'],
    ['Szene verschoben (x, y)', `${fmt(setup.scene_offset)} m`],
    ['Basis (x, y, z)', `${fmt(setup.base)} m · Blick ${setup.yaw_deg}°`],
    ['Tisch', `${fmt(table.size)} m · Höhe ${table.height.toFixed(2)} m`],
    ['Objekte', <Names names={setup.objects} />],
    ['Szene', setup.scene],
  ];
  return (
    <Table size="small" sx={{ '& td': { px: 0.5, py: 0.4, fontSize: 12, borderBottom: 0 } }}>
      <TableBody>
        {rows.map(([label, value]) => (
          <TableRow key={label}>
            <TableCell sx={{ color: 'text.secondary', whiteSpace: 'nowrap', verticalAlign: 'top' }}>{label}</TableCell>
            <TableCell sx={{ wordBreak: 'break-all' }}>{value}</TableCell>
          </TableRow>
        ))}
      </TableBody>
    </Table>
  );
}

// A recording's progress: scenes, episodes kept and failed.
function RecordingProgress({ recording, running }) {
  const { scenes_total: total, scenes_done: done } = recording;
  return (
    <Box>
      <Box sx={{ display: 'flex', justifyContent: 'space-between', mb: 0.5 }}>
        <Typography variant="caption">{done} / {total} Szenen</Typography>
      </Box>
      <LinearProgress
        variant="determinate"
        value={total ? (done / total) * 100 : 0}
        sx={{ height: 8, borderRadius: 4, mb: 1 }}
      />
      <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 0.5 }}>
        <Chip size="small" color="success" label={`${recording.episodes} Episoden gespeichert`} />
        {recording.failed > 0 && (
          <Tooltip title="Objekt nicht gehoben oder keine Hebebahn – ersetzt durch den nächsten Griff des Objekts">
            <Chip size="small" color="warning" variant="outlined" label={`${recording.failed} gescheitert`} />
          </Tooltip>
        )}
        {!running && done < total && <Chip size="small" label={`${total - done} nicht bearbeitet`} />}
      </Box>
    </Box>
  );
}

/**
 * Start (onStart(record): false builds the scene picked above, true records every scene of the
 * scene directory - with `rerecord` the finished ones too, its checkbox below the buttons when
 * `onRerecord` is given), stop, and what demo_setup.py reported.
 */
export default function DemoRunPanel({
  status, reachable, busy, canStart, canRecord, recordHint, rerecord, onRerecord, onStart, onStop,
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
  const current = status ? phase(status) : null;
  const ready = running && status.phase === 'ready';

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>Demo-Aufnahme (Sim)</Typography>
          <Chip size="small" color={state.color} label={state.label} />
        </Box>
        <Box sx={{ display: 'flex', gap: 1 }}>
          <Tooltip title="Die oben gewählte Szene aufbauen und ansehen, ohne Aufnahme">
            <span style={{ flex: 1, display: 'flex' }}>
              <Button
                fullWidth
                variant="outlined"
                startIcon={<PlayArrowIcon />}
                disabled={running || busy || !canStart}
                onClick={() => onStart(false)}
              >
                Aufbauen
              </Button>
            </span>
          </Tooltip>
          <Tooltip
            title={recordHint || (rerecord
              ? 'Alle Szenen des Verzeichnisses nacheinander aufnehmen – auch fertige: ihre Episoden werden ersetzt'
              : 'Alle Szenen des Verzeichnisses nacheinander aufnehmen – fertige werden übersprungen')}
          >
            <span style={{ flex: 1, display: 'flex' }}>
              <Button
                fullWidth
                variant="contained"
                color="error"
                startIcon={<FiberManualRecordIcon />}
                disabled={running || busy || !canStart || !canRecord}
                onClick={() => onStart(true)}
              >
                Aufnehmen
              </Button>
            </span>
          </Tooltip>
        </Box>
        {onRerecord && (
          <Tooltip title="Szenen, die mit diesen Einstellungen schon fertig aufgenommen sind, neu aufnehmen statt sie zu überspringen – ihre Episoden werden ersetzt. Welche Szenen: Szenen-Indizes in den Optionen.">
            <FormControlLabel
              sx={{ alignSelf: 'flex-end', mr: 0, mt: -1 }}
              control={(
                <Checkbox
                  size="small"
                  checked={!!rerecord}
                  onChange={(e) => onRerecord(e.target.checked)}
                  disabled={running}
                />
              )}
              label={<Typography variant="body2">Fertige Szenen neu aufnehmen</Typography>}
            />
          </Tooltip>
        )}
        <Button
          variant="outlined"
          color="error"
          startIcon={<StopIcon />}
          disabled={!running || busy}
          onClick={onStop}
        >
          Stopp
        </Button>
        {!reachable && (
          <Alert severity="warning">
            demo_recorder-Dienst nicht erreichbar. Läuft der Container? <code>docker compose ps demo_recorder</code>
          </Alert>
        )}
        {status?.state && status.state !== 'idle' && (
          <>
            <Box>
              <Box sx={{ display: 'flex', justifyContent: 'space-between', mb: 0.5, gap: 1 }}>
                <Typography variant="caption" color="text.secondary">{current || ' '}</Typography>
                {status.started_at && (
                  <Typography variant="caption" sx={{ fontVariantNumeric: 'tabular-nums' }}>
                    {formatDuration(end - status.started_at)}
                  </Typography>
                )}
              </Box>
              {running && !ready && !status.recording && <LinearProgress sx={{ height: 6, borderRadius: 3 }} />}
            </Box>
            {status.recording && <RecordingProgress recording={status.recording} running={running} />}
            {status.setup && <SetupSummary setup={status.setup} />}
            {status.state === 'failed' && status.error && (
              <Alert severity="error" sx={{ wordBreak: 'break-word' }}>{status.error}</Alert>
            )}
          </>
        )}
      </CardContent>
    </Card>
  );
}
