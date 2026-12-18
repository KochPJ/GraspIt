import React, { useCallback, useEffect, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Chip,
  FormControl,
  InputLabel,
  LinearProgress,
  MenuItem,
  Paper,
  Select,
  Stack,
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableRow,
  Typography,
} from '@mui/material';
import { getCaptures, getRegistration, startRegistration, stopRegistration } from '../../api/registrierung';
import ConfirmDialog from './ConfirmDialog';

// Register the objects of a capture with the RegistrationPipeline (~/RegistrationPipeline): the
// backend copies captures/<run> to the GraspIt drive as scene_<NNNN> and runs that compose file -
// SAM-6D first, then Isaac Sim, which lets the registered objects settle under physics. Its
// results: per object the ICP fitness and RMSE of the registration, and how far the simulation
// moved it (a pose that sits a few millimetres inside the table or another object drifts).
//
// Nothing here moves the robot. The pipeline owns the GPU for a few minutes per run.

const POLL_MS = 2000;
const ACTIVE = ['starting', 'copying', 'running', 'stopping'];
const SERVICE_LABEL = { registration: 'SAM-6D', simulation: 'Isaac Sim' };
const STATUS = {
  ok: { label: 'Fertig', color: 'success' },
  failed: { label: 'Fehlgeschlagen', color: 'error' },
  running: { label: 'Läuft', color: 'info' },
  interrupted: { label: 'Unterbrochen', color: 'warning' },
};

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;
const fmt = (value, digits) => (value == null ? '–' : value.toFixed(digits));
const sceneName = (index) => `scene_${String(index).padStart(4, '0')}`;

// 344 -> "5:44 min", 3725 -> "1:02:05 h".
function fmtDuration(seconds) {
  const s = Math.max(0, Math.floor(seconds));
  const two = (n) => String(n).padStart(2, '0');
  if (s >= 3600) return `${Math.floor(s / 3600)}:${two(Math.floor(s / 60) % 60)}:${two(s % 60)} h`;
  return `${Math.floor(s / 60)}:${two(s % 60)} min`;
}

// A finished run's time from the start button to its end: both stamps come from the backend with
// their UTC offset (registration.now_iso), so the browser's clock and time zone do not matter.
function runSeconds(info) {
  const start = Date.parse(info?.started ?? '');
  const end = Date.parse(info?.finished ?? '');
  return Number.isNaN(start) || Number.isNaN(end) ? null : (end - start) / 1000;
}

function ServiceChip({ name, container }) {
  if (!container) return <Chip size="small" variant="outlined" label={`${SERVICE_LABEL[name]}: –`} />;
  const running = container.state === 'running';
  const exited = container.state === 'exited';
  const color = running ? 'info' : exited && container.exit_code === 0 ? 'success' : exited ? 'error' : 'default';
  const label = running ? 'läuft' : exited ? `zuletzt Exit ${container.exit_code}` : container.state;
  return (
    <Chip
      size="small"
      color={color}
      variant={running ? 'filled' : 'outlined'}
      label={`${SERVICE_LABEL[name]}: ${label}`}
    />
  );
}

function LogBox({ title, lines }) {
  if (!lines?.length) return null;
  return (
    <Box>
      <Typography variant="caption" color="text.secondary">{title}</Typography>
      <Box
        component="pre"
        sx={{
          m: 0, p: 1, maxHeight: 220, overflow: 'auto', fontSize: 11, lineHeight: 1.35,
          bgcolor: 'grey.900', color: 'grey.100', borderRadius: 1, whiteSpace: 'pre-wrap', wordBreak: 'break-all',
        }}
      >
        {lines.join('\n')}
      </Box>
    </Box>
  );
}

function ResultsTable({ results, drift }) {
  return (
    <Table size="small" sx={{ '& td, & th': { px: 1, py: 0.5 } }}>
      <TableHead>
        <TableRow>
          <TableCell>Objekt</TableCell>
          <TableCell align="right">Fitness</TableCell>
          <TableCell align="right">RMSE mm</TableCell>
          <TableCell align="right">Drift mm</TableCell>
          <TableCell align="right">Drift °</TableCell>
        </TableRow>
      </TableHead>
      <TableBody>
        {results.map((r) => {
          const d = drift?.[r.name];
          return (
            <TableRow key={r.name}>
              <TableCell>{r.name}</TableCell>
              <TableCell align="right">{fmt(r.fitness, 3)}</TableCell>
              <TableCell align="right">{fmt(r.rmse_mm, 2)}</TableCell>
              <TableCell align="right">{fmt(d?.translation_mm, 1)}</TableCell>
              <TableCell align="right">{fmt(d?.rotation_deg, 1)}</TableCell>
            </TableRow>
          );
        })}
      </TableBody>
    </Table>
  );
}

export default function RegistrationPanel({ onNotify, refreshKey }) {
  const [captures, setCaptures] = useState([]);
  const [run, setRun] = useState('');
  const [data, setData] = useState(null);
  const [busy, setBusy] = useState(false);
  const [showLog, setShowLog] = useState(false);
  // { title, text, label, color, action } while a confirmation is open.
  const [confirm, setConfirm] = useState(null);
  // The running clock: the backend's seconds since the start button (job.elapsed_s) and when they
  // arrived, counted on here every second between the polls.
  const [elapsed, setElapsed] = useState(null);
  const [now, setNow] = useState(() => Date.now());

  const loadCaptures = useCallback(async () => {
    try {
      const list = await getCaptures();
      setCaptures(list);
      // Keep the pick while it exists; otherwise the newest capture.
      setRun((current) => (list.some((c) => c.name === current) ? current : list[0]?.name ?? ''));
    } catch (e) {
      onNotify(errorText(e, 'Aufnahmen konnten nicht gelesen werden'));
    }
  }, [onNotify]);

  // refreshKey changes when a replay with photos finishes, so its new folder shows up.
  useEffect(() => {
    loadCaptures();
  }, [loadCaptures, refreshKey]);

  const poll = useCallback(async () => {
    try {
      const next = await getRegistration(run);
      const seconds = next?.job?.elapsed_s;
      setData(next);
      setElapsed(seconds == null ? null : { seconds, at: Date.now() });
    } catch {
      // A failed poll leaves the last state; the next one retries.
    }
  }, [run]);

  useEffect(() => {
    poll();
    const timer = setInterval(poll, POLL_MS);
    return () => clearInterval(timer);
  }, [poll]);

  const counting = elapsed != null;
  useEffect(() => {
    if (!counting) return undefined;
    const timer = setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(timer);
  }, [counting]);

  const job = data?.job ?? {};
  const running = data?.running ?? [];
  const active = ACTIVE.includes(job.state);
  const pipelineBusy = active || running.length > 0;
  const info = data?.run?.name === run ? data.run : null;
  const check = info?.check;
  const setupOk = !!data && data.compose_found && !data.docker_error;
  const canStart = setupOk && !!run && !pipelineBusy && !busy && !!check && check.problems.length === 0;

  let phase = '';
  if (job.state === 'starting') phase = 'Prüfe …';
  else if (job.state === 'copying') phase = job.message || 'Kopiere Aufnahme auf das Laufwerk …';
  else if (job.state === 'stopping') phase = 'Wird abgebrochen …';
  else if (running.includes('registration')) phase = 'Registrierung (SAM-6D) läuft …';
  else if (running.includes('simulation')) phase = 'Simulation (Isaac Sim) läuft …';
  else if (job.state === 'running') phase = 'Starte Container …';

  const runningFor = elapsed && elapsed.seconds + Math.max(0, now - elapsed.at) / 1000;

  const status = info?.current ? null : STATUS[info?.status];
  const failed = info?.status === 'failed' || info?.status === 'interrupted';
  const took = status && info?.status !== 'running' ? runSeconds(info) : null;
  // The log is open by default while running and after a failure; the button flips that default.
  const logVisible = showLog !== !!(info?.current || failed);
  const hasLog = info?.log?.length > 0 || info?.run_log?.length > 0;

  const act = async (action) => {
    setBusy(true);
    try {
      const result = await action();
      if (result?.message) onNotify(result.message);
      await poll();
    } catch (e) {
      onNotify(errorText(e, 'Aktion fehlgeschlagen'));
    } finally {
      setBusy(false);
    }
  };

  const askStart = () => setConfirm({
    title: 'Registrierung starten?',
    text: `„${run}“ wird als Szene auf das GraspIt-Laufwerk kopiert, dann laufen SAM-6D und Isaac Sim `
      + 'auf der GPU - einige Minuten. Der Roboter bewegt sich dabei nicht.',
    label: 'Starten',
    color: 'primary',
    action: () => startRegistration(run),
  });

  const askStop = () => setConfirm({
    title: 'Pipeline abbrechen?',
    text: data?.external
      ? 'Die Pipeline wurde außerhalb der GUI gestartet. Abbrechen stoppt ihre Container trotzdem.'
      : 'Stoppt die laufenden Container. Der Lauf muss danach neu gestartet werden.',
    label: 'Abbrechen',
    color: 'error',
    action: stopRegistration,
  });

  return (
    <Paper variant="outlined" sx={{ p: 2 }}>
      <Typography variant="subtitle1" sx={{ fontWeight: 600, mb: 1.5 }}>
        Registrierung (SAM-6D + Isaac Sim)
      </Typography>
      <Stack spacing={1.5}>
        {data?.docker_error && <Alert severity="error" sx={{ py: 0 }}>Docker: {data.docker_error}</Alert>}
        {data && !data.compose_found && (
          <Alert severity="error" sx={{ py: 0 }}>{data.compose_file} nicht gefunden.</Alert>
        )}
        {data && !data.drive?.mounted && (
          <Alert severity="warning" sx={{ py: 0 }}>
            GraspIt-Laufwerk nicht eingehängt ({data.drive?.path}) - dort liegen Szenen und Meshes.
          </Alert>
        )}
        {data?.external && (
          <Alert severity="info" sx={{ py: 0 }}>
            Die Pipeline läuft gerade außerhalb der GUI ({running.map((s) => SERVICE_LABEL[s]).join(', ')}).
          </Alert>
        )}

        <FormControl size="small" fullWidth>
          <InputLabel id="reg-capture">Aufnahme</InputLabel>
          <Select
            labelId="reg-capture"
            label="Aufnahme"
            value={captures.some((c) => c.name === run) ? run : ''}
            onOpen={loadCaptures}
            onChange={(e) => setRun(e.target.value)}
          >
            {captures.map((c) => (
              <MenuItem key={c.name} value={c.name}>{c.name} ({c.images.length} Fotos)</MenuItem>
            ))}
          </Select>
        </FormControl>
        {!captures.length && (
          <Typography variant="caption" color="text.secondary">
            Noch keine Aufnahme - erst „Start + Fotos“ mit gewählten Objekten.
          </Typography>
        )}

        {check && (
          <Typography variant="caption" color="text.secondary">
            {check.views} Posen · {check.labels.length ? `Objekte: ${check.labels.join(', ')}` : 'keine Objekte'}
            {' · '}
            {Number.isInteger(info.scene_index)
              ? `Szene ${sceneName(info.scene_index)}`
              : 'bekommt beim Start eine Szenennummer'}
          </Typography>
        )}
        {check?.problems.map((p) => <Alert key={p} severity="error" sx={{ py: 0 }}>{p}</Alert>)}
        {check?.warnings.map((w) => <Alert key={w} severity="warning" sx={{ py: 0 }}>{w}</Alert>)}

        <Stack direction="row" spacing={1}>
          <Button variant="contained" disabled={!canStart} onClick={askStart} sx={{ flex: 1 }}>
            Registrierung starten
          </Button>
          <Button
            variant="outlined"
            color="error"
            disabled={!pipelineBusy || busy || job.state === 'stopping'}
            onClick={askStop}
            sx={{ flex: 1 }}
          >
            Abbrechen
          </Button>
        </Stack>

        <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
          <ServiceChip name="registration" container={data?.containers?.registration} />
          <ServiceChip name="simulation" container={data?.containers?.simulation} />
        </Stack>

        {pipelineBusy && (
          <Box>
            <LinearProgress sx={{ height: 6, borderRadius: 1 }} />
            <Typography variant="caption" color="text.secondary">
              {phase}{job.run && job.run !== run ? ` (${job.run})` : ''}
              {runningFor != null && ` · seit Start ${fmtDuration(runningFor)}`}
            </Typography>
          </Box>
        )}
        {status && (
          <Stack direction="row" spacing={1} alignItems="center">
            <Chip size="small" color={status.color} label={status.label} />
            <Typography variant="body2" sx={{ minWidth: 0 }}>{info.message}</Typography>
          </Stack>
        )}
        {took != null && (
          <Typography variant="caption" color="text.secondary">
            {info.status === 'ok' ? 'Registriert in' : 'Dauer'} {fmtDuration(took)} (ab „Starten“)
          </Typography>
        )}
        {/* GraspIt: after a finished run the picked objects at their simulation poses as a scene
            for the Grasp Sampler and GraspSim (registration_api: _real_scene). */}
        {info?.real_scene_dir && (
          <Typography variant="caption" color="text.secondary" sx={{ wordBreak: 'break-all' }}>
            Szene für Grasp Sampler und GraspSim: {info.real_scene_dir}/scene.yaml
          </Typography>
        )}

        {info?.results?.length > 0 && <ResultsTable results={info.results} drift={info.drift} />}
        {info?.results?.length > 0 && !info.drift && info.status === 'ok' && (
          <Typography variant="caption" color="text.secondary">
            Keine Drift-Werte: synth/scene.yaml der Szene fehlt oder ist nicht lesbar.
          </Typography>
        )}

        {hasLog && (
          <Box>
            <Button size="small" onClick={() => setShowLog((v) => !v)}>
              {logVisible ? 'Log ausblenden' : 'Log anzeigen'}
            </Button>
          </Box>
        )}
        {hasLog && logVisible && (
          <>
            <LogBox title="docker compose" lines={info?.log} />
            <LogBox title="Run.log (Registrierung)" lines={info?.run_log} />
          </>
        )}
      </Stack>

      <ConfirmDialog
        open={!!confirm}
        title={confirm?.title}
        confirmLabel={confirm?.label}
        confirmColor={confirm?.color}
        onCancel={() => setConfirm(null)}
        onConfirm={() => {
          const action = confirm?.action;
          setConfirm(null);
          if (action) act(action);
        }}
      >
        {confirm?.text}
      </ConfirmDialog>
    </Paper>
  );
}
