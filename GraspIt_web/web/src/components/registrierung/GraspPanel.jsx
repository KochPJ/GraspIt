import React, { useCallback, useEffect, useState } from 'react';
import {
  Alert,
  Button,
  FormControl,
  InputLabel,
  LinearProgress,
  MenuItem,
  Paper,
  Select,
  Stack,
  TextField,
  Typography,
} from '@mui/material';
import HomeIcon from '@mui/icons-material/Home';
import {
  closeGripper, driveToStartPosition, getGraspFiles, getGrasps, gotoGrasp, liftFromGrasp,
  openGripper, pickAllGrasps,
} from '../../api/registrierung';
import ConfirmDialog from './ConfirmDialog';
import AlignmentControl from './AlignmentControl';

// Drive onto a grasp pose from a pendant dataset (pendant_dataset*.json under calib_data), without
// gripping: straight up to a travel plane above the highest grasp in the file, across, straight
// down. Picking an entry moves nothing - only the buttons do.
//
// TCP: the fields show the file's TCP (distance along tool Z and the turn about it, i.e. which way
// the fingers close). Untouched, nothing TCP-related is sent and the file's flange poses are driven
// to exactly as they are. Once edited, the file's TCP POSE (grasp point and finger direction) is
// driven to with the operator's TCP instead; that override is remembered in this browser, since it
// belongs to the gripper, not to a file, and "Werte aus Datei" drops it.
//
// Aufricht-Grenze: the teleop controller (moveit_servo_il_controller) turns the gripper upright
// whenever the TCP is below this height - also right after a grasp move, once ur_mover hands the
// arm back. See AlignmentControl, shared with the acquisition tab's grasp recording panel.

const DEFAULT_CLEARANCE_CM = 10;
const MIN_CLEARANCE_CM = 2;
const MAX_CLEARANCE_CM = 30;
const MIN_TCP_MM = 50;
const MAX_TCP_MM = 350;
const TCP_STORAGE_KEY = 'calib.grasp.tcp';
// The z-only override of the previous version. Dropped: without the finger turn it would put the
// fingers a quarter turn off on files whose TCP is turned.
const OLD_TCP_STORAGE_KEY = 'calib.grasp.tcpZmm';
const DEG = Math.PI / 180;
// Pick and place: rank taken from each object, and the one point (base x/y) every object's grasp
// point is put down at - the spot shown with the arm on 2026-11-27. Remembered in this browser.
const PICK_RANK = 1;
const DEFAULT_DROP_CM = { x: 34.0, y: -22.1 };
const DROP_STORAGE_KEY = 'calib.pick.dropCm';
// Horizontal distance from the base axis, as the backend checks it.
const MIN_DROP_REACH_CM = 15;
const MAX_DROP_REACH_CM = 80;

const readStoredDrop = () => {
  try {
    const value = JSON.parse(window.localStorage.getItem(DROP_STORAGE_KEY));
    return value && Number.isFinite(value.x) && Number.isFinite(value.y) ? value : DEFAULT_DROP_CM;
  } catch {
    return DEFAULT_DROP_CM;
  }
};

// { zMm, rzDeg } or null.
const readStoredTcp = () => {
  try {
    window.localStorage.removeItem(OLD_TCP_STORAGE_KEY);
    const value = JSON.parse(window.localStorage.getItem(TCP_STORAGE_KEY));
    return value && Number.isFinite(value.zMm) && Number.isFinite(value.rzDeg) ? value : null;
  } catch {
    return null;
  }
};

const storeTcp = (value) => {
  try {
    if (value == null) window.localStorage.removeItem(TCP_STORAGE_KEY);
    else window.localStorage.setItem(TCP_STORAGE_KEY, JSON.stringify(value));
  } catch {
    // Not remembered then; the fields still work.
  }
};

const numberOr = (text, fallback) => {
  const parsed = Number.parseFloat(text);
  return Number.isNaN(parsed) ? fallback : parsed;
};

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;
const mm = (m) => (m * 1000).toFixed(1);

const graspLabel = (g) => {
  const parts = [`Rang ${g.rank}`];
  if (g.tests_passed != null) parts.push(`${g.tests_passed} Tests ok`);
  if (g.slip_mm != null) parts.push(`Schlupf ${g.slip_mm} mm / ${g.slip_deg}°`);
  return parts.join(' · ');
};

export default function GraspPanel({ state, canMove, halted, onNotify, onState, onRobotStop }) {
  const [files, setFiles] = useState([]);
  const [file, setFile] = useState('');
  const [data, setData] = useState(null);
  const [objectIndex, setObjectIndex] = useState('');
  const [rank, setRank] = useState('');
  const [clearanceCm, setClearanceCm] = useState(DEFAULT_CLEARANCE_CM);
  // null until edited: then the open file's own flange poses are driven to, its TCP included.
  const [tcpOverride, setTcpOverride] = useState(readStoredTcp);
  const [busy, setBusy] = useState('');
  const [dropCm, setDropCmState] = useState(readStoredDrop);
  const [confirmPick, setConfirmPick] = useState(false);
  const [confirmStart, setConfirmStart] = useState(false);

  const refreshFiles = useCallback(async () => {
    try {
      const list = await getGraspFiles();
      setFiles(list);
      setFile((current) => current || list.find((f) => !f.error)?.name || '');
    } catch (e) {
      onNotify(errorText(e, 'Greifposen-Dateien konnten nicht gelesen werden'));
    }
  }, [onNotify]);

  useEffect(() => { refreshFiles(); }, [refreshFiles]);

  // A file picked: its objects, and the first object that has grasps with its best grasp.
  useEffect(() => {
    setData(null);
    setObjectIndex('');
    setRank('');
    if (!file) return undefined;
    let cancelled = false;
    getGrasps(file)
      .then((result) => {
        if (cancelled) return;
        setData(result);
        const first = result.objects.find((o) => o.grasps.length);
        if (first) {
          setObjectIndex(first.index);
          setRank(first.grasps[0].rank);
        }
      })
      .catch((e) => !cancelled && onNotify(errorText(e, 'Greifposen konnten nicht geladen werden')));
    return () => { cancelled = true; };
  }, [file, onNotify]);

  const objects = data?.objects ?? [];
  const object = objects.find((o) => o.index === objectIndex);
  const grasp = object?.grasps.find((g) => g.rank === rank);

  const fileTcp = data?.tcp?.length === 6 ? data.tcp : null;
  const fileZMm = fileTcp ? fileTcp[2] * 1000 : null;
  const fileRzDeg = fileTcp ? fileTcp[5] / DEG : null;
  const zMm = tcpOverride?.zMm ?? fileZMm;
  const rzDeg = tcpOverride?.rzDeg ?? fileRzDeg;
  const tcpValid = !tcpOverride || (tcpOverride.zMm >= MIN_TCP_MM && tcpOverride.zMm <= MAX_TCP_MM
    && Math.abs(tcpOverride.rzDeg) <= 360);
  // Sent only when edited. x, y, rx, ry stay what the file says (0 in the files seen so far).
  const tcpToSend = tcpOverride && tcpValid ? [
    fileTcp?.[0] ?? 0, fileTcp?.[1] ?? 0, tcpOverride.zMm / 1000,
    fileTcp?.[3] ?? 0, fileTcp?.[4] ?? 0, tcpOverride.rzDeg * DEG,
  ] : null;

  const run = state?.grasp || {};
  const running = run.state === 'running';
  const otherRunning = state?.replay?.state === 'running';
  const clearanceValid = clearanceCm >= MIN_CLEARANCE_CM && clearanceCm <= MAX_CLEARANCE_CM;
  // With an edited z only approximate: the grasps point nearly straight down, so a longer TCP lifts
  // the flange about as much. The backend computes it exactly and reports it when the move starts.
  const planeZ = data?.highest_flange_z != null && tcpValid
    && (!tcpOverride || fileZMm != null)
    ? data.highest_flange_z + (tcpOverride ? (zMm - fileZMm) / 1000 : 0) + clearanceCm / 100
    : null;
  const blocked = running || otherRunning || !canMove || !clearanceValid || !tcpValid || !!busy;
  const pickObjects = objects.filter((o) => o.grasps.some((g) => g.rank === PICK_RANK));
  const dropReach = Math.hypot(dropCm.x, dropCm.y);
  const dropValid = dropReach >= MIN_DROP_REACH_CM && dropReach <= MAX_DROP_REACH_CM;
  const liveTcp = state?.tcp;
  const setDropCm = (value) => {
    setDropCmState(value);
    try {
      window.localStorage.setItem(DROP_STORAGE_KEY, JSON.stringify(value));
    } catch {
      // Not remembered then; the fields still work.
    }
  };

  const changeTcp = (value) => {
    setTcpOverride(value);
    storeTcp(value);
  };

  const act = async (key, action) => {
    setBusy(key);
    try {
      const result = await action();
      if (result && result.ready) onState(result);
    } catch (e) {
      onNotify(errorText(e, 'Aktion fehlgeschlagen'));
    } finally {
      setBusy('');
    }
  };

  const handleObject = (index) => {
    setObjectIndex(index);
    setRank(objects.find((o) => o.index === index)?.grasps[0]?.rank ?? '');
  };

  return (
    <Paper variant="outlined" sx={{ p: 2 }}>
      <Typography variant="subtitle1" sx={{ fontWeight: 600, mb: 1.5 }}>
        Greifpose anfahren (ohne Greifen)
      </Typography>
      <Stack spacing={1.5}>
        <FormControl size="small">
          <InputLabel id="grasp-file">Greifposen-Datei</InputLabel>
          <Select
            labelId="grasp-file"
            label="Greifposen-Datei"
            value={files.some((f) => f.name === file) ? file : ''}
            onOpen={refreshFiles}
            onChange={(e) => setFile(e.target.value)}
            disabled={running}
          >
            {files.map((f) => (
              <MenuItem key={f.name} value={f.name} disabled={!!f.error}>
                {f.name} {f.error ? '— unlesbar' : `(${f.objects} Objekte)`}
              </MenuItem>
            ))}
          </Select>
        </FormControl>

        <Stack direction="row" spacing={1}>
          <FormControl size="small" sx={{ flex: 1 }}>
            <InputLabel id="grasp-object">Objekt</InputLabel>
            <Select
              labelId="grasp-object"
              label="Objekt"
              value={object ? objectIndex : ''}
              onChange={(e) => handleObject(e.target.value)}
              disabled={!objects.length}
            >
              {objects.map((o) => (
                <MenuItem key={o.index} value={o.index} disabled={!o.grasps.length}>
                  {o.name} ({o.grasps.length})
                </MenuItem>
              ))}
            </Select>
          </FormControl>
          <FormControl size="small" sx={{ flex: 1.4 }}>
            <InputLabel id="grasp-rank">Greifpose</InputLabel>
            <Select
              labelId="grasp-rank"
              label="Greifpose"
              value={grasp ? rank : ''}
              onChange={(e) => setRank(e.target.value)}
              disabled={!object}
            >
              {(object?.grasps ?? []).map((g) => (
                <MenuItem key={g.rank} value={g.rank}>{graspLabel(g)}</MenuItem>
              ))}
            </Select>
          </FormControl>
        </Stack>

        {grasp && (
          <Typography variant="caption" color="text.secondary">
            Greifpunkt (TCP laut Datei): x {mm(grasp.tcp[0])}  y {mm(grasp.tcp[1])}
            {'  '}z {mm(grasp.tcp[2])} mm
          </Typography>
        )}
        {data?.note && (
          <Typography variant="caption" color="text.secondary">Hinweis der Datei: {data.note}</Typography>
        )}

        <Stack direction="row" spacing={1} alignItems="flex-start">
          <TextField
            label="TCP z (mm)"
            type="number"
            size="small"
            value={zMm ?? ''}
            error={!tcpValid}
            helperText={fileZMm != null ? `Datei: ${fileZMm.toFixed(2)} mm` : 'Datei: –'}
            inputProps={{ min: MIN_TCP_MM, max: MAX_TCP_MM, step: 0.25 }}
            onChange={(e) => changeTcp({ zMm: numberOr(e.target.value, 0), rzDeg: rzDeg ?? 0 })}
            disabled={running}
            sx={{ flex: 1 }}
          />
          <TextField
            label="Fingerdrehung rz (°)"
            type="number"
            size="small"
            value={rzDeg != null ? Number(rzDeg.toFixed(3)) : ''}
            error={!tcpValid}
            helperText={fileRzDeg != null ? `Datei: ${fileRzDeg.toFixed(1)}°` : 'Datei: –'}
            inputProps={{ min: -360, max: 360, step: 90 }}
            onChange={(e) => changeTcp({ zMm: zMm ?? 0, rzDeg: numberOr(e.target.value, 0) })}
            disabled={running}
            sx={{ flex: 1 }}
          />
          <Button
            size="small"
            disabled={running || !tcpOverride}
            onClick={() => changeTcp(null)}
            sx={{ mt: 0.5 }}
          >
            Werte aus Datei
          </Button>
        </Stack>
        <Typography variant="caption" color={tcpOverride ? 'warning.main' : 'text.secondary'}>
          {tcpOverride
            ? 'Eigener TCP: der Greifpunkt der Datei wird mit diesem TCP angefahren.'
            : 'TCP aus der Datei: die Flanschposen der Datei werden unverändert angefahren.'}
          {data?.tool_z_offset != null ? ` (ur_mover rechnet intern mit ${mm(data.tool_z_offset)} mm, wird berücksichtigt.)` : ''}
        </Typography>

        <AlignmentControl
          onNotify={onNotify}
          leading={(
            <TextField
              label="Sicherheitshöhe (cm)"
              type="number"
              size="small"
              value={clearanceCm}
              error={!clearanceValid}
              inputProps={{ min: MIN_CLEARANCE_CM, max: MAX_CLEARANCE_CM, step: 1 }}
              onChange={(e) => {
                const parsed = Number.parseFloat(e.target.value);
                setClearanceCm(Number.isNaN(parsed) ? 0 : parsed);
              }}
              disabled={running}
              sx={{ width: 170 }}
            />
          )}
        />
        <Stack direction="row" spacing={1}>
          <Button
            variant="contained"
            disabled={blocked || !grasp}
            onClick={() => act('goto', () => (
              gotoGrasp(file, objectIndex, rank, clearanceCm / 100, tcpToSend)))}
            sx={{ flex: 1 }}
          >
            Anfahren
          </Button>
          <Button
            variant="outlined"
            disabled={blocked || !data}
            onClick={() => act('lift', () => liftFromGrasp(file, clearanceCm / 100, tcpToSend))}
            sx={{ flex: 1 }}
          >
            Hochfahren
          </Button>
          {/* The title bar's Stopp, here too. Like that one gated on nothing: it is pressed
              precisely while the arm is moving. */}
          <Button
            variant="contained"
            color="error"
            onClick={onRobotStop}
            sx={{ flex: 1, fontWeight: 700 }}
          >
            Stopp
          </Button>
        </Stack>
        <Button
          variant="outlined"
          startIcon={<HomeIcon />}
          disabled={running || otherRunning || !canMove || !!busy || !!run.at}
          onClick={() => setConfirmStart(true)}
        >
          {busy === 'start' ? 'Arm fährt …' : 'Zur Startposition fahren'}
        </Button>
        <Typography variant="caption" color="text.secondary">
          Senkrecht hoch auf {clearanceCm} cm über die höchste Greifpose der Datei
          {planeZ != null ? ` (Flansch z ≈ ${mm(planeZ)} mm)` : ''}, darüber zur gewählten Pose,
          senkrecht runter. Der Greifer wird nicht betätigt - vorher öffnen.
        </Typography>

        <Typography variant="body2" sx={{ fontWeight: 600, pt: 1 }}>
          Alle Objekte greifen und ablegen (Rang {PICK_RANK})
        </Typography>
        <Stack direction="row" alignItems="flex-start" sx={{ gap: 1, flexWrap: 'wrap' }}>
          <TextField
            label="Ablage x (cm)"
            type="number"
            size="small"
            value={dropCm.x}
            error={!dropValid}
            inputProps={{ step: 0.1 }}
            onChange={(e) => setDropCm({ ...dropCm, x: numberOr(e.target.value, 0) })}
            disabled={running}
            sx={{ width: 120 }}
          />
          <TextField
            label="Ablage y (cm)"
            type="number"
            size="small"
            value={dropCm.y}
            error={!dropValid}
            inputProps={{ step: 0.1 }}
            onChange={(e) => setDropCm({ ...dropCm, y: numberOr(e.target.value, 0) })}
            disabled={running}
            sx={{ width: 120 }}
          />
          <Button
            size="small"
            disabled={running || !liveTcp}
            onClick={() => setDropCm({
              x: Number((liveTcp.x * 100).toFixed(1)), y: Number((liveTcp.y * 100).toFixed(1)),
            })}
            title="x/y des TCP, wo der Arm gerade steht"
            sx={{ mt: 0.5 }}
          >
            Hier ablegen
          </Button>
        </Stack>
        <Stack direction="row" alignItems="flex-start" sx={{ gap: 1, flexWrap: 'wrap' }}>
          <Button
            variant="contained"
            color="warning"
            disabled={blocked || !dropValid || !pickObjects.length}
            onClick={() => setConfirmPick(true)}
            sx={{ flex: 1, minWidth: 200, mt: 0.25 }}
          >
            Alle greifen + ablegen
          </Button>
          <Button
            variant="outlined"
            disabled={running || otherRunning || !!busy}
            onClick={() => act('open', openGripper)}
            sx={{ mt: 0.25 }}
          >
            Greifer öffnen
          </Button>
          <Button
            variant="outlined"
            disabled={running || otherRunning || !!busy}
            onClick={() => act('close', closeGripper)}
            sx={{ mt: 0.25 }}
          >
            Greifer schließen
          </Button>
        </Stack>
        <Typography variant="caption" color="text.secondary">
          {pickObjects.length} von {objects.length} Objekten haben Rang {PICK_RANK}. Nacheinander:
          Greifer auf, anfahren wie oben, greifen, senkrecht hoch, auf der Sicherheitsebene über
          die Ablage (x {dropCm.x} / y {dropCm.y} cm, für alle Objekte derselbe Punkt), loslassen -
          auf der Sicherheitsebene, das Objekt fällt. „Hier ablegen“ übernimmt x/y des TCP, wo der
          Arm gerade steht. Stopp hält an; ein gegriffenes Objekt bleibt dann im Greifer
          („Greifer öffnen“).
          {!dropValid && ` Ablage muss ${MIN_DROP_REACH_CM}-${MAX_DROP_REACH_CM} cm von der Roboterachse liegen.`}
        </Typography>

        {halted && (
          <Alert severity="error" sx={{ py: 0 }}>
            Gestoppt — oben rechts „Weiter“, dann erneut „Anfahren“ oder „Hochfahren“. Die
            unterbrochene Fahrt wird nicht von selbst fortgesetzt.
          </Alert>
        )}
        {running && <LinearProgress />}
        {(run.step || run.message) && (
          <Typography variant="body2">{run.step || run.message}</Typography>
        )}
        {run.state === 'failed' && <Alert severity="error" sx={{ py: 0 }}>{run.message}</Alert>}
        {run.at && !running && (
          <Alert severity="info" sx={{ py: 0 }}>
            Greifer ist unten bei {run.at.name} (Rang {run.at.rank}). Vor dem Abfahren der
            Trajektorie oder der Fahrt zur Startposition „Hochfahren“.
          </Alert>
        )}
      </Stack>
      <ConfirmDialog
        open={confirmPick}
        title={`Alle ${pickObjects.length} Objekte greifen und ablegen?`}
        confirmLabel="Starten"
        confirmColor="warning"
        onCancel={() => setConfirmPick(false)}
        onConfirm={() => {
          setConfirmPick(false);
          act('pick', () => pickAllGrasps(
            file, clearanceCm / 100, tcpToSend, dropCm.x / 100, dropCm.y / 100,
          ));
        }}
      >
        Der Arm fährt nacheinander {pickObjects.map((o) => o.name).join(', ')} an (jeweils Rang{' '}
        {PICK_RANK}), greift, fährt hoch und auf der Sicherheitsebene über die Ablage (x {dropCm.x} /
        y {dropCm.y} cm) und lässt dort los. Arbeitsbereich frei? Stopp oben rechts oder hier im Panel.
      </ConfirmDialog>
      <ConfirmDialog
        open={confirmStart}
        title="Zur Startposition fahren?"
        confirmLabel="Losfahren"
        confirmColor="warning"
        onCancel={() => setConfirmStart(false)}
        onConfirm={() => {
          setConfirmStart(false);
          act('start', driveToStartPosition);
        }}
      >
        Der Arm fährt zu seiner fest eingestellten Startposition (wie in „Demo-Aufnahme (Real)“),
        in einer Bewegung über die Gelenke. Vorher sicherstellen, dass der Arbeitsraum frei ist und
        niemand in seiner Reichweite steht. Stopp oben rechts oder hier im Panel.
      </ConfirmDialog>
    </Paper>
  );
}
