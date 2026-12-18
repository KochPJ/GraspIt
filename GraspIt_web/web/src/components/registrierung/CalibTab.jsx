import React, { useCallback, useEffect, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Chip,
  Divider,
  FormControl,
  Grid,
  InputLabel,
  LinearProgress,
  MenuItem,
  Paper,
  Select,
  Stack,
  TextField,
  Typography,
} from '@mui/material';
import { buildCameraStreamUrl } from '../../api/registrierung';
import {
  clearPoses,
  getCalibState,
  getTrajectories,
  loadTrajectory,
  pauseReplay,
  recordPose,
  resumeReplay,
  saveTrajectory,
  setFreedrive,
  startReplay,
} from '../../api/registrierung';
import ConfirmDialog from './ConfirmDialog';
import { CaptureOverlayControls, OVERLAY_OFF, overlayImage } from './CaptureOverlay';
import GraspPanel from './GraspPanel';
import ObjectPickerDialog, { selectionLabels, sortedLabels, useObjectSelection } from './ObjectPicker';
import RegistrationPanel from './RegistrationPanel';

// The calibration-capture tab: what graspit/robot_cali's Streamlit page did - hand-guide the arm,
// record joint poses, then drive through a range of them with a full-resolution photo per pose.
// Mounted only while shown, like the demo tab, so its stream and poll stop on the other tabs.

const STATE_POLL_MS = 500;
// A 1x1 transparent GIF. Pointing the <img> at it drops the MJPEG connection it was holding — see
// the same constant in CameraStreamCard for why that matters.
const BLANK_IMAGE = 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;

// Width / height of a loaded image, null for the 1x1 placeholder.
const aspect = (img) => (img && img.naturalWidth > 1 ? img.naturalWidth / img.naturalHeight : null);

/**
 * One MJPEG stream on one <img>, pointed at it imperatively (see StreamTile in DemoTab: re-mounting
 * the element does not reliably release the old connection). Retries after a failed load, and asks
 * for a fresh stream once a stale camera publishes again.
 *
 * `overlay` ({ url, label, opacity, difference } or null): a stored photo drawn over the stream in
 * the same box, both scaled with objectFit contain - so they line up exactly when they have the
 * same aspect ratio, which is checked.
 */
export function CalibStream({ name, stale, overlay }) {
  const imgRef = useRef(null);
  const retry = useRef(null);
  const [attempt, setAttempt] = useState(0);
  const [live, setLive] = useState(false);
  const [liveAspect, setLiveAspect] = useState(null);
  const [overlayAspect, setOverlayAspect] = useState(null);
  const [overlayFailed, setOverlayFailed] = useState(false);
  const overlayUrl = overlay?.url;

  useEffect(() => {
    setOverlayAspect(null);
    setOverlayFailed(false);
  }, [overlayUrl]);

  const mismatch = overlay && liveAspect && overlayAspect
    && Math.abs(liveAspect / overlayAspect - 1) > 0.02;

  useEffect(() => {
    const img = imgRef.current;
    if (!img) return undefined;
    setLive(false);
    img.src = name ? `${buildCameraStreamUrl(name)}?calib=${attempt}` : BLANK_IMAGE;
    return () => { img.src = BLANK_IMAGE; };
  }, [name, attempt]);

  useEffect(() => {
    if (!stale) setAttempt((a) => a + 1);
  }, [stale]);

  useEffect(() => () => clearTimeout(retry.current), []);

  const handleError = () => {
    setLive(false);
    clearTimeout(retry.current);
    retry.current = setTimeout(() => setAttempt((a) => a + 1), 2000);
  };

  return (
    <Box
      sx={{
        position: 'relative',
        flex: 1,
        minHeight: 240,
        bgcolor: 'grey.900',
        borderRadius: 1,
        overflow: 'hidden',
        display: 'flex',
        alignItems: 'center',
        justifyContent: 'center',
      }}
    >
      <Box
        component="img"
        ref={imgRef}
        alt=""
        onError={handleError}
        onLoad={() => {
          setLive(true);
          const ratio = aspect(imgRef.current);
          if (ratio) setLiveAspect(ratio);
        }}
        sx={{ width: '100%', height: '100%', objectFit: 'contain', display: 'block' }}
      />
      {overlay && (
        <Box
          component="img"
          src={overlay.url}
          alt=""
          onLoad={(e) => setOverlayAspect(aspect(e.currentTarget))}
          onError={() => setOverlayFailed(true)}
          sx={{
            position: 'absolute',
            inset: 0,
            width: '100%',
            height: '100%',
            objectFit: 'contain',
            opacity: overlay.opacity,
            mixBlendMode: overlay.difference ? 'difference' : 'normal',
            pointerEvents: 'none',
          }}
        />
      )}
      {overlay && (
        <Stack spacing={0.5} sx={{ position: 'absolute', top: 8, left: 8, alignItems: 'flex-start' }}>
          <Chip size="small" label={`Foto: ${overlay.label}`} sx={{ bgcolor: 'rgba(0,0,0,0.6)', color: 'common.white' }} />
          {overlayFailed && <Chip size="small" color="error" label="Foto konnte nicht geladen werden" />}
          {mismatch && (
            <Chip
              size="small"
              color="warning"
              label="Seitenverhältnis von Live-Bild und Foto verschieden - Kamera „…_voll“ wählen"
            />
          )}
        </Stack>
      )}
      {(!live || stale) && (
        <Typography sx={{ position: 'absolute', color: 'grey.300' }}>
          {name ? (stale ? 'Kamera liefert keine Bilder …' : 'Verbinde …') : 'Keine Kamera'}
        </Typography>
      )}
    </Box>
  );
}

function ReadyChip({ label, ok }) {
  return <Chip size="small" label={label} color={ok ? 'success' : 'default'} variant={ok ? 'filled' : 'outlined'} />;
}

function Section({ title, children }) {
  return (
    <Paper variant="outlined" sx={{ p: 2 }}>
      <Typography variant="subtitle1" sx={{ fontWeight: 600, mb: 1.5 }}>{title}</Typography>
      <Stack spacing={1.5}>{children}</Stack>
    </Paper>
  );
}

export default function CalibTab({ status, onNotify, onRobotStop }) {
  const [state, setState] = useState(null);
  const [camera, setCamera] = useState('');
  const [busy, setBusy] = useState('');
  const [fileName, setFileName] = useState('trajectory');
  const [files, setFiles] = useState([]);
  const [selectedFile, setSelectedFile] = useState('');
  const [rangeStart, setRangeStart] = useState(0);
  const [rangeEnd, setRangeEnd] = useState(0);
  // { title, text, label, color, run } while a confirmation is open.
  const [confirm, setConfirm] = useState(null);
  // A stored photo over the live view (see CaptureOverlay).
  const [overlay, setOverlay] = useState(OVERLAY_OFF);
  // The objects of the next "Start + Fotos" (-> captures/<run>/metadata.json), and their window.
  const [objects, setObjects] = useObjectSelection();
  const [pickerOpen, setPickerOpen] = useState(false);

  const refresh = useCallback(async () => {
    try {
      setState(await getCalibState());
    } catch {
      // A failed poll shows as stale state; the next one retries.
    }
  }, []);

  const refreshFiles = useCallback(async () => {
    try {
      setFiles(await getTrajectories());
    } catch (e) {
      onNotify(errorText(e, 'Trajektorien konnten nicht gelesen werden'));
    }
  }, [onNotify]);

  useEffect(() => {
    refresh();
    refreshFiles();
    const id = setInterval(refresh, STATE_POLL_MS);
    return () => clearInterval(id);
  }, [refresh, refreshFiles]);

  // The configured camera (ideally the full-frame preview) until the operator picks another.
  useEffect(() => {
    if (!camera && state?.camera) setCamera(state.camera);
  }, [camera, state?.camera]);

  // A different trajectory, or poses added or removed: the whole range again.
  const trajName = state?.trajectory?.name ?? null;
  const poseCount = state?.trajectory?.count ?? 0;
  useEffect(() => {
    setRangeStart(0);
    setRangeEnd(Math.max(0, poseCount - 1));
  }, [trajName, poseCount]);

  // The loaded file names both fields; a new, unnamed trajectory starts from the default name, so
  // "Speichern" after "Neu" does not aim at the file that was loaded before. Not tied to poseCount:
  // recording a pose must not overwrite a name the operator has typed.
  const seenTrajName = useRef(undefined);
  useEffect(() => {
    if (state === null || seenTrajName.current === trajName) return;
    const first = seenTrajName.current === undefined;
    seenTrajName.current = trajName;
    if (trajName) {
      setFileName(trajName.replace(/\.json$/, ''));
      setSelectedFile(trajName);
    } else if (!first) {
      setFileName('trajectory');
    }
  }, [state, trajName]);

  const run = async (key, action, done) => {
    setBusy(key);
    try {
      const result = await action();
      if (result && result.ready) setState(result);
      if (done) await done(result);
    } catch (e) {
      onNotify(errorText(e, 'Aktion fehlgeschlagen'));
    } finally {
      setBusy('');
    }
  };

  const ready = state?.ready || {};
  const replay = state?.replay || {};
  const freedriveOn = state?.freedrive?.active === true;
  const replayRunning = replay.state === 'running';
  // Either sequence drives the arm; everything that must not happen meanwhile checks `running`.
  const running = replayRunning || state?.grasp?.state === 'running';
  const paused = replay.state === 'paused';
  const halted = !!status?.halted || !!state?.halted;
  const dirty = !!state?.trajectory?.dirty;
  const rangeValid = poseCount > 0 && rangeStart >= 0 && rangeEnd < poseCount && rangeStart <= rangeEnd;
  // Driving alone needs only the arm; photos need the snapshot service too.
  const canMove = ready.move && !freedriveOn && !halted;
  const canDrive = canMove && ready.snapshot;
  // A paused run resumes in its own mode, so a drive-only run does not wait for the camera.
  const canResume = replay.photos === false ? canMove : canDrive;
  const cameras = status?.cameras || [];
  const streamStale = !!cameras.find((c) => c.name === camera)?.stale;

  const askUnsaved = (title, label, action) => {
    if (!dirty) {
      action();
      return;
    }
    setConfirm({
      title,
      text: 'Die aktuelle Trajektorie hat ungespeicherte Posen. Sie gehen verloren.',
      label,
      color: 'warning',
      run: action,
    });
  };

  const handleSave = () => run('save', () => saveTrajectory(fileName), async (result) => {
    if (result.exists && !result.saved) {
      setConfirm({
        title: 'Datei überschreiben?',
        text: `${result.name} gibt es schon.`,
        label: 'Überschreiben',
        color: 'warning',
        run: () => run('save', () => saveTrajectory(fileName, true), refreshFiles),
      });
      return;
    }
    onNotify(`Gespeichert: ${result.name}`);
    await refreshFiles();
  });

  const handleLoad = () => askUnsaved('Andere Trajektorie laden?', 'Laden', () => (
    run('load', () => loadTrajectory(selectedFile))
  ));

  const handleNew = () => askUnsaved('Neue Trajektorie?', 'Verwerfen', () => run('new', clearPoses));

  const startWithPhotos = () => run('start', () => (
    startReplay(rangeStart, rangeEnd, true, selectionLabels(objects))
  ));

  const handleStartPhotos = () => {
    if (objects.selected.length) {
      startWithPhotos();
      return;
    }
    setConfirm({
      title: 'Keine Objekte gewählt',
      text: 'Die metadata.json im neuen Aufnahmeordner bekommt eine leere Objektliste.',
      label: 'Trotzdem starten',
      color: 'warning',
      run: startWithPhotos,
    });
  };
  const objectLabels = sortedLabels(objects.selected);

  const numberField = (label, value, setValue) => (
    <TextField
      label={label}
      type="number"
      size="small"
      value={value}
      disabled={running || poseCount === 0}
      inputProps={{ min: 0, max: Math.max(0, poseCount - 1), step: 1 }}
      onChange={(e) => {
        const parsed = Number.parseInt(e.target.value, 10);
        setValue(Number.isNaN(parsed) ? 0 : parsed);
      }}
      sx={{ flex: 1 }}
    />
  );

  const tcp = state?.tcp;
  // Run folders are named <YYYYmmdd_HHMMSS>_<trajectory stem>.
  const overlayRunStem = overlay.run.replace(/^\d{8}_\d{6}_/, '');
  const overlayTrajectoryOk = !!trajName && overlayRunStem === trajName.replace(/\.json$/, '');
  const progress = replay.total ? (100 * replay.current) / replay.total : 0;

  return (
    <Grid container spacing={2} sx={{ height: { md: '100%' } }}>
      <Grid item xs={12} md={7} sx={{ display: 'flex', flexDirection: 'column', gap: 1, height: { md: '100%' } }}>
        <Stack direction="row" spacing={1} alignItems="center">
          <FormControl size="small" sx={{ minWidth: 260 }}>
            <InputLabel id="calib-camera">Kamera</InputLabel>
            <Select
              labelId="calib-camera"
              label="Kamera"
              value={cameras.some((c) => c.name === camera) ? camera : ''}
              onChange={(e) => setCamera(e.target.value)}
            >
              {cameras.map((c) => <MenuItem key={c.name} value={c.name}>{c.name}</MenuItem>)}
            </Select>
          </FormControl>
          <Box sx={{ flex: 1 }} />
          <Typography variant="body2" color="text.secondary">
            {tcp
              ? `TCP (base): x ${tcp.x.toFixed(3)}  y ${tcp.y.toFixed(3)}  z ${tcp.z.toFixed(3)} m`
              : 'TCP: keine TF-Daten'}
          </Typography>
        </Stack>
        <CaptureOverlayControls
          value={overlay}
          onChange={setOverlay}
          trajName={trajName}
          onNotify={onNotify}
        />
        {overlay.on && overlay.run && (
          <Stack direction="row" alignItems="center" sx={{ gap: 1, flexWrap: 'wrap' }}>
            <Typography variant="caption" color="text.secondary">
              Deckt sich nur, wenn der Arm an der Pose des Fotos steht: „Nur fahren“ mit
              Start = Ende = {overlay.index}.
            </Typography>
            {overlayTrajectoryOk && overlay.index < poseCount && (
              <Button
                size="small"
                disabled={running}
                onClick={() => {
                  setRangeStart(overlay.index);
                  setRangeEnd(overlay.index);
                }}
              >
                Bereich auf {overlay.index} setzen
              </Button>
            )}
            {!overlayTrajectoryOk && (
              <Typography variant="caption" color="warning.main">
                {trajName
                  ? `Das Foto stammt aus „${overlayRunStem}“, geladen ist ${trajName} - dort ist Pose ${overlay.index} eine andere.`
                  : `Zum Hinfahren erst die Trajektorie „${overlayRunStem}“ laden.`}
              </Typography>
            )}
          </Stack>
        )}
        <CalibStream name={camera} stale={streamStale} overlay={overlayImage(overlay)} />
      </Grid>

      {/* Side by side (md+), the controls scroll on their own, so the camera stays in view however
          far down they go. Stacked (xs/sm), the page scrolls as before. */}
      <Grid item xs={12} md={5} sx={{ height: { md: '100%' }, overflowY: { md: 'auto' } }}>
        <Stack spacing={2}>
          <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
            <ReadyChip label="Arm (/move_joints)" ok={ready.move} />
            <ReadyChip label="Foto (Snapshot)" ok={ready.snapshot} />
            <ReadyChip label="Freedrive-Dienst" ok={ready.freedrive} />
            <ReadyChip label="Gelenkdaten" ok={ready.joints} />
          </Stack>

          <Section title="Trajektorie aufnehmen">
            <Stack direction="row" spacing={1} alignItems="center">
              <Button
                variant="contained"
                color={freedriveOn ? 'error' : 'success'}
                disabled={running || !ready.freedrive || !!busy || !!state?.freedrive?.busy}
                onClick={() => run('freedrive', () => setFreedrive(!freedriveOn))}
                sx={{ flex: 1 }}
              >
                {freedriveOn ? 'Freedrive AUS' : 'Freedrive AN'}
              </Button>
              <Button
                variant="outlined"
                disabled={running || !ready.joints || !!busy}
                onClick={() => run('pose', recordPose)}
                sx={{ flex: 1 }}
              >
                Pose speichern
              </Button>
              <Chip label={`Posen: ${poseCount}`} />
            </Stack>
            <Stack direction="row" spacing={1}>
              <TextField
                label="Dateiname"
                size="small"
                value={fileName}
                onChange={(e) => setFileName(e.target.value)}
                InputProps={{ endAdornment: <Typography color="text.secondary">.json</Typography> }}
                sx={{ flex: 1 }}
              />
              <Button variant="outlined" disabled={!poseCount || !!busy} onClick={handleSave}>Speichern</Button>
              <Button disabled={running || !!busy || (!poseCount && !trajName)} onClick={handleNew}>Neu</Button>
            </Stack>
            <Typography variant="caption" color="text.secondary">
              {trajName ? `Aktuell: ${trajName}${dirty ? ' (geändert)' : ''}` : dirty ? 'Ungespeicherte Trajektorie' : 'Keine Trajektorie'}
            </Typography>
          </Section>

          <Section title="Trajektorie abfahren">
            <Stack direction="row" spacing={1}>
              <FormControl size="small" sx={{ flex: 1 }}>
                <InputLabel id="calib-file">Trajektorie</InputLabel>
                <Select
                  labelId="calib-file"
                  label="Trajektorie"
                  value={files.some((f) => f.name === selectedFile) ? selectedFile : ''}
                  onOpen={refreshFiles}
                  onChange={(e) => setSelectedFile(e.target.value)}
                >
                  {files.map((f) => (
                    <MenuItem key={f.name} value={f.name} disabled={!!f.error}>
                      {f.name} {f.error ? '— unlesbar' : `(${f.poses} Posen)`}
                    </MenuItem>
                  ))}
                </Select>
              </FormControl>
              <Button variant="outlined" disabled={running || !selectedFile || !!busy} onClick={handleLoad}>Laden</Button>
            </Stack>

            <Typography variant="body2" sx={{ fontWeight: 600 }}>Abzufahrender Bereich</Typography>
            <Stack direction="row" spacing={1}>
              {numberField('Startindex', rangeStart, setRangeStart)}
              {numberField('Endindex (inklusive)', rangeEnd, setRangeEnd)}
            </Stack>
            {poseCount > 0 && (
              rangeValid ? (
                <Typography variant="caption" color="text.secondary">
                  Es werden die Indizes {rangeStart} bis {rangeEnd} abgefahren ({rangeEnd - rangeStart + 1} Posen).
                  {' '}Für eine einzelne Pose Start = Ende setzen.
                </Typography>
              ) : (
                <Alert severity="warning" sx={{ py: 0 }}>
                  Start und Ende müssen zwischen 0 und {poseCount - 1} liegen, der Start nicht hinter dem Ende.
                </Alert>
              )
            )}

            <Stack direction="row" spacing={1} alignItems="center">
              <Button variant="outlined" onClick={() => setPickerOpen(true)} sx={{ flexShrink: 0 }}>
                Objekte wählen …
              </Button>
              <Typography
                variant="body2"
                color={objectLabels.length ? 'text.primary' : 'warning.main'}
                sx={{ minWidth: 0 }}
              >
                {objectLabels.length
                  ? `${objectLabels.length} Objekte: ${objectLabels.slice(0, 8).join(', ')}${objectLabels.length > 8 ? ' …' : ''}`
                  : 'Keine Objekte gewählt'}
              </Typography>
            </Stack>
            <Typography variant="caption" color="text.secondary">
              „Start + Fotos“ schreibt die Auswahl als metadata.json in den neuen Ordner unter captures/.
            </Typography>

            <Stack direction="row" spacing={1}>
              <Button
                variant="contained"
                disabled={running || !rangeValid || !canDrive || !!busy}
                onClick={handleStartPhotos}
                sx={{ flex: 1 }}
              >
                Start + Fotos
              </Button>
              <Button
                variant="contained"
                color="secondary"
                disabled={running || !rangeValid || !canMove || !!busy}
                onClick={() => run('drive', () => startReplay(rangeStart, rangeEnd, false))}
                sx={{ flex: 1 }}
              >
                Nur fahren
              </Button>
            </Stack>
            <Stack direction="row" spacing={1}>
              <Button
                variant="outlined"
                disabled={!paused || !canResume || !!busy}
                onClick={() => run('resume', resumeReplay)}
                sx={{ flex: 1 }}
              >
                {paused && replay.next_index != null ? `Fortsetzen ab ${replay.next_index}` : 'Fortsetzen'}
              </Button>
              <Button
                variant="outlined"
                color="warning"
                disabled={!replayRunning || !!busy}
                onClick={() => run('pause', pauseReplay)}
                sx={{ flex: 1 }}
              >
                Pause
              </Button>
            </Stack>
            {freedriveOn && <Alert severity="info" sx={{ py: 0 }}>Zum Abfahren erst Freedrive ausschalten.</Alert>}
            {halted && <Alert severity="error" sx={{ py: 0 }}>Gestoppt — oben rechts „Weiter“, dann hier „Fortsetzen“.</Alert>}

            <Box>
              <LinearProgress variant="determinate" value={progress} sx={{ height: 8, borderRadius: 1 }} />
              <Typography variant="caption" color="text.secondary">
                {replay.total ? `Fortschritt: ${replay.current}/${replay.total}` : 'Fortschritt: –'}
                {replay.message ? ` — ${replay.message}` : ''}
              </Typography>
            </Box>
            {replay.run_dir && (
              <Typography variant="caption" color="text.secondary" sx={{ wordBreak: 'break-all' }}>
                Ordner: {replay.run_dir}
              </Typography>
            )}
          </Section>

          {status?.features?.registration && (
            // Re-reads the capture list whenever a replay starts or ends, so a new folder is there.
            <RegistrationPanel onNotify={onNotify} refreshKey={`${replay.run_dir}|${replay.state}`} />
          )}

          <GraspPanel
            state={state}
            canMove={canMove && !!ready.joints}
            halted={halted}
            onNotify={onNotify}
            onState={setState}
            onRobotStop={onRobotStop}
          />

          <Divider />
          <Typography variant="body2" sx={{ bgcolor: 'grey.800', color: 'common.white', px: 1.5, py: 0.75, borderRadius: 1 }}>
            Status: {state ? (state.message || 'Bereit') : 'Keine Verbindung zum Backend'}
          </Typography>
        </Stack>
      </Grid>

      <ObjectPickerDialog
        open={pickerOpen}
        value={objects}
        onChange={setObjects}
        onClose={() => setPickerOpen(false)}
        onNotify={onNotify}
      />

      <ConfirmDialog
        open={!!confirm}
        title={confirm?.title}
        confirmLabel={confirm?.label}
        confirmColor={confirm?.color}
        onCancel={() => setConfirm(null)}
        onConfirm={() => {
          const action = confirm?.run;
          setConfirm(null);
          if (action) action();
        }}
      >
        {confirm?.text}
      </ConfirmDialog>
    </Grid>
  );
}
