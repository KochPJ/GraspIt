import React, { useEffect, useState } from 'react';
import {
  Box,
  Button,
  FormControl,
  FormControlLabel,
  InputLabel,
  MenuItem,
  Select,
  Stack,
  Switch,
  TextField,
  Typography,
} from '@mui/material';
import { getGraspFiles, getGrasps } from '../../api/registrierung';

// The task dialog's "Vordefinierte Greifposen": a grasp file - GraspSim's pendant export of a
// registered scene (real_scenes/...), or one under calib_data - plus the TCP and the safety
// height, stored in the task as grasp_run { file, clearance_m, tcp }. With it, "Aufnahme starten"
// runs calib_api's /grasps/record: every object's rank-1 grasp, one bag per object.
//
// The fields work as in the calibration tab's grasp panel. Untouched, tcp is null and the file's
// flange poses are driven to as they are; edited, the file's TCP pose is driven to with this TCP.
// A new task starts from the TCP the calibration tab remembers in this browser - the one the grasps
// were tried with there.

const DEG = Math.PI / 180;
const MIN_TCP_MM = 50;
const MAX_TCP_MM = 350;
const DEFAULT_CLEARANCE_CM = 10;
const MIN_CLEARANCE_CM = 2;
const MAX_CLEARANCE_CM = 30;
const PICK_RANK = 1;
// The calibration tab's own key (GraspPanel.jsx): { zMm, rzDeg }.
const CALIB_TCP_STORAGE_KEY = 'calib.grasp.tcp';

const readCalibTcp = () => {
  try {
    const value = JSON.parse(window.localStorage.getItem(CALIB_TCP_STORAGE_KEY));
    return value && Number.isFinite(value.zMm) && Number.isFinite(value.rzDeg) ? value : null;
  } catch {
    return null;
  }
};

const numberOr = (text, fallback) => {
  const parsed = Number.parseFloat(text);
  return Number.isNaN(parsed) ? fallback : parsed;
};

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;

// GraspSim's exports as "scene_0 · ur5_real_scene2 · test-config_max50" (from
// real_scenes/scene_0/setups/ur5_real_scene2/pendant_dataset.test-config_max50.json); others as
// they are named.
const fileLabel = (name) => {
  const m = /^real_scenes\/([^/]+)\/setups\/([^/]+)\/pendant_dataset\.?(.*)\.json$/.exec(name);
  return m ? [m[1], m[2], m[3] || 'Standard'].join(' · ') : name;
};

// Reports { valid, graspRun } through onChange: graspRun is null while switched off.
export default function GraspRunSection({ open, initial, onChange }) {
  const [enabled, setEnabled] = useState(false);
  const [files, setFiles] = useState([]);
  const [file, setFile] = useState('');
  const [data, setData] = useState(null);
  const [loadError, setLoadError] = useState('');
  const [tcpOverride, setTcpOverride] = useState(null);
  const [clearanceCm, setClearanceCm] = useState(DEFAULT_CLEARANCE_CM);

  // Re-seeded on every opening, like the rest of the dialog.
  useEffect(() => {
    if (!open) return;
    setEnabled(!!initial);
    setFile(initial?.file || '');
    setTcpOverride(initial
      ? (initial.tcp ? { zMm: initial.tcp[2] * 1000, rzDeg: initial.tcp[5] / DEG } : null)
      : readCalibTcp());
    setClearanceCm(initial ? Number((initial.clearance_m * 100).toFixed(1)) : DEFAULT_CLEARANCE_CM);
    getGraspFiles()
      .then(setFiles)
      .catch((e) => setLoadError(errorText(e, 'Greifposen-Dateien konnten nicht gelesen werden')));
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  // Switched on without a file: the newest readable one.
  useEffect(() => {
    if (enabled && !file) {
      const first = files.find((f) => !f.error);
      if (first) setFile(first.name);
    }
  }, [enabled, file, files]);

  useEffect(() => {
    setData(null);
    setLoadError('');
    if (!enabled || !file) return undefined;
    let cancelled = false;
    getGrasps(file)
      .then((result) => { if (!cancelled) setData(result); })
      .catch((e) => {
        if (!cancelled) setLoadError(errorText(e, 'Greifposen konnten nicht geladen werden'));
      });
    return () => { cancelled = true; };
  }, [enabled, file]);

  const objects = data?.objects ?? [];
  const picked = objects.filter((o) => o.grasps.some((g) => g.rank === PICK_RANK));
  const skipped = objects.filter((o) => !o.grasps.some((g) => g.rank === PICK_RANK));
  const fileTcp = data?.tcp?.length === 6 ? data.tcp : null;
  const fileZMm = fileTcp ? fileTcp[2] * 1000 : null;
  const fileRzDeg = fileTcp ? fileTcp[5] / DEG : null;
  const zMm = tcpOverride?.zMm ?? fileZMm;
  const rzDeg = tcpOverride?.rzDeg ?? fileRzDeg;
  const tcpValid = !tcpOverride || (tcpOverride.zMm >= MIN_TCP_MM && tcpOverride.zMm <= MAX_TCP_MM
    && Math.abs(tcpOverride.rzDeg) <= 360);
  const clearanceValid = clearanceCm >= MIN_CLEARANCE_CM && clearanceCm <= MAX_CLEARANCE_CM;
  const valid = !enabled || (!!data && picked.length > 0 && tcpValid && clearanceValid);

  useEffect(() => {
    if (!enabled) {
      onChange({ valid: true, graspRun: null });
      return;
    }
    onChange({
      valid,
      graspRun: valid ? {
        file,
        clearance_m: clearanceCm / 100,
        // x, y, rx, ry stay what the file says, as in the calibration tab.
        tcp: tcpOverride ? [
          fileTcp?.[0] ?? 0, fileTcp?.[1] ?? 0, tcpOverride.zMm / 1000,
          fileTcp?.[3] ?? 0, fileTcp?.[4] ?? 0, tcpOverride.rzDeg * DEG,
        ] : null,
      } : null,
    });
    // fileTcp is derived from data, which is in the list.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [enabled, valid, file, data, tcpOverride, clearanceCm]);

  return (
    <Box>
      <Typography variant="subtitle2" color="text.secondary" sx={{ mb: 0.5 }}>
        Vordefinierte Greifposen
      </Typography>
      <FormControlLabel
        control={<Switch checked={enabled} onChange={(e) => setEnabled(e.target.checked)} />}
        label="„Aufnahme starten“ fährt die Greifposen ab"
      />
      {!enabled && (
        <Typography variant="caption" color="text.secondary" sx={{ display: 'block' }}>
          Aus: „Aufnahme starten“ nimmt nur auf, der Arm bewegt sich nicht.
        </Typography>
      )}
      {enabled && (
        <Stack spacing={1.5} sx={{ mt: 1 }}>
          <FormControl size="small">
            <InputLabel id="task-grasp-file">Greifposen-Datei</InputLabel>
            <Select
              labelId="task-grasp-file"
              label="Greifposen-Datei"
              value={files.some((f) => f.name === file) ? file : ''}
              onChange={(e) => setFile(e.target.value)}
            >
              {files.map((f) => (
                <MenuItem key={f.name} value={f.name} disabled={!!f.error}>
                  {f.source === 'graspsim' ? 'GraspSim: ' : ''}
                  {fileLabel(f.name)} {f.error ? '- unlesbar' : `(${f.objects} Objekte)`}
                </MenuItem>
              ))}
            </Select>
          </FormControl>
          {!files.length && !loadError && (
            <Typography variant="caption" color="error">
              Keine Greifposen-Datei gefunden: auf der GraspSim-Seite für eine registrierte Szene
              „Pendant-Export“ ausführen (oder pendant_dataset*.json unter calib_data ablegen).
            </Typography>
          )}
          {loadError && <Typography variant="caption" color="error">{loadError}</Typography>}
          {data && (
            <Typography variant="caption" color={picked.length ? 'text.secondary' : 'error'}>
              {picked.length} von {objects.length} Objekten haben Rang {PICK_RANK}
              {picked.length ? `: ${picked.map((o) => o.name).join(', ')}` : ''}.
              {skipped.length ? ` Ohne Rang ${PICK_RANK} (übersprungen): ${skipped.map((o) => o.name).join(', ')}.` : ''}
            </Typography>
          )}

          <Stack direction="row" spacing={1} alignItems="flex-start">
            <TextField
              label="TCP z (mm)"
              type="number"
              size="small"
              value={zMm != null ? Number(zMm.toFixed(2)) : ''}
              error={!tcpValid}
              helperText={fileZMm != null ? `Datei: ${fileZMm.toFixed(2)} mm` : 'Datei: –'}
              inputProps={{ min: MIN_TCP_MM, max: MAX_TCP_MM, step: 0.25 }}
              onChange={(e) => setTcpOverride({ zMm: numberOr(e.target.value, 0), rzDeg: rzDeg ?? 0 })}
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
              onChange={(e) => setTcpOverride({ zMm: zMm ?? 0, rzDeg: numberOr(e.target.value, 0) })}
              sx={{ flex: 1 }}
            />
            <Button size="small" disabled={!tcpOverride} onClick={() => setTcpOverride(null)} sx={{ mt: 0.5 }}>
              Werte aus Datei
            </Button>
          </Stack>
          <Typography variant="caption" color={tcpOverride ? 'warning.main' : 'text.secondary'}>
            {tcpOverride
              ? 'Eigener TCP: der Greifpunkt der Datei wird mit diesem TCP angefahren.'
              : 'TCP aus der Datei: die Flanschposen der Datei werden unverändert angefahren.'}
          </Typography>

          <TextField
            label="Sicherheitshöhe (cm)"
            type="number"
            size="small"
            value={clearanceCm}
            error={!clearanceValid}
            helperText={`über der höchsten Greifpose der Datei, ${MIN_CLEARANCE_CM}–${MAX_CLEARANCE_CM} cm`}
            inputProps={{ min: MIN_CLEARANCE_CM, max: MAX_CLEARANCE_CM, step: 1 }}
            onChange={(e) => setClearanceCm(numberOr(e.target.value, 0))}
            sx={{ width: 260 }}
          />

          <Typography variant="caption" color="text.secondary">
            Pro Objekt (Rang {PICK_RANK}, Reihenfolge der Datei) eine Aufnahme: der Arm fährt auf
            der Sicherheitshöhe über das Objekt, dann startet die Aufnahme - senkrecht runter,
            greifen, senkrecht hoch, Aufnahme endet. Der Arm wartet, bis der Greifer geöffnet wird (Taste im Panel oder
            SpaceMouse) und das Objekt abgenommen ist; 3 s danach fährt er zum nächsten Objekt.
            Ein Fehlgriff wird markiert (Ordner bag_…_fehlgriff).
          </Typography>
        </Stack>
      )}
    </Box>
  );
}
