import React, { useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Checkbox,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  FormControlLabel,
  Stack,
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableRow,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import FileDownloadIcon from '@mui/icons-material/FileDownload';
import { exportPendant } from '../../api/graspsim';
import { copyGraspsToCapture } from '../../api/registrierung';
import { errorMessage } from '../../api/client';

function download(name, text, type) {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = document.createElement('a');
  a.href = url;
  a.download = name;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

const basename = (path) => path.split('/').pop();
// An export of a registered scene (registration's write_real_scene): it belongs to a capture,
// captures/<run>/, where the JSON is saved instead of downloaded.
const isRealScene = (path) => /\/real_scenes\/scene_\d+\//.test(path || '');

// The pendant TCP last used with a setup - only a convenience of this browser.
const tcpKey = (setup) => `graspit.pendantTcpMm.${setup || ''}`;
function storedTcp(setup) {
  try {
    return window.localStorage.getItem(tcpKey(setup)) ?? '';
  } catch {
    return '';
  }
}
function storeTcp(setup, value) {
  try {
    if (value === '') window.localStorage.removeItem(tcpKey(setup));
    else window.localStorage.setItem(tcpKey(setup), value);
  } catch {
    // private window, blocked storage: the field just starts empty next time
  }
}
// "Höhe aus der Sim" and its extra millimetres - also only this browser's convenience. On unless
// switched off: the registration puts the objects a few millimetres too low (pendant_export.py).
const SIM_HEIGHT_KEY = 'graspit.pendantSimHeight';
const SIM_HEIGHT_DEFAULT = { on: true, extraMm: '2' };
function storedSimHeight() {
  try {
    const value = JSON.parse(window.localStorage.getItem(SIM_HEIGHT_KEY));
    if (value && typeof value.on === 'boolean' && typeof value.extraMm === 'string') return value;
  } catch {
    // nothing stored, or not readable: the default
  }
  return SIM_HEIGHT_DEFAULT;
}
function storeSimHeight(value) {
  try {
    window.localStorage.setItem(SIM_HEIGHT_KEY, JSON.stringify(value));
  } catch {
    // as storeTcp
  }
}
const SIM_HEIGHT_RANGE = [-20, 50];
const SIM_HEIGHT_HELP = 'Die Registrierung legt die Objekte einige Millimeter zu tief (die Tiefe der '
  + 'Flanschkamera misst zu weit). Damit bekommt jeder Griff seine Höhe über dem Tisch aus der Simulation, '
  + 'wo das Objekt auf dem Tisch liegt, plus den Zuschlag; der echte Tisch gilt als Basisebene des Roboters. '
  + 'x, y und Drehung bleiben die der Registrierung. Zuschlag 2 mm: die echten Fingerspitzen reichen gut '
  + '2 mm weiter unter den TCP als in der Simulation.';
const number = (value, digits = 1) => Number(value).toLocaleString('de-DE', { maximumFractionDigits: digits });

function ExportDialog({ scene, values, onClose }) {
  const [perObject, setPerObject] = useState(5);
  const [allTests, setAllTests] = useState(true);
  const [tcpMm, setTcpMm] = useState(() => storedTcp(values.setup));
  const [simHeight, setSimHeight] = useState(storedSimHeight);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const [result, setResult] = useState(null);
  // Saving the JSON into the capture: { busy } | { run, name } | { error }
  const [saved, setSaved] = useState(null);
  const count = Number(perObject);
  const tcp = String(tcpMm).trim().replace(',', '.');
  const tcpValid = tcp === '' || (Number(tcp) >= 50 && Number(tcp) <= 400);
  const extra = String(simHeight.extraMm).trim().replace(',', '.');
  const extraValid = !simHeight.on || (extra !== '' && Number(extra) >= SIM_HEIGHT_RANGE[0]
    && Number(extra) <= SIM_HEIGHT_RANGE[1]);
  const valid = Number.isInteger(count) && count >= 1 && count <= 100 && tcpValid && extraValid;
  const changeSimHeight = (change) => {
    const next = { ...simHeight, ...change };
    setSimHeight(next);
    storeSimHeight(next);
  };

  const run = async () => {
    setBusy(true);
    setError('');
    setSaved(null);
    try {
      setResult(await exportPendant({
        options: values,
        scene: scene.path,
        perObject: count,
        allTests,
        tcpMm: tcp === '' ? '' : Number(tcp),
        simHeightMm: simHeight.on ? Number(extra) : null,
      }));
      storeTcp(values.setup, tcp);
    } catch (e) {
      setResult(null);
      setError(errorMessage(e, 'Export fehlgeschlagen'));
    } finally {
      setBusy(false);
    }
  };

  const data = result?.data;
  const total = data ? data.objects.reduce((sum, o) => sum + o.grasps.length, 0) : 0;
  const fromSim = data?.height_from_sim;
  const lifts = fromSim ? data.objects.flatMap((o) => o.grasps.map((g) => g.lifted_mm)) : [];
  const [jsonFile, csvFile] = result ? result.files.map(basename) : [];
  const toCapture = result && isRealScene(result.files[0]);

  const saveToCapture = async () => {
    setSaved({ busy: true });
    try {
      setSaved(await copyGraspsToCapture(result.files[0]));
    } catch (e) {
      setSaved({ error: errorMessage(e, 'Speichern in der Aufnahme fehlgeschlagen') });
    }
  };

  return (
    <Dialog open onClose={onClose} maxWidth="lg" fullWidth>
      <DialogTitle>
        Pendant-Export
        <Typography component="span" color="text.secondary" sx={{ ml: 1 }}>– {scene.name}</Typography>
      </DialogTitle>
      <DialogContent dividers>
        <Stack spacing={2}>
          <Typography variant="body2" color="text.secondary">
            Die besten Griffe jedes Objekts aus GraspSims Ergebnis ({scene.results?.dataset}) in den Koordinaten der
            UR-Steuerung („Base“ am Pendant). Die Umrechnung läuft über die Registrierung der echten Objekte
            (registration_poses.yaml neben der scene.yaml): T_base = Trans(−T_center) · T_pre · T_sim⁻¹ · T_Griff.
            Beste zuerst: alle Tests bestanden, dann wenig Schlupf.
          </Typography>
          <Box sx={{ display: 'flex', gap: 2, alignItems: 'center', flexWrap: 'wrap' }}>
            <TextField
              size="small"
              type="number"
              label="Griffe je Objekt"
              value={perObject}
              onChange={(e) => setPerObject(e.target.value)}
              error={!valid}
              inputProps={{ min: 1, max: 100 }}
              sx={{ width: 150 }}
            />
            <TextField
              size="small"
              label="Pendant-TCP z (mm)"
              placeholder="leer = TCP des Setups"
              value={tcpMm}
              onChange={(e) => setTcpMm(e.target.value)}
              error={!tcpValid}
              helperText="Flansch bis Fingerspitze − 6,75 mm (Standardfinger)"
              sx={{ width: 260 }}
            />
            <FormControlLabel
              control={<Checkbox checked={allTests} onChange={(e) => setAllTests(e.target.checked)} />}
              label="Nur Griffe, die alle Tests bestanden haben"
            />
            <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
              <Tooltip title={SIM_HEIGHT_HELP}>
                <FormControlLabel
                  control={(
                    <Checkbox
                      checked={simHeight.on}
                      onChange={(e) => changeSimHeight({ on: e.target.checked })}
                    />
                  )}
                  label="Höhe aus der Sim"
                  sx={{ mr: 0 }}
                />
              </Tooltip>
              <TextField
                size="small"
                label="Zuschlag (mm)"
                value={simHeight.extraMm}
                onChange={(e) => changeSimHeight({ extraMm: e.target.value })}
                disabled={!simHeight.on}
                error={!extraValid}
                sx={{ width: 120 }}
              />
            </Box>
            <Button variant="contained" onClick={run} disabled={busy || !valid}>
              {busy ? <CircularProgress size={20} /> : 'Exportieren'}
            </Button>
          </Box>
          {error && <Alert severity="error">{error}</Alert>}
          {saved?.error && <Alert severity="error">{saved.error}</Alert>}
          {saved?.run && (
            <Alert severity="success">
              JSON gespeichert in der Aufnahme <code>{saved.run}</code> – unter
              „Greifpose anfahren (ohne Greifen)“ als <code>{saved.name}</code> wählbar.
            </Alert>
          )}
          {data?.warnings?.map((w) => <Alert key={w} severity="warning">{w}</Alert>)}
          {data && (
            <>
              <Typography variant="body2">
                {total} Griffe · Tests: {data.tests.join(', ')} · Pendant-TCP: <code>{data.tcp_p}</code>
                {data.tcp_given
                  ? ` (eingegeben; in der Simulation ${number(data.tcp_offset_sim[2] * 1000, 2)} mm)`
                  : ' (aus dem Setup)'}
                {' '}– die TCP-Posen hängen nicht davon ab, die Flansch-Posen (TCP 0) schon
                {' '}· gespeichert: {result.files.map(basename).join(', ')}
              </Typography>
              <Typography variant="body2">
                {fromSim
                  ? `Höhe aus der Sim (Zuschlag ${number(fromSim.extra_mm)} mm): `
                    + (lifts.length
                      ? `gegenüber der Registrierung angehoben um ${number(Math.min(...lifts))} bis `
                        + `${number(Math.max(...lifts))} mm`
                      : 'keine Griffe')
                  : 'Höhe aus der Registrierung'}
              </Typography>
              <Table size="small">
                <TableHead>
                  <TableRow>
                    <TableCell>Objekt</TableCell>
                    <TableCell align="right">Rang</TableCell>
                    <TableCell align="right">Tests</TableCell>
                    <TableCell align="right">Schlupf</TableCell>
                    {fromSim && <TableCell align="right">Angehoben</TableCell>}
                    <TableCell>TCP-Pose p[x, y, z, rx, ry, rz] (m, rad)</TableCell>
                  </TableRow>
                </TableHead>
                <TableBody>
                  {data.objects.map((obj) => (obj.grasps.length ? obj.grasps.map((g) => (
                    <TableRow key={`${obj.name}-${g.rank}`}>
                      <TableCell>{g.rank === 1 ? obj.name : ''}</TableCell>
                      <TableCell align="right">{g.rank}</TableCell>
                      <TableCell align="right">{g.tests_passed}/{data.tests.length}</TableCell>
                      <TableCell align="right" sx={{ whiteSpace: 'nowrap' }}>
                        <Tooltip title={data.slip_from === 'lift'
                          ? `In den Tests ab Beginn des Hebens · beim Schließen ${number(g.closing_slip_mm)} mm · ${number(g.closing_slip_deg)}°`
                          : 'Ab Beginn des Schließens, das Schließen eingeschlossen (Dataset vor dem 03.12.2026)'}
                        >
                          <span>{number(g.slip_mm)} mm · {number(g.slip_deg)}°</span>
                        </Tooltip>
                      </TableCell>
                      {fromSim && (
                        <TableCell align="right" sx={{ whiteSpace: 'nowrap' }}>
                          <Tooltip title={`z der Registrierung: ${number(g.registered_z_mm)} mm`}>
                            <span>{number(g.lifted_mm)} mm</span>
                          </Tooltip>
                        </TableCell>
                      )}
                      <TableCell sx={{ fontFamily: 'monospace', fontSize: 12, wordBreak: 'break-all' }}>
                        <Tooltip title={`Flansch: ${g.flange_p}${g.sim_reached ? ` · in der Simulation erreicht auf ${number(g.sim_reached.mm)} mm / ${number(g.sim_reached.deg)}°` : ''}`}>
                          <span>{g.tcp_p}</span>
                        </Tooltip>
                      </TableCell>
                    </TableRow>
                  )) : (
                    <TableRow key={obj.name}>
                      <TableCell>{obj.name}</TableCell>
                      <TableCell colSpan={fromSim ? 5 : 4} sx={{ color: 'text.secondary' }}>
                        {obj.problem || 'kein Griff, der die Bedingung erfüllt'}
                      </TableCell>
                    </TableRow>
                  )))}
                </TableBody>
              </Table>
            </>
          )}
        </Stack>
      </DialogContent>
      <DialogActions>
        {result && (
          <>
            {toCapture ? (
              <Tooltip title="In den Ordner der Aufnahme, die als diese Szene registriert wurde (registrierung/calib_data/captures/<Aufnahme>/)">
                <span>
                  <Button onClick={saveToCapture} disabled={!!saved?.busy}>
                    {saved?.busy ? <CircularProgress size={20} /> : 'JSON in Aufnahme speichern'}
                  </Button>
                </span>
              </Tooltip>
            ) : (
              <Button onClick={() => download(jsonFile, `${JSON.stringify(data, null, 2)}\n`, 'application/json')}>
                JSON herunterladen
              </Button>
            )}
            <Button onClick={() => download(csvFile, result.csv, 'text/csv')}>CSV herunterladen</Button>
          </>
        )}
        <Button onClick={onClose}>Schließen</Button>
      </DialogActions>
    </Dialog>
  );
}

/**
 * In the scene bar: the selected scene's best grasps in the UR controller's coordinates
 * (graspsim's pendant_export.py) - for the form's setup and test set, where GraspSim has results.
 */
export default function PendantExportButton({ scene, values }) {
  const [open, setOpen] = useState(false);
  const ready = !!scene?.results;
  return (
    <>
      <Tooltip title={ready
        ? 'Die besten Griffe dieser Szene in Pendant-Koordinaten (UR-Base) exportieren'
        : 'Erst GraspSim-Ergebnisse für diese Szene mit diesem Setup und Testsatz'}
      >
        <span>
          <Button
            size="small"
            variant="outlined"
            startIcon={<FileDownloadIcon />}
            disabled={!ready}
            onClick={() => setOpen(true)}
          >
            Pendant-Export
          </Button>
        </span>
      </Tooltip>
      {open && scene && <ExportDialog scene={scene} values={values} onClose={() => setOpen(false)} />}
    </>
  );
}
