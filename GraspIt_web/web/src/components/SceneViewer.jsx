import React, { useEffect, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Card,
  Checkbox,
  CircularProgress,
  Divider,
  FormControlLabel,
  Slider,
  Stack,
  Switch,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import { errorMessage } from '../api/client';
import { getSceneGeometry, getSceneGrasps } from '../api/sampler';
import SceneRenderer from '../lib/sceneRenderer';
import { VIEWS, decodeBase64 } from '../lib/viewport';
import SceneSelector from './SceneSelector';
import ViewControls from './ViewControls';

// What sampler.py's --visualize_all draws: the first 10 grasps per object, simplified gripper.
// More Franka hands than that bury the objects they hold. A run switches to all of them, so each
// grasp shows up the moment it is found.
const DEFAULT_GRASP_LIMIT = 10;
const LIVE_POLL_MS = 1000;
const NO_GRASPS = { counts: {}, total: 0, source: null, available: false, reason: '' };
const GRIPPER_SHORT = { franka: 'Franka', hand_e: 'Hand-E' };

/**
 * The grasps of one scene for one gripper, drawn into the renderer as they come: all at once from
 * its grasps file, or - while the scene is being sampled - every second whatever the run found
 * since the last look. Asked again from scratch whenever the scene's status, its grasps file, the
 * gripper or the run changes.
 */
function useSceneGrasps(rendererRef, path, status, mtime, jobId, gripper) {
  const [info, setInfo] = useState(NO_GRASPS);
  const [error, setError] = useState('');

  useEffect(() => {
    if (!path) return undefined;
    const controller = new AbortController();
    let received = null;      // grasps drawn from `source`; null: the next answer replaces them all
    let source = null;
    let busy = false;
    const load = async () => {
      if (busy) return;
      busy = true;
      try {
        const data = await getSceneGrasps(path, received ?? 0, gripper, controller.signal);
        const renderer = rendererRef.current;
        if (!renderer) return;
        if (received !== null && data.from !== 0 && (data.source !== source || data.from !== received)) {
          received = null;      // out of step - the next poll fetches everything
          return;
        }
        if (received === null || data.from === 0) renderer.clearGrasps();
        renderer.addGrasps(Object.fromEntries(
          Object.entries(data.objects).map(([name, b64]) => [name, decodeBase64(b64, Float32Array)]),
        ));
        received = data.total;
        source = data.source;
        setInfo({
          counts: renderer.graspCounts(),
          total: data.total,
          source: data.source,
          available: data.available,
          reason: data.reason || '',
          maxTilt: data.max_tilt ?? null,
          meshDetail: data.mesh_detail ?? null,
          normalRadius: data.normal_radius ?? null,
          contactPoint: data.contact_point ?? null,
          maxGrasps: data.max_grasps ?? null,
          numContacts: data.num_contacts ?? null,
          fingertipGrip: data.fingertip_grip ?? null,
          contactSearch: data.contact_search ?? null,
        });
        setError('');
      } catch (e) {
        if (!controller.signal.aborted) setError(errorMessage(e, 'Griffe konnten nicht geladen werden'));
      } finally {
        busy = false;
      }
    };
    load();
    const id = status === 'running' ? setInterval(load, LIVE_POLL_MS) : null;
    return () => {
      controller.abort();
      if (id) clearInterval(id);
    };
  }, [rendererRef, path, status, mtime, jobId, gripper]);

  const clear = () => {
    rendererRef.current?.clearGrasps();
    setInfo(NO_GRASPS);
  };
  return { info, error, clear };
}

// Scenes a run ended without saving anything for: what is shown is what was there before it.
const ENDED_WITHOUT_SAVING = {
  cancelled: 'Abgebrochen',
  error: 'Mit Fehler abgebrochen (siehe Log)',
  skipped: 'Übersprungen (Tisch wird vom Sampler ausgelassen)',
};

function graspSummary({ info, error }, status, file) {
  if (error) return error;
  if (info.source === 'live') {
    return status === 'pending'
      ? 'Wartet auf einen freien Worker …'
      : `${info.total} Griffe bisher gefunden – neue erscheinen, sobald der Sampler sie findet.`;
  }
  if (info.source !== 'file') return '';
  const ended = ENDED_WITHOUT_SAVING[status];
  if (ended) {
    return info.available
      ? `${ended} – angezeigt: die ${info.total} Griffe von vorher (${file}).`
      : `${ended} – ${info.reason}`;
  }
  if (!info.available) return info.reason;
  // Sampled with --max_tilt below 180°: how far off straight down they may approach
  const tilt = info.maxTilt !== null && info.maxTilt < 180 ? ` · Anfahrt höchstens ${String(info.maxTilt).replace('.', ',')}° aus der Senkrechten` : '';
  const meshes = info.meshDetail === 'simplified' ? ' · auf vereinfachten Meshes gesampelt' : '';
  const normals = info.normalRadius > 0 ? ` · Normalen über ${String(info.normalRadius).replace('.', ',')} mm geglättet` : '';
  // Sampled with --contact_search focused: always with the exact second contact
  const contact = info.contactSearch === 'focused'
    ? ' · gezielt gesucht'
    : info.contactPoint === 'exact' ? ' · genauer zweiter Kontakt' : '';
  // Sampled with --max_grasps: at most that many per object (its sampling stopped there)
  const cap = info.maxGrasps > 0 ? ` · höchstens ${info.maxGrasps} pro Objekt` : '';
  // Sampled with --fingertip_grip: grasps moved back from the table allowed
  const tips = info.fingertipGrip > 0
    ? ` · Fingerspitzengriffe (mind. ${String(info.fingertipGrip).replace('.', ',')} mm zwischen den Fingern)`
    : '';
  return `${info.total} Griffe in ${file}${tilt}${meshes}${normals}${contact}${cap}${tips}.`;
}

/**
 * The selected scene in 3D, with its grasps. Left drag turns, right drag (or Shift + drag)
 * moves, the wheel zooms; the buttons above jump to fixed views.
 *
 * `runToken` changes when Start is pressed here: every gripper on screen goes at once, and the
 * view switches to showing all grasps, so the run's finds appear as they come in. Stopped, the
 * scenes it did not finish show their earlier grasps again, with the per-object count from before.
 */
export default function SceneViewer({
  scenes, selectedPath, onSelect, grippers, gripper, meshDetail = 'full', scenesError, jobId, runToken, runState,
}) {
  const containerRef = useRef(null);
  const rendererRef = useRef(null);
  const scene = scenes.find((s) => s.path === selectedPath) || null;

  const [geometry, setGeometry] = useState(null);
  const [geometryError, setGeometryError] = useState('');
  const [loading, setLoading] = useState(false);
  const [showGrasps, setShowGrasps] = useState(true);
  const [graspLimit, setGraspLimit] = useState(DEFAULT_GRASP_LIMIT);   // a number, or 'all'
  const [gripperModel, setGripperModel] = useState('custom');
  const [projection, setProjection] = useState('perspective');
  const [showAxes, setShowAxes] = useState(true);
  const [hidden, setHidden] = useState(() => new Set());
  const fittedOnce = useRef(false);
  const limitBeforeRun = useRef(null);

  useEffect(() => {
    const renderer = new SceneRenderer(containerRef.current);
    rendererRef.current = renderer;
    return () => {
      renderer.dispose();
      rendererRef.current = null;
    };
  }, []);

  const grasps = useSceneGrasps(rendererRef, selectedPath, scene?.status ?? null, scene?.grasps_mtime ?? null, jobId, gripper);
  // The form's gripper: its two models, its grasps file
  const gripperInfo = grippers?.[gripper] ?? null;
  const graspFile = gripperInfo?.grasps ?? 'grasps.hdf5';

  // Geometry: once per scene. The camera keeps the direction it looks from across scenes, so
  // stepping through them compares like with like; only the very first scene gets the iso view.
  useEffect(() => {
    setGeometry(null);
    setGeometryError('');
    rendererRef.current?.clearScene();
    if (!selectedPath) return undefined;
    const controller = new AbortController();
    setLoading(true);
    getSceneGeometry(selectedPath, controller.signal, meshDetail)
      .then((data) => {
        const renderer = rendererRef.current;
        renderer.setScene(data);
        renderer.fit(fittedOnce.current ? null : VIEWS.iso);
        fittedOnce.current = true;
        setHidden(new Set());
        setGeometry(data);
      })
      .catch((e) => {
        if (!controller.signal.aborted) setGeometryError(errorMessage(e, 'Szene konnte nicht geladen werden'));
      })
      .finally(() => {
        if (!controller.signal.aborted) setLoading(false);
      });
    return () => controller.abort();
  }, [selectedPath, meshDetail]);

  useEffect(() => {
    if (!runToken) return;
    grasps.clear();
    limitBeforeRun.current = graspLimit;
    setGraspLimit('all');
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [runToken]);

  // A stopped run hands back the view it found: the earlier grasps (see /api/scene/grasps), with
  // as many per object as were shown then. A finished run keeps showing all it found.
  useEffect(() => {
    if (runState === 'running' || limitBeforeRun.current === null) return;
    if (runState === 'stopped') setGraspLimit(limitBeforeRun.current);
    limitBeforeRun.current = null;
  }, [runState]);

  useEffect(() => {
    rendererRef.current?.setGripper(gripperInfo?.[gripperModel === 'custom' ? 'simple' : 'model'] ?? null);
  }, [gripperInfo, gripperModel]);
  useEffect(() => { rendererRef.current?.setGraspLimit(graspLimit === 'all' ? Infinity : graspLimit); }, [graspLimit]);
  useEffect(() => { rendererRef.current?.setGraspsVisible(showGrasps); }, [showGrasps]);
  useEffect(() => { rendererRef.current?.setProjection(projection); }, [projection]);
  useEffect(() => { rendererRef.current?.setAxesVisible(showAxes); }, [showAxes]);

  const toggleObject = (name) => {
    setHidden((current) => {
      const next = new Set(current);
      if (next.has(name)) next.delete(name); else next.add(name);
      rendererRef.current?.setObjectVisible(name, !next.has(name));
      return next;
    });
  };

  const { counts } = grasps.info;
  const maxGrasps = Math.max(0, ...Object.values(counts));
  const sliderValue = graspLimit === 'all' ? maxGrasps : Math.min(graspLimit, maxGrasps);
  const summary = graspSummary(grasps, scene?.status, graspFile);
  const copies = geometry?.objects.filter((o) => o.simplified) ?? [];
  const simplified = geometry?.objects.some((o) => o.faces_shown < o.faces_total)
    ? geometry.objects.reduce((sum, o) => ({ shown: sum.shown + o.faces_shown, total: sum.total + o.faces_total }), { shown: 0, total: 0 })
    : null;

  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column', minHeight: 0 }}>
      <Box sx={{ p: 1.5, pb: 1, display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 1.5 }}>
        <SceneSelector scenes={scenes} selectedPath={selectedPath} onSelect={onSelect} />
        <Box sx={{ flex: 1 }} />
        <ViewControls rendererRef={rendererRef} projection={projection} onProjectionChange={setProjection} />
      </Box>
      {scenesError && <Alert severity="warning" sx={{ mx: 1.5, mb: 1 }}>{scenesError}</Alert>}

      <Box sx={{ flex: 1, minHeight: 0, display: 'flex', flexDirection: { xs: 'column', md: 'row' } }}>
        <Box sx={{ position: 'relative', flex: 1, minHeight: 320 }}>
          <Box
            ref={containerRef}
            sx={{ position: 'absolute', inset: 0, cursor: 'grab', '&:active': { cursor: 'grabbing' } }}
          />
          {(loading || geometryError || !selectedPath) && (
            <Box sx={{
              position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center',
              pointerEvents: 'none', p: 3, textAlign: 'center',
            }}
            >
              {loading && <CircularProgress />}
              {!loading && geometryError && <Alert severity="error">{geometryError}</Alert>}
              {!loading && !geometryError && !selectedPath && (
                <Typography color="text.secondary">Keine Szene ausgewählt</Typography>
              )}
            </Box>
          )}
          <Typography
            variant="caption"
            color="text.secondary"
            sx={{ position: 'absolute', left: 8, bottom: 6, pointerEvents: 'none' }}
          >
            Linke Maustaste: drehen · Rechte Maustaste / Shift: verschieben · Mausrad: zoomen
          </Typography>
        </Box>

        <Box sx={{
          width: { xs: '100%', md: 280 }, borderLeft: { md: 1 }, borderTop: { xs: 1, md: 0 }, borderColor: 'divider',
          p: 1.5, overflow: 'auto', display: 'flex', flexDirection: 'column', gap: 1,
        }}
        >
          <Typography variant="subtitle2" color="text.secondary">Griffe</Typography>
          <FormControlLabel
            control={<Switch size="small" checked={showGrasps} onChange={(e) => setShowGrasps(e.target.checked)} />}
            label="Griffe anzeigen"
          />
          <Typography variant="caption" color={grasps.error ? 'error' : 'text.secondary'}>{summary}</Typography>
          <Box sx={{ px: 1 }}>
            <Typography variant="caption">
              Pro Objekt: {graspLimit === 'all' ? 'alle' : `${sliderValue} von`} max. {maxGrasps}
            </Typography>
            <Slider
              size="small"
              value={sliderValue}
              min={0}
              max={Math.max(1, maxGrasps)}
              disabled={!showGrasps || !maxGrasps}
              // Pulled to the end it means "all", and stays all while a run adds more.
              onChange={(_e, value) => setGraspLimit(value >= maxGrasps ? 'all' : value)}
            />
          </Box>
          <ToggleButtonGroup
            size="small"
            exclusive
            fullWidth
            value={gripperModel}
            onChange={(_e, value) => value && setGripperModel(value)}
            disabled={!showGrasps}
          >
            <ToggleButton value="custom">
              <Tooltip title="Das vereinfachte Zylinder-Modell (Gripper(custom=True)), mit dem sampler.py Ergebnisse zeichnet">
                <span>Vereinfacht</span>
              </Tooltip>
            </ToggleButton>
            <ToggleButton value="model">
              <Tooltip title={`${gripperInfo?.mesh?.split('/').pop() ?? ''} – das Modell, gegen das der Sampler auf Kollision prüft`}>
                <span>{GRIPPER_SHORT[gripper] ?? gripperInfo?.label ?? 'Greifer'}</span>
              </Tooltip>
            </ToggleButton>
          </ToggleButtonGroup>
          <Tooltip title="X rot, Y grün, Z blau - in der Ecke der Tischebene">
            <FormControlLabel
              control={<Switch size="small" checked={showAxes} onChange={(e) => setShowAxes(e.target.checked)} />}
              label="Achsen anzeigen"
            />
          </Tooltip>

          <Divider sx={{ my: 0.5 }} />
          <Typography variant="subtitle2" color="text.secondary">Objekte</Typography>
          {geometry?.table_name && (
            <Typography variant="caption" color="text.secondary">Tisch: {geometry.table_name}</Typography>
          )}
          {meshDetail === 'simplified' && geometry && (
            <Tooltip title={copies.length < geometry.objects.length
              ? 'Die übrigen Objekte haben (noch) keine vereinfachte Kopie: Ein Lauf legt sie für Meshes mit mehr als 50.000 Dreiecken an, kleinere bleiben, wie sie sind.'
              : 'Jedes Objekt mit seiner vereinfachten Kopie (<mesh>_simplified), wie der Sampler sie nimmt.'}
            >
              <Typography variant="caption" color="text.secondary">
                Vereinfachte Meshes: {copies.length} von {geometry.objects.length} Objekten
              </Typography>
            </Tooltip>
          )}
          {simplified && (
            <Tooltip title="Nur die Anzeige ist so vereinfacht - der Sampler rechnet mit den Meshes der Option „Objekt-Meshes“.">
              <Typography variant="caption" color="text.secondary">
                Anzeige vereinfacht: {simplified.shown.toLocaleString('de-DE')} von {simplified.total.toLocaleString('de-DE')} Dreiecken
              </Typography>
            </Tooltip>
          )}
          <Stack spacing={0}>
            {(geometry?.objects || []).map((obj) => (
              <FormControlLabel
                key={obj.name}
                sx={{ mr: 0 }}
                control={<Checkbox size="small" checked={!hidden.has(obj.name)} onChange={() => toggleObject(obj.name)} />}
                label={(
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                    <Box sx={{ width: 12, height: 12, borderRadius: 0.5, bgcolor: obj.color, flexShrink: 0 }} />
                    <Typography variant="body2" sx={{ flex: 1 }}>{obj.name}</Typography>
                    <Typography variant="caption" color="text.secondary" sx={{ fontVariantNumeric: 'tabular-nums' }}>
                      {grasps.info.source ? (counts[obj.name] ?? 0) : '–'}
                    </Typography>
                  </Box>
                )}
              />
            ))}
          </Stack>
        </Box>
      </Box>
    </Card>
  );
}
