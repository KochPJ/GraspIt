import React, { useCallback, useEffect, useRef, useState } from 'react';
import { Box, Grid, Snackbar, Stack } from '@mui/material';
import { errorMessage } from '../api/client';
import {
  getGrippers, getOptions, getScenes, getStatus, startRun, stopRun,
} from '../api/sampler';
import OptionsPanel, { isAbsolutePath, optionsProblem, usesExactContact } from '../components/OptionsPanel';
import OutputPanel from '../components/OutputPanel';
import PointsFrictionDialog from '../components/PointsFrictionDialog';
import RunPanel from '../components/RunPanel';
import SceneViewer from '../components/SceneViewer';
import { gripperVariant } from '../lib/handE';
import { loadStored, store } from '../lib/storage';

const STATUS_POLL_MS = 1000;
const SCENES_DEBOUNCE_MS = 400;
const MAX_OUTPUT_LINES = 5000;
const STORAGE_KEY = 'graspSampler.options';

const defaultsOf = (spec) => Object.fromEntries(spec.map((o) => [o.dest, o.default ?? (o.kind === 'flag' ? false : '')]));

// The grasp sampler: main.py's options, runs started and stopped, every scene in 3D with its grasps.
export default function SamplerPage() {
  const [spec, setSpec] = useState([]);
  const [roots, setRoots] = useState([]);
  const [sceneDirs, setSceneDirs] = useState([]);
  const [values, setValues] = useState({});
  const [grippers, setGrippers] = useState(null);

  const [scenes, setScenes] = useState([]);
  const [scenesDirectory, setScenesDirectory] = useState('');
  const [scenesError, setScenesError] = useState('');
  const [selectedPath, setSelectedPath] = useState('');

  const [status, setStatus] = useState(null);
  const [lines, setLines] = useState([]);
  const lastSeq = useRef(0);
  const jobId = useRef(null);

  const [busy, setBusy] = useState(false);
  const [snack, setSnack] = useState('');
  // Bumped by every Start from here: the 3D view drops the grippers it shows right away.
  const [runToken, setRunToken] = useState(0);
  const [previewOpen, setPreviewOpen] = useState(false);

  useEffect(() => {
    getOptions()
      .then((data) => {
        setSpec(data.options);
        setRoots(data.roots || []);
        setSceneDirs(data.scene_dirs || []);
        const stored = loadStored(STORAGE_KEY);
        // Saved before the form took absolute paths only, or before the scenes were in the share
        // (/share, or its host path): back to the server's scene directory.
        const inShare = (path) => (data.roots || []).some((r) => [r.path, r.host].some((root) => path === root || path.startsWith(`${root}/`)));
        if (!isAbsolutePath(stored.scenes_path_yml) || !inShare(stored.scenes_path_yml)) delete stored.scenes_path_yml;
        const defaults = defaultsOf(data.options);
        // Only options main.py still has; a renamed one falls back to its new default.
        setValues(Object.fromEntries(Object.keys(defaults).map((k) => [k, k in stored ? stored[k] : defaults[k]])));
      })
      .catch((e) => setSnack(errorMessage(e, 'Backend nicht erreichbar')));
    getGrippers()
      .then(setGrippers)
      .catch((e) => setSnack(errorMessage(e, 'Greifermodelle konnten nicht geladen werden')));
  }, []);

  const handleChange = (dest, value) => {
    setValues((current) => {
      const next = { ...current, [dest]: value };
      store(STORAGE_KEY, next);
      return next;
    });
  };

  const handleReset = () => {
    const defaults = defaultsOf(spec);
    setValues(defaults);
    store(STORAGE_KEY, defaults);
  };

  const refreshStatus = useCallback(async () => {
    try {
      const data = await getStatus(lastSeq.current);
      if (data.job_id !== jobId.current) {
        jobId.current = data.job_id;
        setLines(data.output);
      } else if (data.output.length) {
        setLines((current) => [...current, ...data.output].slice(-MAX_OUTPUT_LINES));
      }
      if (data.output.length) lastSeq.current = data.output[data.output.length - 1].seq;
      setStatus(data);
    } catch {
      // a missed poll leaves the last known state on screen; the next one catches up
    }
  }, []);

  useEffect(() => {
    refreshStatus();
    const id = setInterval(refreshStatus, STATUS_POLL_MS);
    return () => clearInterval(id);
  }, [refreshStatus]);

  // The scene list follows the two options that pick scenes, and is re-read whenever the run
  // reports progress - a finished scene has a new grasps.hdf5, which the 3D view then loads.
  const scenesPath = values.scenes_path_yml ?? '';
  const indices = values.indices ?? '';
  // Whose grasps the list, the 3D view and the preview show: the form's gripper - the Hand-E's
  // variant where the form lengthens its fingers (--finger_extension: hand_e_finger20mm).
  const extension = Number(values.finger_extension) || 0;
  const gripper = values.gripper === 'hand_e' && Number.isInteger(extension)
    ? gripperVariant('hand_e', extension) : values.gripper || 'franka';
  // A variant's models come on demand.
  useEffect(() => {
    if (!grippers || grippers[gripper] || gripper === 'hand_e' || gripper === 'franka') return undefined;
    let current = true;
    getGrippers([gripper])
      .then((data) => { if (current) setGrippers((known) => ({ ...known, ...data })); })
      .catch(() => {});      // a length out of range: the form says so when started
    return () => { current = false; };
  }, [grippers, gripper]);
  const progressKey = status ? `${status.job_id}|${status.state}|${JSON.stringify(status.counts)}` : '';
  useEffect(() => {
    if (!spec.length) return undefined;
    const controller = new AbortController();
    const id = setTimeout(() => {
      getScenes(scenesPath, indices, gripper, controller.signal)
        .then(({ directory, scenes: list }) => {
          setScenes(list);
          setScenesDirectory(directory);
          setScenesError('');
          setSelectedPath((current) => (list.some((s) => s.path === current) ? current : (list[0]?.path ?? '')));
        })
        .catch((e) => {
          if (controller.signal.aborted) return;
          setScenes([]);
          setScenesError(errorMessage(e, 'Szenen konnten nicht gelesen werden'));
        });
    }, SCENES_DEBOUNCE_MS);
    return () => {
      clearTimeout(id);
      controller.abort();
    };
  }, [spec, scenesPath, indices, gripper, progressKey]);

  const handleStart = async () => {
    setBusy(true);
    try {
      const res = await startRun(values);
      setRunToken((n) => n + 1);
      setSnack(res.message);
      await refreshStatus();
    } catch (e) {
      setSnack(errorMessage(e, 'Start fehlgeschlagen'));
    } finally {
      setBusy(false);
    }
  };

  const handleStop = async () => {
    setBusy(true);
    try {
      const res = await stopRun();
      setSnack(res.message);
      await refreshStatus();
    } catch (e) {
      setSnack(errorMessage(e, 'Stopp fehlgeschlagen'));
    } finally {
      setBusy(false);
    }
  };

  const running = status?.state === 'running';
  const selectedScene = scenes.find((s) => s.path === selectedPath) || null;
  const canStart = spec.length > 0 && scenes.length > 0 && !scenesError && !optionsProblem(values);

  return (
    <>
      <Box sx={{ flex: 1, p: 2, overflow: 'auto', minHeight: 0 }}>
        <Grid container spacing={2} sx={{ height: { md: '100%' } }}>
          <Grid item xs={12} md={4} lg={3} sx={{ height: { md: '100%' }, overflow: { md: 'auto' } }}>
            <Stack spacing={2}>
              <RunPanel status={status} busy={busy} canStart={canStart} onStart={handleStart} onStop={handleStop} />
              <OptionsPanel
                options={spec}
                values={values}
                onChange={handleChange}
                onReset={handleReset}
                disabled={running}
                sceneCount={scenes.length}
                scenesDirectory={scenesDirectory}
                roots={roots}
                sceneDirs={sceneDirs}
                scenesError={scenesError}
                onPreview={() => setPreviewOpen(true)}
              />
            </Stack>
          </Grid>
          <Grid
            item
            xs={12}
            md={8}
            lg={9}
            sx={{ height: { md: '100%' }, display: 'flex', flexDirection: 'column', gap: 2 }}
          >
            <Box sx={{ flex: 3, minHeight: 440 }}>
              <SceneViewer
                scenes={scenes}
                selectedPath={selectedPath}
                onSelect={setSelectedPath}
                grippers={grippers}
                gripper={gripper}
                meshDetail={values.mesh_detail || 'full'}
                scenesError={scenesError}
                jobId={status?.job_id ?? null}
                runToken={runToken}
                runState={status?.state ?? null}
              />
            </Box>
            <Box sx={{ flex: 1, minHeight: 220 }}>
              <OutputPanel lines={lines} scene={selectedScene} />
            </Box>
          </Grid>
        </Grid>
      </Box>

      <PointsFrictionDialog
        open={previewOpen}
        onClose={() => setPreviewOpen(false)}
        scenePath={selectedPath}
        sceneName={selectedScene?.name}
        numPoints={values.num_points}
        friction={values.friction}
        gripper={gripper}
        meshDetail={values.mesh_detail || 'full'}
        // Only a valid radius: one typed half-way would refetch the preview with nonsense
        normalRadius={Number(values.normal_radius) >= 0 ? Number(values.normal_radius) : 0}
        contactPoint={usesExactContact(values) ? 'exact' : 'sampled'}
        onChange={handleChange}
        disabled={running}
      />

      <Snackbar open={!!snack} autoHideDuration={4000} onClose={() => setSnack('')} message={snack} />
    </>
  );
}
