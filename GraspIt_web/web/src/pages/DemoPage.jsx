import React, {
  useEffect, useMemo, useRef, useState,
} from 'react';
import {
  Box, Grid, Snackbar, Stack,
} from '@mui/material';
import * as demoApi from '../api/demo';
import CameraPanel from '../components/demo/CameraPanel';
import DemoOptionsPanel, { PAGE_OPTIONS } from '../components/demo/DemoOptionsPanel';
import DemoRunPanel from '../components/demo/DemoRunPanel';
import EpisodeDialog from '../components/demo/EpisodeDialog';
import SetupCard, { ALL_CAMERAS } from '../components/demo/SetupCard';
import LivestreamPanel from '../components/isaac/LivestreamPanel';
import OutputCard from '../components/isaac/OutputCard';
import SceneBar from '../components/isaac/SceneBar';
import useIsaacJob from '../hooks/useIsaacJob';
import useSceneList from '../hooks/useSceneList';
import { simEpisodes } from '../lib/episodeSources';
import { cameraName, setupCameras, setupFixedCameras } from '../lib/placement';
import { resolutionsFor } from '../lib/resolutions';
import { demoChip, demoDetail } from '../lib/sceneStatus';

// Demo recording for policy learning: the scenes of the scene directory, one of them built in Isaac
// Sim (Aufbauen) or all of them recorded (Aufnehmen), its livestream, the camera's colour and depth
// images, and the output. Which robot, where it stands at the table and its cameras on the hand is
// a setup (graspsim/setups.py), made on the robot config page and chosen here (SetupCard, with the
// cameras that record) - graspsim plans and tests the grasps for the same one, and a recording
// drives the best of them.
export default function DemoPage() {
  const job = useIsaacJob(demoApi, 'demo.options');
  const running = job.status?.state === 'running';
  const setups = job.extras.setups || [];
  const setup = setups.find((s) => s.name === job.values.setup && !s.error);
  // A setup names its own robot: --robot follows it (demo_setup.py: check_setup) - and has cameras
  // of its own: all of them record, until some are picked; the resolutions of cameras it has not go.
  const useSetup = (name) => {
    const next = setups.find((s) => s.name === name && !s.error);
    job.handleChange('setup', name);
    if (next?.robot) job.handleChange('robot', next.robot);
    job.handleChange('cameras', ALL_CAMERAS);
    const names = next ? [...setupCameras(next).map(cameraName), ...setupFixedCameras(next)] : [];
    job.handleChange('resolution', resolutionsFor(job.values.resolution, names));
  };
  // The camera files in cameras/ - each camera's own resolution (SetupCard)
  const [cameraFiles, setCameraFiles] = useState([]);
  useEffect(() => {
    const controller = new AbortController();
    demoApi.getCameras(controller.signal).then((r) => setCameraFiles(r.cameras || [])).catch(() => {});
    return () => controller.abort();
  }, [job.extras]);

  // The scene list follows the form (not what the page sets itself) and a recording's progress.
  const listValues = useMemo(() => Object.fromEntries(
    Object.entries(job.values).filter(([dest]) => !PAGE_OPTIONS.includes(dest)),
  ), [job.values]);
  const { status } = job;
  const rec = status?.recording;
  const progress = status ? `${status.job_id}|${status.state}|${rec?.scenes_done}|${rec?.episodes}|${rec?.failed}` : '';
  // Bumped when an episode is deleted (EpisodeDialog): the list counts them anew.
  const [episodesChanged, setEpisodesChanged] = useState(0);
  const sceneList = useSceneList(demoApi, listValues, job.spec.length > 0, `${progress}|${episodesChanged}`);
  const { scenes, selectedPath, setSelectedPath } = sceneList;

  // The scene picked last time, once the list is there; then each pick is remembered.
  const restored = useRef(false);
  useEffect(() => {
    if (restored.current || !scenes.length) return;
    restored.current = true;
    if (scenes.some((s) => s.path === job.values.scene)) setSelectedPath(job.values.scene);
  }, [scenes, job.values.scene, setSelectedPath]);
  const selectScene = (path) => {
    setSelectedPath(path);
    job.handleChange('scene', path);
  };
  const values = { ...job.values, scene: selectedPath };

  // The episodes of a scene, opened from its chip where there are any on disk.
  const [episodeScene, setEpisodeScene] = useState(null);
  const chipClick = (scene) => {
    const count = scene.demos?.episodes || 0;
    return count ? {
      hint: `Klicken: ${count === 1 ? 'die Episode' : `die ${count} Episoden`} ansehen`,
      onClick: () => setEpisodeScene({ name: scene.name, path: scene.path }),
    } : null;
  };

  // A recording takes the setup's cameras (on the hand and fixed) - without one there is none
  const hasCamera = !!setup && (setupCameras(setup).length + setupFixedCameras(setup).length) > 0;
  const canRecord = hasCamera && scenes.length > 0;
  // Below "Aufnehmen" - where demo_setup.py has the option (an API from before it: not shown).
  const hasRerecord = job.spec.some((o) => o.dest === 'rerecord');
  const recordHint = !setup ? 'Aufnehmen braucht eine Aufstellung: GraspSims Trajektorien gelten für eine.'
    : !hasCamera ? `Aufnehmen braucht eine Kamera: Die Aufstellung ${setup.name} hat keine – weder an der Hand noch fest (Robot Config).`
    : !scenes.length ? 'Keine Szenen im Szenen-Verzeichnis.' : '';

  return (
    <>
      <Box sx={{ flex: 1, p: 2, overflow: 'auto', minHeight: 0 }}>
        <Grid container spacing={2} sx={{ height: { md: '100%' } }}>
          <Grid item xs={12} md={4} lg={3} sx={{ height: { md: '100%' }, overflow: { md: 'auto' } }}>
            <Stack spacing={2}>
              <DemoRunPanel
                status={job.status}
                reachable={job.reachable}
                busy={job.busy}
                canStart={job.reachable && job.spec.length > 0}
                canRecord={canRecord}
                recordHint={recordHint}
                rerecord={!!job.values.rerecord}
                onRerecord={hasRerecord ? (value) => job.handleChange('rerecord', value) : undefined}
                onStart={(record) => job.startWith({ record, scene: record ? '' : selectedPath })}
                onStop={job.handleStop}
              />
              <SetupCard
                values={values}
                setups={setups}
                robots={job.extras.robots || {}}
                running={running}
                cameraFiles={cameraFiles}
                onSelect={useSetup}
                onCameras={(value) => job.handleChange('cameras', value)}
                onResolution={(value) => job.handleChange('resolution', value)}
              />
              <DemoOptionsPanel
                options={job.spec}
                values={job.values}
                sceneDirs={job.extras.scene_dirs || []}
                setups={setups}
                textures={job.extras.textures}
                testSets={job.extras.test_sets || []}
                gpus={job.extras.gpus || []}
                onChange={job.handleChange}
                onReset={job.handleReset}
                disabled={running}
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
            <SceneBar
              scenes={scenes}
              directory={sceneList.directory}
              error={sceneList.error}
              selectedPath={selectedPath}
              onSelect={selectScene}
              chipOf={demoChip}
              chipClick={chipClick}
              detail={demoDetail}
            />
            <Box sx={{ flex: 3, minHeight: 400 }}>
              <LivestreamPanel status={job.status} reachable={job.reachable} service="Demo-Aufnahme (Sim)" />
            </Box>
            <Grid container spacing={2} sx={{ flex: 2, minHeight: 280 }}>
              <Grid item xs={12} lg={7} sx={{ height: { lg: '100%' }, minHeight: 280 }}>
                <CameraPanel status={job.status} />
              </Grid>
              <Grid item xs={12} lg={5} sx={{ height: { lg: '100%' }, minHeight: 220 }}>
                <OutputCard title="Ausgabe (demo_setup.py)" lines={job.lines} empty="Noch kein Setup gestartet." />
              </Grid>
            </Grid>
          </Grid>
        </Grid>
      </Box>

      <EpisodeDialog
        open={!!episodeScene}
        onClose={() => setEpisodeScene(null)}
        source={episodeScene && simEpisodes(episodeScene, listValues)}
        sphereConfigs={job.extras.sphere_configs || {}}
        onChanged={() => setEpisodesChanged((n) => n + 1)}
      />
      <Snackbar open={!!job.snack} autoHideDuration={4000} onClose={job.closeSnack} message={job.snack} />
    </>
  );
}
