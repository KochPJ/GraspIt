import React from 'react';
import {
  Box, Grid, Snackbar, Stack,
} from '@mui/material';
import * as graspsimApi from '../api/graspsim';
import EnvGridCard from '../components/graspsim/EnvGridCard';
import GraspsimOptionsPanel from '../components/graspsim/GraspsimOptionsPanel';
import GraspsimRunPanel from '../components/graspsim/GraspsimRunPanel';
import ObjectStatusCard from '../components/graspsim/ObjectStatusCard';
import LivestreamPanel from '../components/isaac/LivestreamPanel';
import OutputCard from '../components/isaac/OutputCard';
import PendantExportButton from '../components/graspsim/PendantExportButton';
import SceneBar from '../components/isaac/SceneBar';
import TestSetCard from '../components/graspsim/TestSetCard';
import SphereEditorCard from '../components/spheres/SphereEditorCard';
import useIsaacJob from '../hooks/useIsaacJob';
import useSceneList from '../hooks/useSceneList';
import { graspsimChip, graspsimDetail } from '../lib/sceneStatus';

// The robot a run simulates and the cuRobo config of its collision spheres, as graspsim's
// load_robot_spec picks them: the setup's (--setup), else --robot, else the robot config's `robot`
// (franka without one); the robot_cfg_path of that config, else the robot's own
// (graspsim:franka.yml, graspsim:ur5e.yml).
function sphereConfig(values, { robot_config_info: info, robot_defaults: defaults, setups }) {
  const toml = info?.[values.robot_config] || {};
  const own = toml.robot || 'franka';
  const setup = setups?.find((s) => s.name === values.setup && !s.error);
  const robot = setup?.robot || values.robot || own;
  // A --robot other than the config's own leaves the config out (load_robot_spec).
  const config = (robot === own && toml.sphere_config) || defaults?.[robot] || `${robot}.yml`;
  return { robot, config, setup };
}

// graspsim in Isaac Sim: graspsim.py's options, a run started and stopped, its livestream, its
// output and beside it its environments and the current scene's objects.
export default function GraspsimPage() {
  const job = useIsaacJob(graspsimApi, 'graspsim.options');
  const running = job.status?.state === 'running';
  const spheres = sphereConfig(job.values, job.extras);
  // The scene list follows the form, and the run's progress (a finished scene has new output).
  const { status } = job;
  const progress = status ? `${status.job_id}|${status.state}|${status.scenes_total}|${status.scenes_done}` : '';
  const sceneList = useSceneList(graspsimApi, job.values, job.spec.length > 0, progress);
  // Below "Start" - where graspsim.py has the option (an API from before it: not shown).
  const hasRerun = job.spec.some((o) => o.dest === 'rerun');
  const hasRetest = job.spec.some((o) => o.dest === 'retest');

  return (
    <>
      <Box sx={{ flex: 1, p: 2, overflow: 'auto', minHeight: 0 }}>
        <Grid container spacing={2} sx={{ height: { md: '100%' } }}>
          <Grid item xs={12} md={4} lg={3} sx={{ height: { md: '100%' }, overflow: { md: 'auto' } }}>
            <Stack spacing={2}>
              <GraspsimRunPanel
                status={job.status}
                reachable={job.reachable}
                busy={job.busy}
                canStart={job.reachable && job.spec.length > 0}
                rerun={!!job.values.rerun}
                onRerun={hasRerun ? (value) => job.handleChange('rerun', value) : undefined}
                retest={!!job.values.retest}
                onRetest={hasRetest ? (value) => job.handleChange('retest', value) : undefined}
                onStart={job.handleStart}
                onStop={job.handleStop}
              />
              <TestSetCard
                values={job.values}
                testSets={job.extras.test_sets || []}
                spec={job.extras.test_spec}
                setups={job.extras.setups || []}
                robotDefaults={job.extras.robot_defaults}
                scenes={sceneList.scenes}
                running={running}
                status={status}
                onSelect={(name) => job.handleChange('tests', name)}
                onSaved={(result) => {
                  job.handleChange('tests', result.test_set.name);
                  job.reloadExtras();
                  job.notify(result.message);
                }}
                onTrial={(result) => job.trackStart(result.message)}
              />
              <SphereEditorCard robot={spheres.robot} config={spheres.config} setup={spheres.setup} />
              <GraspsimOptionsPanel
                options={job.spec}
                values={job.values}
                robotConfigs={job.extras.robot_configs || []}
                setups={job.extras.setups || []}
                gpus={job.extras.gpus || []}
                sceneDirs={job.extras.scene_dirs || []}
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
              scenes={sceneList.scenes}
              directory={sceneList.directory}
              error={sceneList.error}
              selectedPath={sceneList.selectedPath}
              onSelect={sceneList.setSelectedPath}
              chipOf={graspsimChip}
              detail={graspsimDetail}
              actions={(scene) => <PendantExportButton scene={scene} values={job.values} />}
            />
            <Box sx={{ flex: 3, minHeight: 440 }}>
              <LivestreamPanel status={job.status} reachable={job.reachable} service="graspsim" />
            </Box>
            <Box sx={{
              flex: 1, minHeight: 240, display: 'flex', flexDirection: { xs: 'column', md: 'row' }, gap: 2,
            }}
            >
              <Box sx={{ flex: 2, minWidth: 0, minHeight: { xs: 220, md: 0 } }}>
                <OutputCard title="graspsim-Ausgabe" lines={job.lines} empty="Noch keine Simulation gestartet." />
              </Box>
              <Box sx={{ flex: 1, minWidth: 0, minHeight: { xs: 160, md: 0 } }}>
                <EnvGridCard sim={status?.sim} running={running} />
              </Box>
              <Box sx={{ flex: 1, minWidth: 0, minHeight: { xs: 160, md: 0 } }}>
                <ObjectStatusCard sim={status?.sim} running={running} />
              </Box>
            </Box>
          </Grid>
        </Grid>
      </Box>

      <Snackbar open={!!job.snack} autoHideDuration={4000} onClose={job.closeSnack} message={job.snack} />
    </>
  );
}
