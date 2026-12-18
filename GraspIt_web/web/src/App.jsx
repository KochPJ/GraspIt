import React, { useEffect, useState } from 'react';
import {
  AppBar, Box, Chip, Tab, Tabs, Toolbar, Typography,
} from '@mui/material';
import { getStatus as getSamplerStatus } from './api/sampler';
import { getStatus as getGraspsimStatus } from './api/graspsim';
import { getStatus as getDemoStatus } from './api/demo';
import { getDemoRealTabStatus, getTabStatus as getRegistrierungStatus } from './api/registrierung';
import { RUN_STATE } from './components/RunPanel';
import DemoPage from './pages/DemoPage';
import DemoRealPage from './pages/DemoRealPage';
import GraspsimPage from './pages/GraspsimPage';
import RegistrierungPage from './pages/RegistrierungPage';
import RobotConfigPage from './pages/RobotConfigPage';
import SamplerPage from './pages/SamplerPage';

// One page per service: the registration on the real robot (the registrierung service and the
// robot stack), then the simulation pipeline, the demonstrations - in Isaac Sim (demo_recorder) and
// on the real robot (the registrierung service again, with GraspSim's grasps) - and the robot config
// (the setups GraspSim and the demo recorder take, kept by the demo recorder's API: no run of its
// own). The URL's hash says which one (#/registrierung, #/sampler, #/graspsim, #/demo,
// #/demo_real, #/robot); without one, the first.
const PAGES = [
  { id: 'registrierung', label: 'Registrierung', Page: RegistrierungPage, getStatus: getRegistrierungStatus },
  { id: 'sampler', label: 'Grasp Sampler', Page: SamplerPage, getStatus: getSamplerStatus },
  { id: 'graspsim', label: 'GraspSim', Page: GraspsimPage, getStatus: getGraspsimStatus },
  { id: 'demo', label: 'Demo-Aufnahme (Sim)', Page: DemoPage, getStatus: getDemoStatus },
  { id: 'demo_real', label: 'Demo-Aufnahme (Real)', Page: DemoRealPage, getStatus: getDemoRealTabStatus },
  { id: 'robot', label: 'Robot Config', Page: RobotConfigPage },
];
const STATES_POLL_MS = 3000;
// Past every output line: the tabs only need the state of each run, not its output.
const NO_OUTPUT = Number.MAX_SAFE_INTEGER;
const UNREACHABLE = { label: 'nicht erreichbar', color: 'default' };

const pageFromHash = () => {
  const id = window.location.hash.replace(/^#\/?/, '');
  return PAGES.some((p) => p.id === id) ? id : PAGES[0].id;
};

function TabLabel({ label, state }) {
  const shown = state === 'unreachable' ? UNREACHABLE : RUN_STATE[state];
  return (
    <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
      {label}
      {shown && state !== 'idle' && (
        <Chip size="small" color={shown.color} label={shown.label} variant={state === 'running' ? 'filled' : 'outlined'} />
      )}
    </Box>
  );
}

export default function App() {
  const [page, setPage] = useState(pageFromHash);
  const [states, setStates] = useState({});

  useEffect(() => {
    const onHash = () => setPage(pageFromHash());
    window.addEventListener('hashchange', onHash);
    return () => window.removeEventListener('hashchange', onHash);
  }, []);

  // Each tab shows how its service is doing - a run on the other page stays in sight.
  useEffect(() => {
    let cancelled = false;
    const poll = () => PAGES.filter((p) => p.getStatus).forEach(({ id, getStatus }) => {
      getStatus(NO_OUTPUT)
        .then((status) => { if (!cancelled) setStates((s) => ({ ...s, [id]: status.state })); })
        .catch(() => { if (!cancelled) setStates((s) => ({ ...s, [id]: 'unreachable' })); });
    });
    poll();
    const id = setInterval(poll, STATES_POLL_MS);
    return () => {
      cancelled = true;
      clearInterval(id);
    };
  }, []);

  const { Page } = PAGES.find((p) => p.id === page);

  return (
    <Box sx={{ height: '100vh', display: 'flex', flexDirection: 'column', bgcolor: 'background.default' }}>
      <AppBar position="static" color="default" elevation={0} sx={{ borderBottom: 1, borderColor: 'divider' }}>
        <Toolbar variant="dense" sx={{ gap: 3, minHeight: 48 }}>
          <Typography variant="h6" sx={{ fontSize: '1rem' }}>GraspIt</Typography>
          <Tabs
            value={page}
            onChange={(_e, id) => { window.location.hash = `/${id}`; }}
            sx={{ flex: 1, alignSelf: 'stretch', '& .MuiTabs-flexContainer': { height: '100%' } }}
          >
            {PAGES.map(({ id, label }) => (
              <Tab key={id} value={id} label={<TabLabel label={label} state={states[id]} />} />
            ))}
          </Tabs>
        </Toolbar>
      </AppBar>
      <Page />
    </Box>
  );
}
