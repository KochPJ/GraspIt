import React from 'react';
import {
  Box, Card, Tooltip, Typography,
} from '@mui/material';
import { TYPE_COLORS, stageLabel } from '../../lib/testSets';

// What an environment does (graspsim's Environment.RobotState) - while testing, which test of the
// set (env.test, its name).
const PHASES = {
  moving_to_target: { label: 'Anfahren', color: 'info.main' },
  close: { label: 'Schließen', color: 'info.dark' },
  finished: { label: 'fertig', color: 'success.main' },
  collision: { label: 'verloren', color: 'error.main', title: 'Griff verloren' },
  idle: { label: 'bereit', color: 'text.disabled' },
};

function phaseOf(env) {
  // Not needed for this object (fewer trajectories than environments) / done with it.
  if (env.env === 'idle') return { label: 'frei', color: 'text.disabled', faded: true };
  if (env.env === 'terminated') {
    return {
      label: 'wartet', color: 'text.disabled', faded: true, title: 'Keine Trajektorien mehr für dieses Objekt',
    };
  }
  if (env.robot === 'testing' && env.test) {
    const label = stageLabel(env.test);
    return { label, color: TYPE_COLORS[String(env.test).replace(/_\d+$/, '')] || 'primary.main' };
  }
  return PHASES[env.robot] || { label: env.robot, color: 'text.disabled' };
}

function EnvBlock({ index, env }) {
  const phase = phaseOf(env);
  const title = [`Env ${index}`, phase.title || phase.label, env.grasp != null && `Trajektorie ${env.grasp}`]
    .filter(Boolean).join(' · ');
  return (
    <Tooltip title={title} disableInteractive>
      <Box
        sx={{
          border: 1,
          borderColor: 'divider',
          borderLeft: 4,
          borderLeftColor: phase.color,
          borderRadius: 1,
          px: 0.75,
          py: 0.25,
          opacity: phase.faded ? 0.55 : 1,
          minWidth: 0,
        }}
      >
        <Box sx={{ display: 'flex', justifyContent: 'space-between', gap: 0.5 }}>
          <Typography variant="caption" color="text.secondary">{index}</Typography>
          {env.grasp != null && <Typography variant="caption" color="text.secondary">#{env.grasp}</Typography>}
        </Box>
        <Typography variant="body2" noWrap sx={{ fontWeight: 600, color: phase.color, lineHeight: 1.3 }}>
          {phase.label}
        </Typography>
      </Box>
    </Tooltip>
  );
}

function emptyText(sim, running) {
  if (!sim) return running ? 'Wartet auf graspsim …' : 'Noch keine Simulation gestartet.';
  if (sim.phase === 'loading' || sim.phase === 'planning') return 'Trajektoriensuche läuft – die Envs testen danach.';
  return 'Noch keine Envs.';
}

// graspsim's environments (run_status "envs"): which test each one runs, on which trajectory of
// the current object.
export default function EnvGridCard({ sim, running }) {
  const envs = sim?.envs || [];
  // The object the environments test - not the one being planned.
  const object = envs.length ? sim.objects?.[sim.object] : null;
  let caption = '';
  if (object) caption = `${object.name} (${sim.object + 1}/${sim.objects.length})`;
  if (sim && !running) caption = caption ? `${caption} · letzter Lauf` : 'letzter Lauf';
  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column', minHeight: 0 }}>
      <Box sx={{
        display: 'flex', alignItems: 'baseline', gap: 1, px: 2, py: 1.25, borderBottom: 1, borderColor: 'divider',
      }}
      >
        <Typography variant="subtitle2" color="text.secondary">Envs</Typography>
        <Typography variant="caption" color="text.secondary" noWrap sx={{ flex: 1, textAlign: 'right' }}>
          {caption}
        </Typography>
      </Box>
      <Box sx={{ flex: 1, minHeight: 0, overflow: 'auto', p: 1 }}>
        {envs.length ? (
          <Box sx={{
            display: 'grid', gridTemplateColumns: 'repeat(auto-fill, minmax(68px, 1fr))', gap: 0.75, opacity: running ? 1 : 0.6,
          }}
          >
            {envs.map((env, i) => (
              // eslint-disable-next-line react/no-array-index-key
              <EnvBlock key={i} index={i} env={env} />
            ))}
          </Box>
        ) : (
          <Typography variant="caption" color="text.secondary">{emptyText(sim, running)}</Typography>
        )}
      </Box>
    </Card>
  );
}
