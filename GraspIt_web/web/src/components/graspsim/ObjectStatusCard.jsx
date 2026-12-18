import React from 'react';
import {
  Box, Card, LinearProgress, Tooltip, Typography,
} from '@mui/material';
import { stageLabel } from '../../lib/testSets';

const PHASE_LABELS = {
  loading: 'lädt Trajektorien',
  planning: 'Trajektoriensuche',
  planned: 'geplant',
  testing: 'Griff-Test',
  done: 'fertig',
};

// An object's trajectories: once all objects are planned or loaded, else once its own search is done.
function trajectoriesOf(obj) {
  if (obj.trajectories != null) return obj.trajectories;
  return obj.planning?.done ? obj.planning.found : null;
}

// Where an object is: its trajectory search (grasp poses planned of all) until it has its
// trajectories, then its test (trajectories tested of all) - as a bar, a short caption and a colour.
function progressOf(obj, current) {
  const { planning, tests } = obj;
  const trajectories = trajectoriesOf(obj);
  if (!obj.poses) return { value: 0, caption: 'keine Greifposen', color: 'inherit', faded: true };
  if (trajectories == null) {
    if (!planning) return { value: 0, caption: 'wartet auf Suche', color: 'info', faded: true };
    return { value: (100 * planning.tried) / obj.poses, caption: `Suche ${planning.tried}/${obj.poses}`, color: 'info' };
  }
  if (!trajectories) return { value: 0, caption: 'keine Trajektorien', color: 'warning', faded: true };
  const tested = tests?.tested ?? 0;
  if (tested >= trajectories) {
    return { value: 100, caption: `${tested}/${trajectories} getestet`, color: 'success' };
  }
  if (!tested && !current) return { value: 0, caption: `${trajectories} Trajektorien`, color: 'primary' };
  return { value: (100 * tested) / trajectories, caption: `Test ${tested}/${trajectories}`, color: 'primary' };
}

function Line({ label, children }) {
  return (
    <Typography variant="caption" component="div" sx={{ lineHeight: 1.5 }}>
      <Box component="span" sx={{ fontWeight: 600 }}>{label}:</Box>
      {' '}
      {children}
    </Typography>
  );
}

// The info window over an object: grasp poses, trajectory search, trajectories, test.
function ObjectDetail({
  obj, index, total, current,
}) {
  const { planning } = obj;
  // The object under test: none of its trajectories done yet.
  const tests = obj.tests || (current ? { tested: 0, stages: {} } : null);
  const count = trajectoriesOf(obj);
  let search;
  if (!obj.poses) search = 'nichts zu suchen';
  else if (planning) {
    const left = obj.poses - planning.tried;
    let rest = `${left} übrig`;
    if (planning.done) rest = left ? `die übrigen ${left} nicht mehr (genug Trajektorien)` : 'fertig';
    search = `${planning.tried} von ${obj.poses} Greifposen geplant, ${rest} · ${planning.found} Trajektorien gefunden`;
  } else if (obj.source === 'loaded') search = 'nicht nötig – aus Datei geladen';
  else search = 'wartet';

  let trajectories = 'noch offen';
  if (count != null) trajectories = `${count} ${obj.source === 'loaded' ? 'aus Datei geladen' : 'geplant'}`;

  let test = 'wartet';
  if (count === 0) test = 'nichts zu testen';
  else if (count != null && tests) test = `${tests.tested} von ${count} getestet, ${count - tests.tested} übrig`;

  return (
    <Box sx={{ py: 0.25 }}>
      <Typography variant="body2" sx={{ fontWeight: 600, mb: 0.25 }}>
        {obj.name}
        <Box component="span" sx={{ fontWeight: 400, opacity: 0.7 }}>{` · Objekt ${index + 1} von ${total}`}</Box>
      </Typography>
      <Line label="Greifposen">{obj.poses}</Line>
      <Line label="Trajektoriensuche">{search}</Line>
      <Line label="Trajektorien">{trajectories}</Line>
      <Line label="Test">{test}</Line>
      {tests && count > 0 && (
        <Line label="Bestanden">
          {Object.entries(tests.stages || {}).map(([name, n]) => `${stageLabel(name)} ${n}`).join(' · ')}
        </Line>
      )}
    </Box>
  );
}

function ObjectTile({
  obj, index, count, current,
}) {
  const progress = progressOf(obj, current);
  return (
    <Tooltip
      title={<ObjectDetail obj={obj} index={index} total={count} current={current} />}
      placement="top"
      arrow
      disableInteractive
    >
      <Box
        sx={{
          border: 1,
          borderColor: current ? 'primary.main' : 'divider',
          boxShadow: current ? (t) => `0 0 0 1px ${t.palette.primary.main}` : 'none',
          borderRadius: 1,
          px: 1,
          py: 0.5,
          minWidth: 0,
          opacity: progress.faded ? 0.6 : 1,
          cursor: 'default',
        }}
      >
        <Typography variant="body2" noWrap sx={{ fontWeight: current ? 600 : 400 }}>{obj.name}</Typography>
        <LinearProgress
          variant="determinate"
          value={Math.min(100, progress.value)}
          color={progress.color}
          sx={{ height: 4, borderRadius: 2, my: 0.4, bgcolor: 'action.selected' }}
        />
        <Typography variant="caption" color="text.secondary" noWrap component="div">{progress.caption}</Typography>
      </Box>
    </Tooltip>
  );
}

// The objects of the scene a graspsim run is at (run_status): per object how its trajectory search
// and its grasp test stand - the details over each one.
export default function ObjectStatusCard({ sim, running }) {
  const objects = sim?.objects || [];
  let caption = '';
  if (sim) {
    const { scene } = sim;
    caption = `${scene.name}${scene.total > 1 ? ` (${scene.index + 1}/${scene.total})` : ''} · ${PHASE_LABELS[sim.phase] || sim.phase}${scene.grasps ? ` · Griffe aus ${scene.grasps}` : ''}`;
    if (!running) caption += ' · letzter Lauf';
  }
  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column', minHeight: 0 }}>
      <Box sx={{
        display: 'flex', alignItems: 'baseline', gap: 1, px: 2, py: 1.25, borderBottom: 1, borderColor: 'divider',
      }}
      >
        <Typography variant="subtitle2" color="text.secondary">Objekte</Typography>
        <Typography variant="caption" color="text.secondary" noWrap sx={{ flex: 1, textAlign: 'right' }}>
          {caption}
        </Typography>
      </Box>
      <Box sx={{ flex: 1, minHeight: 0, overflow: 'auto', p: 1 }}>
        {objects.length ? (
          <Box sx={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fill, minmax(112px, 1fr))', gap: 0.75 }}>
            {objects.map((obj, i) => (
              <ObjectTile
                // eslint-disable-next-line react/no-array-index-key
                key={i}
                obj={obj}
                index={i}
                count={objects.length}
                current={running && sim.phase !== 'done' && sim.object === i}
              />
            ))}
          </Box>
        ) : (
          <Typography variant="caption" color="text.secondary">
            {running ? 'Wartet auf die erste Szene …' : 'Noch keine Simulation gestartet.'}
          </Typography>
        )}
      </Box>
    </Card>
  );
}
