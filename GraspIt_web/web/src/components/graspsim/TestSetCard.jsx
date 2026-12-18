import React, { useState } from 'react';
import {
  Alert, Box, Button, Card, CardContent, Chip, MenuItem, TextField, Tooltip, Typography,
} from '@mui/material';
import TuneIcon from '@mui/icons-material/Tune';
import {
  STANDARD, TYPE_COLORS, describeTest, testLabel,
} from '../../lib/testSets';
import TestSetDialog from './TestSetDialog';

const copy = (value) => JSON.parse(JSON.stringify(value));

// The editor's draft of a test set: its name and tests as the editor changes them - the standard's
// without a name: it is saved under a new one.
const draftOf = (set) => ({ name: set?.name && set.name !== STANDARD ? set.name : '', tests: copy(set?.tests || []) });

/**
 * The test set graspsim puts the grasps through after closing (option --tests, one of `testSets`,
 * the standard first) - chosen here, its tests listed, and the button that opens the editor with
 * its 3D preview and trial run. The editor's draft stays here while it is closed, so a trial run
 * does not lose it. onSelect(name) picks a set, onSaved and onTrial get the API's answers.
 */
export default function TestSetCard({
  values, testSets, spec, setups, robotDefaults, scenes, running, status, onSelect, onSaved, onTrial,
}) {
  const [open, setOpen] = useState(false);
  const [draft, setDraft] = useState(null);
  const selected = values.tests || STANDARD;
  const current = testSets.find((t) => t.name === selected);
  const usable = current && !current.error;
  // A setup's robot for the joint names in the list: the form's, else the first one's.
  const robot = setups.find((s) => s.name === values.setup)?.robot || setups.find((s) => !s.error)?.robot || 'ur5e';
  const base = draftOf(usable ? current : testSets[0]);
  const baseName = usable ? current.name : STANDARD;
  const trialRunning = status?.state === 'running' && status?.test_set?.trial;

  const openEditor = () => {
    if (!draft || draft.base !== baseName) setDraft({ ...base, base: baseName });
    setOpen(true);
  };

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
        <Typography variant="subtitle2" color="text.secondary">Tests nach dem Schließen</Typography>
        {!spec && (
          <Typography variant="caption" color="text.secondary">
            Wartet auf den graspsim-Dienst – einer ohne Testsätze braucht einen Neustart (docker compose up -d graspsim).
          </Typography>
        )}
        <TextField
          select
          size="small"
          label="Testsatz"
          value={current ? selected : ''}
          onChange={(e) => {
            onSelect(e.target.value);
            setDraft(null);
          }}
          disabled={running}
        >
          {testSets.map((t) => (
            <MenuItem key={t.name} value={t.name} disabled={!!t.error}>
              <Box sx={{ display: 'flex', flexDirection: 'column', minWidth: 0 }}>
                <span>{t.builtin ? `${t.name} (eingebaut)` : t.name}</span>
                <Typography variant="caption" color="text.secondary" sx={{ whiteSpace: 'normal' }}>
                  {t.error || t.tests.map(testLabel).join(' → ')}
                </Typography>
              </Box>
            </MenuItem>
          ))}
        </TextField>
        {values.tests && !current && (
          <Alert severity="warning">Den Testsatz {values.tests} gibt es nicht (mehr) – test_sets/{values.tests}.json fehlt.</Alert>
        )}
        {current?.error && <Alert severity="error">{current.error}</Alert>}
        {usable && (
          <Box sx={{ display: 'flex', flexDirection: 'column', gap: 0.5 }}>
            {current.tests.map((test, i) => (
              <Box key={test.name} sx={{ display: 'flex', gap: 1, alignItems: 'baseline' }}>
                <Chip
                  size="small"
                  label={`${i + 1}. ${testLabel(test)}`}
                  sx={{ bgcolor: TYPE_COLORS[test.type], color: '#fff', flexShrink: 0 }}
                />
                <Typography variant="caption" color="text.secondary">{describeTest(test, robot)}</Typography>
              </Box>
            ))}
          </Box>
        )}
        {draft && draft.base === baseName && JSON.stringify({ name: draft.name, tests: draft.tests }) !== JSON.stringify(base) && (
          <Chip size="small" color="warning" variant="outlined" label="Ungespeicherter Entwurf im Editor" />
        )}
        {trialRunning && (
          <Alert severity="info">Probelauf läuft – im Livestream und in der Ausgabe; gespeichert wird nichts.</Alert>
        )}
        <Tooltip title="Tests bearbeiten, hinzufügen, entfernen, in 3D ansehen, im Probelauf ausprobieren und speichern">
          <span>
            <Button fullWidth variant="outlined" startIcon={<TuneIcon />} onClick={openEditor} disabled={!spec}>
              Ansehen & einstellen
            </Button>
          </span>
        </Tooltip>
        <Typography variant="caption" color="text.secondary">
          {selected === STANDARD
            ? 'Der eingebaute Testsatz: die Tests, die GraspSim immer hatte – Ergebnisse je Szene in dataset.json. '
            : `Gilt wie eine Aufstellung für alle Szenen: gespeichert einmal in test_sets/${selected}.json, die Ergebnisse je `
              + `Szene in dataset.${selected}.json, getrennt von denen anderer Testsätze. `}
          Eine Szene gilt als fertig, wenn sie mit genau diesem Testsatz getestet ist.
        </Typography>
      </CardContent>
      {spec && draft && (
        <TestSetDialog
          open={open}
          onClose={() => setOpen(false)}
          draft={{ name: draft.name, tests: draft.tests }}
          setDraft={(next) => setDraft({ ...next, base: draft.base })}
          base={base}
          testSets={testSets}
          spec={spec}
          setups={setups}
          robotDefaults={robotDefaults}
          scenes={scenes}
          values={values}
          running={running}
          onSaved={(result) => {
            setOpen(false);
            setDraft(null);
            onSaved(result);
          }}
          onTrial={(result) => {
            setOpen(false);
            onTrial(result);
          }}
        />
      )}
    </Card>
  );
}
