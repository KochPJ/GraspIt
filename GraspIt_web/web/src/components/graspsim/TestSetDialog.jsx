import React, {
  useEffect, useMemo, useRef, useState,
} from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  Chip,
  CircularProgress,
  Dialog,
  FormControlLabel,
  IconButton,
  ListItemText,
  Menu,
  MenuItem,
  Slider,
  Switch,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import ArrowDownwardIcon from '@mui/icons-material/ArrowDownward';
import ArrowUpwardIcon from '@mui/icons-material/ArrowUpward';
import CloseIcon from '@mui/icons-material/Close';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import PauseIcon from '@mui/icons-material/Pause';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import RestartAltIcon from '@mui/icons-material/RestartAlt';
import SaveIcon from '@mui/icons-material/Save';
import ScienceIcon from '@mui/icons-material/Science';
import { errorMessage } from '../../api/client';
import { getTrialObjects, saveTestSet, startTrial } from '../../api/graspsim';
import { getSceneGeometry, getSceneTable } from '../../api/sampler';
import { getAssetText, getConfig } from '../../api/spheres';
import {
  anchorPoint, resolvePlacement, sceneShift, setupDraft,
} from '../../lib/placement';
import { fingerExtension, gripperYaw } from '../../lib/handE';
import TestPreviewRenderer from '../../lib/testPreviewRenderer';
import {
  AXIS_LABELS, DIRECTION_LABELS, FRAME_LABELS, PARAM_HINTS, PARAM_LABELS, PENDULUM_HINTS, PENDULUM_LABELS,
  STANDARD, TEST_SET_NAME,
  TYPE_COLORS, TYPE_HELP, TYPE_LABELS, describeTest, draftProblem, newTest, paramProblem, testLabel,
  toTestSet,
} from '../../lib/testSets';
import { parseUrdf, robotModel, startPositions } from '../../lib/urdf';
import { VIEWS } from '../../lib/viewport';
import ViewControls from '../ViewControls';
import { PanelCard } from '../spheres/SpherePanels';

const UNSAVED = 'Der Testsatz ist nicht gespeichert. Trotzdem schließen? (Der Entwurf bleibt erhalten, bis die Seite neu lädt.)';
const OVERWRITE = (name) => `Den Testsatz ${name} gibt es schon – überschreiben? GraspSims Ergebnisse mit ihm gelten dann `
  + 'für die alte Fassung: ein Lauf testet die Szenen neu.';
// Setups always give their offset (graspsim/setups.py) - the inset is only a stand-in.
const INSET = 0.15;
const sceneFile = (scene) => `${scene.replace(/\/+$/, '')}/scene.yaml`;

function ParamField({
  param, name, value, onChange, label, hint,
}) {
  if (param.kind === 'direction' || param.kind === 'frame' || param.kind === 'axis') {
    return null;
  }
  const problem = paramProblem(param, value);
  return (
    <TextField
      size="small"
      type="number"
      label={label || PARAM_LABELS[name] || name}
      value={value ?? ''}
      onChange={(e) => onChange(e.target.value)}
      error={!!problem}
      helperText={problem || `${param.min} … ${param.max}${hint ? ` · ${hint}` : ''}`}
      inputProps={{ step: param.kind === 'int' ? 1 : 'any', min: param.min, max: param.max }}
    />
  );
}

function ChoiceField({
  label, value, choices, labels, onChange,
}) {
  return (
    <TextField select size="small" label={label} value={value ?? ''} onChange={(e) => onChange(e.target.value)}>
      {choices.map((choice) => <MenuItem key={choice} value={choice}>{labels?.[choice] || choice}</MenuItem>)}
    </TextField>
  );
}

// One test of the draft: its parameters, and moving or removing it (not the lift).
function TestCard({
  test, index, count, spec, robot, active, onChange, onMove, onRemove,
}) {
  const params = spec.parameters[test.type] || {};
  const set = (key) => (value) => onChange({ ...test, [key]: value });
  const frame = test.frame || 'world';
  const pendulum = test.type === 'pendulum' ? test.robots?.[robot] : null;
  const setPendulum = (key, value) => onChange({
    ...test, robots: { ...test.robots, [robot]: { ...test.robots?.[robot], [key]: value } },
  });
  return (
    <Card
      variant="outlined"
      sx={{
        borderLeft: 4,
        borderLeftColor: TYPE_COLORS[test.type],
        bgcolor: active ? 'action.selected' : 'background.paper',
        flexShrink: 0,
      }}
    >
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5, px: 1.25, pt: 1 }}>
        <Typography variant="subtitle2" sx={{ color: TYPE_COLORS[test.type] }}>{index + 1}.</Typography>
        <Tooltip title={TYPE_HELP[test.type] || ''}>
          <Typography variant="subtitle2" sx={{ flex: 1 }}>
            {testLabel(test)}
            <Typography component="span" variant="caption" color="text.secondary">{`  ${test.name}`}</Typography>
          </Typography>
        </Tooltip>
        {index > 0 && (
          <>
            <Tooltip title="Früher">
              <span><IconButton size="small" disabled={index <= 1} onClick={() => onMove(-1)}><ArrowUpwardIcon fontSize="small" /></IconButton></span>
            </Tooltip>
            <Tooltip title="Später">
              <span><IconButton size="small" disabled={index >= count - 1} onClick={() => onMove(1)}><ArrowDownwardIcon fontSize="small" /></IconButton></span>
            </Tooltip>
            <Tooltip title="Test entfernen">
              <IconButton size="small" onClick={onRemove}><DeleteOutlineIcon fontSize="small" /></IconButton>
            </Tooltip>
          </>
        )}
      </Box>
      <Typography variant="caption" color="text.secondary" sx={{ px: 1.25, display: 'block' }}>
        {describeTest(test, robot)}
      </Typography>
      <Box sx={{
        display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 1.25, p: 1.25, pt: 1,
      }}
      >
        {'frame' in params && (
          <ChoiceField label={PARAM_LABELS.frame} value={frame} choices={spec.frames} labels={FRAME_LABELS} onChange={set('frame')} />
        )}
        {'direction' in params && (
          <ChoiceField
            label={PARAM_LABELS.direction}
            value={test.direction}
            choices={spec.directions}
            labels={DIRECTION_LABELS[frame]}
            onChange={set('direction')}
          />
        )}
        {'shift_direction' in params && (
          <ChoiceField
            label={PARAM_LABELS.shift_direction}
            value={test.shift_direction}
            choices={spec.directions}
            labels={DIRECTION_LABELS[frame]}
            onChange={set('shift_direction')}
          />
        )}
        {'axis' in params && (
          <ChoiceField label={PARAM_LABELS.axis} value={test.axis} choices={spec.tcp_axes} labels={AXIS_LABELS} onChange={set('axis')} />
        )}
        {pendulum && (
          <>
            <ChoiceField
              label={`Gelenk (${robot})`}
              value={pendulum.joint}
              choices={spec.robot_joints[robot] || []}
              onChange={(value) => setPendulum('joint', value)}
            />
            <TextField
              size="small"
              type="number"
              label="Mitte (°, leer = wo es steht)"
              value={pendulum.center ?? ''}
              onChange={(e) => setPendulum('center', e.target.value)}
              helperText={`Für ${robot}; die anderen Roboter behalten ihre`}
            />
          </>
        )}
        {Object.entries(params).map(([key, param]) => (
          <ParamField
            key={key}
            name={key}
            param={param}
            value={test[key]}
            onChange={set(key)}
            label={test.type === 'pendulum' ? PENDULUM_LABELS[key] : undefined}
            hint={test.type === 'pendulum' ? PENDULUM_HINTS[key] : PARAM_HINTS[key]}
          />
        ))}
      </Box>
    </Card>
  );
}

function TestSetView({
  draft, setDraft, base, testSets, spec, setups, robotDefaults, scenes, values, running, onSaved, onTrial, onClose,
}) {
  const containerRef = useRef(null);
  const rendererRef = useRef(null);
  const handlers = useRef({});

  const usableSetups = setups.filter((s) => !s.error);
  const [setupName, setSetupName] = useState(
    () => (usableSetups.some((s) => s.name === values.setup) ? values.setup : usableSetups[0]?.name || ''),
  );
  const setup = usableSetups.find((s) => s.name === setupName) || null;
  const robot = setup?.robot || 'ur5e';
  const [scenePath, setScenePath] = useState(() => scenes[0]?.path || '');
  const scene = scenes.find((s) => s.path === scenePath) || null;
  const [objectName, setObjectName] = useState('');
  const [geometryNames, setGeometryNames] = useState([]);
  const [table, setTable] = useState(null);
  const [sceneLoad, setSceneLoad] = useState({ loading: false, error: '' });
  const [robotLoad, setRobotLoad] = useState({ loading: false, error: '' });
  const [projection, setProjection] = useState('perspective');
  const [showReach, setShowReach] = useState(true);
  const [playing, setPlaying] = useState(false);
  const [progress, setProgress] = useState({ index: 0, time: 0, duration: 0 });
  const [addAnchor, setAddAnchor] = useState(null);
  const [saving, setSaving] = useState(false);
  const [error, setError] = useState('');
  const [grasps, setGrasps] = useState(3);
  const [starting, setStarting] = useState(false);
  // The scene's objects as a trial sees them: grasp poses, trajectories planned
  const [trialObjects, setTrialObjects] = useState(null);

  const { name, tests } = draft;
  const problem = draftProblem(tests, spec);
  const nameProblem = !name ? 'Zum Speichern einen Namen vergeben'
    : !TEST_SET_NAME.test(name) ? 'Kleinbuchstaben, Ziffern und -'
      : name === STANDARD ? '„standard“ ist der eingebaute – bitte einen neuen Namen' : '';
  const dirty = JSON.stringify(draft) !== JSON.stringify(base);

  useEffect(() => {
    const renderer = new TestPreviewRenderer(containerRef.current, handlers);
    rendererRef.current = renderer;
    return () => {
      renderer.dispose();
      rendererRef.current = null;
    };
  }, []);

  handlers.current = {
    onProgress: setProgress,
    onPlaying: setPlaying,
  };

  // The setup's robot from the URDF of its cuRobo config (graspsim's), in the setup's start pose.
  const sphereConfig = robotDefaults?.[robot] || `${robot}.yml`;
  const home = setup?.home;
  useEffect(() => {
    if (!setup) return undefined;
    const controller = new AbortController();
    setRobotLoad({ loading: true, error: '' });
    rendererRef.current.clearRobot();
    (async () => {
      const config = await getConfig(sphereConfig, controller.signal);
      const urdf = parseUrdf(await getAssetText(config.urdf, controller.signal));
      return [config, robotModel(urdf, config)];
    })()
      .then(([config, model]) => {
        if (controller.signal.aborted) return;
        const joints = startPositions(model, config);
        Object.entries(home || {}).forEach(([joint, value]) => {
          if (joint in joints) joints[joint] = value;
        });
        rendererRef.current.setGripperYaw(gripperYaw(setup));
        rendererRef.current.setFingerExtension(fingerExtension(setup));
        rendererRef.current.setRobot(model, config.asset_root, joints, robot);
        setRobotLoad({ loading: false, error: '' });
      })
      .catch((e) => {
        if (!controller.signal.aborted) {
          setRobotLoad({ loading: false, error: errorMessage(e, `Der Roboter (${sphereConfig}) konnte nicht geladen werden.`) });
        }
      });
    return () => controller.abort();
  }, [sphereConfig, home, robot, setup]);

  // Table and objects of the scene, from the sampler.
  useEffect(() => {
    if (!scenePath) return undefined;
    const controller = new AbortController();
    const path = sceneFile(scenePath);
    setSceneLoad({ loading: true, error: '' });
    Promise.all([getSceneTable(path, controller.signal), getSceneGeometry(path, controller.signal)])
      .then(([tableData, geometry]) => {
        if (controller.signal.aborted) return;
        rendererRef.current.setScene(tableData, geometry.objects);
        setTable({ min: tableData.bounds[0], max: tableData.bounds[1] });
        const names = geometry.objects.map((o) => o.name);
        setGeometryNames(names);
        setObjectName((current) => (names.includes(current) ? current : names[0] || ''));
        setSceneLoad({ loading: false, error: '' });
      })
      .catch((e) => {
        if (controller.signal.aborted) return;
        rendererRef.current.clearScene();
        setTable(null);
        setGeometryNames([]);
        setSceneLoad({ loading: false, error: errorMessage(e, `${path} konnte nicht geladen werden.`) });
      });
    return () => controller.abort();
  }, [scenePath]);

  // Grasp poses and planned trajectories per object, for the setup of the preview.
  useEffect(() => {
    if (!scenePath || !setup) return undefined;
    const controller = new AbortController();
    setTrialObjects(null);
    getTrialObjects({ options: { ...values, setup: setup.name }, scene: scenePath, grasps: Number(grasps) || 1 }, controller.signal)
      .then((data) => {
        if (controller.signal.aborted) return;
        setTrialObjects(data);
        // Start at an object a trial can test: one with trajectories, else with grasp poses
        setObjectName((current) => {
          const entry = data.objects.find((o) => o.name === current);
          if (entry && (entry.trajectories || (entry.trajectories == null && entry.poses))) return current;
          const best = data.objects.find((o) => o.trajectories) || data.objects.find((o) => o.poses) || entry;
          return best ? best.name : current;
        });
      })
      .catch(() => {});
    return () => controller.abort();
  }, [scenePath, setupName, grasps]); // eslint-disable-line react-hooks/exhaustive-deps

  // The setup's placement of robot and scene.
  const placement = useMemo(() => (setup ? resolvePlacement(setupDraft(setup, INSET), INSET) : null), [setup]);
  useEffect(() => {
    if (!placement) return;
    rendererRef.current.setPlacement({
      yaw: placement.yaw,
      shift: table ? sceneShift(table, placement) : [0, 0],
      anchor: table ? anchorPoint(table, placement.anchor) : null,
    });
  }, [placement, table]);
  useEffect(() => { rendererRef.current.fitAll(VIEWS.iso); }, [table]);

  // The draft's paths from the chosen object.
  const objectIndex = Math.max(0, geometryNames.indexOf(objectName));
  useEffect(() => { rendererRef.current.setTests(tests, objectIndex); }, [tests, objectIndex, table, setupName]);
  useEffect(() => { rendererRef.current.setReachVisible(showReach); }, [showReach]);

  // ---- edits ----------------------------------------------------------------------------------

  const setTests = (next) => setDraft({ ...draft, tests: next });
  const changeTest = (index, test) => setTests(tests.map((t, i) => (i === index ? test : t)));
  const moveTest = (index, step) => {
    const next = [...tests];
    const [test] = next.splice(index, 1);
    next.splice(index + step, 0, test);
    setTests(next);
  };
  const removeTest = (index) => setTests(tests.filter((_t, i) => i !== index));
  const addTest = (type) => {
    setAddAnchor(null);
    setTests([...tests, newTest(type, tests, spec)]);
  };

  const close = () => {
    if (!dirty || window.confirm(UNSAVED)) onClose();
  };

  const save = async () => {
    if (nameProblem || problem || saving) return;
    if (testSets.some((t) => t.name === name) && name !== base.name && !window.confirm(OVERWRITE(name))) return;
    if (name === base.name && dirty && !window.confirm(OVERWRITE(name))) return;
    setSaving(true);
    setError('');
    try {
      const result = await saveTestSet(toTestSet(name, tests, spec));
      onSaved(result);
    } catch (e) {
      setError(errorMessage(e, 'Speichern fehlgeschlagen.'));
      setSaving(false);
    }
  };

  // The trial: the draft with the preview's setup, scene and object - the form's other options.
  const graspsimObject = scene ? scene.object_names.indexOf(objectName) : -1;
  const trialObject = trialObjects?.objects.find((o) => o.name === objectName);
  const trialHint = running ? 'GraspSim läuft – erst stoppen.'
    : !setup ? 'Für den Probelauf eine Aufstellung wählen.'
      : !scene ? 'Keine Szene im Szenen-Verzeichnis.'
        : graspsimObject < 0 ? 'Das Objekt gibt es in GraspSims Szenenliste nicht.'
          : trialObject?.poses === 0 ? `${objectName} hat keine Greifposen – ein anderes Objekt wählen.`
            : problem || '';
  const trialNote = !trialHint && trialObject && !trialObject.trajectories
    ? 'Für dieses Objekt ist noch keine Trajektorie geplant – der Probelauf plant sie (dauert länger, findet cuRobo '
      + 'keinen Weg, gibt es nichts zu testen).'
    : '';
  const objectLabel = (name) => {
    const entry = trialObjects?.objects.find((o) => o.name === name);
    if (!entry) return name;
    if (entry.poses === 0) return `${name} · keine Greifposen`;
    const trajectories = entry.trajectories == null ? 'nicht geplant' : `${entry.trajectories} Trajektorien`;
    return `${name} · ${entry.poses ?? '?'} Posen · ${trajectories}`;
  };
  const trial = async () => {
    if (trialHint || starting) return;
    setStarting(true);
    setError('');
    try {
      const result = await startTrial({
        options: { ...values, setup: setup.name },
        testSet: toTestSet(TEST_SET_NAME.test(name) && name !== STANDARD ? name : 'probelauf', tests, spec),
        scene: scene.path,
        object: graspsimObject,
        grasps: Number(grasps) || 1,
      });
      onTrial(result);
    } catch (e) {
      setError(errorMessage(e, 'Probelauf nicht gestartet.'));
    } finally {
      setStarting(false);
    }
  };

  const onKey = useRef(null);
  onKey.current = (e) => {
    const { target } = e;
    if (target instanceof HTMLElement && ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName)) return;
    if (e.key === 'Escape') close();
  };
  useEffect(() => {
    const listener = (e) => onKey.current(e);
    window.addEventListener('keydown', listener);
    return () => window.removeEventListener('keydown', listener);
  }, []);

  const types = (spec.types || []).filter((type) => type !== 'lift');
  const loadError = sceneLoad.error || robotLoad.error;
  const fmtTime = (t) => `${t.toFixed(1)} s`;

  return (
    <Box sx={{ height: '100%', display: 'flex', flexDirection: 'column', bgcolor: 'background.default' }}>
      <Box
        sx={{
          display: 'flex', alignItems: 'center', gap: 1.5, px: 2, py: 1, flexWrap: 'wrap',
          bgcolor: 'background.paper', borderBottom: 1, borderColor: 'divider',
        }}
      >
        <Typography variant="h6" noWrap sx={{ flexShrink: 0 }}>Tests einstellen</Typography>
        <Tooltip title="Name des Testsatzes: wie eine Aufstellung einmal für alle Szenen gespeichert, in test_sets/<Name>.json – GraspSims Ergebnisse mit ihm je Szene in dataset.<Name>.json.">
          <TextField
            size="small"
            label="Testsatz"
            value={name}
            onChange={(e) => setDraft({ ...draft, name: e.target.value.trim().toLowerCase() })}
            error={!!name && !!nameProblem}
            helperText={nameProblem || ' '}
            placeholder="z. B. kurz-ur5e"
            sx={{ width: 230, '& .MuiFormHelperText-root': { position: 'absolute', top: '100%', m: 0, whiteSpace: 'nowrap' } }}
          />
        </Tooltip>
        <Box sx={{ flex: 1 }} />
        {dirty && <Chip size="small" color="warning" label="nicht gespeichert" />}
        <Tooltip title={`Zurück auf ${!base.name ? 'den Standard' : `den gespeicherten Testsatz ${base.name}`}`}>
          <span><Button startIcon={<RestartAltIcon />} disabled={!dirty} onClick={() => setDraft(base)}>Verwerfen</Button></span>
        </Tooltip>
        <Tooltip title={running ? 'GraspSim läuft – erst stoppen.' : `Speichert test_sets/${name || '<Name>'}.json – für alle Szenen, die Vorschau-Szene ist nur zur Orientierung – und stellt GraspSim darauf ein.`}>
          <span>
            <Button
              variant="contained"
              startIcon={saving ? <CircularProgress size={16} color="inherit" /> : <SaveIcon />}
              disabled={running || saving || !!nameProblem || !!problem}
              onClick={save}
            >
              Speichern & verwenden
            </Button>
          </span>
        </Tooltip>
        <Tooltip title="Schließen (Esc)">
          <IconButton onClick={close}><CloseIcon /></IconButton>
        </Tooltip>
      </Box>

      {error && <Alert severity="error" onClose={() => setError('')} sx={{ mx: 2, mt: 1.5 }}>{error}</Alert>}

      <Box sx={{
        flex: 1, minHeight: 0, display: 'flex', flexDirection: { xs: 'column', md: 'row' }, gap: 1.5, p: 1.5,
      }}
      >
        <Box sx={{
          width: { xs: '100%', md: 400 }, flexShrink: 0, overflow: 'auto', display: 'flex', flexDirection: 'column', gap: 1,
        }}
        >
          {tests.map((test, index) => (
            <TestCard
              key={test.name}
              test={test}
              index={index}
              count={tests.length}
              spec={spec}
              robot={robot}
              active={(playing || progress.time > 0) && progress.index === index}
              onChange={(next) => changeTest(index, next)}
              onMove={(step) => moveTest(index, step)}
              onRemove={() => removeTest(index)}
            />
          ))}
          <Button variant="outlined" startIcon={<AddIcon />} onClick={(e) => setAddAnchor(e.currentTarget)} sx={{ flexShrink: 0 }}>
            Test hinzufügen
          </Button>
          <Menu anchorEl={addAnchor} open={!!addAnchor} onClose={() => setAddAnchor(null)}>
            {types.map((type) => (
              <MenuItem key={type} onClick={() => addTest(type)} sx={{ maxWidth: 380, whiteSpace: 'normal' }}>
                <ListItemText
                  primary={TYPE_LABELS[type] || type}
                  secondary={TYPE_HELP[type]}
                  primaryTypographyProps={{ sx: { color: TYPE_COLORS[type], fontWeight: 600 } }}
                />
              </MenuItem>
            ))}
          </Menu>
          {problem && <Alert severity="error" sx={{ flexShrink: 0 }}>{problem}</Alert>}
        </Box>

        <Card sx={{ flex: 1, minWidth: 0, minHeight: 360, display: 'flex', flexDirection: 'column' }}>
          <Box sx={{
            p: 1, display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 1.5,
          }}
          >
            <TextField
              select
              size="small"
              label="Aufstellung (Vorschau)"
              value={setup ? setupName : ''}
              onChange={(e) => setSetupName(e.target.value)}
              sx={{ minWidth: 180 }}
            >
              {usableSetups.map((s) => <MenuItem key={s.name} value={s.name}>{`${s.name} (${s.robot})`}</MenuItem>)}
            </TextField>
            <TextField
              select
              size="small"
              label="Szene (Vorschau)"
              value={scene ? scenePath : ''}
              onChange={(e) => setScenePath(e.target.value)}
              sx={{ minWidth: 140 }}
            >
              {scenes.map((s) => <MenuItem key={s.path} value={s.path}>{s.name}</MenuItem>)}
            </TextField>
            <TextField
              select
              size="small"
              label="Objekt (Startpunkt)"
              value={geometryNames.includes(objectName) ? objectName : ''}
              onChange={(e) => setObjectName(e.target.value)}
              sx={{ minWidth: 150, maxWidth: 360 }}
              SelectProps={{ renderValue: (n) => n }}
            >
              {geometryNames.map((n) => <MenuItem key={n} value={n}>{objectLabel(n)}</MenuItem>)}
            </TextField>
            <ViewControls
              rendererRef={{ current: { fit: (direction) => rendererRef.current?.fitAll(direction) } }}
              projection={projection}
              onProjectionChange={(value) => {
                setProjection(value);
                rendererRef.current?.setProjection(value);
              }}
            />
            <FormControlLabel
              control={<Switch size="small" checked={showReach} onChange={(e) => setShowReach(e.target.checked)} />}
              label="Reichweite"
            />
          </Box>
          <Box sx={{
            px: 1.5, pb: 0.5, display: 'flex', alignItems: 'center', gap: 1.5,
          }}
          >
            <IconButton
              size="small"
              color="primary"
              onClick={() => (playing ? rendererRef.current.pause() : rendererRef.current.play())}
            >
              {playing ? <PauseIcon /> : <PlayArrowIcon />}
            </IconButton>
            <Slider
              size="small"
              min={0}
              max={progress.duration || 1}
              step={0.01}
              value={Math.min(progress.time, progress.duration || 1)}
              onChange={(_e, value) => {
                rendererRef.current.pause();
                rendererRef.current.seek(value);
              }}
              sx={{ flex: 1 }}
            />
            <Typography variant="caption" sx={{ fontVariantNumeric: 'tabular-nums', minWidth: 160, textAlign: 'right' }}>
              {progress.duration ? `${progress.index + 1}. ${testLabel(tests[progress.index])} · ${fmtTime(progress.time)} / ${fmtTime(progress.duration)}` : '–'}
            </Typography>
          </Box>
          <Box sx={{ position: 'relative', flex: 1, minHeight: 0 }}>
            <Box ref={containerRef} sx={{ position: 'absolute', inset: 0 }} />
            {(!setup || sceneLoad.loading || robotLoad.loading || loadError) && (
              <Box sx={{
                position: 'absolute', inset: 0, display: 'flex', flexDirection: 'column', gap: 1, alignItems: 'center', justifyContent: 'center', p: 3, pointerEvents: 'none',
              }}
              >
                {!setup && (
                  <Alert severity="info">
                    Für die Vorschau eine Aufstellung anlegen (Seite „Robot Config“) – sie stellt Roboter und
                    Szene zueinander.
                  </Alert>
                )}
                {sceneLoad.loading && <CircularProgress />}
                {sceneLoad.error && <Alert severity="error">{sceneLoad.error}</Alert>}
                {robotLoad.error && <Alert severity="error">{robotLoad.error}</Alert>}
              </Box>
            )}
            <Typography
              variant="caption"
              color="text.secondary"
              sx={{
                position: 'absolute', left: 8, right: 8, bottom: 6, pointerEvents: 'none', textShadow: '0 0 3px #F1F3F5',
              }}
            >
              Bahn des TCP ab der Oberseite des Objekts (Näherung: die Griffe liegen verschieden), jeder Test in seiner Farbe,
              nummeriert · Blau: Reichweite des Flanschs, Hand nach unten angenommen – rot, wo die Bahn darüber hinaus
              führt · Pendel an der Startpose gezeigt (im Test: an der gehobenen Griffpose) · Ob Lula die Bahn wirklich
              schafft, zeigt der Probelauf.
            </Typography>
          </Box>
        </Card>

        <Box sx={{
          width: { xs: '100%', md: 300 }, flexShrink: 0, overflow: 'auto', display: 'flex', flexDirection: 'column', gap: 1.5,
        }}
        >
          <PanelCard title="Probelauf in Isaac Sim">
            <Typography variant="body2">
              GraspSim testet zufällige Griffe des Objekts mit diesem Entwurf, in jedem Probelauf dieselben – Aufstellung,
              Szene und Objekt wie in der Vorschau, sonst die Optionen der Seite. Gespeichert wird nichts; zu sehen im Livestream.
            </Typography>
            <TextField
              size="small"
              type="number"
              label="Griffe (Trajektorien)"
              value={grasps}
              onChange={(e) => setGrasps(e.target.value)}
              inputProps={{ min: 1, max: 25, step: 1 }}
              helperText="Geplante werden genommen, sonst für dieses Objekt neu geplant"
            />
            <Tooltip title={trialHint || 'Startet den Probelauf und schließt den Editor – der Entwurf bleibt erhalten.'}>
              <span>
                <Button
                  fullWidth
                  variant="contained"
                  color="secondary"
                  startIcon={starting ? <CircularProgress size={16} color="inherit" /> : <ScienceIcon />}
                  disabled={!!trialHint || starting}
                  onClick={trial}
                >
                  Probelauf starten
                </Button>
              </span>
            </Tooltip>
            {trialHint && !running && <Typography variant="caption" color="text.secondary">{trialHint}</Typography>}
            {trialNote && <Typography variant="caption" color="text.secondary">{trialNote}</Typography>}
            {trialObject && (
              <Typography variant="caption" color="text.secondary">
                {`${objectName}: ${trialObject.poses ?? '?'} Greifposen${trialObjects.grasps ? ` (${trialObjects.grasps})` : ''}, `}
                {trialObject.trajectories == null ? 'nichts geplant' : `${trialObject.trajectories} Trajektorien für den Probelauf`}
                {trialObjects.planned ? ` (${trialObjects.planned})` : ''}
              </Typography>
            )}
          </PanelCard>
          <PanelCard title="So läuft ein Testsatz">
            <Typography variant="body2">
              Nach dem Schließen durchläuft jeder Griff die Tests von oben nach unten; wo er das Objekt verliert, endet
              er. Seine Stufe ist die Zahl der bestandenen Tests. Heben ist immer der erste – danach sind Tisch und
              andere Objekte weg.
            </Typography>
            <Typography variant="body2">
              Richtung im Bezug <b>Roboter</b>: „vom Roboter weg“ ist waagrecht von der Basis zum Griff, „nach links“
              quer dazu – gleich gemeint bei jeder Aufstellung. <b>Welt</b>: die Achsen des Tischs.
            </Typography>
            <Typography variant="body2">
              Ergebnisse: Standard in dataset.json, jeder andere Testsatz in dataset.&lt;Name&gt;.json – die Demo-Aufnahme (Sim)
              wählt, aus welchem sie aufnimmt.
            </Typography>
          </PanelCard>
        </Box>
      </Box>
    </Box>
  );
}

/**
 * graspsim's test set seen and set without Isaac Sim (graspsim/test_sets.py): the tests in their
 * order with their parameters, the TCP's path through them in 3D from an object of a scene,
 * placed as a setup has it, a trial run of the draft in Isaac Sim, and saving it under a name.
 * The draft lives with the caller (`draft`, `setDraft`), so that it outlasts a trial run.
 */
export default function TestSetDialog({ open, ...props }) {
  return (
    <Dialog open={open} fullScreen disableEscapeKeyDown>
      {open && <TestSetView {...props} />}
    </Dialog>
  );
}
