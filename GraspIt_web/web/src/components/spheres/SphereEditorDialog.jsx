import React, {
  useCallback, useEffect, useMemo, useRef, useState,
} from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  Chip,
  CircularProgress,
  Dialog,
  IconButton,
  ListSubheader,
  MenuItem,
  Snackbar,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import CloseIcon from '@mui/icons-material/Close';
import InfoOutlinedIcon from '@mui/icons-material/InfoOutlined';
import RedoIcon from '@mui/icons-material/Redo';
import SaveIcon from '@mui/icons-material/Save';
import UndoIcon from '@mui/icons-material/Undo';
import { errorMessage } from '../../api/client';
import {
  configLabel, getAssetText, getConfig, getConfigs, saveSpheres,
} from '../../api/spheres';
import useSphereEdits from '../../hooks/useSphereEdits';
import { gripperYaw, handEMount } from '../../lib/handE';
import RobotRenderer from '../../lib/robotRenderer';
import {
  IGNORED_COLOR, LINK_COLORS, addSphere, checkedPairs, collisionRules, newRadius, removeSphere, round, setSphere,
} from '../../lib/spheres';
import { loadStored, store } from '../../lib/storage';
import {
  drivenJoints, parseUrdf, robotModel, startPositions,
} from '../../lib/urdf';
import { VIEWS } from '../../lib/viewport';
import ViewControls from '../ViewControls';
import {
  CollisionPanel, DisplayPanel, JointPanel, LinkPanel, SelectedSpherePanel,
} from './SpherePanels';

const DISPLAY_KEY = 'spheres.display';
// A see-through robot by default: spheres inside it show, and how far each one reaches out.
const DISPLAY_DEFAULTS = {
  meshMode: 'visual', robotOpacity: 0.6, sphereOpacity: 0.55, frames: false, collisions: true, buffer: false, gizmoSpace: 'local',
};
const RADIUS_STEP = 0.001;
const UNSAVED = 'Die Änderungen an den Sphären sind nicht gespeichert. Verwerfen?';

const bufferOf = (config, link) => {
  const buffer = config.collision_sphere_buffer;
  return typeof buffer === 'number' ? buffer : (buffer?.[link] ?? 0);
};

// Pairs and depths to 0.1 mm: a drag only re-renders the list when what it shows changes.
const hitsKey = (hits) => hits.map((h) => `${h.a.link}${h.a.index}${h.b.link}${h.b.index}${Math.round(h.depth * 1e4)}`).join('|');

/**
 * The links the panel lists: those with spheres in the file's order, then collision links without
 * any, then links that got their first sphere here. A link keeps its colour while editing.
 */
function linkInfos(config, model, spheres) {
  const collision = new Set(config.collision_link_names);
  const replaced = new Set(Object.keys(config.extra_collision_spheres));
  const tree = new Set(model.order);
  const names = [...new Set([...Object.keys(config.spheres), ...config.collision_link_names, ...Object.keys(spheres)])];
  return names.map((name, i) => ({
    name,
    color: collision.has(name) ? LINK_COLORS[i % LINK_COLORS.length] : IGNORED_COLOR,
    count: spheres[name]?.length ?? 0,
    inCollision: collision.has(name),
    inRobot: tree.has(name),
    replaced: replaced.has(name),
    missing: collision.has(name) && !(name in spheres) && !replaced.has(name),
  }));
}

// What would trip cuRobo up before its self-collision check ever runs.
function configProblems(config, model, links) {
  const problems = [...model.warnings];
  const missing = links.filter((l) => l.missing).map((l) => l.name);
  if (missing.length) problems.push(`In collision_link_names ohne Sphären: ${missing.join(', ')} – cuRobo bricht beim Laden ab.`);
  const ignoredLinks = links.filter((l) => !l.inCollision && l.count).map((l) => l.name);
  if (ignoredLinks.length) problems.push(`Sphären außerhalb von collision_link_names (cuRobo lässt sie weg): ${ignoredLinks.join(', ')}.`);
  const unknown = links.filter((l) => !l.inRobot).map((l) => l.name);
  if (unknown.length) problems.push(`Nicht im URDF: ${unknown.join(', ')}.`);
  return problems;
}

function SphereEditor({ initialConfig, gripper, onClose }) {
  const containerRef = useRef(null);
  const rendererRef = useRef(null);
  const handlers = useRef({});

  const [listing, setListing] = useState(null);
  const [listError, setListError] = useState('');
  const [configId, setConfigId] = useState('');
  const [reloads, setReloads] = useState(0);
  const [config, setConfig] = useState(null);
  const [model, setModel] = useState(null);
  const [version, setVersion] = useState('');
  const [loading, setLoading] = useState(false);
  const [loadError, setLoadError] = useState('');

  const edits = useSphereEdits();
  const { spheres } = edits;
  const [selection, setSelection] = useState(null);       // { link, index }
  const [activeLink, setActiveLink] = useState(null);
  const [live, setLive] = useState(null);                 // the dragged sphere's centre
  const [joints, setJoints] = useState({});
  const [hidden, setHidden] = useState(() => new Set());
  const [hits, setHits] = useState([]);
  const [meshes, setMeshes] = useState(null);
  const [display, setDisplay] = useState(() => ({ ...DISPLAY_DEFAULTS, ...loadStored(DISPLAY_KEY) }));
  const [projection, setProjection] = useState('perspective');
  const [saving, setSaving] = useState(false);
  const [notice, setNotice] = useState(null);             // { severity, text, reload }
  // The gripper as the page's setup mounts it: fingers along tool0's y or x (graspsim/setups.py)
  const [fingerAxis, setFingerAxis] = useState(gripper?.fingerAxis || 'y');

  const changeDisplay = (patch) => setDisplay((current) => {
    const next = { ...current, ...patch };
    store(DISPLAY_KEY, next);
    return next;
  });

  useEffect(() => {
    const renderer = new RobotRenderer(containerRef.current, handlers);
    rendererRef.current = renderer;
    return () => {
      renderer.dispose();
      rendererRef.current = null;
    };
  }, []);

  // The configs, once; the one asked for when the editor opened (that of the page's robot) if it
  // is there - the page may still learn its robot's config while the editor is open.
  const firstConfig = useRef(initialConfig);
  useEffect(() => {
    let cancelled = false;
    const wanted = firstConfig.current;
    getConfigs()
      .then((data) => {
        if (cancelled) return;
        setListing(data);
        const usable = data.configs.filter((c) => !c.error);
        const chosen = usable.find((c) => c.id === wanted) || usable[0];
        if (chosen) setConfigId(chosen.id);
        if (wanted && chosen?.id !== wanted) {
          setNotice({
            severity: 'info',
            text: `${configLabel(wanted)} gibt es nicht (oder sie lässt sich nicht lesen) – gezeigt: ${configLabel(chosen?.id) ?? 'nichts'}.`,
          });
        }
      })
      .catch((e) => {
        if (!cancelled) setListError(errorMessage(e, 'Die Robot-Configs konnten nicht geladen werden.'));
      });
    return () => { cancelled = true; };
  }, []);

  // One config: its spheres, and its URDF as the robot cuRobo builds from it.
  const { load } = edits;
  useEffect(() => {
    if (!configId) return undefined;
    const controller = new AbortController();
    setLoading(true);
    setLoadError('');
    setConfig(null);
    setModel(null);
    setSelection(null);
    setLive(null);
    setHits([]);
    setMeshes(null);
    setHidden(new Set());
    rendererRef.current?.clearRobot();
    (async () => {
      const data = await getConfig(configId, controller.signal);
      const urdf = parseUrdf(await getAssetText(data.urdf, controller.signal));
      return [data, robotModel(urdf, data)];
    })()
      .then(([data, robot]) => {
        if (controller.signal.aborted) return;
        const positions = startPositions(robot, data);
        const renderer = rendererRef.current;
        renderer.setRobot(robot, data.asset_root);
        renderer.setJointPositions(positions);
        const links = linkInfos(data, robot, data.spheres);
        renderer.setSpheres(data.spheres, Object.fromEntries(links.map((l) => [l.name, l.color])));
        renderer.fitRobot(VIEWS.iso);
        load(data.spheres);
        setConfig(data);
        setVersion(data.version);
        setModel(robot);
        setJoints(positions);
        setActiveLink(links.find((l) => l.inRobot && l.count)?.name ?? robot.base);
      })
      .catch((e) => {
        if (!controller.signal.aborted) setLoadError(errorMessage(e, `${configLabel(configId)} konnte nicht geladen werden.`));
      })
      .finally(() => {
        if (!controller.signal.aborted) setLoading(false);
      });
    return () => controller.abort();
  }, [configId, reloads, load]);

  const links = useMemo(() => (config && model ? linkInfos(config, model, spheres) : []), [config, model, spheres]);
  const colors = useMemo(() => Object.fromEntries(links.map((l) => [l.name, l.color])), [links]);
  const rules = useMemo(() => (config ? collisionRules(config) : null), [config]);
  const driven = useMemo(() => (model ? drivenJoints(model) : []), [model]);
  const problems = useMemo(() => (config && model ? configProblems(config, model, links) : []), [config, model, links]);
  const pairs = useMemo(() => (rules ? checkedPairs(spheres, rules) : 0), [rules, spheres]);
  const colliding = useMemo(
    () => new Set(hits.flatMap((h) => [`${h.a.link}\n${h.a.index}`, `${h.b.link}\n${h.b.index}`])),
    [hits],
  );
  const selected = selection ? spheres[selection.link]?.[selection.index] ?? null : null;
  // Only a robot with the Hand-E on its flange has a gripper to turn
  const turnable = useMemo(() => !!(model && handEMount(model)), [model]);

  // The renderer follows the state.
  useEffect(() => { if (model) rendererRef.current.setSpheres(spheres, colors); }, [model, spheres, colors]);
  useEffect(() => { if (model) rendererRef.current.setJointPositions(joints); }, [model, joints]);
  useEffect(() => {
    rendererRef.current.setGripperYaw(turnable ? gripperYaw({ finger_axis: fingerAxis }) : 0, config?.ee_link);
  }, [model, config, turnable, fingerAxis]);
  useEffect(() => { rendererRef.current.select(selection); }, [model, selection]);
  useEffect(() => { rendererRef.current.setActiveLink(activeLink); }, [model, activeLink]);
  useEffect(() => { rendererRef.current.setHiddenLinks(hidden); }, [model, hidden]);
  useEffect(() => { rendererRef.current.setCollisionRules(display.collisions ? rules : null); }, [rules, display.collisions]);
  useEffect(() => {
    rendererRef.current.setRadiusOffset(config && display.buffer ? (link) => bufferOf(config, link) : null);
  }, [config, display.buffer]);
  useEffect(() => {
    const renderer = rendererRef.current;
    renderer.setMeshMode(display.meshMode);
    renderer.setRobotOpacity(display.robotOpacity);
    renderer.setSphereOpacity(display.sphereOpacity);
    renderer.setFramesVisible(display.frames);
    renderer.setGizmoSpace(display.gizmoSpace);
  }, [model, display]);

  // A selection that undo, redo or a delete took away.
  useEffect(() => {
    if (selection && !spheres[selection.link]?.[selection.index]) setSelection(null);
  }, [spheres, selection]);

  // ---- edits ----------------------------------------------------------------------------------

  const select = useCallback((link, index) => {
    setSelection(index === null ? null : { link, index });
    if (link) setActiveLink(link);
  }, []);

  const addAt = (link, center, radius) => {
    const index = spheres[link]?.length ?? 0;
    edits.edit((s) => addSphere(s, link, { center: center.map(round), radius }));
    select(link, index);
  };

  const changeSelected = (patch, key) => {
    if (!selection) return;
    const { link, index } = selection;
    edits.edit((s) => {
      const sphere = s[link]?.[index];
      if (!sphere) return s;
      const next = { ...sphere, ...patch };
      if (next.radius <= 0) next.radius = 0.0005;
      return setSphere(s, link, index, next);
    }, `${key}:${link}:${index}`);
  };

  const duplicate = () => {
    if (!selected) return;
    // Beside the original, along the link's x axis, so both stay visible.
    addAt(selection.link, [selected.center[0] + selected.radius, selected.center[1], selected.center[2]], selected.radius);
  };

  const remove = () => {
    if (!selection) return;
    const { link, index } = selection;
    edits.edit((s) => removeSphere(s, link, index));
    const left = (spheres[link]?.length ?? 1) - 1;
    setSelection(left > 0 ? { link, index: Math.min(index, left - 1) } : null);
  };

  const addToActive = () => {
    if (!activeLink) return;
    addAt(activeLink, rendererRef.current.linkCenter(activeLink), newRadius(spheres, activeLink, selection));
  };

  handlers.current = {
    onSelect: select,
    onMove: (link, index, center) => setLive({ link, index, center }),
    onMoveEnd: (link, index, center) => {
      setLive(null);
      edits.edit((s) => {
        const sphere = s[link]?.[index];
        const rounded = center.map(round);
        if (!sphere || rounded.every((v, i) => v === sphere.center[i])) return s;
        return setSphere(s, link, index, { ...sphere, center: rounded });
      });
    },
    // A double click on the robot: a sphere touching the surface there from inside.
    onAddAt: (link, point, normal) => {
      const radius = newRadius(spheres, link, selection);
      addAt(link, point.map((p, i) => p - normal[i] * radius), radius);
    },
    onMeshes: setMeshes,
    onCollisions: (list) => setHits((current) => (hitsKey(current) === hitsKey(list) ? current : list)),
  };

  // ---- save, switch, close --------------------------------------------------------------------

  const save = async () => {
    if (!config || saving || !edits.dirty) return;
    const sent = spheres;
    setSaving(true);
    try {
      const result = await saveSpheres(config.id, version, sent);
      setVersion(result.version);
      edits.markSaved(sent);
      setNotice({
        severity: 'success',
        text: result.backup ? `${result.message} – die Fassung davor liegt in robot_spheres/backups/${result.backup}` : result.message,
      });
    } catch (e) {
      setNotice({ severity: 'error', text: errorMessage(e, 'Speichern fehlgeschlagen.'), reload: e?.response?.status === 409 });
    } finally {
      setSaving(false);
    }
  };

  const chooseConfig = (next) => {
    if (next === configId || (edits.dirty && !window.confirm(UNSAVED))) return;
    setConfigId(next);
  };

  const reload = () => {
    setNotice(null);
    setReloads((n) => n + 1);
  };

  const close = () => {
    if (!edits.dirty || window.confirm(UNSAVED)) onClose();
  };

  useEffect(() => {
    if (!edits.dirty) return undefined;
    const warn = (e) => {
      e.preventDefault();
      e.returnValue = '';
    };
    window.addEventListener('beforeunload', warn);
    return () => window.removeEventListener('beforeunload', warn);
  }, [edits.dirty]);

  // Keys: the latest handler, registered once.
  const onKey = useRef(null);
  onKey.current = (e) => {
    const mod = e.ctrlKey || e.metaKey;
    const key = e.key.toLowerCase();
    if (mod && key === 's') {
      e.preventDefault();
      save();
      return;
    }
    const { target } = e;
    if (target instanceof HTMLElement && (target.isContentEditable || ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName))) return;
    if (mod && key === 'z') {
      e.preventDefault();
      if (e.shiftKey) edits.redo(); else edits.undo();
    } else if (mod && key === 'y') {
      e.preventDefault();
      edits.redo();
    } else if (mod && key === 'd') {
      e.preventDefault();
      duplicate();
    } else if (e.key === 'Delete' || e.key === 'Backspace') {
      remove();
    } else if (e.key === 'Escape') {
      if (selection) setSelection(null); else close();
    } else if ((e.key === '+' || e.key === '-') && selected) {
      changeSelected({ radius: round(selected.radius + (e.key === '+' ? RADIUS_STEP : -RADIUS_STEP)) }, 'radius');
    }
  };
  useEffect(() => {
    const listener = (e) => onKey.current(e);
    window.addEventListener('keydown', listener);
    return () => window.removeEventListener('keydown', listener);
  }, []);

  // ---- layout ---------------------------------------------------------------------------------

  const configs = listing?.configs ?? [];
  const shared = config?.source.shared_with ?? [];
  const bufferLabel = config && (typeof config.collision_sphere_buffer === 'number'
    ? (config.collision_sphere_buffer ? `${(config.collision_sphere_buffer * 1000).toFixed(1)} mm` : null)
    : 'pro Glied');
  const meshNote = meshes && (meshes.loaded + meshes.failed.length < meshes.total
    ? `Meshes ${meshes.loaded}/${meshes.total} …` : null);

  return (
    <Box sx={{ height: '100%', display: 'flex', flexDirection: 'column', bgcolor: 'background.default' }}>
      <Box
        sx={{
          display: 'flex', alignItems: 'center', gap: 1.5, px: 2, py: 1,
          bgcolor: 'background.paper', borderBottom: 1, borderColor: 'divider',
        }}
      >
        <Typography variant="h6" noWrap sx={{ flexShrink: 0 }}>Kollisionssphären</Typography>
        <TextField
          select
          size="small"
          label="Robot-Config (cuRobo)"
          value={configs.some((c) => c.id === configId) ? configId : ''}
          onChange={(e) => chooseConfig(e.target.value)}
          SelectProps={{ renderValue: configLabel, MenuProps: { PaperProps: { sx: { maxWidth: 560 } } } }}
          sx={{ minWidth: 220, flexShrink: 0 }}
        >
          {(listing?.roots ?? []).flatMap((root) => [
            <ListSubheader key={`root:${root.id}`} sx={{ lineHeight: '32px' }}>
              {root.label} – {root.path}
            </ListSubheader>,
            ...configs.filter((c) => c.root === root.id).map((c) => (
              <MenuItem key={c.id} value={c.id} disabled={!!c.error}>
                <Box sx={{ display: 'flex', flexDirection: 'column', minWidth: 0 }}>
                  <span>{c.name}</span>
                  <Typography variant="caption" color="text.secondary" sx={{ whiteSpace: 'normal' }}>
                    {c.error || `${c.spheres} Sphären · ${c.collision_links} Glieder · ${c.sphere_file || 'in der Config'}`}
                  </Typography>
                </Box>
              </MenuItem>
            )),
          ])}
        </TextField>
        <Box sx={{ flex: 1, minWidth: 0 }}>
          {config && (
            <Tooltip title={config.source.path} placement="bottom-start">
              <Typography variant="body2" color="text.secondary" noWrap>
                Speichert in <b>{config.source.file}</b>
                {config.source.kind === 'inline' ? ' (collision_spheres der Config)' : ''}
              </Typography>
            </Tooltip>
          )}
          {shared.length > 0 && (
            <Typography variant="caption" component="div" color="warning.main" noWrap>
              Diese Sphärendatei nutzen auch: {shared.map(configLabel).join(', ')}
            </Typography>
          )}
        </Box>
        <Tooltip
          title={(
            <>
              Die Sphären kommen aus den Robot-Configs von cuRobo (CUROBO_CONTENT_DIR in .env) und von graspsim
              (graspsim/robot_configs/curobo), der Roboter aus deren urdf_path – ganz ohne Isaac Sim. Gespeichert wird nur
              der Block collision_spheres; was sich nicht geändert hat, bleibt Zeile für Zeile, wie es war. Jede vorherige
              Fassung landet in robot_spheres/backups/.
              <br />
              <br />
              graspsim im Container nimmt für die Franka graspsims eigene franka.yml, für die UR5e die ur5e.yml des cuRobo
              in seinem Image – nicht die aus CUROBO_CONTENT_DIR.
            </>
          )}
        >
          <InfoOutlinedIcon fontSize="small" sx={{ color: 'text.secondary' }} />
        </Tooltip>
        {edits.dirty && <Chip size="small" color="warning" label="ungespeichert" />}
        <Tooltip title="Rückgängig (Strg+Z)">
          <span><IconButton onClick={edits.undo} disabled={!edits.canUndo}><UndoIcon /></IconButton></span>
        </Tooltip>
        <Tooltip title="Wiederholen (Strg+Y)">
          <span><IconButton onClick={edits.redo} disabled={!edits.canRedo}><RedoIcon /></IconButton></span>
        </Tooltip>
        <Tooltip title="Strg+S">
          <span>
            <Button
              variant="contained"
              startIcon={saving ? <CircularProgress size={16} color="inherit" /> : <SaveIcon />}
              disabled={!config || !edits.dirty || saving}
              onClick={save}
            >
              Speichern
            </Button>
          </span>
        </Tooltip>
        <Tooltip title="Schließen (Esc)">
          <IconButton onClick={close}><CloseIcon /></IconButton>
        </Tooltip>
      </Box>

      {notice && notice.severity !== 'success' && (
        <Alert
          severity={notice.severity}
          onClose={() => setNotice(null)}
          action={notice.reload && <Button color="inherit" size="small" onClick={reload}>Neu laden</Button>}
          sx={{ mx: 2, mt: 1.5 }}
        >
          {notice.text}
        </Alert>
      )}

      <Box sx={{
        flex: 1, minHeight: 0, display: 'flex', flexDirection: { xs: 'column', md: 'row' }, gap: 1.5, p: 1.5,
      }}
      >
        <Card sx={{ flex: 1, minWidth: 0, minHeight: 360, display: 'flex', flexDirection: 'column' }}>
          <Box sx={{
            p: 1, display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 1.5,
          }}
          >
            <ViewControls
              rendererRef={{ current: { fit: (direction) => rendererRef.current?.fitRobot(direction) } }}
              projection={projection}
              onProjectionChange={(value) => {
                setProjection(value);
                rendererRef.current?.setProjection(value);
              }}
            />
            <ToggleButtonGroup
              size="small"
              exclusive
              value={display.meshMode}
              onChange={(_e, value) => value && changeDisplay({ meshMode: value })}
            >
              <ToggleButton value="visual">
                <Tooltip title="Die visuellen Meshes des URDF"><span>Visuell</span></Tooltip>
              </ToggleButton>
              <ToggleButton value="collision">
                <Tooltip title="Die Kollisions-Meshes des URDF – was die Sphären nachbilden sollen"><span>Kollision</span></Tooltip>
              </ToggleButton>
              <ToggleButton value="none">Ohne</ToggleButton>
            </ToggleButtonGroup>
            <Tooltip title="Achsen des Verschiebe-Pfeils: die des Glieds (wie die Zahlen in der Config) oder die der Welt">
              <ToggleButtonGroup
                size="small"
                exclusive
                value={display.gizmoSpace}
                onChange={(_e, value) => value && changeDisplay({ gizmoSpace: value })}
              >
                <ToggleButton value="local">Glied</ToggleButton>
                <ToggleButton value="world">Welt</ToggleButton>
              </ToggleButtonGroup>
            </Tooltip>
            {turnable && (
              <Tooltip
                title={`Wie die Aufstellung den Hand-E montiert (Robot Config)${gripper?.setup
                  ? ` – ${gripper.setup}: Finger entlang ${gripper.fingerAxis}` : ''}. Bei x drehen der Hand-E und die `
                  + `Sphären von ${config?.ee_link} um 90° um die Anfahrachse mit, wie GraspSim sie dreht. Die Zahlen und `
                  + 'was gespeichert wird bleiben die für den ungedrehten Greifer – die Config gilt für beide.'}
              >
                <ToggleButtonGroup
                  size="small"
                  exclusive
                  value={fingerAxis}
                  onChange={(_e, value) => value && setFingerAxis(value)}
                >
                  <ToggleButton value="y" sx={{ textTransform: 'none' }}>Finger y</ToggleButton>
                  <ToggleButton value="x" sx={{ textTransform: 'none' }}>Finger x</ToggleButton>
                </ToggleButtonGroup>
              </Tooltip>
            )}
            {meshNote && <Chip size="small" variant="outlined" label={meshNote} />}
          </Box>
          {meshes?.failed.length > 0 && (
            <Alert severity="warning" sx={{ mx: 1, mb: 1, py: 0 }}>
              {meshes.failed.length} von {meshes.total} Meshes nicht geladen: {meshes.failed.slice(0, 3).join(', ')}
              {meshes.failed.length > 3 ? ' …' : ''}
            </Alert>
          )}
          <Box sx={{ position: 'relative', flex: 1, minHeight: 0 }}>
            <Box ref={containerRef} sx={{ position: 'absolute', inset: 0 }} />
            {(loading || loadError || listError) && (
              <Box sx={{
                position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center', p: 3, pointerEvents: 'none',
              }}
              >
                {loading ? <CircularProgress /> : <Alert severity="error">{loadError || listError}</Alert>}
              </Box>
            )}
            <Typography
              variant="caption"
              color="text.secondary"
              sx={{
                position: 'absolute', left: 8, right: 8, bottom: 6, pointerEvents: 'none', textShadow: '0 0 3px #F1F3F5',
              }}
            >
              Klick: Sphäre wählen · Pfeile ziehen: verschieben · Doppelklick auf den Roboter: neue Sphäre · Entf: löschen ·
              Strg+D: duplizieren · +/−: Radius · Strg+Z/Strg+Y · Linke Maustaste: drehen · Rechte: verschieben · Mausrad: zoomen
            </Typography>
          </Box>
        </Card>

        <Box sx={{
          width: { xs: '100%', md: 380 }, flexShrink: 0, overflow: 'auto', display: 'flex', flexDirection: 'column', gap: 1.5,
        }}
        >
          {config && model && (
            <>
              <LinkPanel
                links={links}
                activeLink={activeLink}
                hidden={hidden}
                spheres={spheres[activeLink] || []}
                selection={selection}
                colliding={colliding}
                onActivate={setActiveLink}
                onToggle={(link) => setHidden((current) => {
                  const next = new Set(current);
                  if (next.has(link)) next.delete(link); else next.add(link);
                  return next;
                })}
                onShowAll={() => setHidden(new Set())}
                onSelect={select}
                onAdd={addToActive}
              />
              <SelectedSpherePanel
                selection={selection}
                sphere={selected}
                live={live && selection && live.link === selection.link && live.index === selection.index ? live.center : null}
                color={selection ? colors[selection.link] : null}
                buffer={selection ? bufferOf(config, selection.link) : 0}
                onChange={changeSelected}
                onDuplicate={duplicate}
                onDelete={remove}
              />
              <JointPanel
                joints={driven}
                values={joints}
                locked={config.lock_joints}
                onChange={(joint, value) => setJoints((current) => ({ ...current, [joint]: value }))}
                onRetract={() => setJoints(startPositions(model, config))}
                onZero={() => setJoints(startPositions(model, config, { retract: false }))}
              />
              <CollisionPanel
                enabled={display.collisions}
                onEnabledChange={(collisions) => changeDisplay({ collisions })}
                hits={hits}
                pairs={pairs}
                problems={problems}
                onSelect={select}
              />
              <DisplayPanel display={display} onChange={changeDisplay} buffer={bufferLabel} />
            </>
          )}
        </Box>
      </Box>

      <Snackbar
        open={notice?.severity === 'success'}
        autoHideDuration={6000}
        onClose={() => setNotice(null)}
        message={notice?.text}
      />
    </Box>
  );
}

/**
 * cuRobo's collision spheres of a robot - seen on the robot itself (its URDF and meshes, no Isaac
 * Sim), moved, added, resized and deleted, and saved back into the robot config they came from.
 * `initialConfig`: the config to open, e.g. "ur5e.yml" for the robot the page is set to; `gripper`:
 * { setup, fingerAxis } - the Hand-E as the page's setup mounts it, at first.
 */
export default function SphereEditorDialog({
  open, onClose, initialConfig, gripper,
}) {
  return (
    <Dialog open={open} fullScreen disableEscapeKeyDown>
      {open && <SphereEditor initialConfig={initialConfig} gripper={gripper} onClose={onClose} />}
    </Dialog>
  );
}
