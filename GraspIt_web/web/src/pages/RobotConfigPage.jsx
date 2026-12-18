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
  IconButton,
  MenuItem,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import BubbleChartIcon from '@mui/icons-material/BubbleChart';
import CloseIcon from '@mui/icons-material/Close';
import RestartAltIcon from '@mui/icons-material/RestartAlt';
import SaveIcon from '@mui/icons-material/Save';
import StraightenIcon from '@mui/icons-material/Straighten';
import VideocamIcon from '@mui/icons-material/Videocam';
import { errorMessage } from '../api/client';
import {
  getCameraSpheres, getCameras, getOptions, getRealCamera, saveSetup,
} from '../api/demo';
import { getSceneGeometry, getSceneTable } from '../api/sampler';
import { getAssetText, getConfig } from '../api/spheres';
import FixedCamerasPanel from '../components/robot/FixedCamerasPanel';
import HandCamerasPanel from '../components/robot/HandCamerasPanel';
import {
  AnchorPanel, ApproachPanel, DirectionPanel, GripperPanel, OffsetPanel, ResultPanel, StartPosePanel,
  approachSpeedValid, approachValid, fingerExtensionValid, jointValid, normalizeYaw,
} from '../components/robot/SetupPanels';
import SphereEditorCard from '../components/spheres/SphereEditorCard';
import SphereEditorDialog from '../components/spheres/SphereEditorDialog';
import ViewControls from '../components/ViewControls';
import {
  filePose, fixedCameraEntry, fixedCameraProblems, freeName, newFixedCamera,
} from '../lib/fixedCamera';
import { gripperYaw, handEMount } from '../lib/handE';
import { resolutionOf } from '../lib/resolutions';
import {
  AUTO, DEFAULT_YAW_DEG, SETUP_NAME, anchorPoint, cameraName, formatOffset, resolveHome, resolvePlacement, sameHome,
  sceneShift, setupDraft, standardDraft,
} from '../lib/placement';
import PlacementRenderer, { fixedCamera, handCamera } from '../lib/placementRenderer';
import { loadStored, store } from '../lib/storage';
import { parseUrdf, robotModel, startPositions } from '../lib/urdf';
import { VIEWS } from '../lib/viewport';

// What of a setup (graspsim/setups.py) the page edits.
const KEYS = [
  'robot', 'robot_yaw', 'table_anchor', 'table_offset', 'finger_axis', 'finger_extension', 'cameras', 'approach',
  'approach_mode', 'approach_speed', 'fixed_cameras',
];
// This browser's last state of the page: the setup it was on, its name and draft - kept across tabs.
const STORAGE_KEY = 'robot.config';
// The demo recorder's options in this browser (useIsaacJob's): its resolution for the camera views.
const DEMO_STORAGE_KEY = 'demo.options';
const UNSAVED = 'Die Aufstellung ist nicht gespeichert. Verwerfen?';
const OVERWRITE = (name) => `Die Aufstellung ${name} gibt es schon – überschreiben? Was GraspSim für sie berechnet `
  + 'hat, passt dann nicht mehr und wird beim nächsten Lauf neu berechnet.';

// What a value means, for telling whether the page changed it: an empty yaw is the default one.
const meaning = (key, value) => {
  if (key === 'robot_yaw') return String(value === '' || value == null ? DEFAULT_YAW_DEG : Number(value));
  if (key === 'finger_axis') return value || 'y';
  if (key === 'finger_extension' || key === 'approach' || key === 'approach_speed') return String(Number(value) || 0);
  if (key === 'approach_mode') return value || 'two_plans';
  if (key === 'cameras') return (value || []).join(',');
  if (key === 'fixed_cameras') return JSON.stringify((value || []).map(fixedCameraEntry));
  return String(value ?? '');
};
// demo_setup.py takes a scene directory or its scene.yaml; the sampler wants the file.
const sceneFile = (scene) => (/\.ya?ml$/.test(scene) ? scene : `${scene.replace(/\/+$/, '')}/scene.yaml`);

// The camera window's size at first [px]; it can be resized at its corner.
const WINDOW_WIDTH = 520;
const WINDOW_HEIGHT = 330;
// With several cameras: the strip of the small ones below the big one, its share of the height
const STRIP_SHARE = 0.26;
const VIOLET = '#7048E8';

/**
 * What a camera on the hand sees (placementRenderer.js: attachHandView) in the robot's start pose,
 * through the lens of its file - placed by its window (`sx`), so that it keeps its canvas when it
 * changes places. `onClick`: a small one, which swaps with the big one.
 */
function CameraView({
  rendererRef, name, sx, onClick,
}) {
  const ref = useRef(null);
  useEffect(() => {
    rendererRef.current?.attachHandView(name, ref.current);
    return () => rendererRef.current?.detachHandView(name);
  }, [rendererRef, name]);
  return (
    <Box
      onClick={onClick}
      sx={{
        position: 'absolute',
        overflow: 'hidden',
        borderRadius: 0.5,
        ...(onClick && {
          cursor: 'pointer',
          outline: `1px solid ${VIOLET}66`,
          '&:hover': { outline: `2px solid ${VIOLET}` },
        }),
        ...sx,
      }}
    >
      <Box ref={ref} sx={{ position: 'absolute', inset: 0 }} />
      {onClick && (
        <Typography
          variant="caption"
          noWrap
          sx={{
            position: 'absolute', left: 4, top: 2, right: 4, color: '#fff', textShadow: '0 0 3px #000', pointerEvents: 'none', fontSize: 11,
          }}
        >
          {name}
        </Typography>
      )}
    </Box>
  );
}

/**
 * The cameras on the hand in a window of their own over the 3D view: moved by its title bar,
 * resized at its corner, one camera big (`main`, else the first) and the others small below it -
 * a click on a small one swaps it with the big one (onMain). `hands`: [{ name, hand }].
 */
function CameraWindow({
  rendererRef, hands, main, onMain, onClose,
}) {
  const ref = useRef(null);
  const drag = useRef(null);
  // Where it is in the view [px]; null: its top right corner
  const [place, setPlace] = useState(null);
  const big = hands.find((h) => h.name === main) || hands[0];
  const small = hands.filter((h) => h !== big);
  // Placed by its left edge once it is there, so that resizing at its corner keeps that edge
  useEffect(() => {
    const box = ref.current;
    if (box) setPlace({ x: box.offsetLeft, y: box.offsetTop });
  }, []);

  const grab = (e) => {
    if (e.button !== 0 || e.target.closest('button')) return;
    const box = ref.current;
    drag.current = { dx: e.clientX - box.offsetLeft, dy: e.clientY - box.offsetTop };
    e.currentTarget.setPointerCapture(e.pointerId);
  };
  const move = (e) => {
    if (!drag.current) return;
    const box = ref.current;
    const parent = box.offsetParent;
    const clamp = (v, max) => Math.min(Math.max(0, v), Math.max(0, max));
    setPlace({
      x: clamp(e.clientX - drag.current.dx, parent.clientWidth - box.offsetWidth),
      y: clamp(e.clientY - drag.current.dy, parent.clientHeight - box.offsetHeight),
    });
  };
  const drop = () => { drag.current = null; };

  const placeOf = (h) => {
    if (h === big) return { left: 0, top: 0, width: '100%', height: small.length ? `${(1 - STRIP_SHARE) * 100}%` : '100%' };
    const i = small.indexOf(h);
    const share = 100 / small.length;
    return {
      left: `calc(${share * i}% + 2px)`,
      top: `calc(${(1 - STRIP_SHARE) * 100}% + 4px)`,
      width: `calc(${share}% - 4px)`,
      height: `calc(${STRIP_SHARE * 100}% - 6px)`,
    };
  };

  return (
    <Box
      ref={ref}
      sx={{
        position: 'absolute',
        zIndex: 3,
        ...(place ? { left: place.x, top: place.y } : { right: 12, top: 12 }),
        width: WINDOW_WIDTH,
        height: small.length ? WINDOW_HEIGHT / (1 - STRIP_SHARE) : WINDOW_HEIGHT,
        maxWidth: 'calc(100% - 8px)',
        maxHeight: 'calc(100% - 8px)',
        minWidth: 220,
        minHeight: 160,
        resize: 'both',
        overflow: 'hidden',
        display: 'flex',
        flexDirection: 'column',
        bgcolor: '#343A40',
        border: 2,
        borderColor: VIOLET,
        borderRadius: 1,
        boxShadow: 8,
      }}
    >
      <Box
        onPointerDown={grab}
        onPointerMove={move}
        onPointerUp={drop}
        onPointerCancel={drop}
        sx={{
          display: 'flex', alignItems: 'center', gap: 0.5, pl: 1, pr: 0.25, flexShrink: 0, cursor: 'move', userSelect: 'none', touchAction: 'none', bgcolor: 'background.paper',
        }}
      >
        <VideocamIcon sx={{ fontSize: 16, color: VIOLET }} />
        <Typography variant="caption" sx={{ flex: 1, minWidth: 0 }} noWrap>
          <b>{big.name}</b>
          {` · ${big.hand.width}×${big.hand.height}, fx ${big.hand.fx.toFixed(1)} · Start-Pose`}
          {small.length ? ' · klein anklicken: tauschen' : ''}
        </Typography>
        <Tooltip title="Kameras ausblenden">
          <IconButton size="small" onClick={onClose} sx={{ p: 0.25 }}><CloseIcon fontSize="small" /></IconButton>
        </Tooltip>
      </Box>
      <Box sx={{ position: 'relative', flex: 1, minHeight: 0, m: 0.5 }}>
        {hands.map((h) => (
          <CameraView
            key={h.name}
            rendererRef={rendererRef}
            name={h.name}
            sx={placeOf(h)}
            onClick={h === big ? undefined : () => onMain(h.name)}
          />
        ))}
      </Box>
    </Box>
  );
}

// The page's start: where this browser left it, else the first setup, else the standard.
function initialState(setups, robots) {
  const stored = loadStored(STORAGE_KEY);
  if (stored.draft && typeof stored.draft === 'object') {
    return {
      selected: stored.selected || '', name: stored.name || '', draft: { ...standardDraft('franka'), ...stored.draft },
    };
  }
  const first = setups.find((s) => !s.error);
  if (first) return { selected: first.name, name: first.name, draft: setupDraft(first, robots[first.robot]?.base_inset ?? 0.15) };
  const robot = Object.keys(robots)[0] || 'franka';
  return { selected: '', name: '', draft: standardDraft(robot) };
}

/**
 * The robot config: a setup ("Aufstellung", graspsim/setups.py) seen and set without Isaac Sim -
 * the robot (its URDF in its start pose) at the world origin on the table top, the scene's table and
 * objects moved to it, the world axes, the cameras on its hand and what each of them sees - and saved
 * to setups/<name>.json, which GraspSim and the demo recorder then take (their option "Aufstellung").
 * Cameras are files in cameras/, new ones uploaded here; the robot's collision spheres have their
 * editor here too.
 */
export default function RobotConfigPage() {
  const containerRef = useRef(null);
  const rendererRef = useRef(null);
  const handlers = useRef({});
  const [rendererReady, setRendererReady] = useState(false);

  // The demo recorder's API: robots, setups, scenes, the cameras' files
  const [options, setOptions] = useState(null);
  const [optionsError, setOptionsError] = useState('');
  const [cameraFiles, setCameraFiles] = useState([]);
  const [camerasLoading, setCamerasLoading] = useState(true);
  const loadOptions = useCallback(() => getOptions()
    .then((data) => { setOptions(data); setOptionsError(''); return data; })
    .catch((e) => { setOptionsError(errorMessage(e, 'Der demo_recorder-Dienst antwortet nicht.')); return null; }), []);
  // The camera configs in cameras/ - from an API from before its camera list (GET /cameras) the
  // files its options name, each read on its own.
  const loadCameras = useCallback(async (data) => {
    setCamerasLoading(true);
    try {
      setCameraFiles((await getCameras()).cameras || []);
    } catch {
      const mounts = data?.camera_mounts || [];
      const paths = data?.cameras || [];
      const names = [...new Set([...paths.map((p) => p.split('/').pop()), ...mounts])].sort();
      setCameraFiles(await Promise.all(names.map(async (file) => {
        const path = paths.find((p) => p.split('/').pop() === file) || `cameras/${file}`;
        try {
          return {
            file, path, info: await getRealCamera(path), mount: mounts.includes(file),
          };
        } catch (e) {
          return {
            file, path, mount: false, error: errorMessage(e, `${file} nicht lesbar.`),
          };
        }
      })));
    } finally {
      setCamerasLoading(false);
    }
  }, []);
  useEffect(() => {
    loadOptions().then(loadCameras);
  }, [loadOptions, loadCameras]);
  const robots = options?.robots || {};
  const setups = options?.setups || [];
  const sphereConfigs = options?.sphere_configs || {};

  // The setup being edited: which saved one it started from ('' for a new one), its name, its values
  const [state, setState] = useState(null);
  useEffect(() => {
    if (options && !state) setState(initialState(options.setups || [], options.robots || {}));
  }, [options, state]);
  useEffect(() => { if (state) store(STORAGE_KEY, state); }, [state]);
  const draft = state?.draft || standardDraft('franka');
  const name = state?.name || '';
  const selected = state?.selected || '';
  const setDraft = (change) => setState((s) => ({ ...s, draft: typeof change === 'function' ? change(s.draft) : change }));
  const setName = (value) => setState((s) => ({ ...s, name: value }));

  const savedSetup = setups.find((s) => s.name === selected && !s.error);
  const baseline = useMemo(() => (savedSetup
    ? setupDraft(savedSetup, robots[savedSetup.robot]?.base_inset ?? 0.15)
    : standardDraft(draft.robot)), [savedSetup, robots, draft.robot]);
  const dirty = name !== selected || KEYS.some((key) => meaning(key, draft[key]) !== meaning(key, baseline[key]))
    || !sameHome(resolveHome(draft.home, robots[draft.robot]?.home), resolveHome(baseline.home, robots[baseline.robot]?.home));

  const [saving, setSaving] = useState(false);
  const [saveError, setSaveError] = useState('');
  const [scene, setScene] = useState('');
  const [table, setTable] = useState(null);
  const [objects, setObjects] = useState(0);
  const [sceneLoad, setSceneLoad] = useState({ loading: false, error: '' });
  const [robotLoad, setRobotLoad] = useState({ loading: false, error: '' });
  const [turnable, setTurnable] = useState(false);
  const [meshes, setMeshes] = useState(null);
  const [dragMode, setDragMode] = useState('table');
  const [projection, setProjection] = useState('perspective');
  const [camerasShown, setCamerasShown] = useState(true);
  const [spheresOpen, setSpheresOpen] = useState(false);
  // The gripper's lengths beside it in the view
  const [dimensionsShown, setDimensionsShown] = useState(true);
  // The camera the camera window shows big (its name; '' the first)
  const [mainCamera, setMainCamera] = useState('');

  const robot = draft.robot || Object.keys(robots)[0] || 'franka';
  const inset = robots[robot]?.base_inset ?? 0.15;
  const placement = useMemo(() => resolvePlacement(draft, inset), [draft, inset]);
  const shift = useMemo(() => (table ? sceneShift(table, placement) : [0, 0]), [table, placement]);
  const nameValid = SETUP_NAME.test(name);

  useEffect(() => {
    const renderer = new PlacementRenderer(containerRef.current, handlers);
    rendererRef.current = renderer;
    setRendererReady(true);
    return () => {
      renderer.dispose();
      rendererRef.current = null;
    };
  }, []);

  // The scene shown: the first of the share's, until one is picked.
  const scenes = options?.scenes || [];
  useEffect(() => {
    if (!scene && scenes.length) setScene(scenes[0]);
  }, [scene, scenes]);

  // The robot from the URDF of its cuRobo config (the sphere editor's), in the setup's start pose:
  // loaded once per robot, the start pose then only moves its joints.
  const sphereConfig = sphereConfigs[robot] || `${robot}.yml`;
  const standardHome = robots[robot]?.home;
  const home = useMemo(() => resolveHome(draft.home, standardHome), [draft.home, standardHome]);
  // { model, config } of the robot drawn - null while it loads
  const [kinematics, setKinematics] = useState(null);
  // Where the start pose puts the flange (placementRenderer.js: flangeInBase)
  const [flangePose, setFlangePose] = useState(null);
  const flange = robots[robot]?.flange;
  const startJoints = useCallback(({ model, config }, pose) => {
    const joints = startPositions(model, config);
    Object.entries(pose || {}).forEach(([joint, value]) => {
      if (joint in joints) joints[joint] = value;
    });
    return joints;
  }, []);
  const homeRef = useRef(home);
  homeRef.current = home;
  useEffect(() => {
    if (!options) return undefined;
    const controller = new AbortController();
    setRobotLoad({ loading: true, error: '' });
    setMeshes(null);
    setTurnable(false);
    setKinematics(null);
    rendererRef.current.clearRobot();
    (async () => {
      const config = await getConfig(sphereConfig, controller.signal);
      const urdf = parseUrdf(await getAssetText(config.urdf, controller.signal));
      return { config, model: robotModel(urdf, config) };
    })()
      .then((loaded) => {
        if (controller.signal.aborted) return;
        rendererRef.current.setRobot(loaded.model, loaded.config.asset_root, startJoints(loaded, homeRef.current));
        setKinematics(loaded);
        setTurnable(!!handEMount(loaded.model));
        setRobotLoad({ loading: false, error: '' });
      })
      .catch((e) => {
        if (!controller.signal.aborted) {
          setRobotLoad({ loading: false, error: errorMessage(e, `Der Roboter (${sphereConfig}) konnte nicht geladen werden.`) });
        }
      });
    return () => controller.abort();
  }, [options, sphereConfig, startJoints]);
  useEffect(() => {
    if (!kinematics) {
      setFlangePose(null);
      return;
    }
    rendererRef.current.setRobotJoints(startJoints(kinematics, home));
    setFlangePose(rendererRef.current.flangeInBase(flange));
  }, [kinematics, home, flange, startJoints]);
  // The joints the start pose sets: cuRobo's arm joints (cspace without the locked fingers) the
  // robot's own start pose has - the fingers stay as it has them, open.
  const poseJoints = useMemo(() => {
    if (!kinematics || !standardHome) return [];
    const { model, config } = kinematics;
    const locked = config.lock_joints || {};
    return (config.cspace?.joint_names || [])
      .filter((joint) => !(joint in locked) && joint in standardHome)
      .map((joint) => model.joints.find((j) => j.name === joint))
      .filter(Boolean);
  }, [kinematics, standardHome]);
  const homeValid = !!home && poseJoints.every((joint) => jointValid(joint, home[joint.name]));
  const changeHome = (joint, value) => setDraft((current) => ({
    ...current, home: { ...resolveHome(current.home, robots[current.robot]?.home), [joint]: value },
  }));

  // Table and objects of the scene, from the sampler - as Isaac Sim loads them.
  useEffect(() => {
    if (!scene) return undefined;
    const controller = new AbortController();
    const path = sceneFile(scene);
    setSceneLoad({ loading: true, error: '' });
    // Only shown, and lighter meshes for it anyway: the objects' simplified copies where they have one.
    Promise.all([getSceneTable(path, controller.signal), getSceneGeometry(path, controller.signal, 'simplified')])
      .then(([tableData, geometry]) => {
        if (controller.signal.aborted) return;
        rendererRef.current.setScene(tableData, geometry.objects);
        setTable({ min: tableData.bounds[0], max: tableData.bounds[1] });
        setObjects(geometry.objects.length);
        setSceneLoad({ loading: false, error: '' });
      })
      .catch((e) => {
        if (controller.signal.aborted) return;
        rendererRef.current.clearScene();
        setTable(null);
        setObjects(0);
        setSceneLoad({ loading: false, error: errorMessage(e, `${path} konnte nicht geladen werden.`) });
      });
    return () => controller.abort();
  }, [scene]);

  // The renderer follows the state.
  useEffect(() => {
    rendererRef.current.setPlacement({
      yaw: placement.yaw, shift, anchor: table ? anchorPoint(table, placement.anchor) : null,
    });
  }, [placement, shift, table]);
  useEffect(() => { rendererRef.current.setDragMode(dragMode); }, [dragMode]);
  const fingerAxis = turnable ? draft.finger_axis || 'y' : 'y';
  useEffect(() => { rendererRef.current.setGripperYaw(gripperYaw({ finger_axis: fingerAxis })); }, [fingerAxis]);
  const fingerExtension = turnable ? Number(draft.finger_extension) || 0 : 0;
  useEffect(() => {
    if (fingerExtensionValid(fingerExtension)) rendererRef.current.setFingerExtension(fingerExtension);
  }, [fingerExtension]);
  useEffect(() => { rendererRef.current.fitAll(VIEWS.iso); }, [table]);
  useEffect(() => { rendererRef.current.setGripperDimensions(dimensionsShown); }, [dimensionsShown]);

  // The cameras on the hand: where each one's hand-eye calibration puts it on the flange, through its
  // own lens - at the demo recorder's resolution, where this browser set one there.
  const cameras = useMemo(() => draft.cameras || [], [draft.cameras]);
  // (--resolution, per camera: resolutions.js)
  const resolution = loadStored(DEMO_STORAGE_KEY).resolution || '';
  // and the fixed cameras, where their pose from the robot's origin along the world's axes puts them
  // (unscattered)
  const fixedCameras = useMemo(() => draft.fixed_cameras || [], [draft.fixed_cameras]);
  const hands = useMemo(() => [
    ...cameras.map((file) => {
      const entry = cameraFiles.find((f) => f.file === file);
      const hand = entry?.mount ? handCamera(entry.info, resolutionOf(resolution, cameraName(file))) : null;
      return hand && { name: cameraName(file), hand };
    }),
    ...fixedCameras.map((camera) => {
      const entry = cameraFiles.find((f) => f.file === camera.file);
      const hand = entry?.info ? fixedCamera(entry.info, resolutionOf(resolution, camera.name), camera) : null;
      return hand && camera.name && { name: camera.name, hand };
    }),
  ].filter(Boolean)
    // One view per name: two cameras of the same name (not saveable) show once
    .filter((h, i, all) => all.findIndex((o) => o.name === h.name) === i), [cameras, fixedCameras, cameraFiles, resolution]);
  const fixedProblems = useMemo(
    () => fixedCameraProblems(fixedCameras, cameras.map(cameraName), cameraFiles),
    [fixedCameras, cameras, cameraFiles],
  );
  const addFixedCamera = () => setDraft((current) => {
    const own = current.fixed_cameras || [];
    const taken = [...(current.cameras || []).map(cameraName), ...own.map((c) => c.name)];
    const readable = cameraFiles.filter((f) => f.info);
    // The widest lens first: the whole sensor (as realsense_1280x720.json) over a crop
    const file = [...readable].sort((a, b) => (b.info.resolution[0] / b.info.intrinsics[0][0])
      - (a.info.resolution[0] / a.info.intrinsics[0][0]))[0];
    // Where the file's calibrated pose puts it, if it has one
    const camera = newFixedCamera(freeName(taken), file?.file || '', filePose(file?.info, placement.yaw));
    return { ...current, fixed_cameras: [...own, camera] };
  });
  const changeFixedCamera = (index, patch) => setDraft((current) => ({
    ...current,
    fixed_cameras: (current.fixed_cameras || []).map((c, i) => (i === index ? { ...c, ...patch } : c)),
  }));
  const removeFixedCamera = (index) => setDraft((current) => ({
    ...current, fixed_cameras: (current.fixed_cameras || []).filter((_c, i) => i !== index),
  }));
  const shownHands = useMemo(() => (camerasShown ? hands : []), [camerasShown, hands]);
  useEffect(() => { rendererRef.current.setHandCameras(shownHands, flange); }, [shownHands, flange]);

  // The cameras as graspsim will plan around them: their spheres, on the flange
  const [cameraSpheres, setCameraSpheres] = useState({ count: 0, error: '' });
  useEffect(() => {
    rendererRef.current.setCameraSpheres([], flange);
    setCameraSpheres({ count: 0, error: '' });
    if (!cameras.length || !options) return undefined;
    const controller = new AbortController();
    (async () => {
      const config = await getConfig(sphereConfig, controller.signal);
      const each = await Promise.all(cameras.map((camera) => getCameraSpheres({
        camera, robot, fingerAxis, spheres: config.spheres,
      }, controller.signal)));
      return each.flatMap((r) => r.spheres);
    })()
      .then((spheres) => {
        if (controller.signal.aborted) return;
        rendererRef.current.setCameraSpheres(spheres, flange);
        setCameraSpheres({ count: spheres.length, error: '' });
      })
      .catch((e) => {
        if (!controller.signal.aborted) setCameraSpheres({ count: 0, error: errorMessage(e, 'Keine Sphären für die Kameras.') });
      });
    return () => controller.abort();
  }, [cameras, robot, sphereConfig, fingerAxis, flange, options]);

  // ---- edits ----------------------------------------------------------------------------------

  const changeYaw = (deg) => setDraft((current) => {
    const next = { ...current, robot_yaw: normalizeYaw(deg) };
    // The offset belonged to the anchor the robot leaves.
    if (resolvePlacement(next, inset).anchor !== resolvePlacement(current, inset).anchor) next.table_offset = '';
    return next;
  });
  const changeAnchor = (anchor) => setDraft((current) => ({ ...current, table_anchor: anchor, table_offset: '' }));
  const changeAuto = (auto) => setDraft((current) => (auto
    ? { ...current, table_anchor: AUTO, table_offset: '' }
    : { ...current, table_anchor: resolvePlacement(current, inset).anchor }));
  const changeOffset = (offset) => setDraft((current) => ({ ...current, table_offset: formatOffset(offset) }));

  handlers.current = {
    // The table dragged: the robot's offset from its anchor point is what moved.
    onShift: ([dx, dy]) => {
      if (!table) return;
      const [px, py] = anchorPoint(table, placement.anchor);
      changeOffset([-px - dx, -py - dy]);
    },
    onYaw: changeYaw,
    onMeshes: setMeshes,
  };

  // Another saved setup, or a new one - what is not saved goes, if so wanted.
  const open = (setupName) => {
    if (dirty && !window.confirm(UNSAVED)) return;
    setSaveError('');
    const setup = setups.find((s) => s.name === setupName && !s.error);
    if (setup) {
      setState({ selected: setup.name, name: setup.name, draft: setupDraft(setup, robots[setup.robot]?.base_inset ?? 0.15) });
    } else {
      setState({ selected: '', name: '', draft: standardDraft(robot) });
    }
  };
  const reset = () => setDraft((current) => ({
    ...standardDraft(current.robot), cameras: current.cameras, fixed_cameras: current.fixed_cameras,
  }));

  // As a setup file: the offset as the view shows it and the robot's start joints - graspsim needs
  // both and knows neither (the robot's own distance from the edges is the demo recorder's). An
  // automatic anchor stays automatic: graspsim finds it from the yaw alone.
  const save = async () => {
    if (!nameValid || saving) return;
    if (name !== selected && setups.some((s) => s.name === name) && !window.confirm(OVERWRITE(name))) return;
    setSaving(true);
    setSaveError('');
    try {
      const approach = Number(draft.approach) || 0;
      const mode = approach > 0 ? draft.approach_mode || 'two_plans' : 'two_plans';
      const result = await saveSetup({
        name,
        robot,
        robot_yaw: placement.yaw,
        table_anchor: placement.auto ? AUTO : placement.anchor,
        table_offset: placement.offset,
        // Every joint of the robot's articulation: the arm's as set here, the fingers' its own
        home,
        // While the robot is not drawn (still loading, failed) what the draft has - the API checks it
        finger_axis: turnable ? fingerAxis : draft.finger_axis || 'y',
        finger_extension: turnable ? fingerExtension : Number(draft.finger_extension) || 0,
        cameras,
        approach,
        // Direct: neither means anything (graspsim/setups.py)
        approach_mode: mode,
        approach_speed: approach > 0 && mode === 'two_plans' ? Number(draft.approach_speed) || 0 : 0,
        // Only the demo recorder's: graspsim does not plan anew for them (graspsim/setups.py)
        fixed_cameras: fixedCameras.map(fixedCameraEntry),
      });
      setOptions((current) => ({ ...current, setups: result.setups }));
      const saved = result.setups.find((s) => s.name === name && !s.error);
      setState({
        selected: name,
        name,
        draft: saved ? setupDraft(saved, robots[saved.robot]?.base_inset ?? 0.15) : draft,
      });
    } catch (e) {
      setSaveError(errorMessage(e, 'Speichern fehlgeschlagen.'));
    } finally {
      setSaving(false);
    }
  };

  // ---- layout ---------------------------------------------------------------------------------

  const sceneChoices = scenes.includes(scene) || !scene ? scenes : [scene, ...scenes];
  const loadError = sceneLoad.error || robotLoad.error;
  const meshNote = meshes && (meshes.loaded + meshes.failed.length < meshes.total
    ? `Meshes ${meshes.loaded}/${meshes.total} …` : null);
  const canSave = nameValid && homeValid && fingerExtensionValid(fingerExtension)
    && approachValid(Number(draft.approach) || 0) && approachSpeedValid(Number(draft.approach_speed) || 0)
    && fixedProblems.every((problem) => !problem);

  return (
    <Box sx={{
      flex: 1, minHeight: 0, display: 'flex', flexDirection: 'column', bgcolor: 'background.default',
    }}
    >
      <Box
        sx={{
          display: 'flex', alignItems: 'center', gap: 1.5, px: 2, py: 1, flexWrap: 'wrap',
          bgcolor: 'background.paper', borderBottom: 1, borderColor: 'divider',
        }}
      >
        <TextField
          select
          size="small"
          label="Aufstellung öffnen"
          value={selected}
          onChange={(e) => open(e.target.value)}
          InputLabelProps={{ shrink: true }}
          SelectProps={{ displayEmpty: true, renderValue: (value) => value || '– neue –' }}
          sx={{ minWidth: 220 }}
        >
          <MenuItem value="">– neue –</MenuItem>
          {setups.map((s) => (
            <MenuItem key={s.name} value={s.name} disabled={!!s.error}>
              <Box sx={{ display: 'flex', flexDirection: 'column', minWidth: 0 }}>
                <span>{s.name}</span>
                {s.error && <Typography variant="caption" color="error" sx={{ whiteSpace: 'normal' }}>{s.error}</Typography>}
              </Box>
            </MenuItem>
          ))}
        </TextField>
        <Tooltip title="Neue Aufstellung (Standardwerte)">
          <span><IconButton onClick={() => open('')} disabled={!selected && !dirty}><AddIcon /></IconButton></span>
        </Tooltip>
        <Tooltip title="Name der Aufstellung: ihre Datei ist setups/<Name>.json. Ein neuer Name legt eine neue an.">
          <TextField
            size="small"
            label="Speichern als"
            value={name}
            onChange={(e) => setName(e.target.value.trim())}
            error={!!name && !nameValid}
            placeholder="z. B. ur5e_ecke"
            sx={{ width: 200 }}
          />
        </Tooltip>
        <TextField
          select
          size="small"
          label="Roboter"
          value={robots[robot] ? robot : ''}
          onChange={(e) => setDraft((current) => ({
            // Another robot has other joints: its own start pose
            ...current, robot: e.target.value, finger_axis: 'y', finger_extension: 0, home: null,
          }))}
          sx={{ minWidth: 200 }}
        >
          {Object.entries(robots).map(([key, spec]) => (
            <MenuItem key={key} value={key}>{spec.label}</MenuItem>
          ))}
        </TextField>
        <Tooltip title="Nur für die Ansicht: welche Szene die Platzierung zeigt.">
          <TextField
            select
            size="small"
            label="Szene (Vorschau)"
            value={scene}
            onChange={(e) => setScene(e.target.value)}
            sx={{ minWidth: 240, maxWidth: 420 }}
          >
            {sceneChoices.map((path) => <MenuItem key={path} value={path}>{path}</MenuItem>)}
          </TextField>
        </Tooltip>
        <Box sx={{ flex: 1 }} />
        {dirty && <Chip size="small" color="warning" label="nicht gespeichert" />}
        <Tooltip title="Blick −x/+y, Standpunkt automatisch, Standard-Versatz, Startpose des Roboters, Finger entlang y und nicht verlängert, Anfahrt direkt – die Kameras an der Hand und die festen bleiben">
          <Button startIcon={<RestartAltIcon />} onClick={reset}>Standard</Button>
        </Tooltip>
        <Tooltip title={`Speichert setups/${nameValid ? name : '<Name>'}.json. GraspSim und Demo-Aufnahme (Sim) wählen sie über ihre Option „Aufstellung“.`}>
          <span>
            <Button
              variant="contained"
              startIcon={saving ? <CircularProgress size={16} color="inherit" /> : <SaveIcon />}
              disabled={saving || !canSave || !dirty}
              onClick={save}
            >
              Speichern
            </Button>
          </span>
        </Tooltip>
      </Box>

      {optionsError && <Alert severity="error" sx={{ mx: 2, mt: 1.5 }}>{optionsError}</Alert>}
      {saveError && (
        <Alert severity="error" onClose={() => setSaveError('')} sx={{ mx: 2, mt: 1.5 }}>{saveError}</Alert>
      )}

      <Box sx={{
        flex: 1, minHeight: 0, display: 'flex', flexDirection: { xs: 'column', md: 'row' }, gap: 1.5, p: 1.5, overflow: { xs: 'auto', md: 'hidden' },
      }}
      >
        <Card sx={{
          flex: 1, minWidth: 0, minHeight: 420, display: 'flex', flexDirection: 'column',
        }}
        >
          <Box sx={{
            p: 1, display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 1.5,
          }}
          >
            <ViewControls
              rendererRef={{ current: { fit: (direction) => rendererRef.current?.fitAll(direction) } }}
              projection={projection}
              onProjectionChange={(value) => {
                setProjection(value);
                rendererRef.current?.setProjection(value);
              }}
            />
            <ToggleButtonGroup
              size="small"
              exclusive
              value={dragMode}
              onChange={(_e, value) => value && setDragMode(value)}
            >
              <ToggleButton value="table">
                <Tooltip title="Pfeile ziehen: den Tisch samt Objekten in x und y verschieben"><span>Tisch verschieben</span></Tooltip>
              </ToggleButton>
              <ToggleButton value="robot">
                <Tooltip title="Den Ring ziehen: den Roboter um z drehen (5°-Schritte)"><span>Roboter drehen</span></Tooltip>
              </ToggleButton>
              <ToggleButton value="none">Nur ansehen</ToggleButton>
            </ToggleButtonGroup>
            <Tooltip
              title={'Was jede Kamera sieht – an der Hand: Hand-Eye-Kalibrierung und Brennweite aus ihrer Datei; fest: ihre Pose '
                + 'in der Roboterbasis, ohne Streuung. Der Roboter in '
                + `seiner Start-Pose${resolution ? ` – mit der Auflösung der Demo-Aufnahme (Sim): ${resolution}` : ''}.`}
            >
              <span>
                <ToggleButton
                  size="small"
                  value="cameras"
                  selected={camerasShown && hands.length > 0}
                  disabled={!hands.length}
                  onChange={() => setCamerasShown((shown) => !shown)}
                  sx={{ textTransform: 'none', gap: 0.5 }}
                >
                  <VideocamIcon fontSize="small" />
                  {hands.length > 1 ? `${hands.length} Kameras` : 'Kamera'}
                </ToggleButton>
              </span>
            </Tooltip>
            {turnable && (
              <Tooltip title="Die Längen des Greifers entlang seiner Anfahrachse: Finger und Flansch bis zu den Fingerspitzen – mit der eingestellten Fingerverlängerung">
                <ToggleButton
                  size="small"
                  value="dimensions"
                  selected={dimensionsShown}
                  onChange={() => setDimensionsShown((shown) => !shown)}
                  sx={{ textTransform: 'none', gap: 0.5 }}
                >
                  <StraightenIcon fontSize="small" />
                  Maße
                </ToggleButton>
              </Tooltip>
            )}
            <Tooltip title={`Die Kollisionssphären des Roboters (cuRobo-Config ${sphereConfig}) ansehen und bearbeiten – der Greifer gedreht wie diese Aufstellung`}>
              <span>
                <Button
                  size="small"
                  variant="outlined"
                  startIcon={<BubbleChartIcon />}
                  onClick={() => setSpheresOpen(true)}
                  disabled={!options}
                  sx={{ textTransform: 'none' }}
                >
                  Kollisionssphären
                </Button>
              </span>
            </Tooltip>
            {meshNote && <Chip size="small" variant="outlined" label={meshNote} />}
          </Box>
          {meshes?.failed.length > 0 && (
            <Alert severity="warning" sx={{ mx: 1, mb: 1, py: 0 }}>
              {meshes.failed.length} von {meshes.total} Meshes nicht geladen: {meshes.failed.slice(0, 3).join(', ')}
              {meshes.failed.length > 3 ? ' …' : ''}
            </Alert>
          )}
          <Box sx={{
            position: 'relative', flex: 1, minHeight: 0, display: 'flex', flexDirection: 'column',
          }}
          >
            <Box sx={{ position: 'relative', flex: 1, minHeight: 200 }}>
              <Box ref={containerRef} sx={{ position: 'absolute', inset: 0 }} />
              {(sceneLoad.loading || robotLoad.loading || loadError || !options) && (
                <Box sx={{
                  position: 'absolute', inset: 0, display: 'flex', flexDirection: 'column', gap: 1, alignItems: 'center', justifyContent: 'center', p: 3, pointerEvents: 'none',
                }}
                >
                  {(sceneLoad.loading || !options) && !optionsError && <CircularProgress />}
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
                Achsen der Welt durch die Roboterbasis: +x rot, +y grün, +z blau, gestrichelt die negative Richtung ·
                Orange: Blickrichtung und Standpunkt
                {shownHands.length ? ' · Violett: Blickfelder der Kameras (Dreieck = oberer Bildrand)' : ''}
                {cameraSpheres.count ? ' · Rosa: Kollisionssphären von Kameras und Halterungen' : ''}
                {turnable && dimensionsShown ? ' · Grau am Greifer: seine Längen' : ''}
                {' '}· Boden-Raster 10 cm · Linke Maustaste: drehen · Rechte: verschieben · Mausrad: zoomen
              </Typography>
              {rendererReady && shownHands.length > 0 && (
                <CameraWindow
                  rendererRef={rendererRef}
                  hands={shownHands}
                  main={mainCamera}
                  onMain={setMainCamera}
                  onClose={() => setCamerasShown(false)}
                />
              )}
            </Box>
          </Box>
        </Card>

        <Box sx={{
          width: { xs: '100%', md: 380 }, flexShrink: 0, overflow: { md: 'auto' }, display: 'flex', flexDirection: 'column', gap: 1.5,
        }}
        >
          <DirectionPanel yaw={placement.yaw} onChange={changeYaw} />
          <AnchorPanel placement={placement} onAuto={changeAuto} onAnchor={changeAnchor} />
          <OffsetPanel
            placement={placement}
            inset={inset}
            onChange={changeOffset}
            onDefault={() => setDraft((current) => ({ ...current, table_offset: '' }))}
          />
          <StartPosePanel
            joints={poseJoints}
            home={home}
            standard={sameHome(home, resolveHome(null, standardHome))}
            flange={flangePose}
            onChange={changeHome}
            onDefault={() => setDraft((current) => ({ ...current, home: null }))}
          />
          {turnable && (
            <GripperPanel
              fingerAxis={fingerAxis}
              onChange={(axis) => setDraft((current) => ({ ...current, finger_axis: axis }))}
              fingerExtension={fingerExtension}
              onFingerExtension={(mm) => setDraft((current) => ({ ...current, finger_extension: mm }))}
            />
          )}
          <ApproachPanel
            approach={Number(draft.approach) || 0}
            mode={draft.approach_mode || 'two_plans'}
            speed={Number(draft.approach_speed) || 0}
            onChange={(patch) => setDraft((current) => ({ ...current, ...patch }))}
          />
          <HandCamerasPanel
            cameras={cameras}
            files={cameraFiles}
            loading={camerasLoading}
            onChange={(files) => setDraft((current) => ({ ...current, cameras: files }))}
            onReload={() => loadOptions().then(loadCameras)}
            spheres={cameraSpheres.count}
            error={cameraSpheres.error}
          />
          <FixedCamerasPanel
            cameras={fixedCameras}
            files={cameraFiles}
            problems={fixedProblems}
            yaw={placement.yaw}
            onAdd={addFixedCamera}
            onChange={changeFixedCamera}
            onRemove={removeFixedCamera}
          />
          <ResultPanel table={table} shift={shift} objects={objects} robotLabel={robots[robot]?.label || robot} />
          {options && (
            // Not shrunk away in the scrolling column, as the panels are not (PanelCard)
            <Box sx={{ flexShrink: 0 }}>
              <SphereEditorCard
                robot={robot}
                config={sphereConfig}
                setup={{ name: name || 'neu', finger_axis: fingerAxis }}
              />
            </Box>
          )}
        </Box>
        <SphereEditorDialog
          open={spheresOpen}
          onClose={() => setSpheresOpen(false)}
          initialConfig={sphereConfig}
          gripper={{ setup: name || 'neu', fingerAxis }}
        />
      </Box>
    </Box>
  );
}
