import React, {
  useCallback, useEffect, useMemo, useRef, useState,
} from 'react';
import {
  Alert,
  Box,
  Card,
  Chip,
  CircularProgress,
  Dialog,
  FormControlLabel,
  IconButton,
  MenuItem,
  Slider,
  Switch,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import CloseIcon from '@mui/icons-material/Close';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import NavigateBeforeIcon from '@mui/icons-material/NavigateBefore';
import NavigateNextIcon from '@mui/icons-material/NavigateNext';
import PauseIcon from '@mui/icons-material/Pause';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import SkipNextIcon from '@mui/icons-material/SkipNext';
import SkipPreviousIcon from '@mui/icons-material/SkipPrevious';
import { errorMessage } from '../../api/client';
import {
  episodeFrameUrl, getEpisode, getEpisodeCloud, getRealCamera,
} from '../../api/demo';
import { getSceneGeometry, getSceneTable } from '../../api/sampler';
import { getAssetText, getConfig } from '../../api/spheres';
import EpisodeRenderer from '../../lib/episodeRenderer';
import { GRASP_RESULTS, dateTime } from '../../lib/episodeSources';
import {
  DEPTH_GRADIENT, GRIPPER_CLOSED_COLOR, OBJECT_PATH_COLOR, TARGET_COLOR, TCP_COLOR, episodePlots, formatNumber,
  parseCloud, stepAt,
} from '../../lib/episodes';
import { loadStored, store } from '../../lib/storage';
import { stageLabel } from '../../lib/testSets';
import { parseUrdf, robotModel } from '../../lib/urdf';
import { VIEWS } from '../../lib/viewport';
import ViewControls from '../ViewControls';
import EpisodePlot from './EpisodePlot';

const SPEEDS = [0.25, 0.5, 1, 2];
const FRAME_KINDS = ['rgb', 'mask', 'depth'];
const sceneFile = (scene) => `${scene.replace(/\/+$/, '')}/scene.yaml`;
const pad = (n) => String(n).padStart(3, '0');
// Each plot's share of the row (lib/episodes.js: episodePlots)
const PLOT_WIDTHS = {
  joints: '2fr', error: '1fr', gripper: '1fr', heights: '1.4fr',
};

// The camera column's share of the width beside the 3D view (md and up): dragged by the divider
// between them, remembered in this browser (lib/storage)
const SPLIT_KEY = 'demo.episodeView';
const SPLIT_DEFAULT = 0.5;
// The least either side keeps [px]
const SPLIT_MIN_LEFT = 240;
const SPLIT_MIN_RIGHT = 300;
const DIVIDER_WIDTH = 12;

function storedSplit() {
  const { cameraShare } = loadStored(SPLIT_KEY);
  return cameraShare > 0 && cameraShare < 1 ? cameraShare : SPLIT_DEFAULT;
}

// The camera of an episode shown (/api/demo/episode: cameras): the one of that name, else its main one.
const cameraOf = (episode, name) => episode?.cameras?.find((c) => c.name === name) || episode?.cameras?.[0] || null;

// Which of FRAME_KINDS a camera has images of (a real one: no mask).
const kindsOf = (camera) => FRAME_KINDS.filter((kind) => !camera?.frames || camera.frames.includes(kind));

// All frames of an episode's camera (`camera`: its name, '' the main one), requested in step order.
// loaded counts the answered ones; onLoad(step), where set, hears of each - whoever shows the
// episode now.
function loadFrames(episode, camera = '') {
  const kinds = kindsOf(cameraOf(episode, camera));
  const frames = {
    rgb: [], mask: [], depth: [], loaded: 0, total: episode.steps * kinds.length, onLoad: null, camera,
  };
  for (let s = 0; s < episode.steps; s += 1) {
    kinds.forEach((kind) => {
      const img = new Image();
      const done = () => {
        frames.loaded += 1;
        frames.onLoad?.(s);
      };
      img.onload = done;
      img.onerror = done;
      img.src = episodeFrameUrl(episode.path, episode.version, s, kind, camera);
      frames[kind][s] = img;
    });
  }
  return frames;
}

// One line of the details: only what the episode has.
function Detail({ label, children }) {
  if (children === null || children === undefined || children === '') return null;
  return (
    <>
      <Typography variant="caption" color="text.secondary">{label}</Typography>
      <Typography variant="caption" sx={{ wordBreak: 'break-word' }}>{children}</Typography>
    </>
  );
}

const CAMERA_VIEWS = { hand: 'an der Hand', fixed: 'fest' };

// A real episode's (demo_recorder/real_episode.py).
function RealEpisodeDetails({ episode, task }) {
  const { meta } = episode;
  const tcp = meta.tcp_offset;
  const uncalibrated = (episode.cameras || []).filter((c) => !c.poses).map((c) => c.name);
  let scene = 'ohne Greifposen aufgenommen – 3D ohne Tisch und Objekte';
  if (meta.scene) scene = [meta.scene, meta.setup].filter(Boolean).join(' · ');
  else if (meta.grasp_file) scene = 'nicht zuzuordnen: Die Greifposen-Datei oder ihre registrierte Szene gibt es nicht mehr – 3D ohne Tisch und Objekte';
  return (
    <Box sx={{
      display: 'grid', gridTemplateColumns: 'max-content 1fr', columnGap: 1.5, rowGap: 0.25,
    }}
    >
      <Detail label="Aufgabe">{meta.task || task}</Detail>
      <Detail label="Objekt">
        {meta.object && `${meta.object}${Number.isFinite(meta.object_index) ? ` (Index ${meta.object_index})` : ''}`}
      </Detail>
      <Detail label="Griff">
        {[Number.isFinite(meta.rank) && `Rang ${meta.rank}`, GRASP_RESULTS[meta.result] || meta.result, meta.grasp_file]
          .filter(Boolean).join(' · ')}
      </Detail>
      <Detail label="Szene">{scene}</Detail>
      <Detail label="TCP">{tcp && `${formatNumber(tcp[2] * 1000, 1)} mm vor dem Flansch (Pendant bei der Aufnahme)`}</Detail>
      <Detail label="Aufnahme">
        {`${episode.steps} Schritte (Bilder der Hauptkamera) mit ${formatNumber(meta.record_hz, 0)} Hz · ${formatNumber(meta.duration, 2)} s`}
      </Detail>
      <Detail label={episode.cameras?.length > 1 ? 'Kameras' : 'Kamera'}>
        {(episode.cameras || []).map((c) => [
          `${c.name}: ${CAMERA_VIEWS[c.info?.view] || ''}`, `${c.width}×${c.height}`,
          c.info?.intrinsics && `fx ${formatNumber(c.info.intrinsics[0][0], 1)}`,
        ].filter(Boolean).join(' · ')).join(' | ')}
      </Detail>
      <Detail label="Ohne Kamerapose">
        {uncalibrated.length ? `${uncalibrated.join(', ')} – der Bag enthält ihre Kalibrierung nicht: keine Sichtpyramide, keine Punktwolke` : null}
      </Detail>
      <Detail label="Aufgenommen">{dateTime(meta.recorded_at)}</Detail>
      <Detail label="Bag">{episode.path}</Detail>
    </Box>
  );
}

function EpisodeDetails({ episode }) {
  const { meta } = episode;
  const mm = (m) => (Number.isFinite(m) ? `${formatNumber(m * 1000, 1)} mm` : null);
  const cm = (m) => (Number.isFinite(m) ? `${formatNumber(m * 100, 1)} cm` : null);
  const slip = meta.graspsim_slip;
  const texture = meta.textures?.[meta.object];
  const recorded = meta.recorded_at ? new Date(meta.recorded_at).toLocaleString('de-DE') : null;
  return (
    <Box sx={{
      display: 'grid', gridTemplateColumns: 'max-content 1fr', columnGap: 1.5, rowGap: 0.25,
    }}
    >
      <Detail label="Objekt">{`${meta.object}${Number.isFinite(meta.object_index) ? ` (Index ${meta.object_index})` : ''}`}</Detail>
      <Detail label="Trajektorie">{`t${pad(meta.trajectory)} · Griff ${meta.grasp_index ?? '?'}`}</Detail>
      <Detail label="GraspSim">
        {meta.graspsim_stage && `bis ${stageLabel(meta.graspsim_stage)} bestanden${slip ? ` · Rutschen ${mm(slip.position)}, ${formatNumber(slip.orientation, 1)}°` : ''}${slip?.since === 'lift' && slip.closing ? ` (beim Schließen ${mm(slip.closing.position)}, ${formatNumber(slip.closing.orientation, 1)}°)` : ''}`}
      </Detail>
      <Detail label="Gehoben">{Number.isFinite(meta.lift) && `${cm(meta.lift)} von ${cm(meta.lift_height)}`}</Detail>
      <Detail label="Greifer zu">{mm(meta.gripper_width_closed)}</Detail>
      <Detail label="Verschoben">
        {Number.isFinite(meta.pushed_on_approach) && `beim Anfahren ${mm(meta.pushed_on_approach)} · andere Objekte ${mm(meta.others_moved)}`}
      </Detail>
      <Detail label="Aufnahme">
        {`${episode.steps} Schritte mit ${meta.record_hz ?? '?'} Hz · ${formatNumber(meta.duration, 2)} s${meta.physics_steps ? ` · ${meta.physics_steps} Physikschritte` : ''}`}
      </Detail>
      <Detail label={episode.cameras?.length > 1 ? 'Kameras' : 'Kamera'}>
        {(episode.cameras || []).filter((c) => c.info).map((c) => `${c.name ? `${c.name}: ` : ''}${c.info.view} · ${c.width}×${c.height} · fx ${
          formatNumber(c.info.intrinsics?.[0]?.[0], 1)}`).join(' | ')}
      </Detail>
      <Detail label="Textur">{texture?.image}</Detail>
      <Detail label="Aufgenommen">{recorded}</Detail>
      <Detail label={episode.path.endsWith('.hdf5') ? 'Datei' : 'Bag'}>{episode.path}</Detail>
    </Box>
  );
}

// `dot`: a small hollow ball (the step's target, EpisodeRenderer.target) instead of a line.
function Legend({ color, dot = false, children }) {
  return (
    <Box sx={{
      display: 'flex', alignItems: 'center', gap: 0.5, flexShrink: 0,
    }}
    >
      <Box sx={dot ? {
        width: 9, height: 9, mx: '2.5px', borderRadius: '50%', border: `2px dotted ${color}`, flexShrink: 0,
      } : {
        width: 14, height: 0, borderTop: `3px solid ${color}`, flexShrink: 0,
      }}
      />
      <Typography variant="caption" color="text.secondary" sx={{ whiteSpace: 'nowrap' }}>{children}</Typography>
    </Box>
  );
}

/**
 * The episodes of `source` (lib/episodeSources.js) - the simulation's of a scene
 * (demo_recorder/demo_dataset.py) or the real cell's of a task -, one at a time: what its camera
 * saw - colour image with the target object's mask, depth in colour - its replay in 3D and its
 * values over time, all at the same step. Plays, steps and seeks (space, arrows, Home, End; a click
 * into a plot) - one episode, or all of them one after the other, the next one loaded ahead.
 * sphereConfigs: the robots' cuRobo configs, whose URDF the 3D view draws (null: not known yet).
 * choices: { label, value, options: [{ value, label }], onChange } - other sources to pick from, or none.
 * An episode can be deleted (button, Del key) - onChanged() then, for the scene list.
 */
function EpisodeView({
  source, choices, sphereConfigs, onClose, onChanged,
}) {
  const containerRef = useRef(null);
  const rendererRef = useRef(null);
  const handlers = useRef({});
  const rgbRef = useRef(null);
  const depthRef = useRef(null);
  const framesRef = useRef(null);

  const [list, setList] = useState(null);
  const [listError, setListError] = useState('');
  const [path, setPath] = useState('');
  const [episode, setEpisode] = useState(null);
  const [shownPath, setShownPath] = useState('');   // the path episode is of
  const [episodeLoad, setEpisodeLoad] = useState({ loading: false, error: '' });
  const [sceneLoad, setSceneLoad] = useState({ loading: false, error: '' });
  const [robotLoad, setRobotLoad] = useState({ loading: false, error: '' });
  const [step, setStep] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(1);
  const [loop, setLoop] = useState(false);
  const [playAll, setPlayAll] = useState(false);
  const [showMask, setShowMask] = useState(true);
  const [layers, setLayers] = useState({ paths: true, camera: true, cloud: false });
  const [projection, setProjection] = useState('perspective');
  const [framesLoaded, setFramesLoaded] = useState(0);
  // Which of the episode's cameras the images, the frustum and the point cloud are of (its name)
  const [cameraPick, setCameraPick] = useState('');
  const [cloudError, setCloudError] = useState('');
  const [deleting, setDeleting] = useState(false);
  const [deleteError, setDeleteError] = useState('');
  // The camera column's share of the row (SPLIT_KEY); while its divider is dragged, the share now
  const [split, setSplit] = useState(storedSplit);
  const rowRef = useRef(null);
  const splitDrag = useRef(null);

  const stepRef = useRef(0);
  stepRef.current = step;
  const showMaskRef = useRef(showMask);
  showMaskRef.current = showMask;
  const episodeRef = useRef(null);
  episodeRef.current = episode;
  const speedRef = useRef(speed);
  speedRef.current = speed;
  const loopRef = useRef(loop);
  loopRef.current = loop;
  const pathRef = useRef(path);
  pathRef.current = path;
  // The episode playing all of them goes on with: { path, episode, frames }, loaded ahead
  const ahead = useRef(null);
  // The next episode chosen plays on from its start
  const resume = useRef(false);
  // Playing all of them, the one after this (following, below)
  const nextRef = useRef(null);

  useEffect(() => {
    const renderer = new EpisodeRenderer(containerRef.current, handlers);
    rendererRef.current = renderer;
    return () => {
      renderer.dispose();
      rendererRef.current = null;
    };
  }, []);

  // The source's episodes; the first one shown.
  useEffect(() => {
    const controller = new AbortController();
    source.load(controller.signal)
      .then((data) => {
        setList(data);
        const first = data.episodes.find((e) => !e.missing);
        if (first) setPath(first.path);
      })
      .catch((e) => {
        if (controller.signal.aborted) return;
        setListError(e?.response?.status === 404 && /gibt es nicht\.$/.test(e.response.data?.detail || '')
          ? 'Die Demo-API kennt die Episodenansicht noch nicht – sie braucht einen Neustart (docker compose up -d demo_recorder).'
          : errorMessage(e, 'Die Episoden konnten nicht gelesen werden.'));
      });
    return () => controller.abort();
  }, [source.key]); // eslint-disable-line react-hooks/exhaustive-deps

  // The chosen episode - the one loaded ahead at once. Playing stops, unless it plays on.
  useEffect(() => {
    if (!path) return undefined;
    if (!resume.current) setPlaying(false);
    resume.current = false;
    const show = (data) => {
      setEpisode(data);
      setShownPath(path);
      setStep(0);
      setFramesLoaded(ahead.current?.episode === data ? ahead.current.frames.loaded : 0);
      setEpisodeLoad({ loading: false, error: '' });
    };
    if (ahead.current?.path === path) {
      show(ahead.current.episode);
      return undefined;
    }
    const controller = new AbortController();
    setEpisodeLoad({ loading: true, error: '' });
    getEpisode(path, controller.signal)
      .then(show)
      .catch((e) => {
        if (controller.signal.aborted) return;
        setPlaying(false);
        setEpisodeLoad({ loading: false, error: errorMessage(e, `${path} konnte nicht gelesen werden.`) });
      });
    return () => controller.abort();
  }, [path]);

  // Into the 3D view - framed the first time.
  const framed = useRef(false);
  useEffect(() => {
    if (!episode) return;
    rendererRef.current.setEpisode(episode);
    if (!framed.current) {
      framed.current = true;
      rendererRef.current.fitEpisode(VIEWS.iso);
    }
  }, [episode]);

  // The camera shown - of an episode with several, the one picked (the main one first).
  const shownCamera = cameraOf(episode, cameraPick);
  const cameraKey = shownCamera?.name || '';
  const kinds = kindsOf(shownCamera);
  const hasMask = kinds.includes('mask');
  const hasPose = !shownCamera || shownCamera.poses !== null;
  // A simulated camera always has what it needs; a real one's bag may be without its calibration
  const cloudPossible = hasPose && kinds.includes('depth') && (!source.real || !shownCamera || !!shownCamera.info?.intrinsics);
  useEffect(() => {
    if (episode && shownCamera) rendererRef.current?.setCamera(shownCamera);
  }, [episode, shownCamera]);

  // The camera on the hand as a block: its housing as the setup had it (what graspsim planned
  // around), else as the real camera's file has it - in the episode since it records it, before
  // that read from the file.
  useEffect(() => {
    const renderer = rendererRef.current;
    renderer?.setCameraBody(null);
    const camera = shownCamera?.info || episode?.meta.camera;
    if (!renderer || camera?.view !== 'hand') return undefined;
    const definition = episode.meta.setup_definition || {};
    const planned = (definition.cameras || (definition.camera ? [definition.camera] : []))
      .find((c) => !camera.real_camera?.file || c.file === camera.real_camera.file.split('/').pop());
    const known = planned || camera.real_camera?.collision;
    if (known) {
      renderer.setCameraBody(known);
      return undefined;
    }
    const file = camera.real_camera?.file;
    if (!file) return undefined;
    const controller = new AbortController();
    getRealCamera(file, controller.signal)
      .then((info) => { if (!controller.signal.aborted) renderer.setCameraBody(info.collision); })
      .catch(() => {});  // without it only the frustum
    return () => controller.abort();
  }, [episode, shownCamera]);

  // The episode's robot from the URDF of its cuRobo config.
  const robot = episode?.meta.robot;
  useEffect(() => {
    if (!robot || !sphereConfigs) return undefined;
    const controller = new AbortController();
    const config = sphereConfigs[robot] || `${robot}.yml`;
    setRobotLoad({ loading: true, error: '' });
    (async () => {
      const cfg = await getConfig(config, controller.signal);
      const urdf = parseUrdf(await getAssetText(cfg.urdf, controller.signal));
      return [cfg, robotModel(urdf, cfg)];
    })()
      .then(([cfg, model]) => {
        if (controller.signal.aborted) return;
        rendererRef.current.setRobot(model, cfg.asset_root, {});
        setRobotLoad({ loading: false, error: '' });
      })
      .catch((e) => {
        if (!controller.signal.aborted) setRobotLoad({ loading: false, error: errorMessage(e, `Der Roboter (${config}) konnte nicht geladen werden.`) });
      });
    return () => controller.abort();
  }, [robot, !sphereConfigs]); // eslint-disable-line react-hooks/exhaustive-deps

  // Table and objects of the episode's scene, from the sampler.
  const scenePath = episode?.meta.scene;
  useEffect(() => {
    if (!scenePath) {
      // A real episode without one: none of the one shown before either
      if (episode) rendererRef.current.clearScene();
      setSceneLoad({ loading: false, error: '' });
      return undefined;
    }
    const controller = new AbortController();
    const file = sceneFile(scenePath);
    setSceneLoad({ loading: true, error: '' });
    // Only shown, and lighter meshes for it anyway: the objects' simplified copies where they have one.
    Promise.all([getSceneTable(file, controller.signal), getSceneGeometry(file, controller.signal, 'simplified')])
      .then(([table, geometry]) => {
        if (controller.signal.aborted) return;
        rendererRef.current.setScene(table, geometry.objects);
        setSceneLoad({ loading: false, error: '' });
      })
      .catch((e) => {
        if (controller.signal.aborted) return;
        rendererRef.current.clearScene();
        setSceneLoad({ loading: false, error: errorMessage(e, `${file} konnte nicht geladen werden.`) });
      });
    return () => controller.abort();
  }, [scenePath, !episode]); // eslint-disable-line react-hooks/exhaustive-deps

  // ---- camera frames ------------------------------------------------------------------------

  const drawFrames = useCallback(() => {
    const frames = framesRef.current;
    if (!frames) return;
    const s = stepRef.current;
    const ready = (img) => img && img.complete && img.naturalWidth > 0;
    const paint = (canvas, images) => {
      if (!canvas || !ready(images[0])) return;      // keeps the last picture until it is there
      const ctx = canvas.getContext('2d');
      images.forEach((img) => {
        if (ready(img)) ctx.drawImage(img, 0, 0, canvas.width, canvas.height);
      });
    };
    paint(rgbRef.current, showMaskRef.current ? [frames.rgb[s], frames.mask[s]] : [frames.rgb[s]]);
    paint(depthRef.current, [frames.depth[s]]);
  }, []);

  // All frames of the episode loaded ahead, in step order - the start plays while the rest comes.
  // Those of an episode loaded ahead are there already.
  useEffect(() => {
    if (!episode) return undefined;
    let frames;
    if (ahead.current?.episode === episode && ahead.current.frames.camera === cameraKey) {
      frames = ahead.current.frames;
      ahead.current = null;
    } else {
      frames = loadFrames(episode, cameraKey);
    }
    framesRef.current = frames;
    [rgbRef.current, depthRef.current].forEach((canvas) => canvas?.getContext('2d').clearRect(0, 0, canvas.width, canvas.height));
    setFramesLoaded(frames.loaded);
    frames.onLoad = (s) => {
      if (frames.loaded % 12 === 0 || frames.loaded === frames.total) setFramesLoaded(frames.loaded);
      if (s === stepRef.current) drawFrames();
    };
    return () => {
      frames.onLoad = null;
    };
  }, [episode, cameraKey, drawFrames]);

  useEffect(() => {
    drawFrames();
    rendererRef.current?.showStep(step);
  }, [step, showMask, episode, drawFrames]);

  // ---- point cloud --------------------------------------------------------------------------

  // One request at a time; while it runs, only the latest step is remembered for the next.
  const cloudState = useRef({ busy: false, wanted: null });
  useEffect(() => {
    rendererRef.current?.setLayers(layers);
    if (!layers.cloud) rendererRef.current?.setCloud(null);
  }, [layers]);
  useEffect(() => {
    if (!episode || !layers.cloud) return;
    setCloudError('');
    if (!cloudPossible) {
      rendererRef.current?.setCloud(null);
      return;
    }
    const state = cloudState.current;
    state.wanted = step;
    if (state.busy) return;
    const fetchNext = () => {
      const target = state.wanted;
      state.wanted = null;
      state.busy = true;
      getEpisodeCloud(episode.path, episode.version, target, undefined, cameraKey)
        .then((buffer) => {
          if (episodeRef.current !== episode) return;
          rendererRef.current?.setCloud(parseCloud(buffer), showMaskRef.current);
          setCloudError('');
        })
        .catch((e) => setCloudError(errorMessage(e, 'Die Punktwolke konnte nicht geladen werden.')))
        .finally(() => {
          state.busy = false;
          if (state.wanted !== null && episodeRef.current === episode) fetchNext();
        });
    };
    fetchNext();
  }, [episode, step, layers.cloud, cameraKey, cloudPossible]);
  useEffect(() => {
    const renderer = rendererRef.current;
    if (renderer?.cloudData) renderer.setCloud(renderer.cloudData, showMask);
  }, [showMask]);

  // ---- playback -----------------------------------------------------------------------------

  const times = episode?.values.time || [];
  const last = Math.max(0, times.length - 1);
  useEffect(() => {
    if (!playing || !episode) return undefined;
    const ts = episode.values.time;
    const dt = ts.length > 1 ? ts[1] - ts[0] : 0.1;
    const end = ts[ts.length - 1] + dt;          // the last step shows for one step as well
    let clock = stepRef.current >= ts.length - 1 ? ts[0] : ts[stepRef.current];
    let before = performance.now();
    let frame = 0;
    const playingPath = pathRef.current;
    const tick = (now) => {
      if (pathRef.current !== playingPath) return;   // another episode chosen: it plays itself
      clock += ((now - before) / 1000) * speedRef.current;
      before = now;
      if (clock >= end) {
        // All of them: on with the next one (after the last, the first again with the loop)
        if (nextRef.current) {
          setStep(ts.length - 1);
          resume.current = true;
          setPath(nextRef.current);
          return;
        }
        if (!loopRef.current) {
          setStep(ts.length - 1);
          setPlaying(false);
          return;
        }
        clock = ts[0];
      }
      const next = stepAt(ts, clock);
      if (next !== stepRef.current) setStep(next);
      frame = requestAnimationFrame(tick);
    };
    frame = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(frame);
  }, [playing, episode]);

  const seek = (next) => {
    setPlaying(false);
    setStep(Math.max(0, Math.min(last, next)));
  };

  // ---- episodes -----------------------------------------------------------------------------

  const episodes = list?.episodes || [];
  const index = episodes.findIndex((e) => e.path === path);
  // Another episode: playing all of them, it plays on from its start.
  const choose = (next) => {
    if (next === path) return;
    resume.current = playAll && playing;
    setPath(next);
  };
  const pick = (delta) => {
    for (let i = index + delta; i >= 0 && i < episodes.length; i += delta) {
      if (!episodes[i].missing) {
        choose(episodes[i].path);
        return;
      }
    }
  };

  // The chosen episode deleted, after asking: on with the one after it (else the one before); the
  // last one gone, the view closes.
  const remove = async () => {
    const target = episodes[index];
    if (!target || deleting) return;
    if (!window.confirm(source.removeQuestion(target))) return;
    setDeleting(true);
    setDeleteError('');
    try {
      const data = await source.remove(target);
      const kept = (e) => !e.missing && data.episodes.some((d) => d.path === e.path);
      const next = episodes.slice(index + 1).find(kept) || episodes.slice(0, index).reverse().find(kept);
      if (ahead.current?.path === target.path) ahead.current = null;
      onChanged?.();
      if (!next) {
        onClose();
        return;
      }
      setPlaying(false);
      setList(data);
      setPath(next.path);
    } catch (e) {
      setDeleteError(errorMessage(e, 'Löschen fehlgeschlagen.'));
    } finally {
      setDeleting(false);
    }
  };

  // Playing all of them, the one after the one shown - with the loop, after the last the first
  // again; none where it would be this one again (the loop then repeats it).
  let following = null;
  const shown = episodes.findIndex((e) => e.path === shownPath);
  if (playAll) {
    for (let k = 1; k <= episodes.length; k += 1) {
      if (shown + k >= episodes.length && !loop) break;
      const e = episodes[(shown + k) % episodes.length];
      if (!e.missing) {
        following = e.path === shownPath ? null : e.path;
        break;
      }
    }
  }
  nextRef.current = following;

  // ... loaded ahead once this one's frames are all there, so that it starts at once.
  const totalFrames = episode ? episode.steps * kinds.length : 0;
  const framesDone = !!episode && framesLoaded >= totalFrames;
  useEffect(() => {
    if (!following || !framesDone || ahead.current?.path === following) return undefined;
    const controller = new AbortController();
    getEpisode(following, controller.signal)
      .then((data) => {
        // With the camera shown now, where the next one has it too
        const name = cameraOf(data, cameraKey)?.name === cameraKey ? cameraKey : '';
        ahead.current = { path: following, episode: data, frames: loadFrames(data, name) };
      })
      .catch(() => {});                           // loaded once more when it is its turn - with its error
    return () => controller.abort();
  }, [following, framesDone]); // eslint-disable-line react-hooks/exhaustive-deps

  const onKey = useRef(null);
  onKey.current = (e) => {
    const target = e.target instanceof HTMLElement ? e.target : null;
    // Typing, and the slider's own arrows, stay theirs; a switch keeps its space.
    if (target && (['TEXTAREA', 'SELECT'].includes(target.tagName)
      || (target.tagName === 'INPUT' && !['checkbox', 'radio'].includes(target.type)))) return;
    if (e.key === 'Escape') onClose();
    if (!episode) return;
    if (e.key === ' ') {
      if (target?.closest('button, input, [role="button"], [role="combobox"]')) return;
      e.preventDefault();
      setPlaying((p) => !p);
    } else if (e.key === 'ArrowRight') {
      seek(stepRef.current + 1);
    } else if (e.key === 'ArrowLeft') {
      seek(stepRef.current - 1);
    } else if (e.key === 'Home') {
      seek(0);
    } else if (e.key === 'End') {
      seek(last);
    } else if (e.key === 'Delete') {
      remove();
    }
  };
  useEffect(() => {
    const listener = (e) => onKey.current(e);
    window.addEventListener('keydown', listener);
    return () => window.removeEventListener('keydown', listener);
  }, []);

  const plots = useMemo(() => (episode ? episodePlots(episode) : null), [episode]);
  // The stage clicked last while a real episode was recorded, at this step
  const stage = [...(episode?.meta.stages || [])].reverse().find((s) => s.time <= (episode.values.time[step] ?? 0))?.stage;
  const has = (name) => !!episode?.values[name];
  const failed = list?.failed || [];
  const hasChoices = choices?.options.length > 1;
  const loadError = episodeLoad.error || sceneLoad.error || robotLoad.error;
  const depthRange = shownCamera?.depth_range || episode?.depth_range || [0, 1];
  const imageWidth = shownCamera?.width || episode?.width;
  const imageHeight = shownCamera?.height || episode?.height;

  // The divider: the camera column as wide as from the row's left edge to the pointer, both sides
  // kept at least SPLIT_MIN_*; a double click goes back to the default
  const grabSplit = (e) => {
    if (e.button !== 0) return;
    splitDrag.current = split;
    e.currentTarget.setPointerCapture(e.pointerId);
    e.preventDefault();
  };
  const moveSplit = (e) => {
    const row = rowRef.current;
    if (splitDrag.current === null || !row) return;
    const style = window.getComputedStyle(row);
    const left = row.getBoundingClientRect().left + parseFloat(style.paddingLeft);
    const width = row.clientWidth - parseFloat(style.paddingLeft) - parseFloat(style.paddingRight);
    if (width <= SPLIT_MIN_LEFT + DIVIDER_WIDTH + SPLIT_MIN_RIGHT) return;
    const px = Math.min(Math.max(e.clientX - left - DIVIDER_WIDTH / 2, SPLIT_MIN_LEFT), width - DIVIDER_WIDTH - SPLIT_MIN_RIGHT);
    splitDrag.current = px / width;
    setSplit(splitDrag.current);
  };
  const dropSplit = () => {
    if (splitDrag.current === null) return;
    store(SPLIT_KEY, { cameraShare: splitDrag.current });
    splitDrag.current = null;
  };
  const resetSplit = () => {
    setSplit(SPLIT_DEFAULT);
    store(SPLIT_KEY, { cameraShare: SPLIT_DEFAULT });
  };

  return (
    <Box sx={{
      height: '100%', display: 'flex', flexDirection: 'column', bgcolor: 'background.default', overflow: { xs: 'auto', md: 'hidden' },
    }}
    >
      <Box
        sx={{
          display: 'flex', alignItems: 'center', gap: 1.5, px: 2, py: 1, flexWrap: 'wrap',
          bgcolor: 'background.paper', borderBottom: 1, borderColor: 'divider',
        }}
      >
        <Typography variant="h6" noWrap sx={{ flexShrink: 0 }}>{hasChoices ? 'Episoden' : `Episoden · ${source.title}`}</Typography>
        {hasChoices && (
          <TextField
            select
            size="small"
            label={choices.label}
            value={choices.value}
            onChange={(e) => choices.onChange(e.target.value)}
            sx={{ minWidth: 180 }}
            SelectProps={{ displayEmpty: true }}
            InputLabelProps={{ shrink: true }}
          >
            {choices.options.map((o) => <MenuItem key={o.value} value={o.value}>{o.label}</MenuItem>)}
          </TextField>
        )}
        <Tooltip title="Vorherige Episode">
          <span><IconButton size="small" disabled={index <= 0} onClick={() => pick(-1)}><NavigateBeforeIcon /></IconButton></span>
        </Tooltip>
        <TextField
          select
          size="small"
          label={list ? `Episode (${index + 1} / ${episodes.length})` : 'Episode'}
          value={index >= 0 ? path : ''}
          onChange={(e) => choose(e.target.value)}
          sx={{ minWidth: 280, maxWidth: 520 }}
          disabled={!episodes.length}
        >
          {episodes.map((e) => (
            <MenuItem key={e.path} value={e.path} disabled={e.missing}>
              {e.missing ? `${source.label(e)} – Datei fehlt` : source.label(e)}
            </MenuItem>
          ))}
        </TextField>
        <Tooltip title="Nächste Episode">
          <span>
            <IconButton size="small" disabled={index < 0 || index >= episodes.length - 1} onClick={() => pick(1)}>
              <NavigateNextIcon />
            </IconButton>
          </span>
        </Tooltip>
        <Tooltip title={source.removeHint}>
          <span>
            <IconButton size="small" color="error" disabled={index < 0 || deleting} onClick={remove}>
              {deleting ? <CircularProgress size={18} color="inherit" /> : <DeleteOutlineIcon />}
            </IconButton>
          </span>
        </Tooltip>
        {list?.note && <Typography variant="caption" color="text.secondary">{list.note}</Typography>}
        {failed.length > 0 && (
          <Tooltip title={failed.join(' · ')}>
            <Chip size="small" variant="outlined" color="warning" label={`${failed.length} gescheitert, nicht gespeichert`} />
          </Tooltip>
        )}
        <Box sx={{ flex: 1 }} />
        {episode && framesLoaded < totalFrames && (
          <Typography variant="caption" color="text.secondary">{`Bilder ${framesLoaded} / ${totalFrames}`}</Typography>
        )}
        <Tooltip title="Schließen (Esc)">
          <IconButton onClick={onClose}><CloseIcon /></IconButton>
        </Tooltip>
      </Box>

      {deleteError && (
        <Alert severity="error" onClose={() => setDeleteError('')} sx={{ mx: 2, mt: 1.5 }}>{deleteError}</Alert>
      )}
      {(listError || (list && !episodes.length)) && (
        <Alert severity={listError ? 'error' : 'info'} sx={{ m: 2 }}>
          {listError || `In ${list.directory} sind keine Episoden.`}
        </Alert>
      )}

      <Box
        ref={rowRef}
        sx={{
          flex: 1, minHeight: { xs: 'auto', md: 0 }, display: 'flex', flexDirection: { xs: 'column', md: 'row' }, gap: { xs: 1.5, md: 0 }, p: 1.5,
        }}
      >
        <Box sx={{
          // Never so wide that the 3D view keeps less than its least, as the window narrows
          width: { xs: '100%', md: `min(${split * 100}%, calc(100% - ${DIVIDER_WIDTH + SPLIT_MIN_RIGHT}px))` },
          minWidth: { md: SPLIT_MIN_LEFT },
          flexShrink: 0,
          display: 'flex',
          flexDirection: 'column',
          gap: 1.5,
          minHeight: 0,
          overflow: { md: 'auto' },
        }}
        >
          <Card sx={{
            p: 1, display: 'flex', flexDirection: 'column', gap: 0.75, flexShrink: 0,
          }}
          >
            {episode?.cameras?.length > 1 && (
              <ToggleButtonGroup
                size="small"
                exclusive
                value={cameraKey}
                onChange={(_e, value) => value !== null && setCameraPick(value)}
                sx={{ flexWrap: 'wrap' }}
              >
                {episode.cameras.map((c, i) => (
                  <ToggleButton key={c.name} value={c.name} sx={{ textTransform: 'none', py: 0.25 }}>
                    {`${c.name}${i === 0 ? ' (Haupt)' : ''}`}
                  </ToggleButton>
                ))}
              </ToggleButtonGroup>
            )}
            {/* Colour and depth of the camera shown side by side (stacked where it is narrow) */}
            <Box sx={{
              display: 'grid', gridTemplateColumns: { xs: '1fr', sm: '1fr 1fr' }, columnGap: 1, rowGap: 0.75,
            }}
            >
              <Box sx={{
                display: 'flex', flexDirection: 'column', gap: 0.75, minWidth: 0,
              }}
              >
                <Box sx={{
                  display: 'flex', alignItems: 'center', gap: 1, minHeight: 28,
                }}
                >
                  <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>Farbbild</Typography>
                  {hasMask && (
                    <FormControlLabel
                      sx={{ mr: 0 }}
                      control={<Switch size="small" checked={showMask} onChange={(e) => setShowMask(e.target.checked)} />}
                      label={<Typography variant="caption" sx={{ color: TARGET_COLOR, fontWeight: 600 }}>Zielmaske</Typography>}
                    />
                  )}
                </Box>
                <canvas
                  ref={rgbRef}
                  width={imageWidth || 640}
                  height={imageHeight || 360}
                  style={{
                    width: '100%', aspectRatio: `${imageWidth || 16} / ${imageHeight || 9}`, background: '#DEE2E6', borderRadius: 4,
                  }}
                />
              </Box>
              <Box sx={{
                display: kinds.includes('depth') ? 'flex' : 'none', flexDirection: 'column', gap: 0.75, minWidth: 0,
              }}
              >
                <Box sx={{
                  display: 'flex', alignItems: 'center', gap: 1, minHeight: 28,
                }}
                >
                  <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>Tiefe</Typography>
                  <Typography variant="caption" color="text.secondary" noWrap>{`${formatNumber(depthRange[0], 2)} m`}</Typography>
                  <Tooltip title="Logarithmische Skala über die ganze Episode – nah rot, fern blau, schwarz: nichts getroffen">
                    <Box sx={{
                      flex: '0 1 120px', minWidth: 32, height: 10, borderRadius: 1, background: DEPTH_GRADIENT,
                    }}
                    />
                  </Tooltip>
                  <Typography variant="caption" color="text.secondary" noWrap>{`${formatNumber(depthRange[1], 2)} m`}</Typography>
                </Box>
                <canvas
                  ref={depthRef}
                  width={imageWidth || 640}
                  height={imageHeight || 360}
                  style={{
                    width: '100%', aspectRatio: `${imageWidth || 16} / ${imageHeight || 9}`, background: '#DEE2E6', borderRadius: 4,
                  }}
                />
              </Box>
            </Box>
          </Card>
          {episode && (
            <Card sx={{ p: 1.25, flexShrink: 0 }}>
              {source.real ? <RealEpisodeDetails episode={episode} task={source.title} /> : <EpisodeDetails episode={episode} />}
            </Card>
          )}
        </Box>

        <Box
          role="separator"
          aria-orientation="vertical"
          aria-label="Breite der Kamerabilder"
          title="Ziehen: Kamerabilder breiter oder schmaler · Doppelklick: zurück auf die Hälfte"
          onPointerDown={grabSplit}
          onPointerMove={moveSplit}
          onPointerUp={dropSplit}
          onPointerCancel={dropSplit}
          onDoubleClick={resetSplit}
          sx={{
            display: { xs: 'none', md: 'flex' },
            width: DIVIDER_WIDTH,
            flexShrink: 0,
            alignItems: 'center',
            justifyContent: 'center',
            cursor: 'col-resize',
            userSelect: 'none',
            touchAction: 'none',
            '& > span': { bgcolor: 'divider', transition: 'background-color 120ms' },
            '&:hover > span, &:active > span': { bgcolor: 'primary.main' },
          }}
        >
          <Box component="span" sx={{ width: 4, height: 48, borderRadius: 2 }} />
        </Box>

        <Card sx={{
          flex: 1, minWidth: { xs: 0, md: SPLIT_MIN_RIGHT }, minHeight: { xs: 420, md: 0 }, display: 'flex', flexDirection: 'column',
        }}
        >
          <Box sx={{
            p: 1, display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 1.5,
          }}
          >
            <ViewControls
              rendererRef={{ current: { fit: (direction) => rendererRef.current?.fitEpisode(direction) } }}
              projection={projection}
              onProjectionChange={(value) => {
                setProjection(value);
                rendererRef.current?.setProjection(value);
              }}
            />
            {[['paths', 'Bahnen', true], ['camera', 'Kamera', hasPose], ['cloud', 'Punktwolke', cloudPossible]].map(([key, label, possible]) => (
              <Tooltip key={key} title={possible ? '' : 'Im Bag steht nicht, wo diese Kamera war oder was sie maß'}>
                <FormControlLabel
                  sx={{ mr: 0 }}
                  disabled={!possible}
                  control={(
                    <Switch
                      size="small"
                      checked={layers[key] && possible}
                      onChange={(e) => setLayers((current) => ({ ...current, [key]: e.target.checked }))}
                    />
                  )}
                  label={<Typography variant="body2">{label}</Typography>}
                />
              </Tooltip>
            ))}
          </Box>
          <Box sx={{ position: 'relative', flex: 1, minHeight: 0 }}>
            <Box ref={containerRef} sx={{ position: 'absolute', inset: 0 }} />
            {(episodeLoad.loading || sceneLoad.loading || robotLoad.loading || loadError || cloudError) && (
              <Box sx={{
                position: 'absolute', inset: 0, display: 'flex', flexDirection: 'column', gap: 1, alignItems: 'center', justifyContent: 'center', p: 3, pointerEvents: 'none',
              }}
              >
                {(episodeLoad.loading || sceneLoad.loading || robotLoad.loading) && <CircularProgress />}
                {loadError && <Alert severity="error">{loadError}</Alert>}
                {cloudError && layers.cloud && <Alert severity="warning">{cloudError}</Alert>}
              </Box>
            )}
            <Box sx={{
              position: 'absolute', left: 8, bottom: 6, maxWidth: 'calc(100% - 16px)', display: 'flex', flexWrap: 'wrap', columnGap: 1.5,
              px: 1, py: 0.25, borderRadius: 1, bgcolor: 'rgba(255, 255, 255, 0.85)', pointerEvents: 'none',
            }}
            >
              <Legend color={TCP_COLOR}>TCP-Bahn offen</Legend>
              {(!episode || has('action/gripper')) && <Legend color={GRIPPER_CLOSED_COLOR}>… nach dem Schließbefehl</Legend>}
              {(!episode || has('obs/object_pose')) && (
                <Legend color={OBJECT_PATH_COLOR}>
                  {source.real ? 'Objektbahn – angenommen: ab dem Griff fest am TCP' : 'Objektbahn'}
                </Legend>
              )}
              {has('action/tcp_pose') && (
                <Legend color={GRIPPER_CLOSED_COLOR} dot>Aktion: wo der TCP im nächsten Schritt sein soll</Legend>
              )}
              {(!source.real || episode?.meta.scene) && (
                <Legend color={TARGET_COLOR}>{source.real ? 'gegriffenes Objekt, wie registriert' : 'gegriffenes Objekt'}</Legend>
              )}
              {hasPose && <Legend color="#5F3DC4">Kamera</Legend>}
            </Box>
          </Box>
        </Card>
      </Box>

      <Box sx={{
        px: 2, py: 0.5, display: 'flex', alignItems: 'center', gap: 1, bgcolor: 'background.paper', borderTop: 1, borderColor: 'divider', flexWrap: 'wrap',
      }}
      >
        <Tooltip title="Anfang (Pos1)">
          <span><IconButton size="small" disabled={!episode} onClick={() => seek(0)}><SkipPreviousIcon /></IconButton></span>
        </Tooltip>
        <Tooltip title="Schritt zurück (←)">
          <span><IconButton size="small" disabled={!episode} onClick={() => seek(step - 1)}><NavigateBeforeIcon /></IconButton></span>
        </Tooltip>
        <Tooltip title={playing ? 'Anhalten (Leertaste)' : 'Abspielen (Leertaste)'}>
          <span>
            <IconButton color="primary" disabled={!episode} onClick={() => setPlaying((p) => !p)}>
              {playing ? <PauseIcon /> : <PlayArrowIcon />}
            </IconButton>
          </span>
        </Tooltip>
        <Tooltip title="Schritt vor (→)">
          <span><IconButton size="small" disabled={!episode} onClick={() => seek(step + 1)}><NavigateNextIcon /></IconButton></span>
        </Tooltip>
        <Tooltip title="Ende (Ende)">
          <span><IconButton size="small" disabled={!episode} onClick={() => seek(last)}><SkipNextIcon /></IconButton></span>
        </Tooltip>
        <Slider
          size="small"
          min={0}
          max={last || 1}
          step={1}
          value={Math.min(step, last)}
          disabled={!episode}
          onChange={(_e, value) => seek(value)}
          sx={{ flex: 1, minWidth: 160, mx: 1 }}
        />
        <Typography variant="caption" sx={{ fontVariantNumeric: 'tabular-nums', minWidth: 190, textAlign: 'right' }}>
          {episode
            ? `Schritt ${step + 1} / ${times.length} · ${formatNumber(times[step], 2)} / ${formatNumber(times[last], 2)} s`
            : '–'}
        </Typography>
        {stage && <Chip size="small" color="primary" variant="outlined" label={`Phase: ${stage}`} />}
        <TextField
          select
          size="small"
          value={speed}
          onChange={(e) => setSpeed(Number(e.target.value))}
          sx={{ width: 90 }}
          SelectProps={{ renderValue: (v) => `${String(v).replace('.', ',')}×` }}
        >
          {SPEEDS.map((v) => <MenuItem key={v} value={v}>{`${String(v).replace('.', ',')}×`}</MenuItem>)}
        </TextField>
        <Tooltip title="Am Ende einer Episode gleich die nächste – mit Schleife nach der letzten wieder die erste">
          <FormControlLabel
            sx={{ mr: 0 }}
            control={<Switch size="small" checked={playAll} disabled={episodes.length < 2} onChange={(e) => setPlayAll(e.target.checked)} />}
            label={<Typography variant="body2">Alle Episoden</Typography>}
          />
        </Tooltip>
        <Tooltip title={playAll ? 'Alle Episoden immer wieder' : 'Die Episode immer wieder'}>
          <FormControlLabel
            sx={{ mr: 0 }}
            control={<Switch size="small" checked={loop} onChange={(e) => setLoop(e.target.checked)} />}
            label={<Typography variant="body2">Schleife</Typography>}
          />
        </Tooltip>
      </Box>

      {plots?.plots.length > 0 && (
        <Box sx={{
          height: { xs: 'auto', md: 330, lg: 200 }, flexShrink: 0, display: 'grid', gap: 1.5, px: 2, pt: 1, pb: 1.5,
          gridTemplateColumns: { xs: '1fr', sm: '1fr 1fr', lg: plots.plots.map((plot) => PLOT_WIDTHS[plot.key]).join(' ') },
          gridAutoRows: { xs: 170, md: 'auto' },
          bgcolor: 'background.paper',
        }}
        >
          {plots.plots.map((plot) => (
            <EpisodePlot key={plot.key} plot={plot} times={times} bands={plots.bands} step={step} onSeek={seek} />
          ))}
        </Box>
      )}
    </Box>
  );
}

export default function EpisodeDialog({ open, onClose, ...props }) {
  return (
    <Dialog open={open} fullScreen onClose={onClose} disableEscapeKeyDown>
      {open && props.source && <EpisodeView key={props.source.key} onClose={onClose} {...props} />}
    </Dialog>
  );
}
