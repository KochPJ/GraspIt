import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Chip,
  IconButton,
  MenuItem,
  Select,
  Tooltip,
  Typography,
} from '@mui/material';
import FullscreenIcon from '@mui/icons-material/Fullscreen';
import FullscreenExitIcon from '@mui/icons-material/FullscreenExit';
import ViewColumnOutlinedIcon from '@mui/icons-material/ViewColumnOutlined';
import ViewStreamOutlinedIcon from '@mui/icons-material/ViewStreamOutlined';
import { buildCameraStreamUrl, startRecording, stopRecording } from '../../api/dataAcquis';
import { getDemoConfig, getDemoLive, getDemoModels, setDemoModel, setPolicyExecuting } from '../../api/demo';
import fraunhoferLogo from '../../assets/fraunhofer-logo.png';
import ConfirmDialog from '../annotation/ConfirmDialog';
import LiveTrajectoryView from './LiveTrajectoryView';
import ModelSelect from './ModelSelect';
import PolicyButton from './PolicyButton';

// What the big screen says above the streams. Plain text on purpose — easy to change for the next
// demo.
const TITLE = 'Recording demonstrations';
const LIVE_POLL_MS = 200;
// Which camera is in which view is a property of the screen the demo runs on, not of the robot, so
// it lives in that browser rather than in docker-compose. DATA_ACQUIS_DEMO_CAMERAS is the default.
const CAMERA_KEY = 'steribot.demo.cameras';
const VIEW_COUNT = 2;
// Side by side or one above the other. Like the camera choice, this belongs to the screen the demo
// is shown on - a wide projector wants something different from a portrait monitor - so it is
// remembered in that browser.
const LAYOUT_KEY = 'steribot.demo.layout';
const SIDE_BY_SIDE = 'side';
const STACKED = 'stacked';
// A 1x1 transparent GIF. Pointing the <img> at it drops the MJPEG connection it was holding — see
// the same constant in CameraStreamCard for why that matters.
const BLANK_IMAGE = 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;

function readStoredCameras() {
  try {
    const stored = JSON.parse(window.localStorage.getItem(CAMERA_KEY) || 'null');
    return Array.isArray(stored) && stored.every((v) => typeof v === 'string') ? stored : null;
  } catch {
    return null;
  }
}

function readStoredLayout() {
  try {
    return window.localStorage.getItem(LAYOUT_KEY) === STACKED ? STACKED : SIDE_BY_SIDE;
  } catch {
    return SIDE_BY_SIDE;
  }
}

function formatElapsed(seconds) {
  const s = Math.max(0, Math.floor(seconds));
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
}

/**
 * One camera, as large as its cell allows, with its own picker. The backend's MJPEG stream ends
 * after a while without frames, so the <img> is re-keyed when the camera comes back, and after a
 * failed load.
 */
function StreamTile({ name, label, stale, options, labelFor, onSelect, container }) {
  const imgRef = useRef(null);
  const retry = useRef(null);
  // Goes into the URL so that two views showing the SAME camera still request two *different*
  // URLs. Given identical ones, the browser attaches the second view to the first's pending
  // request, and that view never gets a frame of its own.
  const tileId = useRef(Math.random().toString(36).slice(2));
  const [attempt, setAttempt] = useState(0);
  const [state, setState] = useState('connecting');

  // One <img> for the life of the tile, pointed at a stream imperatively. Assigning src to the
  // same, still-attached element aborts the stream it was holding and starts the new one, so a
  // tile can never own two connections. Re-mounting the element instead (a changing key) does not
  // reliably release the old one, and a few camera changes then exhaust the browser's ~6
  // connections per host — every further stream waits for ever.
  useEffect(() => {
    const img = imgRef.current;
    if (!img) return undefined;
    if (!name) {
      img.src = BLANK_IMAGE;
      return undefined;
    }
    setState('connecting');
    img.src = `${buildCameraStreamUrl(name)}?tile=${tileId.current}&r=${attempt}`;
    return () => { img.src = BLANK_IMAGE; };
  }, [name, attempt]);

  // The backend ends a stream after a while without frames; ask for a fresh one once the camera is
  // publishing again.
  useEffect(() => {
    if (!stale) setAttempt((a) => a + 1);
  }, [stale]);

  useEffect(() => () => clearTimeout(retry.current), []);

  const handleError = () => {
    setState('failed');
    clearTimeout(retry.current);
    retry.current = setTimeout(() => setAttempt((a) => a + 1), 2000);
  };

  return (
    <Box
      sx={{
        position: 'relative',
        minHeight: 0,
        minWidth: 0,
        height: '100%',
        bgcolor: 'grey.100',
        border: '1px solid',
        borderColor: 'divider',
        borderRadius: 2,
        overflow: 'hidden',
        display: 'flex',
        alignItems: 'center',
        justifyContent: 'center',
      }}
    >
      {/* No alt text: a stream that has not arrived yet would show it sprawled across the tile.
          The overlay below says what is going on instead. */}
      <Box
        component="img"
        ref={imgRef}
        alt=""
        onError={handleError}
        onLoad={() => setState('live')}
        sx={{
          width: '100%',
          height: '100%',
          objectFit: 'contain',
          display: 'block',
          // These two cameras are mounted upside down on this machine. Hardcoded on purpose:
          // it is a property of this rig, not of the GUI - if a camera is ever remounted, or
          // another one is picked in the dropdown, this needs revisiting.
          transform: 'rotate(180deg)',
          visibility: name && state === 'live' ? 'visible' : 'hidden',
        }}
      />

      <Box
        sx={{
          position: 'absolute',
          top: 12,
          left: 12,
          bgcolor: 'rgba(255, 255, 255, 0.92)',
          borderLeft: '4px solid',
          borderColor: 'primary.main',
          borderRadius: 1,
        }}
      >
        <Select
          variant="standard"
          disableUnderline
          displayEmpty
          value={name && options.includes(name) ? name : ''}
          onChange={(e) => onSelect(e.target.value)}
          renderValue={(value) => (value ? labelFor(value) : 'Pick a camera')}
          sx={{
            '& .MuiSelect-select': { py: 0.5, pl: 1.25, pr: '28px !important', fontWeight: 600, fontSize: '0.85rem' },
          }}
          // See ModelSelect for why: the menu portals to document.body by default, which the
          // Fullscreen API never paints.
          MenuProps={{ container }}
        >
          {options.length === 0 && <MenuItem value="" disabled>No cameras reported</MenuItem>}
          {options.map((option) => (
            <MenuItem key={option} value={option}>{labelFor(option)}</MenuItem>
          ))}
        </Select>
      </Box>

      {(!name || stale || state !== 'live') && (
        <Box
          sx={{
            position: 'absolute',
            inset: 0,
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            bgcolor: 'rgba(248, 249, 250, 0.8)',
            pointerEvents: 'none',
          }}
        >
          <Typography variant="body1" color="text.secondary">
            {!name ? 'No camera selected'
              : stale || state === 'failed' ? `No signal from ${label}`
                : `Connecting to ${label}…`}
          </Typography>
        </Box>
      )}
    </Box>
  );
}

/** Red circle to start, red square to stop. The whole recording control on this screen. */
function RecordButton({ recording, busy, onClick }) {
  return (
    <Tooltip title={recording ? 'Stop recording' : 'Start recording'}>
      <span>
        <IconButton
          onClick={onClick}
          disabled={busy}
          sx={{
            width: 52,
            height: 52,
            border: '2px solid',
            borderColor: recording ? 'error.main' : 'divider',
            '&:hover': { borderColor: 'error.main' },
          }}
        >
          <Box
            sx={{
              bgcolor: busy ? 'grey.400' : 'error.main',
              ...(recording
                ? { width: 18, height: 18, borderRadius: 0.5 }
                : { width: 24, height: 24, borderRadius: '50%' }),
            }}
          />
        </IconButton>
      </span>
    </Tooltip>
  );
}

function RecordingBadge({ status }) {
  const recording = Boolean(status?.recording);
  const elapsed = recording && status?.recording_started_at ? Date.now() / 1000 - status.recording_started_at : 0;
  return (
    <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
      <Box>
        <Typography variant="body1" sx={{ fontWeight: 700, lineHeight: 1.2, fontVariantNumeric: 'tabular-nums' }}>
          {recording ? `REC ${formatElapsed(elapsed)}` : 'Not recording'}
        </Typography>
        <Typography variant="caption" color="text.secondary" sx={{ lineHeight: 1.2 }}>
          {status?.current_task || 'no task selected'}
        </Typography>
      </Box>
      {recording && status?.current_stage && (
        <Chip size="small" color="primary" label={status.current_stage} sx={{ ml: 0.5, fontWeight: 600 }} />
      )}
    </Box>
  );
}

/**
 * The demo screen: two cameras large, the TCP path being recorded with a stick-figure arm, one
 * record button, and — when a diffusion policy is configured — one switch to let it drive. Nothing
 * else: it is for an audience in front of a big screen, not for the operator. Fullscreen hides the
 * rest of the GUI; a Stopp stays in its header there, since the app bar's is out of sight.
 *
 * Mounted only while the tab is open, so its streams and its live poll stop when it is not shown.
 */
export default function DemoTab({ status, onNotify, onRobotStop }) {
  const rootRef = useRef(null);
  const [config, setConfig] = useState(null);
  const [configError, setConfigError] = useState('');
  const [live, setLive] = useState(null);
  const [liveError, setLiveError] = useState('');
  const [fullscreen, setFullscreen] = useState(false);
  const [confirmPolicy, setConfirmPolicy] = useState(false);
  const [policyBusy, setPolicyBusy] = useState(false);
  const [recordBusy, setRecordBusy] = useState(false);
  const [slots, setSlots] = useState(readStoredCameras);
  const [layout, setLayout] = useState(readStoredLayout);
  const [models, setModels] = useState(null);
  const [modelBusy, setModelBusy] = useState(false);

  useEffect(() => {
    getDemoConfig()
      .then(setConfig)
      .catch((e) => setConfigError(errorText(e, 'The demo view is not available')));
    // An empty list just hides the picker (ModelSelect), so a failure here is not fatal.
    getDemoModels().then(setModels).catch(() => {});
  }, []);

  // A chained timeout rather than an interval: the next poll starts only after the previous one has
  // answered, so a slow backend is never hit by a pile of overlapping requests.
  useEffect(() => {
    let cancelled = false;
    let timer = null;
    const tick = async () => {
      try {
        const data = await getDemoLive();
        if (!cancelled) {
          setLive(data);
          setLiveError('');
        }
      } catch (e) {
        if (!cancelled) setLiveError(errorText(e, 'Live robot data is not available'));
      } finally {
        if (!cancelled) timer = setTimeout(tick, LIVE_POLL_MS);
      }
    };
    tick();
    return () => {
      cancelled = true;
      clearTimeout(timer);
    };
  }, []);

  useEffect(() => {
    const onChange = () => setFullscreen(document.fullscreenElement === rootRef.current);
    document.addEventListener('fullscreenchange', onChange);
    return () => document.removeEventListener('fullscreenchange', onChange);
  }, []);

  // Nothing is stored until a camera is actually picked, so changing the compose default still
  // moves screens that were never touched.
  useEffect(() => {
    if (slots) {
      try {
        window.localStorage.setItem(CAMERA_KEY, JSON.stringify(slots));
      } catch {
        // storage blocked: the picks simply do not survive a reload
      }
    }
  }, [slots]);

  const defaultSlots = useMemo(
    () => (config?.cameras ?? []).slice(0, VIEW_COUNT).map((c) => c.name),
    [config],
  );
  const views = useMemo(() => {
    const chosen = slots ?? defaultSlots;
    return Array.from({ length: VIEW_COUNT }, (_, i) => chosen[i] ?? '');
  }, [slots, defaultSlots]);

  const cameraOptions = useMemo(() => {
    const names = (status?.cameras ?? []).map((c) => c.name);
    views.forEach((name) => {
      if (name && !names.includes(name)) names.push(name);   // keep a picked camera that went away
    });
    return names;
  }, [status, views]);

  const labelFor = useCallback(
    (name) => (config?.cameras ?? []).find((c) => c.name === name)?.label || name,
    [config],
  );

  const selectCamera = (index, name) => setSlots(() => {
    const next = [...views];
    next[index] = name;
    return next;
  });

  const sideBySide = layout === SIDE_BY_SIDE;

  const toggleLayout = () => setLayout((current) => {
    const next = current === SIDE_BY_SIDE ? STACKED : SIDE_BY_SIDE;
    try {
      window.localStorage.setItem(LAYOUT_KEY, next);
    } catch {
      // storage blocked: the choice simply does not survive a reload
    }
    return next;
  });

  const toggleFullscreen = () => {
    if (document.fullscreenElement) document.exitFullscreen?.();
    else rootRef.current?.requestFullscreen?.().catch(() => onNotify?.('Fullscreen was refused by the browser'));
  };

  const policy = live?.policy ?? config?.policy;
  const halted = Boolean(status?.halted);
  const recording = Boolean(status?.recording);

  const toggleRecording = async () => {
    setRecordBusy(true);
    try {
      const result = recording ? await stopRecording() : await startRecording();
      onNotify?.(result.message);
    } catch (e) {
      onNotify?.(errorText(e, recording ? 'Failed to stop recording' : 'Failed to start recording'));
    } finally {
      setRecordBusy(false);
    }
  };

  const switchPolicy = useCallback(async (executing) => {
    setPolicyBusy(true);
    try {
      const result = await setPolicyExecuting(executing);
      setLive((current) => (current ? { ...current, policy: result } : current));
      onNotify?.(executing ? `${result.model} is executing` : `${result.model} stopped`);
    } catch (e) {
      onNotify?.(errorText(e, 'Could not switch the policy'));
    } finally {
      setPolicyBusy(false);
    }
  }, [onNotify]);

  // Switching on lets a model move the robot, so it is confirmed; switching off never waits.
  const handlePolicyClick = () => {
    if (policy?.executing) switchPolicy(false);
    else setConfirmPolicy(true);
  };

  // No confirmation: swapping the checkpoint never moves the robot by itself, and the old model
  // keeps serving until the new one finishes loading (policy.switching, polled via live).
  const switchModel = useCallback(async (ckptPath) => {
    setModelBusy(true);
    try {
      const result = await setDemoModel(ckptPath);
      setLive((current) => (current ? { ...current, policy: result } : current));
    } catch (e) {
      onNotify?.(errorText(e, 'Could not switch the model'));
    } finally {
      setModelBusy(false);
    }
  }, [onNotify]);

  const cameraState = Object.fromEntries((status?.cameras ?? []).map((c) => [c.name, c]));

  return (
    <Box
      ref={rootRef}
      sx={{
        height: '100%',
        minHeight: 560,
        display: 'flex',
        flexDirection: 'column',
        gap: 2,
        bgcolor: 'background.default',
        ...(fullscreen && { p: 3 }),
      }}
    >
      <Box
        sx={{
          display: 'flex',
          alignItems: 'center',
          flexWrap: 'wrap',
          gap: 3,
          pb: 1.5,
          borderBottom: '3px solid',
          borderColor: 'primary.main',
        }}
      >
        <Box sx={{ flex: '1 1 320px', minWidth: 0, display: 'flex', alignItems: 'center', gap: 2 }}>
          {/* The app's AppBar carries this logo normally; fullscreen hides everything outside
              this tab's own root (rootRef), the AppBar included, so only here does it need its
              own copy - and only while fullscreen, to avoid showing it twice otherwise. */}
          {fullscreen && (
            <Box component="img" src={fraunhoferLogo} alt="Fraunhofer IPK" sx={{ height: 56, flexShrink: 0 }} />
          )}
          <Typography variant="h4" sx={{ fontWeight: 700, lineHeight: 1.15 }}>{TITLE}</Typography>
        </Box>
        <RecordButton recording={recording} busy={recordBusy} onClick={toggleRecording} />
        <RecordingBadge status={status} />
        {policy?.available && (
          <>
            <PolicyButton policy={policy} halted={halted} busy={policyBusy} onClick={handlePolicyClick} />
            <ModelSelect
              models={models?.models}
              recommendedId={models?.recommended_id}
              current={policy?.ckpt_path}
              busy={modelBusy || Boolean(policy?.switching)}
              disabled={Boolean(policy?.executing)}
              onChange={switchModel}
              container={rootRef.current}
            />
          </>
        )}
        {fullscreen && (
          <Button variant="contained" color="error" onClick={onRobotStop} sx={{ fontWeight: 700, minWidth: 120 }}>
            Stopp
          </Button>
        )}
        {/* Deliberately quiet: a small, low-contrast icon next to fullscreen. It is a property of
            the screen, set once, and must not compete with the record button. */}
        <Tooltip title={sideBySide ? 'Cameras above each other' : 'Cameras side by side'}>
          <IconButton onClick={toggleLayout} size="small" sx={{ color: 'text.disabled' }}>
            {sideBySide ? <ViewStreamOutlinedIcon fontSize="small" /> : <ViewColumnOutlinedIcon fontSize="small" />}
          </IconButton>
        </Tooltip>
        <Tooltip title={fullscreen ? 'Leave fullscreen' : 'Fullscreen for the big screen'}>
          <IconButton onClick={toggleFullscreen}>
            {fullscreen ? <FullscreenExitIcon /> : <FullscreenIcon />}
          </IconButton>
        </Tooltip>
      </Box>

      {configError && <Alert severity="error">{configError}</Alert>}

      <Box
        sx={{
          flex: 1,
          minHeight: 0,
          display: 'grid',
          gap: 2,
          // Side by side: both cameras across the top, the trajectory under them, equal height -
          // a rotate-able 3D plot needs real room, not a thin strip. Stacked: cameras down the
          // left, the trajectory tall on the right. Narrow screens get one column either way.
          gridTemplateColumns: { xs: '1fr', lg: sideBySide ? '1fr 1fr' : '2fr 1fr' },
          gridTemplateRows: {
            xs: 'repeat(3, minmax(260px, 1fr))',
            lg: sideBySide ? '1fr 1fr' : 'repeat(2, minmax(0, 1fr))',
          },
        }}
      >
        {views.map((name, i) => (
          <Box
            // eslint-disable-next-line react/no-array-index-key
            key={`view-${i}`}
            sx={{
              minHeight: 0,
              gridColumn: { lg: sideBySide ? i + 1 : 1 },
              gridRow: { lg: sideBySide ? 1 : i + 1 },
            }}
          >
            <StreamTile
              name={name}
              label={labelFor(name)}
              stale={name && cameraState[name] ? cameraState[name].stale : false}
              options={cameraOptions}
              labelFor={labelFor}
              container={rootRef.current}
              onSelect={(value) => selectCamera(i, value)}
            />
          </Box>
        ))}
        <Box
          sx={{
            minHeight: 0,
            gridColumn: { lg: sideBySide ? '1 / span 2' : 2 },
            gridRow: { lg: sideBySide ? 2 : '1 / span 2' },
            border: '1px solid',
            borderColor: 'divider',
            borderRadius: 2,
            bgcolor: 'background.paper',
            p: 2,
            display: 'flex',
            flexDirection: 'column',
            gap: 1,
          }}
        >
          <Typography variant="subtitle2" color="text.secondary">Recorded trajectory</Typography>
          <Box sx={{ flex: 1, minHeight: 0 }}>
            <LiveTrajectoryView live={live} error={liveError} />
          </Box>
        </Box>
      </Box>

      <ConfirmDialog
        open={confirmPolicy}
        title="Let the policy drive the robot?"
        confirmLabel="Execute"
        confirmColor="warning"
        busy={policyBusy}
        container={rootRef.current}
        onCancel={() => setConfirmPolicy(false)}
        onConfirm={async () => {
          await switchPolicy(true);
          setConfirmPolicy(false);
        }}
      >
        <Typography variant="body2" sx={{ mb: 1.5 }}>
          <strong>{policy?.model}</strong> will send trajectories to the robot until it is switched off here,
          or Stopp is pressed.
        </Typography>
        <Alert severity="warning">
          Make sure the workspace is clear and the pendant e-stop is within reach.
          {policy?.backend === 'mock' ? ' (Mock: nothing is actually sent.)' : ''}
        </Alert>
      </ConfirmDialog>
    </Box>
  );
}
