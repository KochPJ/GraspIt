import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  CircularProgress,
  Collapse,
  FormControl,
  Grid,
  IconButton,
  InputLabel,
  MenuItem,
  Select,
  Slider,
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableRow,
  Tooltip,
  Typography,
} from '@mui/material';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import NavigateBeforeIcon from '@mui/icons-material/NavigateBefore';
import NavigateNextIcon from '@mui/icons-material/NavigateNext';
import PauseIcon from '@mui/icons-material/Pause';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import { buildBagFrameUrl, getBag, getBagMotion, saveBagAnnotation } from '../../api/annotation';
import BagAnnotationPanel from './BagAnnotationPanel';
import BagTimeline from './BagTimeline';
import { errorText, formatBytes, formatRecordedAt, formatSeconds } from './format';
import { nearestIndex } from './motion';
import { draftFromAnnotation, markersToSegments, sameDraft } from './segments';
import TrajectoryView from './TrajectoryView';

// The backend downscales frames to this before sending them. CirLog frames are several times wider
// than the player, and full-size JPEGs make scrubbing visibly lag.
const FRAME_MAX_WIDTH = 960;
// Playback follows the recorded gaps between frames, but a stall in the recording (seconds with no
// frame) is capped so playback does not look frozen.
const MAX_PLAYBACK_GAP_MS = 1000;
const MEDIA_HEIGHT = { xs: 280, md: '42vh' };
const TRAJECTORY_MODE_KEY = 'steribot.annotation.trajectoryMode';

function readTrajectoryMode() {
  try {
    return window.localStorage.getItem(TRAJECTORY_MODE_KEY) === 'absolute' ? 'absolute' : 'relative';
  } catch {
    return 'relative';
  }
}

// Keyboard scrubbing must not steal keys from anything that wants them: text fields, open menus and
// dialogs, and the tab bar (whose arrow keys switch tabs).
function keyBelongsElsewhere(target) {
  if (!target) return false;
  const tag = target.tagName;
  if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || target.isContentEditable) return true;
  return Boolean(target.closest?.('[role="dialog"], [role="listbox"], [role="menu"], [role="tablist"], [role="combobox"]'));
}

/**
 * One bag, opened: player, trajectory, timeline and the annotation editor.
 *
 * Mounted with a key per bag, so opening another bag starts from a clean slate — and nothing short
 * of that resets the editor. Scrubbing, switching camera topic or trajectory mode refetches or
 * recomputes data but never touches the draft, so in-progress edits survive all of it.
 */
export default function BagDetail({
  active = true,
  root,
  task,
  bagName,
  stageLabels,
  stageLabelsSource,
  writable,
  onSaved,
  onRequestDelete,
  onDirtyChange,
  onEditExperiment,
  onNotify,
}) {
  const [detail, setDetail] = useState(null);
  const [loadError, setLoadError] = useState('');
  const [imageTopic, setImageTopic] = useState(null);
  const [frameIndex, setFrameIndex] = useState(0);
  const [cursorS, setCursorS] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [frameSrc, setFrameSrc] = useState(null);
  const [framePending, setFramePending] = useState(false);
  const [frameError, setFrameError] = useState('');
  const [motion, setMotion] = useState(null);
  const [motionError, setMotionError] = useState('');
  const [trajectoryMode, setTrajectoryMode] = useState(readTrajectoryMode);
  const [draft, setDraft] = useState(null);
  const [baseline, setBaseline] = useState(null);
  const [seeded, setSeeded] = useState(false);
  const [saving, setSaving] = useState(false);
  const [showTopics, setShowTopics] = useState(false);

  // Request sequence numbers. Every async result checks that it is still the latest of its kind
  // before it touches state: overlapping slow responses otherwise land out of order, and a scrub
  // visibly jumps back to a frame the operator has already moved past.
  const detailSeq = useRef(0);
  const frameSeq = useRef(0);
  const draftInitialized = useRef(false);
  const cursorRef = useRef(0);
  cursorRef.current = cursorS;

  const frameTimes = useMemo(() => detail?.frame_times_s ?? [], [detail]);
  const markers = useMemo(() => detail?.stage_markers ?? [], [detail]);
  const activeImageTopic = detail?.image_topic ?? null;

  const timelineEnd = useMemo(() => {
    const tcpTimes = motion?.tcp?.times_s ?? [];
    return Math.max(
      detail?.duration_s || 0,
      frameTimes[frameTimes.length - 1] || 0,
      tcpTimes[tcpTimes.length - 1] || 0,
      ...markers.map((m) => m.t_s),
    ) || 1;
  }, [detail, frameTimes, markers, motion]);

  // --- data ----------------------------------------------------------------------------------

  useEffect(() => {
    const seq = ++detailSeq.current;
    getBag(root, task, bagName, imageTopic)
      .then((data) => {
        if (seq !== detailSeq.current) return;
        setDetail(data);
        setLoadError('');
        const times = data.frame_times_s || [];
        if (times.length) {
          // Stay at the same moment when the camera topic changes, not at frame 0.
          const i = nearestIndex(times, cursorRef.current);
          setFrameIndex(i);
          setCursorS(times[i]);
        }
        if (!draftInitialized.current) {
          draftInitialized.current = true;
          const saved = draftFromAnnotation(data.annotation);
          const end = Math.max(data.duration_s || 0, times[times.length - 1] || 0);
          if (!data.annotation && data.stage_markers?.length) {
            // Never annotated, but the operator clicked stages while recording: start from those.
            const fromRecording = { ...saved, segments: markersToSegments(data.stage_markers, end) };
            setDraft(fromRecording);
            setBaseline(fromRecording);
            setSeeded(fromRecording.segments.length > 0);
          } else {
            setDraft(saved);
            setBaseline(saved);
          }
        }
      })
      .catch((e) => {
        if (seq === detailSeq.current) setLoadError(errorText(e, 'Could not open this bag'));
      });
  }, [root, task, bagName, imageTopic]);

  // The TCP track and gripper state, once per bag. The window around the playhead is computed in the
  // browser from this, so scrubbing costs no request.
  useEffect(() => {
    let cancelled = false;
    getBagMotion(root, task, bagName)
      .then((data) => {
        if (!cancelled) setMotion(data);
      })
      .catch((e) => {
        if (!cancelled) setMotionError(errorText(e, 'Could not read the TCP track'));
      });
    return () => { cancelled = true; };
  }, [root, task, bagName]);

  // Frames are preloaded off-screen and swapped in only once decoded, so the player never flashes
  // blank between frames. Handlers are detached on cleanup as well as sequence-checked.
  useEffect(() => {
    if (!activeImageTopic || !frameTimes.length) {
      setFrameSrc(null);
      return undefined;
    }
    const seq = ++frameSeq.current;
    const url = buildBagFrameUrl(root, task, bagName, activeImageTopic, frameIndex, FRAME_MAX_WIDTH);
    const image = new Image();
    setFramePending(true);
    image.onload = () => {
      if (seq !== frameSeq.current) return;
      setFrameSrc(url);
      setFrameError('');
      setFramePending(false);
    };
    image.onerror = () => {
      if (seq !== frameSeq.current) return;
      setFrameError(`Frame ${frameIndex + 1} could not be decoded`);
      setFramePending(false);
    };
    image.src = url;
    return () => {
      image.onload = null;
      image.onerror = null;
    };
  }, [root, task, bagName, activeImageTopic, frameIndex, frameTimes.length]);

  const handleTrajectoryMode = (mode) => {
    setTrajectoryMode(mode);
    try {
      window.localStorage.setItem(TRAJECTORY_MODE_KEY, mode);
    } catch {
      // storage blocked: the choice simply does not survive a reload
    }
  };

  // --- navigation ----------------------------------------------------------------------------

  const showFrame = useCallback((index) => {
    setFrameIndex(index);
    setCursorS(frameTimes[index]);
  }, [frameTimes]);

  // Any manual navigation stops playback first, so the operator's seek is never overridden by the
  // next scheduled frame.
  const seek = useCallback((t) => {
    setPlaying(false);
    if (frameTimes.length) showFrame(nearestIndex(frameTimes, t));
    else setCursorS(Math.min(Math.max(0, t), timelineEnd));
  }, [frameTimes, showFrame, timelineEnd]);

  const step = useCallback((delta) => {
    if (!frameTimes.length) return;
    setPlaying(false);
    showFrame(Math.min(frameTimes.length - 1, Math.max(0, frameIndex + delta)));
  }, [frameTimes, frameIndex, showFrame]);

  const togglePlay = useCallback(() => {
    if (frameTimes.length < 2) return;
    if (playing) {
      setPlaying(false);
      return;
    }
    if (frameIndex >= frameTimes.length - 1) showFrame(0);
    setPlaying(true);
  }, [frameTimes, frameIndex, playing, showFrame]);

  // Playback at the recorded rate: the next frame is scheduled after the real gap between the two
  // frames' timestamps, not at a fixed FPS. Frames that cannot be fetched that fast are skipped by
  // the sequence check above, so playback keeps real time rather than falling behind it.
  useEffect(() => {
    if (!playing) return undefined;
    if (frameIndex >= frameTimes.length - 1) {
      setPlaying(false);
      return undefined;
    }
    const gapMs = (frameTimes[frameIndex + 1] - frameTimes[frameIndex]) * 1000;
    const id = setTimeout(() => showFrame(frameIndex + 1), Math.min(MAX_PLAYBACK_GAP_MS, Math.max(10, gapMs)));
    return () => clearTimeout(id);
  }, [playing, frameIndex, frameTimes, showFrame]);

  // The tab stays mounted while hidden. Playback stops, and the shortcuts detach, so Space and the
  // arrow keys never act on a player the operator cannot see.
  useEffect(() => {
    if (!active) setPlaying(false);
  }, [active]);

  useEffect(() => {
    if (!active) return undefined;
    const onKey = (event) => {
      if (event.defaultPrevented || event.altKey || event.ctrlKey || event.metaKey) return;
      if (keyBelongsElsewhere(event.target)) return;
      if (event.key === 'ArrowLeft' || event.key === 'ArrowRight') {
        event.preventDefault();
        step((event.key === 'ArrowLeft' ? -1 : 1) * (event.shiftKey ? 10 : 1));
      } else if (event.key === ' ' && event.target?.tagName !== 'BUTTON') {
        event.preventDefault();
        togglePlay();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [active, step, togglePlay]);

  // --- editing -------------------------------------------------------------------------------

  const dirty = Boolean(draft && baseline && !sameDraft(draft, baseline));

  useEffect(() => {
    onDirtyChange?.(dirty);
  }, [dirty, onDirtyChange]);
  useEffect(() => () => onDirtyChange?.(false), [onDirtyChange]);

  // A reload or closed tab would otherwise drop edits without a word.
  useEffect(() => {
    if (!dirty) return undefined;
    const warn = (event) => {
      event.preventDefault();
      event.returnValue = '';
    };
    window.addEventListener('beforeunload', warn);
    return () => window.removeEventListener('beforeunload', warn);
  }, [dirty]);

  // Colours follow the experiment's stage order; a stale stage outside the list still gets one.
  const vocabulary = useMemo(() => {
    const labels = [...stageLabels];
    (draft?.segments ?? []).forEach((s) => {
      if (s.stage && !labels.includes(s.stage)) labels.push(s.stage);
    });
    return labels;
  }, [stageLabels, draft]);

  const handleSave = async () => {
    setSaving(true);
    try {
      const saved = await saveBagAnnotation({ root, task, bag: bagName, ...draft });
      // Adopt what the server stored — sorted, validated, anchored — rather than what was sent.
      const canonical = draftFromAnnotation(saved);
      setDraft(canonical);
      setBaseline(canonical);
      setSeeded(false);
      setDetail((current) => (current ? { ...current, annotation: saved } : current));
      onSaved?.(saved);
      onNotify?.(`Annotation for '${bagName}' saved`);
    } catch (e) {
      onNotify?.(errorText(e, 'Failed to save the annotation'));
    } finally {
      setSaving(false);
    }
  };

  const handleSlider = (_event, value) => {
    if (frameTimes.length) {
      setPlaying(false);
      showFrame(value);
    } else {
      seek(value);
    }
  };

  // --- render --------------------------------------------------------------------------------

  if (!detail || !draft) {
    return (
      <Card>
        <CardContent sx={{ display: 'flex', alignItems: 'center', gap: 1.5 }}>
          {loadError ? (
            <Alert severity="error" sx={{ flex: 1 }}>{loadError}</Alert>
          ) : (
            <>
              <CircularProgress size={18} />
              <Typography variant="body2" color="text.secondary">Opening {bagName}…</Typography>
            </>
          )}
        </CardContent>
      </Card>
    );
  }

  return (
    <Grid container spacing={2}>
      <Grid item xs={12} lg={8}>
        <Card>
          <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
            <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap' }}>
              <Box sx={{ flex: '1 1 260px', minWidth: 0 }}>
                <Typography variant="body1" noWrap sx={{ fontWeight: 600 }}>{bagName}</Typography>
                <Typography variant="caption" color="text.secondary" component="div" noWrap>
                  {formatRecordedAt(detail.start_ns)} · {formatSeconds(detail.duration_s)}
                  {' · '}{formatBytes(detail.size_bytes)} · {detail.message_count} messages
                  {detail.has_stage_topic ? ` · ${markers.length} recorded stage click(s)` : ''}
                </Typography>
              </Box>
              {detail.image_topics.length > 1 && (
                <FormControl size="small" sx={{ minWidth: 220 }}>
                  <InputLabel id="bag-image-topic-label">Camera</InputLabel>
                  <Select
                    labelId="bag-image-topic-label"
                    label="Camera"
                    value={activeImageTopic ?? ''}
                    onChange={(e) => setImageTopic(e.target.value)}
                  >
                    {detail.image_topics.map((topic) => (
                      <MenuItem key={topic} value={topic}>{topic}</MenuItem>
                    ))}
                  </Select>
                </FormControl>
              )}
              <Tooltip title={writable ? 'Move this bag to the trash folder' : 'This bag root is read-only'}>
                <span>
                  <Button
                    size="small"
                    color="error"
                    variant="outlined"
                    startIcon={<DeleteOutlineIcon />}
                    disabled={!writable}
                    onClick={() => onRequestDelete(detail)}
                  >
                    Delete…
                  </Button>
                </span>
              </Tooltip>
            </Box>

            {loadError && (
              <Alert severity="error" onClose={() => setLoadError('')} sx={{ py: 0 }}>
                <Typography variant="caption">{loadError}</Typography>
              </Alert>
            )}

            <Box sx={{ display: 'flex', gap: 2, flexWrap: 'wrap' }}>
              <Box
                sx={{
                  flex: '3 1 380px',
                  minWidth: 0,
                  position: 'relative',
                  bgcolor: 'grey.100',
                  borderRadius: 1,
                  overflow: 'hidden',
                  display: 'flex',
                  alignItems: 'center',
                  justifyContent: 'center',
                  height: MEDIA_HEIGHT,
                }}
              >
                {!activeImageTopic ? (
                  <Typography variant="body2" color="text.secondary" sx={{ px: 2, textAlign: 'center' }}>
                    This bag has no compressed camera topic. Use the timeline to place stages.
                  </Typography>
                ) : frameSrc ? (
                  <Box
                    component="img"
                    src={frameSrc}
                    alt={`${bagName}, frame ${frameIndex + 1}`}
                    sx={{ maxWidth: '100%', maxHeight: '100%', objectFit: 'contain', display: 'block' }}
                  />
                ) : (
                  !frameError && <CircularProgress size={24} />
                )}
                {framePending && frameSrc && (
                  <CircularProgress size={16} sx={{ position: 'absolute', top: 8, right: 8 }} />
                )}
                {frameError && (
                  <Alert severity="warning" sx={{ position: 'absolute', left: 8, right: 8, bottom: 8, py: 0 }}>
                    <Typography variant="caption">{frameError}</Typography>
                  </Alert>
                )}
              </Box>

              <Box sx={{ flex: '2 1 280px', minWidth: 0, height: MEDIA_HEIGHT }}>
                <TrajectoryView
                  motion={motion}
                  motionError={motionError}
                  cursorS={cursorS}
                  mode={trajectoryMode}
                  onModeChange={handleTrajectoryMode}
                />
              </Box>
            </Box>

            <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
              <Tooltip title="Previous frame (←, Shift: 10)">
                <span>
                  <IconButton size="small" onClick={() => step(-1)} disabled={!frameTimes.length || frameIndex === 0}>
                    <NavigateBeforeIcon />
                  </IconButton>
                </span>
              </Tooltip>
              <Tooltip title={playing ? 'Pause (Space)' : 'Play at recorded speed (Space)'}>
                <span>
                  <IconButton size="small" color="primary" onClick={togglePlay} disabled={frameTimes.length < 2}>
                    {playing ? <PauseIcon /> : <PlayArrowIcon />}
                  </IconButton>
                </span>
              </Tooltip>
              <Tooltip title="Next frame (→, Shift: 10)">
                <span>
                  <IconButton
                    size="small"
                    onClick={() => step(1)}
                    disabled={!frameTimes.length || frameIndex >= frameTimes.length - 1}
                  >
                    <NavigateNextIcon />
                  </IconButton>
                </span>
              </Tooltip>
              <Slider
                size="small"
                value={frameTimes.length ? frameIndex : cursorS}
                min={0}
                max={frameTimes.length ? Math.max(0, frameTimes.length - 1) : timelineEnd}
                step={frameTimes.length ? 1 : 0.01}
                onChange={handleSlider}
                sx={{ mx: 1.5, flex: 1 }}
              />
              <Typography
                variant="caption"
                color="text.secondary"
                sx={{ fontVariantNumeric: 'tabular-nums', whiteSpace: 'nowrap' }}
              >
                {formatSeconds(cursorS)} / {formatSeconds(timelineEnd)}
                {frameTimes.length ? ` · frame ${frameIndex + 1}/${frameTimes.length}` : ''}
              </Typography>
            </Box>

            <BagTimeline
              durationS={timelineEnd}
              cursorS={cursorS}
              segments={draft.segments}
              markers={markers}
              gripper={motion?.gripper}
              vocabulary={vocabulary}
              onSeek={seek}
            />

            <Box>
              <Button size="small" onClick={() => setShowTopics((shown) => !shown)}>
                {showTopics ? 'Hide' : 'Show'} topics ({detail.topic_count})
              </Button>
              <Collapse in={showTopics} unmountOnExit>
                <Box sx={{ overflowX: 'auto' }}>
                  <Table size="small">
                    <TableHead>
                      <TableRow>
                        <TableCell>Topic</TableCell>
                        <TableCell>Type</TableCell>
                        <TableCell align="right">Messages</TableCell>
                      </TableRow>
                    </TableHead>
                    <TableBody>
                      {detail.topics.map((topic) => (
                        <TableRow key={topic.name}>
                          <TableCell sx={{ fontFamily: 'monospace' }}>{topic.name}</TableCell>
                          <TableCell>{topic.type}</TableCell>
                          <TableCell align="right">{topic.message_count}</TableCell>
                        </TableRow>
                      ))}
                    </TableBody>
                  </Table>
                </Box>
              </Collapse>
            </Box>
          </CardContent>
        </Card>
      </Grid>

      <Grid item xs={12} lg={4}>
        <BagAnnotationPanel
          draft={draft}
          onChange={setDraft}
          stageLabels={stageLabels}
          stageLabelsSource={stageLabelsSource}
          vocabulary={vocabulary}
          cursorS={cursorS}
          durationS={timelineEnd}
          markers={markers}
          dirty={dirty}
          seeded={seeded && !dirty}
          saving={saving}
          savedAt={detail.annotation?.updated_at}
          onSave={handleSave}
          onRevert={() => setDraft(baseline)}
          onEditExperiment={onEditExperiment}
        />
      </Grid>
    </Grid>
  );
}
