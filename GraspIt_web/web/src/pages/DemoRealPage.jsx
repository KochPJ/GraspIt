import React, {
  useCallback, useEffect, useRef, useState,
} from 'react';
import {
  Alert, Box, Card, CardContent, Chip, Grid, Snackbar, Stack, Tooltip, Typography,
} from '@mui/material';
import {
  buildCameraFrameUrl, deleteTask, followTrajectory, getCalibState, getStage, getStatus, getTasks, getTopics, getWaypoints, loadTask,
  moveToStartPosition, saveTask, selectStage, startGraspRecording, startRecording, stopRecording,
} from '../api/registrierung';
import { getOptions as getDemoOptions, getRealTasks } from '../api/demo';
import EpisodeDialog from '../components/demo/EpisodeDialog';
import GraspRecordPanel from '../components/demoReal/GraspRecordPanel';
import MainControls from '../components/demoReal/MainControls';
import SafetyConfirmDialog from '../components/demoReal/SafetyConfirmDialog';
import StagePanel from '../components/demoReal/StagePanel';
import TaskEditorDialog from '../components/demoReal/TaskEditorDialog';
import TaskSelector from '../components/demoReal/TaskSelector';
import TopicsPanel from '../components/demoReal/TopicsPanel';
import { CalibStream } from '../components/registrierung/CalibTab';
import ConfirmDialog from '../components/registrierung/ConfirmDialog';
import RobotStopBar from '../components/registrierung/RobotStopBar';
import { realEpisodes, taskFolder } from '../lib/episodeSources';
import { loadStored, store } from '../lib/storage';

// "Demo-Aufnahme (Real)": demonstrations on the real robot, as the "Data acquisition" tab of the
// data_acquisition GUI in ~/cali_demo recorded them - a task (its topics, stages, waypoints and
// optionally predefined grasp poses), "Aufnahme starten"/"beenden", the stages clicked while it
// runs. With grasp poses - GraspSim's pendant export of a registered scene - the start drives every
// object's rank-1 grasp, one bag per object (calib_api /grasps/record, GraspRecordPanel).
//
// The backend is the Registrierung page's, the registrierung service; the bags come from the
// recorder service (REAL_DEMOS_DIR/<task>/bag_<stamp>/, docker-compose.yml). The panels are the GUI's
// (components/demoReal, copied, in German); the camera view is the Registrierung page's stream
// without that GUI's detection tools, with every other camera small above it - a click on one makes
// it the big one.
//
// The recorded bags are looked at in the simulation's episode view (EpisodeDialog), which reads them
// through the demo_recorder service (its real_episode.py) - not through the registrierung service.

const STATUS_POLL_MS = 1000;
// Where a grasp recording run reports its progress; polled only while the task has grasp poses.
const CALIB_POLL_MS = 1000;
const TOPICS_POLL_MS = 4000;
const STAGE_POLL_MS = 2000;
const CAMERA_KEY = 'graspit.demoReal.camera';
// A small view fetches its camera's next frame this long after the last one arrived (about three a
// second), or this long after a failed fetch (no frame yet, camera unplugged).
const THUMB_DELAY_MS = 300;
const THUMB_RETRY_MS = 2000;
const EMPTY_TASK = {
  name: '', topics: [], stageLabels: [], waypoints: [], graspRun: null,
};

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;

const fmtElapsed = (seconds) => {
  const s = Math.max(0, Math.floor(seconds || 0));
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
};

/**
 * One camera small: its latest frame, fetched again and again (buildCameraFrameUrl) rather than
 * streamed - a browser keeps only six connections to one host, and the big view and the polls need
 * theirs. A click makes it the big one.
 */
function CameraThumb({ name, stale, onSelect }) {
  const [n, setN] = useState(0);
  const [live, setLive] = useState(false);
  const timer = useRef(null);

  useEffect(() => () => clearTimeout(timer.current), []);

  const fetchNext = (delay) => {
    clearTimeout(timer.current);
    timer.current = setTimeout(() => setN((v) => v + 1), delay);
  };

  return (
    <Tooltip title={`${name} groß zeigen`}>
      <Box
        role="button"
        onClick={() => onSelect(name)}
        sx={{
          position: 'relative',
          flex: '1 1 0',
          minWidth: 120,
          maxWidth: 240,
          aspectRatio: '16 / 9',
          bgcolor: 'grey.900',
          borderRadius: 1,
          overflow: 'hidden',
          cursor: 'pointer',
          outline: '2px solid transparent',
          '&:hover': { outlineColor: (theme) => theme.palette.primary.main },
        }}
      >
        <Box
          component="img"
          src={buildCameraFrameUrl(name, n)}
          alt=""
          onLoad={() => { setLive(true); fetchNext(THUMB_DELAY_MS); }}
          onError={() => { setLive(false); fetchNext(THUMB_RETRY_MS); }}
          sx={{
            width: '100%', height: '100%', objectFit: 'contain', display: 'block', opacity: stale ? 0.4 : 1,
          }}
        />
        {(!live || stale) && (
          <Typography
            variant="caption"
            sx={{
              position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center', color: 'grey.300',
            }}
          >
            {live ? 'keine Bilder' : 'Verbinde …'}
          </Typography>
        )}
        <Typography
          variant="caption"
          noWrap
          sx={{
            position: 'absolute', left: 0, right: 0, bottom: 0, px: 0.75, bgcolor: 'rgba(0,0,0,0.55)', color: 'common.white',
          }}
        >
          {name}
        </Typography>
      </Box>
    </Tooltip>
  );
}

// The big view (a stream) with every other camera small above it.
function CameraCard({ cameras, camera, onCamera }) {
  const stale = !!cameras.find((c) => c.name === camera)?.stale;
  const others = cameras.filter((c) => c.name !== camera);
  return (
    <Card sx={{ height: { md: '100%' }, display: 'flex', flexDirection: 'column' }}>
      <CardContent sx={{ flex: 1, display: 'flex', flexDirection: 'column', gap: 1.5, minHeight: 0 }}>
        {others.length > 0 && (
          <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 1 }}>
            {others.map((c) => (
              <CameraThumb key={c.name} name={c.name} stale={c.stale} onSelect={onCamera} />
            ))}
          </Box>
        )}
        <Box sx={{
          position: 'relative', flex: 1, display: 'flex', flexDirection: 'column', minHeight: 0,
        }}
        >
          <CalibStream name={camera} stale={stale} overlay={null} />
          {camera && (
            <Chip
              size="small"
              label={camera}
              sx={{
                position: 'absolute', top: 8, left: 8, bgcolor: 'rgba(0,0,0,0.6)', color: 'common.white',
              }}
            />
          )}
        </Box>
      </CardContent>
    </Card>
  );
}

export default function DemoRealPage() {
  const [status, setStatus] = useState(null);
  const [reachable, setReachable] = useState(true);
  const [snack, setSnack] = useState('');
  const [camera, setCamera] = useState(() => loadStored(CAMERA_KEY).name || '');
  const [tasks, setTasks] = useState({});
  const [availableTopics, setAvailableTopics] = useState([]);
  const [selectedTopics, setSelectedTopics] = useState([]);
  const [currentStage, setCurrentStage] = useState(null);
  const [stageLog, setStageLog] = useState([]);
  const [knownStageLabels, setKnownStageLabels] = useState([]);
  const [waypoints, setWaypoints] = useState([]);
  const [calibState, setCalibState] = useState(null);
  const [busy, setBusy] = useState(false);
  const [driveBusy, setDriveBusy] = useState(false);
  const [followBusy, setFollowBusy] = useState(false);
  const [startConfirmOpen, setStartConfirmOpen] = useState(false);
  const [graspConfirmOpen, setGraspConfirmOpen] = useState(false);
  const [taskDialog, setTaskDialog] = useState({ open: false, mode: 'create', initial: EMPTY_TASK });
  // Collapsed on every load: the topics come with the task and only need a look now and then.
  const [topicsCollapsed, setTopicsCollapsed] = useState(true);
  // The folders with bags ([{ task, episodes }], null until the demo_recorder service answered), and
  // which one the episode view shows (null: closed).
  const [episodeTasks, setEpisodeTasks] = useState(null);
  const [episodeTask, setEpisodeTask] = useState(null);
  const [sphereConfigs, setSphereConfigs] = useState(null);

  const recording = !!status?.recording;
  const halted = !!status?.halted;
  const robotEnabled = !!status?.features?.robot;
  // Grasp poses need calib_api (DATA_ACQUIS_CALIB) and the arm.
  const graspFeature = !!status?.features?.calib && robotEnabled;
  const currentTask = status?.current_task || null;
  const currentGraspRun = graspFeature ? (tasks[currentTask]?.grasp_run || null) : null;
  const graspRecordActive = calibState?.grasp?.state === 'running' && !!calibState?.grasp?.record;
  const cameras = status?.cameras || [];

  const refreshStatus = useCallback(async () => {
    try {
      setStatus(await getStatus());
      setReachable(true);
    } catch {
      setReachable(false);
    }
  }, []);

  useEffect(() => {
    refreshStatus();
    const id = setInterval(refreshStatus, STATUS_POLL_MS);
    return () => clearInterval(id);
  }, [refreshStatus]);

  // The first camera until one is picked; the pick is kept in this browser.
  useEffect(() => {
    if (cameras.length && !cameras.some((c) => c.name === camera)) setCamera(cameras[0].name);
  }, [cameras, camera]);

  const handleCamera = (name) => {
    setCamera(name);
    store(CAMERA_KEY, { name });
  };

  const refreshTopics = useCallback(async () => {
    try {
      const data = await getTopics();
      setAvailableTopics(data.topics || []);
      // Only ever changed through a task (create, edit, load), so the backend's is the one.
      setSelectedTopics(data.selected || []);
    } catch {
      // the last list stays
    }
  }, []);

  useEffect(() => {
    refreshTopics();
    const id = setInterval(refreshTopics, TOPICS_POLL_MS);
    return () => clearInterval(id);
  }, [refreshTopics]);

  const refreshStage = useCallback(async () => {
    try {
      const data = await getStage();
      setCurrentStage(data.current_stage ?? null);
      setStageLog(data.log || []);
      setKnownStageLabels(data.known_labels || []);
    } catch {
      // the last state stays
    }
  }, []);

  useEffect(() => {
    refreshStage();
    const id = setInterval(refreshStage, STAGE_POLL_MS);
    return () => clearInterval(id);
  }, [refreshStage]);

  useEffect(() => {
    getTasks().then(setTasks).catch(() => {});
    getWaypoints().then(setWaypoints).catch(() => {});
  }, []);

  const pollCalib = !!currentGraspRun || graspRecordActive;
  useEffect(() => {
    if (!pollCalib) return undefined;
    let cancelled = false;
    const refresh = () => getCalibState()
      .then((data) => { if (!cancelled) setCalibState(data); })
      .catch(() => {
        // the last state stays; the next poll corrects it
      });
    refresh();
    const id = setInterval(refresh, CALIB_POLL_MS);
    return () => { cancelled = true; clearInterval(id); };
  }, [pollCalib]);

  // Again whenever a recording has ended - also each one of a grasp recording run - and when the view
  // deleted one.
  const refreshEpisodeTasks = useCallback(() => getRealTasks()
    .then((data) => setEpisodeTasks(data.tasks || []))
    .catch(() => setEpisodeTasks(null)), []);
  const recordedObjects = calibState?.grasp?.record?.results?.length || 0;
  useEffect(() => {
    if (!recording) refreshEpisodeTasks();
  }, [recording, recordedObjects, refreshEpisodeTasks]);

  const currentFolder = currentTask ? taskFolder(currentTask) : null;
  const currentEpisodes = episodeTasks?.find((t) => t.task === currentFolder)?.episodes || 0;
  let episodesHint = '';
  if (!episodeTasks) episodesHint = 'Der Dienst demo_recorder antwortet nicht oder kennt die echten Aufnahmen noch nicht (docker compose up -d demo_recorder).';
  else if (!episodeTasks.length) episodesHint = 'Noch keine Aufnahmen';

  // The current task's, else the first folder that has any - the view offers the others.
  const showEpisodes = () => setEpisodeTask(currentEpisodes ? currentFolder : episodeTasks[0].task);

  // The robot the view draws, as the Sim page has it; without an answer cuRobo's own UR5e.
  useEffect(() => {
    getDemoOptions().then((data) => setSphereConfigs(data.sphere_configs || {})).catch(() => setSphereConfigs({}));
  }, []);

  // The recorder learns a task's topics and name when the task is loaded; loaded again right before
  // a start, a recorder that restarted since still records the right topics into the task's folder.
  const applyTask = async (name) => {
    const result = await loadTask(name);
    setSelectedTopics(result.topics || []);
    setKnownStageLabels(result.stage_labels || []);
    setWaypoints(result.waypoints || []);
    return result;
  };

  const handleLoadTask = async (name) => {
    try {
      const result = await applyTask(name);
      setSnack(result.warning || `Aufgabe „${name}“ geladen - Topics und Phasen übernommen`);
      await refreshStatus();
    } catch (e) {
      setSnack(errorText(e, 'Aufgabe konnte nicht geladen werden'));
    }
  };

  const handleStartClick = () => (currentGraspRun ? setGraspConfirmOpen(true) : setStartConfirmOpen(true));

  const handleStartConfirmed = async () => {
    setStartConfirmOpen(false);
    setBusy(true);
    try {
      await applyTask(currentTask);
      const res = await startRecording();
      setSnack(res.message || 'Aufnahme gestartet');
      await refreshStatus();
    } catch (e) {
      setSnack(errorText(e, 'Aufnahme konnte nicht starten'));
    } finally {
      setBusy(false);
    }
  };

  const handleGraspStartConfirmed = async () => {
    setGraspConfirmOpen(false);
    setBusy(true);
    try {
      await applyTask(currentTask);
      const state = await startGraspRecording();
      setCalibState(state);
      setSnack(state.message || 'Greifposen-Aufnahme gestartet');
    } catch (e) {
      setSnack(errorText(e, 'Greifposen-Aufnahme konnte nicht starten'));
    } finally {
      setBusy(false);
    }
  };

  const handleStop = async () => {
    setBusy(true);
    try {
      const res = await stopRecording();
      setSnack(res.message || 'Aufnahme beendet');
      await refreshStatus();
    } catch (e) {
      setSnack(errorText(e, 'Aufnahme konnte nicht beendet werden'));
    } finally {
      setBusy(false);
    }
  };

  const drive = (setFlag, action, done, failed) => async () => {
    setFlag(true);
    try {
      const res = await action();
      setSnack(res.message || done);
      await refreshStatus();
    } catch (e) {
      setSnack(errorText(e, failed));
    } finally {
      setFlag(false);
    }
  };
  const handleDriveToStart = drive(setDriveBusy, moveToStartPosition,
    'Arm steht in der Startposition', 'Fahrt zur Startposition fehlgeschlagen');
  const handleFollowTrajectory = drive(setFollowBusy, followTrajectory,
    'Wegpunkte abgefahren', 'Abfahren der Wegpunkte fehlgeschlagen');

  const openCreateTask = () => setTaskDialog({ open: true, mode: 'create', initial: EMPTY_TASK });
  const openEditTask = (name) => {
    const task = tasks[name] || {};
    setTaskDialog({
      open: true,
      mode: 'edit',
      initial: {
        name,
        topics: task.topics || [],
        stageLabels: task.stage_labels || task.phase_labels || [],
        waypoints: task.waypoints || [],
        graspRun: task.grasp_run || null,
      },
    });
  };

  const handleTaskSave = async (name, topics, stageLabels, taskWaypoints, graspRun) => {
    try {
      setTasks(await saveTask(name, topics, stageLabels, taskWaypoints, graspRun));
      setSelectedTopics(topics);
      setKnownStageLabels(stageLabels);
      setWaypoints(taskWaypoints || []);
      setTaskDialog((d) => ({ ...d, open: false }));
      await refreshStatus();
      setSnack(`Aufgabe „${name}“ gespeichert`);
    } catch (e) {
      setSnack(errorText(e, 'Aufgabe konnte nicht gespeichert werden'));
    }
  };

  const handleTaskDelete = async (name) => {
    try {
      setTasks(await deleteTask(name));
      setTaskDialog((d) => ({ ...d, open: false }));
      setSnack(`Aufgabe „${name}“ gelöscht - ihre Aufnahmen bleiben`);
      // It was the current one: the backend now has none, without stages and waypoints.
      await Promise.all([
        refreshStatus(), refreshTopics(), refreshStage(), getWaypoints().then(setWaypoints).catch(() => {}),
      ]);
    } catch (e) {
      setSnack(errorText(e, 'Aufgabe konnte nicht gelöscht werden'));
    }
  };

  const handleSelectStage = async (stage) => {
    try {
      const result = await selectStage(stage);
      setCurrentStage(result.current_stage ?? null);
      setStageLog(result.log || []);
      setKnownStageLabels(result.known_labels || []);
    } catch (e) {
      setSnack(errorText(e, 'Phase konnte nicht gesetzt werden'));
    }
  };

  const recordingNote = recording && (
    <Box component="span" sx={{ color: 'error.main', fontWeight: 600 }}>
      {` · Aufnahme läuft ${fmtElapsed(status?.elapsed_seconds)}`}
    </Box>
  );

  return (
    <>
      <RobotStopBar
        status={status}
        reachable={reachable}
        unreachableText="Registrierungs-Dienst nicht erreichbar"
        onNotify={setSnack}
        onRefresh={refreshStatus}
      >
        {recordingNote}
      </RobotStopBar>

      <Box sx={{ flex: 1, p: 2, overflow: 'auto', minHeight: 0 }}>
        {!reachable && !status && (
          <Alert severity="warning" sx={{ mb: 2 }}>
            Der Registrierungs-Dienst antwortet nicht. Er läuft mit dem Roboter-Stack (Profil
            „registrierung“ in docker-compose.yml): <code>docker compose up -d</code>, dann{' '}
            <code>docker compose logs -f registrierung recorder</code> - beim ersten Start bauen sie
            erst ihre ROS-Pakete.
          </Alert>
        )}
        {status && !status.services_ready?.start && !recording && (
          <Alert severity="warning" sx={{ mb: 2 }}>
            Der Recorder antwortet nicht (Dienst „recorder“): <code>docker compose up -d recorder</code>,
            dann <code>docker compose logs -f recorder</code>.
          </Alert>
        )}
        {status && (
          <Grid container spacing={2} sx={{ height: { md: '100%' } }}>
            <Grid item xs={12} md={topicsCollapsed ? 7 : 5} sx={{ height: { md: '100%' } }}>
              <CameraCard cameras={cameras} camera={camera} onCamera={handleCamera} />
            </Grid>

            <Grid item xs={12} md={topicsCollapsed ? 4 : 3}>
              <Stack spacing={2}>
                <TaskSelector
                  tasks={tasks}
                  currentTask={currentTask}
                  disabled={recording || graspRecordActive}
                  onSelectTask={handleLoadTask}
                  onCreateTask={openCreateTask}
                  onEditTask={openEditTask}
                  episodes={{ count: currentEpisodes, hint: episodesHint }}
                  onShowEpisodes={showEpisodes}
                />
                <MainControls
                  robotEnabled={robotEnabled}
                  recording={recording}
                  servicesReady={status.services_ready || {}}
                  busy={busy}
                  currentTask={currentTask}
                  graspRun={!!currentGraspRun}
                  graspRecordActive={graspRecordActive}
                  onStart={handleStartClick}
                  onStop={handleStop}
                  moving={driveBusy || followBusy || !!status.moving || halted || graspRecordActive}
                  onDriveToStart={handleDriveToStart}
                  waypointCount={waypoints.length}
                  onFollowTrajectory={handleFollowTrajectory}
                />
                {currentGraspRun && (
                  <GraspRecordPanel
                    graspRun={currentGraspRun}
                    calibState={calibState}
                    onCalibState={setCalibState}
                    onNotify={setSnack}
                  />
                )}
                <StagePanel
                  recording={recording}
                  currentTask={currentTask}
                  currentStage={currentStage}
                  log={stageLog}
                  knownLabels={knownStageLabels}
                  recordingStartedAt={status.recording_started_at}
                  onSelectStage={handleSelectStage}
                />
                <Typography variant="caption" color="text.secondary">
                  Bags: REAL_DEMOS_DIR/&lt;Aufgabe&gt;/bag_&lt;Zeit&gt;/ (.env), bei Greifposen je Objekt
                  einer mit grasp.json; ein Fehlgriff endet auf _fehlgriff.
                </Typography>
              </Stack>
            </Grid>

            <Grid item xs={12} md={topicsCollapsed ? 1 : 4} sx={{ height: { md: '100%' } }}>
              <TopicsPanel
                topics={availableTopics}
                // While recording, what the backend handed the recorder is the truth.
                selected={recording ? (status.recorded_topics ?? selectedTopics) : selectedTopics}
                collapsed={topicsCollapsed}
                onToggleCollapse={() => setTopicsCollapsed((c) => !c)}
                recording={recording}
                topicRates={status.topic_rates || {}}
              />
            </Grid>
          </Grid>
        )}
      </Box>

      <SafetyConfirmDialog
        open={startConfirmOpen}
        onCancel={() => setStartConfirmOpen(false)}
        onConfirm={handleStartConfirmed}
      />

      <ConfirmDialog
        open={graspConfirmOpen}
        title="Greifposen-Aufnahme starten?"
        confirmLabel="Starten"
        confirmColor="warning"
        onCancel={() => setGraspConfirmOpen(false)}
        onConfirm={handleGraspStartConfirmed}
      >
        Der Arm fährt nacheinander jedes Objekt aus {currentGraspRun?.file} an (Rang 1), eine
        Aufnahme pro Objekt: sie startet, wenn er über dem Objekt steht - senkrecht runter,
        greifen, senkrecht hoch - und endet, sobald er oben ist. Danach wartet er, bis du den
        Greifer öffnest (Taste im Panel oder SpaceMouse) und das Objekt abnimmst; 3 s nach dem
        Öffnen fährt er zum nächsten Objekt. Arbeitsbereich frei? Anhalten: „Stopp“ oben rechts.
      </ConfirmDialog>

      <TaskEditorDialog
        open={taskDialog.open}
        mode={taskDialog.mode}
        initialName={taskDialog.initial.name}
        initialTopics={taskDialog.initial.topics}
        initialStageLabels={taskDialog.initial.stageLabels}
        initialWaypoints={taskDialog.initial.waypoints}
        graspEnabled={graspFeature}
        initialGraspRun={taskDialog.initial.graspRun}
        availableTopics={availableTopics}
        onClose={() => setTaskDialog((d) => ({ ...d, open: false }))}
        onSave={handleTaskSave}
        onDelete={handleTaskDelete}
      />

      <EpisodeDialog
        open={episodeTask !== null}
        onClose={() => setEpisodeTask(null)}
        source={episodeTask === null ? null : realEpisodes(episodeTask)}
        choices={{
          label: 'Aufgabe',
          value: episodeTask ?? '',
          options: (episodeTasks || []).map((t) => ({ value: t.task, label: `${t.task || 'ohne Aufgabe'} (${t.episodes})` })),
          onChange: setEpisodeTask,
        }}
        sphereConfigs={sphereConfigs}
        onChanged={refreshEpisodeTasks}
      />
      <Snackbar open={!!snack} autoHideDuration={4000} onClose={() => setSnack('')} message={snack} />
    </>
  );
}
