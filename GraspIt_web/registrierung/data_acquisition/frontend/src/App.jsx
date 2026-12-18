import React, { useCallback, useEffect, useState } from 'react';
import { AppBar, Box, Button, Grid, Snackbar, Tab, Tabs, Toolbar, Typography } from '@mui/material';
import fraunhoferLogo from './assets/fraunhofer-logo.png';
import {
  cancelRobot,
  continueRobot,
  deleteContainer,
  followTrajectory,
  getCameras,
  getContainers,
  getDetectionRegion,
  getInstrumentNames,
  clearSceneObjects,
  getSceneObjects,
  getStage,
  getStatus,
  getTasks,
  getTopics,
  getWaypoints,
  loadTask,
  moveToStartPosition,
  reprojectContainers,
  saveContainer,
  saveDetectionRegion,
  setInstrumentNames,
  saveTask,
  selectStage,
  startRecording,
  stopRecording,
  stopRobot,
} from './api/dataAcquis';
import { getCalibState, startGraspRecording } from './api/calib';
import AnnotationTab from './components/annotation/AnnotationTab';
import ConfirmDialog from './components/annotation/ConfirmDialog';
import CalibTab from './components/calib/CalibTab';
import CameraStreamCard from './components/CameraStreamCard';
import DemoTab from './components/demo/DemoTab';
import ContainerDialog from './components/ContainerDialog';
import GraspRecordPanel from './components/GraspRecordPanel';
import SystemStatusCard from './components/SystemStatusCard';
import MainControls from './components/MainControls';
import StagePanel from './components/StagePanel';
import SafetyConfirmDialog from './components/SafetyConfirmDialog';
import TaskEditorDialog from './components/TaskEditorDialog';
import TaskSelector from './components/TaskSelector';
import TopicsPanel from './components/TopicsPanel';

const STATUS_POLL_MS = 1000;
// The calibration backend's state, polled only while the selected task has predefined grasp
// poses: it is where a grasp recording run reports its progress.
const CALIB_POLL_MS = 1000;
const TOPICS_POLL_MS = 4000;
const STAGE_POLL_MS = 4000;

export default function App() {
  const [status, setStatus] = useState(null);
  const [cameras, setCameras] = useState([]);
  const [selectedCamera, setSelectedCamera] = useState('');
  const [tasks, setTasks] = useState({});
  const [availableTopics, setAvailableTopics] = useState([]);
  const [selectedTopics, setSelectedTopicsState] = useState([]);
  const [currentStage, setCurrentStage] = useState(null);
  const [stageLog, setStageLog] = useState([]);
  const [knownStageLabels, setKnownStageLabels] = useState([]);
  const [busy, setBusy] = useState(false);
  const [driveBusy, setDriveBusy] = useState(false);
  const [followBusy, setFollowBusy] = useState(false);
  const [currentWaypoints, setCurrentWaypoints] = useState([]);
  const [snack, setSnack] = useState('');
  const [startConfirmOpen, setStartConfirmOpen] = useState(false);
  const [graspConfirmOpen, setGraspConfirmOpen] = useState(false);
  const [calibState, setCalibState] = useState(null);
  const [taskDialogOpen, setTaskDialogOpen] = useState(false);
  const [taskDialogMode, setTaskDialogMode] = useState('create');
  const [taskDialogInitial, setTaskDialogInitial] = useState({ name: '', topics: [], stageLabels: [], waypoints: [], graspRun: null });
  // Starts collapsed on every load: the topic list is configured through the task and only needs
  // looking at occasionally, so by default its width goes to the camera stream and controls.
  const [topicsCollapsed, setTopicsCollapsed] = useState(true);
  // Containers are edited rarely and only from here, so they are fetched on mount and after
  // every edit rather than polled — unlike status, nothing else changes them behind our back.
  const [containers, setContainers] = useState([]);
  const [selectedContainerId, setSelectedContainerId] = useState('');
  const [containerBusy, setContainerBusy] = useState(false);
  const [editingContainer, setEditingContainer] = useState(null);
  // The stored detection. Fetched only when /api/status reports a new objects_revision, so the
  // once-a-second status poll stays cheap and this one runs about as often as a detection does —
  // which is how a detection triggered outside the GUI (a voice command) reaches the screen.
  const [sceneObjects, setSceneObjects] = useState([]);
  const [sceneRevision, setSceneRevision] = useState(0);
  // Catalogue code -> spoken name. Fetched once; it only changes when this GUI changes it.
  const [instrumentNames, setInstrumentNamesState] = useState({});
  // Catalogue code -> Ablageort id: where each kind of instrument belongs. Empty means every
  // instrument may be placed anywhere, which is the default.
  const [placements, setPlacements] = useState({});
  // The search region the ROBOT has. Authoritative: it is what a voice detection runs over, and
  // it survives this browser.
  const [serverRegion, setServerRegion] = useState(null);

  const recording = !!status?.recording;
  // The software stop, as the backend reports it. `paused` is the step a voice chain is waiting at.
  const halted = !!status?.halted;
  const paused = status?.paused || null;
  const [resumeBusy, setResumeBusy] = useState(false);

  // The annotation tab exists only when the backend serves it (DATA_ACQUIS_ANNOTATION in
  // docker-compose). Once opened it stays mounted, hidden, so an unsaved annotation survives a trip
  // to the acquisition tab and back.
  const annotationEnabled = !!status?.features?.annotation;
  const [activeTab, setActiveTab] = useState('acquisition');
  const [annotationVisited, setAnnotationVisited] = useState(false);
  const showAnnotation = annotationEnabled && activeTab === 'annotation';
  // The demo tab (DATA_ACQUIS_DEMO) is the opposite: mounted only while shown, so its camera streams
  // and live poll stop when it is not on screen. It holds nothing worth keeping.
  const demoEnabled = !!status?.features?.demo;
  const showDemo = demoEnabled && activeTab === 'demo';
  // The calibration-capture tab (DATA_ACQUIS_CALIB): mounted only while shown, like the demo tab.
  // Its trajectory and replay live in the backend, so nothing is lost by unmounting it.
  const calibEnabled = !!status?.features?.calib;
  const showCalib = calibEnabled && activeTab === 'calib';
  const showOtherTab = showAnnotation || showDemo || showCalib;
  // DATA_ACQUIS_ROBOT on the backend. Off means there is no arm, gripper, grasp detection or
  // pixel reprojection behind this GUI — it is a stream viewer and a topic selector — so those
  // controls are not rendered at all rather than shown permanently disabled: a greyed-out
  // "Drive to Start" reads as "the robot is down", which on such a machine it never was.
  // Defaults to true so a backend predating the flag keeps its full GUI.
  const robotEnabled = status?.features?.robot !== false;
  const showTabs = annotationEnabled || demoEnabled || calibEnabled;
  // Predefined grasp poses of the selected task (tasks.json grasp_run): "Start Recording" then
  // runs calib_api's grasp recording instead of a plain recording. Needs the calibration backend.
  const graspFeature = calibEnabled && robotEnabled;
  const currentGraspRun = graspFeature ? (tasks[status?.current_task]?.grasp_run || null) : null;
  const graspRecordActive = calibState?.grasp?.state === 'running' && !!calibState?.grasp?.record;
  const handleTabChange = (_event, value) => {
    setActiveTab(value);
    if (value === 'annotation') setAnnotationVisited(true);
  };

  const refreshStatus = useCallback(async () => {
    try {
      const data = await getStatus();
      setStatus(data);
      if (data.cameras?.length && !selectedCamera) {
        setSelectedCamera(data.cameras[0].name);
      }
    } catch {
      // status poll failures are shown implicitly via stale/empty status card
    }
  }, [selectedCamera]);

  const refreshTopics = useCallback(async () => {
    try {
      const data = await getTopics();
      setAvailableTopics(data.topics || []);
      // Topic selection is now only ever changed via task create/edit/load, never
      // edited ad hoc in the main view, so it's safe to always adopt the backend's
      // value here instead of guarding against clobbering a local edit.
      setSelectedTopicsState(data.selected || []);
    } catch {
      // topic discovery failures leave the last known list in place
    }
  }, []);

  useEffect(() => {
    refreshStatus();
    const id = setInterval(refreshStatus, STATUS_POLL_MS);
    return () => clearInterval(id);
  }, [refreshStatus]);

  useEffect(() => {
    refreshTopics();
    const id = setInterval(refreshTopics, TOPICS_POLL_MS);
    return () => clearInterval(id);
  }, [refreshTopics]);

  const pollCalib = !!currentGraspRun && !showOtherTab;
  useEffect(() => {
    if (!pollCalib) return undefined;
    let cancelled = false;
    const refresh = () => getCalibState()
      .then((data) => { if (!cancelled) setCalibState(data); })
      .catch(() => {
        // The last state stays on screen; the next poll corrects it.
      });
    refresh();
    const id = setInterval(refresh, CALIB_POLL_MS);
    return () => { cancelled = true; clearInterval(id); };
  }, [pollCalib]);

  const refreshInstrumentNames = useCallback(async () => {
    const table = await getInstrumentNames();
    setInstrumentNamesState(table.names || {});
    setPlacements(table.placements || {});
    return table;
  }, []);

  const refreshContainers = useCallback(async () => {
    try {
      setContainers(await getContainers());
    } catch {
      // a failed fetch leaves the last known containers on screen; they are still where they
      // were drawn, and the overlay going blank would read as "they were deleted"
    }
  }, []);

  const refreshStage = useCallback(async () => {
    try {
      const data = await getStage();
      setCurrentStage(data.current_stage ?? null);
      setStageLog(data.log || []);
      setKnownStageLabels(data.known_labels || []);
    } catch {
      // stage poll failures leave the last known state in place
    }
  }, []);

  useEffect(() => {
    refreshStage();
    const id = setInterval(refreshStage, STAGE_POLL_MS);
    return () => clearInterval(id);
  }, [refreshStage]);

  // Clearing lives here rather than in the card because App owns sceneObjects. It also has
  // to reset them locally, not just server-side: the stamp effect below bails out on a
  // falsy stamp, and a cleared scene reports stamp 0 - so a backend-only clear would leave
  // the old boxes on screen until the next detection.
  const handleClearScene = useCallback(async () => {
    await clearSceneObjects();
    setSceneObjects([]);
    setSceneRevision(0);
  }, []);

  const statusSceneRevision = status?.scene?.objects_revision ?? 0;
  useEffect(() => {
    if (!statusSceneRevision || statusSceneRevision === sceneRevision) return;
    let cancelled = false;
    getSceneObjects()
      .then((data) => {
        if (cancelled) return;
        setSceneObjects(data.objects || []);
        // Adopt the revision from the payload, not from status: the two polls race, and taking the
        // status value here would mark objects as current that were fetched a cycle earlier.
        setSceneRevision(data.revision || 0);
      })
      .catch(() => {
        // A failed fetch leaves the previous objects on screen. They are at least a picture of a
        // real moment; blanking the overlay would read as "the bench is empty".
      });
    return () => { cancelled = true; };
  }, [statusSceneRevision, sceneRevision]);

  useEffect(() => {
    getCameras().then((list) => {
      if (list.length && !selectedCamera) setSelectedCamera(list[0]);
    });
    getTasks().then(setTasks);
    getWaypoints().then(setCurrentWaypoints);
    refreshContainers();
    getDetectionRegion().then(setServerRegion).catch(() => {
      // No region yet, or the API is down. The camera card falls back to this browser's own
      // copy, and a voice detection will say plainly that no region has been set.
    });
    refreshInstrumentNames().catch(() => {
      // An empty table is the supported default, so a failed fetch degrades to "no names" —
      // every code then simply speaks as itself, which is the pre-existing behaviour.
    });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  const handleStartClick = () => (currentGraspRun ? setGraspConfirmOpen(true) : setStartConfirmOpen(true));

  const handleGraspStartConfirmed = async () => {
    setGraspConfirmOpen(false);
    setBusy(true);
    try {
      const state = await startGraspRecording();
      setCalibState(state);
      setSnack(state.message || 'Greifposen-Aufnahme gestartet');
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Greifposen-Aufnahme konnte nicht starten');
    } finally {
      setBusy(false);
    }
  };

  const handleStartConfirmed = async () => {
    setStartConfirmOpen(false);
    setBusy(true);
    try {
      const res = await startRecording();
      setSnack(res.message);
      await refreshStatus();
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to start recording');
    } finally {
      setBusy(false);
    }
  };

  const handleStop = async () => {
    setBusy(true);
    try {
      const res = await stopRecording();
      setSnack(res.message);
      await refreshStatus();
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to stop recording');
    } finally {
      setBusy(false);
    }
  };

  const handleDriveToStart = async () => {
    setDriveBusy(true);
    try {
      const res = await moveToStartPosition();
      setSnack(res.message || 'Robot moved to start position');
      await refreshStatus();
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to drive to start position');
    } finally {
      setDriveBusy(false);
    }
  };

  const handleFollowTrajectory = async () => {
    setFollowBusy(true);
    try {
      const res = await followTrajectory();
      setSnack(res.message || 'Robot followed the trajectory');
      await refreshStatus();
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to follow trajectory');
    } finally {
      setFollowBusy(false);
    }
  };

  // Deliberately gated on nothing - not busy flags, not `moving`. It is pressed precisely while
  // something else holds the robot. And it says plainly when the stop was NOT confirmed, because
  // "Stopp" with no answer reads as "stopped".
  const handleRobotStop = async () => {
    try {
      const res = await stopRobot();
      setSnack(res.arm?.success
        ? 'Robot stopped — Weiter continues, Abbrechen drops the task'
        : `Stop sent but NOT confirmed by the arm (${res.arm?.message || 'no answer'}) — use the pendant e-stop if it is moving`);
    } catch (e) {
      setSnack(`STOP FAILED (${e?.response?.data?.detail || e?.message || 'API unreachable'}) — use the pendant e-stop`);
    }
    refreshStatus();
  };

  const handleRobotRelease = async (decision) => {
    setResumeBusy(true);
    try {
      const res = decision === 'continue' ? await continueRobot() : await cancelRobot();
      const step = decision === 'continue' ? res.resumed : res.cancelled;
      if (!step) setSnack('Stop cleared');
      else if (decision === 'continue') setSnack(`Resuming step ${step.step}/${step.total}: ${step.label}`);
      else setSnack(`Task dropped at step ${step.step}/${step.total} — the arm stays where it is`);
    } catch (e) {
      setSnack(e?.response?.data?.detail || `Failed to ${decision === 'continue' ? 'continue' : 'cancel'}`);
    } finally {
      setResumeBusy(false);
      refreshStatus();
    }
  };

  const openCreateTaskDialog = () => {
    setTaskDialogMode('create');
    setTaskDialogInitial({ name: '', topics: [], stageLabels: [], waypoints: [], graspRun: null });
    setTaskDialogOpen(true);
  };

  const openEditTaskDialog = (name) => {
    const task = tasks[name] || {};
    setTaskDialogMode('edit');
    setTaskDialogInitial({
      name,
      topics: task.topics || [],
      stageLabels: task.stage_labels || task.phase_labels || [],
      waypoints: task.waypoints || [],
      graspRun: task.grasp_run || null,
    });
    setTaskDialogOpen(true);
  };

  const handleDialogSave = async (name, topics, stageLabels, waypoints, graspRun) => {
    try {
      const updated = await saveTask(name, topics, stageLabels, waypoints, graspRun);
      setTasks(updated);
      setSelectedTopicsState(topics);
      setKnownStageLabels(stageLabels);
      setCurrentWaypoints(waypoints || []);
      setTaskDialogOpen(false);
      await refreshStatus();
      setSnack(`Task '${name}' saved`);
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to save task');
    }
  };

  const handleSelectStage = async (stage) => {
    try {
      const result = await selectStage(stage);
      setCurrentStage(result.current_stage ?? null);
      setStageLog(result.log || []);
      setKnownStageLabels(result.known_labels || []);
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to select stage');
    }
  };

  const handleSaveContainer = async (payload) => {
    setContainerBusy(true);
    try {
      const saved = await saveContainer(payload);
      await refreshContainers();
      setSelectedContainerId(saved.id);
      setSnack(saved.warning
        ? `'${saved.name}' saved with a warning — ${saved.warning}`
        : `'${saved.name}' saved`);
      return saved;
    } finally {
      setContainerBusy(false);
    }
  };

  // While a corner is dragged the shape has to follow the cursor, and a save per frame would be
  // absurd — so the outline is swapped locally and only committed on release.
  const handlePreviewContainer = (id, polygon) => {
    setContainers((current) => current.map(
      (c) => (c.id === id ? { ...c, polygon_px: polygon } : c)));
  };

  const handleReshapeContainer = async (container, polygon) => {
    if (!container) return;
    try {
      // Reuses the save path, so the reprojection, the longest-edge angle and the id are all
      // handled exactly as they are for a freshly drawn shape.
      await handleSaveContainer({
        id: container.id,
        name: container.name,
        polygon,
        imageWidth: container.image_size?.width,
        imageHeight: container.image_size?.height,
        placeHeightM: container.place_height_m,
      });
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to reshape the container');
      refreshContainers();      // put the outline back where the backend still has it
    }
  };

  const handleSaveRegion = async (roi, imageWidth, imageHeight) => {
    try {
      setServerRegion(await saveDetectionRegion(roi, imageWidth, imageHeight));
    } catch (e) {
      // Worth saying out loud: the box is on screen, so silence would look like it was saved,
      // and the next voice command would fail for a reason nobody could see.
      setSnack(e?.response?.data?.detail
        || 'Could not save the search region to the robot — voice detection will not use it');
    }
  };

  const handleSaveInstrumentNames = async (next, nextPlacements) => {
    const saved = await setInstrumentNames(next, nextPlacements);
    setInstrumentNamesState(saved.names || {});
    setPlacements(saved.placements || {});
    // No scene refetch here: the backend bumped objects_revision, and the effect watching
    // status.scene.objects_revision re-reads /api/scene/objects on the next status poll — the same
    // path a detection run elsewhere already takes. The overlay relabels itself within a second.
    setSnack(Object.keys(saved.names || {}).length
      ? `${Object.keys(saved).length} instrument name(s) saved`
      : 'Instrument names cleared — codes are spoken as themselves again');

    return saved;
  };

  const handleDeleteContainer = async (container) => {
    setContainerBusy(true);
    try {
      await deleteContainer(container.id);
      await refreshContainers();
      // Deleting an Ablageort frees every instrument assigned to it back to "any". That happens
      // server-side, so re-read the table or the panel would keep offering a destination that
      // no longer exists.
      await refreshInstrumentNames().catch(() => {});
      setSelectedContainerId((current) => (current === container.id ? '' : current));
      setSnack(`'${container.name}' deleted`);
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to delete the container');
    } finally {
      setContainerBusy(false);
    }
  };

  const handleReprojectContainers = async () => {
    const updated = await reprojectContainers();
    setContainers(updated);
    const flagged = updated.filter((c) => c.warning).length;
    setSnack(flagged
      ? `${updated.length} Ablageort(e) reprojected, ${flagged} need checking`
      : `${updated.length} Ablageort(e) reprojected`);
  };

  const handleLoadTask = async (name) => {
    try {
      const result = await loadTask(name);
      setSelectedTopicsState(result.topics || []);
      setKnownStageLabels(result.stage_labels || []);
      setCurrentWaypoints(result.waypoints || []);
      setSnack(`Task '${name}' loaded — topics and stages applied`);
    } catch (e) {
      setSnack(e?.response?.data?.detail || 'Failed to load task');
    }
  };

  return (
    <Box sx={{ height: '100vh', display: 'flex', flexDirection: 'column', bgcolor: 'background.default' }}>
      {/* The stop lives in the app bar: visible whatever is scrolled or selected, which is where an
          emergency control belongs. A SOFTWARE stop — the pendant e-stop is the safety function. */}
      <AppBar
        position="static"
        color="default"
        elevation={0}
        sx={{ borderBottom: halted ? '3px solid' : '1px solid', borderColor: halted ? 'error.main' : 'divider' }}
      >
        <Toolbar variant="dense" sx={{ gap: 1, flexWrap: 'wrap', py: 0.5 }}>
          {/* Only branding outside the demo tab's own fullscreen element - not shown once that
              tab goes fullscreen, since fullscreen hides everything outside it, this bar included.
              DemoTab carries its own copy of this logo for exactly that moment. */}
          {/* 36 is the most the dense Toolbar takes without growing: 48px of bar, less the
              py:0.5 above and below. Taller than this and the whole bar gets taller, which
              costs height on every tab. */}
          <Box component="img" src={fraunhoferLogo} alt="Fraunhofer IPK" sx={{ height: 36 }} />
          <Typography variant="h6" sx={{ flex: 1, fontSize: '1rem' }}>AdaBot Data Acquisition</Typography>
          {robotEnabled && halted && (
            <>
              <Typography variant="body1" color="error" sx={{ fontWeight: 600, mr: 1 }}>
                {paused ? `Gestoppt — Schritt ${paused.step}/${paused.total}: ${paused.label}` : 'Gestoppt'}
              </Typography>
              <Button variant="contained" color="success" disabled={resumeBusy} onClick={() => handleRobotRelease('continue')}>
                Weiter
              </Button>
              <Button variant="outlined" color="inherit" disabled={resumeBusy} onClick={() => handleRobotRelease('cancel')}>
                Abbrechen
              </Button>
            </>
          )}
          {robotEnabled && (
            <Button variant="contained" color="error" onClick={handleRobotStop} sx={{ fontWeight: 700, minWidth: 120 }}>
              Stopp
            </Button>
          )}
        </Toolbar>
        {showTabs && (
          <Tabs
            value={showAnnotation ? 'annotation' : showDemo ? 'demo' : showCalib ? 'calib' : 'acquisition'}
            onChange={handleTabChange}
            sx={{ px: 2 }}
          >
            <Tab
              value="acquisition"
              label={(
                <Box component="span" sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                  Data acquisition
                  {/* The recording controls are out of sight on the other tab, so a running
                      recording is flagged here rather than forgotten. */}
                  {recording && (
                    <Box component="span" title="Recording" sx={{ width: 8, height: 8, borderRadius: '50%', bgcolor: 'error.main' }} />
                  )}
                </Box>
              )}
            />
            {annotationEnabled && <Tab value="annotation" label="Annotation" />}
            {demoEnabled && <Tab value="demo" label="Demo" />}
            {calibEnabled && <Tab value="calib" label="Kalibrierung" />}
          </Tabs>
        )}
      </AppBar>

      <Box sx={{ flex: 1, p: 2, overflow: 'auto' }}>
        {/* Hidden, not unmounted, while the annotation tab is in front: the camera card holds a couple
            of dozen pieces of session state (drawn regions, detections, modes) a remount would lose. */}
        <Grid container spacing={2} sx={{ height: '100%', display: showOtherTab ? 'none' : 'flex' }}>
          <Grid item xs={12} md={topicsCollapsed ? 7 : 5} sx={{ height: { md: '100%' } }}>
            <CameraStreamCard
              // Hidden tabs must not keep their streams open — see BLANK_IMAGE in the card.
              active={!showOtherTab}
              cameras={status?.cameras || cameras.map((name) => ({ name, stale: false }))}
              selected={selectedCamera}
              onSelect={setSelectedCamera}
              containers={containers}
              selectedContainerId={selectedContainerId}
              onSelectContainer={setSelectedContainerId}
              onSaveContainer={handleSaveContainer}
              onPreviewContainer={handlePreviewContainer}
              onReshapeContainer={handleReshapeContainer}
              robotEnabled={robotEnabled}
              reprojectionReady={status?.services_ready?.reprojection !== false}
              sceneObjects={sceneObjects}
              onClearScene={handleClearScene}
              sceneRevision={sceneRevision}
              heldObject={status?.scene?.held?.label || null}
              serverRegion={serverRegion}
              onSaveRegion={handleSaveRegion}
            />
          </Grid>

          <Grid item xs={12} md={topicsCollapsed ? 4 : 3}>
            <Box sx={{ display: 'flex', flexDirection: 'column', gap: 2 }}>
              {/* <SystemStatusCard status={status} /> */}
              <TaskSelector
                tasks={tasks}
                currentTask={status?.current_task}
                disabled={recording || graspRecordActive}
                onSelectTask={handleLoadTask}
                onCreateTask={openCreateTaskDialog}
                onEditTask={openEditTaskDialog}
              />
              <MainControls
                robotEnabled={robotEnabled}
                recording={recording}
                servicesReady={status?.services_ready || {}}
                busy={busy}
                currentTask={status?.current_task}
                graspRun={!!currentGraspRun}
                graspRecordActive={graspRecordActive}
                onStart={handleStartClick}
                onStop={handleStop}
                moving={driveBusy || followBusy || !!status?.moving || halted || graspRecordActive}
                onDriveToStart={handleDriveToStart}
                waypointCount={currentWaypoints.length}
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
                currentTask={status?.current_task}
                currentStage={currentStage}
                log={stageLog}
                knownLabels={knownStageLabels}
                recordingStartedAt={status?.recording_started_at}
                onSelectStage={handleSelectStage}
              />
            </Box>
          </Grid>

          <Grid item xs={12} md={topicsCollapsed ? 1 : 4} sx={{ height: { md: '100%' } }}>
            <TopicsPanel
              topics={availableTopics}
              // While recording, the backend's own snapshot of what it handed to
              // `ros2 bag record` is authoritative — the 4 s topic poll can briefly
              // disagree with the 1 s status poll right after a task load.
              selected={recording ? (status?.recorded_topics ?? selectedTopics) : selectedTopics}
              collapsed={topicsCollapsed}
              onToggleCollapse={() => setTopicsCollapsed((c) => !c)}
              recording={recording}
              topicRates={status?.topic_rates || {}}
            />
          </Grid>
        </Grid>

        {annotationEnabled && annotationVisited && (
          <Box sx={{ display: showAnnotation ? 'block' : 'none' }}>
            <AnnotationTab active={showAnnotation} onNotify={setSnack} />
          </Box>
        )}

        {showDemo && <DemoTab status={status} onNotify={setSnack} onRobotStop={handleRobotStop} />}

        {showCalib && <CalibTab status={status} onNotify={setSnack} onRobotStop={handleRobotStop} />}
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
        greifen, senkrecht hoch - und endet, sobald er oben ist. Danach wartet er, bis du den Greifer öffnest (Taste im Panel oder SpaceMouse)
        und das Objekt abnimmst; 3 s nach dem Öffnen fährt er zum nächsten Objekt. Arbeitsbereich
        frei? Stopp oben rechts.
      </ConfirmDialog>

      <TaskEditorDialog
        open={taskDialogOpen}
        mode={taskDialogMode}
        initialName={taskDialogInitial.name}
        initialTopics={taskDialogInitial.topics}
        initialStageLabels={taskDialogInitial.stageLabels}
        initialWaypoints={taskDialogInitial.waypoints}
        graspEnabled={graspFeature}
        initialGraspRun={taskDialogInitial.graspRun}
        availableTopics={availableTopics}
        onClose={() => setTaskDialogOpen(false)}
        onSave={handleDialogSave}
      />

      {/* Editing from the list changes only the name and the drop height — the shape is re-sent
          unchanged, because a shape is only editable on the picture it was drawn on. Select it
          on the stream and drag its corners, or draw four fresh ones over it. */}
      <ContainerDialog
        open={Boolean(editingContainer)}
        initial={editingContainer}
        onCancel={() => setEditingContainer(null)}
        onSubmit={async ({ name, placeHeightM }) => {
          await handleSaveContainer({
            id: editingContainer.id,
            name,
            polygon: editingContainer.polygon_px,
            imageWidth: editingContainer.image_size?.width,
            imageHeight: editingContainer.image_size?.height,
            placeHeightM,
          });
          setEditingContainer(null);
        }}
      />

      <Snackbar
        open={!!snack}
        autoHideDuration={3000}
        onClose={() => setSnack('')}
        message={snack}
      />
    </Box>
  );
}
