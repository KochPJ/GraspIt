import React, { useState } from 'react';
import {
  Button,
  ButtonGroup,
  Card,
  CardContent,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
  Typography,
} from '@mui/material';
import FiberManualRecordIcon from '@mui/icons-material/FiberManualRecord';
import StopIcon from '@mui/icons-material/Stop';
import HomeIcon from '@mui/icons-material/Home';
import TimelineIcon from '@mui/icons-material/Timeline';
import WarningAmberIcon from '@mui/icons-material/WarningAmber';

export default function MainControls({
  recording, servicesReady, busy, currentTask, onStart, onStop,
  moving, onDriveToStart, waypointCount, onFollowTrajectory,
  // False on a machine running with DATA_ACQUIS_ROBOT=0: recording is all this backend
  // does, so the two movement buttons are left out rather than rendered disabled.
  robotEnabled = true,
  // The task has predefined grasp poses: Start runs the grasp recording (one bag per object).
  // While that runs it starts and stops the recordings itself, so both buttons stay locked.
  graspRun = false,
  graspRecordActive = false,
}) {
  const startDisabled = recording || !servicesReady.start || busy || !currentTask
    || graspRecordActive;
  const [confirmOpen, setConfirmOpen] = useState(false);
  const [confirmTrajectoryOpen, setConfirmTrajectoryOpen] = useState(false);

  const handleConfirmDrive = () => {
    setConfirmOpen(false);
    onDriveToStart();
  };

  const handleConfirmTrajectory = () => {
    setConfirmTrajectoryOpen(false);
    onFollowTrajectory();
  };

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Typography variant="subtitle2" color="text.secondary">Hauptsteuerung</Typography>
        <Typography variant="caption" color="text.secondary">
          {currentTask
            ? `Task: ${currentTask} (bags saved under this task)`
            : 'Select or create a task to enable recording'}
        </Typography>
        <ButtonGroup orientation="vertical" fullWidth variant="outlined">
          <Button
            startIcon={<FiberManualRecordIcon sx={{ color: 'error.main' }} />}
            onClick={onStart}
            disabled={startDisabled}
          >
            {graspRun ? 'Start Recording (Greifposen)' : 'Start Recording'}
          </Button>
          <Button
            startIcon={<StopIcon />}
            onClick={onStop}
            disabled={!recording || !servicesReady.stop || busy || graspRecordActive}
          >
            Stop Recording
          </Button>
          {robotEnabled && (
            <Button
              startIcon={<HomeIcon />}
              onClick={() => setConfirmOpen(true)}
              disabled={!servicesReady.move_to_start || moving}
            >
              {moving ? 'Driving to Start…' : 'Drive to Start Position'}
            </Button>
          )}
          {robotEnabled && (
            <Button
              startIcon={<TimelineIcon />}
              onClick={() => setConfirmTrajectoryOpen(true)}
              disabled={!servicesReady.follow_trajectory || moving || !waypointCount}
            >
              {moving ? 'Following Trajectory…' : `Follow Trajectory (${waypointCount})`}
            </Button>
          )}
        </ButtonGroup>
      </CardContent>

      <Dialog open={robotEnabled && confirmOpen} onClose={() => setConfirmOpen(false)}>
        <DialogTitle sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <WarningAmberIcon color="warning" />
          Confirm robot movement
        </DialogTitle>
        <DialogContent>
          <DialogContentText>
            The robot will drive to its hardcoded start position. Make sure the
            workspace around the robot is clear and no one is within reach of its
            path before continuing.
          </DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button onClick={() => setConfirmOpen(false)}>Cancel</Button>
          <Button variant="contained" color="warning" onClick={handleConfirmDrive}>
            Drive Now
          </Button>
        </DialogActions>
      </Dialog>

      <Dialog open={robotEnabled && confirmTrajectoryOpen} onClose={() => setConfirmTrajectoryOpen(false)}>
        <DialogTitle sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <WarningAmberIcon color="warning" />
          Confirm robot movement
        </DialogTitle>
        <DialogContent>
          <DialogContentText>
            The robot will drive through this task's {waypointCount} waypoint(s) in
            order. Make sure the workspace around the robot is clear and no one is
            within reach of its path before continuing.
          </DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button onClick={() => setConfirmTrajectoryOpen(false)}>Cancel</Button>
          <Button variant="contained" color="warning" onClick={handleConfirmTrajectory}>
            Follow Now
          </Button>
        </DialogActions>
      </Dialog>
    </Card>
  );
}
