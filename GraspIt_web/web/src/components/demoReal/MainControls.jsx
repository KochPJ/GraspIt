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

// "Demo-Aufnahme (Real)": the data_acquisition GUI's main controls (cali_demo), in German. Start and
// stop a recording of the current task; drive to the task's start position or through its
// waypoints, each after a confirmation.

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
        <Typography variant="subtitle2" color="text.secondary">Aufnahme</Typography>
        <Typography variant="caption" color="text.secondary">
          {currentTask
            ? `Aufgabe: ${currentTask} - die Bags landen in ihrem Ordner`
            : 'Erst eine Aufgabe wählen oder anlegen'}
        </Typography>
        <ButtonGroup orientation="vertical" fullWidth variant="outlined">
          <Button
            startIcon={<FiberManualRecordIcon sx={{ color: 'error.main' }} />}
            onClick={onStart}
            disabled={startDisabled}
          >
            {graspRun ? 'Aufnahme starten (Greifposen)' : 'Aufnahme starten'}
          </Button>
          <Button
            startIcon={<StopIcon />}
            onClick={onStop}
            disabled={!recording || !servicesReady.stop || busy || graspRecordActive}
          >
            Aufnahme beenden
          </Button>
          {robotEnabled && (
            <Button
              startIcon={<HomeIcon />}
              onClick={() => setConfirmOpen(true)}
              disabled={!servicesReady.move_to_start || moving}
            >
              {moving ? 'Arm fährt …' : 'Zur Startposition fahren'}
            </Button>
          )}
          {robotEnabled && (
            <Button
              startIcon={<TimelineIcon />}
              onClick={() => setConfirmTrajectoryOpen(true)}
              disabled={!servicesReady.follow_trajectory || moving || !waypointCount}
            >
              {moving ? 'Arm fährt …' : `Wegpunkte abfahren (${waypointCount})`}
            </Button>
          )}
        </ButtonGroup>
      </CardContent>

      <Dialog open={robotEnabled && confirmOpen} onClose={() => setConfirmOpen(false)}>
        <DialogTitle sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <WarningAmberIcon color="warning" />
          Roboter fährt
        </DialogTitle>
        <DialogContent>
          <DialogContentText>
            Der Arm fährt zu seiner fest eingestellten Startposition. Vorher sicherstellen,
            dass der Arbeitsraum frei ist und niemand in seiner Reichweite steht.
          </DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button onClick={() => setConfirmOpen(false)}>Abbrechen</Button>
          <Button variant="contained" color="warning" onClick={handleConfirmDrive}>
            Losfahren
          </Button>
        </DialogActions>
      </Dialog>

      <Dialog open={robotEnabled && confirmTrajectoryOpen} onClose={() => setConfirmTrajectoryOpen(false)}>
        <DialogTitle sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <WarningAmberIcon color="warning" />
          Roboter fährt
        </DialogTitle>
        <DialogContent>
          <DialogContentText>
            Der Arm fährt die {waypointCount} Wegpunkt(e) dieser Aufgabe der Reihe nach ab.
            Vorher sicherstellen, dass der Arbeitsraum frei ist und niemand in seiner
            Reichweite steht.
          </DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button onClick={() => setConfirmTrajectoryOpen(false)}>Abbrechen</Button>
          <Button variant="contained" color="warning" onClick={handleConfirmTrajectory}>
            Losfahren
          </Button>
        </DialogActions>
      </Dialog>
    </Card>
  );
}
