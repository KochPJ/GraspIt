import React, { useCallback, useEffect, useState } from 'react';
import {
  Alert, Box, Snackbar,
} from '@mui/material';
import { getStatus } from '../api/registrierung';
import CalibTab from '../components/registrierung/CalibTab';
import RobotStopBar, { stopWithNotice } from '../components/registrierung/RobotStopBar';

// The Registrierung page: what was the "Kalibrierung" tab of the data_acquisition GUI in
// ~/cali_demo - live camera, Freedrive, record a joint trajectory, drive through a range of it with
// a full-resolution photo per pose, drive onto grasp poses, and hand a capture to the
// RegistrationPipeline (SAM-6D, then Isaac Sim). The panels are that tab's (components/registrierung,
// copied), the backend is the registrierung service with the robot stack around it
// (docker-compose.yml). This page adds what the GUI's app bar did for the tab: the status poll and
// the software stop (RobotStopBar, shared with "Demo-Aufnahme (Real)").

const STATUS_POLL_MS = 1000;

export default function RegistrierungPage() {
  const [status, setStatus] = useState(null);
  const [reachable, setReachable] = useState(true);
  const [snack, setSnack] = useState('');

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

  const handleRobotStop = () => stopWithNotice(setSnack, refreshStatus);

  return (
    <>
      <RobotStopBar
        status={status}
        reachable={reachable}
        unreachableText="Registrierungs-Dienst nicht erreichbar"
        onNotify={setSnack}
        onRefresh={refreshStatus}
      />

      <Box sx={{ flex: 1, p: 2, overflow: 'auto', minHeight: 0 }}>
        {!reachable && !status && (
          <Alert severity="warning">
            Der Registrierungs-Dienst antwortet nicht. Er läuft mit dem Roboter-Stack (Profil
            „registrierung“ in docker-compose.yml): <code>docker compose up -d</code>, dann{' '}
            <code>docker compose logs -f registrierung</code> - beim ersten Start baut er erst
            seine ROS-Pakete.
          </Alert>
        )}
        {status && !status.features?.calib && (
          <Alert severity="error">
            Der Dienst läuft ohne seine Registrierungs-Routen (DATA_ACQUIS_CALIB ist aus).
          </Alert>
        )}
        {status?.features?.calib && (
          <CalibTab status={status} onNotify={setSnack} onRobotStop={handleRobotStop} />
        )}
      </Box>

      <Snackbar open={!!snack} autoHideDuration={4000} onClose={() => setSnack('')} message={snack} />
    </>
  );
}
