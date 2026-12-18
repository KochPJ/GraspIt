import React, { useState } from 'react';
import {
  Button, Stack, Typography,
} from '@mui/material';
import { cancelRobot, continueRobot, stopRobot } from '../../api/registrierung';

// The bar above the Registrierung and "Demo-Aufnahme (Real)" pages: what the data_acquisition GUI's
// app bar did - which way the robot is, and the software stop with "Weiter"/"Abbrechen" once it
// holds. Outside the page's scrolling. A SOFTWARE stop - the pendant e-stop is the safety function.
// Both pages drive the same backend (the registrierung service), so a stop on one holds both.

// The software stop with its messages, for the bar and for panels below it (CalibTab's
// onRobotStop). It says plainly when the stop was NOT confirmed, because "Stopp" with no answer
// reads as "stopped".
export async function stopWithNotice(onNotify, onRefresh) {
  try {
    const res = await stopRobot();
    onNotify(res.arm?.success
      ? 'Arm gestoppt - „Weiter“ gibt ihn wieder frei, „Abbrechen“ verwirft den unterbrochenen Ablauf'
      : `Stopp gesendet, vom Arm aber NICHT bestätigt (${res.arm?.message || 'keine Antwort'}) - bewegt er sich, Not-Halt am Pendant`);
  } catch (e) {
    onNotify(`STOPP FEHLGESCHLAGEN (${e?.response?.data?.detail || e?.message || 'Backend nicht erreichbar'}) - Not-Halt am Pendant`);
  }
  onRefresh();
}

export default function RobotStopBar({
  status, reachable, unreachableText, onNotify, onRefresh, children,
}) {
  const [resumeBusy, setResumeBusy] = useState(false);
  const robotEnabled = !!status?.features?.robot;
  const halted = !!status?.halted;
  const paused = status?.paused || null;

  // Deliberately gated on nothing - not busy flags, not `moving`: it is pressed precisely while
  // something else holds the robot.
  const handleStop = () => stopWithNotice(onNotify, onRefresh);

  const handleRelease = async (decision) => {
    setResumeBusy(true);
    try {
      const res = decision === 'continue' ? await continueRobot() : await cancelRobot();
      const step = decision === 'continue' ? res.resumed : res.cancelled;
      if (!step) onNotify('Stopp aufgehoben');
      else if (decision === 'continue') onNotify(`Weiter mit Schritt ${step.step}/${step.total}: ${step.label}`);
      else onNotify(`Abgebrochen bei Schritt ${step.step}/${step.total} - der Arm bleibt, wo er ist`);
    } catch (e) {
      onNotify(e?.response?.data?.detail || (decision === 'continue' ? 'Weiter fehlgeschlagen' : 'Abbrechen fehlgeschlagen'));
    } finally {
      setResumeBusy(false);
      onRefresh();
    }
  };

  return (
    <Stack
      direction="row"
      alignItems="center"
      spacing={1}
      sx={{
        px: 2,
        py: 0.75,
        bgcolor: 'background.paper',
        borderBottom: halted ? '3px solid' : '1px solid',
        borderColor: halted ? 'error.main' : 'divider',
      }}
    >
      <Typography variant="body2" color="text.secondary" sx={{ flex: 1 }}>
        {!reachable
          ? unreachableText
          : status
            ? `Roboter: ${status.moving ? 'fährt' : 'steht'}`
            : 'Verbinde …'}
        {children}
      </Typography>
      {robotEnabled && halted && (
        <>
          <Typography variant="body1" color="error" sx={{ fontWeight: 600, mr: 1 }}>
            {paused ? `Gestoppt - Schritt ${paused.step}/${paused.total}: ${paused.label}` : 'Gestoppt'}
          </Typography>
          <Button variant="contained" color="success" disabled={resumeBusy} onClick={() => handleRelease('continue')}>
            Weiter
          </Button>
          <Button variant="outlined" color="inherit" disabled={resumeBusy} onClick={() => handleRelease('cancel')}>
            Abbrechen
          </Button>
        </>
      )}
      <Button
        variant="contained"
        color="error"
        disabled={!robotEnabled}
        onClick={handleStop}
        sx={{ fontWeight: 700, minWidth: 120 }}
      >
        Stopp
      </Button>
    </Stack>
  );
}

