import React, { useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  Chip,
  LinearProgress,
  Stack,
  Typography,
} from '@mui/material';
import {
  finishGraspRecording, liftFromGrasp, openGripper, releaseGraspRecording,
} from '../../api/registrierung';
import AlignmentControl from '../registrierung/AlignmentControl';

// The "Demo-Aufnahme (Real)" page's view of a grasp recording run (calib_api /grasps/record), shown
// while the selected task has predefined grasp poses. Started by the page's "Aufnahme starten"; this card
// shows where the run is, and has the buttons the run needs from the operator: open the jaws to
// take the object (the SpaceMouse's open button does the same), and end it after this object.
// The page's Stopp halts it like any other move. From the data_acquisition GUI (cali_demo).

const DEG = Math.PI / 180;

const PHASES = {
  vorbereiten: 'Greifer auf, über das Objekt (keine Aufnahme)',
  aufnahme: 'Aufnahme läuft',
  warten: 'Wartet: Greifer öffnen und Objekt abnehmen',
  weiter: 'Greifer offen - gleich zum nächsten Objekt',
  fertig: 'Fertig',
};

const RESULTS = {
  gegriffen: { label: 'gegriffen', color: 'success' },
  fehlgriff: { label: 'Fehlgriff', color: 'error' },
  unbekannt: { label: 'unbekannt', color: 'warning' },
  abgebrochen: { label: 'abgebrochen', color: 'default' },
};

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;

export default function GraspRecordPanel({ graspRun, calibState, onCalibState, onNotify }) {
  const [busy, setBusy] = useState('');
  const run = calibState?.grasp || {};
  const record = run.record;
  const running = run.state === 'running';
  const recordRunning = running && !!record;
  const waiting = recordRunning && record.phase === 'warten';
  const halted = !!calibState?.halted;
  const tcp = graspRun.tcp;

  const act = async (key, action) => {
    setBusy(key);
    try {
      const result = await action();
      if (result && result.ready) onCalibState(result);
    } catch (e) {
      onNotify(errorText(e, 'Aktion fehlgeschlagen'));
    } finally {
      setBusy('');
    }
  };

  // While the run waits it opens the jaws itself; otherwise the calibration tab's plain open,
  // which refuses while anything else is driving.
  const handleOpen = () => act('open', waiting ? releaseGraspRecording : openGripper);

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.25 }}>
        <Typography variant="subtitle2" color="text.secondary">Greifposen-Aufnahme</Typography>
        <Typography variant="caption" color="text.secondary" sx={{ wordBreak: 'break-all' }}>
          {graspRun.file}
        </Typography>
        <Typography variant="caption" color="text.secondary">
          {tcp
            ? `TCP z ${(tcp[2] * 1000).toFixed(2)} mm, Fingerdrehung ${(tcp[5] / DEG).toFixed(1)}°`
            : 'TCP und Fingerdrehung aus der Datei'}
          {` · Sicherheitshöhe ${Number((graspRun.clearance_m * 100).toFixed(1))} cm`}
        </Typography>

        <AlignmentControl
          onNotify={onNotify}
          disabled={recordRunning}
          hint={'Muss unter dem tiefsten Greifpunkt liegen, sonst dreht der Teleop-Regler den '
            + 'Greifer beim Greifen senkrecht und die Aufnahme startet nicht; −50 mm schaltet es '
            + 'praktisch aus. Gilt sofort, auch für SpaceMouse und Policy und in der Kalibrierung, '
            + 'bis moveit_servo_il_controller neu startet. Während des Laufs gesperrt.'}
        />

        {record && (
          <Box>
            <Typography variant="body2" sx={{ fontWeight: 600 }}>
              {record.number > 0 ? `Objekt ${record.number}/${record.total}` : `${record.total} Objekte`}
              {record.name ? ` - ${record.name}` : ''}
            </Typography>
            <Typography variant="body2" color={record.phase === 'aufnahme' ? 'error.main' : 'text.secondary'}>
              {recordRunning ? (PHASES[record.phase] || record.phase) : PHASES.fertig}
              {recordRunning && record.finishing ? ' · endet nach diesem Objekt' : ''}
            </Typography>
          </Box>
        )}
        {recordRunning && <LinearProgress color={record.phase === 'aufnahme' ? 'error' : 'primary'} />}

        {waiting && (
          <Alert severity="info" sx={{ py: 0 }}>
            Greifer öffnen (Taste unten oder SpaceMouse) und das Objekt abnehmen.
            {' '}{record.wait_s ?? 3} s nach dem Öffnen fährt der Arm weiter.
          </Alert>
        )}

        <Stack direction="row" spacing={1}>
          <Button
            variant={waiting ? 'contained' : 'outlined'}
            disabled={!!busy || (running && !waiting) || halted}
            onClick={handleOpen}
            sx={{ flex: 1 }}
          >
            Greifer öffnen
          </Button>
          {recordRunning && (
            <Button
              variant="outlined"
              color="warning"
              disabled={!!busy || record.finishing}
              onClick={() => act('finish', finishGraspRecording)}
              sx={{ flex: 1 }}
            >
              Lauf beenden
            </Button>
          )}
          {!running && run.at && (
            <Button
              variant="outlined"
              disabled={!!busy || halted}
              onClick={() => act('lift', () => liftFromGrasp(graspRun.file, graspRun.clearance_m, tcp))}
              sx={{ flex: 1 }}
            >
              Hochfahren
            </Button>
          )}
        </Stack>
        {recordRunning && (
          <Typography variant="caption" color="text.secondary">
            „Lauf beenden“: das aktuelle Objekt wird noch fertig aufgenommen und abgenommen, danach
            kein weiteres. Anhalten: „Stopp“ oben rechts, Not-Halt am Pendant.
          </Typography>
        )}

        {record && run.state !== 'failed' && (run.step || run.message) && (
          <Typography variant="body2">{run.step || run.message}</Typography>
        )}
        {run.state === 'failed' && record && (
          <Alert severity="error" sx={{ py: 0 }}>{run.message}</Alert>
        )}
        {!running && run.at && (
          <Alert severity="warning" sx={{ py: 0 }}>
            Greifer steht noch unten bei {run.at.name} - erst „Hochfahren“.
          </Alert>
        )}

        {record?.results?.length > 0 && (
          <Stack spacing={0.5}>
            {record.results.map((r) => {
              const shown = RESULTS[r.result] || { label: r.result, color: 'default' };
              return (
                <Stack key={`${r.object}-${r.bag}`} direction="row" spacing={1} alignItems="center">
                  <Chip size="small" label={shown.label} color={shown.color} variant="outlined" />
                  <Box sx={{ minWidth: 0 }}>
                    <Typography variant="body2" noWrap>{r.name}</Typography>
                    <Typography variant="caption" color="text.secondary" noWrap component="div">
                      {r.bag}
                    </Typography>
                  </Box>
                </Stack>
              );
            })}
          </Stack>
        )}
      </CardContent>
    </Card>
  );
}
