import React from 'react';
import { Box, Card, CardContent, Chip, Stack, Typography } from '@mui/material';

function formatElapsed(seconds) {
  const s = Math.max(0, Math.floor(seconds || 0));
  const mm = String(Math.floor(s / 60)).padStart(2, '0');
  const ss = String(s % 60).padStart(2, '0');
  return `${mm}:${ss}`;
}

function InfoRow({ label, value }) {
  return (
    <Box sx={{ display: 'flex', justifyContent: 'space-between', gap: 2 }}>
      <Typography variant="body2" color="text.secondary">{label}</Typography>
      <Typography variant="body2" sx={{ fontWeight: 600 }}>{value}</Typography>
    </Box>
  );
}

function freshnessLabel(entry) {
  if (!entry) return 'no data';
  const age = Date.now() / 1000 - entry.timestamp;
  return age < 3 ? 'live' : `${age.toFixed(0)}s ago`;
}

export default function SystemStatusCard({ status }) {
  const recording = !!status?.recording;
  const servicesReady = status?.services_ready || {};
  const lastMessages = status?.last_messages || {};

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Typography variant="subtitle2" color="text.secondary">Systemstatus</Typography>

        <Stack direction="row" alignItems="center" spacing={1}>
          <Chip
            size="small"
            label={recording ? 'Recording' : 'Idle'}
            color={recording ? 'error' : 'default'}
            sx={recording ? undefined : { bgcolor: 'grey.200' }}
          />
          <Chip
            size="small"
            variant="outlined"
            color={servicesReady.start && servicesReady.stop ? 'success' : 'warning'}
            label={servicesReady.start && servicesReady.stop ? 'services ready' : 'services unavailable'}
          />
        </Stack>

        <InfoRow label="Laufzeit" value={formatElapsed(status?.elapsed_seconds)} />
        <InfoRow label="Joints" value={freshnessLabel(lastMessages.joints)} />
        <InfoRow label="SpaceNav" value={freshnessLabel(lastMessages.spacenav)} />
        <InfoRow label="Servo" value={freshnessLabel(lastMessages.servo)} />
      </CardContent>
    </Card>
  );
}
