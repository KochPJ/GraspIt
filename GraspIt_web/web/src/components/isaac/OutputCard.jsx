import React from 'react';
import { Card, Typography } from '@mui/material';
import LogText from '../LogText';

// The console output of a run, following its end.
export default function OutputCard({ title, lines, empty = 'Noch nichts gestartet.' }) {
  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column', minHeight: 0 }}>
      <Typography
        variant="subtitle2"
        color="text.secondary"
        sx={{ px: 2, py: 1.25, borderBottom: 1, borderColor: 'divider' }}
      >
        {title}
      </Typography>
      <LogText text={lines.length ? lines.map((l) => l.line).join('\n') : empty} />
    </Card>
  );
}
