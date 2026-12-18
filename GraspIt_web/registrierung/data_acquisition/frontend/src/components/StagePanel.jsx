import React from 'react';
import {
  Box,
  Card,
  CardContent,
  Chip,
  Divider,
  Stack,
  ToggleButton,
  ToggleButtonGroup,
  Typography,
} from '@mui/material';

export default function StagePanel({
  recording,
  currentTask,
  currentStage,
  log,
  knownLabels,
  recordingStartedAt,
  onSelectStage,
}) {
  // Exclusive ToggleButtonGroup emits `null` when the already-active button is
  // clicked again (its built-in "deselect" behavior) — ignored so a stage, once
  // picked, behaves like a radio button rather than something that can go back
  // to "none" mid-recording.
  const handleSelect = (_event, value) => {
    if (value == null) return;
    onSelectStage(value);
  };

  const relTime = (ts) => {
    if (!recordingStartedAt) return '';
    return `+${Math.max(0, ts - recordingStartedAt).toFixed(1)}s`;
  };

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Typography variant="subtitle2" color="text.secondary">
          Stages{currentStage ? ` — current: ${currentStage}` : ''}
        </Typography>

        {recording ? (
          knownLabels.length > 0 ? (
            <ToggleButtonGroup
              value={currentStage}
              exclusive
              onChange={handleSelect}
              orientation="vertical"
              fullWidth
              color="primary"
            >
              {knownLabels.map((label) => (
                <ToggleButton
                  key={label}
                  value={label}
                  sx={{ justifyContent: 'flex-start', textTransform: 'none' }}
                >
                  {label}
                </ToggleButton>
              ))}
            </ToggleButtonGroup>
          ) : (
            <Typography variant="body2" color="text.secondary">
              This task has no predefined stages — nothing to select.
            </Typography>
          )
        ) : !currentTask ? (
          <Typography variant="body2" color="text.secondary">
            Select or create a task to see its stages.
          </Typography>
        ) : knownLabels.length > 0 ? (
          <Box>
            <Typography variant="caption" color="text.secondary" sx={{ display: 'block', mb: 0.5 }}>
              Stages for this task:
            </Typography>
            <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
              {knownLabels.map((label) => (
                <Chip key={label} label={label} size="small" />
              ))}
            </Stack>
          </Box>
        ) : (
          <Typography variant="body2" color="text.secondary">
            This task has no predefined stages.
          </Typography>
        )}

        <Box sx={{ maxHeight: 140, overflow: 'auto' }}>
          {log.length === 0 && (
            <Typography variant="body2" color="text.secondary">
              No stages selected yet this recording.
            </Typography>
          )}
          <Stack divider={<Divider flexItem />}>
            {log.map((entry, i) => (
              <Box
                key={`${entry.timestamp}-${i}`}
                sx={{
                  display: 'grid',
                  gridTemplateColumns: '2em 1fr auto',
                  alignItems: 'center',
                  gap: 1,
                  py: 0.75,
                }}
              >
                <Typography variant="caption" color="text.secondary" sx={{ textAlign: 'center' }}>
                  {i + 1}
                </Typography>
                <Typography variant="body2" sx={{ textAlign: 'center' }}>
                  {entry.stage}
                </Typography>
                <Typography variant="caption" color="text.secondary">
                  {relTime(entry.timestamp)}
                </Typography>
              </Box>
            ))}
          </Stack>
        </Box>
      </CardContent>
    </Card>
  );
}
