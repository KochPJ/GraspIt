import React from 'react';
import { Box, Button, CircularProgress, Tooltip, Typography } from '@mui/material';
import SmartToyOutlinedIcon from '@mui/icons-material/SmartToyOutlined';
import StopCircleIcon from '@mui/icons-material/StopCircle';

/**
 * The one diffusion-policy control on the demo screen: the model's name, and whether it is driving
 * the robot. Click to switch; DemoTab asks for confirmation before switching on.
 */
export default function PolicyButton({ policy, halted, busy, onClick }) {
  const executing = Boolean(policy?.executing);
  const blocked = !executing && (halted || policy?.connected === false);
  let tooltip = policy?.detail || '';
  if (!executing && halted) tooltip = 'The robot is stopped — press Weiter or Abbrechen first';
  else if (!executing && policy?.connected === false) tooltip = policy?.detail || 'Policy backend not reachable';

  return (
    <Tooltip title={tooltip}>
      <span>
        <Button
          variant={executing ? 'contained' : 'outlined'}
          color={executing ? 'success' : 'primary'}
          disabled={busy || blocked}
          onClick={onClick}
          startIcon={busy
            ? <CircularProgress size={18} color="inherit" />
            : executing ? <StopCircleIcon /> : <SmartToyOutlinedIcon />}
          sx={{ py: 0.75, px: 2, minWidth: 240, justifyContent: 'flex-start', textAlign: 'left' }}
        >
          <Box sx={{ display: 'flex', flexDirection: 'column', alignItems: 'flex-start', lineHeight: 1.25 }}>
            <Typography component="span" variant="caption" sx={{ fontWeight: 600, opacity: 0.85 }}>
              {executing ? 'Policy is driving the robot · click to stop' : 'Diffusion policy · click to execute'}
            </Typography>
            <Typography component="span" variant="body2" sx={{ fontWeight: 700 }}>
              {policy?.model}
              {policy?.backend === 'mock' ? ' (mock)' : ''}
            </Typography>
          </Box>
        </Button>
      </span>
    </Tooltip>
  );
}
