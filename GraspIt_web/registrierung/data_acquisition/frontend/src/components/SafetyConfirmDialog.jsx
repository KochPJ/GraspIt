import React from 'react';
import {
  Alert,
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
} from '@mui/material';

export default function SafetyConfirmDialog({ open, onCancel, onConfirm }) {
  return (
    <Dialog open={open} onClose={onCancel} maxWidth="xs" fullWidth>
      <DialogTitle>Start recording?</DialogTitle>
      <DialogContent>
        <Alert severity="warning">
          Make sure you have ensured safety for the recording process, for both the robot and the operators.
        </Alert>
      </DialogContent>
      <DialogActions>
        <Button onClick={onCancel}>Cancel</Button>
        <Button variant="contained" color="warning" onClick={onConfirm}>
          Start Recording
        </Button>
      </DialogActions>
    </Dialog>
  );
}
