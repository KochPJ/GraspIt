import React from 'react';
import {
  Alert,
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
} from '@mui/material';

// Asked before every plain recording (MainControls' start) - as in the data_acquisition GUI.
export default function SafetyConfirmDialog({ open, onCancel, onConfirm }) {
  return (
    <Dialog open={open} onClose={onCancel} maxWidth="xs" fullWidth>
      <DialogTitle>Aufnahme starten?</DialogTitle>
      <DialogContent>
        <Alert severity="warning">
          Sicherheit für die Aufnahme sichergestellt - für den Roboter und alle Personen in seiner Nähe?
        </Alert>
      </DialogContent>
      <DialogActions>
        <Button onClick={onCancel}>Abbrechen</Button>
        <Button variant="contained" color="warning" onClick={onConfirm}>
          Aufnahme starten
        </Button>
      </DialogActions>
    </Dialog>
  );
}
