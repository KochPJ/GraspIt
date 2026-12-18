import React, { useEffect, useState } from 'react';
import {
  Alert,
  Button,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  Stack,
  TextField,
  Typography,
} from '@mui/material';

// Metres in the API, millimetres in the dialog: the operator reads the teach pendant, and the
// pendant is in millimetres. Converting in one place keeps that from leaking into the API shape.
const DEFAULT_PLACE_HEIGHT_MM = 50;

/**
 * Name-and-height dialog for a container, used both when a new rectangle has just been dragged
 * and when an existing one is edited from the list.
 *
 * The shape itself is never edited here — it is drawn on the picture, which is the only place it
 * is meaningful. Select it on the stream and drag its corner handles, or click four fresh corners
 * over it; either way it keeps its id, so a reference from an object survives the change.
 */
export default function ContainerDialog({ open, initial, onCancel, onSubmit }) {
  const [name, setName] = useState('');
  const [heightMm, setHeightMm] = useState(DEFAULT_PLACE_HEIGHT_MM);
  const [saving, setSaving] = useState(false);
  const [error, setError] = useState('');

  useEffect(() => {
    if (!open) return;
    setName(initial?.name || '');
    setHeightMm(
      typeof initial?.place_height_m === 'number'
        ? Math.round(initial.place_height_m * 1000)
        : DEFAULT_PLACE_HEIGHT_MM);
    setError('');
  }, [open, initial]);

  const height = Number(heightMm);
  const heightValid = Number.isFinite(height) && height >= 0 && height <= 500;
  const canSave = name.trim().length > 0 && heightValid && !saving;

  const submit = async () => {
    if (!canSave) return;
    setSaving(true);
    setError('');
    try {
      await onSubmit({ name: name.trim(), placeHeightM: height / 1000 });
    } catch (e) {
      setError(e?.response?.data?.detail || e.message || 'Could not save the container');
    } finally {
      setSaving(false);
    }
  };

  const isNew = !initial?.id;

  return (
    <Dialog open={open} onClose={() => !saving && onCancel()} maxWidth="xs" fullWidth>
      <DialogTitle>{isNew ? 'New Ablageort' : `Edit ${initial.name}`}</DialogTitle>
      <DialogContent>
        <Stack spacing={2} sx={{ mt: 1 }}>
          {error && <Alert severity="error">{error}</Alert>}
          <TextField
            autoFocus
            size="small"
            label="Name"
            placeholder="Ablageort A"
            value={name}
            onChange={(e) => setName(e.target.value)}
            onKeyDown={(e) => { if (e.key === 'Enter') submit(); }}
            disabled={saving}
            fullWidth
          />
          <TextField
            size="small"
            type="number"
            label="Drop height above the work plane"
            helperText={
              heightValid
                ? 'How far above the surface the gripper releases. 0–500 mm.'
                : 'Must be between 0 and 500 mm.'
            }
            error={!heightValid}
            value={heightMm}
            onChange={(e) => setHeightMm(e.target.value)}
            InputProps={{ endAdornment: <Typography variant="caption">mm</Typography> }}
            disabled={saving}
            fullWidth
          />
          <Typography variant="caption" color="text.secondary">
            Saving reprojects the drawn rectangle onto the work plane through the CirLog
            calibration, so the camera has to be running. Nothing moves.
          </Typography>
        </Stack>
      </DialogContent>
      <DialogActions>
        <Button onClick={onCancel} disabled={saving}>Cancel</Button>
        <Button variant="contained" onClick={submit} disabled={!canSave}>
          {saving ? <CircularProgress size={20} /> : 'Save'}
        </Button>
      </DialogActions>
    </Dialog>
  );
}
