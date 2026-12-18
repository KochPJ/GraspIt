import React, { useCallback, useEffect, useState } from 'react';
import {
  Box,
  Checkbox,
  FormControl,
  FormControlLabel,
  InputLabel,
  MenuItem,
  Select,
  Slider,
  Stack,
  Switch,
  Typography,
} from '@mui/material';
import { captureImageUrl, getCaptures } from '../../api/registrierung';

// Lay a photo from a replay run (captures/<run>/cam_1__replay_NNN.png) half-transparent over the
// live view, to push moved objects back to where they were. Only lines up when the arm stands at
// the pose the photo was taken from - drive there first ("Nur fahren", Start = Ende = NNN) - and
// the live stream shows the full sensor frame like the photo (the "..._voll" camera).
// Picking anything here moves nothing.

export const OVERLAY_OFF = {
  on: false, run: '', index: 0, opacity: 0.5, difference: false,
};

// The newest run of the loaded trajectory (folders are named <YYYYmmdd_HHMMSS>_<trajectory>), else
// the newest run at all.
const defaultRun = (captures, trajName) => {
  const stem = trajName ? trajName.replace(/\.json$/, '') : '';
  return (stem && captures.find((c) => c.name.replace(/^\d{8}_\d{6}_/, '') === stem))
    || captures[0] || null;
};

// What CalibStream draws, or null.
export const overlayImage = (overlay) => (overlay.on && overlay.run
  ? {
    url: captureImageUrl(overlay.run, overlay.index),
    label: `${overlay.run} · Bild ${overlay.index}`,
    opacity: overlay.opacity,
    difference: overlay.difference,
  }
  : null);

export function CaptureOverlayControls({ value, onChange, trajName, onNotify }) {
  const [captures, setCaptures] = useState([]);

  const refresh = useCallback(async () => {
    try {
      setCaptures(await getCaptures());
    } catch (e) {
      onNotify(e?.response?.data?.detail || e?.message || 'Aufnahmen konnten nicht gelesen werden');
    }
  }, [onNotify]);

  useEffect(() => { refresh(); }, [refresh]);

  // Nothing picked yet: the loaded trajectory's newest run, at its first photo.
  useEffect(() => {
    if (value.run || !captures.length) return;
    const run = defaultRun(captures, trajName);
    if (run) onChange({ ...value, run: run.name, index: run.images[0] });
  }, [captures, trajName, value, onChange]);

  const run = captures.find((c) => c.name === value.run);
  const set = (fields) => onChange({ ...value, ...fields });

  const pickRun = (name) => {
    const images = captures.find((c) => c.name === name)?.images ?? [];
    set({ run: name, index: images.includes(value.index) ? value.index : (images[0] ?? 0) });
  };

  return (
    <Stack direction="row" alignItems="center" sx={{ gap: 1, flexWrap: 'wrap' }}>
      <FormControlLabel
        control={<Switch checked={value.on} onChange={(e) => set({ on: e.target.checked })} />}
        label="Foto überlagern"
        disabled={!run}
        sx={{ mr: 0 }}
      />
      <FormControl size="small" sx={{ minWidth: 230, flex: 1 }}>
        <InputLabel id="overlay-run">Aufnahme</InputLabel>
        <Select
          labelId="overlay-run"
          label="Aufnahme"
          value={run ? value.run : ''}
          onOpen={refresh}
          onChange={(e) => pickRun(e.target.value)}
        >
          {captures.map((c) => (
            <MenuItem key={c.name} value={c.name}>{c.name} ({c.images.length} Fotos)</MenuItem>
          ))}
        </Select>
      </FormControl>
      <FormControl size="small" sx={{ width: 96 }}>
        <InputLabel id="overlay-index">Bild</InputLabel>
        <Select
          labelId="overlay-index"
          label="Bild"
          value={run?.images.includes(value.index) ? value.index : ''}
          onChange={(e) => set({ index: e.target.value })}
          disabled={!run}
          MenuProps={{ PaperProps: { sx: { maxHeight: 360 } } }}
        >
          {(run?.images ?? []).map((i) => <MenuItem key={i} value={i}>{i}</MenuItem>)}
        </Select>
      </FormControl>
      <Box sx={{ width: 150, px: 1 }}>
        <Typography variant="caption" color="text.secondary">
          Deckkraft {Math.round(value.opacity * 100)} %
        </Typography>
        <Slider
          size="small"
          min={0.1}
          max={1}
          step={0.05}
          value={value.opacity}
          onChange={(e, v) => set({ opacity: v })}
          disabled={!value.on}
          sx={{ py: 0.5 }}
        />
      </Box>
      <FormControlLabel
        control={(
          <Checkbox
            size="small"
            checked={value.difference}
            onChange={(e) => set({ difference: e.target.checked })}
          />
        )}
        label="Differenz"
        disabled={!value.on}
        title="Gleiche Stellen werden dunkel, Verschobenes leuchtet - am deutlichsten bei 100 %"
        sx={{ mr: 0 }}
      />
    </Stack>
  );
}
