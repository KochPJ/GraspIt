import React from 'react';
import {
  Box, Checkbox, Chip, CircularProgress, IconButton, Tooltip, Typography,
} from '@mui/material';
import RefreshIcon from '@mui/icons-material/Refresh';
import StarBorderIcon from '@mui/icons-material/StarBorder';
import { MAX_CAMERAS, cameraName } from '../../lib/placement';
import { PanelCard } from '../spheres/SpherePanels';

// "1280×720 · fx 652.5" - what a camera file says of its lens.
function lens(info) {
  if (!info?.resolution) return '';
  const [width, height] = info.resolution;
  return `${width}×${height} · fx ${info.intrinsics[0][0].toFixed(1)}`;
}

/**
 * The cameras on the hand of a setup (graspsim/setups.py: cameras): every camera config in cameras/
 * listed, each put on the hand or taken off with its box - those without hand_eye and collision
 * (as realsense_1280x720.json has them) cannot be. The first one on the hand is the main camera
 * (the one the episode view shows first). onReload() looks through cameras/ again - for files put there since.
 * `cameras`: the setup's files, in order; `files`: the configs in cameras/ ({ file, info, mount,
 * error }); `spheres`: how many collision spheres graspsim plans them with, or `error`.
 */
export default function HandCamerasPanel({
  cameras, files, loading, onChange, onReload, spheres, error,
}) {
  const full = cameras.length >= MAX_CAMERAS;
  // A setup's camera whose file is gone stays listed: the save says what is wrong with it
  const listed = [
    ...files,
    ...cameras.filter((file) => !files.some((f) => f.file === file)).map((file) => ({
      file, mount: false, error: `${file} gibt es nicht (mehr) in cameras/.`,
    })),
  ];

  let note = 'Ohne Kamera plant GraspSim nur um Roboter und Greifer: Eine Kamera an der Hand kann dann durch '
    + 'Objekte fahren.';
  if (error) note = error;
  else if (cameras.length) {
    note = `Rosa in der Ansicht: ${spheres} Kollisionssphären für Gehäuse und Halterungen, von jeder Kamera bis zum `
      + 'Greifer – aus hand_eye und collision der Kameradateien. GraspSim plant um sie herum; die Griffe, bei denen '
      + 'sie anstoßen, fallen weg. Die Demo-Aufnahme (Sim) nimmt mit allen oder den dort gewählten auf, jede mit ihren '
      + 'eigenen Intrinsics. Nach dem Ändern, auch einer Datei, plant GraspSim die Szenen dieser Aufstellung neu.';
  }

  return (
    <PanelCard
      title="Kameras an der Hand"
      action={(
        <Tooltip title="cameras/ neu durchsuchen – nach Dateien, die seither dazugekommen oder geändert sind">
          <span>
            <IconButton size="small" onClick={onReload} disabled={loading}>
              {loading ? <CircularProgress size={18} /> : <RefreshIcon fontSize="small" />}
            </IconButton>
          </span>
        </Tooltip>
      )}
    >
      <Typography variant="caption" color="text.secondary">
        {`Die Kamera-Configs in demo_recorder/cameras/ – angehakt: an der Hand dieser Aufstellung (höchstens ${MAX_CAMERAS}).`}
      </Typography>
      {!loading && !listed.length && (
        <Typography variant="body2" color="text.secondary">Keine Datei in cameras/.</Typography>
      )}
      <Box sx={{ display: 'flex', flexDirection: 'column', gap: 0.5 }}>
        {listed.map((entry) => {
          const on = cameras.includes(entry.file);
          const main = on && cameras[0] === entry.file;
          return (
            <Box
              key={entry.file}
              sx={{
                display: 'flex',
                alignItems: 'center',
                gap: 0.5,
                pr: 0.5,
                border: 1,
                borderColor: on ? 'primary.main' : 'divider',
                borderRadius: 1,
                opacity: entry.mount || on ? 1 : 0.7,
              }}
            >
              <Checkbox
                size="small"
                checked={on}
                disabled={!on && (!entry.mount || full)}
                onChange={(e) => onChange(e.target.checked
                  ? [...cameras, entry.file]
                  : cameras.filter((c) => c !== entry.file))}
              />
              <Box sx={{ flex: 1, minWidth: 0 }}>
                <Typography variant="body2" noWrap sx={{ fontWeight: on ? 600 : 400 }}>{cameraName(entry.file)}</Typography>
                <Typography variant="caption" color={entry.mount ? 'text.secondary' : 'error'} component="div" sx={{ lineHeight: 1.3 }}>
                  {entry.mount ? lens(entry.info) : (entry.error || 'ohne hand_eye oder collision – nicht an der Hand')}
                </Typography>
              </Box>
              {main && cameras.length > 1 && <Chip size="small" color="primary" variant="outlined" label="Hauptkamera" />}
              {on && !main && (
                <Tooltip title="Zur Hauptkamera machen: in den Episoden die erste">
                  <IconButton size="small" onClick={() => onChange([entry.file, ...cameras.filter((c) => c !== entry.file)])}>
                    <StarBorderIcon fontSize="small" />
                  </IconButton>
                </Tooltip>
              )}
            </Box>
          );
        })}
      </Box>
      <Typography variant="caption" color="text.secondary">
        Eine neue Kamera: ihre Config als JSON-Datei wie realsense_1280x720.json nach demo_recorder/cameras/ legen –
        „intrinsics“ (width, height, fx, fy, ppx, ppy, model, coeffs wie pyrealsense2), „hand_eye“ (der optische Rahmen
        – x rechts, y unten, z nach vorn – im Flanschrahmen tool0, in Metern, orientation_xyzw) und „collision“
        (Gehäuse und Halterung) – und neu laden (↻). Der Dateiname wird ihr Name, auch in den Episoden.
      </Typography>
      <Typography variant="caption" color={error ? 'error' : 'text.secondary'}>{note}</Typography>
    </PanelCard>
  );
}
