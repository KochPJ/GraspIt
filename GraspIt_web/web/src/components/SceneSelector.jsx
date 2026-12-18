import React from 'react';
import { Box, Chip, IconButton, MenuItem, TextField, Tooltip, Typography } from '@mui/material';
import NavigateBeforeIcon from '@mui/icons-material/NavigateBefore';
import NavigateNextIcon from '@mui/icons-material/NavigateNext';
import PlayCircleOutlineIcon from '@mui/icons-material/PlayCircleOutline';
import { variantLabel } from '../lib/handE';

// A scene's state for the chip: the current run's status if it is part of one, otherwise
// whether it has grasps on disk from an earlier run.
const STATUS = {
  pending: { label: 'wartet', color: 'default' },
  running: { label: 'läuft', color: 'info' },
  done: { label: 'fertig', color: 'success' },
  skipped: { label: 'übersprungen', color: 'warning' },
  error: { label: 'Fehler', color: 'error' },
  cancelled: { label: 'abgebrochen', color: 'default' },
};

function SelectedChip({ title, ...chip }) {
  const element = <Chip size="small" sx={{ ml: 0.5 }} {...chip} />;
  return title ? <Tooltip title={title}>{element}</Tooltip> : element;
}

const GRIPPER_NAMES = { franka: 'Franka', hand_e: 'Hand-E' };

// Which grippers - and variants with longer fingers - a scene has grasps for (the sampler's
// grasps_by_gripper).
function samplingTitle(scene) {
  const by = scene.grasps_by_gripper;
  if (!by) return undefined;
  return Object.entries(by)
    .map(([key, mtime]) => `${GRIPPER_NAMES[key] || variantLabel(key) || key}: ${mtime ? 'gesampelt' : '–'}`)
    .join(' · ');
}

// The sampler's: grasps of the form's gripper (grasps_mtime), or none.
export function sceneChip(scene) {
  if (scene.status && STATUS[scene.status]) return STATUS[scene.status];
  if (scene.grasps_mtime) return { label: 'Griffe vorhanden', color: 'success', variant: 'outlined', title: samplingTitle(scene) };
  return { label: 'ohne Griffe', color: 'default', variant: 'outlined', title: samplingTitle(scene) };
}

// `chipOf(scene)`: the chip a scene gets ({ label, color, variant, title }) - by default the
// sampler's (sceneChip). `chipClick(scene)`: { hint, onClick } where the chosen scene's chip opens
// something (the demo recording's episodes), else null.
export default function SceneSelector({
  scenes, selectedPath, onSelect, chipOf = sceneChip, chipClick,
}) {
  const index = scenes.findIndex((s) => s.path === selectedPath);
  const selectedChip = (scene) => {
    const chip = chipOf(scene);
    const click = chipClick?.(scene);
    if (!click) return chip;
    return {
      ...chip,
      title: chip.title ? `${chip.title} · ${click.hint}` : click.hint,
      icon: <PlayCircleOutlineIcon />,
      onClick: click.onClick,
    };
  };
  const step = (delta) => {
    const next = scenes[index + delta];
    if (next) onSelect(next.path);
  };

  return (
    <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5, flexWrap: 'wrap' }}>
      <Tooltip title="Vorherige Szene">
        <span>
          <IconButton size="small" disabled={index <= 0} onClick={() => step(-1)}><NavigateBeforeIcon /></IconButton>
        </span>
      </Tooltip>
      <TextField
        select
        size="small"
        label={`Szene${scenes.length ? ` (${index + 1} / ${scenes.length})` : ''}`}
        value={index >= 0 ? selectedPath : ''}
        onChange={(e) => onSelect(e.target.value)}
        sx={{ minWidth: 260 }}
        disabled={!scenes.length}
        SelectProps={{ renderValue: (path) => scenes.find((s) => s.path === path)?.name ?? '' }}
      >
        {scenes.map((s) => {
          const { title, ...chip } = chipOf(s);
          return (
            <MenuItem key={s.path} value={s.path} sx={{ gap: 1 }}>
              <Box sx={{ flex: 1 }}>
                <Typography variant="body2">{s.name}</Typography>
                <Typography variant="caption" color="text.secondary">{s.path}</Typography>
              </Box>
              {s.skipped_table && <Chip size="small" variant="outlined" color="warning" label="Tisch wird übersprungen" />}
              <Chip size="small" {...chip} />
            </MenuItem>
          );
        })}
      </TextField>
      <Tooltip title="Nächste Szene">
        <span>
          <IconButton size="small" disabled={index < 0 || index >= scenes.length - 1} onClick={() => step(1)}>
            <NavigateNextIcon />
          </IconButton>
        </span>
      </Tooltip>
      {index >= 0 && <SelectedChip {...selectedChip(scenes[index])} />}
    </Box>
  );
}
