import React from 'react';
import { MenuItem, Select, Tooltip } from '@mui/material';

/**
 * The demo tab's model picker: pick a checkpoint and it starts loading immediately - no separate
 * "Switch" button, since picking a value *is* the action. Hidden entirely when the backend has
 * nothing to switch between (off/mock), so it costs nothing on screens that don't need it.
 */
export default function ModelSelect({ models, recommendedId, current, busy, disabled, onChange, container }) {
  if (!models?.length) return null;

  const known = current && models.some((m) => m.ckpt_path === current);
  const tooltip = disabled
    ? 'Stop the policy before switching models'
    : busy
      ? 'Switching model…'
      : 'Switch the loaded checkpoint';

  return (
    <Tooltip title={tooltip}>
      <span>
        <Select
          size="small"
          displayEmpty
          value={known ? current : ''}
          disabled={disabled || busy}
          onChange={(e) => onChange(e.target.value)}
          renderValue={(value) => {
            if (busy) return 'Switching…';
            const m = models.find((x) => x.ckpt_path === value);
            return m ? m.run_name : 'Pick a model';
          }}
          sx={{ minWidth: 200, fontSize: '0.85rem' }}
          // The dropdown menu portals to document.body by default, which the Fullscreen API never
          // paints (it shows only the fullscreened element and its descendants). DemoTab passes
          // its own root here so the menu still opens somewhere visible.
          MenuProps={{ container }}
        >
          {models.map((m) => (
            <MenuItem key={m.ckpt_path} value={m.ckpt_path}>
              {m.id === recommendedId ? '★ ' : ''}
              {m.run_name}
              {m.eval_mse != null ? ` (mse ${m.eval_mse.toFixed(4)})` : ''}
            </MenuItem>
          ))}
        </Select>
      </span>
    </Tooltip>
  );
}
