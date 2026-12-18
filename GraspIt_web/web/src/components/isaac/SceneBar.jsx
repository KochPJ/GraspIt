import React from 'react';
import { Box, Card, Typography } from '@mui/material';
import SceneSelector from '../SceneSelector';

/**
 * The scenes a run of an Isaac Sim service goes through - those of its form's scene directory, as
 * on the sampler's page: one to pick, each with a chip (`chipOf`), what is known about the one
 * picked (`detail(scene)`) and how many there are where. `chipClick`: SceneSelector's. `actions`:
 * buttons for the scene picked (`actions(scene)`), beside the selector.
 */
export default function SceneBar({
  scenes, directory, error, selectedPath, onSelect, chipOf, chipClick, detail, actions, empty = 'Keine Szenen',
}) {
  const selected = scenes.find((s) => s.path === selectedPath) || null;
  return (
    <Card sx={{ px: 1.5, py: 1, display: 'flex', flexDirection: 'column', gap: 0.5 }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap' }}>
        <SceneSelector scenes={scenes} selectedPath={selectedPath} onSelect={onSelect} chipOf={chipOf} chipClick={chipClick} />
        {actions && actions(selected)}
        <Typography
          variant="caption"
          color={error ? 'error' : 'text.secondary'}
          sx={{ flex: 1, minWidth: 200, textAlign: 'right', wordBreak: 'break-all' }}
        >
          {error || (scenes.length ? `${scenes.length} Szene(n) in ${directory}` : `${empty} in ${directory || '…'}`)}
        </Typography>
      </Box>
      {selected && detail && (
        <Typography variant="caption" color="text.secondary" component="div" sx={{ wordBreak: 'break-word' }}>
          {detail(selected)}
        </Typography>
      )}
    </Card>
  );
}
