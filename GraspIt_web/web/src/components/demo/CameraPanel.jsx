import React, { useState } from 'react';
import {
  Box, Card, Chip, ToggleButton, ToggleButtonGroup, Typography,
} from '@mui/material';
import { cameraImageUrl } from '../../api/demo';

// demo_recorder/real_camera.py: HAND_VIEW, FIXED_VIEW - the setup's cameras on the hand and next to it
const VIEW_LABELS = { hand: 'an der Hand', fixed: 'fest' };

function Image({ title, src, caption }) {
  return (
    <Box sx={{ flex: 1, minWidth: 0, display: 'flex', flexDirection: 'column', gap: 0.5 }}>
      <Typography variant="caption" color="text.secondary">{title}</Typography>
      <Box sx={{ flex: 1, minHeight: 0, bgcolor: '#1F2124', borderRadius: 1, overflow: 'hidden', display: 'flex' }}>
        {src && (
          <Box component="img" src={src} alt={title} sx={{ width: '100%', height: '100%', objectFit: 'contain' }} />
        )}
      </Box>
      <Typography variant="caption" color="text.secondary" sx={{ minHeight: 18 }}>{caption}</Typography>
    </Box>
  );
}

/**
 * A scene camera's colour and depth image - the latest frame of the running setup, refreshed
 * whenever demo_setup.py writes a new one (about twice a second). With several cameras (the setup's
 * on the hand) one at a time, picked above the images.
 */
export default function CameraPanel({ status }) {
  const running = status?.state === 'running';
  const cameras = (running && (status.cameras?.length ? status.cameras : status.camera && [status.camera])) || [];
  const [picked, setPicked] = useState('');
  const camera = cameras.find((c) => c.name === picked) || cameras[0] || null;
  const name = camera?.name || '';
  const frame = camera?.frame;
  const [width, height] = camera?.resolution || [];
  const fx = camera?.intrinsics?.[0]?.[0];
  const range = camera?.depth_range;
  // The real camera whose field of view it has: its intrinsics file, without cameras/.
  const real = camera?.real_camera?.file?.split('/').pop().replace(/\.json$/, '');

  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column', minHeight: 0 }}>
      <Box
        sx={{
          display: 'flex', alignItems: 'center', gap: 1, px: 2, py: 0.75, borderBottom: 1, borderColor: 'divider',
        }}
      >
        <Typography variant="subtitle2" color="text.secondary">{cameras.length > 1 ? 'Kameras' : 'Kamera'}</Typography>
        {cameras.length > 1 && (
          <ToggleButtonGroup size="small" exclusive value={name} onChange={(_e, value) => value && setPicked(value)}>
            {cameras.map((c) => (
              <ToggleButton key={c.name} value={c.name} sx={{ textTransform: 'none', py: 0.1 }}>{c.name}</ToggleButton>
            ))}
          </ToggleButtonGroup>
        )}
        {camera && <Chip size="small" variant="outlined" label={VIEW_LABELS[camera.view] || camera.view} />}
        {camera && <Chip size="small" variant="outlined" label={`${width}×${height}`} />}
        {real && <Chip size="small" variant="outlined" color="primary" label={`wie ${real}`} />}
        <Box sx={{ flex: 1 }} />
        {camera && (
          <Typography variant="caption" color="text.secondary" sx={{ fontVariantNumeric: 'tabular-nums' }}>
            Bild {frame}{fx ? ` · f = ${fx.toFixed(1)} px` : ''}
          </Typography>
        )}
      </Box>
      {camera ? (
        <Box sx={{ flex: 1, minHeight: 0, display: 'flex', gap: 1.5, p: 1.5 }}>
          <Image title="Farbbild (RGB)" src={cameraImageUrl('rgb', frame, name)} />
          <Image
            title="Tiefenbild (distance_to_image_plane)"
            src={cameraImageUrl('depth', frame, name)}
            caption={range ? `rot = ${range[0].toFixed(2)} m … blau = ${range[1].toFixed(2)} m` : 'keine Tiefe'}
          />
        </Box>
      ) : (
        <Box sx={{ flex: 1, display: 'flex', alignItems: 'center', justifyContent: 'center', p: 2 }}>
          <Typography variant="body2" color="text.secondary" align="center">
            {running && status.phase === 'ready'
              ? 'Ohne Kamera aufgebaut: Kameras hat nur eine Aufstellung, die welche hat (Robot Config).'
              : 'Farb- und Tiefenbild der Szenenkamera erscheinen hier, sobald das Setup steht.'}
          </Typography>
        </Box>
      )}
    </Card>
  );
}
