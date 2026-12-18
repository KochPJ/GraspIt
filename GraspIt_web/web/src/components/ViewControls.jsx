import React from 'react';
import { Button, ButtonGroup, ToggleButton, ToggleButtonGroup } from '@mui/material';
import { VIEWS } from '../lib/viewport';

const VIEW_BUTTONS = [
  { key: 'iso', label: 'Iso' },
  { key: 'top', label: 'Oben' },
  { key: 'front', label: 'Vorne' },
  { key: 'side', label: 'Seite' },
];

// Fixed views and the projection, for any Viewport.
export default function ViewControls({ rendererRef, projection, onProjectionChange }) {
  return (
    <>
      <ButtonGroup size="small" variant="outlined" color="inherit">
        {VIEW_BUTTONS.map((v) => (
          <Button key={v.key} onClick={() => rendererRef.current?.fit(VIEWS[v.key])}>{v.label}</Button>
        ))}
      </ButtonGroup>
      <ToggleButtonGroup
        size="small"
        exclusive
        value={projection}
        onChange={(_e, value) => value && onProjectionChange(value)}
      >
        <ToggleButton value="perspective">Perspektivisch</ToggleButton>
        <ToggleButton value="orthographic">Orthografisch</ToggleButton>
      </ToggleButtonGroup>
    </>
  );
}
