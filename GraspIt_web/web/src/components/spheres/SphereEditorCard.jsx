import React, { useState } from 'react';
import {
  Button, Card, CardContent, Typography,
} from '@mui/material';
import BubbleChartIcon from '@mui/icons-material/BubbleChart';
import { configLabel } from '../../api/spheres';
import SphereEditorDialog from './SphereEditorDialog';

/**
 * The way into the sphere editor from an Isaac Sim page: the page's robot, the cuRobo config its
 * collision spheres are in (`config`, e.g. "ur5e.yml" or "graspsim:franka.yml"), and the button
 * that opens the editor on it - with the gripper turned as the page's setup (`setup`, one of
 * graspsim/setups.py) mounts it.
 */
export default function SphereEditorCard({ robot, config, setup }) {
  const [open, setOpen] = useState(false);
  const fingerAxis = setup?.finger_axis || 'y';
  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
        <Typography variant="subtitle2" color="text.secondary">Kollisionssphären (cuRobo)</Typography>
        <Typography variant="body2">
          Roboter <b>{robot}</b> · Config <b>{configLabel(config)}</b>
          {fingerAxis === 'x' && <>{' · '}Greifer gedreht wie Aufstellung <b>{setup.name}</b> (Finger entlang x)</>}
        </Typography>
        <Button variant="outlined" startIcon={<BubbleChartIcon />} onClick={() => setOpen(true)}>
          Ansehen & bearbeiten
        </Button>
        <Typography variant="caption" color="text.secondary">
          Der Roboter aus seinem URDF mit seinen Sphären – im Browser, ohne Isaac Sim. Sphären verschieben,
          hinzufügen, Radius ändern, löschen und in die Config zurückschreiben.
        </Typography>
      </CardContent>
      <SphereEditorDialog
        open={open}
        onClose={() => setOpen(false)}
        initialConfig={config}
        gripper={{ setup: setup?.name, fingerAxis }}
      />
    </Card>
  );
}
