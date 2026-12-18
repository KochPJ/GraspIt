import React from 'react';
import {
  Alert,
  Autocomplete,
  Box,
  Button,
  Card,
  CardContent,
  Checkbox,
  FormControlLabel,
  FormHelperText,
  IconButton,
  InputAdornment,
  MenuItem,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import ViewInArIcon from '@mui/icons-material/ViewInAr';

// German names for main.py's options. Only the wording lives here: which options exist, their
// type, default and help text all come from main.py's argparse (GET /api/options), so an option
// added there shows up without a change here - under its argparse name.
const LABELS = {
  num_points: 'Punkte pro Mesh',
  num_contacts: 'Kontaktpunkte pro Objekt',
  max_grasps: 'Max. Griffe pro Objekt (0 = alle)',
  max_rotations: 'Max. Rotationen pro Griff',
  friction: 'Reibungskoeffizient',
  max_tilt: 'Max. Neigung zur Senkrechten (°)',
  fingertip_grip: 'Fingerspitzengriffe: Mindest-Greiftiefe (mm, 0 = aus)',
  scenes_path_yml: 'Szenen-Verzeichnis',
  indices: 'Szenen-Indizes',
  num_workers: 'Worker-Prozesse',
  gripper: 'Greifer',
  finger_extension: 'Fingerverlängerung Hand-E (mm)',
  mesh_detail: 'Objekt-Meshes',
  normal_radius: 'Normalen glätten über Radius (mm)',
  contact_search: 'Kontaktsuche',
  max_misses: 'Aufgeben nach Kontaktpaaren ohne Griff (0 = nie)',
  contact_point: 'Zweiter Kontaktpunkt',
};

// Sampler and GraspSim alike (--mesh_detail): the full meshes, or each object's simplified copy.
export const MESH_DETAIL_CHOICES = {
  full: 'vollständig',
  simplified: 'vereinfacht (Kopie mit ca. 50.000 Dreiecken)',
};

// German names for the values of options with choices.
const CHOICE_LABELS = {
  gripper: {
    franka: 'Franka Hand (80 mm)',
    hand_e: 'Robotiq Hand-E, UR5e (50 mm)',
  },
  mesh_detail: MESH_DETAIL_CHOICES,
  contact_search: {
    focused: 'gezielt: nur greifbare Seiten, auch schräge',
    surface: 'ganze Oberfläche (bisher)',
  },
  contact_point: {
    sampled: 'nächster gestreuter Punkt (bisher)',
    exact: 'genau, wo der Strahl austritt',
  },
};

// Options with a button that opens PointsFrictionDialog.
const PREVIEW = new Set(['num_points', 'friction', 'normal_radius']);

// The focused search always takes the exact second contact (sampler.py), whatever --contact_point says.
export const usesExactContact = (values) => values.contact_search === 'focused' || values.contact_point === 'exact';

// The scene directory is a host path, absolute - the backend refuses anything else.
export const isAbsolutePath = (value) => typeof value === 'string' && value.startsWith('/');

// num_points >= num_contacts, max_grasps >= 0 and max_tilt in 0..180: GraspSampler raises for
// every single scene otherwise.
export function optionsProblem(values) {
  const points = Number(values.num_points);
  const contacts = Number(values.num_contacts);
  if (values.num_points !== '' && values.num_contacts !== undefined && values.num_contacts !== ''
      && contacts > points) {
    return 'num_points muss ≥ num_contacts sein - sonst bricht der Sampler jede Szene ab.';
  }
  if (values.max_grasps !== undefined && values.max_grasps !== '' && !(Number(values.max_grasps) >= 0)) {
    return 'max_grasps darf nicht negativ sein (0 = alle Griffe).';
  }
  if (values.fingertip_grip !== undefined && values.fingertip_grip !== '' && !(Number(values.fingertip_grip) >= 0)) {
    return 'fingertip_grip darf nicht negativ sein (0 = keine Fingerspitzengriffe).';
  }
  const tilt = Number(values.max_tilt);
  if (values.max_tilt !== undefined && values.max_tilt !== '' && !(tilt >= 0 && tilt <= 180)) {
    return 'max_tilt muss zwischen 0 und 180° liegen - sonst bricht der Sampler jede Szene ab.';
  }
  if (values.normal_radius !== undefined && values.normal_radius !== '' && !(Number(values.normal_radius) >= 0)) {
    return 'normal_radius darf nicht negativ sein.';
  }
  if (values.max_misses !== undefined && values.max_misses !== '' && !(Number(values.max_misses) >= 0)) {
    return 'max_misses darf nicht negativ sein (0 = nie aufgeben).';
  }
  return '';
}

// Where scenes can be, for the scene directory's hint: "/share = /media/.../share" for a mount
// under another name, just the path where it is the same on the host.
const rootsHint = (roots) => roots
  .map((r) => (r.path === r.host ? r.path : `${r.path} = ${r.host}`))
  .join(' · ');

function OptionField({
  option, value, onChange, disabled, onPreview, roots, sceneDirs,
}) {
  const label = LABELS[option.dest] || option.dest;
  const helper = `${option.flags.join(', ')} · ${option.help}`;
  if (option.kind === 'flag') {
    return (
      <Box>
        <FormControlLabel
          control={<Checkbox size="small" checked={!!value} onChange={(e) => onChange(e.target.checked)} disabled={disabled} />}
          label={label}
        />
        <FormHelperText sx={{ mt: -0.5, ml: 4 }}>{helper}</FormHelperText>
      </Box>
    );
  }
  if (option.choices?.length) {
    return (
      <TextField
        select
        size="small"
        fullWidth
        label={label}
        value={value ?? option.default ?? ''}
        onChange={(e) => onChange(e.target.value)}
        disabled={disabled}
        helperText={helper}
      >
        {option.choices.map((choice) => (
          <MenuItem key={choice} value={choice}>{CHOICE_LABELS[option.dest]?.[choice] || choice}</MenuItem>
        ))}
      </TextField>
    );
  }
  const numeric = option.kind === 'int' || option.kind === 'float';
  const isSceneDir = option.dest === 'scenes_path_yml';
  const relativeDir = isSceneDir && !isAbsolutePath(value);
  const hint = isSceneDir && roots?.length ? ` · Erreichbar: ${rootsHint(roots)}` : '';
  if (isSceneDir) {
    // One of the share's scene directories (scenes_3, scenes_4 ...) - or any other typed in.
    return (
      <Autocomplete
        freeSolo
        size="small"
        options={sceneDirs || []}
        inputValue={value ?? ''}
        onInputChange={(_e, text) => onChange(text)}
        disabled={disabled}
        renderInput={(params) => (
          <TextField
            {...params}
            label={label}
            error={relativeDir}
            helperText={relativeDir ? `Absoluter Pfad erwartet (beginnt mit /) · ${helper}${hint}` : `${helper}${hint}`}
          />
        )}
      />
    );
  }
  return (
    <TextField
      size="small"
      fullWidth
      label={label}
      value={value ?? ''}
      onChange={(e) => onChange(e.target.value)}
      disabled={disabled}
      type={numeric ? 'number' : 'text'}
      inputProps={numeric ? { step: option.kind === 'float' ? 'any' : 1 } : undefined}
      placeholder={option.dest === 'indices' ? 'leer = alle, z. B. 0-5 oder 1,3,5' : undefined}
      error={relativeDir}
      helperText={relativeDir ? `Absoluter Pfad erwartet (beginnt mit /) · ${helper}${hint}` : `${helper}${hint}`}
      InputProps={PREVIEW.has(option.dest) && onPreview ? {
        endAdornment: (
          <InputAdornment position="end">
            <Tooltip title="Vorschau: Punktwolke und Reibungskegel an einem Objekt der Szene">
              <IconButton size="small" edge="end" onClick={onPreview}><ViewInArIcon fontSize="small" /></IconButton>
            </Tooltip>
          </InputAdornment>
        ),
      } : undefined}
    />
  );
}

export default function OptionsPanel({
  options, values, onChange, onReset, disabled, sceneCount, scenesDirectory, scenesError, onPreview, roots, sceneDirs,
}) {
  const problem = optionsProblem(values);

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Box sx={{ display: 'flex', alignItems: 'center' }}>
          <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>Optionen (main.py)</Typography>
          <Button size="small" onClick={onReset} disabled={disabled}>Standardwerte</Button>
        </Box>
        {options.map((option) => (
          <OptionField
            key={option.dest}
            option={option}
            value={option.dest === 'contact_point' && usesExactContact(values) ? 'exact' : values[option.dest]}
            disabled={disabled || (option.dest === 'contact_point' && values.contact_search === 'focused')}
            onChange={(value) => onChange(option.dest, value)}
            onPreview={onPreview}
            roots={roots}
            sceneDirs={sceneDirs}
          />
        ))}
        <Typography variant="caption" color={scenesError ? 'error' : 'text.secondary'}>
          {scenesError || `${sceneCount} Szene(n) in ${scenesDirectory}`}
        </Typography>
        {problem && <Alert severity="error">{problem}</Alert>}
        <Button variant="outlined" size="small" startIcon={<ViewInArIcon />} onClick={onPreview}>
          Vorschau: Punkte pro Mesh & Reibung
        </Button>
      </CardContent>
    </Card>
  );
}
