import React, { useEffect, useState } from 'react';
import {
  Alert, Box, Button, Card, CardContent, Checkbox, FormControlLabel, MenuItem, TextField, Tooltip, Typography,
} from '@mui/material';
import PrecisionManufacturingIcon from '@mui/icons-material/PrecisionManufacturing';
import {
  AUTO, anchorLabel, autoAnchor, cameraName, setupCameras, setupFixedCameras,
} from '../../lib/placement';
import { parseResolution, resolutionOf, withResolution } from '../../lib/resolutions';

// demo_recorder/real_camera.py: ALL_CAMERAS - --cameras for every camera of the setup
export const ALL_CAMERAS = 'all';

// "+20 mm" - a setup's longer fingers (graspsim/setups.py: finger_extension).
const fingerText = (mm) => `${mm > 0 ? '+' : ''}${mm} mm`;

// "Ecke +x/−y" - for an automatic anchor the one its yaw picks.
const setupAnchor = (s) => (s.table_anchor === AUTO
  ? `${anchorLabel(autoAnchor(s.robot_yaw))} (automatisch)` : anchorLabel(s.table_anchor));

const APPROACHES = { two_plans: 'zwei Bahnen', one_plan: 'Griffanfahrt' };

// What a setup is, in a line.
export function setupSummary(s, robots) {
  const cameras = setupCameras(s);
  const fixed = setupFixedCameras(s);
  return `${robots[s.robot]?.label || s.robot} · Blick ${s.robot_yaw}° · ${setupAnchor(s)}`
    + (s.finger_axis === 'x' ? ' · Finger entlang x' : '')
    + (s.finger_extension ? ` · Finger ${fingerText(s.finger_extension)}` : '')
    + (s.approach ? ` · ${s.approach * 100} cm gerade (${APPROACHES[s.approach_mode || 'two_plans']}`
      + `${s.approach_speed ? `, ${s.approach_speed * 100} cm/s` : ''})` : '')
    + (cameras.length ? ` · ${cameras.length > 1 ? `${cameras.length} Kameras` : 'Kamera'}: ${cameras.map(cameraName).join(', ')}` : '')
    + (fixed.length ? ` · fest: ${fixed.join(', ')}` : '');
}

// --cameras as the names it picks of `names` (the setup's, on the hand then fixed, in its order).
function chosen(value, names) {
  if (!value || value === ALL_CAMERAS) return names;
  const wanted = value.split(',').map((v) => cameraName(v.trim()));
  return names.filter((n) => wanted.includes(n));
}

const sizeText = (size) => size.join('×');
// Another aspect ratio than the camera's own: it sees the middle of its picture (real_camera.render_fx)
const cropped = (size, own) => !!(size && own) && Math.abs(size[0] / size[1] - own[0] / own[1]) > 0.005;

// A camera's resolution (--resolution NAME=WxH): empty - its own file's (`own`, [w, h]). Taken on
// leaving the field or Enter, when it is one.
function ResolutionField({
  name, value, own, disabled, onCommit,
}) {
  const [text, setText] = useState(value);
  useEffect(() => setText(value), [value]);
  const size = parseResolution(text);
  const invalid = text.trim() !== '' && !size;
  const commit = () => {
    const next = size ? size.join('x') : '';
    if (!invalid && next !== value) onCommit(next);
  };
  return (
    <Tooltip
      placement="left"
      title={invalid ? 'Breite x Höhe, je 16 bis 4096 – z. B. 640x360'
        : `Auflösung von ${name}: leer = die ihrer Datei${own ? ` (${sizeText(own)})` : ''}. Ein anderes `
          + 'Seitenverhältnis zeigt nur die Mitte ihres Bildes.'}
    >
      <TextField
        size="small"
        value={text}
        placeholder={own ? sizeText(own) : 'eigene'}
        onChange={(e) => setText(e.target.value)}
        onBlur={commit}
        onKeyDown={(e) => { if (e.key === 'Enter') commit(); }}
        error={invalid}
        disabled={disabled}
        inputProps={{ 'aria-label': `Auflösung ${name}`, style: { fontVariantNumeric: 'tabular-nums' } }}
        sx={{ width: 104, flexShrink: 0, '& input': { py: 0.5, fontSize: 13 } }}
      />
    </Tooltip>
  );
}

/**
 * The setup a recording drives (--setup, one of `setups`: graspsim/setups.py, made on the robot
 * config page), which of its cameras record (--cameras: all or some of them) and at which
 * resolution each one (--resolution: per camera, empty its file's). `cameraFiles`: the files in
 * cameras/ (getCameras) - each camera's own resolution. onSelect(name) picks a setup ('' for none),
 * onCameras(value) sets --cameras, onResolution(value) --resolution.
 */
export default function SetupCard({
  values, setups, robots, cameraFiles = [], running, onSelect, onCameras, onResolution,
}) {
  const current = setups.find((s) => s.name === values.setup);
  const usable = current && !current.error;
  const handNames = usable ? setupCameras(current).map(cameraName) : [];
  const fixedNames = usable ? setupFixedCameras(current) : [];
  const names = [...handNames, ...fixedNames];
  const picked = chosen(values.cameras, names);
  // Each camera's own resolution, from its file
  const fileOf = Object.fromEntries([
    ...(usable ? setupCameras(current) : []).map((file) => [cameraName(file), file.split('/').pop()]),
    ...(usable ? current.fixed_cameras || [] : []).map((c) => [c.name, c.file]),
  ]);
  const ownSize = (name) => cameraFiles.find((f) => f.file === fileOf[name])?.info?.resolution || null;
  const asked = (name) => resolutionOf(values.resolution, name);
  const toggle = (name, on) => {
    const next = names.filter((n) => (n === name ? on : picked.includes(n)));
    if (!next.length) return;
    onCameras(next.length === names.length ? ALL_CAMERAS : next.join(','));
  };
  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
        <Typography variant="subtitle2" color="text.secondary">Aufstellung</Typography>
        <TextField
          select
          size="small"
          label="Aufstellung"
          value={current ? values.setup : ''}
          onChange={(e) => onSelect(e.target.value)}
          disabled={running}
          InputLabelProps={{ shrink: true }}
          SelectProps={{ displayEmpty: true, renderValue: (name) => name || 'Standard – ohne Aufstellung' }}
        >
          <MenuItem value="">Standard – ohne Aufstellung</MenuItem>
          {setups.map((s) => (
            <MenuItem key={s.name} value={s.name} disabled={!!s.error}>
              <Box sx={{ display: 'flex', flexDirection: 'column', minWidth: 0 }}>
                <span>{s.name}</span>
                <Typography variant="caption" color="text.secondary" sx={{ whiteSpace: 'normal' }}>
                  {s.error || setupSummary(s, robots)}
                </Typography>
              </Box>
            </MenuItem>
          ))}
        </TextField>
        {values.setup && !current && (
          <Alert severity="warning">
            Die Aufstellung {values.setup} gibt es nicht (mehr) – setups/{values.setup}.json fehlt.
          </Alert>
        )}
        {current?.error && <Alert severity="error">{current.error}</Alert>}
        {usable && <Typography variant="body2">{setupSummary(current, robots)}</Typography>}

        {usable && names.length > 0 && (
          <Box sx={{ display: 'flex', flexDirection: 'column' }}>
            <Box sx={{ display: 'flex' }}>
              <Typography variant="caption" color="text.secondary" sx={{ flex: 1 }}>Aufnehmen mit</Typography>
              <Typography variant="caption" color="text.secondary" sx={{ width: 104 }}>Auflösung</Typography>
            </Box>
            {names.map((name) => {
              const own = ownSize(name);
              const size = parseResolution(asked(name));
              return (
                <Box key={name} sx={{ display: 'flex', flexDirection: 'column' }}>
                  <Box sx={{ display: 'flex', alignItems: 'center' }}>
                    <FormControlLabel
                      sx={{ my: -0.5, flex: 1, minWidth: 0 }}
                      control={(
                        <Checkbox
                          size="small"
                          checked={picked.includes(name)}
                          onChange={(e) => toggle(name, e.target.checked)}
                          disabled={running || (picked.length === 1 && picked.includes(name))}
                        />
                      )}
                      label={(
                        <Typography variant="body2">
                          {name}
                          {fixedNames.includes(name) && <Typography component="span" variant="caption" color="text.secondary"> · fest</Typography>}
                        </Typography>
                      )}
                    />
                    <ResolutionField
                      name={name}
                      value={asked(name)}
                      own={own}
                      disabled={running || !picked.includes(name)}
                      onCommit={(value) => onResolution(withResolution(values.resolution, names, name, value))}
                    />
                  </Box>
                  {picked.includes(name) && cropped(size, own) && (
                    <Typography variant="caption" color="warning.main" sx={{ pl: 3.5, mt: -0.25 }}>
                      {sizeText(size)} hat ein anderes Seitenverhältnis als ihre {sizeText(own)} – sie sieht nur die Mitte ihres Bildes.
                    </Typography>
                  )}
                </Box>
              );
            })}
            <Typography variant="caption" color="text.secondary">
              Jede gewählte Kamera mit ihrer eigenen Datei (Intrinsics, Hand-Eye) und dort, wo die Aufstellung sie hat,
              in der Auflösung daneben (leer: die ihrer Datei); ihre Farb- und Tiefenbilder kommen in jede Episode, unter
              den Topics der echten Kamera; die erste ist die Hauptkamera. Die festen kommen nach denen an der Hand, je Szene zufällig gestreut.
            </Typography>
          </Box>
        )}
        {usable && !names.length && (
          <Typography variant="caption" color="warning.main">
            Die Aufstellung hat keine Kamera – weder an der Hand noch fest: Aufbauen geht, Aufnehmen nicht. Kameras
            bekommt sie auf der Seite Robot Config.
          </Typography>
        )}
        {usable && names.length > 0 && !handNames.length && (
          <Typography variant="caption" color="text.secondary">
            Keine Kamera an der Hand: Es nehmen nur die festen auf.
          </Typography>
        )}
        <Button
          variant="outlined"
          startIcon={<PrecisionManufacturingIcon />}
          onClick={() => { window.location.hash = '/robot'; }}
        >
          In Robot Config ansehen & bearbeiten
        </Button>
        <Typography variant="caption" color="text.secondary">
          Aufstellungen, ihre Kameras und die Kollisionssphären des Roboters stellt die Seite „Robot Config“ ein.
          GraspSim plant und testet die Griffe mit derselben Aufstellung (Option „Aufstellung“ dort) – dann passen
          seine Trajektorien hierher.
        </Typography>
      </CardContent>
    </Card>
  );
}
