import React, { useState } from 'react';
import {
  Box, Button, CircularProgress, FormControlLabel, Slider, Switch, TextField, ToggleButton, ToggleButtonGroup, Typography,
} from '@mui/material';
import { FINGER_EXTENSION_MAX, FINGER_EXTENSION_MIN } from '../../lib/handE';
import {
  APPROACH_MAX, APPROACH_SPEED_MAX, anchorLabel, directionLabel,
} from '../../lib/placement';
import { jointRange } from '../../lib/urdf';
import { PanelCard } from '../spheres/SpherePanels';

// The panels of the robot config page (pages/RobotConfigPage.jsx): what a setup (graspsim/setups.py)
// sets, each in a card of its own.

// Directions and anchors laid out as the top view shows them: +x to the right, +y up.
const DIRECTIONS = [[135, 90, 45], [180, null, 0], [-135, -90, -45]];
const ARROWS = {
  0: '→', 45: '↗', 90: '↑', 135: '↖', 180: '←', '-135': '↙', '-90': '↓', '-45': '↘',
};
const ANCHOR_GRID = [
  ['xmin_ymax', 'ymax', 'xmax_ymax'],
  ['xmin', 'center', 'xmax'],
  ['xmin_ymin', 'ymin', 'xmax_ymin'],
];

// To (-180, 180], to a tenth of a degree.
export function normalizeYaw(deg) {
  const value = Math.round(((((deg + 180) % 360) + 360) % 360 - 180) * 10) / 10;
  return value === -180 ? 180 : value;
}
const meters = (v) => `${v.toFixed(3)} m`;
const pair = ([a, b], digits = 3) => `${a.toFixed(digits)}, ${b.toFixed(digits)}`;

/**
 * A number field that lets its text be half typed ("-", "0.") and reports each valid number.
 * Shows `value` again when it loses the focus.
 */
export function NumberField({
  value, onCommit, step, digits, ...props
}) {
  const [text, setText] = useState(null);
  return (
    <TextField
      size="small"
      type="number"
      value={text ?? String(Number(value.toFixed(digits)))}
      onChange={(e) => {
        setText(e.target.value);
        const number = Number(e.target.value);
        if (e.target.value.trim() !== '' && Number.isFinite(number)) onCommit(number);
      }}
      onBlur={() => setText(null)}
      inputProps={{ step }}
      {...props}
    />
  );
}

export function DirectionPanel({ yaw, onChange }) {
  return (
    <PanelCard title="Blickrichtung des Roboters">
      <Box sx={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: 0.5 }}>
        {DIRECTIONS.flat().map((deg) => (deg === null ? (
          <Box key="center" sx={{ display: 'flex', flexDirection: 'column', alignItems: 'center', justifyContent: 'center' }}>
            <Typography variant="body2" sx={{ fontWeight: 600 }}>{`${yaw}°`}</Typography>
            <Typography variant="caption" color="text.secondary">{directionLabel(yaw)}</Typography>
          </Box>
        ) : (
          <Button
            key={deg}
            size="small"
            variant={Math.abs(normalizeYaw(yaw - deg)) < 0.05 ? 'contained' : 'outlined'}
            onClick={() => onChange(deg)}
            sx={{ minWidth: 0, flexDirection: 'column', lineHeight: 1.2, py: 0.5 }}
          >
            <span style={{ fontSize: 18 }}>{ARROWS[deg]}</span>
            <span style={{ fontSize: 11, textTransform: 'none' }}>{directionLabel(deg)}</span>
          </Button>
        )))}
      </Box>
      <NumberField
        label="Gierwinkel [°]"
        value={yaw}
        digits={1}
        step={5}
        onCommit={onChange}
        helperText="Seine Basis-x-Achse, in die er arbeitet: 0° = +x, 90° = +y, von +x nach +y gezählt."
      />
    </PanelCard>
  );
}

export function AnchorPanel({ placement, onAuto, onAnchor }) {
  return (
    <PanelCard title="Standpunkt am Tisch">
      <FormControlLabel
        control={<Switch size="small" checked={placement.auto} onChange={(e) => onAuto(e.target.checked)} />}
        label={<Typography variant="body2">Automatisch: Ecke bzw. Kante hinter dem Roboter</Typography>}
      />
      <Box sx={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: 0.5 }}>
        {ANCHOR_GRID.flat().map((anchor) => (
          <Button
            key={anchor}
            size="small"
            variant={placement.anchor === anchor ? 'contained' : 'outlined'}
            color={placement.auto ? 'inherit' : 'primary'}
            onClick={() => onAnchor(anchor)}
            sx={{ minWidth: 0, textTransform: 'none', fontSize: 12, py: 0.5 }}
          >
            {anchorLabel(anchor).replace(/^(Ecke|Kante) /, '')}
          </Button>
        ))}
      </Box>
      <Typography variant="caption" color="text.secondary">
        {anchorLabel(placement.anchor)} der Tischplatte – angeordnet wie in der Ansicht „Oben“ (+x rechts, +y oben).
        {placement.auto ? ' Folgt der Blickrichtung.' : ''}
      </Typography>
    </PanelCard>
  );
}

export function OffsetPanel({
  placement, inset, onChange, onDefault,
}) {
  return (
    <PanelCard
      title="Versatz vom Standpunkt"
      action={(
        <Button size="small" onClick={onDefault} disabled={!placement.ownOffset}>Standard</Button>
      )}
    >
      <Box sx={{ display: 'flex', gap: 1 }}>
        {['x', 'y'].map((axis, i) => (
          <NumberField
            key={axis}
            label={`Δ${axis} [m]`}
            value={placement.offset[i]}
            digits={3}
            step={0.005}
            onCommit={(v) => onChange(i === 0 ? [v, placement.offset[1]] : [placement.offset[0], v])}
            sx={{ flex: 1 }}
          />
        ))}
      </Box>
      <Typography variant="caption" color="text.secondary">
        Wo die Roboterbasis vom Standpunkt aus steht, entlang x und y.
        {placement.ownOffset
          ? ' Eigener Versatz – beim Ziehen des Tisches gesetzt.'
          : ` Standard: ${inset.toFixed(2)} m von den Kanten nach innen, die Basis ganz auf dem Tisch.`}
      </Typography>
    </PanelCard>
  );
}

const toDeg = (rad) => (rad * 180) / Math.PI;
const toRad = (deg) => (deg * Math.PI) / 180;
// A start joint [rad] within its joint's range (urdf.js: jointRange), with a little slack for rounding.
export const jointValid = (joint, value) => {
  const [lo, hi] = jointRange(joint);
  return Number.isFinite(value) && value >= lo - 1e-6 && value <= hi + 1e-6;
};
// The flange this low above the table top [m] is drawn as a warning: the gripper may well be in it.
const LOW_FLANGE = 0.2;
// A joint's name as the panel shows it: without the robot's prefix and "_joint".
const jointLabel = (name) => name.replace(/^panda_/, '').replace(/_joint$/, '').replace(/_/g, ' ');

/**
 * The robot's start joints (graspsim/setups.py: home): every trajectory GraspSim plans and every
 * demo starts there. `joints`: the arm's joints as the URDF has them (name, limits), in cuRobo's
 * order; `home`: [rad] by name; `flange`: flangeInBase of that pose, or null.
 */
export function StartPosePanel({
  joints, home, standard, flange, onChange, onDefault,
}) {
  return (
    <PanelCard
      title="Startpose"
      action={<Button size="small" onClick={onDefault} disabled={standard}>Standard</Button>}
    >
      {!joints.length && (
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <CircularProgress size={16} />
          <Typography variant="body2" color="text.secondary">Roboter wird geladen …</Typography>
        </Box>
      )}
      {joints.map((joint) => {
        const value = home?.[joint.name] ?? 0;
        const [lo, hi] = jointRange(joint).map(toDeg);
        const valid = jointValid(joint, value);
        return (
          <Box key={joint.name} sx={{ display: 'flex', alignItems: 'center', gap: 1.5 }}>
            <Typography variant="body2" sx={{ width: 92, flexShrink: 0 }} noWrap title={joint.name}>
              {jointLabel(joint.name)}
            </Typography>
            <Slider
              size="small"
              min={lo}
              max={hi}
              step={0.5}
              value={Math.min(hi, Math.max(lo, toDeg(value)))}
              onChange={(_e, deg) => onChange(joint.name, toRad(deg))}
              sx={{ flex: 1, minWidth: 0 }}
            />
            <NumberField
              value={toDeg(value)}
              digits={1}
              step={1}
              onCommit={(deg) => onChange(joint.name, toRad(deg))}
              error={!valid}
              inputProps={{ step: 1, min: lo, max: hi, 'aria-label': `${joint.name} [°]` }}
              sx={{ width: 88, flexShrink: 0 }}
            />
          </Box>
        );
      })}
      {joints.some((joint) => !jointValid(joint, home?.[joint.name])) && (
        <Typography variant="caption" color="error">
          Außerhalb der Gelenkgrenzen des URDF – so lässt sich die Aufstellung nicht speichern.
        </Typography>
      )}
      {flange && (
        <Typography
          variant="caption"
          color={flange.position[2] < LOW_FLANGE ? 'warning.main' : 'text.secondary'}
          sx={{ fontVariantNumeric: 'tabular-nums' }}
        >
          {`Flansch bei x ${flange.position[0].toFixed(3)}, y ${flange.position[1].toFixed(3)} m, `}
          {`${flange.position[2].toFixed(3)} m über der Tischplatte · Anfahrachse ${flange.tilt.toFixed(0)}° gegen senkrecht`}
          {flange.position[2] < LOW_FLANGE ? ' – sehr tief: der Greifer kann im Tisch oder in Objekten stecken.' : ''}
        </Typography>
      )}
      <Typography variant="caption" color="text.secondary">
        Gelenkwinkel in Grad. Aus dieser Stellung beginnt jede Bahn, die GraspSim plant, und jede Demo – mit
        Startvarianz um sie herum gestreut. Das Kamerafenster zeigt, was die Kameras von hier aus sehen: am besten so,
        dass sie die Objekte schon am Anfang im Bild haben. Ob die Stellung kollisionsfrei ist, prüft die Seite nicht.
        Nach dem Ändern plant GraspSim die Szenen dieser Aufstellung neu.
      </Typography>
    </PanelCard>
  );
}

// Metres from 0 (none) to what a setup takes (graspsim/setups.py: approach).
export const approachValid = (m) => Number.isFinite(m) && m >= 0 && m <= APPROACH_MAX + 1e-9;
// m/s from 0 (cuRobo's timing) to what a setup takes (graspsim/setups.py: approach_speed).
export const approachSpeedValid = (v) => Number.isFinite(v) && v >= 0 && v <= APPROACH_SPEED_MAX + 1e-9;
// The straight approach a new choice of it starts with [m]
const DEFAULT_APPROACH = 0.05;

const APPROACH_KINDS = {
  direct: 'cuRobo plant eine Bahn direkt zur Griffpose. Die letzten Zentimeter kommen, wie sie kommen – meist '
    + 'schräg, im Median etwa 28° zur Anfahrachse und gut 2 cm seitlich.',
  two_plans: 'GraspSim plant jeden Griff erst zur Vorgreifpose – so weit vor dem Griff auf seiner Anfahrachse – und '
    + 'von dort in einer zweiten Bahn gerade hinein, die Orientierung gehalten. Der Arm bremst an der Vorgreifpose '
    + 'kurz ab. Ein zweiter, schlanker Planer: etwa anderthalbmal so viel GPU-Speicher wie direkt.',
  one_plan: 'Eine Bahn mit cuRobos Griffanfahrt: Orientierung und Achse auf dem letzten Stück gehalten, ohne Halt, '
    + 'im normalen Tempo, ein Planer. Weil cuRobo das nur als Kosten hält, kommen weniger Griffe gerade hinein '
    + '(bei 5 cm etwa 54 % statt 88 %).',
};

export function ApproachPanel({
  approach, mode, speed, onChange,
}) {
  const kind = approach > 0 ? mode : 'direct';
  // The distance a straight approach comes back with after "direct"
  const [last, setLast] = useState(approach > 0 ? approach : DEFAULT_APPROACH);
  const valid = approachValid(approach);
  const speedValid = approachSpeedValid(speed);
  const choose = (value) => {
    if (!value || value === kind) return;
    if (value === 'direct') {
      if (approach > 0) setLast(approach);
      onChange({ approach: 0, approach_mode: 'two_plans', approach_speed: 0 });
    } else {
      onChange({
        approach: approach > 0 ? approach : last,
        approach_mode: value,
        approach_speed: value === 'two_plans' ? speed : 0,
      });
    }
  };
  return (
    <PanelCard title="Anfahrt">
      <ToggleButtonGroup size="small" exclusive fullWidth value={kind} onChange={(_e, value) => choose(value)}>
        <ToggleButton value="direct" sx={{ textTransform: 'none' }}>Direkt</ToggleButton>
        <ToggleButton value="two_plans" sx={{ textTransform: 'none' }}>Zwei Bahnen</ToggleButton>
        <ToggleButton value="one_plan" sx={{ textTransform: 'none' }}>Griffanfahrt</ToggleButton>
      </ToggleButtonGroup>
      <Typography variant="caption" color="text.secondary" component="div">
        {APPROACH_KINDS[kind]}
        {kind !== 'direct' && ' Wege, die mehr als 5 mm von der Achse abweichen oder den Greifer um mehr als 3° drehen, '
          + 'fallen weg.'}
        {' Nach dem Ändern plant GraspSim die Szenen dieser Aufstellung neu.'}
      </Typography>
      {kind !== 'direct' && (
        <NumberField
          label="Gerade Strecke [cm]"
          value={Number.isFinite(approach) ? approach * 100 : 0}
          digits={1}
          step={1}
          // 0 is "Direkt": not taken here, or typing "0.5" would switch to it on the way
          onCommit={(cm) => cm > 0 && onChange({ approach: Math.round(cm * 10) / 1000 })}
          error={!valid}
          inputProps={{ step: 1, min: 0, max: APPROACH_MAX * 100 }}
          helperText={valid
            ? 'So viele Zentimeter vor dem Griff fährt der Greifer gerade entlang seiner Anfahrachse hinein. Ohne '
              + 'gerade Strecke: „Direkt“.'
            : `Mehr als 0 bis ${APPROACH_MAX * 100} cm.`}
        />
      )}
      {kind === 'two_plans' && (
        <NumberField
          label="Tempo hinein [cm/s]"
          value={Number.isFinite(speed) ? speed * 100 : 0}
          digits={1}
          step={1}
          onCommit={(cms) => onChange({ approach_speed: Math.round(cms * 10) / 1000 })}
          error={!speedValid}
          inputProps={{ step: 1, min: 0, max: APPROACH_SPEED_MAX * 100 }}
          helperText={speedValid
            ? 'Mittleres Tempo des Greifers auf der geraden Strecke, wie er in GraspSim und den Demos fährt: die '
              + 'zweite Bahn bekommt auf demselben Weg einen eigenen, weichen Zeitverlauf. Langsamer, wo die '
              + 'Gelenkgrenzen es verlangen – bei 5 cm sind etwa 10 cm/s drin. 0: wie cuRobo plant (bei 5 cm etwa '
              + '4 cm/s). Zum Vergleich: direkt etwa 15 cm/s.'
            : `0 bis ${APPROACH_SPEED_MAX * 100} cm/s.`}
        />
      )}
    </PanelCard>
  );
}

// Whole millimetres within the range a setup takes (graspsim/fingers.py).
export const fingerExtensionValid = (mm) => Number.isInteger(mm) && mm >= FINGER_EXTENSION_MIN && mm <= FINGER_EXTENSION_MAX;

export function GripperPanel({
  fingerAxis, onChange, fingerExtension, onFingerExtension,
}) {
  const valid = fingerExtensionValid(fingerExtension);
  return (
    <PanelCard title="Greifer">
      <ToggleButtonGroup
        size="small"
        exclusive
        fullWidth
        value={fingerAxis}
        onChange={(_e, value) => value && onChange(value)}
      >
        <ToggleButton value="y" sx={{ textTransform: 'none' }}>Finger entlang y</ToggleButton>
        <ToggleButton value="x" sx={{ textTransform: 'none' }}>Finger entlang x</ToggleButton>
      </ToggleButtonGroup>
      <Typography variant="caption" color="text.secondary">
        Entlang welcher Achse des Flanschs (tool0) die Finger schließen. „x“: der Hand-E um 90° um seine
        Anfahrachse gedreht montiert. Die gesampelten Greifposen bleiben, wie sie sind – GraspSim plant den Flansch
        entsprechend gedreht, seine Kollisionssphären drehen mit, und der TCP dreht mit dem Greifer: y bleibt die
        Schließrichtung. Nach dem Ändern plant GraspSim die Szenen dieser Aufstellung neu.
      </Typography>
      <NumberField
        label="Fingerverlängerung [mm]"
        value={Number.isFinite(fingerExtension) ? fingerExtension : 0}
        digits={0}
        step={5}
        onCommit={(mm) => onFingerExtension(Math.round(mm))}
        error={!valid}
        inputProps={{ step: 5, min: FINGER_EXTENSION_MIN, max: FINGER_EXTENSION_MAX }}
        helperText={valid
          ? `Eine Greifer-Variante: die Finger des Hand-E um so viel länger (${FINGER_EXTENSION_MIN} bis `
            + `${FINGER_EXTENSION_MAX} mm), gestreckt, wo sie aus dem Gehäuse ragen. GraspSim und die Demo-Aufnahme (Sim) `
            + 'strecken sie in Isaac Sim (samt Kollidern), cuRobos Kollisionssphären und den TCP zwischen den Fingern '
            + 'mit. Griffe dafür sampelt der GraspSampler mit derselben Fingerverlängerung – ohne sie nimmt GraspSim '
            + 'die des normalen Hand-E.'
          : `Ganze Millimeter von ${FINGER_EXTENSION_MIN} bis ${FINGER_EXTENSION_MAX}.`}
      />
    </PanelCard>
  );
}

export function ResultPanel({
  table, shift, objects, robotLabel,
}) {
  const rows = table ? [
    ['Tisch', `${pair([table.max[0] - table.min[0], table.max[1] - table.min[1]], 2)} m`],
    ['Roboterbasis', `0, 0, ${meters(table.max[2])} (Tischhöhe)`],
    ['Szene verschoben', `${pair(shift)} m`],
    ['Objekte', String(objects)],
  ] : [];
  return (
    <PanelCard title="Ergebnis">
      {rows.map(([label, value]) => (
        <Box key={label} sx={{ display: 'flex', gap: 1 }}>
          <Typography variant="body2" color="text.secondary" sx={{ width: 120, flexShrink: 0 }}>{label}</Typography>
          <Typography variant="body2" sx={{ fontVariantNumeric: 'tabular-nums' }}>{value}</Typography>
        </Box>
      ))}
      <Typography variant="caption" color="text.secondary">
        {robotLabel} steht immer bei x = 0, y = 0 auf der Tischplatte; Tisch und Objekte werden verschoben. Die
        Einstellung gilt relativ zu den Tischkanten – ein anderer Tisch, größer, kleiner oder höher, wird genauso
        platziert, die Höhe der Basis folgt der Tischplatte.
      </Typography>
    </PanelCard>
  );
}
