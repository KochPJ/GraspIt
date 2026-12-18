import React, { memo, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  Checkbox,
  Chip,
  FormControlLabel,
  IconButton,
  Slider,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddCircleOutlineIcon from '@mui/icons-material/AddCircleOutline';
import ContentCopyIcon from '@mui/icons-material/ContentCopy';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import VisibilityIcon from '@mui/icons-material/Visibility';
import VisibilityOffIcon from '@mui/icons-material/VisibilityOff';
import { FAST_KERNEL_PAIRS } from '../../lib/spheres';
import { jointRange } from '../../lib/urdf';

// The side panels of the sphere editor (SphereEditorDialog.jsx).

const mono = { fontFamily: 'ui-monospace, SFMono-Regular, Menlo, monospace', fontSize: 12 };
const mm = (meters) => `${(meters * 1000).toFixed(1)} mm`;
const coordinate = (value) => `${value < 0 ? '' : ' '}${value.toFixed(4)}`;

export function PanelCard({ title, action, children }) {
  return (
    <Card sx={{ flexShrink: 0 }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, px: 1.5, pt: 1.25, pb: 0.5 }}>
        <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>{title}</Typography>
        {action}
      </Box>
      <Box sx={{ px: 1.5, pb: 1.5, display: 'flex', flexDirection: 'column', gap: 1 }}>{children}</Box>
    </Card>
  );
}

// ---- links and their spheres -------------------------------------------------------------------

function LinkRow({ link, active, hidden, onActivate, onToggle }) {
  let note = null;
  if (!link.inRobot) note = { label: 'nicht im URDF', title: 'Das Glied gibt es im URDF dieser Config nicht – seine Sphären werden unverändert gespeichert, aber nicht gezeigt.' };
  else if (link.replaced) note = { label: 'extra', title: 'Steht in extra_collision_spheres: cuRobo ersetzt diese Sphären beim Laden durch Platzhalter.' };
  else if (!link.inCollision) note = { label: 'ignoriert', title: 'Nicht in collision_link_names: cuRobo lässt diese Sphären weg.' };
  else if (link.missing) note = { label: 'fehlt', title: 'In collision_link_names, aber ohne Eintrag in collision_spheres: cuRobo bricht beim Laden ab (KeyError).' };
  return (
    <Box
      onClick={onActivate}
      sx={{
        display: 'flex', alignItems: 'center', gap: 1, px: 0.75, py: 0.25, borderRadius: 1, cursor: 'pointer',
        bgcolor: active ? 'action.selected' : 'transparent', '&:hover': { bgcolor: active ? 'action.selected' : 'action.hover' },
      }}
    >
      <Box sx={{ width: 10, height: 10, borderRadius: '50%', bgcolor: link.color, flexShrink: 0 }} />
      <Typography variant="body2" noWrap sx={{ flex: 1, fontWeight: active ? 600 : 400 }}>{link.name}</Typography>
      {note && (
        <Tooltip title={note.title}>
          <Chip size="small" variant="outlined" label={note.label} sx={{ height: 18, fontSize: 11 }} />
        </Tooltip>
      )}
      <Typography variant="caption" color="text.secondary" sx={{ fontVariantNumeric: 'tabular-nums', minWidth: 22, textAlign: 'right' }}>
        {link.count}
      </Typography>
      <IconButton
        size="small"
        onClick={(e) => { e.stopPropagation(); onToggle(); }}
        disabled={!link.inRobot}
        sx={{ p: 0.25 }}
      >
        {hidden ? <VisibilityOffIcon sx={{ fontSize: 16 }} /> : <VisibilityIcon sx={{ fontSize: 16 }} />}
      </IconButton>
    </Box>
  );
}

/**
 * Every link with spheres or in collision_link_names - colour, number of spheres, shown or not -
 * and the spheres of the active one. Clicking a link makes it the active one (its frame shows in
 * the view, new spheres go there), clicking a sphere selects it.
 */
export const LinkPanel = memo(({
  links, activeLink, hidden, spheres, selection, colliding, onActivate, onToggle, onShowAll,
  onSelect, onAdd,
}) => {
  const active = links.find((l) => l.name === activeLink);
  return (
    <>
      <PanelCard
        title="Glieder"
        action={hidden.size > 0 && <Button size="small" onClick={onShowAll} sx={{ py: 0 }}>Alle zeigen</Button>}
      >
        <Box sx={{ maxHeight: 230, overflow: 'auto', mx: -0.75 }}>
          {links.map((link) => (
            <LinkRow
              key={link.name}
              link={link}
              active={link.name === activeLink}
              hidden={hidden.has(link.name)}
              onActivate={() => onActivate(link.name)}
              onToggle={() => onToggle(link.name)}
            />
          ))}
        </Box>
      </PanelCard>
      <PanelCard
        title={active ? `Sphären von ${active.name}` : 'Sphären'}
        action={(
          <Tooltip title="Neue Sphäre in der Mitte des Glieds (oder: Doppelklick auf den Roboter)">
            <span>
              <Button size="small" startIcon={<AddCircleOutlineIcon />} disabled={!active?.inRobot} onClick={onAdd} sx={{ py: 0 }}>
                Neu
              </Button>
            </span>
          </Tooltip>
        )}
      >
        {!active && <Typography variant="caption" color="text.secondary">Ein Glied wählen – in der Liste oder im Bild.</Typography>}
        {active && !spheres.length && (
          <Typography variant="caption" color="text.secondary">Noch keine Sphären.</Typography>
        )}
        {active && spheres.length > 0 && (
          <Box sx={{ maxHeight: 260, overflow: 'auto', mx: -0.75 }}>
            {spheres.map((sphere, index) => {
              const selected = selection?.link === active.name && selection.index === index;
              return (
                <Box
                  // eslint-disable-next-line react/no-array-index-key
                  key={index}
                  onClick={() => onSelect(active.name, index)}
                  sx={{
                    ...mono, display: 'flex', gap: 1, px: 0.75, py: 0.2, borderRadius: 1, cursor: 'pointer', whiteSpace: 'pre',
                    bgcolor: selected ? 'rgba(250, 176, 5, 0.25)' : 'transparent',
                    '&:hover': { bgcolor: selected ? 'rgba(250, 176, 5, 0.3)' : 'action.hover' },
                    color: colliding.has(`${active.name}\n${index}`) ? 'error.main' : 'text.primary',
                  }}
                >
                  <span style={{ color: '#868E96', minWidth: 28 }}>#{index}</span>
                  <span style={{ flex: 1 }}>{sphere.center.map(coordinate).join(' ')}</span>
                  <span>r {sphere.radius.toFixed(4)}</span>
                </Box>
              );
            })}
          </Box>
        )}
      </PanelCard>
    </>
  );
});

// ---- the selected sphere -----------------------------------------------------------------------

// A number typed in: changes as it is typed (each change one step back with the next ones, see
// useSphereEdits), shown from the sphere again once the field is left.
function NumberField({ label, value, onChange, step = 0.001 }) {
  const [draft, setDraft] = useState(null);
  const shown = String(Number(value.toFixed(6)));
  return (
    <TextField
      size="small"
      type="number"
      label={label}
      value={draft ?? shown}
      onFocus={() => setDraft(shown)}
      onBlur={() => setDraft(null)}
      onChange={(e) => {
        setDraft(e.target.value);
        const number = parseFloat(e.target.value);
        if (Number.isFinite(number)) onChange(number);
      }}
      inputProps={{ step }}
      InputLabelProps={{ shrink: true }}
    />
  );
}

// The radius slider runs logarithmically: from finger pads of 2 mm to links of 25 cm.
const R_MIN = 0.002;
const R_MAX = 0.25;
const toSlider = (r) => (100 * Math.log(Math.min(R_MAX, Math.max(R_MIN, r)) / R_MIN)) / Math.log(R_MAX / R_MIN);
const fromSlider = (v) => Math.round(R_MIN * (R_MAX / R_MIN) ** (v / 100) * 1e4) / 1e4;

export function SelectedSpherePanel({
  selection, sphere, live, color, buffer, onChange, onDuplicate, onDelete,
}) {
  if (!sphere) {
    return (
      <PanelCard title="Ausgewählte Sphäre">
        <Typography variant="caption" color="text.secondary">
          Eine Sphäre anklicken – im Bild oder in der Liste. Doppelklick auf den Roboter setzt eine neue Sphäre an die
          Stelle, so tief wie ihr Radius unter die Oberfläche.
        </Typography>
      </PanelCard>
    );
  }
  const center = live ?? sphere.center;
  const setCenter = (axis, value) => onChange({ center: center.map((c, i) => (i === axis ? value : c)) }, `center${axis}`);
  return (
    <PanelCard
      title="Ausgewählte Sphäre"
      action={(
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75 }}>
          <Box sx={{ width: 10, height: 10, borderRadius: '50%', bgcolor: color }} />
          <Typography variant="caption" sx={{ fontWeight: 600 }}>{selection.link} #{selection.index}</Typography>
        </Box>
      )}
    >
      <Typography variant="caption" color="text.secondary">Mittelpunkt im Koordinatensystem des Glieds [m]</Typography>
      <Box sx={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: 1 }}>
        {['x', 'y', 'z'].map((axis, i) => (
          <NumberField key={axis} label={axis} value={center[i]} onChange={(v) => setCenter(i, v)} />
        ))}
      </Box>
      <Box sx={{ display: 'grid', gridTemplateColumns: '1fr 1.4fr', gap: 1.5, alignItems: 'center' }}>
        <NumberField label="Radius [m]" value={sphere.radius} onChange={(v) => onChange({ radius: v }, 'radius')} />
        <Slider
          size="small"
          min={0}
          max={100}
          step={0.1}
          value={toSlider(sphere.radius)}
          scale={fromSlider}
          valueLabelDisplay="auto"
          valueLabelFormat={(r) => mm(r)}
          onChange={(_e, v) => onChange({ radius: fromSlider(v) }, 'radius')}
        />
      </Box>
      {buffer !== 0 && (
        <Typography variant="caption" color="text.secondary">
          Für die Welt-Kollision rechnet cuRobo {mm(buffer)} collision_sphere_buffer dazu: {mm(sphere.radius + buffer)}.
        </Typography>
      )}
      <Box sx={{ display: 'flex', gap: 1 }}>
        <Tooltip title="Strg+D">
          <Button size="small" variant="outlined" startIcon={<ContentCopyIcon />} onClick={onDuplicate}>Duplizieren</Button>
        </Tooltip>
        <Tooltip title="Entf">
          <Button size="small" variant="outlined" color="error" startIcon={<DeleteOutlineIcon />} onClick={onDelete}>Löschen</Button>
        </Tooltip>
      </Box>
    </PanelCard>
  );
}

// ---- joints ------------------------------------------------------------------------------------

const jointValue = (joint, value) => (joint.type === 'prismatic'
  ? `${value.toFixed(3)} m`
  : `${value.toFixed(2)} rad · ${Math.round((value * 180) / Math.PI)}°`);

/** The robot's pose: one slider per driven joint (mimic joints follow theirs). */
export const JointPanel = memo(({
  joints, values, locked, onChange, onRetract, onZero,
}) => (
  <PanelCard
    title="Gelenke"
    action={(
      <Box sx={{ display: 'flex', gap: 0.5 }}>
        <Tooltip title="retract_config aus cspace (und lock_joints) – die Pose, in der cuRobo startet">
          <Button size="small" onClick={onRetract} sx={{ py: 0 }}>Retract</Button>
        </Tooltip>
        <Button size="small" onClick={onZero} sx={{ py: 0 }}>Null</Button>
      </Box>
    )}
  >
    {!joints.length && <Typography variant="caption" color="text.secondary">Keine beweglichen Gelenke.</Typography>}
    {joints.map((joint) => {
      const [lo, hi] = jointRange(joint);
      const value = values[joint.name] ?? 0;
      return (
        <Box key={joint.name}>
          <Box sx={{ display: 'flex', justifyContent: 'space-between', gap: 1 }}>
            <Typography variant="caption" noWrap>
              {joint.name}
              {joint.name in locked && <Typography component="span" variant="caption" color="text.secondary"> · lock_joints</Typography>}
            </Typography>
            <Typography variant="caption" color="text.secondary" sx={{ fontVariantNumeric: 'tabular-nums', whiteSpace: 'nowrap' }}>
              {jointValue(joint, value)}
            </Typography>
          </Box>
          <Slider
            size="small"
            min={lo}
            max={hi}
            step={(hi - lo) / 1000}
            value={value}
            onChange={(_e, v) => onChange(joint.name, v)}
            sx={{ py: 0.75 }}
          />
        </Box>
      );
    })}
  </PanelCard>
));

// ---- self collision ----------------------------------------------------------------------------

/**
 * cuRobo's self-collision check in the pose shown: the sphere pairs that overlap, deepest first,
 * and what in the config would trip cuRobo up before it ever checks.
 */
export function CollisionPanel({
  enabled, onEnabledChange, hits, pairs, problems, onSelect,
}) {
  const shown = hits.slice(0, 50);
  return (
    <PanelCard
      title="Eigenkollision (wie cuRobo)"
      action={(
        <FormControlLabel
          sx={{ mr: 0 }}
          control={<Checkbox size="small" checked={enabled} onChange={(e) => onEnabledChange(e.target.checked)} sx={{ p: 0.25 }} />}
          label={<Typography variant="caption">prüfen</Typography>}
        />
      )}
    >
      {enabled && (hits.length ? (
        <>
          <Typography variant="body2" color="error.main">
            {hits.length === 1 ? 'Ein Sphärenpaar überschneidet sich' : `${hits.length} Sphärenpaare überschneiden sich`} in dieser Pose:
          </Typography>
          <Box sx={{ maxHeight: 180, overflow: 'auto', mx: -0.75 }}>
            {shown.map(({ a, b, depth }) => (
              <Box
                key={`${a.link}${a.index}${b.link}${b.index}`}
                onClick={() => onSelect(a.link, a.index)}
                sx={{
                  ...mono, display: 'flex', gap: 1, px: 0.75, py: 0.2, borderRadius: 1, cursor: 'pointer', '&:hover': { bgcolor: 'action.hover' },
                }}
              >
                <span style={{ flex: 1, overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>
                  {a.link} #{a.index} ↔ {b.link} #{b.index}
                </span>
                <span>{mm(depth)}</span>
              </Box>
            ))}
          </Box>
          {hits.length > shown.length && (
            <Typography variant="caption" color="text.secondary">… und {hits.length - shown.length} weitere</Typography>
          )}
        </>
      ) : (
        <Typography variant="body2" color="success.main">Keine Eigenkollision in dieser Pose.</Typography>
      ))}
      <Typography variant="caption" color="text.secondary">
        Geprüft werden Sphären verschiedener Glieder aus collision_link_names, außer den Paaren aus self_collision_ignore;
        Abstand ab dem es zählt: beide Radien plus self_collision_buffer. cuRobo prüft so {pairs.toLocaleString('de-DE')} Sphärenpaare.
      </Typography>
      {pairs > FAST_KERNEL_PAIRS && (
        <Alert severity="warning" sx={{ py: 0 }}>
          Mehr als {FAST_KERNEL_PAIRS.toLocaleString('de-DE')} Paare: cuRobo nimmt dafür seinen langsameren Kernel.
        </Alert>
      )}
      {problems.map((problem) => <Alert key={problem} severity="warning" sx={{ py: 0 }}>{problem}</Alert>)}
    </PanelCard>
  );
}

// ---- display -----------------------------------------------------------------------------------

export function DisplayPanel({ display, onChange, buffer }) {
  return (
    <PanelCard title="Anzeige">
      <Box>
        <Typography variant="caption">Roboter-Deckkraft</Typography>
        <Slider
          size="small"
          min={0.1}
          max={1}
          step={0.05}
          value={display.robotOpacity}
          onChange={(_e, v) => onChange({ robotOpacity: v })}
          sx={{ py: 0.75 }}
        />
      </Box>
      <Box>
        <Typography variant="caption">Sphären-Deckkraft</Typography>
        <Slider
          size="small"
          min={0.1}
          max={1}
          step={0.05}
          value={display.sphereOpacity}
          onChange={(_e, v) => onChange({ sphereOpacity: v })}
          sx={{ py: 0.75 }}
        />
      </Box>
      <FormControlLabel
        control={<Checkbox size="small" checked={display.frames} onChange={(e) => onChange({ frames: e.target.checked })} />}
        label={<Typography variant="body2">Koordinatensysteme aller Glieder</Typography>}
      />
      {buffer && (
        <Tooltip title="collision_sphere_buffer: um so viel vergrößert cuRobo jede Sphäre für die Kollision mit der Welt">
          <FormControlLabel
            control={<Checkbox size="small" checked={display.buffer} onChange={(e) => onChange({ buffer: e.target.checked })} />}
            label={<Typography variant="body2">Mit collision_sphere_buffer zeigen ({buffer})</Typography>}
          />
        </Tooltip>
      )}
    </PanelCard>
  );
}
