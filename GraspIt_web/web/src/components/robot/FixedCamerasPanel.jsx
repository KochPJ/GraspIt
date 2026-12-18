import React from 'react';
import {
  Box, Button, IconButton, MenuItem, Slider, TextField, Tooltip, Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import CenterFocusStrongIcon from '@mui/icons-material/CenterFocusStrong';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import InsertDriveFileOutlinedIcon from '@mui/icons-material/InsertDriveFileOutlined';
import {
  AIM_POINT, MAX_FIXED_CAMERAS, POSE_FRAMES, SCATTER_ANGLE_MAX, SCATTER_POSITION_MAX, aimAt,
  filePose, fixedAngles, fixedOrientation, lensText, samePose,
} from '../../lib/fixedCamera';
import { PanelCard } from '../spheres/SpherePanels';
import { NumberField } from './SetupPanels';

// The position's sliders [m] from the robot's origin along the world's axes, and the angles' [deg]
const POSITION_RANGE = { x: [-2, 2], y: [-2, 2], z: [0, 2.5] };
const ANGLES = [
  { key: 'pan', label: 'Schwenk', range: [-180, 180], help: 'Blickrichtung von +x nach +y' },
  { key: 'tilt', label: 'Neigung', range: [-90, 90], help: 'nach unten, 90° senkrecht' },
  { key: 'roll', label: 'Rollen', range: [-180, 180], help: 'um die Blickachse, 0° Bild aufrecht' },
];

// A label, a slider and a number field in a row.
function ValueRow({
  label, help, value, range, step, digits, unit, onChange,
}) {
  const [lo, hi] = range;
  return (
    <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.25 }}>
      <Tooltip title={help || ''} placement="left">
        <Typography variant="body2" sx={{ width: 64, flexShrink: 0 }} noWrap>{label}</Typography>
      </Tooltip>
      <Slider
        size="small"
        min={lo}
        max={hi}
        step={step}
        value={Math.min(hi, Math.max(lo, value))}
        onChange={(_e, v) => onChange(v)}
        sx={{ flex: 1, minWidth: 0 }}
      />
      <NumberField
        value={value}
        digits={digits}
        step={step}
        onCommit={onChange}
        inputProps={{ step, 'aria-label': `${label} [${unit}]` }}
        InputProps={{ endAdornment: <Typography variant="caption" color="text.secondary">{unit}</Typography> }}
        sx={{ width: 96, flexShrink: 0 }}
      />
    </Box>
  );
}

// "· mit kalibrierter Pose (base (UR-Steuerung …))" - where a camera file has its pose next to the robot.
const poseText = (info) => (info?.fixed_pose
  ? ` · mit kalibrierter Pose (${POSE_FRAMES[info.fixed_pose.frame]?.split(' – ')[0] || info.fixed_pose.frame})` : '');

// One fixed camera: name, file, pose, scatter. A file with a calibrated pose (fixed_pose) brings it
// along when it is picked, turned by the robot's yaw into the setup's frame.
function FixedCameraCard({
  camera, files, problem, yaw, onChange, onRemove,
}) {
  const angles = fixedAngles(camera.orientation_xyzw);
  const setAngle = (key, value) => onChange({ orientation_xyzw: fixedOrientation({ ...angles, [key]: value }) });
  const setPosition = (i, value) => onChange({ position: camera.position.map((v, j) => (j === i ? value : v)) });
  const scatter = { position: 0, angle: 0, ...camera.scatter };
  const file = files.find((f) => f.file === camera.file);
  const aim = () => {
    const aimed = aimAt(camera.position, AIM_POINT);
    if (aimed) onChange({ orientation_xyzw: fixedOrientation({ ...aimed, roll: 0 }) });
  };
  const listed = file || !camera.file ? files : [...files, { file: camera.file }];
  // The file's calibrated pose as the setup has it, at the robot's yaw now
  const ownPose = filePose(file?.info, yaw);
  const pickFile = (name) => {
    const picked = files.find((f) => f.file === name);
    onChange({ file: name, ...filePose(picked?.info, yaw) });
  };

  return (
    <Box sx={{
      display: 'flex', flexDirection: 'column', gap: 0.75, p: 1, border: 1, borderColor: problem ? 'error.main' : 'divider', borderRadius: 1,
    }}
    >
      <Box sx={{ display: 'flex', gap: 1, alignItems: 'flex-start' }}>
        <Tooltip title="Ihr Name in der Aufstellung und in der Episoden-Ansicht">
          <TextField
            size="small"
            label="Name"
            value={camera.name}
            onChange={(e) => onChange({ name: e.target.value.trim() })}
            sx={{ width: 120, flexShrink: 0 }}
          />
        </Tooltip>
        <Tooltip title="Die Kameradatei in cameras/: ihre Intrinsics – und hat sie eine kalibrierte Pose neben dem Roboter (fixed_pose), stellt das Auswählen die Kamera dorthin. Ihr hand_eye zählt hier nicht.">
          <TextField
            select
            size="small"
            label="Kameradatei"
            value={camera.file}
            onChange={(e) => pickFile(e.target.value)}
            SelectProps={{ renderValue: (value) => value }}
            sx={{ flex: 1, minWidth: 0 }}
          >
            {listed.map((f) => (
              <MenuItem key={f.file} value={f.file} disabled={!f.info}>
                <Box sx={{ display: 'flex', flexDirection: 'column', minWidth: 0 }}>
                  <span>{f.file}</span>
                  <Typography variant="caption" color={f.info ? 'text.secondary' : 'error'}>
                    {f.info ? `${lensText(f.info)}${poseText(f.info)}` : (f.error || 'gibt es nicht in cameras/')}
                  </Typography>
                </Box>
              </MenuItem>
            ))}
          </TextField>
        </Tooltip>
        <Tooltip title="Diese feste Kamera entfernen">
          <IconButton size="small" onClick={onRemove} sx={{ mt: 0.5 }}><DeleteOutlineIcon fontSize="small" /></IconButton>
        </Tooltip>
      </Box>
      {file?.info && <Typography variant="caption" color="text.secondary">{lensText(file.info)}{poseText(file.info)}</Typography>}

      <Typography variant="caption" color="text.secondary">Position ab Roboterursprung, in Weltachsen (+x, +y wie eingezeichnet)</Typography>
      {['x', 'y', 'z'].map((axis, i) => (
        <ValueRow
          key={axis}
          label={axis}
          value={camera.position[i]}
          range={POSITION_RANGE[axis]}
          step={0.01}
          digits={3}
          unit="m"
          onChange={(v) => setPosition(i, v)}
        />
      ))}
      <Box sx={{ display: 'flex', alignItems: 'center' }}>
        <Typography variant="caption" color="text.secondary" sx={{ flex: 1 }}>Ausrichtung</Typography>
        {ownPose && (
          <Tooltip title={samePose(camera, ownPose)
            ? `Steht dort, wo die kalibrierte Pose aus ${camera.file} sie hinstellt`
            : `Position und Ausrichtung wieder aus der kalibrierten Pose in ${camera.file}, mit der eingestellten Roboterdrehung (${+Number(yaw).toFixed(1)}°)`}
          >
            <span>
              <Button
                size="small"
                startIcon={<InsertDriveFileOutlinedIcon />}
                onClick={() => onChange(ownPose)}
                disabled={samePose(camera, ownPose)}
                sx={{ textTransform: 'none' }}
              >
                Pose aus Datei
              </Button>
            </span>
          </Tooltip>
        )}
        <Tooltip title={`Schwenk und Neigung so, dass sie auf den Punkt (${AIM_POINT.join(', ')}) m ab Roboterursprung in Weltachsen blickt – auf der Tischplatte; Rollen 0°`}>
          <Button size="small" startIcon={<CenterFocusStrongIcon />} onClick={aim} sx={{ textTransform: 'none' }}>
            Auf Arbeitsbereich
          </Button>
        </Tooltip>
      </Box>
      {ANGLES.map(({
        key, label, range, help,
      }) => (
        <ValueRow
          key={key}
          label={label}
          help={help}
          value={angles[key]}
          range={range}
          step={0.5}
          digits={1}
          unit="°"
          onChange={(v) => setAngle(key, v)}
        />
      ))}

      <Typography variant="caption" color="text.secondary">Streuung je Szene (zufällig, gleich bei gleichem Seed)</Typography>
      <ValueRow
        label="Position ±"
        help="Je Szene um bis zu so viel verschoben, in eine zufällige Richtung"
        value={scatter.position * 100}
        range={[0, SCATTER_POSITION_MAX * 100]}
        step={0.5}
        digits={1}
        unit="cm"
        onChange={(v) => onChange({ scatter: { ...scatter, position: v / 100 } })}
      />
      <ValueRow
        label="Winkel ±"
        help="Je Szene um bis zu so viel gedreht, um eine zufällige Achse"
        value={scatter.angle}
        range={[0, SCATTER_ANGLE_MAX]}
        step={0.5}
        digits={1}
        unit="°"
        onChange={(v) => onChange({ scatter: { ...scatter, angle: v } })}
      />
      {problem && <Typography variant="caption" color="error">{problem}</Typography>}
    </Box>
  );
}

/**
 * The fixed cameras of a setup (graspsim/setups.py: fixed_cameras): cameras standing still next to
 * the robot - perhaps only in the simulation for now. Each one has a name, the lens of a file in
 * cameras/, its pose from the robot's origin along the world's axes and a scatter per scene.
 * `cameras`: the draft's, `files`: the camera files (getCameras), `problems`: what is wrong with each
 * one (fixedCamera.js: fixedCameraProblems), `yaw`: the robot's [deg] - a camera file's calibrated
 * pose is turned by it (fixedCamera.js: filePose) -, onAdd() adds one, onChange(i, patch), onRemove(i).
 */
export default function FixedCamerasPanel({
  cameras, files, problems, yaw, onAdd, onChange, onRemove,
}) {
  const full = cameras.length >= MAX_FIXED_CAMERAS;
  return (
    <PanelCard
      title="Feste Kameras"
      action={(
        <Tooltip title={full ? `Höchstens ${MAX_FIXED_CAMERAS}` : 'Eine feste Kamera hinzufügen – gegenüber dem Roboter, auf den Arbeitsbereich gerichtet'}>
          <span>
            <IconButton size="small" onClick={onAdd} disabled={full || !files.some((f) => f.info)}>
              <AddIcon fontSize="small" />
            </IconButton>
          </span>
        </Tooltip>
      )}
    >
      <Typography variant="caption" color="text.secondary">
        Kameras, die fest neben dem Roboter stehen – auch solche, die es am echten Roboter (noch) nicht gibt. Ihre Lage
        gilt ab dem Roboterursprung (base_link auf der Tischplatte), aber in Weltachsen: Sie wandert mit dem Roboter, auf
        welchem Tisch er auch steht, dreht sich aber nicht mit, wenn er anders schaut. Je Szene wird sie zufällig um bis
        zur Streuung verschoben und gedreht. Eine kalibrierte Kamera bringt ihre Pose in ihrer Kameradatei mit
        (fixed_pose): Beim Auswählen der Datei steht sie dort. Ohne eine stellen die Regler sie hin.
      </Typography>
      {!cameras.length && (
        <Typography variant="body2" color="text.secondary">Keine feste Kamera.</Typography>
      )}
      {cameras.map((camera, i) => (
        <FixedCameraCard
          // By place: the name is edited in it
          // eslint-disable-next-line react/no-array-index-key
          key={i}
          camera={camera}
          files={files}
          problem={problems[i]}
          yaw={yaw}
          onChange={(patch) => onChange(i, patch)}
          onRemove={() => onRemove(i)}
        />
      ))}
      <Typography variant="caption" color="text.secondary">
        Violett in der Ansicht, mit Namen und – blass – der Kugel ihrer Streuung; ihr Bild im Kamerafenster ohne
        Streuung. GraspSim plant nicht um sie herum und plant wegen ihnen nicht neu – die Demo-Aufnahme (Sim) nimmt mit ihnen
        auf (Option „Kameras der Aufstellung“), nach den Kameras an der Hand. Ihre Pose steht in den
        Episoden unter /tf_static.
      </Typography>
    </PanelCard>
  );
}
