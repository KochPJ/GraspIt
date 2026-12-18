import React, { useEffect, useMemo, useState } from 'react';
import {
  Box,
  Button,
  Checkbox,
  Chip,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  Divider,
  IconButton,
  List,
  ListItem,
  ListItemIcon,
  ListItemText,
  MenuItem,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import ArrowDownwardIcon from '@mui/icons-material/ArrowDownward';
import ArrowUpwardIcon from '@mui/icons-material/ArrowUpward';
import DeleteIcon from '@mui/icons-material/Delete';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import { getCurrentPose } from '../api/dataAcquis';
import GraspRunSection from './GraspRunSection';

// Keep in sync with GRIPPER_ACTIONS in api_server.py.
const GRIPPER_ACTIONS = [
  { value: 'none', label: 'None' },
  { value: 'pick', label: 'Pick (close)' },
  { value: 'place', label: 'Place (open)' },
];

const EMPTY_WAYPOINT = {
  x_mm: 0, y_mm: 0, z_mm: 0, rx_rad: 0, ry_rad: 0, rz_rad: 0, label: '', gripper: 'none',
};

export default function TaskEditorDialog({
  open,
  mode,
  initialName,
  initialTopics,
  initialStageLabels,
  initialWaypoints,
  // Predefined grasp poses: offered only with the calibration tab's backend (features.calib).
  // graspEnabled off: the task's grasp_run is left as it is (onSave gets undefined).
  graspEnabled = false,
  initialGraspRun = null,
  availableTopics,
  onClose,
  onSave,
}) {
  const [name, setName] = useState('');
  const [topics, setTopics] = useState([]);
  const [stageLabels, setStageLabels] = useState([]);
  const [newLabel, setNewLabel] = useState('');
  const [filter, setFilter] = useState('');
  const [waypoints, setWaypoints] = useState([]);
  const [newWaypoint, setNewWaypoint] = useState(EMPTY_WAYPOINT);
  const [fillingPose, setFillingPose] = useState(false);
  const [fillError, setFillError] = useState('');
  const [grasp, setGrasp] = useState({ valid: true, graspRun: null });

  // Re-seed local editing state whenever the dialog is (re)opened, rather than on
  // every prop change, so edits aren't clobbered mid-edit by an unrelated re-render.
  useEffect(() => {
    if (!open) return;
    setName(initialName || '');
    if (mode === 'create') {
      setTopics((initialTopics && initialTopics.length ? initialTopics : availableTopics.filter((t) => t.default).map((t) => t.name)));
    } else {
      setTopics(initialTopics || []);
    }
    setStageLabels(initialStageLabels || []);
    // Older tasks.json entries predate the gripper field — default them to 'none'
    // rather than leaving it undefined so the select below always has a value.
    setWaypoints((initialWaypoints || []).map((wp) => ({ gripper: 'none', ...wp })));
    setNewWaypoint(EMPTY_WAYPOINT);
    setNewLabel('');
    setFilter('');
    setFillError('');
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  const selectedSet = new Set(topics);
  const sortedTopics = useMemo(
    () => [...availableTopics].sort((a, b) => a.name.localeCompare(b.name)),
    [availableTopics],
  );
  const needle = filter.trim().toLowerCase();
  const displayTopics = needle
    ? sortedTopics.filter((t) => t.name.toLowerCase().includes(needle))
    : sortedTopics;

  const toggleTopic = (topicName) => {
    setTopics((prev) =>
      prev.includes(topicName) ? prev.filter((t) => t !== topicName) : [...prev, topicName]);
  };

  const addLabel = () => {
    const value = newLabel.trim();
    if (!value || stageLabels.includes(value)) {
      setNewLabel('');
      return;
    }
    setStageLabels([...stageLabels, value]);
    setNewLabel('');
  };

  const removeLabel = (label) => {
    setStageLabels(stageLabels.filter((l) => l !== label));
  };

  const setNewWaypointField = (field) => (e) => {
    setNewWaypoint((prev) => ({ ...prev, [field]: e.target.value }));
  };

  const addWaypoint = () => {
    const parsed = {
      x_mm: parseFloat(newWaypoint.x_mm) || 0,
      y_mm: parseFloat(newWaypoint.y_mm) || 0,
      z_mm: parseFloat(newWaypoint.z_mm) || 0,
      rx_rad: parseFloat(newWaypoint.rx_rad) || 0,
      ry_rad: parseFloat(newWaypoint.ry_rad) || 0,
      rz_rad: parseFloat(newWaypoint.rz_rad) || 0,
      label: (newWaypoint.label || '').trim() || null,
      gripper: newWaypoint.gripper || 'none',
    };
    setWaypoints([...waypoints, parsed]);
    setNewWaypoint(EMPTY_WAYPOINT);
  };

  const fillWithCurrentPose = async () => {
    setFillingPose(true);
    setFillError('');
    try {
      const pose = await getCurrentPose();
      const p = pose.pendant_equivalent;
      setNewWaypoint((prev) => ({
        ...prev,
        x_mm: p.x_mm.toFixed(1),
        y_mm: p.y_mm.toFixed(1),
        z_mm: p.z_mm.toFixed(1),
        rx_rad: p.rx_rad.toFixed(4),
        ry_rad: p.ry_rad.toFixed(4),
        rz_rad: p.rz_rad.toFixed(4),
      }));
    } catch (e) {
      setFillError(e?.response?.data?.detail || 'Failed to read current robot pose');
    } finally {
      setFillingPose(false);
    }
  };

  const removeWaypoint = (index) => {
    setWaypoints(waypoints.filter((_, i) => i !== index));
  };

  const setWaypointGripper = (index, gripper) => {
    setWaypoints(waypoints.map((wp, i) => (i === index ? { ...wp, gripper } : wp)));
  };

  const moveWaypoint = (index, direction) => {
    const target = index + direction;
    if (target < 0 || target >= waypoints.length) return;
    const next = [...waypoints];
    [next[index], next[target]] = [next[target], next[index]];
    setWaypoints(next);
  };

  const canSave = name.trim().length > 0 && (!graspEnabled || grasp.valid);

  const handleSave = () => {
    if (!canSave) return;
    onSave(name.trim(), topics, stageLabels, waypoints, graspEnabled ? grasp.graspRun : undefined);
  };

  return (
    <Dialog open={open} onClose={onClose} maxWidth="sm" fullWidth>
      <DialogTitle>{mode === 'edit' ? `Edit task '${initialName}'` : 'Create new task'}</DialogTitle>
      <DialogContent dividers sx={{ display: 'flex', flexDirection: 'column', gap: 2 }}>
        <TextField
          label="Task name"
          size="small"
          fullWidth
          autoFocus={mode === 'create'}
          disabled={mode === 'edit'}
          value={name}
          onChange={(e) => setName(e.target.value)}
        />

        <Box>
          <Typography variant="subtitle2" color="text.secondary" sx={{ mb: 1 }}>
            Topics — {selectedSet.size} selected
          </Typography>
          <TextField
            size="small"
            fullWidth
            placeholder="Filter topics…"
            value={filter}
            onChange={(e) => setFilter(e.target.value)}
            sx={{ mb: 1 }}
          />
          <Box sx={{ maxHeight: 220, overflow: 'auto', border: '1px solid', borderColor: 'divider', borderRadius: 1 }}>
            {displayTopics.length === 0 && (
              <Typography variant="body2" color="text.secondary" sx={{ p: 1.5 }}>
                {needle ? 'No topics match your filter.' : 'No topics discovered yet.'}
              </Typography>
            )}
            <List dense disablePadding>
              {displayTopics.map((t) => (
                <ListItem key={t.name} disableGutters disablePadding sx={{ opacity: t.live ? 1 : 0.55, px: 1 }}>
                  <ListItemIcon sx={{ minWidth: 32 }}>
                    <Checkbox
                      edge="start"
                      size="small"
                      checked={selectedSet.has(t.name)}
                      onChange={() => toggleTopic(t.name)}
                    />
                  </ListItemIcon>
                  <Tooltip title={t.live ? (t.types || []).join(', ') : 'No active publisher right now'} placement="right">
                    <ListItemText
                      primary={t.name}
                      secondary={t.live ? (t.types || [])[0] : 'not live'}
                      primaryTypographyProps={{ variant: 'body2', noWrap: true }}
                      secondaryTypographyProps={{ variant: 'caption', noWrap: true }}
                    />
                  </Tooltip>
                </ListItem>
              ))}
            </List>
          </Box>
        </Box>

        <Divider />

        <Box>
          <Typography variant="subtitle2" color="text.secondary" sx={{ mb: 1 }}>
            Stages
          </Typography>
          <Stack direction="row" spacing={1} sx={{ mb: 1 }}>
            <TextField
              size="small"
              fullWidth
              placeholder="e.g. take_object"
              value={newLabel}
              onChange={(e) => setNewLabel(e.target.value)}
              onKeyDown={(e) => {
                if (e.key === 'Enter') addLabel();
              }}
            />
            <Button variant="outlined" startIcon={<AddIcon />} disabled={!newLabel.trim()} onClick={addLabel}>
              Add
            </Button>
          </Stack>
          {stageLabels.length > 0 ? (
            <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
              {stageLabels.map((label) => (
                <Chip key={label} label={label} size="small" onDelete={() => removeLabel(label)} />
              ))}
            </Stack>
          ) : (
            <Typography variant="body2" color="text.secondary">
              No stages yet — this task will have nothing to select during recording.
            </Typography>
          )}
        </Box>

        {graspEnabled && (
          <>
            <Divider />
            <GraspRunSection open={open} initial={initialGraspRun} onChange={setGrasp} />
          </>
        )}

        <Divider />

        <Box>
          <Typography variant="subtitle2" color="text.secondary" sx={{ mb: 1 }}>
            Trajectory waypoints — {waypoints.length} defined
          </Typography>
          <Typography variant="caption" color="text.secondary" sx={{ display: 'block', mb: 1 }}>
            Type these straight off the UR pendant with the "Base" feature
            selected — X/Y/Z in mm, RX/RY/RZ in rad. RX/RY/RZ is the pendant's
            rotation vector (axis-angle), NOT roll/pitch/yaw — the backend
            converts pendant -&gt; base_link -&gt; tool0 for you. "Follow Trajectory"
            drives the robot through these in order (currently via OMPL, not a
            guaranteed straight line). The end effector action (if any) runs
            right after the arm reaches that waypoint's pose, before moving on.
          </Typography>

          {waypoints.length > 0 && (
            <Stack spacing={0.5} sx={{ mb: 1.5 }}>
              {waypoints.map((wp, i) => (
                <Stack
                  key={i}
                  direction="row"
                  spacing={1}
                  alignItems="center"
                  sx={{ border: '1px solid', borderColor: 'divider', borderRadius: 1, px: 1, py: 0.5 }}
                >
                  <Typography variant="body2" sx={{ minWidth: 20, color: 'text.secondary' }}>
                    {i + 1}
                  </Typography>
                  <Typography variant="body2" noWrap sx={{ flex: 1 }}>
                    {wp.label ? `${wp.label} — ` : ''}
                    x={wp.x_mm.toFixed(1)} y={wp.y_mm.toFixed(1)} z={wp.z_mm.toFixed(1)} mm /
                    {' '}rx={wp.rx_rad.toFixed(3)} ry={wp.ry_rad.toFixed(3)} rz={wp.rz_rad.toFixed(3)} rad
                  </Typography>
                  <TextField
                    select
                    size="small"
                    value={wp.gripper || 'none'}
                    onChange={(e) => setWaypointGripper(i, e.target.value)}
                    sx={{ width: 150 }}
                  >
                    {GRIPPER_ACTIONS.map((opt) => (
                      <MenuItem key={opt.value} value={opt.value}>{opt.label}</MenuItem>
                    ))}
                  </TextField>
                  <IconButton size="small" disabled={i === 0} onClick={() => moveWaypoint(i, -1)}>
                    <ArrowUpwardIcon fontSize="inherit" />
                  </IconButton>
                  <IconButton size="small" disabled={i === waypoints.length - 1} onClick={() => moveWaypoint(i, 1)}>
                    <ArrowDownwardIcon fontSize="inherit" />
                  </IconButton>
                  <IconButton size="small" onClick={() => removeWaypoint(i)}>
                    <DeleteIcon fontSize="inherit" />
                  </IconButton>
                </Stack>
              ))}
            </Stack>
          )}

          <Stack spacing={1}>
            <Stack direction="row" spacing={1} alignItems="center">
              <TextField
                label="label"
                size="small"
                value={newWaypoint.label}
                onChange={setNewWaypointField('label')}
                sx={{ width: 200 }}
              />
              <TextField
                select
                label="end effector"
                size="small"
                value={newWaypoint.gripper}
                onChange={setNewWaypointField('gripper')}
                sx={{ width: 160 }}
              >
                {GRIPPER_ACTIONS.map((opt) => (
                  <MenuItem key={opt.value} value={opt.value}>{opt.label}</MenuItem>
                ))}
              </TextField>
              <Tooltip title="Read the robot's live TCP pose and fill the fields below with it">
                <span>
                  <Button
                    size="small"
                    variant="outlined"
                    startIcon={<MyLocationIcon />}
                    disabled={fillingPose}
                    onClick={fillWithCurrentPose}
                  >
                    {fillingPose ? 'Reading…' : 'Fill with current pose'}
                  </Button>
                </span>
              </Tooltip>
            </Stack>
            {fillError && (
              <Typography variant="caption" color="error">
                {fillError}
              </Typography>
            )}
            <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
              <TextField
                label="x (mm)"
                size="small"
                type="number"
                value={newWaypoint.x_mm}
                onChange={setNewWaypointField('x_mm')}
                sx={{ width: 90 }}
              />
              <TextField
                label="y (mm)"
                size="small"
                type="number"
                value={newWaypoint.y_mm}
                onChange={setNewWaypointField('y_mm')}
                sx={{ width: 90 }}
              />
              <TextField
                label="z (mm)"
                size="small"
                type="number"
                value={newWaypoint.z_mm}
                onChange={setNewWaypointField('z_mm')}
                sx={{ width: 90 }}
              />
            </Stack>
            <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap alignItems="center">
              <TextField
                label="rx (rad)"
                size="small"
                type="number"
                value={newWaypoint.rx_rad}
                onChange={setNewWaypointField('rx_rad')}
                sx={{ width: 90 }}
              />
              <TextField
                label="ry (rad)"
                size="small"
                type="number"
                value={newWaypoint.ry_rad}
                onChange={setNewWaypointField('ry_rad')}
                sx={{ width: 90 }}
              />
              <TextField
                label="rz (rad)"
                size="small"
                type="number"
                value={newWaypoint.rz_rad}
                onChange={setNewWaypointField('rz_rad')}
                sx={{ width: 90 }}
              />
              <Button variant="outlined" startIcon={<AddIcon />} onClick={addWaypoint}>
                Add
              </Button>
            </Stack>
          </Stack>
        </Box>
      </DialogContent>
      <DialogActions>
        <Button onClick={onClose}>Cancel</Button>
        <Button variant="contained" disabled={!canSave} onClick={handleSave}>
          {mode === 'edit' ? 'Save changes' : 'Create task'}
        </Button>
      </DialogActions>
    </Dialog>
  );
}
