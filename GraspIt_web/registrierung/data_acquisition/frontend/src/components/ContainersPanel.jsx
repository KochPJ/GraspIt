import React, { useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  Chip,
  CircularProgress,
  Divider,
  IconButton,
  Stack,
  Tooltip,
  Typography,
} from '@mui/material';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import EditOutlinedIcon from '@mui/icons-material/EditOutlined';

/**
 * The containers ("Ablageorte") the operator has drawn on the CirLog stream.
 *
 * A container is a named patch of the work plane to put instruments down on. It is drawn exactly
 * the way the detection search region is drawn — same drag, same pixels — but it is reprojected
 * into the robot's frame and stored backend-side, so it outlives the browser tab and is readable
 * over ROS by whatever actually does the placing.
 *
 * This panel is the list view; the drawing happens on the stream in CameraStreamCard. It shows
 * the base-frame numbers because those are the ones a placing move will use, and they are the
 * ones worth sanity-checking against the teach pendant before trusting them.
 */
export default function ContainersPanel({
  containers,
  selectedId,
  onSelect,
  onEdit,
  onDelete,
  onReproject,
  busy,
  reprojectionReady,
}) {
  const [reprojecting, setReprojecting] = useState(false);
  const [error, setError] = useState('');

  const runReproject = async () => {
    setReprojecting(true);
    setError('');
    try {
      await onReproject();
    } catch (e) {
      setError(e?.response?.data?.detail || e.message || 'Reprojection failed');
    } finally {
      setReprojecting(false);
    }
  };

  const mm = (v) => (typeof v === 'number' ? (v * 1000).toFixed(0) : '–');

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Box sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
          <Typography variant="subtitle2" color="text.secondary">
            Ablageorte
          </Typography>
          <Tooltip title="Re-derive every container's robot-frame footprint and lay-down angle from the corners it was drawn as. Run this after the camera has been recalibrated or moved — the corners are still right, the millimetres are not.">
            <span>
              <Button
                size="small"
                onClick={runReproject}
                disabled={!containers.length || reprojecting || busy || !reprojectionReady}
                startIcon={reprojecting ? <CircularProgress size={14} /> : null}
              >
                Reproject
              </Button>
            </span>
          </Tooltip>
        </Box>

        {!reprojectionReady && (
          <Alert severity="warning" sx={{ py: 0 }}>
            <Typography variant="caption">
              /cirlog/pixel_to_base is not available — containers can be viewed but not drawn or
              reprojected. Is the cirlog-camera container running?
            </Typography>
          </Alert>
        )}

        {error && (
          <Alert severity="error" onClose={() => setError('')} sx={{ py: 0 }}>
            <Typography variant="caption">{error}</Typography>
          </Alert>
        )}

        {!containers.length ? (
          <Typography variant="caption" color="text.secondary">
            None yet. Switch the stream to <strong>Ablageorte</strong> and click the four corners
            of the place you want the robot to put things down. It can sit at any angle.
          </Typography>
        ) : (
          <Stack divider={<Divider flexItem />} spacing={0.5}>
            {containers.map((c) => {
              const selected = c.id === selectedId;
              return (
                <Box
                  key={c.id}
                  onClick={() => onSelect(selected ? '' : c.id)}
                  sx={{
                    display: 'flex',
                    alignItems: 'center',
                    gap: 1,
                    py: 0.75,
                    px: 0.5,
                    borderRadius: 1,
                    cursor: 'pointer',
                    bgcolor: selected ? 'action.selected' : 'transparent',
                    '&:hover': { bgcolor: 'action.hover' },
                  }}
                >
                  <Box sx={{ flex: 1, minWidth: 0 }}>
                    <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75 }}>
                      <Typography variant="body2" noWrap sx={{ fontWeight: 600 }}>
                        {c.name}
                      </Typography>
                      {c.warning && (
                        <Tooltip title={c.warning}>
                          <Chip size="small" color="warning" variant="outlined" label="check" />
                        </Tooltip>
                      )}
                    </Box>
                    <Typography
                      variant="caption"
                      color="text.secondary"
                      sx={{ fontFamily: 'monospace' }}
                    >
                      {/* Millimetres in the same frame the teach pendant reads, so these can be
                          compared against it directly. */}
                      X {mm(c.center_m?.x)} Y {mm(c.center_m?.y)} Z {mm(c.center_m?.z)} mm
                      {' · '}
                      drop +{mm(c.place_height_m)} mm
                      {/* The direction instruments end up lying in: along the longest edge of
                          the reprojected footprint. Shown because it is the one property of an
                          Ablageort you cannot read off its outline once perspective is undone. */}
                      {Number.isFinite(c.place_yaw_rad)
                        ? ` · lay at ${(c.place_yaw_rad * 180 / Math.PI).toFixed(0)}°`
                        : ''}
                    </Typography>
                  </Box>
                  <Tooltip title="Rename or change the drop height">
                    <span>
                      <IconButton
                        size="small"
                        disabled={busy}
                        onClick={(e) => { e.stopPropagation(); onEdit(c); }}
                      >
                        <EditOutlinedIcon fontSize="inherit" />
                      </IconButton>
                    </span>
                  </Tooltip>
                  <Tooltip title="Delete this Ablageort">
                    <span>
                      <IconButton
                        size="small"
                        disabled={busy}
                        onClick={(e) => { e.stopPropagation(); onDelete(c); }}
                      >
                        <DeleteOutlineIcon fontSize="inherit" />
                      </IconButton>
                    </span>
                  </Tooltip>
                </Box>
              );
            })}
          </Stack>
        )}
      </CardContent>
    </Card>
  );
}
