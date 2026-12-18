import React, { useMemo } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  Checkbox,
  Chip,
  CircularProgress,
  Divider,
  FormControl,
  FormControlLabel,
  IconButton,
  InputAdornment,
  MenuItem,
  Select,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import FirstPageIcon from '@mui/icons-material/FirstPage';
import LastPageIcon from '@mui/icons-material/LastPage';
import PlaylistAddIcon from '@mui/icons-material/PlaylistAdd';
import { stageColor } from './stageColors';
import {
  markersToSegments,
  newSegmentKey,
  nextStageFor,
  roundTime,
  segmentProblems,
  toSeconds,
} from './segments';

function TimeField({ label, value, onChange, onFromPlayhead, icon }) {
  return (
    <Box sx={{ display: 'flex', alignItems: 'center', flex: 1, minWidth: 0 }}>
      <TextField
        size="small"
        type="number"
        label={label}
        value={value}
        onChange={(e) => onChange(e.target.value)}
        inputProps={{ step: 0.01, min: 0 }}
        InputProps={{ endAdornment: <InputAdornment position="end">s</InputAdornment> }}
        sx={{ flex: 1, minWidth: 0 }}
      />
      <Tooltip title={`Set ${label.toLowerCase()} to the playhead`}>
        <IconButton size="small" onClick={onFromPlayhead}>
          {icon}
        </IconButton>
      </Tooltip>
    </Box>
  );
}

function Swatch({ color }) {
  return <Box component="span" sx={{ width: 10, height: 10, borderRadius: '2px', bgcolor: color, flexShrink: 0 }} />;
}

/**
 * What the operator says about one bag: whether it has been reviewed, a free-text note, and the
 * stage segments along its timeline.
 *
 * Stage names are picked from the experiment's list, never typed: they are defined once per
 * experiment so every bag in it uses exactly the same names. Holds no state of its own — the draft
 * lives in BagDetail, which also feeds it to the timeline.
 */
export default function BagAnnotationPanel({
  draft,
  onChange,
  stageLabels,
  stageLabelsSource,
  vocabulary,
  cursorS,
  durationS,
  markers,
  dirty,
  seeded,
  saving,
  savedAt,
  onSave,
  onRevert,
  onEditExperiment,
}) {
  const problems = useMemo(() => segmentProblems(draft.segments, stageLabels), [draft.segments, stageLabels]);
  const invalid = problems.some(Boolean);
  const noStages = stageLabels.length === 0;

  const setField = (patch) => onChange({ ...draft, ...patch });

  const updateSegment = (index, patch) => {
    const current = draft.segments[index];
    if (!current || Object.entries(patch).every(([k, v]) => current[k] === v)) return;
    // A segment edited by hand stops being "recorded", so replaying the bag's markers can be told
    // apart from an operator's correction.
    onChange({
      ...draft,
      segments: draft.segments.map((s, i) => (i === index ? { ...s, ...patch, source: 'manual' } : s)),
    });
  };

  const removeSegment = (index) => onChange({
    ...draft,
    segments: draft.segments.filter((_, i) => i !== index),
  });

  const addAtPlayhead = () => {
    const start = roundTime(cursorS);
    // Runs up to the next segment, so adding stages left to right at each boundary never overlaps.
    const nextStart = draft.segments
      .map((s) => toSeconds(s.t_start_s))
      .filter((t) => Number.isFinite(t) && t > start + 0.001)
      .sort((a, b) => a - b)[0];
    let end = roundTime(nextStart ?? durationS);
    if (!(end > start)) end = roundTime(start + 1);
    const stage = nextStageFor(draft.segments, stageLabels, start);
    const segments = [...draft.segments, { _key: newSegmentKey(), stage, t_start_s: start, t_end_s: end, source: 'manual' }]
      .sort((a, b) => toSeconds(a.t_start_s) - toSeconds(b.t_start_s));
    onChange({ ...draft, segments });
  };

  const seedFromMarkers = () => onChange({ ...draft, segments: markersToSegments(markers, durationS) });

  return (
    <Card sx={{ height: '100%' }}>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>
            Annotation
          </Typography>
          {dirty ? (
            <Chip size="small" color="warning" label="unsaved changes" />
          ) : seeded ? (
            <Tooltip title="Stages were filled in from the stage clicks recorded with this bag. Check them, then save.">
              <Chip size="small" color="info" variant="outlined" label="from recording — not saved" />
            </Tooltip>
          ) : savedAt ? (
            <Typography variant="caption" color="text.secondary">
              saved {new Date(savedAt).toLocaleString()}
            </Typography>
          ) : (
            <Typography variant="caption" color="text.secondary">not annotated yet</Typography>
          )}
        </Box>

        <FormControlLabel
          sx={{ ml: 0 }}
          control={(
            <Checkbox
              size="small"
              checked={draft.status === 'authorized'}
              onChange={(e) => setField({ status: e.target.checked ? 'authorized' : null })}
            />
          )}
          label={<Typography variant="body2">Reviewed — stages checked and approved</Typography>}
        />

        <TextField
          size="small"
          label="Bag description"
          multiline
          minRows={2}
          maxRows={5}
          value={draft.description}
          onChange={(e) => setField({ description: e.target.value })}
          placeholder="What happened in this run — anything unusual"
        />

        <Divider />

        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap' }}>
          <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>
            Stages — {draft.segments.length}
          </Typography>
          <Tooltip title={markers.length
            ? 'Replace the stages below with the stage clicks recorded with this bag'
            : 'No stage clicks were recorded with this bag'}
          >
            <span>
              <Button size="small" startIcon={<PlaylistAddIcon />} disabled={!markers.length || noStages} onClick={seedFromMarkers}>
                From recording
              </Button>
            </span>
          </Tooltip>
          <Button size="small" variant="outlined" startIcon={<AddIcon />} disabled={noStages} onClick={addAtPlayhead}>
            Add at playhead
          </Button>
        </Box>

        {noStages ? (
          <Alert
            severity="info"
            action={<Button color="inherit" size="small" onClick={onEditExperiment}>Define stages</Button>}
          >
            This experiment has no stages yet. They are defined once for the experiment, then picked here for
            every bag.
          </Alert>
        ) : (
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75, flexWrap: 'wrap' }}>
            {stageLabels.map((label) => (
              <Chip
                key={label}
                size="small"
                variant="outlined"
                label={label}
                icon={<Swatch color={stageColor(label, vocabulary)} />}
                sx={{ pl: 0.5 }}
              />
            ))}
            <Tooltip title={stageLabelsSource === 'recording_task'
              ? 'Taken from the recording task of the same name — save them in the experiment settings to make them final'
              : 'Edit the experiment\'s stages'}
            >
              <Button size="small" onClick={onEditExperiment} sx={{ minWidth: 0 }}>
                {stageLabelsSource === 'recording_task' ? 'from recording task · edit' : 'edit'}
              </Button>
            </Tooltip>
          </Box>
        )}

        {draft.segments.length === 0 ? (
          !noStages && (
            <Typography variant="caption" color="text.secondary">
              Move the playhead to where a stage begins and press <strong>Add at playhead</strong>. A new stage runs
              up to the next one and takes the next stage in the experiment's order.
            </Typography>
          )
        ) : (
          <Stack divider={<Divider flexItem />} sx={{ maxHeight: { lg: '40vh' }, overflow: 'auto', pr: 0.5 }}>
            {draft.segments.map((segment, i) => {
              const inList = stageLabels.includes(segment.stage);
              return (
                <Box
                  key={segment._key}
                  sx={{
                    display: 'flex',
                    flexDirection: 'column',
                    gap: 1,
                    py: 1,
                    pl: 1,
                    borderLeft: '4px solid',
                    borderColor: stageColor(segment.stage, vocabulary),
                  }}
                >
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                    <FormControl size="small" sx={{ flex: 1, minWidth: 0 }} error={!segment.stage || !inList}>
                      <Select
                        value={segment.stage}
                        displayEmpty
                        onChange={(e) => updateSegment(i, { stage: e.target.value })}
                        renderValue={(value) => (value ? (
                          <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                            <Swatch color={stageColor(value, vocabulary)} />
                            {value}
                          </Box>
                        ) : (
                          <Typography variant="body2" color="text.disabled">Stage</Typography>
                        ))}
                      >
                        {stageLabels.map((label) => (
                          <MenuItem key={label} value={label}>
                            <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                              <Swatch color={stageColor(label, vocabulary)} />
                              {label}
                            </Box>
                          </MenuItem>
                        ))}
                        {segment.stage && !inList && (
                          <MenuItem value={segment.stage} disabled>
                            {segment.stage} (not in this experiment)
                          </MenuItem>
                        )}
                      </Select>
                    </FormControl>
                    {segment.source === 'recorded' && (
                      <Tooltip title="Taken from the stage clicks recorded with the bag">
                        <Chip size="small" variant="outlined" label="recorded" />
                      </Tooltip>
                    )}
                    <Tooltip title="Remove this stage">
                      <IconButton size="small" onClick={() => removeSegment(i)}>
                        <DeleteOutlineIcon fontSize="inherit" />
                      </IconButton>
                    </Tooltip>
                  </Box>
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                    <TimeField
                      label="Start"
                      value={segment.t_start_s}
                      onChange={(value) => updateSegment(i, { t_start_s: value })}
                      onFromPlayhead={() => updateSegment(i, { t_start_s: roundTime(cursorS) })}
                      icon={<FirstPageIcon fontSize="inherit" />}
                    />
                    <TimeField
                      label="End"
                      value={segment.t_end_s}
                      onChange={(value) => updateSegment(i, { t_end_s: value })}
                      onFromPlayhead={() => updateSegment(i, { t_end_s: roundTime(cursorS) })}
                      icon={<LastPageIcon fontSize="inherit" />}
                    />
                  </Box>
                  {problems[i] && (
                    <Typography variant="caption" color="error">{problems[i]}</Typography>
                  )}
                </Box>
              );
            })}
          </Stack>
        )}

        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <Typography variant="caption" color="error" sx={{ flex: 1 }}>
            {invalid ? 'Fix the marked stages to save.' : ''}
          </Typography>
          <Button onClick={onRevert} disabled={!dirty || saving}>
            Revert
          </Button>
          <Button
            variant="contained"
            onClick={onSave}
            disabled={saving || invalid || (!dirty && !seeded)}
            startIcon={saving ? <CircularProgress size={14} color="inherit" /> : null}
          >
            Save annotation
          </Button>
        </Box>
      </CardContent>
    </Card>
  );
}
