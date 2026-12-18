import React, { useEffect, useMemo, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  Divider,
  Grid,
  IconButton,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import ArrowDownwardIcon from '@mui/icons-material/ArrowDownward';
import ArrowUpwardIcon from '@mui/icons-material/ArrowUpward';
import AutoFixHighIcon from '@mui/icons-material/AutoFixHigh';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import DownloadIcon from '@mui/icons-material/Download';
import SaveAltIcon from '@mui/icons-material/SaveAlt';
import {
  buildExperimentInfoTxtUrl,
  getExperimentInfoSuggestions,
  saveExperiment,
  writeExperimentInfoTxt,
} from '../../api/annotation';
import { errorText } from './format';
import { stageColor } from './stageColors';

// Fields that routinely run past one line in the team's info.txt files.
const MULTILINE_FIELDS = new Set(['objects', 'scene', 'variation', 'cameras', 'other_topics', 'issues', 'notes']);

const sameList = (a, b) => a.length === b.length && a.every((v, i) => v === b[i]);
const sameInfo = (a, b) => {
  const keys = new Set([...Object.keys(a), ...Object.keys(b)]);
  return [...keys].every((k) => (a[k] ?? '') === (b[k] ?? ''));
};

/**
 * Everything that belongs to an experiment rather than to one of its bags: the stage names every bag
 * picks from, and the dataset description in the team's info.txt layout.
 */
export default function ExperimentDialog({
  open,
  onClose,
  root,
  task,
  taskLabel,
  stageLabels,
  stageLabelsSource,
  taskAnnotation,
  infoFields,
  writable,
  onSaved,
  onNotify,
}) {
  const [labels, setLabels] = useState([]);
  const [newLabel, setNewLabel] = useState('');
  const [info, setInfo] = useState({});
  const [saving, setSaving] = useState(false);
  const [busy, setBusy] = useState('');
  const [error, setError] = useState('');
  const [orphaned, setOrphaned] = useState([]);

  const savedInfo = useMemo(() => taskAnnotation?.info ?? {}, [taskAnnotation]);

  // Re-seeded every time the dialog opens, so it always starts from what is stored.
  useEffect(() => {
    if (!open) return;
    setLabels(stageLabels);
    setInfo({ ...savedInfo });
    setNewLabel('');
    setError('');
    setOrphaned([]);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  // Stages taken over from the recording task are not stored for the experiment yet; saving the
  // dialog is what makes them the experiment's own, even unchanged.
  const labelsDirty = !sameList(labels, stageLabels) || stageLabelsSource !== 'experiment';
  const infoDirty = !sameInfo(info, savedInfo);
  const dirty = labelsDirty || infoDirty;
  const filled = infoFields.filter((f) => (info[f.key] ?? '').trim()).length;

  const addLabel = () => {
    const label = newLabel.trim();
    if (!label) return;
    if (labels.includes(label)) {
      setError(`'${label}' is already in the list`);
      return;
    }
    setLabels([...labels, label]);
    setNewLabel('');
    setError('');
  };

  const moveLabel = (index, delta) => {
    const target = index + delta;
    if (target < 0 || target >= labels.length) return;
    const next = [...labels];
    [next[index], next[target]] = [next[target], next[index]];
    setLabels(next);
  };

  const save = async () => {
    setSaving(true);
    setError('');
    try {
      const record = await saveExperiment({
        root,
        task,
        stageLabels: labelsDirty ? labels : undefined,
        info: infoDirty ? info : undefined,
      });
      setOrphaned(record.bags_with_unknown_stages ?? []);
      onSaved?.(record);
      return record;
    } catch (e) {
      setError(errorText(e, 'Failed to save the experiment'));
      return null;
    } finally {
      setSaving(false);
    }
  };

  const handleSave = async () => {
    const record = await save();
    if (!record) return;
    onNotify?.(`Experiment '${taskLabel}' saved`);
    if (!(record.bags_with_unknown_stages ?? []).length) onClose();
  };

  // Fills only fields that are empty: a suggestion must never overwrite something a person typed.
  const handleSuggest = async () => {
    setBusy('suggest');
    setError('');
    try {
      const suggestions = await getExperimentInfoSuggestions(root, task);
      const next = { ...info };
      let count = 0;
      Object.entries(suggestions).forEach(([key, value]) => {
        if (!(next[key] ?? '').trim() && value) {
          next[key] = value;
          count += 1;
        }
      });
      setInfo(next);
      onNotify?.(count
        ? `${count} field(s) filled from the recordings — check them, then save`
        : 'Nothing to fill — only empty fields are filled; clear one to refill it');
    } catch (e) {
      setError(errorText(e, 'Could not read the recordings'));
    } finally {
      setBusy('');
    }
  };

  const handleWrite = async () => {
    setBusy('write');
    setError('');
    try {
      if (dirty && !(await save())) return;
      const result = await writeExperimentInfoTxt(root, task);
      onNotify?.(`Written to ${result.path}`);
    } catch (e) {
      setError(errorText(e, 'Could not write info.txt'));
    } finally {
      setBusy('');
    }
  };

  let group = null;

  return (
    <Dialog open={open} onClose={saving ? undefined : onClose} maxWidth="md" fullWidth scroll="paper">
      <DialogTitle>Experiment — {taskLabel}</DialogTitle>
      <DialogContent dividers sx={{ display: 'flex', flexDirection: 'column', gap: 2 }}>
        {error && <Alert severity="error" onClose={() => setError('')}>{error}</Alert>}
        {orphaned.length > 0 && (
          <Alert severity="warning">
            Saved. {orphaned.length} bag(s) still use a stage that is no longer in the list and will show it
            as an error until relabelled: {orphaned.join(', ')}
          </Alert>
        )}

        <Box sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
          <Typography variant="subtitle2" color="text.secondary">Stages</Typography>
          <Typography variant="caption" color="text.secondary">
            In the order they happen. Every bag of this experiment picks its stages from this list.
            {stageLabelsSource === 'recording_task' && ' These come from the recording task of the same name and become this experiment\'s own when you save.'}
          </Typography>
          <Stack spacing={0.5}>
            {labels.map((label, i) => (
              <Box
                key={label}
                sx={{ display: 'flex', alignItems: 'center', gap: 1, px: 1, py: 0.25, borderRadius: 1, bgcolor: 'grey.50' }}
              >
                <Box sx={{ width: 12, height: 12, borderRadius: '3px', bgcolor: stageColor(label, labels) }} />
                <Typography variant="caption" color="text.secondary" sx={{ width: 18 }}>{i + 1}</Typography>
                <Typography variant="body2" sx={{ flex: 1 }}>{label}</Typography>
                <IconButton size="small" disabled={i === 0} onClick={() => moveLabel(i, -1)}>
                  <ArrowUpwardIcon fontSize="inherit" />
                </IconButton>
                <IconButton size="small" disabled={i === labels.length - 1} onClick={() => moveLabel(i, 1)}>
                  <ArrowDownwardIcon fontSize="inherit" />
                </IconButton>
                <Tooltip title="Remove — bags already using it will be flagged, not changed">
                  <IconButton size="small" onClick={() => setLabels(labels.filter((l) => l !== label))}>
                    <DeleteOutlineIcon fontSize="inherit" />
                  </IconButton>
                </Tooltip>
              </Box>
            ))}
          </Stack>
          <Box sx={{ display: 'flex', gap: 1 }}>
            <TextField
              size="small"
              placeholder="New stage, e.g. approach"
              value={newLabel}
              onChange={(e) => setNewLabel(e.target.value)}
              onKeyDown={(e) => {
                if (e.key === 'Enter') {
                  e.preventDefault();
                  addLabel();
                }
              }}
              sx={{ flex: 1 }}
            />
            <Button variant="outlined" startIcon={<AddIcon />} onClick={addLabel} disabled={!newLabel.trim()}>
              Add
            </Button>
          </Box>
        </Box>

        <Divider />

        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <Box sx={{ flex: 1 }}>
            <Typography variant="subtitle2" color="text.secondary">Dataset info — info.txt</Typography>
            <Typography variant="caption" color="text.secondary">
              {filled}/{infoFields.length} fields filled. Use &quot;-&quot; for anything that does not apply.
            </Typography>
          </Box>
          <Tooltip title="Fill empty fields that the recordings can answer: date, episodes, duration, size, cameras, topics">
            <span>
              <Button
                size="small"
                startIcon={busy === 'suggest' ? <CircularProgress size={14} /> : <AutoFixHighIcon />}
                disabled={Boolean(busy)}
                onClick={handleSuggest}
              >
                Fill from recordings
              </Button>
            </span>
          </Tooltip>
        </Box>

        <Grid container spacing={1.5}>
          {infoFields.map((field) => {
            const separator = group !== null && field.group !== group;
            group = field.group;
            return (
              <React.Fragment key={field.key}>
                {separator && <Grid item xs={12}><Divider flexItem /></Grid>}
                <Grid item xs={12} sm={MULTILINE_FIELDS.has(field.key) ? 12 : 6}>
                  <TextField
                    size="small"
                    fullWidth
                    label={field.label}
                    placeholder={field.hint}
                    value={info[field.key] ?? ''}
                    onChange={(e) => setInfo({ ...info, [field.key]: e.target.value })}
                    multiline={MULTILINE_FIELDS.has(field.key)}
                    maxRows={4}
                    InputLabelProps={{ shrink: true }}
                  />
                </Grid>
              </React.Fragment>
            );
          })}
        </Grid>
      </DialogContent>
      <DialogActions sx={{ flexWrap: 'wrap', gap: 1 }}>
        <Tooltip title={dirty ? 'Save first — the file is built from what is stored' : 'Download info.txt'}>
          <span>
            <Button
              startIcon={<DownloadIcon />}
              disabled={dirty}
              component="a"
              href={buildExperimentInfoTxtUrl(root, task)}
              download
            >
              Download
            </Button>
          </span>
        </Tooltip>
        <Tooltip title={!task
          ? 'Ungrouped bags have no experiment folder'
          : !writable ? 'This bag root is read-only' : 'Save, then write info.txt into the experiment folder next to its bags'}
        >
          <span>
            <Button
              startIcon={busy === 'write' ? <CircularProgress size={14} /> : <SaveAltIcon />}
              disabled={!task || !writable || Boolean(busy) || saving}
              onClick={handleWrite}
            >
              Write to folder
            </Button>
          </span>
        </Tooltip>
        <Box sx={{ flex: 1 }} />
        <Button onClick={onClose} disabled={saving}>{dirty ? 'Cancel' : 'Close'}</Button>
        <Button
          variant="contained"
          onClick={handleSave}
          disabled={!dirty || saving}
          startIcon={saving ? <CircularProgress size={14} color="inherit" /> : null}
        >
          Save
        </Button>
      </DialogActions>
    </Dialog>
  );
}
