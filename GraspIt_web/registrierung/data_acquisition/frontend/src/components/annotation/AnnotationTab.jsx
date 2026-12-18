import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Alert,
  Autocomplete,
  Box,
  Button,
  Card,
  CardContent,
  Chip,
  FormControl,
  IconButton,
  InputLabel,
  MenuItem,
  Select,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import CheckCircleOutlineIcon from '@mui/icons-material/CheckCircleOutline';
import NavigateBeforeIcon from '@mui/icons-material/NavigateBefore';
import NavigateNextIcon from '@mui/icons-material/NavigateNext';
import RefreshIcon from '@mui/icons-material/Refresh';
import TuneIcon from '@mui/icons-material/Tune';
import { deleteBag, getBagRoots, getBags, getBagTasks } from '../../api/annotation';
import BagDetail from './BagDetail';
import ConfirmDialog from './ConfirmDialog';
import ExperimentDialog from './ExperimentDialog';
import { errorText, formatBytes, formatSeconds } from './format';

// Only which root and experiment were open — a per-browser convenience, so a reload lands where the
// operator was. Everything that matters is stored server-side.
const SELECTION_KEY = 'steribot.annotation.selection';

function readSelection() {
  try {
    return JSON.parse(window.localStorage.getItem(SELECTION_KEY) || '{}') || {};
  } catch {
    return {};
  }
}

function writeSelection(selection) {
  try {
    window.localStorage.setItem(SELECTION_KEY, JSON.stringify(selection));
  } catch {
    // private window or storage blocked: the tab simply opens on the first root next time
  }
}

// Task ids include '' (bags recorded with no task selected), which a MUI Select cannot tell apart
// from "nothing selected" — so select values carry a prefix.
const taskValue = (id) => `t:${id}`;

const EMPTY = [];

function bagCaption(bag) {
  if (bag.error) return bag.error;
  const annotation = bag.annotation || {};
  return `${formatSeconds(bag.duration_s)} · ${formatBytes(bag.size_bytes)}`
    + `${annotation.segment_count ? ` · ${annotation.segment_count} stage(s)` : ''}`
    + `${annotation.has_description ? ' · note' : ''}`;
}

/**
 * The second tab: review recorded bags, annotate them, and remove the ones that must not be trained
 * on.
 *
 * Root, experiment and bag are picked in one toolbar row, so the bag itself — player, trajectory,
 * timeline, annotation — gets the whole width below. Nothing here polls: recordings do not appear
 * every second, and the refresh button re-reads the folders when the operator wants the latest.
 */
export default function AnnotationTab({ active = true, onNotify }) {
  const initialSelection = useRef(readSelection()).current;

  const [roots, setRoots] = useState([]);
  const [rootId, setRootId] = useState(null);
  const [tasks, setTasks] = useState([]);
  const [taskId, setTaskId] = useState(null);
  const [bagsData, setBagsData] = useState(null);
  const [error, setError] = useState('');
  const [selectedBag, setSelectedBag] = useState(null);
  const [statusFilter, setStatusFilter] = useState('all');
  const [detailDirty, setDetailDirty] = useState(false);
  const [pendingAction, setPendingAction] = useState(null);
  const [deleteTarget, setDeleteTarget] = useState(null);
  const [deleting, setDeleting] = useState(false);
  const [experimentOpen, setExperimentOpen] = useState(false);
  const [revision, setRevision] = useState(0);

  const refresh = useCallback(() => setRevision((r) => r + 1), []);

  useEffect(() => {
    getBagRoots()
      .then((list) => {
        setRoots(list);
        const pick = list.find((r) => r.id === initialSelection.root && r.exists)
          || list.find((r) => r.exists)
          || list[0];
        setRootId(pick ? pick.id : null);
      })
      .catch((e) => setError(errorText(e, 'Could not list the bag roots')));
  }, [initialSelection]);

  useEffect(() => {
    if (rootId === null) return undefined;
    let cancelled = false;
    getBagTasks(rootId)
      .then((list) => {
        if (cancelled) return;
        setTasks(list);
        setError('');
        setTaskId((current) => {
          if (current !== null && list.some((t) => t.id === current)) return current;
          const stored = list.find((t) => t.id === initialSelection.task);
          if (stored) return stored.id;
          return list.length ? list[0].id : null;
        });
      })
      .catch((e) => {
        if (cancelled) return;
        setTasks([]);
        setTaskId(null);
        setError(errorText(e, 'Could not list the experiments in this root'));
      });
    return () => { cancelled = true; };
  }, [rootId, revision, initialSelection]);

  useEffect(() => {
    if (rootId === null || taskId === null) {
      setBagsData(null);
      return undefined;
    }
    let cancelled = false;
    getBags(rootId, taskId)
      .then((data) => {
        if (cancelled) return;
        setBagsData(data);
        // Keep the open bag if it is still there; otherwise open the first one, which is where an
        // operator working through an experiment starts anyway.
        setSelectedBag((current) => {
          if (current && data.bags.some((b) => b.name === current)) return current;
          return data.bags.length ? data.bags[0].name : null;
        });
      })
      .catch((e) => {
        if (cancelled) return;
        setBagsData(null);
        setError(errorText(e, 'Could not list the bags'));
      });
    return () => { cancelled = true; };
  }, [rootId, taskId, revision]);

  useEffect(() => {
    if (rootId !== null) writeSelection({ root: rootId, task: taskId });
  }, [rootId, taskId]);

  // Leaving a bag with unsaved edits asks first; everything else just happens.
  const guarded = useCallback((action) => {
    if (detailDirty) setPendingAction(() => action);
    else action();
  }, [detailDirty]);

  const handleRootChange = (id) => guarded(() => {
    setRootId(id);
    setTaskId(null);
    setSelectedBag(null);
  });

  const handleTaskChange = (id) => guarded(() => {
    setTaskId(id);
    setSelectedBag(null);
  });

  const handleSelectBag = (name) => {
    if (!name || name === selectedBag) return;
    guarded(() => setSelectedBag(name));
  };

  const handleDiscardConfirmed = () => {
    const action = pendingAction;
    setPendingAction(null);
    setDetailDirty(false);
    if (action) action();
  };

  const allBags = bagsData?.bags ?? EMPTY;
  const visibleBags = useMemo(() => allBags.filter((bag) => {
    const annotation = bag.annotation || {};
    if (statusFilter === 'open') return !annotation.annotated;
    if (statusFilter === 'reviewed') return annotation.status === 'authorized';
    return true;
  }), [allBags, statusFilter]);

  const selectedBagEntry = allBags.find((b) => b.name === selectedBag) ?? null;
  // The open bag stays pickable even when the filter would hide it, so the field never goes blank.
  const bagOptions = selectedBagEntry && !visibleBags.includes(selectedBagEntry)
    ? [selectedBagEntry, ...visibleBags]
    : visibleBags;
  const position = visibleBags.findIndex((b) => b.name === selectedBag);
  const previousBag = position > 0 ? visibleBags[position - 1] : null;
  const nextBag = position >= 0 ? visibleBags[position + 1] : visibleBags[0];

  const handleDeleteConfirmed = async () => {
    if (!deleteTarget) return;
    const name = deleteTarget.name;
    // Housekeeping is a run through the list: after a delete, carry on with the neighbour.
    const index = visibleBags.findIndex((b) => b.name === name);
    const neighbour = visibleBags[index + 1] ?? visibleBags[index - 1] ?? null;
    setDeleting(true);
    try {
      await deleteBag(rootId, taskId ?? '', name);
      onNotify?.(`'${name}' moved to the trash folder`);
      if (selectedBag === name) {
        setDetailDirty(false);
        setSelectedBag(neighbour ? neighbour.name : null);
      }
      setDeleteTarget(null);
      refresh();
    } catch (e) {
      // The dialog stays open, so it is obvious the bag is still there.
      onNotify?.(errorText(e, 'Failed to delete the bag'));
    } finally {
      setDeleting(false);
    }
  };

  const handleExperimentSaved = (record) => {
    setBagsData((current) => (current
      ? {
        ...current,
        task_annotation: record,
        stage_labels: record.stage_labels,
        stage_labels_source: record.stage_labels_source,
      }
      : current));
    refresh();
  };

  const currentTask = tasks.find((t) => t.id === taskId);
  const writable = Boolean(bagsData?.writable);
  const stageLabels = bagsData?.stage_labels ?? EMPTY;

  return (
    <>
      <Card sx={{ mb: 2 }}>
        <CardContent
          sx={{ display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 1.5, py: 1.5, '&:last-child': { pb: 1.5 } }}
        >
          <FormControl size="small" sx={{ width: 170 }} disabled={!roots.length}>
            <InputLabel id="annotation-root-label">Bag root</InputLabel>
            <Select
              labelId="annotation-root-label"
              label="Bag root"
              value={rootId ?? ''}
              onChange={(e) => handleRootChange(e.target.value)}
            >
              {roots.map((root) => (
                <MenuItem key={root.id} value={root.id} disabled={!root.exists}>
                  {root.label}
                  {!root.exists ? ' (not mounted)' : !root.writable ? ' (read-only)' : ''}
                </MenuItem>
              ))}
            </Select>
          </FormControl>

          <FormControl size="small" sx={{ flex: '1 1 220px', maxWidth: 340 }} disabled={!tasks.length}>
            <InputLabel id="annotation-task-label">Experiment</InputLabel>
            <Select
              labelId="annotation-task-label"
              label="Experiment"
              value={taskId === null ? '' : taskValue(taskId)}
              onChange={(e) => handleTaskChange(e.target.value.slice(2))}
              renderValue={() => currentTask?.label ?? ''}
            >
              {tasks.length === 0 && (
                <MenuItem value="" disabled>No bags in this root</MenuItem>
              )}
              {tasks.map((task) => (
                <MenuItem key={taskValue(task.id)} value={taskValue(task.id)}>
                  <Box sx={{ display: 'flex', justifyContent: 'space-between', width: '100%', gap: 2 }}>
                    <span>{task.label}</span>
                    <Typography component="span" variant="caption" color="text.secondary">
                      {task.annotated_count}/{task.bag_count} annotated
                    </Typography>
                  </Box>
                </MenuItem>
              ))}
            </Select>
          </FormControl>

          <Tooltip title="Stages and dataset info (info.txt) for this experiment">
            <span>
              <Button
                variant="outlined"
                startIcon={<TuneIcon />}
                disabled={taskId === null || !bagsData}
                onClick={() => setExperimentOpen(true)}
                sx={{ whiteSpace: 'nowrap' }}
              >
                Experiment
                {currentTask && (
                  <Typography component="span" variant="caption" color="text.secondary" sx={{ ml: 1 }}>
                    {currentTask.stage_label_count} stages · info {currentTask.info_filled}/{currentTask.info_total}
                  </Typography>
                )}
              </Button>
            </span>
          </Tooltip>

          <Box sx={{ width: '1px', alignSelf: 'stretch', bgcolor: 'divider', display: { xs: 'none', md: 'block' } }} />

          <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5, flex: '2 1 360px', minWidth: 0 }}>
            <Tooltip title={previousBag ? `Previous: ${previousBag.name}` : 'No previous bag'}>
              <span>
                <IconButton size="small" disabled={!previousBag} onClick={() => handleSelectBag(previousBag?.name)}>
                  <NavigateBeforeIcon />
                </IconButton>
              </span>
            </Tooltip>
            <Autocomplete
              size="small"
              options={bagOptions}
              value={selectedBagEntry}
              onChange={(_e, bag) => handleSelectBag(bag?.name)}
              getOptionLabel={(bag) => bag.name}
              isOptionEqualToValue={(a, b) => a.name === b.name}
              disabled={!allBags.length}
              noOptionsText={allBags.length ? 'No bags match the filter' : 'No bags'}
              renderOption={(props, bag) => {
                const { key, ...optionProps } = props;
                const annotation = bag.annotation || {};
                return (
                  <li key={bag.name} {...optionProps}>
                    <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, width: '100%', minWidth: 0 }}>
                      <Box sx={{ flex: 1, minWidth: 0 }}>
                        <Typography variant="body2" noWrap>{bag.name}</Typography>
                        <Typography variant="caption" color={bag.error ? 'error' : 'text.secondary'} noWrap component="div">
                          {bagCaption(bag)}
                        </Typography>
                      </Box>
                      {annotation.status === 'authorized' ? (
                        <CheckCircleOutlineIcon fontSize="small" color="success" />
                      ) : annotation.annotated ? (
                        <Chip size="small" variant="outlined" label="annotated" />
                      ) : null}
                    </Box>
                  </li>
                );
              }}
              renderInput={(params) => (
                <TextField
                  {...params}
                  label={bagsData
                    ? `Bag${position >= 0 ? ` ${position + 1}` : ''} of ${visibleBags.length}`
                      + `${visibleBags.length !== allBags.length ? ` (${allBags.length} total)` : ''}`
                    : 'Bag'}
                />
              )}
              sx={{ flex: 1, minWidth: 0 }}
            />
            <Tooltip title={nextBag ? `Next: ${nextBag.name}` : 'No next bag'}>
              <span>
                <IconButton size="small" disabled={!nextBag} onClick={() => handleSelectBag(nextBag?.name)}>
                  <NavigateNextIcon />
                </IconButton>
              </span>
            </Tooltip>
          </Box>

          <ToggleButtonGroup
            size="small"
            exclusive
            value={statusFilter}
            onChange={(_e, value) => value && setStatusFilter(value)}
          >
            <ToggleButton value="all">All</ToggleButton>
            <ToggleButton value="open">
              <Tooltip title="Not annotated yet">
                <span>Open</span>
              </Tooltip>
            </ToggleButton>
            <ToggleButton value="reviewed">Reviewed</ToggleButton>
          </ToggleButtonGroup>

          <Tooltip title="Re-read the folders — picks up bags recorded since this tab was opened">
            <IconButton size="small" onClick={refresh}>
              <RefreshIcon fontSize="small" />
            </IconButton>
          </Tooltip>
        </CardContent>

        {(error || (bagsData && !writable)) && (
          <Box sx={{ px: 2, pb: 1.5, display: 'flex', flexDirection: 'column', gap: 1 }}>
            {error && (
              <Alert severity="error" onClose={() => setError('')} sx={{ py: 0 }}>
                <Typography variant="caption">{error}</Typography>
              </Alert>
            )}
            {bagsData && !writable && (
              <Alert severity="info" sx={{ py: 0 }}>
                <Typography variant="caption">
                  Read-only root — bags here can be annotated, but not deleted, and info.txt cannot be written.
                </Typography>
              </Alert>
            )}
          </Box>
        )}
      </Card>

      {selectedBag && rootId !== null && taskId !== null ? (
        <BagDetail
          key={`${rootId}|${taskId}|${selectedBag}`}
          active={active}
          root={rootId}
          task={taskId}
          bagName={selectedBag}
          stageLabels={stageLabels}
          stageLabelsSource={bagsData?.stage_labels_source}
          writable={writable}
          onSaved={refresh}
          onRequestDelete={setDeleteTarget}
          onDirtyChange={setDetailDirty}
          onEditExperiment={() => setExperimentOpen(true)}
          onNotify={onNotify}
        />
      ) : (
        <Card>
          <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
            <Typography variant="subtitle2" color="text.secondary">Review</Typography>
            <Typography variant="body2" color="text.secondary">
              {bagsData && !allBags.length
                ? 'This experiment folder has no bags.'
                : 'Pick an experiment and a bag above to play it back, check its trajectory and gripper, and mark its stages.'}
            </Typography>
            <Typography variant="caption" color="text.secondary">
              Keyboard: ← / → step one frame (with Shift: ten), Space plays at the recorded speed.
            </Typography>
          </CardContent>
        </Card>
      )}

      {bagsData && taskId !== null && (
        <ExperimentDialog
          open={experimentOpen}
          onClose={() => setExperimentOpen(false)}
          root={rootId}
          task={taskId}
          taskLabel={currentTask?.label ?? taskId}
          stageLabels={stageLabels}
          stageLabelsSource={bagsData.stage_labels_source}
          taskAnnotation={bagsData.task_annotation}
          infoFields={bagsData.info_fields ?? EMPTY}
          writable={writable}
          onSaved={handleExperimentSaved}
          onNotify={onNotify}
        />
      )}

      <ConfirmDialog
        open={Boolean(deleteTarget)}
        title="Delete this bag?"
        confirmLabel="Move to trash"
        confirmColor="error"
        busy={deleting}
        onCancel={() => setDeleteTarget(null)}
        onConfirm={handleDeleteConfirmed}
      >
        <Typography variant="body2" sx={{ mb: 1.5 }}>
          <strong>{deleteTarget?.name}</strong>
          {currentTask ? <> in <strong>{currentTask.label}</strong></> : null} will be removed from the experiment
          folder and will no longer be part of any training set built from it.
        </Typography>
        <Alert severity="warning">
          <Typography variant="caption">
            It is moved to <code>.trash/</code> inside the bag root, not erased, and can be restored by moving
            the folder back. Its annotation is kept.
          </Typography>
        </Alert>
      </ConfirmDialog>

      <ConfirmDialog
        open={Boolean(pendingAction)}
        title="Discard unsaved changes?"
        confirmLabel="Discard"
        confirmColor="warning"
        onCancel={() => setPendingAction(null)}
        onConfirm={handleDiscardConfirmed}
      >
        <Typography variant="body2">
          The annotation of <strong>{selectedBag}</strong> has changes that are not saved yet.
        </Typography>
      </ConfirmDialog>
    </>
  );
}
