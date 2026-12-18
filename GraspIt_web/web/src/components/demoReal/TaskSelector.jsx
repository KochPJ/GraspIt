import React from 'react';
import {
  Box,
  Button,
  Card,
  CardContent,
  FormControl,
  IconButton,
  InputLabel,
  MenuItem,
  Select,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import EditIcon from '@mui/icons-material/Edit';
import PlayCircleOutlineIcon from '@mui/icons-material/PlayCircleOutline';

// episodes: { count (the current task's), hint (why there are none to see, '' where there are) } - their
// button opens the episode view (onShowEpisodes), also while a recording runs.
export default function TaskSelector({
  tasks, currentTask, disabled, onSelectTask, onCreateTask, onEditTask, episodes, onShowEpisodes,
}) {
  const taskNames = Object.keys(tasks || {}).sort();
  const editDisabled = disabled || !currentTask;

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Typography variant="subtitle2" color="text.secondary">Aufgabe</Typography>
        <Box sx={{ display: 'flex', gap: 1 }}>
          <FormControl size="small" fullWidth disabled={disabled}>
            <InputLabel id="task-select-label">Aufgabe wählen</InputLabel>
            <Select
              labelId="task-select-label"
              label="Aufgabe wählen"
              value={taskNames.includes(currentTask) ? currentTask : ''}
              onChange={(e) => onSelectTask(e.target.value)}
            >
              {taskNames.length === 0 && (
                <MenuItem value="" disabled>
                  Noch keine Aufgabe gespeichert
                </MenuItem>
              )}
              {taskNames.map((name) => (
                <MenuItem key={name} value={name}>{name}</MenuItem>
              ))}
            </Select>
          </FormControl>
          <Tooltip title={editDisabled ? 'Erst eine Aufgabe wählen' : `„${currentTask}“ bearbeiten`}>
            <span>
              <IconButton disabled={editDisabled} onClick={() => onEditTask(currentTask)}>
                <EditIcon fontSize="small" />
              </IconButton>
            </span>
          </Tooltip>
          <Button
            variant="outlined"
            startIcon={<AddIcon />}
            disabled={disabled}
            onClick={onCreateTask}
            sx={{ whiteSpace: 'nowrap' }}
          >
            Neue Aufgabe
          </Button>
        </Box>
        <Tooltip title={episodes.hint}>
          <span>
            <Button
              fullWidth
              variant="outlined"
              startIcon={<PlayCircleOutlineIcon />}
              disabled={!!episodes.hint}
              onClick={onShowEpisodes}
            >
              {`Episoden ansehen${episodes.count ? ` (${episodes.count})` : ''}`}
            </Button>
          </span>
        </Tooltip>
      </CardContent>
    </Card>
  );
}
