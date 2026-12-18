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

export default function TaskSelector({ tasks, currentTask, disabled, onSelectTask, onCreateTask, onEditTask }) {
  const taskNames = Object.keys(tasks || {}).sort();
  const editDisabled = disabled || !currentTask;

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Typography variant="subtitle2" color="text.secondary">Task</Typography>
        <Box sx={{ display: 'flex', gap: 1 }}>
          <FormControl size="small" fullWidth disabled={disabled}>
            <InputLabel id="task-select-label">Select a task</InputLabel>
            <Select
              labelId="task-select-label"
              label="Select a task"
              value={taskNames.includes(currentTask) ? currentTask : ''}
              onChange={(e) => onSelectTask(e.target.value)}
            >
              {taskNames.length === 0 && (
                <MenuItem value="" disabled>
                  No tasks saved yet
                </MenuItem>
              )}
              {taskNames.map((name) => (
                <MenuItem key={name} value={name}>{name}</MenuItem>
              ))}
            </Select>
          </FormControl>
          <Tooltip title={editDisabled ? "Select a task to edit it" : `Edit '${currentTask}'`}>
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
            New Task
          </Button>
        </Box>
      </CardContent>
    </Card>
  );
}
