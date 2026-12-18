import React from 'react';
import {
  Button,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
} from '@mui/material';

// Same shape as SafetyConfirmDialog, generalised for the annotation tab's two questions: delete a
// bag, and discard unsaved edits. Cancel takes the initial focus, so an Enter pressed out of habit
// never confirms something destructive.
export default function ConfirmDialog({
  open,
  title,
  children,
  confirmLabel,
  confirmColor = 'primary',
  cancelLabel = 'Cancel',
  busy = false,
  onCancel,
  onConfirm,
  container,
}) {
  return (
    <Dialog
      open={open}
      onClose={busy ? undefined : onCancel}
      maxWidth="xs"
      fullWidth
      container={container}
      // Undefined (the default, document.body) everywhere except the demo tab's fullscreen: the
      // Fullscreen API only paints one element and its descendants, so a dialog portalled to body
      // - a sibling, not a descendant - would open invisibly there. DemoTab passes its own root.
    >
      <DialogTitle>{title}</DialogTitle>
      <DialogContent>{children}</DialogContent>
      <DialogActions>
        <Button onClick={onCancel} disabled={busy} autoFocus>
          {cancelLabel}
        </Button>
        <Button
          variant="contained"
          color={confirmColor}
          onClick={onConfirm}
          disabled={busy}
          startIcon={busy ? <CircularProgress size={14} color="inherit" /> : null}
        >
          {confirmLabel}
        </Button>
      </DialogActions>
    </Dialog>
  );
}
