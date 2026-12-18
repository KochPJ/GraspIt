import React, { useCallback, useEffect, useState } from 'react';
import {
  Alert, Button, Stack, TextField, Typography,
} from '@mui/material';
import { getAlignment, setAlignment } from '../../api/registrierung';

// The teleop controller's Aufricht-Grenze (moveit_servo_il_controller's z_alignment_threshold):
// below this TCP height it turns the gripper upright - also right after a grasp move, once
// ur_mover hands the arm back. Read and set live on that node; nothing remembers it here, the node
// is the truth. Used by the calibration tab's grasp panel and by the acquisition tab's grasp
// recording panel, so both show and set the same value.
//
// `leading` is rendered first in the field's row (the grasp panel's Sicherheitshöhe sits there).
// `hint` replaces the default explanation below the row. `disabled` locks field and button.

const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;

export default function AlignmentControl({
  onNotify, leading = null, hint = null, disabled = false,
}) {
  const [alignment, setAlignmentInfo] = useState(null);
  // The edited text, null while the field shows the controller's live value.
  const [alignText, setAlignText] = useState(null);
  const [busy, setBusy] = useState(false);

  const refreshAlignment = useCallback(async () => {
    try {
      setAlignmentInfo(await getAlignment());
    } catch (e) {
      setAlignmentInfo({ threshold_m: null, message: errorText(e, 'Aufricht-Grenze unbekannt') });
    }
  }, []);

  useEffect(() => { refreshAlignment(); }, [refreshAlignment]);

  const liveAlignMm = alignment?.threshold_m != null ? alignment.threshold_m * 1000 : null;
  const alignShown = alignText ?? (liveAlignMm != null ? String(Number(liveAlignMm.toFixed(1))) : '');
  const alignMm = Number.parseFloat(alignShown);
  const alignValid = alignment?.min_m != null && Number.isFinite(alignMm)
    && alignMm >= alignment.min_m * 1000 && alignMm <= alignment.max_m * 1000;
  const alignChanged = alignText != null && liveAlignMm != null
    && Math.abs(alignMm - liveAlignMm) > 1e-6;

  const applyAlignment = async () => {
    setBusy(true);
    try {
      const result = await setAlignment(alignMm / 1000);
      setAlignmentInfo(result);
      setAlignText(null);
      onNotify(`Aufricht-Grenze jetzt ${(result.threshold_m * 1000).toFixed(1)} mm`);
    } catch (e) {
      onNotify(errorText(e, 'Aufricht-Grenze konnte nicht gesetzt werden'));
    } finally {
      setBusy(false);
    }
  };

  return (
    <>
      <Stack direction="row" alignItems="flex-start" sx={{ gap: 1, flexWrap: 'wrap' }}>
        {leading}
        <TextField
          label="Aufricht-Grenze TCP z (mm)"
          type="number"
          size="small"
          value={alignShown}
          error={alignText != null && !alignValid}
          helperText={liveAlignMm != null ? `Aktiv: ${liveAlignMm.toFixed(1)} mm` : 'Aktiv: –'}
          inputProps={{
            min: alignment?.min_m != null ? alignment.min_m * 1000 : undefined,
            max: alignment?.max_m != null ? alignment.max_m * 1000 : undefined,
            step: 1,
          }}
          onFocus={() => { if (alignText == null) refreshAlignment(); }}
          onChange={(e) => setAlignText(e.target.value)}
          onKeyDown={(e) => {
            if (e.key === 'Enter' && !disabled && alignValid && alignChanged && !busy) {
              applyAlignment();
            }
          }}
          disabled={disabled || liveAlignMm == null}
          sx={{ width: 210 }}
        />
        <Button
          size="small"
          variant="outlined"
          disabled={disabled || !alignValid || !alignChanged || busy}
          onClick={applyAlignment}
          sx={{ mt: 0.5 }}
        >
          Setzen
        </Button>
      </Stack>
      {alignment?.message ? (
        <Alert severity="warning" sx={{ py: 0 }}>
          Aufricht-Grenze nicht verfügbar: {alignment.message}
        </Alert>
      ) : (
        <Typography variant="caption" color="text.secondary">
          {hint ?? (
            'Liegt der TCP tiefer als die Aufricht-Grenze, dreht der Teleop-Regler den Greifer '
            + 'senkrecht - auch direkt nach „Anfahren“, um den Flansch (die Fingerspitzen wandern '
            + 'dabei seitlich). Standard 10 mm; −50 mm schaltet es praktisch aus. Gilt sofort, auch '
            + 'für SpaceMouse und Policy, bis moveit_servo_il_controller neu startet. Steht der '
            + 'Greifer gerade schräg unter der neuen Grenze, richtet er sich sofort auf.'
          )}
          {alignment?.constraints === false
            ? ' Zurzeit wirkungslos: enable_coordinate_constraints ist aus.' : ''}
        </Typography>
      )}
    </>
  );
}
