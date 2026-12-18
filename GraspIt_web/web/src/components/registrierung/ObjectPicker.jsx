import React, {
  useCallback, useEffect, useMemo, useRef, useState,
} from 'react';
import {
  Alert,
  Box,
  Button,
  ButtonBase,
  Checkbox,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  FormControlLabel,
  Stack,
  TextField,
  Typography,
} from '@mui/material';
import { calibObjectThumbUrl, getCalibObjects } from '../../api/registrierung';

// "Objekte wählen": which objects stand in the scene of the next "Start + Fotos". The replay writes
// them as metadata.json into the run folder it creates (label.py's format - this replaces running
// label.py next to the GUI). The catalog is CALIB_LABELS_DIR (by default registrierung/labels): one
// image per object, the file name is the label.
//
// Like label.py, a random suggestion of min..max objects is drawn once and stays highlighted until
// "Neu würfeln"; "Vorschlag übernehmen" makes it the selection. Selection, suggestion and notes
// are kept in localStorage, so they survive switching tabs and reloading, and stay for the next run.

const STORAGE_KEY = 'calib.objectSelection';
const RING = '#ff9f1c';
const SUGGEST_BG = '#fff3d4';
const SUGGEST_FG = '#8a5300';

export const SELECTION_EMPTY = {
  selected: [], suggested: [], min: 5, max: 10, notes: '',
};

// "Tasse_1/Tasse_1.jpg" -> "Tasse_1", as the backend names it.
export const objectLabel = (key) => key.split('/').pop().replace(/\.[^.]+$/, '');

const keyList = (v) => (Array.isArray(v) ? [...new Set(v.filter((k) => typeof k === 'string'))] : []);
const count = (v, fallback) => (Number.isInteger(v) && v >= 0 ? v : fallback);

const sanitize = (stored) => {
  const v = stored && typeof stored === 'object' ? stored : {};
  return {
    selected: keyList(v.selected),
    suggested: keyList(v.suggested),
    min: count(v.min, SELECTION_EMPTY.min),
    max: count(v.max, SELECTION_EMPTY.max),
    notes: typeof v.notes === 'string' ? v.notes : '',
  };
};

/** [selection, setSelection], persisted. setSelection takes a value or an updater function. */
export function useObjectSelection() {
  const [value, setValue] = useState(() => {
    try {
      return sanitize(JSON.parse(window.localStorage.getItem(STORAGE_KEY)));
    } catch {
      return SELECTION_EMPTY;
    }
  });
  useEffect(() => {
    window.localStorage.setItem(STORAGE_KEY, JSON.stringify(value));
  }, [value]);
  return [value, setValue];
}

// What startReplay sends as `labels`.
export const selectionLabels = (value) => ({
  objects: value.selected,
  suggested: value.suggested,
  suggest_range: [Math.min(value.min, value.max), Math.max(value.min, value.max)],
  notes: value.notes,
});

// k random keys, min <= k <= max (clamped to what there is).
const drawRandom = (keys, min, max) => {
  const lo = Math.max(0, Math.min(Math.min(min, max), keys.length));
  const hi = Math.max(lo, Math.min(Math.max(min, max), keys.length));
  const k = lo + Math.floor(Math.random() * (hi - lo + 1));
  const pool = [...keys];
  for (let i = 0; i < k; i += 1) {
    const j = i + Math.floor(Math.random() * (pool.length - i));
    [pool[i], pool[j]] = [pool[j], pool[i]];
  }
  return pool.slice(0, k);
};

const shortList = (labels, max = 8) => labels.slice(0, max).join(', ') + (labels.length > max ? ' …' : '');

// The labels of `keys`, sorted like metadata.json lists them.
export const sortedLabels = (keys) => keys.map(objectLabel)
  .sort((a, b) => a.toLowerCase().localeCompare(b.toLowerCase()));

function ObjectTile({ obj, selected, suggested, onToggle }) {
  let bg = 'grey.100';
  let fg = 'text.primary';
  if (selected) {
    bg = 'primary.main';
    fg = 'primary.contrastText';
  } else if (suggested) {
    bg = SUGGEST_BG;
    fg = SUGGEST_FG;
  }
  return (
    <ButtonBase
      onClick={() => onToggle(obj.key)}
      focusRipple
      sx={{
        display: 'flex',
        flexDirection: 'column',
        alignItems: 'stretch',
        p: 0.75,
        borderRadius: 1,
        bgcolor: bg,
        color: fg,
        border: 2,
        borderColor: selected ? 'primary.dark' : 'transparent',
        outline: suggested ? `3px solid ${RING}` : 'none',
        outlineOffset: -1,
      }}
    >
      <Box
        component="img"
        src={calibObjectThumbUrl(obj.key)}
        alt=""
        loading="lazy"
        sx={{
          width: '100%', aspectRatio: '3 / 4', objectFit: 'contain', bgcolor: 'common.white', borderRadius: 0.5,
        }}
      />
      <Typography variant="body2" sx={{ fontWeight: 600, mt: 0.5, wordBreak: 'break-word' }}>
        {obj.label}
      </Typography>
      <Typography variant="caption" sx={{ minHeight: '1.5em', color: selected ? 'inherit' : SUGGEST_FG }}>
        {suggested ? '★ Vorschlag' : ' '}
      </Typography>
    </ButtonBase>
  );
}

/**
 * The selection window. `value`/`onChange` as useObjectSelection returns them; onChange must take
 * updater functions too (the catalog arrives asynchronously).
 */
export default function ObjectPickerDialog({
  open, value, onChange, onClose, onNotify,
}) {
  const [catalog, setCatalog] = useState(null);
  const [loading, setLoading] = useState(false);
  const [search, setSearch] = useState('');
  const [onlySuggested, setOnlySuggested] = useState(false);

  const load = useCallback(async () => {
    setLoading(true);
    try {
      const data = await getCalibObjects();
      setCatalog(data);
      if (!data.available) return;
      const keys = data.objects.map((o) => o.key);
      const known = new Set(keys);
      // Drop what has left the catalog; draw the session's suggestion if there is none yet.
      onChange((v) => {
        const suggested = v.suggested.filter((k) => known.has(k));
        return {
          ...v,
          selected: v.selected.filter((k) => known.has(k)),
          suggested: suggested.length ? suggested : drawRandom(keys, v.min, v.max),
        };
      });
    } catch (e) {
      onNotify(e?.response?.data?.detail || e?.message || 'Objektkatalog konnte nicht gelesen werden');
    } finally {
      setLoading(false);
    }
  }, [onChange, onNotify]);

  // Fresh each time the window opens (images may have been added); only then, not on every
  // change of `load`.
  const loadRef = useRef(load);
  loadRef.current = load;
  useEffect(() => {
    if (open) loadRef.current();
  }, [open]);

  const objects = catalog?.objects || [];
  const keys = useMemo(() => objects.map((o) => o.key), [objects]);
  const selected = useMemo(() => new Set(value.selected), [value.selected]);
  const suggested = useMemo(() => new Set(value.suggested), [value.suggested]);

  const term = search.trim().toLowerCase();
  const visible = objects.filter((o) => (!term || o.label.toLowerCase().includes(term))
    && (!onlySuggested || suggested.has(o.key)));

  const toggle = (key) => onChange((v) => ({
    ...v,
    selected: v.selected.includes(key) ? v.selected.filter((k) => k !== key) : [...v.selected, key],
  }));

  const rangeField = (label, field) => (
    <TextField
      label={label}
      type="number"
      size="small"
      value={value[field]}
      inputProps={{ min: 0, max: objects.length || undefined, step: 1 }}
      onChange={(e) => {
        const parsed = Number.parseInt(e.target.value, 10);
        onChange((v) => ({ ...v, [field]: Number.isNaN(parsed) ? 0 : Math.max(0, parsed) }));
      }}
      sx={{ width: 90 }}
    />
  );

  const suggestedLabels = sortedLabels(value.suggested);
  const selectedLabels = sortedLabels(value.selected);
  const accepted = value.suggested.length > 0 && value.selected.length === value.suggested.length
    && value.selected.every((k) => suggested.has(k));

  return (
    <Dialog open={open} onClose={onClose} maxWidth="lg" fullWidth PaperProps={{ sx: { height: '90vh' } }}>
      <DialogTitle sx={{ pb: 1 }}>
        Objekte wählen
        <Typography variant="body2" color="text.secondary">
          Kommt bei „Start + Fotos“ als metadata.json in den neuen Ordner unter captures/.
        </Typography>
      </DialogTitle>
      <DialogContent dividers sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        {catalog && !catalog.available && (
          <Alert severity="error">
            Objektkatalog {catalog.root} nicht gefunden - ist CALIB_LABELS_DIR (.env, sonst
            registrierung/labels) in den Container registrierung eingebunden?
          </Alert>
        )}
        {catalog?.duplicates?.length > 0 && (
          <Alert severity="warning" sx={{ py: 0 }}>
            Mehrere Bilder mit gleichem Namen: {catalog.duplicates.join(', ')}
          </Alert>
        )}

        <Stack direction="row" spacing={1} alignItems="center" flexWrap="wrap" useFlexGap>
          <TextField
            label="Suche"
            size="small"
            autoFocus
            value={search}
            onChange={(e) => setSearch(e.target.value)}
            sx={{ width: 220 }}
          />
          <FormControlLabel
            control={<Checkbox checked={onlySuggested} onChange={(e) => setOnlySuggested(e.target.checked)} />}
            label="nur Vorschlag zeigen"
          />
          <Box sx={{ flex: 1 }} />
          <Typography variant="body2" color="text.secondary">
            Angezeigt: {visible.length}/{objects.length}
          </Typography>
          {loading && <CircularProgress size={18} />}
        </Stack>

        <Stack
          direction="row"
          spacing={1}
          alignItems="center"
          flexWrap="wrap"
          useFlexGap
          sx={{ p: 1, borderRadius: 1, bgcolor: SUGGEST_BG, outline: `2px solid ${RING}` }}
        >
          <Typography variant="body2" sx={{ color: SUGGEST_FG, fontWeight: 600 }}>
            ★ Zufallsvorschlag
          </Typography>
          {rangeField('min', 'min')}
          {rangeField('max', 'max')}
          <Button
            size="small"
            variant="outlined"
            disabled={!keys.length}
            onClick={() => onChange((v) => ({ ...v, suggested: drawRandom(keys, v.min, v.max) }))}
          >
            Neu würfeln
          </Button>
          <Button
            size="small"
            variant="contained"
            color="warning"
            disabled={!value.suggested.length || accepted}
            onClick={() => onChange((v) => ({ ...v, selected: [...v.suggested] }))}
          >
            Vorschlag übernehmen
          </Button>
          <Typography variant="body2" sx={{ color: SUGGEST_FG, flexBasis: '100%' }}>
            {suggestedLabels.length
              ? `${suggestedLabels.length} Objekte: ${shortList(suggestedLabels, 12)}`
              : 'Kein Vorschlag.'}
          </Typography>
        </Stack>

        <TextField
          label="Notizen (in metadata.json)"
          size="small"
          value={value.notes}
          onChange={(e) => {
            const notes = e.target.value;
            onChange((v) => ({ ...v, notes }));
          }}
          fullWidth
        />

        <Box
          sx={{
            flex: 1,
            minHeight: 0,
            overflowY: 'auto',
            display: 'grid',
            gridTemplateColumns: 'repeat(auto-fill, minmax(140px, 1fr))',
            gap: 1,
            alignContent: 'start',
            p: 0.5,
          }}
        >
          {visible.map((o) => (
            <ObjectTile
              key={o.key}
              obj={o}
              selected={selected.has(o.key)}
              suggested={suggested.has(o.key)}
              onToggle={toggle}
            />
          ))}
          {catalog && !visible.length && (
            <Typography color="text.secondary">Keine Objekte{term ? ` mit „${search.trim()}“` : ''}.</Typography>
          )}
        </Box>
      </DialogContent>
      <DialogActions sx={{ justifyContent: 'space-between', gap: 1 }}>
        <Typography variant="body2" sx={{ px: 1, minWidth: 0 }} noWrap title={selectedLabels.join(', ')}>
          Gewählt: {selectedLabels.length}
          {selectedLabels.length ? ` - ${shortList(selectedLabels, 10)}` : ''}
        </Typography>
        <Stack direction="row" spacing={1}>
          <Button
            color="inherit"
            disabled={!value.selected.length}
            onClick={() => onChange((v) => ({ ...v, selected: [] }))}
          >
            Auswahl leeren
          </Button>
          <Button variant="contained" onClick={onClose}>Fertig</Button>
        </Stack>
      </DialogActions>
    </Dialog>
  );
}
