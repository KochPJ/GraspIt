import React, { useMemo, useState } from 'react';
import {
  Box,
  Card,
  CardContent,
  Checkbox,
  Chip,
  FormControlLabel,
  IconButton,
  InputAdornment,
  List,
  ListItem,
  ListItemIcon,
  ListItemText,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import ChevronLeftIcon from '@mui/icons-material/ChevronLeft';
import ChevronRightIcon from '@mui/icons-material/ChevronRight';
import ClearIcon from '@mui/icons-material/Clear';
import SearchIcon from '@mui/icons-material/Search';

// Maps a backend rate status (see topic_rates() in api_server.py) to the outline the
// operator is meant to read at a glance while a recording runs. Deliberately only two
// alarming colours: red means no data is reaching the bag at all, yellow means the
// stream is degraded (under half the rate this same topic sustained earlier in this
// recording). Healthy topics stay unoutlined so the eye goes straight to the bad ones.
const RATE_STYLES = {
  ok: { color: 'success.main', chip: 'success' },
  low: { color: 'warning.main', chip: 'warning' },
  dead: { color: 'error.main', chip: 'error' },
  unknown: { color: 'text.disabled', chip: 'default' },
};

function formatHz(hz) {
  if (hz === null || hz === undefined) return '—';
  if (hz === 0) return '0 Hz';
  if (hz < 10) return `${hz.toFixed(1)} Hz`;
  return `${Math.round(hz)} Hz`;
}

function rateTooltip(rate) {
  if (!rate) return 'Warte auf die erste Messung …';
  if (rate.status === 'unknown') {
    return `Rate nicht messbar - ${rate.detail || 'Nachrichtentyp nicht verfügbar'}`;
  }
  if (rate.status === 'dead') {
    return rate.monitored
      ? 'Keine Nachricht in den letzten 10 s - dieses Topic kommt nicht im Bag an'
      : `Wird nicht veröffentlicht - ${rate.detail || 'kein Publisher auf diesem Topic'}`;
  }
  const base = rate.baseline_hz ? ` (Höchstwert dieser Aufnahme: ${formatHz(rate.baseline_hz)})` : '';
  return rate.status === 'low'
    ? `Gedrosselt: ${formatHz(rate.hz)}, unter der Hälfte der üblichen Rate${base}`
    : `Sendet mit ${formatHz(rate.hz)}${base}`;
}

export default function TopicsPanel({
  topics,
  selected,
  collapsed,
  onToggleCollapse,
  recording = false,
  topicRates = {},
}) {
  const [filter, setFilter] = useState('');
  const [selectedOnly, setSelectedOnly] = useState(false);
  const selectedSet = new Set(selected || []);
  // `topics` is the backend's full known-topic list (accumulated over the node's
  // lifetime, each tagged `live`), so a topic that drops off the ROS graph stays
  // visible here instead of vanishing the moment it's unchecked.
  //
  // Computed unconditionally (even while collapsed, when it's unused) so the
  // useMemo call stays on every render — hooks can't be called conditionally.
  const sortedTopics = useMemo(
    () => [...topics].sort((a, b) => a.name.localeCompare(b.name)),
    [topics],
  );
  const needle = filter.trim().toLowerCase();
  // While recording, the panel is a monitoring view of exactly what is being captured —
  // the full ROS graph is noise at that point, and the operator's question is only ever
  // "is everything I asked for actually flowing?". Outside a recording it stays the
  // browse-everything list it was, with the manual "selected only" toggle.
  //
  // The recording list is built from the *selection*, not from `topics`: a selected
  // topic that no node has ever published is absent from the discovered-topic list
  // entirely, and that is precisely the failure worth showing — filtering `topics`
  // would silently omit the one row the operator needs to see.
  const recordingRows = useMemo(() => {
    const known = new Map(topics.map((t) => [t.name, t]));
    return [...(selected || [])]
      .sort((a, b) => a.localeCompare(b))
      .map((name) => known.get(name) || { name, types: [], live: false });
  }, [topics, selected]);

  const displayTopics = (recording ? recordingRows : sortedTopics)
    .filter((t) => !needle || t.name.toLowerCase().includes(needle))
    .filter((t) => recording || !selectedOnly || selectedSet.has(t.name));
  const liveCount = topics.filter((t) => t.live).length;
  const problemCount = recording
    ? [...selectedSet].filter((name) => {
      const s = topicRates[name]?.status;
      return s === 'dead' || s === 'low';
    }).length
    : 0;

  if (collapsed) {
    const collapsedHint = recording
      ? `Topics zeigen - ${selectedSet.size} in der Aufnahme${problemCount ? `, ${problemCount} mit Problemen` : ', alle in Ordnung'}`
      : `Topics zeigen - ${selectedSet.size} gewählt`;
    return (
      <Card
        sx={{
          height: '100%',
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'center',
          // The whole collapsed strip turns red so a dying topic is still noticeable
          // with the panel hidden — otherwise collapsing the panel hides the alarm.
          ...(problemCount ? { border: '2px solid', borderColor: 'error.main' } : null),
        }}
      >
        <Tooltip title={collapsedHint} placement="left">
          <IconButton onClick={onToggleCollapse} size="small">
            <ChevronLeftIcon />
          </IconButton>
        </Tooltip>
      </Card>
    );
  }

  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column' }}>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1, height: '100%', minHeight: 0 }}>
        <Box sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
          <Typography variant="subtitle2" color="text.secondary">
            {recording
              ? `Aufnahme - ${selectedSet.size} Topics${problemCount ? ` · ${problemCount} mit Problemen` : ''}`
              : `Topics - ${selectedSet.size} gewählt · ${liveCount} live`}
            {needle && ` · ${displayTopics.length} angezeigt`}
          </Typography>
          <Tooltip title="Topics ausblenden">
            <IconButton onClick={onToggleCollapse} size="small">
              <ChevronRightIcon fontSize="small" />
            </IconButton>
          </Tooltip>
        </Box>

        <TextField
          size="small"
          placeholder="Topics filtern …"
          value={filter}
          onChange={(e) => setFilter(e.target.value)}
          InputProps={{
            startAdornment: (
              <InputAdornment position="start">
                <SearchIcon fontSize="small" />
              </InputAdornment>
            ),
            endAdornment: filter && (
              <InputAdornment position="end">
                <IconButton size="small" onClick={() => setFilter('')} edge="end">
                  <ClearIcon fontSize="small" />
                </IconButton>
              </InputAdornment>
            ),
          }}
        />

        {!recording && (
          <FormControlLabel
            sx={{ ml: 0 }}
            control={
              <Checkbox
                size="small"
                checked={selectedOnly}
                onChange={(e) => setSelectedOnly(e.target.checked)}
              />
            }
            label={<Typography variant="body2">Nur gewählte</Typography>}
          />
        )}

        <Typography variant="caption" color="text.secondary">
          {recording
            ? 'Rate über die letzten 10 s. Gelb: unter der Hälfte der üblichen Rate, rot: keine Daten.'
            : 'Die Auswahl gehört zur Aufgabe - ändern über „Aufgabe bearbeiten“.'}
        </Typography>

        <Box sx={{ flex: 1, overflow: 'auto', minHeight: 0 }}>
          {displayTopics.length === 0 && (
            <Typography variant="body2" color="text.secondary">
              {recording && needle
                ? 'Kein aufgenommenes Topic passt zum Filter.'
                : recording
                  ? 'Es wird kein Topic aufgenommen.'
                  : selectedOnly && needle
                    ? 'Kein gewähltes Topic passt zum Filter.'
                    : selectedOnly
                      ? 'Kein Topic gewählt.'
                      : needle
                        ? 'Kein Topic passt zum Filter.'
                        : 'Noch keine Topics gefunden.'}
            </Typography>
          )}
          <List dense disablePadding>
            {displayTopics.map((t) => {
              const rate = recording ? topicRates[t.name] : null;
              const style = rate ? RATE_STYLES[rate.status] : null;
              // Only the two problem states get an outline; 'ok' would otherwise paint
              // the whole list green and drown out the one row that matters.
              const outlined = rate && (rate.status === 'low' || rate.status === 'dead');
              return (
                <ListItem
                  key={t.name}
                  disableGutters
                  disablePadding
                  sx={{
                    opacity: recording || t.live ? 1 : 0.55,
                    borderRadius: 1,
                    border: '2px solid',
                    borderColor: outlined ? style.color : 'transparent',
                    px: outlined ? 0.5 : 0,
                    mb: recording ? 0.5 : 0,
                  }}
                >
                  {!recording && (
                    <ListItemIcon sx={{ minWidth: 32 }}>
                      <Checkbox edge="start" size="small" checked={selectedSet.has(t.name)} disabled />
                    </ListItemIcon>
                  )}
                  <Tooltip
                    title={recording
                      ? rateTooltip(rate)
                      : (t.live ? (t.types || []).join(', ') : 'Gerade kein Publisher')}
                    placement="right"
                  >
                    <ListItemText
                      primary={t.name}
                      secondary={recording
                        ? ((t.types || [])[0] || 'nie im ROS-Graph gesehen')
                        : (t.live ? (t.types || [])[0] : 'nicht live')}
                      primaryTypographyProps={{ variant: 'body2', noWrap: true }}
                      secondaryTypographyProps={{ variant: 'caption', noWrap: true }}
                    />
                  </Tooltip>
                  {recording && (
                    <Tooltip title={rateTooltip(rate)} placement="left">
                      <Chip
                        size="small"
                        color={style ? style.chip : 'default'}
                        variant={rate && rate.status === 'ok' ? 'outlined' : 'filled'}
                        label={rate && rate.status === 'unknown' ? 'n/a' : formatHz(rate?.hz)}
                        sx={{ ml: 1, minWidth: 68, fontVariantNumeric: 'tabular-nums' }}
                      />
                    </Tooltip>
                  )}
                </ListItem>
              );
            })}
          </List>
        </Box>
      </CardContent>
    </Card>
  );
}
