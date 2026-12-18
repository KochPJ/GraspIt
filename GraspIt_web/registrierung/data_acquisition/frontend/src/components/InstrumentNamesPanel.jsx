import React, { useEffect, useMemo, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  Chip,
  CircularProgress,
  Collapse,
  Divider,
  IconButton,
  MenuItem,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import DeleteOutlineIcon from '@mui/icons-material/DeleteOutline';
import ExpandMoreIcon from '@mui/icons-material/ExpandMore';
import ExpandLessIcon from '@mui/icons-material/ExpandLess';

/**
 * The catalogue-code → spoken-name table.
 *
 * The camera reports instruments as codes — BT266R, BM036R — and those codes are exactly what the
 * voice vocabulary is built from, so without this a command has to be spoken as "nimm BM077R".
 * Here an operator maps each code to what the staff actually call it.
 *
 * Collapsed by default and one line tall: naming is something you do once when a new instrument
 * type shows up, not every session, so it should not compete with the panels you use constantly.
 *
 * Each code also gets where that kind of instrument BELONGS — the second half of a sorting
 * station. Assign "Schere" to Ablageort "Box" and a spoken command to put one anywhere else is
 * refused. Left at "any", which is the default, it may be placed wherever the operator says.
 *
 * A code that is NOT in the table keeps working — it is displayed and spoken as the code itself,
 * and may be placed anywhere. The empty table is the supported default, so this panel is never
 * something you MUST fill in.
 */

// The container id used for "no assignment". Empty string rather than null so it is a valid
// MUI Select value; it is stripped out before the table is sent.
const ANY = '';

// A trailing lone letter is how the system tells two of the same instrument apart on the tray
// ("Schere A" / "Schere B"). It appends that itself, per frame, so a name typed with one already
// on it comes out as "Schere A A".
const TRAILING_LETTER = /\s+[A-Za-z0-9]$/;

export default function InstrumentNamesPanel({
  names, placements, containers = [], onSave, busy,
}) {
  const [open, setOpen] = useState(false);
  // Rows rather than an object: an object keyed by code cannot hold a half-typed new code, and
  // re-keying on every keystroke would move the row out from under the cursor.
  const [rows, setRows] = useState([]);
  const [newCode, setNewCode] = useState('');
  const [newName, setNewName] = useState('');
  const [saving, setSaving] = useState(false);
  const [error, setError] = useState('');

  // One row per code that has a name OR a placement — the two are independent, so a code pinned
  // to an Ablageort without a spoken name still needs a row to be editable.
  const loaded = useMemo(() => {
    const codes = [...new Set([...Object.keys(names || {}), ...Object.keys(placements || {})])];
    return codes.sort().map((code) => ({
      code,
      name: (names || {})[code] || '',
      dest: (placements || {})[code] || ANY,
    }));
  }, [names, placements]);

  // Re-seed from the server whenever it hands us a new table, but not while the panel is closed
  // and untouched — reopening should show what was saved, not a stale draft.
  useEffect(() => { setRows(loaded); setError(''); }, [loaded]);

  const asObject = (list) => Object.fromEntries(
    list.map((r) => [r.code.trim(), r.name.trim()]).filter(([code, name]) => code && name));

  const asPlacements = (list) => Object.fromEntries(
    list.map((r) => [r.code.trim(), r.dest]).filter(([code, dest]) => code && dest));

  const same = (a, b) => JSON.stringify(a) === JSON.stringify(b);
  const dirty = !same(asObject(rows), asObject(loaded))
    || !same(asPlacements(rows), asPlacements(loaded))
    || Boolean(newCode.trim() || newName.trim());

  const setRowField = (index, field, value) => {
    setRows((current) => current.map((r, i) => (i === index ? { ...r, [field]: value } : r)));
  };
  const removeRow = (index) => setRows((current) => current.filter((_, i) => i !== index));

  const addRow = () => {
    const code = newCode.trim();
    if (!code) return;
    setRows((current) => {
      const at = current.findIndex((r) => r.code === code);
      // Typing a code that is already listed edits that row instead of adding a second one that
      // would silently win when the table is flattened back to an object. The existing row's
      // placement is left alone — the add form only carries a name.
      if (at >= 0) return current.map((r, i) => (i === at ? { ...r, name: newName.trim() } : r));
      return [...current, { code, name: newName.trim(), dest: ANY }];
    });
    setNewCode('');
    setNewName('');
  };

  const save = async () => {
    setSaving(true);
    setError('');
    try {
      // Fold a half-entered row in rather than discarding it — losing a name you just typed
      // because you reached for Save instead of Add is a nasty little surprise.
      const pending = newCode.trim()
        ? [...rows.filter((r) => r.code !== newCode.trim()),
           { code: newCode.trim(), name: newName.trim(), dest: ANY }]
        : rows;
      await onSave(asObject(pending), asPlacements(pending));
      setNewCode('');
      setNewName('');
    } catch (e) {
      setError(e?.response?.data?.detail || e.message || 'Could not save the names');
    } finally {
      setSaving(false);
    }
  };

  const cancel = () => {
    setRows(loaded);
    setNewCode('');
    setNewName('');
    setError('');
  };

  // Non-blocking: both of these save fine, they just will not do what the operator expects.
  const named = rows.filter((r) => r.name.trim());
  const duplicated = named
    .map((r) => r.name.trim().toLowerCase())
    .filter((n, i, all) => all.indexOf(n) !== i);
  const suffixed = named.filter((r) => TRAILING_LETTER.test(r.name.trim()));

  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: open ? 1.5 : 0, '&:last-child': { pb: open ? 2 : 1.5 } }}>
        <Box
          onClick={() => setOpen((o) => !o)}
          sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between',
                cursor: 'pointer', userSelect: 'none' }}
        >
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
            <Typography variant="subtitle2" color="text.secondary">
              Instrument names
            </Typography>
            {loaded.length > 0 && (
              <Chip size="small" variant="outlined" label={loaded.length} />
            )}
            {dirty && open && (
              <Chip size="small" color="warning" variant="outlined" label="unsaved" />
            )}
          </Box>
          <IconButton size="small" aria-label={open ? 'Hide names' : 'Show names'}>
            {open ? <ExpandLessIcon fontSize="small" /> : <ExpandMoreIcon fontSize="small" />}
          </IconButton>
        </Box>

        <Collapse in={open} unmountOnExit>
          <Stack spacing={1.5} sx={{ pt: 1 }}>
            {error && (
              <Alert severity="error" onClose={() => setError('')} sx={{ py: 0 }}>
                <Typography variant="caption">{error}</Typography>
              </Alert>
            )}

            {rows.length > 0 && (
              <Stack direction="row" spacing={1} alignItems="center" sx={{ px: 0.5 }}>
                <Typography variant="caption" color="text.secondary"
                            sx={{ width: 84, flexShrink: 0 }}>
                  code
                </Typography>
                <Typography variant="caption" color="text.secondary" sx={{ flex: 1 }}>
                  spoken name
                </Typography>
                <Tooltip title="Where this kind of instrument belongs. Set it and a spoken command to place one anywhere else is refused. Leave it at “any” to allow every Ablageort.">
                  <Typography
                    variant="caption"
                    color="text.secondary"
                    sx={{ width: 130, flexShrink: 0, cursor: 'help',
                          textDecoration: 'underline dotted' }}
                  >
                    belongs in
                  </Typography>
                </Tooltip>
                {/* Keeps the header aligned with the delete button's column. */}
                <Box sx={{ width: 30, flexShrink: 0 }} />
              </Stack>
            )}

            {rows.length > 0 && (
              <Stack divider={<Divider flexItem />} spacing={0.5}>
                {rows.map((row, i) => (
                  <Stack key={row.code} direction="row" spacing={1} alignItems="center"
                         sx={{ py: 0.25 }}>
                    <Typography
                      variant="body2"
                      sx={{ fontFamily: 'monospace', width: 84, flexShrink: 0 }}
                      noWrap
                      title={row.code}
                    >
                      {row.code}
                    </Typography>
                    <TextField
                      size="small"
                      placeholder="spoken name"
                      value={row.name}
                      onChange={(e) => setRowField(i, 'name', e.target.value)}
                      disabled={saving || busy}
                      sx={{ flex: 1 }}
                    />
                    {/* No Tooltip on this control: MUI keeps a tooltip open while a Select's
                        menu is open, so it sits directly over the options being chosen. The
                        explanation lives on the column header instead. */}
                    <TextField
                      select
                      size="small"
                      value={containers.some((c) => c.id === row.dest) ? row.dest : ANY}
                      onChange={(e) => setRowField(i, 'dest', e.target.value)}
                      disabled={saving || busy}
                      sx={{ width: 130, flexShrink: 0 }}
                    >
                      <MenuItem value={ANY}>
                        <em>any</em>
                      </MenuItem>
                      {containers.map((c) => (
                        <MenuItem key={c.id} value={c.id}>{c.name}</MenuItem>
                      ))}
                    </TextField>
                    <Tooltip title="Remove this mapping — the code goes back to being spoken as itself, and may be placed anywhere">
                      <span>
                        <IconButton size="small" disabled={saving || busy}
                                    onClick={() => removeRow(i)}>
                          <DeleteOutlineIcon fontSize="inherit" />
                        </IconButton>
                      </span>
                    </Tooltip>
                  </Stack>
                ))}
              </Stack>
            )}

            <Stack direction="row" spacing={1} alignItems="center">
              <TextField
                size="small"
                placeholder="BT266R"
                value={newCode}
                onChange={(e) => setNewCode(e.target.value)}
                onKeyDown={(e) => { if (e.key === 'Enter') addRow(); }}
                disabled={saving || busy}
                sx={{ width: 110, '& input': { fontFamily: 'monospace' } }}
              />
              <TextField
                size="small"
                placeholder="Schere"
                value={newName}
                onChange={(e) => setNewName(e.target.value)}
                onKeyDown={(e) => { if (e.key === 'Enter') addRow(); }}
                disabled={saving || busy}
                sx={{ flex: 1 }}
              />
              <Button size="small" variant="outlined" startIcon={<AddIcon />}
                      disabled={!newCode.trim() || saving || busy} onClick={addRow}>
                Add
              </Button>
            </Stack>

            {duplicated.length > 0 && (
              <Alert severity="warning" sx={{ py: 0 }}>
                <Typography variant="caption">
                  Two codes share a name. They will letter apart as A and B, but a spoken command
                  can no longer tell the two instrument <strong>types</strong> apart.
                </Typography>
              </Alert>
            )}
            {suffixed.length > 0 && (
              <Alert severity="warning" sx={{ py: 0 }}>
                <Typography variant="caption">
                  &ldquo;{suffixed[0].name.trim()}&rdquo; ends in a letter. The system adds
                  A&nbsp;/&nbsp;B itself when two of a kind are on the tray, so this becomes
                  &ldquo;{suffixed[0].name.trim()} A&rdquo;. Enter the plain name.
                </Typography>
              </Alert>
            )}

            {!containers.length && rows.length > 0 && (
              <Alert severity="info" sx={{ py: 0 }}>
                <Typography variant="caption">
                  No Ablageorte drawn yet, so there is nothing to assign to. Draw one on the
                  stream and it appears here.
                </Typography>
              </Alert>
            )}

            <Typography variant="caption" color="text.secondary">
              A code that is not listed here keeps working — it is shown and spoken as the code
              itself, and may be placed anywhere. Read a code off a detection box on the stream.
              Saving relabels what is already detected straight away. Deleting an Ablageort sets
              anything assigned to it back to “any”.
            </Typography>

            <Stack direction="row" spacing={1} justifyContent="flex-end">
              <Button size="small" onClick={cancel} disabled={!dirty || saving || busy}>
                Cancel
              </Button>
              <Button
                size="small"
                variant="contained"
                onClick={save}
                disabled={!dirty || saving || busy}
                startIcon={saving ? <CircularProgress size={14} /> : null}
              >
                Save
              </Button>
            </Stack>
          </Stack>
        </Collapse>
      </CardContent>
    </Card>
  );
}
