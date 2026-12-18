import React from 'react';
import {
  Accordion,
  AccordionDetails,
  AccordionSummary,
  Autocomplete,
  Box,
  Button,
  Card,
  CardContent,
  Checkbox,
  Chip,
  FormControlLabel,
  FormHelperText,
  MenuItem,
  TextField,
  Typography,
} from '@mui/material';
import ExpandMoreIcon from '@mui/icons-material/ExpandMore';

// The form for an Isaac Sim script's argparse options. Which options exist, their type,
// choices, default and help text come from the script (GET /api/<service>/options); the page
// only adds wording: German `labels`, `choiceLabels`, `placeholders`, `defaultChoice` (what an
// empty select means) and `suggestions` (values offered for a text option, any other typed in) -
// and `locked`: options another one decides for now, { dest: why }, shown disabled; `hidden`: options
// the page sets itself, left out of the form; `choices`: a select for a text option, its choices
// the page's (what they are depends on other values, e.g. the tests of the chosen test set).
// An option without a label shows under its argparse name. Options the script put in an argparse
// group of their own come after the others, one collapsed section per group (`groupLabels`: its
// title on the page), which says how many of its values differ from the script's defaults. With
// `ungroupedLabel` the other options get such a section too, the first one and open from the start.

function OptionField({
  option, value, values, onChange, disabled: formDisabled, wording,
}) {
  const label = wording.labels[option.dest] || option.dest;
  const lock = wording.locked[option.dest];
  const disabled = formDisabled || !!lock;
  const helper = lock ? `${lock} · ${option.flags.join(', ')}` : `${option.flags.join(', ')} · ${option.help}`;

  if (option.kind === 'flag') {
    // A livestream is always headless, whatever --headless says.
    const forced = option.dest === 'headless' && values.livestream && values.livestream !== 'none';
    return (
      <Box>
        <FormControlLabel
          control={(
            <Checkbox
              size="small"
              checked={forced || !!value}
              onChange={(e) => onChange(e.target.checked)}
              disabled={disabled || forced}
            />
          )}
          label={label}
        />
        <FormHelperText sx={{ mt: -0.5, ml: 4 }}>
          {forced ? `Mit Livestream immer headless · ${helper}` : helper}
        </FormHelperText>
      </Box>
    );
  }

  const pageChoices = wording.choices[option.dest];
  if (option.kind === 'choice' || pageChoices) {
    const names = wording.choiceLabels[option.dest] || {};
    const choices = pageChoices || option.choices;
    return (
      <TextField
        select
        size="small"
        fullWidth
        label={label}
        value={value ?? ''}
        onChange={(e) => onChange(e.target.value)}
        disabled={disabled}
        helperText={helper}
      >
        {option.default == null && <MenuItem value="">{wording.defaultChoice[option.dest] || '– Standard –'}</MenuItem>}
        {pageChoices && value && !choices.includes(value) && <MenuItem value={value}>{`${value} (gibt es nicht)`}</MenuItem>}
        {choices.map((choice) => (
          <MenuItem key={choice} value={choice}>{names[choice] || choice}</MenuItem>
        ))}
      </TextField>
    );
  }

  const suggestions = wording.suggestions[option.dest];
  if (suggestions) {
    return (
      <Autocomplete
        freeSolo
        size="small"
        options={suggestions}
        inputValue={value ?? ''}
        onInputChange={(_e, text) => onChange(text)}
        disabled={disabled}
        renderInput={(params) => (
          <TextField {...params} label={label} placeholder={wording.placeholders[option.dest]} helperText={helper} />
        )}
      />
    );
  }

  const numeric = option.kind === 'int' || option.kind === 'float';
  return (
    <TextField
      size="small"
      fullWidth
      label={label}
      value={value ?? ''}
      onChange={(e) => onChange(e.target.value)}
      disabled={disabled}
      type={numeric ? 'number' : 'text'}
      inputProps={numeric ? { step: option.kind === 'float' ? 'any' : 1 } : undefined}
      placeholder={wording.placeholders[option.dest]}
      helperText={helper}
    />
  );
}

// Whether a form value is not the script's default (an empty field is the default).
function changed(option, value) {
  if (option.kind === 'flag') return !!value !== !!option.default;
  if (value === '' || value == null) return false;
  if (option.kind === 'int' || option.kind === 'float') return Number(value) !== option.default;
  return value !== option.default;
}

function OptionGroup({
  title, options, values, onChange, disabled, wording, defaultExpanded = false,
}) {
  const count = options.filter((o) => changed(o, values[o.dest])).length;
  return (
    <Accordion disableGutters defaultExpanded={defaultExpanded} variant="outlined" sx={{ '&:before': { display: 'none' }, borderRadius: 1 }}>
      <AccordionSummary expandIcon={<ExpandMoreIcon />} sx={{ minHeight: 40, '& .MuiAccordionSummary-content': { my: 0.75, gap: 1, alignItems: 'center' } }}>
        <Typography variant="body2" sx={{ fontWeight: 600, flex: 1 }}>{title}</Typography>
        {count > 0 && <Chip size="small" color="primary" variant="outlined" label={`${count} geändert`} />}
      </AccordionSummary>
      <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1.5, pt: 0.5 }}>
        {options.map((option) => (
          <OptionField
            key={option.dest}
            option={option}
            value={values[option.dest]}
            values={values}
            disabled={disabled}
            onChange={(value) => onChange(option.dest, value)}
            wording={wording}
          />
        ))}
      </AccordionDetails>
    </Accordion>
  );
}

export default function ArgparseOptionsPanel({
  title, options, values, onChange, onReset, disabled, waitingFor, footer, ungroupedLabel,
  labels = {}, choiceLabels = {}, placeholders = {}, defaultChoice = {}, suggestions = {}, groupLabels = {},
  locked = {}, hidden = [], choices = {},
}) {
  const wording = {
    labels, choiceLabels, placeholders, defaultChoice, suggestions, locked, choices,
  };
  const shown = options.filter((o) => !hidden.includes(o.dest));
  const groups = [...new Set(shown.map((o) => o.group).filter(Boolean))];
  const ungrouped = shown.filter((o) => !o.group);
  return (
    <Card>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
        <Box sx={{ display: 'flex', alignItems: 'center' }}>
          <Typography variant="subtitle2" color="text.secondary" sx={{ flex: 1 }}>{title}</Typography>
          <Button size="small" onClick={onReset} disabled={disabled || !options.length}>Standardwerte</Button>
        </Box>
        {!options.length && (
          <Typography variant="caption" color="text.secondary">Wartet auf den {waitingFor} …</Typography>
        )}
        {ungroupedLabel && ungrouped.length > 0 && (
          <OptionGroup
            title={ungroupedLabel}
            options={ungrouped}
            values={values}
            onChange={onChange}
            disabled={disabled}
            wording={wording}
            defaultExpanded
          />
        )}
        {!ungroupedLabel && ungrouped.map((option) => (
          <OptionField
            key={option.dest}
            option={option}
            value={values[option.dest]}
            values={values}
            disabled={disabled}
            onChange={(value) => onChange(option.dest, value)}
            wording={wording}
          />
        ))}
        {groups.map((group) => (
          <OptionGroup
            key={group}
            title={groupLabels[group] || group}
            options={shown.filter((o) => o.group === group)}
            values={values}
            onChange={onChange}
            disabled={disabled}
            wording={wording}
          />
        ))}
        {footer && <Typography variant="caption" color="text.secondary">{footer}</Typography>}
      </CardContent>
    </Card>
  );
}
