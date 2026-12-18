// Draft-annotation helpers. A "draft" is what the editor holds between saves:
//   { description, status, segments: [{ _key, stage, t_start_s, t_end_s, source }] }
// Times are seconds since the bag's first message — the backend converts them to nanoseconds
// when it stores them. While a time is being typed it may briefly be a string ("1."), so every
// helper here goes through toSeconds() rather than trusting the type.

let keyCounter = 0;

// A stable React key per row. Index keys break the row inputs when a row above is removed: the
// inputs keep the removed row's values.
export const newSegmentKey = () => {
  keyCounter += 1;
  return `segment-${keyCounter}`;
};

export const roundTime = (seconds) => Math.round(Number(seconds) * 1000) / 1000;

export const toSeconds = (value) => (value === '' || value === null || value === undefined
  ? NaN
  : Number(value));

export function draftFromAnnotation(annotation) {
  return {
    description: annotation?.description ?? '',
    // Only "authorized" is an operator decision; ok/needs_review are derived by the backend from
    // whether the bag has segments, so they are not carried as editable state.
    status: annotation?.status === 'authorized' ? 'authorized' : null,
    segments: (annotation?.segments ?? []).map((s) => ({
      _key: newSegmentKey(),
      stage: s.stage ?? '',
      t_start_s: s.t_start_s,
      t_end_s: s.t_end_s,
      source: s.source ?? 'manual',
    })),
  };
}

// The stage clicks recorded with the bag become back-to-back segments: each one runs until the
// next click, the last until the end of the bag.
export function markersToSegments(markers, endS) {
  const sorted = [...(markers ?? [])]
    .filter((m) => m.stage && Number.isFinite(m.t_s))
    .sort((a, b) => a.t_s - b.t_s);
  const segments = [];
  sorted.forEach((marker, i) => {
    const end = i + 1 < sorted.length ? sorted[i + 1].t_s : endS;
    if (end > marker.t_s) {
      segments.push({
        _key: newSegmentKey(),
        stage: marker.stage,
        t_start_s: roundTime(marker.t_s),
        t_end_s: roundTime(end),
        source: 'recorded',
      });
    }
  });
  return segments;
}

// The stage a new segment at `startS` should get: the one after the stage just before it in the
// experiment's order, so adding stages left to right walks the list; otherwise the first unused.
export function nextStageFor(segments, stageLabels, startS) {
  if (!stageLabels.length) return '';
  const before = segments
    .filter((s) => toSeconds(s.t_end_s) <= startS + 0.001)
    .sort((a, b) => toSeconds(b.t_end_s) - toSeconds(a.t_end_s))[0];
  const index = before ? stageLabels.indexOf(before.stage) : -1;
  if (index >= 0 && index + 1 < stageLabels.length) return stageLabels[index + 1];
  const used = new Set(segments.map((s) => s.stage));
  return stageLabels.find((label) => !used.has(label)) ?? stageLabels[0];
}

// One message (or null) per segment, in the same order. Mirrors normalize_segments() and the
// stage check in bag_library.py so the operator sees a problem on the row before pressing Save,
// rather than as a 400 afterwards. The backend still validates — this is feedback, not safety.
export function segmentProblems(segments, stageLabels) {
  const allowed = new Set(stageLabels);
  const problems = segments.map(() => null);
  const parsed = segments.map((s, i) => ({
    i,
    start: toSeconds(s.t_start_s),
    end: toSeconds(s.t_end_s),
    stage: (s.stage || '').trim(),
  }));
  parsed.forEach((p) => {
    if (!p.stage) problems[p.i] = 'Pick a stage';
    else if (!allowed.has(p.stage)) problems[p.i] = `'${p.stage}' is not one of this experiment's stages`;
    else if (!Number.isFinite(p.start) || !Number.isFinite(p.end)) problems[p.i] = 'Start and end must be numbers';
    else if (p.start < 0) problems[p.i] = 'Starts before the bag does';
    else if (p.end <= p.start) problems[p.i] = 'Ends at or before it starts';
  });
  const ordered = parsed
    .filter((p) => Number.isFinite(p.start) && Number.isFinite(p.end) && p.end > p.start)
    .sort((a, b) => a.start - b.start);
  for (let k = 1; k < ordered.length; k += 1) {
    const previous = ordered[k - 1];
    const current = ordered[k];
    if (current.start < previous.end) {
      problems[current.i] = problems[current.i] || `Overlaps '${previous.stage}'`;
      problems[previous.i] = problems[previous.i] || `Overlaps '${current.stage}'`;
    }
  }
  return problems;
}

const comparable = (draft) => ({
  description: draft.description ?? '',
  status: draft.status ?? null,
  segments: (draft.segments ?? []).map((s) => [
    (s.stage || '').trim(),
    roundTime(toSeconds(s.t_start_s)),
    roundTime(toSeconds(s.t_end_s)),
  ]),
});

export const sameDraft = (a, b) => JSON.stringify(comparable(a)) === JSON.stringify(comparable(b));
