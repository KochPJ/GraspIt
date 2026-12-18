// One colour per stage name, shared by the timeline bar and the segment editor so a stage reads as
// the same thing in both places. Assigned by position in the bag's stage vocabulary (the task's
// configured stage order) rather than first-come, so reopening a bag never reshuffles colours.
// Chosen to stay readable with white text on the light theme; the first is the theme's primary.
const STAGE_PALETTE = [
  '#009374',
  '#3B82F6',
  '#F59E0B',
  '#F15A59',
  '#8B5CF6',
  '#0EA5E9',
  '#DB2777',
  '#65A30D',
  '#A16207',
  '#64748B',
];

const UNNAMED_COLOR = '#ADB5BD';

export function stageColor(stage, vocabulary = []) {
  const name = (stage || '').trim();
  if (!name) return UNNAMED_COLOR;
  let index = vocabulary.indexOf(name);
  if (index < 0) {
    // A stage outside the vocabulary still gets a stable colour, just not an ordered one.
    index = 0;
    for (let i = 0; i < name.length; i += 1) index = (index * 31 + name.charCodeAt(i)) >>> 0;
  }
  return STAGE_PALETTE[index % STAGE_PALETTE.length];
}
