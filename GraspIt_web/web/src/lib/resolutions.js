// demo_setup.py --resolution (demo_recorder/real_camera.py: parse_resolutions) as the page edits it:
// comma-separated, "640x360" for every camera and "<name>=224x224" for the camera of that name (as
// --cameras names them). The demo page sets it per camera (SetupCard), the robot config page shows
// each camera's view at it.
import { cameraName } from './placement';

const RESOLUTION = /^\s*(\d+)\s*[x×]\s*(\d+)\s*$/i;
// real_camera.py: RESOLUTION_RANGE
const RANGE = [16, 4096];

// "640x360" -> [640, 360]; null for anything else, or one out of RANGE.
export function parseResolution(text) {
  const match = RESOLUTION.exec(text || '');
  if (!match) return null;
  const size = [Number(match[1]), Number(match[2])];
  return size.every((v) => v >= RANGE[0] && v <= RANGE[1]) ? size : null;
}

// { all: '640x360' | '', byName: { cam94: '224x224' } } - of the option's text, parts it cannot
// read left out.
export function splitResolutions(text) {
  const result = { all: '', byName: {} };
  String(text || '').split(',').map((part) => part.trim()).filter(Boolean).forEach((part) => {
    const at = part.lastIndexOf('=');
    const size = parseResolution(at < 0 ? part : part.slice(at + 1));
    if (!size) return;
    if (at < 0) {
      if (!result.all) result.all = size.join('x');
      return;
    }
    const name = cameraName(part.slice(0, at).trim());
    if (name) result.byName[name] = size.join('x');
  });
  return result;
}

const joinResolutions = ({ all, byName }) => [all, ...Object.entries(byName).map(([n, v]) => `${n}=${v}`)]
  .filter(Boolean).join(',');

// The resolution asked of the camera `name` ('640x360'); '' for its own file's.
export function resolutionOf(text, name) {
  const { all, byName } = splitResolutions(text);
  return byName[name] || all;
}

// The option with the camera `name`'s resolution set to `value` ('' - its own file's). The one for
// every camera, if there is one, goes to each of `names` (the setup's cameras) that has none of its
// own: from then on each camera has its own, and an empty one means its file's.
export function withResolution(text, names, name, value) {
  const { all, byName } = splitResolutions(text);
  const next = {};
  names.forEach((n) => {
    const own = n === name ? value : byName[n] || all;
    if (own) next[n] = own;
  });
  return joinResolutions({ all: '', byName: next });
}

// The option for another setup with the cameras `names`: the one for every camera, and those of
// cameras it has too (another's would be refused).
export function resolutionsFor(text, names) {
  const { all, byName } = splitResolutions(text);
  return joinResolutions({
    all, byName: Object.fromEntries(Object.entries(byName).filter(([n]) => names.includes(n))),
  });
}
