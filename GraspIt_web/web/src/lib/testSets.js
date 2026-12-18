// graspsim's test sets (graspsim/test_sets.py): the tests a grasp is put through after closing.
// The types, their parameters and ranges come from graspsim's API (options: test_spec); the
// German wording, the editor's draft and the paths the 3D preview draws are here.

export const TYPE_LABELS = {
  lift: 'Heben',
  linear: 'Linear',
  pendulum: 'Pendel',
  hold: 'Halten',
  rotate: 'Drehen am TCP',
  shake: 'Sinus-Schütteln',
};

export const TYPE_HELP = {
  lift: 'Der TCP fährt senkrecht hoch, danach um die Strecke in die gewählte Richtung – noch mit Tisch und '
    + 'den anderen Objekten. Danach werden sie weggenommen. Immer der erste Test.',
  linear: 'Entlang der Richtung bis zum Ausschlag, dann so oft zum Gegenausschlag und zurück.',
  pendulum: 'Ein Gelenk schwingt mit gleichbleibender Winkelgeschwindigkeit zwischen zwei Umkehrpunkten.',
  hold: 'Der Arm hält still – zeigt, ob das Objekt langsam rutscht.',
  rotate: 'Der Greifer dreht sich um eine Achse des TCP hin und her (Sinus), der TCP bleibt stehen.',
  shake: 'Schnelles Hin und Her entlang der Richtung als Sinus mit Frequenz und Ausschlag.',
};

// The test's colour in the list and the preview.
export const TYPE_COLORS = {
  lift: '#1971C2',
  linear: '#7048E8',
  pendulum: '#E8590C',
  hold: '#2F9E44',
  rotate: '#C2255C',
  shake: '#0C8599',
};

export const PARAM_LABELS = {
  height: 'Hubhöhe (m)',
  shift_direction: 'Danach Richtung',
  shift_distance: 'Danach Strecke (m)',
  frame: 'Bezug der Richtung',
  speed: 'Tempo',
  direction: 'Richtung',
  amplitude: 'Ausschlag (± m)',
  cycles: 'Wiederholungen',
  duration: 'Dauer (s)',
  axis: 'Achse am TCP',
  angle: 'Winkel (± °)',
  frequency: 'Frequenz (Hz)',
  periods: 'Perioden',
};

// The pendulum's amplitude and speed are angles.
export const PENDULUM_LABELS = {
  amplitude: 'Schwenkweite (°)',
  speed: 'Winkelgeschw. (°/s)',
  periods: 'Perioden',
};

// Below a field, after its range.
export const PARAM_HINTS = {
  speed: '1 = so schnell, wie Lula darf',
  shift_distance: '0 = keine',
  cycles: 'hin und her',
};
export const PENDULUM_HINTS = {
  amplitude: 'Umkehrpunkt zu Umkehrpunkt',
  periods: 'hin und zurück',
};

export const FRAME_LABELS = { world: 'Welt (Tisch)', robot: 'Roboter' };

export const DIRECTION_LABELS = {
  world: {
    '+x': '+x', '-x': '−x', '+y': '+y', '-y': '−y', '+z': '+z (hoch)', '-z': '−z (runter)',
  },
  robot: {
    '+x': 'vom Roboter weg', '-x': 'zum Roboter hin', '+y': 'nach links', '-y': 'nach rechts', '+z': 'hoch', '-z': 'runter',
  },
};

export const AXIS_LABELS = {
  z: 'z – Anfahrachse (Greifer verdrehen)',
  y: 'y – entlang der Finger (kippen)',
  x: 'x – quer zu beiden (kippen)',
};

// A test set's name (graspsim/test_sets.py: NAME_RE): it goes into the results' file names.
export const TEST_SET_NAME = /^[a-z0-9][a-z0-9-]{0,47}$/;
export const STANDARD = 'standard';

// "Linear 2" for linear_2 - the type's label, and the number of a second one of it.
export function testLabel(test) {
  if (!test) return '';
  const label = TYPE_LABELS[test.type] || test.type;
  const number = /_(\d+)$/.exec(test.name || '');
  return number ? `${label} ${number[1]}` : label;
}

// A stage's label by test name - from a list of tests ({ name, type }) where there is one, else
// from the name itself, which the editor makes of the type (linear, linear_2, ...).
export function stageLabel(name, tests) {
  const test = tests?.find((t) => t.name === name) || { name, type: String(name).replace(/_\d+$/, '') };
  return testLabel(test);
}

const fmt = (value, digits = 2) => {
  const n = Number(value);
  return Number.isFinite(n) ? n.toLocaleString('de-DE', { maximumFractionDigits: digits }) : '?';
};

// One line about what a test does, for the lists.
export function describeTest(test, robot) {
  const dir = (key, frame) => `${DIRECTION_LABELS[frame]?.[key] || key}${frame === 'world' ? ' (Welt)' : ''}`;
  switch (test.type) {
    case 'lift':
      return `${fmt(test.height)} m hoch${Number(test.shift_distance) > 0
        ? `, dann ${fmt(test.shift_distance)} m ${dir(test.shift_direction, test.frame)}` : ''}${Number(test.speed) < 1
        ? ` · Tempo ${fmt(test.speed)}` : ''}`;
    case 'linear':
      return `± ${fmt(test.amplitude)} m ${dir(test.direction, test.frame)}, ${test.cycles}× hin und her${Number(test.speed) < 1
        ? ` · Tempo ${fmt(test.speed)}` : ''}`;
    case 'pendulum': {
      const joint = test.robots?.[robot]?.joint;
      return `${joint || 'Gelenk'} ${fmt(test.amplitude, 0)}° mit ${fmt(test.speed, 0)}°/s, ${test.periods}×`;
    }
    case 'hold':
      return `${fmt(test.duration, 1)} s still`;
    case 'rotate':
      return `± ${fmt(test.angle, 0)}° um ${test.axis}, ${fmt(test.frequency)} Hz, ${test.cycles}×`;
    case 'shake':
      return `± ${fmt(test.amplitude * 1000, 0)} mm ${dir(test.direction, test.frame)}, ${fmt(test.frequency)} Hz, ${test.cycles}×`;
    default:
      return '';
  }
}

// ---- the editor's draft ------------------------------------------------------------------------

// A new test of `type` with the spec's defaults and a name the set has not: linear, linear_2, ...
export function newTest(type, tests, spec) {
  const names = new Set(tests.map((t) => t.name));
  let name = type;
  for (let n = 2; names.has(name); n += 1) name = `${type}_${n}`;
  const test = { name, type };
  Object.entries(spec.parameters[type] || {}).forEach(([key, param]) => { test[key] = param.default; });
  if (type === 'pendulum') test.robots = JSON.parse(JSON.stringify(spec.pendulum_robots));
  return test;
}

// A parameter's problem in the draft ('' if none): a number within its range.
export function paramProblem(param, value) {
  if (param.kind !== 'float' && param.kind !== 'int') return '';
  const n = Number(value);
  if (value === '' || value == null || !Number.isFinite(n)) return 'Zahl erwartet';
  if (param.kind === 'int' && !Number.isInteger(n)) return 'ganze Zahl erwartet';
  if (n < param.min || n > param.max) return `zwischen ${fmt(param.min, 3)} und ${fmt(param.max, 3)}`;
  return '';
}

// The draft as graspsim takes it: its numbers as numbers. The pendulum's centre: '' is null.
export function toTestSet(name, tests, spec) {
  return {
    name,
    tests: tests.map((test) => {
      const out = { name: test.name, type: test.type };
      Object.entries(spec.parameters[test.type] || {}).forEach(([key, param]) => {
        out[key] = param.kind === 'float' || param.kind === 'int' ? Number(test[key]) : test[key];
      });
      if (test.type === 'pendulum') {
        out.robots = Object.fromEntries(Object.entries(test.robots || {}).map(([robot, entry]) => [robot, {
          joint: entry.joint,
          center: entry.center === '' || entry.center == null ? null : Number(entry.center),
        }]));
      }
      return out;
    }),
  };
}

// Whether the draft has a problem anywhere ('' if not).
export function draftProblem(tests, spec) {
  for (const [i, test] of tests.entries()) {
    for (const [key, param] of Object.entries(spec.parameters[test.type] || {})) {
      const problem = paramProblem(param, test[key]);
      if (problem) return `Test ${i + 1} (${testLabel(test)}): ${PARAM_LABELS[key] || key} – ${problem}`;
    }
    if (test.type === 'pendulum') {
      for (const [robot, entry] of Object.entries(test.robots || {})) {
        if (entry.center !== '' && entry.center != null && !Number.isFinite(Number(entry.center))) {
          return `Test ${i + 1} (${testLabel(test)}): Mitte für ${robot} – Zahl erwartet`;
        }
      }
    }
  }
  return '';
}

// ---- the preview -------------------------------------------------------------------------------

// The arm's reach, for the preview's shell: the shoulder's height above the base and how far the
// flange gets from it (UR5e: 850 mm, Franka: 855 mm, the makers' data sheets), and the TCP's
// distance beyond the flange (graspsim/robot.py: tcp_offset; the Franka's hand ~0.10 m).
export const REACH = {
  ur5e: { shoulder: 0.1625, reach: 0.85, tcp: 0.145 },
  franka: { shoulder: 0.333, reach: 0.855, tcp: 0.103 },
};

// For the preview's animation: how fast the lift and the linear test roughly move at speed 1
// (Lula's trajectories are time-optimal; graspsim's took about 1 s for 0.2 m) [m/s].
const PATH_SPEED = 0.25;

const UNIT = {
  '+x': [1, 0, 0], '-x': [-1, 0, 0], '+y': [0, 1, 0], '-y': [0, -1, 0], '+z': [0, 0, 1], '-z': [0, 0, -1],
};

const add = (a, b, k = 1) => a.map((v, i) => v + b[i] * k);
const norm = (a) => Math.hypot(...a);

// A direction in world coordinates: the table's axes, or the robot's - +x horizontally from the
// base (`base`) towards `point`, +y left of it, +z up (graspsim/grasp_tests.py: direction).
export function directionVector(key, frame, base, point) {
  const [ux, uy, uz] = UNIT[key] || [0, 0, 0];
  if (frame !== 'robot') return [ux, uy, uz];
  let x = [point[0] - base[0], point[1] - base[1], 0];
  const length = norm(x);
  x = length > 1e-6 ? x.map((v) => v / length) : [1, 0, 0];
  const y = [-x[1], x[0], 0];
  return [ux * x[0] + uy * y[0], ux * x[1] + uy * y[1], uz];
}

// graspsim's sine for rotate and shake: sin(2 pi f t), faded in and out over half a period.
export function sineAt(t, frequency, cycles) {
  const duration = cycles / frequency;
  const fade = Math.min(0.5 / frequency, duration / 2);
  let weight = 1;
  if (t < fade) weight = 0.5 * (1 - Math.cos((Math.PI * t) / fade));
  else if (t > duration - fade) weight = 0.5 * (1 - Math.cos((Math.PI * Math.max(0, duration - t)) / fade));
  return Math.sin(2 * Math.PI * frequency * t) * weight;
}

/**
 * The tests as the preview plays them, from `start` (the TCP at the grasp, world coordinates) with
 * the robot's base at `base`: per test { test, index, duration [s], points (the TCP's path,
 * world), at(t) -> { point, angle } } - angle for rotate (rad about its axis), for the pendulum the
 * joint's offset from its centre (rad).
 */
export function previewSegments(tests, start, base) {
  let point = [...start];
  return tests.map((raw, index) => {
    const test = raw;
    const from = [...point];
    let points = [from];
    let duration = 0;
    let at = () => ({ point: from, angle: 0 });
    const n = (v) => Number(v) || 0;
    if (test.type === 'lift' || test.type === 'linear') {
      const legs = [];
      if (test.type === 'lift') {
        legs.push([[0, 0, 1], n(test.height)]);
        if (n(test.shift_distance) > 0) {
          legs.push([directionVector(test.shift_direction, test.frame, base, add(from, [0, 0, n(test.height)])), n(test.shift_distance)]);
        }
      } else {
        const along = directionVector(test.direction, test.frame, base, from);
        const amplitude = n(test.amplitude);
        legs.push([along, amplitude]);
        for (let c = 0; c < n(test.cycles); c += 1) {
          legs.push([along.map((v) => -v), 2 * amplitude], [along, 2 * amplitude]);
        }
      }
      points = [from];
      legs.forEach(([dir, length]) => points.push(add(points[points.length - 1], dir, length)));
      const lengths = legs.map(([, length]) => length);
      const total = lengths.reduce((a, b) => a + b, 0);
      duration = total / (PATH_SPEED * Math.max(n(test.speed), 0.05));
      at = (t) => {
        let s = Math.min(1, Math.max(0, t / duration)) * total;
        for (let i = 0; i < legs.length; i += 1) {
          if (s <= lengths[i] || i === legs.length - 1) {
            return { point: add(points[i], legs[i][0], Math.min(s, lengths[i])), angle: 0 };
          }
          s -= lengths[i];
        }
        return { point: points[points.length - 1], angle: 0 };
      };
      point = points[points.length - 1];
    } else if (test.type === 'shake') {
      const along = directionVector(test.direction, test.frame, base, from);
      const amplitude = n(test.amplitude);
      points = [add(from, along, -amplitude), add(from, along, amplitude)];
      duration = n(test.cycles) / Math.max(n(test.frequency), 0.1);
      at = (t) => ({ point: add(from, along, amplitude * sineAt(t, n(test.frequency), n(test.cycles))), angle: 0 });
    } else if (test.type === 'rotate') {
      duration = n(test.cycles) / Math.max(n(test.frequency), 0.1);
      at = (t) => ({ point: from, angle: (n(test.angle) * Math.PI / 180) * sineAt(t, n(test.frequency), n(test.cycles)) });
    } else if (test.type === 'hold') {
      duration = n(test.duration);
    } else if (test.type === 'pendulum') {
      const amplitude = (n(test.amplitude) * Math.PI) / 180;
      const speed = (Math.max(n(test.speed), 1) * Math.PI) / 180;
      // To the first turning point, then periods times there and back
      duration = (amplitude / 2 + 2 * n(test.periods) * amplitude) / speed;
      at = (t) => {
        let s = t * speed;
        if (s < amplitude / 2) return { point: from, angle: s };
        s -= amplitude / 2;
        const phase = s % (2 * amplitude);
        const angle = phase < amplitude ? amplitude / 2 - phase : -amplitude / 2 + (phase - amplitude);
        return { point: from, angle };
      };
    }
    return {
      test, index, duration, points, at,
    };
  });
}
