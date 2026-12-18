// The chips and details of the scene bars of GraspSim and the demo recording (SceneBar).

import { stageLabel, testLabel } from './testSets';

// graspsim's standard tests after closing (graspsim/test_sets.py: STANDARD_TESTS)
export const STAGE_LABELS = {
  lift: 'Heben',
  linear: 'Linear-Schütteln',
  pendulum: 'Pendel',
};

const RUN_CHIPS = {
  running: { label: 'läuft', color: 'info' },
  pending: { label: 'wartet', color: 'default' },
  done: { label: 'fertig', color: 'success' },
  cancelled: { label: 'abgebrochen', color: 'default' },
};

// "21 getestet · Heben 17 · Linear 12 · Pendel 12" - the results' own tests (grasp_results.py:
// summary), the standard's where they do not say.
export function stageCounts(results) {
  if (!results) return '';
  const tests = results.tests || Object.keys(STAGE_LABELS).map((name) => ({ name, type: name }));
  const stages = tests.map((test) => `${testLabel(test)} ${results.stages?.[test.name] ?? 0}`);
  const set = results.test_set && results.test_set !== 'standard' ? ` (Testsatz ${results.test_set})` : '';
  return [`${results.tested} getestet${set}`, ...stages].join(' · ');
}

// GraspSim: the current run's state, else what graspsim left on disk for the form's setup.
export function graspsimChip(scene) {
  const run = scene.run?.state;
  if (run && RUN_CHIPS[run]) return RUN_CHIPS[run];
  // "Fertige Szenen neu planen" (graspsim.py --rerun): whatever is there, the run plans it anew
  const there = scene.done || scene.results?.dataset || scene.planned?.join(', ');
  if (scene.rerun && there) {
    return { label: 'wird neu geplant', color: 'warning', variant: 'outlined', title: `${there} – „Fertige Szenen neu planen“: ein Lauf plant sie neu, statt sie zu überspringen oder ihre Trajektorien zu übernehmen` };
  }
  // "Fertige Szenen neu testen" (graspsim.py --retest): done, but tested anew with its trajectories
  if (scene.retest && scene.done) {
    return { label: 'wird neu getestet', color: 'warning', variant: 'outlined', title: `${scene.done} – „Fertige Szenen neu testen“: ein Lauf testet sie mit ihren geplanten Trajektorien neu, statt sie zu überspringen` };
  }
  if (scene.done) {
    return { label: 'fertig', color: 'success', variant: 'outlined', title: `${scene.done} – ein Lauf mit diesen Optionen überspringt sie` };
  }
  if (scene.results) {
    return { label: 'getestet, andere Optionen', color: 'warning', variant: 'outlined', title: `${scene.results.dataset} – ein Lauf mit diesen Optionen macht sie neu` };
  }
  if (scene.planned?.length) return { label: 'nur geplant', color: 'info', variant: 'outlined', title: scene.planned.join(', ') };
  return { label: 'offen', color: 'default', variant: 'outlined', title: scene.problem || undefined };
}

// Where GraspSim's output came from, where it is not the Franka's grasps.hdf5 (graspsim/grasp_files.py).
const graspsFrom = (results) => (results?.grasp_file && results.grasp_file !== 'grasps.hdf5' ? ` aus ${results.grasp_file}` : '');

export function graspsimDetail(scene) {
  const parts = [`${scene.object_names.length} Objekte`];
  if (scene.results) {
    parts.push(stageCounts(scene.results), `${scene.results.dataset} mit ${scene.results.trajectories}${graspsFrom(scene.results)}`);
  } else if (scene.problem) {
    parts.push(scene.problem);
  }
  if (scene.planned?.length) parts.push(`geplant: ${scene.planned.join(', ')}`);
  return parts.join(' · ');
}

// Demo recording: the current recording's state, else what was recorded or could be.
export function demoChip(scene) {
  const run = scene.run;
  if (run?.state === 'running') return { label: 'nimmt auf', color: 'info' };
  if (run?.state === 'done') return { label: `${run.episodes} Episoden`, color: 'success', title: run.failed ? `${run.failed} gescheitert` : undefined };
  if (run?.state === 'skipped') return { label: 'übersprungen', color: 'warning', title: run.reason };
  if (run?.state && RUN_CHIPS[run.state]) return RUN_CHIPS[run.state];
  const { demos } = scene;
  if (demos?.complete && demos.current) {
    if (demos.skip === false) {
      return { label: 'wird neu aufgenommen', color: 'warning', variant: 'outlined', title: `Mit diesen Einstellungen aufgenommen – „Fertige Szenen neu aufnehmen“ ersetzt ihre ${demos.episodes} Episoden` };
    }
    return { label: `${demos.episodes} Episoden`, color: 'success', variant: 'outlined', title: 'Mit diesen Einstellungen aufgenommen – wird übersprungen' };
  }
  if (scene.problem) return { label: 'nichts aufzunehmen', color: 'default', variant: 'outlined', title: scene.problem };
  if (demos) {
    return { label: 'wird neu aufgenommen', color: 'warning', variant: 'outlined', title: `${demos.episodes} Episoden mit anderen Einstellungen oder unvollständig` };
  }
  return { label: `bereit · ${scene.grasps} Griffe`, color: 'info', variant: 'outlined' };
}

export function demoDetail(scene) {
  const parts = [];
  if (scene.problem) parts.push(scene.problem);
  if (scene.objects?.length) {
    parts.push(`Aufzunehmen: ${scene.objects.join(', ')} (${scene.objects.length} von ${scene.candidates} Objekten mit passendem Griff, bis ${scene.grasps} Episoden)`);
  }
  // Objects whose planned episodes go below the minimum test (demo_plan.lower_stages)
  const lower = Object.entries(scene.lower || {});
  if (lower.length) {
    parts.push(`tiefer gestuft: ${lower.map(([name, stage]) => `${name} (bis ${stageLabel(stage, scene.graspsim?.tests)})`).join(', ')}`);
  }
  // Grasps left out (demo_plan.choose_grasps)
  const { turned, curved, partners, unsafe } = scene.left_out || {};
  const leftOut = [];
  if (turned) leftOut.push(turned === 1 ? '1 Griff dreht zu weit' : `${turned} Griffe drehen zu weit`);
  if (curved) leftOut.push(curved === 1 ? '1 fährt einen zu großen Bogen' : `${curved} fahren einen zu großen Bogen`);
  if (partners) leftOut.push(partners === 1 ? '1 gedrehte Kopie' : `${partners} gedrehte Kopien`);
  if (unsafe) leftOut.push(unsafe === 1 ? '1 rutscht mehr als die sichereren' : `${unsafe} rutschen mehr als die sichereren`);
  if (leftOut.length) parts.push(`ausgelassen: ${leftOut.join(', ')}`);
  if (scene.graspsim) parts.push(`GraspSim: ${stageCounts(scene.graspsim)}${graspsFrom(scene.graspsim)}`);
  if (scene.demos) parts.push(`aufgenommen: ${scene.demos.episodes} Episoden${scene.demos.complete ? '' : ' (unvollständig)'}`);
  if (scene.run?.reason) parts.push(scene.run.reason);
  return parts.join(' · ');
}
