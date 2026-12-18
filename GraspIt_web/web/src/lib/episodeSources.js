// Where the episode view (components/demo/EpisodeDialog.jsx) has its episodes from: the simulation's
// of a scene, or the real cell's of a task. Both give the same:
//
//   { key, title, real,
//     load(signal) -> { directory, episodes: [{ path, missing, ... }], note?, failed? },
//     remove(episode) -> load's answer as it is then,
//     label(episode), removeHint, removeQuestion(episode) }
//
// What one episode holds comes from the same API for both (api/demo.js getEpisode).
import {
  deleteEpisode, deleteRealEpisode, getEpisodes, getRealEpisodes,
} from '../api/demo';
import { formatNumber } from './episodes';
import { stageLabel } from './testSets';

const pad = (n) => String(n).padStart(3, '0');
const fileName = (path) => path.split('/').pop();

// scene: { name, path }; options: the demo form's (setup, output directory).
export function simEpisodes(scene, options) {
  return {
    key: `sim:${scene.path}`,
    title: scene.name,
    real: false,
    load: (signal) => getEpisodes(options, scene.path, signal).then((data) => ({
      ...data,
      note: `${data.setup} · ${data.complete ? 'vollständig' : 'unvollständig'} aufgenommen`,
      failed: data.failed.map((f) => `${f.object} t${pad(f.trajectory)}: ${f.reason || 'gescheitert'}`),
    })),
    remove: (e) => deleteEpisode(options, scene.path, e.path),
    label: (e) => `${e.object} · t${pad(e.trajectory)} · ${stageLabel(e.graspsim_stage)} · ${formatNumber(e.duration, 1)} s`,
    removeHint: 'Diese Episode löschen (Entf) – mit Rückfrage',
    removeQuestion: (e) => `Episode ${e.object} · t${pad(e.trajectory)} löschen?\n\n${fileName(e.path)} wird entfernt, `
      + 'ebenso ihr Eintrag in summary.json und index.json. Die Szene gilt weiter als aufgenommen – erst eine '
      + 'neue Aufnahme der Szene (andere Einstellungen oder „Neu aufnehmen“) nimmt sie wieder auf.',
  };
}

// How a grasp on the real robot ended (grasp.json: result).
export const GRASP_RESULTS = {
  gegriffen: 'gegriffen', fehlgriff: 'Fehlgriff', unbekannt: 'Ergebnis unbekannt', abgebrochen: 'abgebrochen',
};

export const dateTime = (iso) => (iso
  ? new Date(iso).toLocaleString('de-DE', { dateStyle: 'short', timeStyle: 'medium' }) : null);

// The folder a task's bags are in, as the recorder names it (recorder_node.py: _sanitize_task_dir).
export const taskFolder = (name) => (name || '').replace(/[^A-Za-z0-9_+-]/g, '_').replace(/^[._]+|[._]+$/g, '') || 'task';

// task: the folder's name, '' for the bags recorded without a task.
export function realEpisodes(task) {
  return {
    key: `real:${task}`,
    title: task || 'ohne Aufgabe',
    real: true,
    load: (signal) => getRealEpisodes(task, signal),
    remove: (e) => deleteRealEpisode(e.path),
    label: (e) => [
      dateTime(e.recorded_at) || e.file, e.object, GRASP_RESULTS[e.result] || e.result, `${formatNumber(e.duration, 1)} s`,
    ].filter(Boolean).join(' · '),
    removeHint: 'Diese Aufnahme in den Papierkorb verschieben (Entf) – mit Rückfrage',
    removeQuestion: (e) => `Aufnahme ${[e.object, dateTime(e.recorded_at)].filter(Boolean).join(' vom ')} in den Papierkorb?\n\n`
      + `${e.file} wird nach .trash/${task ? `${task}/` : ''} im Ordner der Aufnahmen verschoben. Von dort lässt sie `
      + 'sich von Hand zurückholen.',
  };
}
