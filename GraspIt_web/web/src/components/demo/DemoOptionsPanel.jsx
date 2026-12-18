import React from 'react';
import ArgparseOptionsPanel from '../isaac/ArgparseOptionsPanel';
import { LIGHT_RIG_CHOICES, LIVESTREAM_CHOICES } from '../graspsim/GraspsimOptionsPanel';
import { gpuLabels, gpuLock } from '../../lib/gpus';
import { testLabel } from '../../lib/testSets';

// German names for demo_setup.py's options - the options themselves come from its argparse.
const LABELS = {
  headless: 'Headless (ohne Fenster)',
  scene_paths: 'Szenen-Verzeichnis',
  indices: 'Szenen-Indizes',
  robot: 'Roboter',
  cameras: 'Kameras der Aufstellung',
  resolution: 'Kamera-Auflösung',
  livestream: 'Livestream',
  gpu: 'GPU',
  light_rig: 'Licht (Light Rig)',
  setup: 'Aufstellung',
  output_dir: 'Ausgabe-Verzeichnis',
  tests: 'GraspSim-Testsatz (dessen Ergebnisse)',
  min_stage: 'Mindestens bestandener Test',
  stage_fallback: 'Zu wenige Griffe: je einen Test tiefer, bis zum ersten',
  objects_per_scene: 'Objekte je Szene (0 = alle)',
  grasps_per_object: 'Episoden je Objekt (beste Griffe)',
  grasp_order: 'Griffauswahl',
  safe_share: 'Sicherere Griffe (Anteil, 1 = alle)',
  max_joint_turn: 'Größte Gelenkdrehung (°, 0 = aus)',
  max_arc: 'Größter Bogen der TCP-Bahn (cm, 0 = aus)',
  record_hz: 'Aufnahmerate',
  lift_height: 'Hubhöhe (m)',
  seed: 'Zufalls-Seed (Objektwahl, Texturen)',
  textures: 'Textur-Verzeichnis',
  texture_size: 'Größe eines Texturbilds auf dem Objekt (m)',
};

const GROUP_LABELS = {
  recording: 'Aufnahme – Demos aus GraspSims Griffen',
  textures: 'Texturen – zufällig je Szene',
};

const CHOICE_LABELS = {
  robot: {
    franka: 'Franka Panda',
    ur5e: 'UR5e + Robotiq Hand-E',
  },
  livestream: LIVESTREAM_CHOICES,
  light_rig: LIGHT_RIG_CHOICES,
  record_hz: Object.fromEntries([5, 6, 10, 12, 15, 20, 30, 60].map((hz) => [hz, `${hz} Hz`])),
  grasp_order: {
    path: 'Direkter Weg, sicherere Griffe (Standard)',
    pendant: 'Wie der Pendant-Export: Rang 1 bis „Episoden je Objekt“',
  },
};

// --grasp_order pendant (demo_plan.PENDANT_ORDER): the export's ranking, these filters do not apply
const PENDANT_ORDER = 'pendant';
const PATH_ONLY = ['safe_share', 'max_joint_turn', 'max_arc'];

const PLACEHOLDERS = {
  indices: 'leer = alle, z. B. 0-5 oder 1,3,5',
  setup: 'leer = ohne: Roboter auf der Tischecke +x/−y',
  textures: 'leer = Objekte behalten ihr eigenes Material',
};

const DEFAULT_CHOICE = {
  robot: 'Franka Panda (Standard)',
};

// --min_stage: every test of the set (demo_plan.ALL_STAGES)
const ALL_STAGES = 'all';

// Set by the page: the scene bar picks the scene "Aufbauen" builds, the buttons say whether to record.
export const PAGE_OPTIONS = ['scene', 'record'];
// In the run panel, below "Aufnehmen" - an option of the form all the same (the scene list follows it).
export const RUN_PANEL_OPTIONS = ['rerecord'];
// In the setup card (SetupCard): which of the setup's cameras record and at which resolution each one
// - options of the form all the same.
export const SETUP_CARD_OPTIONS = ['cameras', 'resolution'];

export default function DemoOptionsPanel({
  sceneDirs, setups, textures, testSets = [], gpus = [], ...props
}) {
  // The test set whose results are recorded from, and its tests for the minimum one: "2. Linear".
  const testSet = testSets.find((t) => t.name === (props.values.tests || 'standard') && !t.error);
  const stages = testSet?.tests || [];
  // Another test set: a minimum test it has not goes back to all of them (demo_plan.ALL_STAGES).
  const onChange = (dest, value) => {
    props.onChange(dest, value);
    const next = dest === 'tests' && testSets.find((t) => t.name === value && !t.error);
    if (next && props.values.min_stage !== ALL_STAGES && !next.tests.some((t) => t.name === props.values.min_stage)) {
      props.onChange('min_stage', ALL_STAGES);
    }
  };
  const stageLabels = {
    [ALL_STAGES]: `Alle Tests${stages.length ? ` (bis ${stages.length}. ${testLabel(stages[stages.length - 1])})` : ''}`,
    ...Object.fromEntries(stages.map((test, i) => [
      test.name, `${i + 1}. ${testLabel(test)}${i === 0 ? ' (Greifen und Heben)' : ''}`,
    ])),
  };
  // A setup names its own robot.
  const setup = setups.find((s) => s.name === props.values.setup);
  // A choice only with several GPUs; else shown, but nothing to pick.
  const gpuLocked = gpuLock(gpus);
  const robotLabel = setup?.robot && `Aus der Aufstellung ${setup.name}: ${CHOICE_LABELS.robot[setup.robot] || setup.robot}`;
  const pendantOrder = props.values.grasp_order === PENDANT_ORDER;
  return (
    <ArgparseOptionsPanel
      {...props}
      onChange={onChange}
      title="Optionen (demo_setup.py)"
      waitingFor="demo_recorder-Dienst"
      labels={LABELS}
      groupLabels={GROUP_LABELS}
      choiceLabels={{
        ...CHOICE_LABELS,
        gpu: gpuLabels(gpus),
        min_stage: stageLabels,
        tests: Object.fromEntries(testSets.map((t) => [t.name, t.builtin ? `${t.name} (eingebaut)` : t.name])),
      }}
      // Only from an API that lists the test sets (before its restart it does not)
      choices={testSets.length ? {
        tests: testSets.filter((t) => !t.error).map((t) => t.name),
        ...(stages.length && { min_stage: [ALL_STAGES, ...stages.map((t) => t.name)] }),
      } : {}}
      placeholders={PLACEHOLDERS}
      defaultChoice={DEFAULT_CHOICE}
      hidden={[...PAGE_OPTIONS, ...RUN_PANEL_OPTIONS, ...SETUP_CARD_OPTIONS]}
      locked={{
        ...(robotLabel && { robot: robotLabel }),
        ...(gpuLocked && { gpu: gpuLocked }),
        ...(pendantOrder && Object.fromEntries(PATH_ONLY.map((dest) => [
          dest, 'Ohne Wirkung bei Griffauswahl „Wie der Pendant-Export“']))),
      }}
      // Textures: TEXTURES_DIR of .env (/share/textures in the container), where it has images.
      suggestions={{
        scene_paths: sceneDirs,
        setup: setups.map((s) => s.name),
        textures: textures?.images ? [textures.directory] : [],
      }}
      footer={'Pfade gelten im demo_recorder-Container: /share ist SCENES_DIR aus .env (darin assets/, textures/ '
        + 'und demos/ = ASSETS_DIR, TEXTURES_DIR, DEMOS_DIR). „Aufbauen“ baut die '
        + 'oben gewählte Szene auf, „Aufnehmen“ nimmt alle Szenen des Verzeichnisses nacheinander auf: je Objekt '
        + 'die besten Griffe aus GraspSims Ergebnis für die Aufstellung: 1. die alle Tests (oder mindestens den gewählten) '
        + 'bestanden haben (Greifen gehört immer dazu) und auf direktem Weg hinfahren – keiner, bei dem sich Basis, '
        + 'Ellbogen oder Hand weiter als die größte Gelenkdrehung drehen, und von einem Griff und seiner um 180° gedrehten '
        + 'Kopie nur der mit dem kürzeren Weg; 2. davon der sicherere Anteil – am wenigsten Rutschen und Drehen im Griff, '
        + 'das Schließen eingeschlossen, mindestens doppelt so viele wie Episoden; 3. davon der kürzeste Weg der Gelenke '
        + 'zuerst (die kürzeste Episode), dann die kleinste Drehung. Anfahren, greifen, heben als ein Skill, ein ROS-Bag '
        + 'je Episode, in derselben Form wie bei „Demo-Aufnahme (Real)“ (bag_<Zeit>/ mit grasp.json). Gespeichert werden nur Episoden, in denen das Objekt gehoben wurde; eine gescheiterte '
        + 'ersetzt der nächste Griff. Mit der Griffauswahl „Wie der Pendant-Export“ stattdessen genau die Griffe, die '
        + 'GraspSims Pendant-Export auflistet – weitester Test, dann am wenigsten Schlupf, Rang 1 bis „Episoden je Objekt“, '
        + 'ohne Filter und ohne Ersatz für gescheiterte (für den Export mit „Nur Griffe, die alle Tests bestanden haben“: '
        + 'mindestens alle Tests, ohne „je einen Test tiefer“). Eine mit denselben Einstellungen fertig aufgenommene Szene überspringt '
        + '„Aufnehmen“ – mit „Fertige Szenen neu aufnehmen“ darunter nimmt es sie neu auf und ersetzt ihre Episoden; welche, '
        + 'wählen die Szenen-Indizes. Aufgenommen wird nur mit den Kameras der Aufstellung, jede mit Auflösung und Bildwinkel '
        + 'ihrer eigenen Datei: die an der Hand, wo ihre Hand-Eye-Kalibrierung sie hinsetzt, die festen, wo die Aufstellung '
        + 'sie hinstellt (demo_recorder/README.md) – ohne Kamera keine Aufnahme. Mit einem Textur-Verzeichnis (TEXTURES_DIR aus .env ist /share/textures) '
        + 'bekommt jedes Objekt ein zufälliges Bild daraus statt seines Materials – einmal je Szene, alle ihre '
        + 'Episoden sehen dieselben; die Episode vermerkt, welches.'}
    />
  );
}
