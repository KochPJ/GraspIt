import React from 'react';
import ArgparseOptionsPanel from '../isaac/ArgparseOptionsPanel';
import { gpuLabels, gpuLock } from '../../lib/gpus';
import { MESH_DETAIL_CHOICES } from '../OptionsPanel';

// German names for graspsim.py's options - only the wording lives here, the options themselves
// come from graspsim.py's argparse.
const LABELS = {
  headless: 'Headless (ohne Fenster)',
  scene_paths: 'Szenen-Verzeichnis',
  indices: 'Szenen-Indizes',
  robot_config: 'Robot-Config',
  robot: 'Roboter',
  setup: 'Aufstellung (aus „Demo-Aufnahme (Sim)“)',
  mesh_detail: 'Objekt-Meshes',
  plan_only: 'Nur planen – Trajektorien ohne Greiftest',
  max_trajectories: 'Max. Trajektorien je Objekt (0 = alle)',
  debug: 'Debug: nur eine Umgebung, ohne Greifplanung',
  livestream: 'Livestream',
  render_every: 'Bild alle N Physikschritte',
  gpu: 'GPU',
  light_rig: 'Licht (Light Rig)',
  max_env: 'Umgebungen nebeneinander (MAX_ENV)',
  controller_batch_size: 'Griffe pro Planungs-Batch (CONTROLLER_BATCH_SIZE)',
  start_variance_xy: 'Start-TCP ± x/y (m)',
  start_variance_z: 'Start-TCP ± z (m)',
  start_variance_rot: 'Start-TCP Drehung ± je Achse (°)',
  start_seed: 'Zufalls-Seed',
};

// cuRobo's settings (graspsim's motion_gen_settings.py): each under its cuRobo name, in a section
// per config class. The start variance's options (graspsim.py) are a section of their own.
const CUROBO_PREFIX = /^(motion_gen|plan)_/;
const GROUP_LABELS = {
  'start variance': 'Startvarianz – jede Trajektorie mit eigener Startstellung',
  MotionGenConfig: 'cuRobo · MotionGenConfig (load_from_robot_config)',
  MotionGenPlanConfig: 'cuRobo · MotionGenPlanConfig',
};

export const LIVESTREAM_CHOICES = {
  none: 'aus',
  webrtc: 'WebRTC – im Browser',
  native: 'Native – Omniverse Streaming Client',
};

// The light rigs of the viewport's lighting menu (graspsim's light_rig.py), and the stage's own light.
export const LIGHT_RIG_CHOICES = {
  Default: 'Default – Kuppel- und Richtungslicht',
  'Grey Studio': 'Grey Studio',
  'Colored Lights': 'Colored Lights',
  stage: 'ohne Rig – nur das Kugellicht der Bodenplatte',
};

const PLACEHOLDERS = {
  indices: 'leer = alle, z. B. 0-5 oder 1,3,5',
  robot_config: 'leer = Standardwerte des Roboters',
  setup: 'leer = graspsims Aufstellung (Franka 90° geneigt, je Objekt)',
  motion_gen_trajopt_dt: 'leer = cuRobos Standard',
  render_every: 'leer = automatisch: 1 mit Livestream oder Fenster, sonst 10',
};

const DEFAULT_CHOICE = {
  robot: 'aus der Robot-Config (sonst franka)',
};

// Set elsewhere on the page: the test set by its card (TestSetCard), objects and trial only by a
// trial run from its editor.
export const PAGE_OPTIONS = ['tests', 'objects', 'trial'];
// In the run panel, below "Start" - an option of the form all the same (the scene list follows it).
export const RUN_PANEL_OPTIONS = ['rerun', 'retest'];

export default function GraspsimOptionsPanel({
  robotConfigs, setups = [], gpus = [], sceneDirs = [], ...props
}) {
  // A setup names its own robot.
  const setup = setups.find((s) => s.name === props.values.setup);
  // A choice only with several GPUs; else shown, but nothing to pick.
  const gpuLocked = gpuLock(gpus);
  const locked = {
    ...(setup?.robot && { robot: `Aus der Aufstellung ${setup.name}: ${setup.robot}` }),
    ...(gpuLocked && { gpu: gpuLocked }),
  };
  const labels = {
    ...Object.fromEntries(props.options.filter((o) => o.group).map((o) => [o.dest, o.dest.replace(CUROBO_PREFIX, '')])),
    ...LABELS,
  };
  return (
    <ArgparseOptionsPanel
      {...props}
      title="Optionen (graspsim.py)"
      waitingFor="graspsim-Dienst"
      labels={labels}
      groupLabels={GROUP_LABELS}
      ungroupedLabel="graspsim · Allgemein"
      choiceLabels={{
        livestream: LIVESTREAM_CHOICES, gpu: gpuLabels(gpus), light_rig: LIGHT_RIG_CHOICES, mesh_detail: MESH_DETAIL_CHOICES,
      }}
      placeholders={PLACEHOLDERS}
      defaultChoice={DEFAULT_CHOICE}
      locked={locked}
      hidden={[...PAGE_OPTIONS, ...RUN_PANEL_OPTIONS]}
      // A path relative to graspsim/ - the configs next to graspsim.py offered, any other typed in;
      // the setups saved from the demo recorder's page.
      // The share's scene directories (scenes_3, scenes_4 ...), any other typed in.
      suggestions={{ scene_paths: sceneDirs, robot_config: robotConfigs, setup: setups.map((s) => s.name) }}
      footer={'Szenen-Verzeichnis und Robot-Config gelten im graspsim-Container: /share ist '
        + 'SCENES_DIR aus .env (darin assets/ = ASSETS_DIR), relative Pfade beginnen in graspsim/. Die Standardwerte der '
        + 'cuRobo-Einstellungen sind die, die controller.py bisher fest eingebaut hatte. Mit einer '
        + 'Aufstellung steht der Roboter wie in der Demo-Aufnahme (Sim); die Ergebnisse landen je Szene in '
        + 'setups/<Name>/ neben der scene.yaml, fertige Szenen werden übersprungen. Mit „Max. Trajektorien '
        + 'je Objekt“ = N probiert die Planung die Griffe in zufälliger Reihenfolge und geht nach N gefundenen '
        + 'zum nächsten Objekt; die Ergebnisse '
        + 'heißen dann *_maxN.json und zählen nicht als vollständiger Lauf. Startvarianz: jede Trajektorie '
        + 'beginnt in einer eigenen, zufälligen Stellung nahe der Startstellung (ihr TCP verschoben und '
        + 'gedreht, die Gelenke per IK) – ihr erster Wegpunkt; alle drei Werte 0 = immer die Startstellung. '
        + '„Bild alle N Physikschritte“: die Bilder sind nur zum Zuschauen da, die Tests brauchen sie nicht – '
        + 'ohne Livestream rendert GraspSim nur jeden 10. Schritt und testet so etwa 1,5- bis 2-mal so schnell.'}
    />
  );
}
