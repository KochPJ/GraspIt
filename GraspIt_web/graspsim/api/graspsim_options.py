"""The options form, read out of graspsim.py's own argparse parser.

The page shows every option `graspsim.py --help` lists, with graspsim.py's defaults and help
texts. Nothing about them is repeated here: an option added to graspsim.py appears in the form on
the next start of this API.
"""

import argparse
import ast
import contextlib
import io
import os
import re
from typing import Any
from unittest import mock

import graspsim_env
import gpu as gpus
import graspsim as graspsim_main
import grasp_files
import grasp_results
import scene_list as scene_files


class _ParserCaught(Exception):
    pass


def _graspsim_parser() -> argparse.ArgumentParser:
    """graspsim.py builds its parser inside parse_args() and parses sys.argv right away, so the
    parser is caught at parse_args() instead of being rebuilt here."""
    caught = []

    def catch(self, *args, **kwargs):
        caught.append(self)
        raise _ParserCaught

    with mock.patch.object(argparse.ArgumentParser, 'parse_args', catch):
        try:
            graspsim_main.parse_args()
        except _ParserCaught:
            pass
    if not caught:
        raise RuntimeError('graspsim.parse_args() never called ArgumentParser.parse_args()')
    return caught[0]


PARSER = _graspsim_parser()
_ACTIONS = [a for a in PARSER._actions if not isinstance(a, argparse._HelpAction)]

# Where the page starts differently from the command line: the page is there to watch the
# simulation, so it streams it unless told otherwise.
WEB_DEFAULTS = {'livestream': 'webrtc'}

# The GPUs the container has: --gpu offers them as a choice (the page lets one pick with more than one).
GPUS = gpus.available()
WEB_CHOICES = {'gpu': [gpu['index'] for gpu in GPUS]} if GPUS else {}


def _kind(action: argparse.Action) -> str:
    """The field the page shows. A type of graspsim.py's own that checks a number (positive_int)
    is a number field like int, told by its default - or, without one (--render_every), by what
    it says it returns."""
    if action.nargs == 0:
        return 'flag'
    if action.choices:
        return 'choice'
    returns = getattr(action.type, '__annotations__', {}).get('return')
    if action.type is int or returns in (int, 'int') or (
            action.type not in (str, float) and type(action.default) is int):
        return 'int'
    if action.type is float or returns in (float, 'float') or (
            action.type is not str and type(action.default) is float):
        return 'float'
    return 'str'


# argparse's own groups for options without one: what graspsim.py put in a group of its own
# (motion_gen_settings.py: MotionGenConfig, MotionGenPlanConfig) the page shows apart.
_GROUPS = {
    action: group.title
    for group in PARSER._action_groups
    if group.title not in ('positional arguments', 'options', 'optional arguments')
    for action in group._group_actions
}


def _help(action: argparse.Action) -> str:
    """The help text as --help prints it: BooleanOptionalAction adds "(default: %(default)s)",
    and any help text may use such placeholders."""
    if not action.help:
        return ''
    return PARSER._get_formatter()._expand_help(action)


def robot_configs() -> list[str]:
    """The robot TOML configs next to graspsim.py, as -r takes them (relative to graspsim/)."""
    root = graspsim_env.GRASPSIM_DIR
    return sorted(
        str(path.relative_to(root)) for path in (root / 'robot_configs').glob('*.toml')
    )


# `robot = "ur5e"` and `robot_cfg_path = "ur5e.yml"` at the top of a robot config, before its first
# [table] - the only two keys the page needs, so no TOML parser for them.
_TOML_STRING = re.compile(r'''\s*(robot|robot_cfg_path)\s*=\s*(?:"([^"]*)"|'([^']*)')''')


def sphere_config(robot_cfg_path: str) -> str | None:
    """The sphere editor's name for the cuRobo config a robot_cfg_path stands for, found the way
    utils.get_robot_cfg finds it: a file in graspsim's robot_configs/curobo/ is graspsim's own
    ("graspsim:franka.yml"); a name that is no file here is one of cuRobo's ("ur5e.yml"). Anything
    else the editor does not reach (None)."""
    root = graspsim_env.GRASPSIM_DIR
    local = root / robot_cfg_path
    if local.is_file():
        relative = os.path.relpath(local.resolve(), (root / 'robot_configs' / 'curobo').resolve())
        return None if relative.startswith('..') or os.sep in relative else f'graspsim:{relative}'
    return None if '/' in robot_cfg_path else robot_cfg_path


def robot_defaults() -> dict[str, str | None]:
    """Each robot's own robot_cfg_path - RobotSpec(name=..., robot_cfg_path=...) in robot.py - as the
    sphere editor names it. Read with ast: robot.py needs Isaac Sim to be imported."""
    tree = ast.parse((graspsim_env.GRASPSIM_DIR / 'robot.py').read_text())
    defaults = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'RobotSpec':
            values = {k.arg: k.value.value for k in node.keywords
                      if isinstance(k.value, ast.Constant) and isinstance(k.value.value, str)}
            if 'name' in values and 'robot_cfg_path' in values:
                defaults[values['name']] = sphere_config(values['robot_cfg_path'])
    return defaults


def robot_config_info() -> dict[str, dict]:
    """For each robot config next to graspsim.py: the robot it is for (franka where it names none,
    as load_robot_spec), and the cuRobo config its robot_cfg_path names, as the sphere editor names
    it (None: the robot's own, see robot_defaults). The page opens the collision spheres of the
    robot a run simulates with them."""
    root = graspsim_env.GRASPSIM_DIR
    info = {}
    for config in robot_configs():
        values = {}
        try:
            lines = (root / config).read_text().splitlines()
        except OSError:
            continue
        for line in lines:
            if line.lstrip().startswith('['):
                break
            match = _TOML_STRING.match(line)
            if match:
                values[match[1]] = match[2] if match[2] is not None else match[3]
        info[config] = {
            'robot': values.get('robot', 'franka').lower(),
            'sphere_config': sphere_config(values['robot_cfg_path']) if 'robot_cfg_path' in values else None,
        }
    return info


OPTIONS = [
    {
        'dest': a.dest,
        'flags': a.option_strings,
        'kind': 'choice' if a.dest in WEB_CHOICES else _kind(a),
        'choices': WEB_CHOICES.get(a.dest) or (list(a.choices) if a.choices else None),
        'default': WEB_DEFAULTS.get(a.dest, a.default),
        'help': _help(a),
        'group': _GROUPS.get(a),
    }
    for a in _ACTIONS
]


def _resolve(path: str) -> str:
    return path if os.path.isabs(path) else str(graspsim_env.GRASPSIM_DIR / path)


def parse(values: dict[str, Any]) -> tuple[list[str], argparse.Namespace]:
    """(command line, what graspsim.py parses out of it) for these form values. Options left out
    of `values` keep graspsim.py's default. ValueError with argparse's own message for anything
    graspsim.py would reject."""
    unknown = set(values) - {a.dest for a in _ACTIONS}
    if unknown:
        raise ValueError(f'Unbekannte Option(en): {", ".join(sorted(unknown))}')

    argv: list[str] = []
    for action in _ACTIONS:
        value = values.get(action.dest)
        if value is None:
            continue
        if isinstance(action, argparse.BooleanOptionalAction):
            # --headless / --no-headless: given only to move away from the default.
            if bool(value) != bool(action.default):
                argv.append(action.option_strings[0] if value else action.option_strings[1])
        elif action.nargs == 0:
            if bool(value) != bool(action.default):
                argv.append(max(action.option_strings, key=len))
        elif value == '' and _kind(action) in ('choice', 'int', 'float'):
            # An empty select or number field: graspsim.py's default.
            continue
        else:
            argv += [max(action.option_strings, key=len), str(value)]

    stderr = io.StringIO()
    try:
        with contextlib.redirect_stderr(stderr):
            namespace = PARSER.parse_args(argv)
    except SystemExit:
        message = stderr.getvalue().strip().splitlines()
        # "usage: ..." lines, then "<prog>: error: <what>" - only <what> is worth showing.
        raise ValueError(message[-1].split('error: ', 1)[-1] if message else 'Ungültige Optionen') from None
    return argv, namespace


def to_argv(values: dict[str, Any]) -> tuple[list[str], argparse.Namespace]:
    """The command line for these form values, and what graspsim.py will parse out of it.

    Raises ValueError (parse) for anything graspsim.py would reject, and for a scene directory,
    robot config or GPU that is not there - better now than after Isaac Sim's minute-long start.
    """
    argv, namespace = parse(values)

    scenes = getattr(namespace, 'scene_paths', None)
    if scenes and not os.path.isdir(_resolve(scenes)):
        raise ValueError(
            f'{scenes} gibt es im graspsim-Container nicht. Die Szenen-Verzeichnisse liegen unter '
            f'/share (= SCENES_DIR in .env).')
    config = getattr(namespace, 'robot_config', None)
    if config and not os.path.isfile(_resolve(config)):
        raise ValueError(f'Robot-Config {config} gibt es nicht (relativ zu graspsim/ oder absolut).')
    if GPUS and namespace.gpu not in WEB_CHOICES['gpu']:
        raise ValueError(f'GPU {namespace.gpu} gibt es im graspsim-Container nicht (nvidia-smi: '
                         f'{", ".join(str(i) for i in WEB_CHOICES["gpu"])}).')
    graspsim_main.check_setup(namespace, _reject)
    return argv, namespace


def run_robot(namespace: argparse.Namespace) -> str:
    """The robot a run simulates, as load_robot_spec picks it: the setup's, else --robot, else
    the robot config's (franka without one)."""
    if namespace.setup is not None:
        return namespace.setup.robot
    if namespace.robot:
        return namespace.robot
    config = namespace.robot_config
    if config:
        relative = os.path.relpath(_resolve(config), graspsim_env.GRASPSIM_DIR)
        return robot_config_info().get(relative, {}).get('robot', 'franka')
    return 'franka'


def run_fingers(namespace: argparse.Namespace) -> int:
    """How much longer the run's fingers are [mm]: the setup's (fingers.py), else 0."""
    return namespace.setup.finger_extension if namespace.setup is not None else 0


def scene_list(values: dict[str, Any], state=None) -> dict:
    """The scenes of the form's scene directory in graspsim's order, each with graspsim's output for
    the form's setup (or robot): whether a run like this one would skip it (graspsim.scene_done) -
    with rerun (--rerun) it runs it all the same, planned anew, with retest (--retest) tested anew -,
    the trajectories planned, how far
    the tested grasps got (grasp_results), and `state(scene file)`: its state in the current run
    (graspsim_job.scene_state)."""
    _argv, namespace = parse(values)
    directory = _resolve(namespace.scene_paths)
    if not os.path.isdir(directory):
        raise ValueError(f'{namespace.scene_paths} gibt es im graspsim-Container nicht.')
    robot = run_robot(namespace)
    scenes = []
    for scene_file in scene_files.find_scenes(directory, namespace.indices):
        scene_dir = os.path.dirname(scene_file)
        results, problem = grasp_results.find(scene_dir, namespace.setup, robot, namespace.tests.name)
        entry = {
            'name': os.path.basename(scene_dir),
            'path': scene_dir,
            'object_names': [o.name for o in scene_files.scene_objects(scene_file)],
            'done': graspsim_main.scene_done(namespace, robot, scene_dir),
            'rerun': namespace.rerun,
            'retest': namespace.retest,
            'planned': grasp_results.planned(scene_dir, namespace.setup, robot),
            # The sampler's file a run takes (with the setup's fingers' own first)
            'grasps': grasp_files.for_robot(scene_dir, robot, run_fingers(namespace)),
            'results': results.summary() if results else None,
            'problem': problem,
        }
        if state is not None:
            entry['run'] = state(scene_file)
        scenes.append(entry)
    return {
        'directory': directory,
        'robot': robot,
        'setup': namespace.setup.name if namespace.setup else None,
        'scenes': scenes,
    }


_GRASP_PATH = re.compile(r'^grasp_path:\s*(\S+)\s*$')


def grasp_poses(scene_file: str, robot: str | None = None, finger_extension: int = 0) -> dict[str, int]:
    """Per object name the grasp poses graspsim plans for: two per grasp of the sampler's file a
    run with `robot` takes (scene.py: _load_grasps; grasp_files.path_for - the UR5e's Hand-E's
    grasps_hand_e.hdf5 where the scene has it, its variant's first with a setup's longer fingers,
    else the scene.yaml's grasp_path, else the grasps.hdf5 beside it). {} without the file (or
    without h5py, which Isaac Sim's Python has)."""
    try:
        grasp_path = None
        with open(scene_file) as f:
            for line in f:
                match = _GRASP_PATH.match(line)
                if match:
                    grasp_path = match[1]
                    break
        path = grasp_files.path_for(scene_file, robot, grasp_path, finger_extension)
        if path is None:
            return {}
        import h5py
        with h5py.File(path, 'r') as f:
            return {name: 2 * int(f[name].shape[0]) for name in f.keys()}
    except (OSError, ImportError, KeyError, ValueError):
        return {}


def trial_objects(values: dict[str, Any], scene_dir: str) -> dict:
    """For a trial run of one scene with the form's options: each object (graspsim's index) with
    its grasp poses and the trajectories a trial run would test (grasp_results.trajectory_counts),
    and which planned file they come from."""
    _argv, namespace = parse(values)
    scene_file = os.path.join(scene_dir, scene_files.SCENE_FILE)
    if not os.path.isfile(scene_file):
        raise ValueError(f'Keine Szene (scene.yaml) in {scene_dir}.')
    robot = run_robot(namespace)
    poses = grasp_poses(scene_file, robot, run_fingers(namespace))
    planned, counts = grasp_results.trajectory_counts(
        scene_dir, namespace.setup, robot, namespace.max_trajectories)
    objects = [
        {'index': i, 'name': obj.name, 'poses': poses.get(obj.name),
         'trajectories': counts[i] if i < len(counts) else (0 if planned else None)}
        for i, obj in enumerate(scene_files.scene_objects(scene_file))
    ]
    return {'scene': scene_dir, 'planned': planned,
            'grasps': grasp_files.for_robot(scene_dir, robot, run_fingers(namespace)),
            'objects': objects}


def pendant_export(values: dict[str, Any], scene_dir: str, per_object: int, all_tests: bool,
                   tcp_z: float | None = None, sim_height_mm: float | None = None) -> dict:
    """The best grasps of one scene in the UR controller's Base frame (pendant_export.py), for the
    form's setup and test set: written next to its dataset and returned, with the CSV. `tcp_z` [m]:
    the pendant's TCP, where it is not the setup's; `sim_height_mm`: the grasps' heights from the
    simulation plus this, in place of the registration's."""
    import pendant_export as pendant

    _argv, namespace = parse(values)
    scene_file = os.path.join(_resolve(scene_dir), 'scene.yaml')
    if not os.path.isfile(scene_file):
        raise ValueError(f'{scene_dir}: keine scene.yaml')
    robot = run_robot(namespace)
    if robot != 'ur5e':
        raise ValueError(f'Pendant-Koordinaten gibt es nur für den UR5e, nicht für {robot}.')
    results, problem = grasp_results.find(os.path.dirname(scene_file), namespace.setup, robot, namespace.tests.name)
    if results is None:
        raise ValueError(problem or 'Für diese Szene gibt es keine GraspSim-Ergebnisse.')
    data = pendant.export(scene_file, results, namespace.setup, per_object, None if all_tests else 1, tcp_z,
                          sim_height_mm)
    written = pendant.write(results, data, graspsim_env.FILES_OWNER)
    return {'data': data, 'csv': pendant.to_csv(data), 'files': written}


def scene_dirs() -> list[str]:
    """The scene directories under /share (SCENES_DIR of .env), for the scene directory's choice."""
    return scene_files.scene_dirs(str(graspsim_env.SHARE_DIR))


def _reject(message: str):
    raise ValueError(message)
