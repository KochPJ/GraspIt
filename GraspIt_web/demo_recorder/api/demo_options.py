"""The options form, read out of demo_setup.py's own argparse parser - as graspsim's API does it.

The page shows every option `demo_setup.py --help` lists, with its defaults and help texts; an
option added there appears in the form on the next start of this API. Options in an argparse group
of their own get a section of their own.
"""

import argparse
import ast
import contextlib
import io
import os
import re
from typing import Any
from unittest import mock

import demo_env
import demo_plan
import demo_setup
import gpu as gpus
import real_camera
import robot_specs
import scene_list as scene_files
import setups


class _ParserCaught(Exception):
    pass


def _demo_parser() -> argparse.ArgumentParser:
    """demo_setup.py builds its parser inside parse_args() and parses sys.argv right away, so the
    parser is caught at parse_args() instead of being rebuilt here."""
    caught = []

    def catch(self, *args, **kwargs):
        caught.append(self)
        raise _ParserCaught

    with mock.patch.object(argparse.ArgumentParser, 'parse_args', catch):
        try:
            demo_setup.parse_args()
        except _ParserCaught:
            pass
    if not caught:
        raise RuntimeError('demo_setup.parse_args() never called ArgumentParser.parse_args()')
    return caught[0]


PARSER = _demo_parser()
_ACTIONS = [a for a in PARSER._actions if not isinstance(a, argparse._HelpAction)]

# The page is there to look at the setup: it streams it unless told otherwise. Random textures
# whenever the container has images for them (TEXTURES_DIR in .env).
WEB_DEFAULTS = {'livestream': 'webrtc'}
if demo_env.TEXTURES_DIR and demo_plan.texture_images(demo_env.TEXTURES_DIR):
    WEB_DEFAULTS['textures'] = demo_env.TEXTURES_DIR

# The GPUs the container has: --gpu offers them as a choice (the page lets one pick with more than
# one), as graspsim's API does.
GPUS = gpus.available()
WEB_CHOICES = {'gpu': [gpu['index'] for gpu in GPUS]} if GPUS else {}

# argparse's own groups for options without one: what demo_setup.py put in a group of its own.
_GROUPS = {
    action: group.title
    for group in PARSER._action_groups
    if group.title not in ('positional arguments', 'options', 'optional arguments')
    for action in group._group_actions
}


def _kind(action: argparse.Action) -> str:
    """The field the page shows. A type of demo_setup.py's own that checks a number
    (non_negative_int, positive_float) is a number field like int, told by its default."""
    if action.nargs == 0:
        return 'flag'
    if action.choices:
        return 'choice'
    if action.type is int or (action.type not in (None, str, float) and type(action.default) is int):
        return 'int'
    if action.type is float or (action.type not in (None, str) and type(action.default) is float):
        return 'float'
    return 'str'


def _help(action: argparse.Action) -> str:
    if not action.help:
        return ''
    return PARSER._get_formatter()._expand_help(action)


def _natural(path: str):
    return [int(part) if part.isdigit() else part for part in re.split(r'(\d+)', path)]


def scenes() -> list[str]:
    """The scenes (their directories) of the scene directories under /share (scene_dirs)."""
    found = set()
    for directory in scene_dirs():
        found.update(os.path.dirname(scene) for scene in scene_files.find_scenes(directory))
    return sorted(found, key=_natural)


def sphere_configs() -> dict[str, str]:
    """For each robot of demo_setup.py the cuRobo config of its collision spheres, as the sphere
    editor names it: graspsim's for that robot, so that it collides here as it does there - the
    robot_cfg_path of its RobotSpec in graspsim/robot.py (read with ast: robot.py needs Isaac Sim),
    found the way graspsim's utils.get_robot_cfg finds it. A file in graspsim's robot_configs/curobo/
    is graspsim's own ("graspsim:franka.yml"), a name that is no file there one of cuRobo's
    ("ur5e.yml") - as graspsim's API names them (graspsim_options.robot_defaults). Without graspsim
    (GRASPSIM_DIR), none."""
    root = demo_env.GRASPSIM_DIR
    try:
        tree = ast.parse((root / 'robot.py').read_text())
    except (OSError, SyntaxError):
        return {}
    own = (root / 'robot_configs' / 'curobo').resolve()
    configs = {}
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'RobotSpec'):
            continue
        values = {k.arg: k.value.value for k in node.keywords
                  if isinstance(k.value, ast.Constant) and isinstance(k.value.value, str)}
        name, path = values.get('name'), values.get('robot_cfg_path')
        if name not in demo_setup.ROBOT_NAMES or not path:
            continue
        local = root / path
        if local.is_file():
            if local.resolve().parent == own:
                configs[name] = f'graspsim:{local.name}'
        elif '/' not in path:
            configs[name] = path
    return configs


def _default(action: argparse.Action):
    default = WEB_DEFAULTS.get(action.dest, action.default)
    # A parsed default (resolution: (640, 480)) back as the text the option takes.
    if isinstance(default, tuple):
        return 'x'.join(str(v) for v in default)
    return default


OPTIONS = [
    {
        'dest': a.dest,
        'flags': a.option_strings,
        'kind': 'choice' if a.dest in WEB_CHOICES else _kind(a),
        'choices': WEB_CHOICES.get(a.dest) or (list(a.choices) if a.choices else None),
        'default': _default(a),
        'help': _help(a),
        'group': _GROUPS.get(a),
    }
    for a in _ACTIONS
]


def check_setup(setup: setups.Setup) -> None:
    """ValueError unless the setup fits its robot here: a start position for every joint - and
    every fixed camera's file has intrinsics the demo recorder can take (real_camera.py)."""
    setup.home_positions(robot_specs.ROBOTS[setup.robot].joint_names)
    for camera in setup.fixed_cameras:
        try:
            real_camera.load(f'cameras/{camera.file}')
        except ValueError as e:
            raise ValueError(f'Feste Kamera {camera.name}: {e}') from None


def save_setup(data) -> setups.Setup:
    """A setup from the page, checked and written to setups/<name>.json."""
    setup = setups.Setup.from_dict(data)
    check_setup(setup)
    setups.save(setup, owner=demo_env.SETUPS_OWNER)
    return setup


def robots() -> dict[str, dict]:
    """For each robot of demo_setup.py what the page's placement view draws it with: its start
    pose by joint name and its distance from the table's edges (robot_specs.py)."""
    return {name: spec.summary() for name, spec in robot_specs.ROBOTS.items()}


def _argv(values: dict[str, Any]) -> list[str]:
    """The command line for these form values (options left out keep demo_setup.py's default)."""
    unknown = set(values) - {a.dest for a in _ACTIONS}
    if unknown:
        raise ValueError(f'Unbekannte Option(en): {", ".join(sorted(unknown))}')

    argv: list[str] = []
    for action in _ACTIONS:
        value = values.get(action.dest)
        if value is None:
            continue
        if isinstance(action, argparse.BooleanOptionalAction):
            if bool(value) != bool(action.default):
                argv.append(action.option_strings[0] if value else action.option_strings[1])
        elif action.nargs == 0:
            if bool(value) != bool(action.default):
                argv.append(max(action.option_strings, key=len))
        elif value == '' and (action.choices or _kind(action) in ('int', 'float') or action.default is None):
            # An empty select, number field or field without a default: demo_setup.py's default.
            continue
        elif str(value).startswith('-'):
            # A value like -0.15,0.1 would otherwise be taken for an option.
            argv.append(f'{max(action.option_strings, key=len)}={value}')
        else:
            argv += [max(action.option_strings, key=len), str(value)]
    return argv


def parse(values: dict[str, Any]) -> tuple[list[str], argparse.Namespace]:
    """(command line, what demo_setup.py parses out of it); ValueError with argparse's own message
    for anything it would reject."""
    argv = _argv(values)
    stderr = io.StringIO()
    try:
        with contextlib.redirect_stderr(stderr):
            namespace = PARSER.parse_args(argv)
    except SystemExit:
        message = stderr.getvalue().strip().splitlines()
        raise ValueError(message[-1].split('error: ', 1)[-1] if message else 'Ungültige Optionen') from None
    # The cameras it would record with (demo_setup.check_setup): what decides, with the rest of
    # demo_plan.settings, whether a scene is recorded already. to_argv checks them.
    try:
        namespace.recorded_cameras = real_camera.recorded(namespace.setup, namespace.cameras)
    except ValueError:
        namespace.recorded_cameras = []
    return argv, namespace


def _writable(path: str) -> bool:
    """Whether `path` can be written or made: the nearest directory that is there allows it."""
    current = os.path.abspath(path)
    while not os.path.exists(current):
        parent = os.path.dirname(current)
        if parent == current:
            return False
        current = parent
    return os.path.isdir(current) and os.access(current, os.W_OK)


def to_argv(values: dict[str, Any]) -> tuple[list[str], argparse.Namespace]:
    """The command line for these form values, and what demo_setup.py will parse out of it.

    Raises ValueError with argparse's own message for anything demo_setup.py would reject, and
    for scenes that are not there, an output directory it cannot write, a texture directory
    without images or a GPU it does not have - better now than after Isaac Sim's start.
    """
    argv, namespace = parse(values)

    if not os.path.isdir(namespace.scene_paths):
        raise ValueError(
            f'{namespace.scene_paths} gibt es im demo_recorder-Container nicht. Die Szenen-Verzeichnisse '
            f'liegen unter /share (= SCENES_DIR in .env).')
    if namespace.record:
        if not demo_setup.scene_files(namespace):
            raise ValueError(f'Keine Szene (scene.yaml) in {namespace.scene_paths}')
        if not _writable(namespace.output_dir):
            raise ValueError(
                f'{namespace.output_dir} ist im demo_recorder-Container nicht beschreibbar - ist /share '
                f'dort nur lesend eingehängt (docker-compose.yml)?')
    else:
        try:
            scene_file = demo_setup.preview_scene(namespace)
        except ValueError as e:
            raise ValueError(str(e)) from None
        if not os.path.isfile(scene_file):
            raise ValueError(
                f'{namespace.scene} gibt es im demo_recorder-Container nicht (oder ohne scene.yaml). '
                f'Die Szenen-Verzeichnisse liegen unter /share (= SCENES_DIR in .env).')
    demo_setup.check_setup(namespace, _reject)
    demo_setup.check_textures(namespace, _reject)
    demo_setup.check_tests(namespace, _reject)
    if GPUS and namespace.gpu not in WEB_CHOICES['gpu']:
        raise ValueError(f'GPU {namespace.gpu} gibt es im demo_recorder-Container nicht (nvidia-smi: '
                         f'{", ".join(str(i) for i in WEB_CHOICES["gpu"])}).')
    if namespace.setup is not None:
        check_setup(namespace.setup)
    return argv, namespace


def scene_list(values: dict[str, Any], state=None) -> dict:
    """The scenes of the form's scene directory, as a recording would go through them, each with
    what it would take from it (demo_plan.overview) and `state(scene_dir)`: its state in the
    current recording (demo_job.scene_state)."""
    _argv_, namespace = parse(values)
    directory = namespace.scene_paths
    if not os.path.isdir(directory):
        raise ValueError(f'{directory} gibt es im demo_recorder-Container nicht.')
    scenes = []
    for scene_file in demo_setup.scene_files(namespace):
        entry = demo_plan.overview(scene_file, namespace.setup, namespace)
        if state is not None:
            entry['run'] = state(entry['path'])
        scenes.append(entry)
    return {'directory': directory, 'setup': namespace.setup.name if namespace.setup else None, 'scenes': scenes}


def scene_dirs() -> list[str]:
    """The scene directories under /share (SCENES_DIR of .env: scenes_3/, scenes_4/ ...), for the
    scene directory's choice - graspsim's scene_list.scene_dirs, as graspsim's page has them."""
    return scene_files.scene_dirs(str(demo_env.SHARE_DIR))


def _reject(message: str):
    raise ValueError(message)
