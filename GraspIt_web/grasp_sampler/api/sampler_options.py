"""The options form, read out of grasp_sampler/main.py's own argparse parser.

The GUI shows the options `python main.py --help` lists, with main.py's defaults and help texts -
all but the two that open trimesh windows, which the browser's 3D view replaces. Nothing else
about them is repeated here: an option added to main.py appears in the form on the next start.
"""

import argparse
import contextlib
import io
from typing import Any
from unittest import mock

import sampler_env
import main as sampler_main
from gripper import check_extension
from sampler import CONTACT_CHOICES  # noqa: F401 - server.py's


class _ParserCaught(Exception):
    pass


def _sampler_parser() -> argparse.ArgumentParser:
    """main.py builds its parser inside parse_arguments() and parses sys.argv right away, so the
    parser is caught at parse_args() instead of being rebuilt here."""
    caught = []

    def catch(self, *args, **kwargs):
        caught.append(self)
        raise _ParserCaught

    with mock.patch.object(argparse.ArgumentParser, 'parse_args', catch):
        try:
            sampler_main.parse_arguments()
        except _ParserCaught:
            pass
    if not caught:
        raise RuntimeError('main.parse_arguments() never called parse_args()')
    return caught[0]


# Never passed, so main.py keeps their default (off): the 3D view shows the scene and its grasps.
HIDDEN = {'visualize_single', 'visualize_all'}

PARSER = _sampler_parser()
_ACTIONS = [
    a for a in PARSER._actions
    if not isinstance(a, argparse._HelpAction) and a.dest not in HIDDEN
]


def _kind(action: argparse.Action) -> str:
    if action.nargs == 0:
        return 'flag'
    if action.type is int:
        return 'int'
    if action.type is float:
        return 'float'
    return 'str'


OPTIONS = [
    {
        'dest': a.dest,
        'flags': a.option_strings,
        'kind': _kind(a),
        'default': a.default,
        'help': a.help or '',
        # The values main.py allows (argparse choices), else null
        'choices': list(a.choices) if a.choices else None,
    }
    for a in _ACTIONS
]


# main.py's default for the scene directory is relative ('scenes/'); the form takes absolute paths,
# one of the share's scene directories to begin with.
for option in OPTIONS:
    if option['dest'] == 'scenes_path_yml':
        option['default'] = sampler_env.default_scenes_dir()


def to_argv(values: dict[str, Any]) -> tuple[list[str], argparse.Namespace]:
    """The command line for these form values, and what main.py will parse out of it.

    Options left out of `values` keep main.py's default. Raises ValueError with argparse's own
    message for anything main.py would reject.
    """
    unknown = set(values) - {a.dest for a in _ACTIONS}
    if unknown:
        raise ValueError(f'Unbekannte Option(en): {", ".join(sorted(unknown))}')

    argv: list[str] = []
    for action in _ACTIONS:
        if action.dest not in values or values[action.dest] is None:
            continue
        value = values[action.dest]
        if action.dest == 'scenes_path_yml':
            value = sampler_env.to_sampler_path(value)
        flag = max(action.option_strings, key=len)
        if action.nargs == 0:
            # store_true / store_false: the flag is given only to move away from the default.
            if bool(value) != bool(action.default):
                argv.append(flag)
        elif value != '' or action.type in (None, str):
            argv += [flag, str(value)]

    stderr = io.StringIO()
    try:
        with contextlib.redirect_stderr(stderr):
            namespace = PARSER.parse_args(argv)
    except SystemExit:
        message = stderr.getvalue().strip().splitlines()
        # "usage: ..." lines, then "<prog>: error: <what>" - only <what> is worth showing.
        raise ValueError(message[-1].split('error: ', 1)[-1] if message else 'Ungültige Optionen') from None
    # As main.py checks them after parsing (parse_arguments)
    check_extension(namespace.gripper, namespace.finger_extension)
    if namespace.normal_radius < 0:
        raise ValueError(f'--normal_radius {namespace.normal_radius}: nicht negativ')
    if namespace.max_misses < 0:
        raise ValueError(f'--max_misses {namespace.max_misses}: nicht negativ')
    return argv, namespace
