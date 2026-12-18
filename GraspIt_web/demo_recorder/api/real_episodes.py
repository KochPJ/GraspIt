"""Which bags of the real cell there are (Demo-Aufnahme (Real)), for the page's episode view, and one of
them taken out. What is in one: demo_episodes.py, as a simulated episode's.

    <REAL_DEMOS_DIR>/<task>/bag_<stamp>/        the recorder service's, one folder for each task
    <REAL_DEMOS_DIR>/bag_<stamp>/               recorded without a task
    <REAL_DEMOS_DIR>/.trash/<task>/             the ones taken out (as bag_library.py of registrierung)

A bag still being recorded has no metadata.yaml yet and is not listed.
"""

import datetime
import os
import re
import shutil

import demo_env
import demo_plan
import real_episode
import ros_bag

TRASH = '.trash'


def _root() -> str:
    return os.path.realpath(demo_env.REAL_DEMOS_DIR)


def _directory(task: str) -> str:
    """A task's folder, '' the bags without one."""
    if task and (task in ('.', '..') or task.startswith('.') or os.path.basename(task) != task):
        raise ValueError(f'{task!r} ist kein Aufgaben-Ordner.')
    return os.path.join(_root(), task) if task else _root()


def _bags(directory: str) -> list:
    """Its bags, the latest first."""
    try:
        names = os.listdir(directory)
    except OSError:
        return []
    return sorted((name for name in names if demo_plan.is_episode(os.path.join(directory, name))), reverse=True)


def tasks() -> dict:
    """The folders that have bags: { directory, tasks: [{ task, episodes }] }."""
    root = _root()
    try:
        names = sorted(name for name in os.listdir(root)
                       if not name.startswith('.') and os.path.isdir(os.path.join(root, name))
                       and not ros_bag.is_bag(os.path.join(root, name)))
    except OSError:
        names = []
    counted = [{'task': name, 'episodes': len(_bags(os.path.join(root, name)))} for name in ['', *names]]
    return {'directory': root, 'tasks': [entry for entry in counted if entry['episodes']]}


def _duration(path: str) -> float:
    """How long the bag is [s], by its metadata.yaml - without opening it."""
    try:
        with open(os.path.join(path, ros_bag.METADATA)) as f:
            found = re.search(r'^  duration:\s*\n\s*nanoseconds:\s*(\d+)', f.read(), re.MULTILINE)
    except OSError:
        found = None
    return int(found.group(1)) / 1e9 if found else 0.0


def episodes(task: str) -> dict:
    """A task's bags, the latest first: { directory, task, episodes: [{ path, file, object, object_index,
    result, duration, recorded_at }] } - object and result only with predefined grasp poses."""
    directory = _directory(task)
    if not os.path.isdir(directory):
        raise FileNotFoundError(f'Zu {task} gibt es keine Aufnahmen ({directory}).')
    found = []
    for name in _bags(directory):
        path = os.path.join(directory, name)
        grasp = real_episode.read_grasp(path)
        found.append({
            'path': path, 'file': name, 'object': grasp.get('name'), 'object_index': grasp.get('object'),
            'result': grasp.get('result'), 'duration': round(_duration(path), 2),
            'recorded_at': real_episode.recorded_at(path),
        })
    return {'directory': directory, 'task': task, 'episodes': found}


def delete(path: str) -> dict:
    """Moves a bag to .trash/<task>/ - a recording on the real robot cannot be made again. Returns the
    task's bags as they are now."""
    root, real = _root(), os.path.realpath(path or '')
    directory = os.path.dirname(real)
    task = os.path.relpath(directory, root)
    task = '' if task == '.' else task
    if os.path.commonpath([real, root]) != root or directory != _directory(task):
        raise PermissionError(f'{path} ist keine Aufnahme unter {root}.')
    if not demo_plan.is_episode(real):
        raise FileNotFoundError(f'{path} gibt es nicht (mehr).')
    trash = os.path.join(root, TRASH, task) if task else os.path.join(root, TRASH)
    os.makedirs(trash, exist_ok=True)
    target = os.path.join(trash, os.path.basename(real))
    if os.path.exists(target):
        target += datetime.datetime.now().strftime('__%Y%m%d_%H%M%S')
    shutil.move(real, target)
    left = episodes(task) if os.path.isdir(directory) else {'directory': directory, 'task': task, 'episodes': []}
    return {'message': f'{os.path.basename(real)} nach {trash} verschoben', **left}
