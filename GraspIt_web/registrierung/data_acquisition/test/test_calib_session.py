"""Tests for the calibration-capture tab's trajectory files and replay loop.

calib_session is free of rclpy, so this runs with plain pytest. The robot and the camera are two
fakes; what matters is that every pose in the chosen range is driven to and photographed exactly
once, that pause and failures stop at the right pose, and that resume carries on from there.
"""
import json
import os
import threading

from data_acquisition.calib_session import (
    CalibError,
    capture_image_path,
    IDLE,
    list_captures,
    list_trajectories,
    load_trajectory,
    PAUSED,
    ReplayRunner,
    trajectory_document,
    trajectory_filename,
    validate_range,
    write_json_atomic,
)
import pytest


def pose(i):
    return {'index': i, 'joints': [0.1 * i, -1.0, 1.0, -1.5, -1.5, 0.0]}


POSES = [pose(i) for i in range(6)]


class FakeArm:
    """Records moves and photos; can fail a given call or block until released."""

    def __init__(self, fail_move_at=None, fail_capture_at=None):
        self.moves, self.photos = [], []
        self.fail_move_at = fail_move_at
        self.fail_capture_at = fail_capture_at
        self.gate = None
        self.in_move = threading.Event()

    def move(self, joints):
        self.in_move.set()
        if self.gate is not None:
            self.gate.wait(5)
        self.moves.append(joints)
        if self.fail_move_at == len(self.moves) - 1:
            self.fail_move_at = None
            return False, 'planning failed'
        return True, 'ok'

    def capture(self, index, joints):
        self.photos.append(index)
        if self.fail_capture_at == index:
            self.fail_capture_at = None
            return False, 'no frame'
        return True, f'photo {index}'


def runner_for(arm):
    return ReplayRunner(arm.move, arm.capture, settle_s=0.0)


# --- files ---------------------------------------------------------------------------------

def test_trajectory_filename():
    assert trajectory_filename(' cali8 ') == 'cali8.json'
    assert trajectory_filename('cali8.json') == 'cali8.json'
    for bad in ('', '   ', '.json', '../x', 'a/b', '.hidden'):
        with pytest.raises(CalibError):
            trajectory_filename(bad)


def test_robot_cali_file_round_trip(tmp_path):
    # The shape robot_cali writes (cali8.json): loads unchanged, and saves back in that shape.
    legacy = {'created': '2026-10-05T13:23:14', 'poses': [
        {'index': 0, 'joint_names': ['a'] * 6, 'joints': [3.13, -1.89, 2.36, -2.06, -1.34, -1.54],
         'tcp': {'x': 0.31, 'y': 0.15, 'z': 0.29, 'q1': 0.0, 'q2': 0.0, 'q3': 0.0, 'q4': 1.0}}]}
    path = tmp_path / 'cali8.json'
    path.write_text(json.dumps(legacy))
    poses = load_trajectory(path)
    assert poses == legacy['poses']

    out = tmp_path / 'copy.json'
    write_json_atomic(out, trajectory_document(poses))
    assert json.loads(out.read_text())['poses'] == legacy['poses']
    assert not [p for p in tmp_path.iterdir() if p.name.endswith('.tmp')]


def test_bad_files_are_reported_not_raised_in_listing(tmp_path):
    (tmp_path / 'good.json').write_text(json.dumps({'poses': [pose(0)]}))
    (tmp_path / 'broken.json').write_text('{"poses": [')
    (tmp_path / 'noposes.json').write_text('{}')
    (tmp_path / '.hidden.json').write_text('{}')
    listed = {e['name']: e for e in list_trajectories(tmp_path)}
    assert set(listed) == {'good.json', 'broken.json', 'noposes.json'}
    assert listed['good.json']['poses'] == 1 and listed['good.json']['error'] is None
    assert listed['broken.json']['error'] and listed['noposes.json']['error']
    assert list_trajectories(tmp_path / 'missing') == []


def test_validate_range():
    assert validate_range(6, 0, None) == (0, 5)
    assert validate_range(6, '2', '4') == (2, 4)
    assert validate_range(6, 3, 3) == (3, 3)
    for start, end in ((4, 2), (-1, 3), (0, 6), ('x', 1)):
        with pytest.raises(CalibError):
            validate_range(6, start, end)
    with pytest.raises(CalibError):
        validate_range(0, 0, 0)


# --- replay --------------------------------------------------------------------------------

def test_runs_the_chosen_range_once_each():
    arm = FakeArm()
    runner = runner_for(arm)
    runner.start(POSES, 1, 4)
    runner.join(5)
    assert arm.photos == [1, 2, 3, 4]
    assert arm.moves == [POSES[i]['joints'] for i in (1, 2, 3, 4)]
    snap = runner.snapshot()
    assert snap['state'] == IDLE and snap['current'] == snap['total'] == 4
    assert snap['captured'] == 4 and 'Fertig' in snap['message']


def test_bad_joints_refuse_to_start():
    arm = FakeArm()
    runner = runner_for(arm)
    poses = [pose(0), {'index': 1, 'joints': [0.0] * 5}, pose(2)]
    with pytest.raises(CalibError):
        runner.start(poses, 0, 2)
    assert arm.moves == [] and runner.snapshot()['state'] == IDLE


def test_failed_move_pauses_at_that_pose_and_resume_repeats_it():
    arm = FakeArm(fail_move_at=2)
    runner = runner_for(arm)
    runner.start(POSES, 0, 5)
    runner.join(5)
    snap = runner.snapshot()
    assert snap['state'] == PAUSED and snap['next_index'] == 2
    assert arm.photos == [0, 1]
    assert 'planning failed' in snap['message']

    runner.resume()
    runner.join(5)
    assert arm.photos == [0, 1, 2, 3, 4, 5]
    assert runner.snapshot()['state'] == IDLE


def test_failed_photo_pauses_and_resume_retakes_it():
    arm = FakeArm(fail_capture_at=3)
    runner = runner_for(arm)
    runner.start(POSES, 0, 5)
    runner.join(5)
    assert runner.snapshot()['next_index'] == 3
    runner.resume()
    runner.join(5)
    assert arm.photos == [0, 1, 2, 3, 3, 4, 5]
    assert runner.snapshot()['captured'] == 6


def test_pause_finishes_the_pose_in_progress():
    arm = FakeArm()
    arm.gate = threading.Event()
    runner = runner_for(arm)
    runner.start(POSES, 0, 5)
    assert runner.running
    assert arm.in_move.wait(5)
    assert runner.pause()          # arrives while the first move is still on its way
    arm.gate.set()
    runner.join(5)
    snap = runner.snapshot()
    assert arm.photos == [0]       # the pose in progress is still photographed
    assert snap['state'] == PAUSED and snap['next_index'] == 1


def test_resume_needs_a_paused_run_and_start_replaces_it():
    arm = FakeArm(fail_move_at=1)
    runner = runner_for(arm)
    with pytest.raises(CalibError):
        runner.resume()
    runner.start(POSES, 0, 2)
    runner.join(5)
    assert runner.snapshot()['state'] == PAUSED
    runner.start(POSES, 4, 5)      # a new run discards the paused one
    runner.join(5)
    assert arm.photos[-2:] == [4, 5]
    runner.reset()
    assert runner.snapshot()['total'] == 0


def test_a_crash_in_the_robot_call_leaves_a_resumable_pause():
    def explode(_joints):
        raise RuntimeError('service gone')

    runner = ReplayRunner(explode, lambda i, j: (True, ''), settle_s=0.0)
    runner.start(POSES, 2, 3)
    runner.join(5)
    snap = runner.snapshot()
    assert snap['state'] == PAUSED and snap['next_index'] == 2
    assert 'service gone' in snap['message']


def test_drive_only_moves_without_photos():
    arm = FakeArm()
    runner = runner_for(arm)
    runner.start(POSES, 3, 3, photos=False)
    runner.join(5)
    assert arm.moves == [POSES[3]['joints']]
    assert arm.photos == []
    snap = runner.snapshot()
    assert snap['state'] == IDLE and snap['photos'] is False
    assert snap['current'] == snap['total'] == 1 and snap['captured'] == 0
    assert 'ohne Foto' in snap['message']


def test_drive_only_resumes_without_photos_and_a_photo_run_takes_them_again():
    arm = FakeArm(fail_move_at=1)
    runner = runner_for(arm)
    runner.start(POSES, 0, 2, photos=False)
    runner.join(5)
    assert runner.snapshot()['state'] == PAUSED and runner.snapshot()['next_index'] == 1
    runner.resume()
    runner.join(5)
    assert arm.photos == [] and len(arm.moves) == 4     # 0, 1 (failed), 1, 2
    assert runner.snapshot()['state'] == IDLE

    runner.start(POSES, 4, 5)                           # photos is the default again
    runner.join(5)
    assert arm.photos == [4, 5] and runner.snapshot()['photos'] is True


# --- photos to lay over the live view --------------------------------------------------------

def test_captures_list_runs_with_photos_newest_first(tmp_path):
    old, new, empty = tmp_path / '20261119_141912_real_test', tmp_path / 'test', tmp_path / 'leer'
    for run in (old, new, empty):
        run.mkdir()
    for index in (0, 1, 12):
        (old / f'cam_1__replay_{index:03d}.png').write_bytes(b'png')
    (old / 'depth_1__replay_000.png').write_bytes(b'png')
    (old / '0000.json').write_text('{}')
    (new / 'cam_1__replay_1000.png').write_bytes(b'png')
    (empty / 'trajectory.json').write_text('{}')
    os.utime(old, (1, 1))
    runs = list_captures(tmp_path)
    assert [(r['name'], r['images']) for r in runs] == [
        ('test', [1000]), ('20261119_141912_real_test', [0, 1, 12])]
    assert list_captures(tmp_path / 'fehlt') == []


def test_capture_image_only_inside_the_captures_folder(tmp_path):
    run = tmp_path / 'captures' / 'run1'
    run.mkdir(parents=True)
    (run / 'cam_1__replay_007.png').write_bytes(b'png')
    (tmp_path / 'cam_1__replay_007.png').write_bytes(b'outside')
    captures = tmp_path / 'captures'
    assert capture_image_path(captures, 'run1', 7) == run / 'cam_1__replay_007.png'
    for name, index in (('run1', 8), ('run1', -1), ('..', 7), ('', 7), ('run1/..', 7),
                        ('.', 7), ('..\\x', 7)):
        with pytest.raises(CalibError):
            capture_image_path(captures, name, index)
