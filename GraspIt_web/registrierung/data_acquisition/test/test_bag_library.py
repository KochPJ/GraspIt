"""Path, annotation, motion and housekeeping tests for the bag library.

Runs without ROS: bags here are built by hand as a metadata.yaml plus a minimal rosbag2 SQLite
file, so this is `python3 -m pytest test/test_bag_library.py` on any machine with pytest and
PyYAML. Frame decoding, stage-marker replay and TF extraction need rclpy and are not covered.

What is worth testing is everything that fails silently. A path check that lets `..` through
serves any file on the robot PC to anyone who can reach port 5000. An annotation anchored to the
wrong t0 puts every stage boundary in the wrong place, and nobody sees it until a policy trains
on it. A stage name outside the experiment's list quietly splits one stage into two in the
training data. A delete that overwrites an earlier trashed copy destroys a recording that cannot
be made again. None of those raise.
"""

import json
import os
import sqlite3

from data_acquisition.bag_library import (
    _safe_child,
    BagLibrary,
    BagLibraryError,
    format_rate,
    gripper_closed_01,
    GRIPPER_TYPE,
    INFO_KEYS,
    normalize_segments,
    parse_roots,
    render_info_txt,
)
import pytest
import yaml


FIRST_MESSAGE_NS = 1_786_018_185_500_000_000
# Deliberately earlier than the first message: rosbag2 may stamp starting_time before any data
# arrives, and annotations must be anchored to the data.
METADATA_START_NS = FIRST_MESSAGE_NS - 250_000_000


def gripper_cdr(g_po, g_obj=0):
    """Serialize a Robotiq2FGripperRobotInput the way CDR does: header, then eight uint8s."""
    return bytes([0, 1, 0, 0, 1, 1, 3, g_obj, 0, 0, g_po, 0])


def make_bag(parent, name, n_messages=10, extra_topics=()):
    """Create a bag rosbag2 would recognise: /tf with n messages 100 ms apart, plus extras.

    extra_topics is a sequence of (name, type, [(offset_ns, payload), ...]).
    """
    path = os.path.join(str(parent), name)
    os.makedirs(path)
    db_name = f'{name}_0.db3'
    conn = sqlite3.connect(os.path.join(path, db_name))
    conn.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, '
                 'type TEXT NOT NULL, serialization_format TEXT NOT NULL, '
                 'offered_qos_profiles TEXT NOT NULL)')
    conn.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, '
                 'timestamp INTEGER NOT NULL, data BLOB NOT NULL)')
    topics = [('/tf', 'tf2_msgs/msg/TFMessage',
               [(i * 100_000_000, b'\x00') for i in range(n_messages)])]
    topics.extend(extra_topics)
    meta_topics = []
    total = 0
    for topic_id, (topic, topic_type, messages) in enumerate(topics, start=1):
        conn.execute('INSERT INTO topics VALUES (?, ?, ?, ?, ?)',
                     (topic_id, topic, topic_type, 'cdr', ''))
        for offset, payload in messages:
            conn.execute('INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)',
                         (topic_id, FIRST_MESSAGE_NS + offset, payload))
        total += len(messages)
        meta_topics.append({
            'topic_metadata': {'name': topic, 'type': topic_type, 'serialization_format': 'cdr'},
            'message_count': len(messages),
        })
    conn.commit()
    conn.close()

    metadata = {'rosbag2_bagfile_information': {
        'version': 5,
        'storage_identifier': 'sqlite3',
        'duration': {'nanoseconds': max(0, n_messages - 1) * 100_000_000},
        'starting_time': {'nanoseconds_since_epoch': METADATA_START_NS},
        'message_count': total,
        'topics_with_message_count': meta_topics,
        'relative_file_paths': [db_name],
    }}
    with open(os.path.join(path, 'metadata.yaml'), 'w') as handle:
        yaml.safe_dump(metadata, handle)
    return path


@pytest.fixture
def root_dir(tmp_path):
    root = tmp_path / 'bags'
    (root / 'pick_place').mkdir(parents=True)
    make_bag(root / 'pick_place', 'bag_20260806_120000')
    make_bag(root / 'pick_place', 'bag_20260806_120100')
    (root / 'handover').mkdir()
    make_bag(root / 'handover', 'bag_20260806_120000')      # same name, different task
    (root / 'calib_output' / 'images').mkdir(parents=True)  # not bags at all
    make_bag(root, 'bag_20260806_130000')                   # recorded with no task selected
    return root


@pytest.fixture
def tasks_file(tmp_path):
    path = tmp_path / 'tasks.json'
    # The recording task is named with a space; its bags land in the sanitized folder name.
    path.write_text(json.dumps({'pick place': {'stage_labels': ['approach', 'grasp', 'lift']}}))
    return path


@pytest.fixture
def library(root_dir, tmp_path, tasks_file):
    lib = BagLibrary(parse_roots(f'local=Local={root_dir}'),
                     annotation_dir=str(tmp_path / 'annotations'), tasks_file=str(tasks_file))
    yield lib
    lib.close()


# --- roots ---------------------------------------------------------------------------------

def test_parse_roots_accepts_both_forms_and_skips_garbage():
    roots = parse_roots('a=Archive=/x, b=/y ,,broken, a=Dup=/z, =/nope')
    assert [(r.id, r.label, r.path) for r in roots] == [('a', 'Archive', '/x'), ('b', 'b', '/y')]


def test_unknown_or_unmounted_root_is_a_request_error(library, tmp_path):
    with pytest.raises(BagLibraryError):
        library.list_tasks('nope')
    missing = BagLibrary(parse_roots(f'm=M={tmp_path / "not_there"}'))
    assert missing.roots[0].to_dict()['exists'] is False
    with pytest.raises(BagLibraryError):
        missing.list_tasks('m')


# --- path safety ---------------------------------------------------------------------------

@pytest.mark.parametrize('parts', [
    ('..',), ('.',), ('',), ('/etc',), ('pick_place', '../../etc'), ('a/b',),
])
def test_safe_child_refuses_anything_leaving_the_root(tmp_path, parts):
    with pytest.raises(BagLibraryError):
        _safe_child(str(tmp_path), *parts)


def test_request_names_cannot_escape_the_root(library):
    for task, bag in [('..', 'bags'), ('pick_place', '..'), ('/tmp', 'x')]:
        with pytest.raises(BagLibraryError):
            library.bag_summary('local', task, bag)
        with pytest.raises(BagLibraryError):
            library.delete_bag('local', task, bag)


# --- discovery -----------------------------------------------------------------------------

def test_tasks_include_ungrouped_bags_and_skip_folders_without_bags(library, root_dir):
    library.delete_bag('local', 'pick_place', 'bag_20260806_120100')   # creates .trash/
    tasks = {t['id']: t for t in library.list_tasks('local')}
    assert set(tasks) == {'', 'handover', 'pick_place'}
    assert tasks['']['bag_count'] == 1
    assert tasks['pick_place']['bag_count'] == 1


def test_directory_without_metadata_is_not_a_bag(library, root_dir):
    # rosbag2 writes metadata.yaml on close, so this is what a bag still being recorded looks
    # like. It must be neither listed nor deletable.
    in_progress = root_dir / 'pick_place' / 'bag_20260806_125959'
    in_progress.mkdir()
    (in_progress / 'bag_20260806_125959_0.db3').write_bytes(b'')
    names = [b['name'] for b in library.list_bags('local', 'pick_place')]
    assert 'bag_20260806_125959' not in names
    with pytest.raises(BagLibraryError):
        library.delete_bag('local', 'pick_place', 'bag_20260806_125959')
    assert in_progress.exists()


def test_summary_comes_from_metadata(library):
    summary = library.bag_summary('local', 'pick_place', 'bag_20260806_120000')
    assert summary['message_count'] == 10
    assert summary['duration_s'] == pytest.approx(0.9)
    assert summary['topics'] == [
        {'name': '/tf', 'type': 'tf2_msgs/msg/TFMessage', 'message_count': 10}]
    assert summary['has_tf'] is True
    assert summary['gripper_topic'] is None


def test_non_sqlite_bag_is_refused_clearly(library, root_dir):
    meta_path = root_dir / 'pick_place' / 'bag_20260806_120000' / 'metadata.yaml'
    meta = yaml.safe_load(meta_path.read_text())
    meta['rosbag2_bagfile_information']['storage_identifier'] = 'mcap'
    meta_path.write_text(yaml.safe_dump(meta))
    with pytest.raises(BagLibraryError, match='mcap'):
        library.bag_detail('local', 'pick_place', 'bag_20260806_120000')


# --- experiment stages ---------------------------------------------------------------------

def test_stages_fall_back_to_the_recording_task_of_the_same_folder(library):
    assert library.stage_labels('local', 'pick_place') == (
        ['approach', 'grasp', 'lift'], 'recording_task')
    assert library.stage_labels('local', 'handover') == ([], 'none')
    assert library.stage_labels('local', '') == ([], 'none')


def test_experiment_stages_override_the_recording_task(library):
    library.save_task_annotation('local', 'pick_place', stage_labels=[' reach ', 'grasp', 'grasp'])
    assert library.stage_labels('local', 'pick_place') == (['reach', 'grasp'], 'experiment')


def test_an_empty_experiment_list_is_still_authoritative(library):
    # Clearing the list must not silently bring the recording task's stages back.
    library.save_task_annotation('local', 'pick_place', stage_labels=[])
    assert library.stage_labels('local', 'pick_place') == ([], 'experiment')


def test_bag_segments_must_use_the_experiments_stages(library):
    with pytest.raises(BagLibraryError, match='Not one of'):
        library.save_annotation('local', 'pick_place', 'bag_20260806_120000',
                                segments=[{'stage': 'wave', 't_start_s': 0, 't_end_s': 1}])
    with pytest.raises(BagLibraryError, match='no stages defined'):
        library.save_annotation('local', 'handover', 'bag_20260806_120000',
                                segments=[{'stage': 'grasp', 't_start_s': 0, 't_end_s': 1}])
    # A bag with no segments can always be saved - a note alone is a valid annotation.
    library.save_annotation('local', 'handover', 'bag_20260806_120000', description='no stages')


def test_removing_a_stage_reports_the_bags_that_still_use_it(library):
    library.save_annotation('local', 'pick_place', 'bag_20260806_120000',
                            segments=[{'stage': 'lift', 't_start_s': 0, 't_end_s': 1}])
    record = library.save_task_annotation(
        'local', 'pick_place', stage_labels=['approach', 'grasp'])
    assert record['bags_with_unknown_stages'] == ['bag_20260806_120000']
    # Reported, not rewritten.
    stored = library.load_annotation('local', 'pick_place', 'bag_20260806_120000')
    assert [s['stage'] for s in stored['segments']] == ['lift']


def test_saving_info_keeps_the_stage_list_and_vice_versa(library):
    library.save_task_annotation('local', 'pick_place', stage_labels=['a', 'b'])
    library.save_task_annotation('local', 'pick_place', info={'task': 'pick a cube'})
    library.save_task_annotation('local', 'pick_place', info={'prompt': 'pick up the cube'})
    record = library.load_task_annotation('local', 'pick_place')
    assert record['stage_labels'] == ['a', 'b']
    assert record['info'] == {'task': 'pick a cube', 'prompt': 'pick up the cube'}


def test_unknown_info_fields_are_rejected(library):
    with pytest.raises(BagLibraryError, match='Unknown info field'):
        library.save_task_annotation('local', 'pick_place', info={'favourite_colour': 'blue'})


# --- bag annotations -----------------------------------------------------------------------

def test_annotation_round_trip_anchored_to_first_message(library):
    saved = library.save_annotation(
        'local', 'pick_place', 'bag_20260806_120000', description='slipped',
        segments=[{'stage': 'grasp', 't_start_s': 0.5, 't_end_s': 0.8},
                  {'stage': 'approach', 't_start_s': 0.0, 't_end_s': 0.5}])

    assert saved['t0_ns'] == FIRST_MESSAGE_NS
    assert [s['stage'] for s in saved['segments']] == ['approach', 'grasp']
    assert saved['segments'][1]['t_start_ns'] == FIRST_MESSAGE_NS + 500_000_000
    assert saved['manually_edited'] is True
    assert 'quality' not in saved

    loaded = library.load_annotation('local', 'pick_place', 'bag_20260806_120000')
    assert loaded == saved


@pytest.mark.parametrize('segments, message', [
    ([{'stage': 'a', 't_start_s': 0, 't_end_s': 2},
      {'stage': 'b', 't_start_s': 1, 't_end_s': 3}], 'overlap'),
    ([{'stage': 'a', 't_start_s': 1, 't_end_s': 1}], 'ends at or before'),
    ([{'stage': 'a', 't_start_s': -1, 't_end_s': 1}], 'before the bag'),
    ([{'stage': ' ', 't_start_s': 0, 't_end_s': 1}], 'stage name'),
    ([{'stage': 'a', 't_start_s': 'soon', 't_end_s': 1}], 'non-numeric'),
])
def test_invalid_segments_are_rejected(segments, message):
    with pytest.raises(BagLibraryError, match=message):
        normalize_segments(segments, FIRST_MESSAGE_NS)


def test_touching_segments_are_allowed():
    clean = normalize_segments([{'stage': 'a', 't_start_s': 0, 't_end_s': 1},
                                {'stage': 'b', 't_start_s': 1, 't_end_s': 2}], 0)
    assert len(clean) == 2


def test_invalid_status_is_rejected_and_nothing_written(library):
    with pytest.raises(BagLibraryError):
        library.save_annotation('local', 'pick_place', 'bag_20260806_120000', status='done')
    assert library.load_annotation('local', 'pick_place', 'bag_20260806_120000') is None


def test_same_bag_name_under_two_tasks_does_not_collide(library):
    library.save_annotation('local', 'pick_place', 'bag_20260806_120000', description='one')
    library.save_annotation('local', 'handover', 'bag_20260806_120000', description='two')
    assert library.load_annotation(
        'local', 'pick_place', 'bag_20260806_120000')['description'] == 'one'
    assert library.load_annotation(
        'local', 'handover', 'bag_20260806_120000')['description'] == 'two'


def test_task_list_reports_counts(library):
    library.save_task_annotation('local', 'pick_place', info={'task': 'x', 'notes': ' '})
    library.save_annotation('local', 'pick_place', 'bag_20260806_120000', status='authorized')
    task = next(t for t in library.list_tasks('local') if t['id'] == 'pick_place')
    assert task['annotated_count'] == 1
    assert task['stage_label_count'] == 3
    assert task['info_filled'] == 1          # a blank value does not count as filled
    assert task['info_total'] == len(INFO_KEYS)

    bags = {b['name']: b['annotation'] for b in library.list_bags('local', 'pick_place')}
    assert bags['bag_20260806_120000']['status'] == 'authorized'
    assert bags['bag_20260806_120100']['annotated'] is False


def test_annotations_are_writable_on_a_read_only_root(root_dir, tmp_path):
    if os.geteuid() == 0:
        pytest.skip('root ignores directory permissions')
    lib = BagLibrary(parse_roots(f'local=Local={root_dir}'),
                     annotation_dir=str(tmp_path / 'annotations'))
    os.chmod(root_dir, 0o555)
    try:
        assert lib.roots[0].to_dict()['writable'] is False
        lib.save_annotation('local', '', 'bag_20260806_130000', description='still works')
        with pytest.raises(BagLibraryError, match='read-only'):
            lib.delete_bag('local', '', 'bag_20260806_130000')
    finally:
        os.chmod(root_dir, 0o755)
        lib.close()


# --- motion --------------------------------------------------------------------------------

def test_gripper_position_is_read_from_the_serialized_message():
    assert gripper_closed_01(gripper_cdr(0)) == 0.0
    assert gripper_closed_01(gripper_cdr(255)) == 1.0
    assert gripper_closed_01(gripper_cdr(51, g_obj=2)) == pytest.approx(0.2)
    assert gripper_closed_01(b'\x00\x01\x00\x00\x01') is None


def test_gripper_track_keeps_every_change_and_thins_steady_state(library, root_dir):
    # 1 kHz for one second: open for 0.5 s, then closed.
    messages = [(i * 1_000_000, gripper_cdr(0 if i < 500 else 255)) for i in range(1000)]
    make_bag(root_dir / 'pick_place', 'bag_20260806_140000',
             extra_topics=[('/Robotiq2FGripperRobotInputMsg', GRIPPER_TYPE, messages)])

    motion = library.bag_motion('local', 'pick_place', 'bag_20260806_140000')
    gripper = motion['gripper']
    assert gripper['available'] is True
    assert gripper['topic'] == '/Robotiq2FGripperRobotInputMsg'
    assert len(gripper['times_s']) < 120                     # ~50 Hz, not 1000
    close_index = gripper['closed_01'].index(1.0)
    assert gripper['times_s'][close_index] == pytest.approx(0.5)   # the change itself is kept
    # The dummy /tf messages never mention tool0_controller, so the track says why it is empty
    # instead of failing the request.
    assert motion['tcp'] == {'available': False,
                             'reason': 'No base -> tool0_controller transforms in /tf'}
    assert motion['config']['pred_horizon'] == 16


def test_bag_without_motion_topics_explains_itself(library, root_dir):
    make_bag(root_dir / 'handover', 'bag_20260806_150000')
    motion = library.bag_motion('local', 'handover', 'bag_20260806_150000')
    assert motion['gripper']['available'] is False
    assert 'gripper' in motion['gripper']['reason']


# --- experiment info -----------------------------------------------------------------------

def test_info_txt_follows_the_template_layout():
    text = render_info_txt({'date': '2026-09-14', 'recorded_by': 'Ole',
                            'notes': 'first line\nsecond line'})
    lines = text.splitlines()
    assert lines[0].startswith('# ----')
    assert 'date:            2026-09-14' in lines
    assert 'recorded by:     Ole' in lines
    assert 'type:            -' in lines                       # empty -> '-'
    notes = lines.index('notes:           first line')
    assert lines[notes + 1] == ' ' * 17 + 'second line'
    # Blank lines separate the same groups the template does.
    assert lines[lines.index('type:            -') + 1] == ''


def test_suggestions_are_facts_from_the_recordings(library, root_dir):
    (root_dir / '260914_cube').mkdir()
    make_bag(root_dir / '260914_cube', 'bag_a', n_messages=11)      # 1.0 s
    make_bag(root_dir / '260914_cube', 'bag_b', n_messages=31)      # 3.0 s
    suggestions = library.suggest_task_info('local', '260914_cube')

    assert suggestions['date'] == '2026-09-14'
    assert suggestions['episodes'] == '2'
    assert suggestions['duration'] == 'avg 2.0 s / total 4 s'
    assert suggestions['other_topics'] == '/tf (10 Hz)'
    for human_field in ('recorded_by', 'task', 'prompt', 'objects', 'scene', 'successful'):
        assert human_field not in suggestions


@pytest.mark.parametrize('rate, expected', [
    (0.0, ''),
    (0.23, '0.23 fps'),       # a CirLog frame every few seconds must not read as "0 fps"
    (2.5, '2.5 fps'),
    (29.97, '30 fps'),
    (467.2, '467 fps'),
])
def test_slow_rates_stay_visible(rate, expected):
    assert format_rate(rate, 'fps') == expected


def test_info_txt_is_written_into_the_experiment_folder(library, root_dir):
    library.save_task_annotation('local', 'pick_place', info={'task': 'pick and place'})
    path = library.write_task_info('local', 'pick_place')
    assert path == str(root_dir / 'pick_place' / 'info.txt')
    assert 'task:            pick and place' in (root_dir / 'pick_place' / 'info.txt').read_text()
    # A file in the experiment folder is not mistaken for a bag.
    assert len(library.list_bags('local', 'pick_place')) == 2
    with pytest.raises(BagLibraryError, match='Ungrouped'):
        library.write_task_info('local', '')


# --- housekeeping --------------------------------------------------------------------------

def test_delete_moves_to_trash_and_keeps_the_annotation(library, root_dir):
    library.save_annotation('local', 'pick_place', 'bag_20260806_120000', description='keep')
    result = library.delete_bag('local', 'pick_place', 'bag_20260806_120000')

    trashed = root_dir / '.trash' / 'pick_place' / 'bag_20260806_120000'
    assert result['trashed_to'] == str(trashed)
    assert (trashed / 'metadata.yaml').exists()
    assert not (root_dir / 'pick_place' / 'bag_20260806_120000').exists()
    assert library.load_annotation(
        'local', 'pick_place', 'bag_20260806_120000')['description'] == 'keep'


def test_second_delete_of_same_name_does_not_overwrite_first(library, root_dir):
    library.delete_bag('local', 'pick_place', 'bag_20260806_120000')
    make_bag(root_dir / 'pick_place', 'bag_20260806_120000', n_messages=3)
    library.delete_bag('local', 'pick_place', 'bag_20260806_120000')

    trashed = sorted(os.listdir(root_dir / '.trash' / 'pick_place'))
    assert len(trashed) == 2
    assert trashed[0] == 'bag_20260806_120000'
    assert trashed[1].startswith('bag_20260806_120000__')


def test_ungrouped_bag_is_trashed_at_trash_root(library, root_dir):
    library.delete_bag('local', '', 'bag_20260806_130000')
    assert (root_dir / '.trash' / 'bag_20260806_130000' / 'metadata.yaml').exists()
