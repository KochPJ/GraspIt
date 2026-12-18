"""Model and persistence tests for the scene store.

Runs without a ROS graph, a camera or a robot: data_acquisition.scene_store is deliberately
free of rclpy imports (the ROS conversion lives in scene_ros.py) so this can be
`python3 -m pytest test/test_scene_store.py` on any machine with pytest.

What is worth testing here is everything the robot cannot tell you is wrong. A bad
point-in-polygon puts an instrument in the wrong Ablageort and the arm places it there
confidently; a non-atomic write loses every container an operator drew, and they are only
re-creatable by standing at the camera; a slug collision silently overwrites one container with
another. None of those raise, and none of them look wrong in a screenshot.
"""

import json
import math
import os

from data_acquisition.scene_store import (
    current_labels,
    longest_edge_angle,
    point_in_polygon,
    polygon_center,
    rect_to_polygon,
    rescale_polygon,
    SceneStore,
    slugify,
    spoken_labels,
)
import pytest


@pytest.fixture
def store(tmp_path):
    return SceneStore(str(tmp_path / 'scene.json'), str(tmp_path / 'names.json'))


def container(name='Ablageort A', x=0.0, y=0.0, size=1.0, height=0.05, cid=None):
    """Build a container entry with a unit-square footprint at (x, y), as api_server does."""
    return {
        'id': cid or '',
        'name': name,
        'polygon_px': [{'u': 10, 'v': 20}, {'u': 40, 'v': 20},
                       {'u': 40, 'v': 60}, {'u': 10, 'v': 60}],
        'image_size': {'width': 2000, 'height': 1500},
        'frame': 'base',
        'footprint_m': [
            {'x': x, 'y': y, 'z': 0.0},
            {'x': x + size, 'y': y, 'z': 0.0},
            {'x': x + size, 'y': y + size, 'z': 0.0},
            {'x': x, 'y': y + size, 'z': 0.0},
        ],
        'center_m': {'x': x + size / 2, 'y': y + size / 2, 'z': 0.0},
        'place_height_m': height,
        'place_pose_m': {'x': x + size / 2, 'y': y + size / 2, 'z': height},
        'warning': None,
    }


# --- slugs and ids ---

def test_slugify_handles_umlauts_and_punctuation():
    assert slugify('Ablageort A') == 'ablageort_a'
    assert slugify('  Große Schale!  ') == 'grosse_schale'
    assert slugify('Ablageort  ---  B') == 'ablageort_b'


def test_slugify_never_returns_empty():
    # An id of '' would collide with "no id given", i.e. every unnamed container would
    # overwrite the previous one.
    assert slugify('!!!') == 'container'
    assert slugify('') == 'container'


def test_duplicate_names_get_distinct_ids(store):
    first = store.upsert_container(container('Ablageort A'))
    second = store.upsert_container(container('Ablageort A'))
    assert first['id'] == 'ablageort_a'
    assert second['id'] == 'ablageort_a_2'
    assert len(store.containers()) == 2


def test_update_keeps_id_and_created(store):
    first = store.upsert_container(container('Ablageort A'))
    entry = container('Ablageort Umbenannt', cid=first['id'])
    updated = store.upsert_container(entry)
    assert updated['id'] == first['id']
    assert updated['name'] == 'Ablageort Umbenannt'
    assert updated['created'] == first['created']
    assert len(store.containers()) == 1


def test_delete_container(store):
    store.upsert_container(container('Ablageort A'))
    assert store.delete_container('ablageort_a') is True
    assert store.delete_container('ablageort_a') is False
    assert store.containers() == []


# --- geometry ---

def test_rect_to_polygon_is_a_traversal():
    corners = rect_to_polygon({'x': 10, 'y': 20, 'width': 30, 'height': 40})
    assert [(c['u'], c['v']) for c in corners] == [
        (10.0, 20.0), (40.0, 20.0), (40.0, 60.0), (10.0, 60.0)]


def test_polygon_center_is_the_vertex_average():
    assert polygon_center([{'u': 10, 'v': 20}, {'u': 40, 'v': 20},
                           {'u': 40, 'v': 60}, {'u': 10, 'v': 60}]) == {'u': 25.0, 'v': 40.0}


def test_polygon_center_of_an_angled_shape():
    assert polygon_center([{'u': 0, 'v': 10}, {'u': 10, 'v': 0},
                           {'u': 20, 'v': 10}, {'u': 10, 'v': 20}]) == {'u': 10.0, 'v': 10.0}


def test_rescale_polygon_scales_both_axes():
    scaled = rescale_polygon([{'u': 10, 'v': 20}, {'u': 40, 'v': 20}],
                             {'width': 100, 'height': 100}, {'width': 200, 'height': 50})
    assert scaled == [{'u': 20.0, 'v': 10.0}, {'u': 80.0, 'v': 10.0}]


def test_rescale_polygon_passes_through_unknown_sizes():
    # A zero size means "no frame has arrived yet". Scaling by it would divide by zero or
    # collapse the shape to nothing; passing it through leaves it as drawn.
    poly = [{'u': 10, 'v': 20}, {'u': 40, 'v': 20}]
    assert rescale_polygon(poly, {'width': 0, 'height': 0},
                           {'width': 200, 'height': 200}) == poly


UNIT_SQUARE = [{'x': 0.0, 'y': 0.0}, {'x': 1.0, 'y': 0.0},
               {'x': 1.0, 'y': 1.0}, {'x': 0.0, 'y': 1.0}]


@pytest.mark.parametrize('point,expected', [
    ({'x': 0.5, 'y': 0.5}, True),
    ({'x': 0.01, 'y': 0.99}, True),
    ({'x': 1.5, 'y': 0.5}, False),
    ({'x': -0.5, 'y': 0.5}, False),
    ({'x': 0.5, 'y': 1.5}, False),
])
def test_point_in_polygon(point, expected):
    assert point_in_polygon(point, UNIT_SQUARE) is expected


def test_point_level_with_a_vertex_is_not_double_counted():
    # A ray cast that counts both edges meeting at a vertex flips `inside` twice and reports a
    # point that is plainly inside as outside. y=0.0 is exactly the height of two vertices.
    assert point_in_polygon({'x': 0.5, 'y': 0.0}, UNIT_SQUARE) is True


def test_point_in_polygon_handles_a_non_rectangular_quad():
    # Reprojected footprints are trapezoids, not rectangles — the camera looks at the bench at
    # an angle. A test on squares alone would pass with a bounding-box implementation.
    trapezoid = [{'x': 0.0, 'y': 0.0}, {'x': 4.0, 'y': 0.0},
                 {'x': 3.0, 'y': 2.0}, {'x': 1.0, 'y': 2.0}]
    assert point_in_polygon({'x': 2.0, 'y': 1.0}, trapezoid) is True
    # Inside the bounding box, outside the shape.
    assert point_in_polygon({'x': 0.2, 'y': 1.9}, trapezoid) is False


def test_point_in_polygon_rejects_degenerate_input():
    assert point_in_polygon({'x': 0.0, 'y': 0.0}, []) is False
    assert point_in_polygon({'x': 0.0, 'y': 0.0}, UNIT_SQUARE[:2]) is False


def test_container_at(store):
    store.upsert_container(container('Ablageort A', x=0.0, y=0.0))
    store.upsert_container(container('Ablageort B', x=10.0, y=10.0))
    assert store.container_at({'x': 0.5, 'y': 0.5, 'z': 0.0}) == 'ablageort_a'
    assert store.container_at({'x': 10.5, 'y': 10.5, 'z': 0.0}) == 'ablageort_b'
    assert store.container_at({'x': 5.0, 'y': 5.0, 'z': 0.0}) == ''
    assert store.container_at(None) == ''


def test_container_at_ignores_z():
    # The footprint is a patch of a horizontal plane; an object detected 30 cm above it is still
    # over that Ablageort. Testing z would make the answer depend on the plane_z calibration.
    store_z = SceneStore('/dev/null', '/dev/null')
    store_z._containers = {'a': container('A')}  # noqa: SLF001 - exercising the pure predicate
    assert store_z.container_at({'x': 0.5, 'y': 0.5, 'z': 0.3}) == 'a'


# --- objects ---

def test_objects_start_empty_with_zero_stamp(store):
    objects = store.objects()
    # Zero stamp is how a consumer tells "no detection has ever run" from "a detection ran and
    # the bench was clear". Those must not look the same.
    assert objects['stamp'] == 0.0
    assert objects['objects'] == []


def test_set_objects_replaces_wholesale(store):
    store.set_objects({'stamp': 1.0, 'objects': [{'id': 'a'}], 'frame': 'base'})
    store.set_objects({'stamp': 2.0, 'objects': [{'id': 'b'}], 'frame': 'base'})
    stored = store.objects()
    assert [o['id'] for o in stored['objects']] == ['b']


def test_objects_returns_a_copy(store):
    store.set_objects({'stamp': 1.0, 'objects': [{'id': 'a'}], 'frame': 'base'})
    store.objects()['objects'][0]['id'] = 'mutated'
    assert store.objects()['objects'][0]['id'] == 'a'


# --- names ---

def test_display_name_falls_back_to_the_code(store):
    # An empty table is the supported default, not a broken state.
    assert store.display_name('BT623R') == 'BT623R'
    store.set_names({'BT623R': 'Nadelhalter'})
    assert store.display_name('BT623R') == 'Nadelhalter'
    assert store.display_name('BM036R') == 'BM036R'


def test_set_names_strips_and_drops_blank_keys(store):
    assert store.set_names({'  BT623R ': ' Nadelhalter ', '': 'x'}) == {'BT623R': 'Nadelhalter'}


# --- persistence ---

def test_round_trip_through_disk(tmp_path):
    scene_path, names_path = str(tmp_path / 'scene.json'), str(tmp_path / 'names.json')
    first = SceneStore(scene_path, names_path)
    first.upsert_container(container('Ablageort A'))
    # Names before objects: set_names() relabels whatever is stored and bumps the stamp, so
    # setting them afterwards would overwrite the 5.0 this test is checking travelled to disk.
    first.set_names({'BT623R': 'Nadelhalter'})
    first.set_objects({'stamp': 5.0, 'frame': 'base', 'objects': [{'id': 'x'}]})

    second = SceneStore(scene_path, names_path)
    assert [c['name'] for c in second.containers()] == ['Ablageort A']
    assert second.objects()['stamp'] == 5.0
    assert second.display_name('BT623R') == 'Nadelhalter'


def test_writes_leave_no_temp_file_behind(tmp_path):
    store = SceneStore(str(tmp_path / 'scene.json'), str(tmp_path / 'names.json'))
    store.upsert_container(container('Ablageort A'))
    assert sorted(os.listdir(tmp_path)) == ['scene.json']


def test_corrupt_scene_file_does_not_prevent_startup(tmp_path):
    # This store is constructed inside the GUI backend's __init__. Raising here would take the
    # whole operator interface down over a hand-edited file.
    scene_path = tmp_path / 'scene.json'
    scene_path.write_text('{ not json')
    store = SceneStore(str(scene_path), str(tmp_path / 'names.json'))
    assert store.containers() == []
    assert store.objects()['stamp'] == 0.0
    # And it recovers: the next write produces a valid file.
    store.upsert_container(container('Ablageort A'))
    assert json.loads(scene_path.read_text())['containers']['ablageort_a']['name'] == 'Ablageort A'


def test_corrupt_names_file_falls_back_to_the_codes(tmp_path):
    names_path = tmp_path / 'names.json'
    names_path.write_text('[]')  # valid JSON, wrong shape
    store = SceneStore(str(tmp_path / 'scene.json'), str(names_path))
    assert store.names() == {}
    assert store.display_name('BT623R') == 'BT623R'


def test_snapshot_shape(store):
    store.upsert_container(container('Ablageort A'))
    snapshot = store.snapshot()
    assert set(snapshot) == {'version', 'containers', 'objects', 'held', 'detection_region'}
    assert isinstance(snapshot['containers'], list)
    assert snapshot['containers'][0]['id'] == 'ablageort_a'


def test_snapshot_is_sorted_by_name(store):
    store.upsert_container(container('Ablageort B'))
    store.upsert_container(container('Ablageort A'))
    assert [c['name'] for c in store.snapshot()['containers']] == ['Ablageort A', 'Ablageort B']


# --- spoken vocabulary ---

def obj(display_name, x=0, y=0, **kw):
    return {'display_name': display_name,
            'bbox': {'x': x, 'y': y, 'width': 10, 'height': 10}, **kw}


def test_unique_names_are_left_alone():
    labels = [o['label'] for o in spoken_labels([obj('Schere'), obj('Klemme', x=50)])]
    assert labels == ['Klemme', 'Schere']


def test_duplicates_are_lettered_left_to_right():
    # Detection order is deliberately the reverse of image order: the letters must follow what the
    # operator can see, not the order the camera happened to report.
    labelled = spoken_labels([obj('Schere', x=900), obj('Schere', x=100), obj('Klemme', x=500)])
    by_label = {o['label']: o['bbox']['x'] for o in labelled}
    assert by_label == {'Schere A': 100, 'Schere B': 900, 'Klemme': 500}


def test_duplicates_break_ties_on_y():
    labelled = spoken_labels([obj('Schere', x=100, y=800), obj('Schere', x=100, y=200)])
    assert [o['bbox']['y'] for o in labelled] == [200, 800]


def test_falls_back_to_the_catalogue_code():
    # display_name is absent only if the store never set it; class_name is what it would have
    # fallen back to anyway, so the vocabulary stays usable rather than dropping the object.
    labelled = spoken_labels([{'class_name': 'BT623R', 'bbox': {'x': 0, 'y': 0}}])
    assert [o['label'] for o in labelled] == ['BT623R']


def test_unnameable_objects_are_dropped():
    # No name at all means no word to say. Inventing one would produce a label the operator has no
    # way to guess, so it is better to leave the object out of the vocabulary entirely.
    assert spoken_labels([{'bbox': {'x': 0, 'y': 0}}, obj('Schere')]) == \
        spoken_labels([obj('Schere')])


def test_objects_without_a_bbox_sort_last_among_duplicates():
    labelled = spoken_labels([{'display_name': 'Schere'}, obj('Schere', x=100)])
    assert [o['label'] for o in labelled] == ['Schere A', 'Schere B']
    assert labelled[0]['bbox']['x'] == 100      # the one with a position comes first
    assert 'bbox' not in labelled[1]


def test_more_duplicates_than_letters_are_dropped_not_wrapped():
    # Wrapping would give two objects the same label, and the arm would go to the wrong one.
    labelled = spoken_labels([obj('Schere', x=i) for i in range(30)])
    assert len(labelled) == 26
    assert len({o['label'] for o in labelled}) == 26


def test_labelling_does_not_mutate_the_input():
    source = [obj('Schere', x=100), obj('Schere', x=900)]
    spoken_labels(source)
    assert all('label' not in o for o in source)


# --- picked instruments leave the scene ---
# The bug this fixes: after "nimm BT266R und leg in Box" the instrument was still in the scene
# and still drawn on the stream, at a position it had left minutes ago — and still looked like a
# valid target, so a second command naming it would have sent the arm back to bare bench.

def scene_with(store, *objects, stamp=100.0):
    store.set_objects({'stamp': stamp, 'frame': 'base',
                       'image_size': {'width': 2000, 'height': 1500},
                       'objects': [{'id': f'o{i}', **o} for i, o in enumerate(objects)]})


def test_take_object_removes_it_from_the_bench(store):
    scene_with(store, obj('Schere'), obj('Klemme', x=500))
    taken = store.take_object('Schere')
    assert taken is not None
    assert [o['display_name'] for o in store.objects()['objects']] == ['Klemme']


def test_take_object_records_what_is_held(store):
    scene_with(store, obj('Schere'))
    store.take_object('Schere')
    held = store.held()
    assert held['label'] == 'Schere'
    assert held['display_name'] == 'Schere'


def test_a_held_object_is_not_in_the_object_list(store):
    # It is somewhere nothing measured. Keeping it in the list would put an unobserved position
    # in the same array as observed ones.
    scene_with(store, obj('Schere'))
    store.take_object('Schere')
    assert store.objects()['objects'] == []
    assert store.snapshot()['held']['label'] == 'Schere'


def test_taking_keeps_the_stamp_and_bumps_the_revision(store):
    # The stamp says which labelling a command was spoken against. Taking an object removes one
    # name but changes the meaning of none of the others, so a command naming a DIFFERENT object
    # has to stay valid — refusing it breaks "nimm Schere A …, nimm Schere B …" halfway through.
    # The revision still moves, which is what tells the GUI to redraw.
    scene_with(store, obj('Schere'), obj('Klemme', x=500), stamp=100.0)
    before = store.objects()['revision']
    store.take_object('Schere')
    assert store.objects()['stamp'] == 100.0
    assert store.objects()['revision'] > before


def test_taking_an_unknown_label_is_not_an_error(store):
    # A grasp can close on empty bench, and a chain whose object was already removed must still
    # be allowed to finish.
    scene_with(store, obj('Schere'))
    assert store.take_object('Pinzette') is None
    assert store.take_object('') is None
    assert len(store.objects()['objects']) == 1


def test_release_forgets_the_held_object_without_putting_it_back(store):
    # Where it landed was never observed — it was dropped from the release height and may have
    # rolled. Re-adding it at a guessed position would make it a grasp target again.
    scene_with(store, obj('Schere'))
    store.take_object('Schere')
    released = store.release_held()
    assert released['label'] == 'Schere'
    assert store.held() is None
    assert store.objects()['objects'] == []


def test_release_with_nothing_held_is_a_no_op(store):
    assert store.release_held() is None


def test_taking_one_of_two_duplicates_removes_the_right_one(store):
    scene_with(store, obj('Schere', x=900), obj('Schere', x=100))
    store.take_object('Schere A')          # the left one
    remaining = store.objects()['objects']
    assert len(remaining) == 1
    assert remaining[0]['bbox']['x'] == 900


def test_held_survives_a_restart(tmp_path):
    paths = (str(tmp_path / 'scene.json'), str(tmp_path / 'names.json'))
    first = SceneStore(*paths)
    scene_with(first, obj('Schere'))
    first.take_object('Schere')
    assert SceneStore(*paths).held()['label'] == 'Schere'


def test_a_new_detection_does_not_clear_what_is_held(store):
    # A camera looking at the bench says nothing about what is in the gripper.
    scene_with(store, obj('Schere'))
    store.take_object('Schere')
    scene_with(store, obj('Klemme'), stamp=200.0)
    assert store.held()['label'] == 'Schere'


# --- the GUI's click-to-pick path ---

def test_take_object_at_a_pixel_inside_the_box(store):
    scene_with(store, obj('Schere', x=100, y=100), obj('Klemme', x=500, y=500))
    assert store.take_object_at(105, 105)['display_name'] == 'Schere'
    assert [o['display_name'] for o in store.objects()['objects']] == ['Klemme']


def test_take_object_at_a_pixel_on_bare_bench_takes_nothing(store):
    scene_with(store, obj('Schere', x=100, y=100))
    assert store.take_object_at(1500, 1500) is None
    assert len(store.objects()['objects']) == 1


def test_overlapping_boxes_take_the_smallest_containing_one(store):
    # An instrument lying on a larger one: the grasp point is inside both, and the tight box is
    # the thing the jaws actually closed on.
    store.set_objects({'stamp': 1.0, 'frame': 'base', 'objects': [
        {'id': 'big', 'display_name': 'Schale',
         'bbox': {'x': 0, 'y': 0, 'width': 400, 'height': 400}},
        {'id': 'small', 'display_name': 'Schere',
         'bbox': {'x': 100, 'y': 100, 'width': 50, 'height': 50}},
    ]})
    assert store.take_object_at(120, 120)['display_name'] == 'Schere'


# --- the whole pick path, end to end, without ROS ---
# The regression this guards: the chain executed, every step reported ✓, and the instrument was
# still in the scene and still drawn on the stream — so the next command aimed the arm at the
# spot it had been lifted from and closed on air.

def run_chain_against(store, actions, fail_on=None):
    """Plan a chain and walk it exactly as the executor does, updating `store` as it goes."""
    from data_acquisition.task_planner import plan_task_legs, run_legs

    legs = plan_task_legs(
        actions,
        {o['label']: o for o in current_labels(store.objects()['objects'] or [])},
        {c['name']: c for c in store.containers()},
        start={'x_mm': 0.0, 'y_mm': 0.0, 'z_mm': 50.0},
        travel_z_mm=111.0, grasp_z_mm=-33.0,
        grasp_rotvec=lambda e: (0.0, 3.14, 0.0), carry_rotvec=(0.0, 3.14, 0.0))

    def outcome(label):
        return {'success': label != fail_on, 'message': ''}

    return run_legs(
        legs,
        do_move=lambda leg: outcome(leg['label']),
        do_gripper=lambda action: outcome(action),
        do_detect=lambda: outcome('detect'),
        # Exactly what ApiServerNode._apply_gripper_to_scene does.
        after_success=lambda leg: (leg.get('kind') == 'gripper'
                                   and store.apply_gripper(leg['gripper'],
                                                           leg.get('object') or '')))


def bench(store):
    store.upsert_container(container('Box'))
    store.set_objects({'stamp': 100.0, 'frame': 'base',
                       'image_size': {'width': 2000, 'height': 1500},
                       'objects': [
                           {'id': 'a', 'display_name': 'BM077R',
                            'bbox': {'x': 100, 'y': 100, 'width': 80, 'height': 60},
                            'position_m': {'x': -0.087, 'y': -0.5625, 'z': -0.033},
                            'grasp': {'u': 140, 'v': 130, 'angle': 0.2,
                                      'width': 40, 'height': 12, 'quality': 0.9}},
                           {'id': 'b', 'display_name': 'BT266R',
                            'bbox': {'x': 900, 'y': 100, 'width': 80, 'height': 60},
                            'position_m': {'x': 0.2, 'y': -0.3, 'z': -0.033},
                            'grasp': {'u': 940, 'v': 130, 'angle': 0.0,
                                      'width': 40, 'height': 12, 'quality': 0.8}},
                       ]})


PICK_AND_PLACE_CHAIN = [
    {'command': 'move_to_pose', 'object': 'BM077R', 'destination': ''},
    {'command': 'close_gripper', 'object': 'BM077R', 'destination': ''},
    {'command': 'move_to_pose', 'object': 'BM077R', 'destination': 'Box'},
    {'command': 'open_gripper', 'object': 'BM077R', 'destination': ''},
]


def test_a_completed_pick_and_place_removes_the_instrument(store):
    bench(store)
    ok, _steps = run_chain_against(store, PICK_AND_PLACE_CHAIN)
    assert ok
    assert [o['display_name'] for o in store.objects()['objects']] == ['BT266R']
    assert store.held() is None                 # released into the Box, not still in the jaws


def test_the_removed_instrument_is_gone_from_the_vocabulary(store):
    # This is what stopped the second "nimm BM077R" from aiming at bare bench.
    bench(store)
    run_chain_against(store, PICK_AND_PLACE_CHAIN)
    assert [o['label'] for o in spoken_labels(store.objects()['objects'])] == ['BT266R']


def test_the_removed_instrument_draws_nothing(store):
    # No entry means no detection box and no grasp on the CirLog stream.
    bench(store)
    run_chain_against(store, PICK_AND_PLACE_CHAIN)
    drawn = store.objects()['objects']
    assert all(o['display_name'] != 'BM077R' for o in drawn)
    assert all(o.get('bbox') for o in drawn)


def test_a_chain_that_fails_after_the_grasp_still_reports_it_held(store):
    # The carry failed, but the instrument IS in the gripper. Leaving it on the bench would put a
    # box on the stream over a spot the instrument has left.
    bench(store)
    ok, _steps = run_chain_against(store, PICK_AND_PLACE_CHAIN, fail_on='travel to Box')
    assert not ok
    assert store.held()['label'] == 'BM077R'
    assert [o['display_name'] for o in store.objects()['objects']] == ['BT266R']


def test_a_chain_that_fails_at_the_grasp_leaves_the_instrument_alone(store):
    bench(store)
    ok, _steps = run_chain_against(store, PICK_AND_PLACE_CHAIN, fail_on='pick')
    assert not ok
    assert store.held() is None
    assert len(store.objects()['objects']) == 2


def test_a_pick_without_a_place_leaves_it_held(store):
    bench(store)
    ok, _steps = run_chain_against(store, PICK_AND_PLACE_CHAIN[:2])
    assert ok
    assert store.held()['label'] == 'BM077R'
    assert len(store.objects()['objects']) == 1


def test_apply_gripper_dispatches_pick_and_release(store):
    bench(store)
    assert store.apply_gripper('pick', 'BM077R')['display_name'] == 'BM077R'
    assert store.held()['label'] == 'BM077R'
    assert store.apply_gripper('place', 'BM077R')['label'] == 'BM077R'
    assert store.held() is None


# --- the longest edge, which is what the gripper is aligned to ---

def footprint(width, height, angle_deg=0.0, ox=0.0, oy=0.0):
    """Build a `width` x `height` metre rectangle on the work plane, rotated by `angle_deg`."""
    a = math.radians(angle_deg)
    return [{'x': ox + x * math.cos(a) - y * math.sin(a),
             'y': oy + x * math.sin(a) + y * math.cos(a), 'z': 0.0}
            for x, y in [(0, 0), (width, 0), (width, height), (0, height)]]


def deg(value):
    return None if value is None else round(math.degrees(value), 3)


def test_longest_edge_of_an_axis_aligned_box():
    assert deg(longest_edge_angle(footprint(0.30, 0.10))) == 0.0
    assert deg(longest_edge_angle(footprint(0.10, 0.30))) == 90.0


@pytest.mark.parametrize('angle', [15.0, 30.0, 45.0, 80.0])
def test_longest_edge_follows_an_angled_box(angle):
    assert deg(longest_edge_angle(footprint(0.30, 0.10, angle))) == angle


def test_longest_edge_is_undirected():
    # An edge has no head or tail: 120 deg and -60 deg are the same line, and the wrap keeps the
    # answer stable instead of flipping with the click order.
    assert deg(longest_edge_angle(footprint(0.30, 0.10, 120.0))) == -60.0


def test_longest_edge_is_independent_of_where_the_shape_sits():
    assert (longest_edge_angle(footprint(0.30, 0.10, 30.0))
            == longest_edge_angle(footprint(0.30, 0.10, 30.0, ox=1.5, oy=-2.0)))


def test_longest_edge_of_a_trapezoid_takes_the_actual_longest_side():
    # What a rectangle on the bench looks like through a camera at an angle — the reprojection
    # undoes the perspective, but a hand-drawn shape need not come back a perfect rectangle.
    trapezoid = [{'x': 0.0, 'y': 0.0}, {'x': 0.40, 'y': 0.0},
                 {'x': 0.30, 'y': 0.10}, {'x': 0.05, 'y': 0.10}]
    assert deg(longest_edge_angle(trapezoid)) == 0.0


def test_longest_edge_of_a_square_is_an_edge_not_a_diagonal():
    # All four sides tie; any of them is a valid answer, but never the diagonal.
    assert deg(longest_edge_angle(footprint(0.20, 0.20))) in (0.0, 90.0)


def test_no_footprint_has_no_edge():
    # Reprojection failed. A placing move then keeps the angle it grasped at.
    assert longest_edge_angle([]) is None
    assert longest_edge_angle([{'x': 0.0, 'y': 0.0}]) is None


def test_a_degenerate_footprint_has_no_edge():
    # Four points in the same spot: every edge is zero length, so there is no direction to take.
    assert longest_edge_angle([{'x': 0.0, 'y': 0.0}] * 4) is None


# --- migrating Ablageorte drawn before they could be angled ---

def test_a_stored_rect_becomes_four_corners(tmp_path):
    scene = tmp_path / 'scene.json'
    scene.write_text(json.dumps({'version': 1, 'objects': {'stamp': 0.0, 'objects': []},
                                 'containers': {'box': {
                                     'id': 'box', 'name': 'Box',
                                     'rect_px': {'x': 10, 'y': 20, 'width': 100, 'height': 40},
                                     'image_size': {'width': 2000, 'height': 1500},
                                     'frame': 'base', 'footprint_m': footprint(0.30, 0.10),
                                     'center_m': {'x': 0.15, 'y': 0.05, 'z': 0.0},
                                     'place_height_m': 0.09, 'place_pose_m': None,
                                     'warning': None}}}))
    migrated = SceneStore(str(scene), str(tmp_path / 'n.json')).containers()[0]
    assert [(c['u'], c['v']) for c in migrated['polygon_px']] == [
        (10.0, 20.0), (110.0, 20.0), (110.0, 60.0), (10.0, 60.0)]
    assert 'rect_px' not in migrated


def test_migration_derives_the_place_angle_from_the_stored_footprint(tmp_path):
    # An Ablageort drawn before this feature existed still orients the gripper — its reprojected
    # footprint was always there, nothing had asked it for its longest edge.
    scene = tmp_path / 'scene.json'
    scene.write_text(json.dumps({'version': 1, 'objects': {'stamp': 0.0, 'objects': []},
                                 'containers': {'box': {
                                     'id': 'box', 'name': 'Box',
                                     'rect_px': {'x': 0, 'y': 0, 'width': 100, 'height': 40},
                                     'footprint_m': footprint(0.30, 0.10, 30.0)}}}))
    migrated = SceneStore(str(scene), str(tmp_path / 'n.json')).containers()[0]
    assert deg(migrated['place_yaw_rad']) == 30.0


# --- renaming takes effect immediately ---
# display_name is baked into each object when it is stored, so without the relabel a rename would
# change nothing an operator can see — not the overlay chips, not the spoken vocabulary — until the
# next detection happened to run. Typing a name and watching nothing happen reads as broken.

def coded(code, x=0, **kw):
    """Build an object as api_server stores it: the catalogue code plus its derived name."""
    return {'class_name': code, 'display_name': code,
            'bbox': {'x': x, 'y': 0, 'width': 10, 'height': 10}, **kw}


def bench_codes(store, *objects, stamp=100.0):
    store.set_objects({'stamp': stamp, 'frame': 'base',
                       'image_size': {'width': 2000, 'height': 1500},
                       'objects': [{'id': f'o{i}', **o} for i, o in enumerate(objects)]})


def test_renaming_relabels_objects_already_stored(store):
    bench_codes(store, coded('BT266R'), coded('BM036R', x=500))
    store.set_names({'BT266R': 'Schere', 'BM036R': 'Pinzette'})
    assert [o['display_name'] for o in store.objects()['objects']] == ['Schere', 'Pinzette']


def test_renaming_changes_the_spoken_vocabulary_at_once(store):
    bench_codes(store, coded('BT266R'))
    assert [o['label'] for o in spoken_labels(store.objects()['objects'])] == ['BT266R']
    store.set_names({'BT266R': 'Schere'})
    assert [o['label'] for o in spoken_labels(store.objects()['objects'])] == ['Schere']


def test_renaming_bumps_the_stamp(store):
    # The vocabulary changed, so a command interpreted against the old words must be refused
    # rather than quietly resolve to something else.
    bench_codes(store, coded('BT266R'), stamp=100.0)
    store.set_names({'BT266R': 'Schere'})
    assert store.objects()['stamp'] > 100.0


def test_renaming_an_empty_scene_does_not_invent_a_stamp(store):
    # Nothing was relabelled, so nothing has gone stale — a bump here would refuse commands for no
    # reason.
    assert store.objects()['stamp'] == 0.0
    store.set_names({'BT266R': 'Schere'})
    assert store.objects()['stamp'] == 0.0


def test_the_letter_suffix_follows_the_new_name(store):
    bench_codes(store, coded('BT266R', x=900), coded('BT266R', x=100))
    store.set_names({'BT266R': 'Schere'})
    labelled = spoken_labels(store.objects()['objects'])
    assert [o['label'] for o in labelled] == ['Schere A', 'Schere B']
    assert labelled[0]['bbox']['x'] == 100          # still lettered left to right


def test_a_blank_name_removes_the_mapping(store):
    # Clearing the field in the GUI is how you revert a code to displaying as itself.
    bench_codes(store, coded('BT266R'))
    store.set_names({'BT266R': 'Schere'})
    store.set_names({'BT266R': '   '})
    assert store.names() == {}
    assert store.objects()['objects'][0]['display_name'] == 'BT266R'


def test_clearing_the_whole_table_reverts_every_object(store):
    bench_codes(store, coded('BT266R'), coded('BM036R', x=500))
    store.set_names({'BT266R': 'Schere', 'BM036R': 'Pinzette'})
    store.set_names({})
    assert [o['display_name'] for o in store.objects()['objects']] == ['BT266R', 'BM036R']


def test_an_unmapped_code_is_untouched_by_a_rename(store):
    # The shipped fallback must not regress: a code nobody has named keeps working as itself.
    bench_codes(store, coded('BT266R'), coded('BM077R', x=500))
    store.set_names({'BT266R': 'Schere'})
    assert [o['display_name'] for o in store.objects()['objects']] == ['Schere', 'BM077R']


def test_renaming_relabels_the_held_instrument(store):
    # It is not in the object list, so without this the GUI's "holding ..." chip goes stale
    # the moment you rename mid-task.
    bench_codes(store, coded('BT266R'))
    store.take_object('BT266R')
    store.set_names({'BT266R': 'Schere'})
    held = store.held()
    assert held['display_name'] == 'Schere'
    assert held['label'] == 'Schere'


def test_renaming_keeps_the_held_discriminator_letter(store):
    # Two of a kind were on the tray, so the held one is "… B"; the letter still says which.
    bench_codes(store, coded('BT266R', x=100), coded('BT266R', x=900))
    store.take_object('BT266R B')
    store.set_names({'BT266R': 'Schere'})
    assert store.held()['label'] == 'Schere B'


def test_two_codes_may_share_a_name(store):
    # Allowed — they letter apart like any duplicate. The GUI warns, because a spoken command can
    # then no longer distinguish the two instrument TYPES.
    bench_codes(store, coded('BT266R', x=100), coded('BM036R', x=900))
    store.set_names({'BT266R': 'Schere', 'BM036R': 'Schere'})
    assert [o['label'] for o in spoken_labels(store.objects()['objects'])] == [
        'Schere A', 'Schere B']


def test_names_survive_a_restart_with_the_relabel(tmp_path):
    paths = (str(tmp_path / 'scene.json'), str(tmp_path / 'names.json'))
    first = SceneStore(*paths)
    bench_codes(first, coded('BT266R'))
    first.set_names({'BT266R': 'Schere'})
    reloaded = SceneStore(*paths)
    assert reloaded.names() == {'BT266R': 'Schere'}
    assert reloaded.objects()['objects'][0]['display_name'] == 'Schere'


# --- the label travels with the object ---
# The operator's problem: two instruments of the same type both drew "Schere", so there was no way
# to tell which one a spoken command would take. The letter is derived over the whole set, in the
# backend, and shipped on each object — deriving it a second time in JavaScript is how the box
# comes to say "Schere B" while the interpreter resolves "Schere A".

def test_stored_objects_carry_their_spoken_label(store):
    bench_codes(store, coded('BT266R', x=900), coded('BT266R', x=100), coded('BM036R', x=500))
    store.set_names({'BT266R': 'Schere', 'BM036R': 'Pinzette'})
    by_x = {o['bbox']['x']: o['label'] for o in store.objects()['objects']}
    assert by_x == {100: 'Schere A', 900: 'Schere B', 500: 'Pinzette'}


def test_the_stored_label_matches_what_the_vocabulary_offers(store):
    # The two must never disagree — one is drawn on the box, the other is what can be said.
    bench_codes(store, coded('BT266R', x=900), coded('BT266R', x=100))
    store.set_names({'BT266R': 'Schere'})
    objs = store.objects()['objects']
    assert sorted(o['label'] for o in objs) == [o['label'] for o in spoken_labels(objs)]


def test_a_lone_object_gets_no_letter(store):
    bench_codes(store, coded('BT266R'))
    store.set_names({'BT266R': 'Schere'})
    assert store.objects()['objects'][0]['label'] == 'Schere'


def test_picking_one_of_a_pair_keeps_the_others_letter(store):
    # The letters are the words on screen and the words being spoken. The detection handed them
    # out and they stay until the next one — "Schere B" must not quietly become "Schere".
    bench_codes(store, coded('BT266R', x=100), coded('BT266R', x=900))
    store.set_names({'BT266R': 'Schere'})
    store.take_object('Schere A')
    remaining = store.objects()['objects']
    assert len(remaining) == 1
    assert remaining[0]['label'] == 'Schere B'


def test_naming_two_codes_alike_letters_them_apart(store):
    # Different instrument TYPES sharing a name become a pair that needs lettering.
    bench_codes(store, coded('BT266R', x=900), coded('BM036R', x=100))
    store.set_names({'BT266R': 'Schere', 'BM036R': 'Schere'})
    by_x = {o['bbox']['x']: o['label'] for o in store.objects()['objects']}
    assert by_x == {100: 'Schere A', 900: 'Schere B'}


def test_un_naming_keeps_the_letters_already_handed_out(store):
    bench_codes(store, coded('BT266R', x=900), coded('BM036R', x=100))
    store.set_names({'BT266R': 'Schere', 'BM036R': 'Schere'})
    store.set_names({'BT266R': 'Schere'})
    by_x = {o['bbox']['x']: o['label'] for o in store.objects()['objects']}
    # The name half changes and the letter does not — there is no collision left to resolve.
    assert by_x == {900: 'Schere B', 100: 'BM036R A'}


def test_label_objects_mutates_and_does_not_reorder(store):
    from data_acquisition.scene_store import label_objects
    objects = [coded('BT266R', x=900), coded('BT266R', x=100)]
    label_objects(objects)
    # The caller's order survives — the GUI colours boxes by position in this list.
    assert [o['bbox']['x'] for o in objects] == [900, 100]
    assert [o['label'] for o in objects] == ['Schere B', 'Schere A'] or \
           [o['label'] for o in objects] == ['BT266R B', 'BT266R A']


def test_a_stale_letter_is_cleared_not_kept(store):
    from data_acquisition.scene_store import label_objects
    objects = [coded('BT266R', x=100)]
    objects[0]['label'] = 'Schere Z'      # left over from a set it is no longer part of
    label_objects(objects)
    assert objects[0]['label'] == 'BT266R'


# --- the detection region ---
# It used to live only in the operator's browser (localStorage), so nothing on the robot could
# start a detection by itself: after a restart the first voice command failed with "no
# live-detection process running", and with a stale process it failed with a 408 because asking
# for the next inference cycle blocked until the camera gave up.

REGION = {'x': 210, 'y': 180, 'width': 900, 'height': 520}
SIZE = {'width': 2000, 'height': 1500}


def test_no_region_until_one_is_set(store):
    # Distinct from "the whole frame" — nobody has said where to look, so a detection must refuse
    # rather than search unbounded and find the bench and the robot's arm.
    assert store.detection_region() is None


def test_the_region_round_trips(store):
    store.set_detection_region(REGION, SIZE)
    saved = store.detection_region()
    assert saved['rect_px'] == REGION
    assert saved['image_size'] == SIZE


def test_the_region_survives_a_restart(tmp_path):
    # The whole point: a voice command after a container restart has to know where to look.
    paths = (str(tmp_path / 'scene.json'), str(tmp_path / 'names.json'))
    SceneStore(*paths).set_detection_region(REGION, SIZE)
    assert SceneStore(*paths).detection_region()['rect_px'] == REGION


def test_a_whole_frame_region_is_remembered_as_such(store):
    # None means the operator chose to search the whole frame. Kept faithfully rather than
    # second-guessed — but it must still read as "a region was set".
    store.set_detection_region(None, SIZE)
    saved = store.detection_region()
    assert saved is not None
    assert saved['rect_px'] is None


def test_setting_a_region_replaces_the_previous_one(store):
    store.set_detection_region(REGION, SIZE)
    later = {'x': 0, 'y': 0, 'width': 100, 'height': 100}
    store.set_detection_region(later, SIZE)
    assert store.detection_region()['rect_px'] == later


def test_the_region_is_returned_by_value(store):
    store.set_detection_region(REGION, SIZE)
    store.detection_region()['rect_px'] = {'x': 999}
    assert store.detection_region()['rect_px'] == REGION


def test_the_region_carries_the_size_it_was_drawn_at(store):
    # The rectangle is in published-image pixels and is normalised against the size it was drawn
    # against, not against whatever is being published when it is replayed.
    store.set_detection_region(REGION, {'width': 1000, 'height': 750})
    assert store.detection_region()['image_size'] == {'width': 1000, 'height': 750}


def test_the_region_is_independent_of_objects_and_containers(store):
    # It describes the physical work area, so a detection that finds nothing, or clearing the
    # scene, must not forget where to look.
    store.set_detection_region(REGION, SIZE)
    store.set_objects({'stamp': 1.0, 'frame': 'base', 'objects': []})
    assert store.detection_region()['rect_px'] == REGION


# --- where each kind of instrument belongs (the sorting station) ---
# A second fact about a catalogue code: not just what to CALL it, but where it BELONGS. The rule
# only ever restricts, and only for codes an operator has deliberately pinned to a place.

def test_nothing_is_assigned_by_default(store):
    # "any" is the default and stays the default — an empty table must not reject anything.
    assert store.placements() == {}
    assert store.assigned_destination('BT266R') is None


def test_a_placement_round_trips(store):
    store.upsert_container(container('Box'))
    store.set_placements({'BT266R': 'box'})
    assert store.placements() == {'BT266R': 'box'}
    assert store.assigned_destination('BT266R') == 'box'


def test_a_placement_naming_an_unknown_container_is_dropped(store):
    # A rule that can never be satisfied would reject every placement of that instrument with no
    # way for the operator to see why.
    store.set_placements({'BT266R': 'no_such_box'})
    assert store.placements() == {}
    assert store.assigned_destination('BT266R') is None


def test_placements_are_stored_by_id_so_a_rename_keeps_them(store):
    saved = store.upsert_container(container('Box'))
    store.set_placements({'BT266R': saved['id']})
    renamed = {**container('Ablageort A'), 'id': saved['id']}
    store.upsert_container(renamed)
    assert store.assigned_destination('BT266R') == saved['id']
    assert store.get_container(saved['id'])['name'] == 'Ablageort A'


def test_deleting_a_container_frees_its_assignments(store):
    # Leaving them dangling would reject every placement of those instruments — including into
    # the Ablageort drawn to replace this one — for a reason invisible in the GUI.
    store.upsert_container(container('Box'))
    store.upsert_container(container('Sieb'))
    store.set_placements({'BT266R': 'box', 'BM036R': 'box', 'BH415R': 'sieb'})
    freed = store.clear_placements_for('box')
    assert sorted(freed) == ['BM036R', 'BT266R']
    assert store.placements() == {'BH415R': 'sieb'}
    assert store.assigned_destination('BT266R') is None      # back to "any"


def test_clearing_placements_for_an_unassigned_container_is_a_no_op(store):
    store.upsert_container(container('Box'))
    store.set_placements({'BT266R': 'box'})
    assert store.clear_placements_for('sieb') == []
    assert store.placements() == {'BT266R': 'box'}


def test_names_and_placements_are_independent(store):
    # A code can be named without being assigned a place, or assigned one without being named.
    store.upsert_container(container('Box'))
    store.set_names({'BT266R': 'Schere'})
    store.set_placements({'BM036R': 'box'})
    assert store.display_name('BT266R') == 'Schere'
    assert store.assigned_destination('BT266R') is None
    assert store.display_name('BM036R') == 'BM036R'
    assert store.assigned_destination('BM036R') == 'box'


def test_setting_names_does_not_disturb_placements(store):
    store.upsert_container(container('Box'))
    store.set_placements({'BT266R': 'box'})
    store.set_names({'BT266R': 'Schere'})
    assert store.assigned_destination('BT266R') == 'box'


def test_both_survive_a_restart(tmp_path):
    paths = (str(tmp_path / 'scene.json'), str(tmp_path / 'names.json'))
    first = SceneStore(*paths)
    first.upsert_container(container('Box'))
    first.set_names({'BT266R': 'Schere'})
    first.set_placements({'BT266R': 'box'})
    second = SceneStore(*paths)
    assert second.names() == {'BT266R': 'Schere'}
    assert second.placements() == {'BT266R': 'box'}


def test_a_legacy_flat_names_file_still_loads(tmp_path):
    # The file began life as a bare {code: name} map, before placements existed.
    names = tmp_path / 'names.json'
    names.write_text(json.dumps({'BT266R': 'Schere', 'BM036R': 'Pinzette'}))
    store = SceneStore(str(tmp_path / 'scene.json'), str(names))
    assert store.names() == {'BT266R': 'Schere', 'BM036R': 'Pinzette'}
    assert store.placements() == {}
    assert store.display_name('BT266R') == 'Schere'


def test_a_legacy_file_is_rewritten_in_the_new_shape(tmp_path):
    names = tmp_path / 'names.json'
    names.write_text(json.dumps({'BT266R': 'Schere'}))
    store = SceneStore(str(tmp_path / 'scene.json'), str(names))
    store.set_names({'BT266R': 'Schere'})
    written = json.loads(names.read_text())
    assert set(written) == {'names', 'placements'}
    assert written['names'] == {'BT266R': 'Schere'}


# --- letters stay put until the next detection ---
# Reported: after "nimm Schere A, leg in Box, nimm Schere B, leg in Box" the second instrument
# stayed on the stream. Taking A re-lettered B to "Schere", so B's own pick looked for a
# "Schere B" that no longer existed and removed nothing. Separately, letters jumping on screen
# mid-session changed the very words the operator was about to say.

def two_scheren_and_a_box(store):
    store.upsert_container(container('Box'))
    store.set_names({'BT266R': 'Schere'})
    bench_codes(store,
                {**coded('BT266R', x=100), 'position_m': {'x': 0.1, 'y': 0.1, 'z': -0.033}},
                {**coded('BT266R', x=900), 'position_m': {'x': 0.3, 'y': 0.1, 'z': -0.033}})


def test_one_sentence_placing_both_scheren_empties_the_scene(store):
    two_scheren_and_a_box(store)
    chain = []
    for label in ('Schere A', 'Schere B'):
        chain += [
            {'command': 'move_to_pose', 'object': label, 'destination': ''},
            {'command': 'close_gripper', 'object': label, 'destination': ''},
            {'command': 'move_to_pose', 'object': label, 'destination': 'Box'},
            {'command': 'open_gripper', 'object': label, 'destination': ''},
        ]
    ok, _steps = run_chain_against(store, chain)
    assert ok
    assert store.objects()['objects'] == []
    assert store.held() is None


def test_after_taking_schere_a_the_vocabulary_still_offers_schere_b(store):
    two_scheren_and_a_box(store)
    store.take_object('Schere A')
    assert [o['label'] for o in current_labels(store.objects()['objects'])] == ['Schere B']


def test_a_click_to_pick_keeps_the_remaining_letters_too(store):
    two_scheren_and_a_box(store)
    store.take_object_at(105, 5)
    assert [o['label'] for o in store.objects()['objects']] == ['Schere B']


def test_editing_ablageorte_does_not_re_letter(store):
    # Re-deriving which Ablageort each object lies in must not become a back door for
    # renumbering.
    two_scheren_and_a_box(store)
    store.take_object('Schere A')
    store.reassign_object_containers()
    assert [o['label'] for o in store.objects()['objects']] == ['Schere B']


def test_a_new_detection_hands_out_fresh_letters(store):
    # The one moment renumbering is expected: the camera looked again.
    two_scheren_and_a_box(store)
    store.take_object('Schere A')
    bench_codes(store, coded('BT266R', x=900))
    assert [o['label'] for o in store.objects()['objects']] == ['Schere']


def test_a_rename_keeps_letters_when_nothing_collides(store):
    two_scheren_and_a_box(store)
    store.take_object('Schere A')
    store.set_names({'BT266R': 'Skalpell'})
    assert [o['label'] for o in store.objects()['objects']] == ['Skalpell B']


def test_a_rename_that_would_duplicate_a_label_re_letters_only_that_name(store):
    # One word naming two objects would send the arm to whichever was found first.
    bench_codes(store, coded('BT266R', x=900), coded('BM036R', x=100), coded('BH415R', x=500))
    store.set_names({'BT266R': 'Schere', 'BM036R': 'Schere'})
    by_x = {o['bbox']['x']: o['label'] for o in store.objects()['objects']}
    assert by_x == {100: 'Schere A', 900: 'Schere B', 500: 'BH415R'}


def test_the_gui_revision_only_ever_climbs(store):
    two_scheren_and_a_box(store)
    seen = [store.objects()['revision']]
    store.take_object('Schere A')
    seen.append(store.objects()['revision'])
    store.set_names({'BT266R': 'Skalpell'})
    seen.append(store.objects()['revision'])
    store.clear_objects()
    seen.append(store.objects()['revision'])
    # Strictly increasing, and never reset by a clear — a GUI that last saw 0 would otherwise
    # miss the change and keep drawing the cleared boxes.
    assert seen == sorted(set(seen))


def test_a_scene_saved_before_labels_were_stored_is_labelled_on_load(tmp_path):
    scene = tmp_path / 'scene.json'
    scene.write_text(json.dumps({'version': 1, 'containers': {}, 'objects': {
        'stamp': 5.0, 'objects': [coded('BT266R', x=900), coded('BT266R', x=100)]}}))
    store = SceneStore(str(scene), str(tmp_path / 'names.json'))
    by_x = {o['bbox']['x']: o['label'] for o in store.objects()['objects']}
    assert by_x == {100: 'BT266R A', 900: 'BT266R B'}
    assert store.objects()['stamp'] == 5.0
    assert store.objects()['revision'] == 0
