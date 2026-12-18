"""Tests for driving onto grasp poses from a pendant dataset (grasp_targets).

Plain pytest, no ROS. OLD and NEW are the same grasp (Charger_1, rank 1) from two versions of
calib_data/captures/20261119_141912_real_test/pendant_dataset.test-config_max100*.json: the same
TCP pose, but the newer file's TCP is turned 90 deg about the approach axis (fingers along the
flange's X), so its flange pose is turned too. Re-deriving each file's flange from its TCP pose and
TCP is what proves the geometry.
"""
import json
import math

from data_acquisition.calib_session import CalibError
from data_acquisition.grasp_targets import (
    check_clearance,
    check_drop,
    check_grasp_run,
    check_tcp,
    dataset_tcp,
    find_datasets,
    find_grasp,
    flange_from_tcp,
    grasp_flange,
    highest_flange_z,
    load_dataset,
    lowest_tcp_z,
    mat_from_rotvec,
    pendant_waypoint,
    pick_grasps,
    plan_grasp_lift,
    plan_legs,
    plan_pick_and_place,
    resolve_dataset,
    rotvec_from_mat,
    tcp_from_flange,
)
import pytest

TCP_POSE = [0.341948, -0.008616, 0.004993, -0.254551, -3.084542, -0.120348]
OLD = {'rank': 1, 'tests_passed': 3, 'slip_mm': 2.24, 'slip_deg': 5.51, 'tcp': TCP_POSE,
       'flange': [0.347906, -0.021431, 0.162611, -0.254551, -3.084542, -0.120348]}
NEW = dict(OLD, flange=[0.347906, -0.021431, 0.162611, -2.014037, 2.376353, 0.134401])
OLD_TCP = [0.0, 0.0, 0.15825, 0.0, 0.0, 0.0]
NEW_TCP = [0.0, 0.0, 0.15825, 0.0, 0.0, 1.570796]
MOVER_TCP = [0.0, 0.0, 0.165, 0.0, 0.0, 0.0]


def same_pose(a, b, pos=2e-6, rot=2e-6):
    """Positions within `pos` m, rotations equal as matrices (a rotation vector is not unique)."""
    assert a[:3] == pytest.approx(b[:3], abs=pos)
    ma, mb = mat_from_rotvec(a[3:]), mat_from_rotvec(b[3:])
    for row_a, row_b in zip(ma, mb):
        assert row_a == pytest.approx(row_b, abs=rot)


def straight_down(z, name_rank=1):
    """A grasp pointing straight down, flange at height z, dataset TCP without rotation."""
    flange = [0.2, 0.2, z, math.pi, 0.0, 0.0]
    return {'rank': name_rank, 'tcp': tcp_from_flange(flange, OLD_TCP), 'flange': flange}


def write_dataset(path, objects, **header):
    path.write_text(json.dumps({'created': 'x', 'frame': 'Base', 'tcp_offset': [0, 0, 0.15825],
                                **header, 'objects': objects}))
    return path


# --- geometry --------------------------------------------------------------------------------

@pytest.mark.parametrize('rotvec', [
    [0.0, 0.0, 0.0], [0.3, -0.2, 0.1], [math.pi, 0.0, 0.0], [0.0, 0.0, -math.pi / 2],
    TCP_POSE[3:], NEW['flange'][3:], [2.1511, 2.1414, 0.1812],
])
def test_rotvec_round_trip_including_half_turns(rotvec):
    same_pose([0, 0, 0] + rotvec_from_mat(mat_from_rotvec(rotvec)), [0, 0, 0] + list(rotvec),
              rot=1e-9)


def test_each_files_flange_follows_from_its_tcp_pose_and_tcp():
    same_pose(flange_from_tcp(TCP_POSE, OLD_TCP), OLD['flange'], rot=5e-6)
    same_pose(flange_from_tcp(TCP_POSE, NEW_TCP), NEW['flange'], rot=5e-6)


def test_the_90_degree_tcp_turns_the_flange_about_the_approach_axis_only():
    old, new = mat_from_rotvec(OLD['flange'][3:]), mat_from_rotvec(NEW['flange'][3:])
    # Approach axes (third columns) agree, the finger axes are a quarter turn apart.
    assert [r[2] for r in old] == pytest.approx([r[2] for r in new], abs=1e-5)
    assert sum(old[i][0] * new[i][0] for i in range(3)) == pytest.approx(0.0, abs=1e-5)


def test_tcp_from_flange_undoes_flange_from_tcp():
    flange = flange_from_tcp(TCP_POSE, NEW_TCP)
    same_pose(tcp_from_flange(flange, NEW_TCP), TCP_POSE, pos=1e-9, rot=1e-9)


def test_pendant_waypoint_is_mm_and_rotvec():
    wp = pendant_waypoint([0.1, -0.2, 0.3, 0.5, 0.6, 0.7])
    assert (wp['x_mm'], wp['y_mm'], wp['z_mm']) == pytest.approx((100.0, -200.0, 300.0))
    assert (wp['rx_rad'], wp['ry_rad'], wp['rz_rad']) == (0.5, 0.6, 0.7)


# --- which flange a grasp gets ---------------------------------------------------------------

def test_without_an_operator_tcp_the_files_flange_is_used_as_is():
    assert grasp_flange(NEW) == NEW['flange']


def test_operator_tcp_drives_the_tcp_pose_with_it():
    same_pose(grasp_flange(NEW, NEW_TCP), NEW['flange'], rot=5e-6)
    # A longer TCP lifts the flange by the difference along the (nearly vertical) tool axis and
    # keeps the finger direction; the grasp point still lands on the dataset's TCP pose.
    longer = grasp_flange(NEW, [0.0, 0.0, 0.165, 0.0, 0.0, 1.570796])
    assert longer[2] - NEW['flange'][2] == pytest.approx(0.00675, abs=5e-5)
    same_pose(tcp_from_flange(longer, [0.0, 0.0, 0.165, 0.0, 0.0, 1.570796]), TCP_POSE,
              pos=1e-9, rot=1e-9)
    # Without the 90 deg the fingers come out a quarter turn off - what the dataset warns about.
    unturned = mat_from_rotvec(grasp_flange(NEW, OLD_TCP)[3:])
    new = mat_from_rotvec(NEW['flange'][3:])
    assert sum(unturned[i][0] * new[i][0] for i in range(3)) == pytest.approx(0.0, abs=1e-5)


def test_tcp_checks():
    assert check_tcp(None) is None
    assert check_tcp(NEW_TCP) == NEW_TCP
    for bad in ([0, 0, 0.01, 0, 0, 0], [0, 0, 0.4, 0, 0, 0], [0.2, 0, 0.16, 0, 0, 0],
                [0, 0, 0.16], [0, 0, float('nan'), 0, 0, 0]):
        with pytest.raises(CalibError):
            check_tcp(bad)


def test_dataset_tcp_reads_tcp_p_else_tcp_offset():
    assert dataset_tcp({'tcp_p': 'p[0.000000, 0.000000, 0.158250, 0.000000, 0.000000, 1.570796]',
                        'tcp_offset': [0, 0, 0.15825]}) == NEW_TCP
    assert dataset_tcp({'tcp_offset': [0, 0, 0.15825]}) == OLD_TCP
    assert dataset_tcp({'tcp_p': 'kaputt', 'tcp_offset': [0, 0, 0.15825]}) == OLD_TCP
    assert dataset_tcp({}) is None


# --- legs ------------------------------------------------------------------------------------

def test_legs_rise_cross_on_the_plane_and_descend():
    plane = 0.40
    legs = plan_legs(0.17, NEW['flange'], plane, MOVER_TCP)
    assert [(leg['step'], leg['mode']) for leg in legs] == [
        ('hoch', 'LIN'), ('ueber', 'PTP'), ('runter', 'LIN')]
    assert legs[0]['relative_z'] == pytest.approx(0.23)
    above, down = legs[1]['pose'], legs[2]['pose']
    # Same X/Y and orientation, only the height differs: the descent is straight down.
    assert above[:2] == pytest.approx(down[:2]) and above[3:] == down[3:]
    assert above[2] - down[2] == pytest.approx(plane - NEW['flange'][2])
    # Sent as ur_mover's TCP pose, which ur_mover turns back into exactly this flange.
    same_pose(flange_from_tcp(down, MOVER_TCP), NEW['flange'], pos=1e-9, rot=1e-9)


def test_no_rise_when_already_above_the_plane_and_lift_only():
    legs = plan_legs(0.55, NEW['flange'], 0.40, MOVER_TCP)
    assert [leg['step'] for leg in legs] == ['ueber', 'runter']
    assert [leg['step'] for leg in plan_legs(0.17, None, 0.40, MOVER_TCP)] == ['hoch']
    assert plan_legs(0.40, None, 0.40, MOVER_TCP) == []


def test_a_grasp_on_or_above_the_plane_is_refused():
    with pytest.raises(CalibError):
        plan_legs(0.1, NEW['flange'], NEW['flange'][2], MOVER_TCP)


# --- files -----------------------------------------------------------------------------------

def test_load_find_and_plane(tmp_path):
    path = write_dataset(tmp_path / 'pendant_dataset.x 1.json', [
        {'index': 0, 'name': 'Charger_1', 'grasps': [NEW]},
        {'index': 1, 'name': 'Leer', 'grasps': []},
        {'index': 2, 'name': 'Tasse', 'grasps': [straight_down(0.25)]},
    ], tcp_p='p[0, 0, 0.15825, 0, 0, 1.570796]', note='Fingerachse x')
    data = load_dataset(path)
    assert [o['name'] for o in data['objects']] == ['Charger_1', 'Leer', 'Tasse']
    assert data['tcp'] == NEW_TCP and data['note'] == 'Fingerachse x'
    assert highest_flange_z(data) == pytest.approx(0.25)
    # The plane follows an operator TCP: 4.2 cm longer lifts a straight-down flange by as much.
    assert highest_flange_z(data, [0, 0, 0.20025, 0, 0, 0]) == pytest.approx(0.292)
    grasp = find_grasp(data, 0, 1)
    assert grasp['name'] == 'Charger_1' and grasp['flange'] == NEW['flange']
    with pytest.raises(CalibError):
        find_grasp(data, 1, 1)
    with pytest.raises(CalibError):
        find_grasp(data, 9, 1)


def test_bad_poses_are_refused(tmp_path):
    bad = dict(NEW, flange=[0.1, 0.2, 0.3])
    path = write_dataset(tmp_path / 'pendant_dataset.bad.json',
                         [{'index': 0, 'name': 'A', 'grasps': [bad]}])
    with pytest.raises(CalibError):
        load_dataset(path)


def test_files_are_found_below_root_and_nothing_outside_resolves(tmp_path):
    run = tmp_path / 'captures' / 'run1'
    run.mkdir(parents=True)
    write_dataset(run / 'pendant_dataset.a 1.json', [{'index': 0, 'name': 'A', 'grasps': [NEW]}])
    (run / 'other.json').write_text('{}')
    files = find_datasets(tmp_path)
    assert [f['name'] for f in files] == ['captures/run1/pendant_dataset.a 1.json']
    assert files[0]['objects'] == 1
    assert resolve_dataset(tmp_path, files[0]['name']) == run / 'pendant_dataset.a 1.json'
    for name in ('captures/run1/other.json', '../pendant_dataset.a 1.json', '', 'nope.json'):
        with pytest.raises(CalibError):
            resolve_dataset(tmp_path, name)


def test_graspsim_exports_get_a_prefix_and_earlier_results_are_left_out(tmp_path):
    setup = tmp_path / 'scene_0' / 'setups' / 'ur5'
    (setup / 'earlier' / '2026-12-08_06-40-27').mkdir(parents=True)
    write_dataset(setup / 'pendant_dataset.test.json', [{'index': 0, 'name': 'A', 'grasps': [NEW]}])
    write_dataset(setup / 'earlier' / '2026-12-08_06-40-27' / 'pendant_dataset.test.json',
                  [{'index': 0, 'name': 'A', 'grasps': [NEW]}])
    files = find_datasets(tmp_path, 'real_scenes')
    assert [f['name'] for f in files] == ['real_scenes/scene_0/setups/ur5/pendant_dataset.test.json']
    # The caller resolves the part below the prefix against the same root.
    rest = files[0]['name'].partition('/')[2]
    assert resolve_dataset(tmp_path, rest) == setup / 'pendant_dataset.test.json'
    # A task's grasp run stores the prefixed name; it still has to read as a grasp file.
    assert check_grasp_run({'file': files[0]['name'], 'clearance_m': 0.1, 'tcp': None})['file'] \
        == files[0]['name']


def test_clearance_range():
    assert check_clearance(0.1) == 0.1
    for bad in (0.0, 0.01, 0.5):
        with pytest.raises(CalibError):
            check_clearance(bad)


# --- pick and place --------------------------------------------------------------------------

def tagged(grasp, index, name):
    return {'object': index, 'name': name, **grasp}


def test_pick_grasps_takes_rank_1_in_file_order_and_skips_objects_without():
    second = dict(straight_down(0.2), rank=2)
    data = {'objects': [
        {'index': 0, 'name': 'Charger_1', 'grasps': [NEW, second]},
        {'index': 1, 'name': 'Nur_Rang_2', 'grasps': [second]},
        {'index': 2, 'name': 'Schraube', 'grasps': [second, straight_down(0.17)]},
    ]}
    assert [(g['name'], g['rank']) for g in pick_grasps(data)] == [
        ('Charger_1', 1), ('Schraube', 1)]
    with pytest.raises(CalibError):
        pick_grasps({'objects': [{'index': 0, 'name': 'A', 'grasps': [second]}]})


def test_pick_and_place_sequence_per_object():
    plane, drop = 0.40, (0.340, -0.221)
    grasps = [tagged(NEW, 0, 'Charger_1'), tagged(straight_down(0.17), 1, 'Tasse')]
    steps = plan_pick_and_place(0.17, grasps, plane, MOVER_TCP, drop)
    assert [(s['step'], s.get('name')) for s in steps] == [
        ('oeffnen', None),
        ('hoch', 'Charger_1'), ('ueber', 'Charger_1'), ('runter', 'Charger_1'),
        ('greifen', 'Charger_1'), ('anheben', 'Charger_1'), ('ablage', 'Charger_1'),
        ('loslassen', 'Charger_1'),
        # The second object starts on the plane: no rise of its own.
        ('ueber', 'Tasse'), ('runter', 'Tasse'), ('greifen', 'Tasse'), ('anheben', 'Tasse'),
        ('ablage', 'Tasse'), ('loslassen', 'Tasse'),
    ]
    assert [s['gripper'] for s in steps if 'gripper' in s] == ['place'] + ['pick', 'place'] * 2
    first = steps[1:8]
    above, down, lifted, dropped = (first[i]['pose'] for i in (1, 2, 4, 5))
    # Lifted straight back up to where it came down from, same orientation.
    assert lifted == above and lifted[3:] == down[3:]
    assert [s['mode'] for s in first if 'mode' in s] == ['LIN', 'PTP', 'LIN', 'LIN', 'JOINT']
    # Across on the plane, orientation kept, until the grasp point sits above the drop point.
    assert dropped[2] == pytest.approx(lifted[2]) and dropped[3:] == lifted[3:]
    assert dropped[0] - lifted[0] == pytest.approx(drop[0] - NEW['tcp'][0])
    assert dropped[1] - lifted[1] == pytest.approx(drop[1] - NEW['tcp'][1])
    dropped_flange = flange_from_tcp(dropped, MOVER_TCP)
    assert dropped_flange[2] == pytest.approx(plane)
    # The file's flange and TCP pose agree to its 6 decimals, hence a micrometre of slack.
    assert tcp_from_flange(dropped_flange, NEW_TCP)[:2] == pytest.approx(list(drop), abs=1e-5)
    # Every object goes to the same point.
    second = next(s['pose'] for s in steps[8:] if s['step'] == 'ablage')
    assert second[:2] == pytest.approx(list(drop))


def test_no_sideways_move_when_the_grasp_already_sits_at_the_drop_point():
    grasp = tagged(straight_down(0.17), 0, 'A')
    steps = plan_pick_and_place(0.40, [grasp], 0.40, MOVER_TCP, grasp['tcp'][:2])
    assert [s['step'] for s in steps] == [
        'oeffnen', 'ueber', 'runter', 'greifen', 'anheben', 'loslassen']


def test_pick_and_place_with_an_operator_tcp_drops_the_grasp_point_at_drop_y():
    longer = [0.0, 0.0, 0.165, 0.0, 0.0, 1.570796]
    steps = plan_pick_and_place(0.17, [tagged(NEW, 0, 'Charger_1')], 0.40, MOVER_TCP,
                                (0.34, -0.221), longer)
    down = next(s['pose'] for s in steps if s['step'] == 'runter')
    same_pose(tcp_from_flange(flange_from_tcp(down, MOVER_TCP), longer), TCP_POSE, rot=1e-6)
    dropped = next(s['pose'] for s in steps if s['step'] == 'ablage')
    assert tcp_from_flange(flange_from_tcp(dropped, MOVER_TCP), longer)[:2] == pytest.approx(
        [0.34, -0.221])


def test_lowest_tcp_z_is_the_robot_tcp_at_the_lowest_grasp():
    low, grasp = lowest_tcp_z([tagged(NEW, 0, 'Charger_1'), tagged(straight_down(0.30), 1, 'B')],
                              MOVER_TCP)
    assert grasp['name'] == 'Charger_1'
    assert low == pytest.approx(tcp_from_flange(NEW['flange'], MOVER_TCP)[2])
    # The 165 mm TCP reaches deeper than the file's 158.25 mm one.
    assert low < TCP_POSE[2]


def test_drop_point_must_be_within_reach():
    assert check_drop(0.34, -0.221) == (0.34, -0.221)
    for bad in ((0.0, 0.1), (0.7, 0.5), (float('nan'), 0.3), (0.3, float('inf'))):
        with pytest.raises(CalibError):
            check_drop(*bad)


# --- recording run: one object per recording, grasp and lift -----------------------------------

def test_grasp_lift_starts_on_the_plane_and_ends_on_it():
    plane = 0.40
    steps = plan_grasp_lift(tagged(NEW, 0, 'Charger_1'), plane, MOVER_TCP)
    assert [(s['step'], s.get('mode'), s.get('gripper')) for s in steps] == [
        ('ueber', 'PTP', None), ('runter', 'LIN', None), ('greifen', None, 'pick'),
        ('anheben', 'LIN', None)]
    assert all(s['name'] == 'Charger_1' and s['rank'] == 1 for s in steps)
    above, down, lifted = steps[0]['pose'], steps[1]['pose'], steps[3]['pose']
    # Straight down and straight back up to the same point, orientation of the grasp throughout.
    assert lifted == above
    assert flange_from_tcp(above, MOVER_TCP)[2] == pytest.approx(plane)
    same_pose(flange_from_tcp(down, MOVER_TCP), NEW['flange'])


def test_grasp_lift_is_what_pick_and_place_does_between_its_rise_and_the_drop():
    grasps = [tagged(NEW, 0, 'Charger_1'), tagged(straight_down(0.17), 1, 'Tasse')]
    pick = plan_pick_and_place(0.17, grasps, 0.40, MOVER_TCP, (0.34, -0.221))
    for grasp in grasps:
        lift = plan_grasp_lift(grasp, 0.40, MOVER_TCP)
        start = pick.index(lift[0])
        assert pick[start:start + len(lift)] == lift


def test_grasp_lift_refuses_a_grasp_above_the_plane():
    with pytest.raises(CalibError):
        plan_grasp_lift(tagged(straight_down(0.45), 0, 'A'), 0.40, MOVER_TCP)


def test_grasp_run_config_is_checked_and_normalised():
    assert check_grasp_run({'file': 'captures/x/pendant_dataset.a.json'}) == {
        'file': 'captures/x/pendant_dataset.a.json', 'clearance_m': 0.10, 'tcp': None}
    tcp = [0, 0, 0.165, 0, 0, 1.5708]
    config = {'file': 'pendant_dataset.json', 'clearance_m': '0.05', 'tcp': tcp}
    assert check_grasp_run(config) == {
        'file': 'pendant_dataset.json', 'clearance_m': 0.05, 'tcp': [float(v) for v in tcp]}
    for bad in (None, [], {'file': ''}, {'file': 'trajectory.json'},
                {'file': 'pendant_dataset.json', 'clearance_m': 0.5},
                {'file': 'pendant_dataset.json', 'tcp': [0, 0, 0.01, 0, 0, 0]}):
        with pytest.raises(CalibError):
            check_grasp_run(bad)
