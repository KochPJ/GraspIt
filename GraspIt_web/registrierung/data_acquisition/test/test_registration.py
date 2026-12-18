"""Tests for handing a calibration capture to the RegistrationPipeline (registration.py).

The pipeline's DataLoader zips three sorted file lists, so what matters most is that a capture is
only let through when those lists pair up pose by pose, that a capture keeps its scene number,
that the scene folder ends up holding exactly the capture's files, and that the results are read
back in the right units.
"""
import json
import os

from data_acquisition.registration import (
    assign_index,
    assign_real_scene,
    capture_dir,
    capture_of_real_scene,
    check_capture,
    copy_into_capture,
    export_scene,
    INFO_NAME,
    read_drift,
    read_poses,
    real_scene_doc,
    real_scene_index,
    REAL_POSES_FILE,
    REAL_SCENE_FILE,
    REAL_TABLE,
    tail,
    write_real_scene,
)
import pytest
import yaml


def make_capture(root, name='20261204_120000_traj', indices=range(30), labels=('Tasse_2',),
                 depth_scale=0.0001):
    run = root / 'captures' / name
    run.mkdir(parents=True)
    for i in indices:
        (run / f'cam_1__replay_{i:03d}.png').write_bytes(b'rgb%d' % i)
        (run / f'depth_1__replay_{i:03d}.png').write_bytes(b'depth%d' % i)
        (run / f'{i:04d}.json').write_text(json.dumps(
            {'index': i, 'image': {'depth_scale_m': depth_scale}}))
    if labels is not None:
        (run / 'metadata.json').write_text(json.dumps({'labels': list(labels)}))
    (run / 'trajectory.json').write_text('{}')
    return run


def make_assets(root, labels=('Tasse_2',), meshes=True):
    templates = root / 'templates' / 'objects'
    mesh_root = root / 'drive' / 'realassets_scaled'
    for label in labels:
        (templates / label / 'templates').mkdir(parents=True)
        (templates / label / 'templates' / 'rgb_0.png').write_bytes(b'x')
        if meshes:
            (mesh_root / label).mkdir(parents=True)
            (mesh_root / label / 'scaled_mesh.obj').write_text('o mesh\n')
    mesh_root.mkdir(parents=True, exist_ok=True)
    return templates, mesh_root


def test_complete_capture_passes(tmp_path):
    run = make_capture(tmp_path)
    templates, meshes = make_assets(tmp_path)
    check = check_capture(run, templates, meshes, drive_mounted=True)
    assert check['problems'] == []
    assert check['warnings'] == []
    assert check['views'] == 30
    assert check['labels'] == ['Tasse_2']


def test_missing_depth_image_blocks(tmp_path):
    run = make_capture(tmp_path)
    (run / 'depth_1__replay_007.png').unlink()
    templates, meshes = make_assets(tmp_path)
    problems = check_capture(run, templates, meshes, True)['problems']
    assert any('passen nicht zusammen' in p for p in problems)


def test_order_that_pairs_wrongly_blocks(tmp_path):
    # Images are padded to 3 digits, pose JSONs to 4: from pose 1000 on, the image names sort
    # differently from the JSON names, and DataLoader's zip would pair the wrong files.
    run = make_capture(tmp_path, indices=list(range(998, 1002)))
    templates, meshes = make_assets(tmp_path)
    problems = check_capture(run, templates, meshes, True)['problems']
    assert any('Posenreihenfolge' in p for p in problems)


def test_without_metadata_blocks(tmp_path):
    run = make_capture(tmp_path, labels=None)
    templates, meshes = make_assets(tmp_path)
    problems = check_capture(run, templates, meshes, True)['problems']
    assert any('metadata.json' in p for p in problems)


def test_missing_templates_and_meshes_are_named(tmp_path):
    run = make_capture(tmp_path, labels=('Tasse_2', 'Neu_1'))
    templates, meshes = make_assets(tmp_path, labels=('Tasse_2',))
    problems = check_capture(run, templates, meshes, True)['problems']
    assert any('Templates' in p and 'Neu_1' in p and 'Tasse_2' not in p for p in problems)
    assert any('scaled_mesh.obj' in p and 'Neu_1' in p for p in problems)


def test_unmounted_drive_blocks_instead_of_listing_every_mesh(tmp_path):
    run = make_capture(tmp_path)
    templates, meshes = make_assets(tmp_path, meshes=False)
    problems = check_capture(run, templates, meshes, drive_mounted=False)['problems']
    assert len(problems) == 1
    assert 'nicht eingehängt' in problems[0]


def test_few_views_and_other_depth_unit_only_warn(tmp_path):
    run = make_capture(tmp_path, indices=range(12), depth_scale=0.001)
    templates, meshes = make_assets(tmp_path)
    check = check_capture(run, templates, meshes, True)
    assert check['problems'] == []
    assert len(check['warnings']) == 2


def test_capture_dir_refuses_paths(tmp_path):
    captures = tmp_path / 'captures'
    make_capture(tmp_path, name='run_a')
    assert capture_dir(captures, 'run_a') == captures / 'run_a'
    for bad in ('../run_a', 'run_a/..', '.hidden', '', 'missing'):
        with pytest.raises(ValueError):
            capture_dir(captures, bad)


def test_assign_index_skips_taken_numbers_and_sticks(tmp_path):
    run = make_capture(tmp_path)
    scenes, runs = tmp_path / 'scenes', tmp_path / 'Runs'
    (scenes / 'scene_1000').mkdir(parents=True)
    (runs / 'scene_1001').mkdir(parents=True)
    assert assign_index(run, scenes, runs, 1000) == 1002
    (run / INFO_NAME).write_text(json.dumps({'scene_index': 1000}))
    assert assign_index(run, scenes, runs, 1000) == 1000


def test_export_copies_syncs_and_keeps_synth(tmp_path):
    run = make_capture(tmp_path, indices=range(3))
    (run / INFO_NAME).write_text('{}')
    scene = tmp_path / 'scenes' / 'scene_1000'
    assert export_scene(run, scene, tmp_path) == 3 * 3 + 2
    names = sorted(p.name for p in scene.iterdir())
    assert INFO_NAME not in names
    assert 'metadata.json' in names and 'trajectory.json' in names

    # Unchanged: nothing copied. A pose gone from the capture is gone from the scene too.
    (scene / 'synth').mkdir()
    for p in run.glob('*_002.png'):
        p.unlink()
    (run / '0002.json').unlink()
    assert export_scene(run, scene, tmp_path) == 0
    assert not (scene / 'cam_1__replay_002.png').exists()
    assert not (scene / '0002.json').exists()
    assert (scene / 'synth').is_dir()
    assert (scene / 'cam_1__replay_001.png').read_bytes() == b'rgb1'


def test_read_poses_converts_metres_to_mm(tmp_path):
    out = tmp_path / 'Runs' / 'scene_1000' / 'outputs'
    out.mkdir(parents=True)
    assert read_poses(tmp_path / 'Runs', 1000) is None
    (out / 'poses.json').write_text(json.dumps({'objects': {
        'Tasse_2': {'T_BO_final': [0] * 16, 'fitness': 0.94, 'RMSE_mm': 0.003},
        'Becher_1': {'fitness': None},
    }, 'cam_K': [0] * 9}))
    rows = read_poses(tmp_path / 'Runs', 1000)
    assert [r['name'] for r in rows] == ['Becher_1', 'Tasse_2']
    assert rows[1]['fitness'] == pytest.approx(0.94)
    assert rows[1]['rmse_mm'] == pytest.approx(3.0)
    assert rows[0]['rmse_mm'] is None


def test_read_drift(tmp_path):
    synth = tmp_path / 'synth'
    synth.mkdir()
    assert read_drift(tmp_path) is None
    # Settled 3-4 mm away and a quarter turn about z further on, given with the opposite
    # quaternion sign: 5 mm, 90 degrees. T_drift is ignored (scrambled by the simulation).
    (synth / 'scene.yaml').write_text(
        'T_center: {translation: [0, 0, 0], quat_xyzw: [0, 0, 0, 1]}\n'
        'Tasse_2:\n'
        '  T_drift: {translation: [9, 9, 9], quat_xyzw: [1, 0, 0, 0]}\n'
        '  T_pre: {translation: [0.1, 0.2, 0.3], quat_xyzw: [0, 0, 0, 1]}\n'
        '  T_sim: {translation: [0.103, 0.204, 0.3], quat_xyzw: [0, 0, -0.7071068, -0.7071068]}\n')
    drift = read_drift(tmp_path)
    assert list(drift) == ['Tasse_2']
    assert drift['Tasse_2']['translation_mm'] == pytest.approx(5.0)
    assert drift['Tasse_2']['rotation_deg'] == pytest.approx(90.0, abs=1e-4)

    (synth / 'scene.yaml').write_text('!!python/object:foo.Bar {}\n')
    assert read_drift(tmp_path) is None


def test_tail_keeps_last_lines_and_final_progress_state(tmp_path):
    log = tmp_path / 'x.log'
    assert tail(log, 3) == []
    log.write_text('a\nb\n\nc\rC\nd\n')
    assert tail(log, 3) == ['b', 'C', 'd']
    os.remove(log)


# --- the registered scene for the sampler and graspsim ----------------------------------------

# synth/scene.yaml as the simulation writes it (scene_1000 of 2026-12-04, shortened).
SYNTH = """EIBA_1_4:
  T_drift:
    quat_xyzw:
    - -0.49
    - -0.49
    - -0.47
    - -0.53
    translation:
    - -0.0018
    - -0.018
    - -0.0015
  T_pre:
    quat_xyzw:
    - -0.7051522442261062
    - 0.7083146612103417
    - -0.01520134269283449
    - 0.02862817419431303
    translation:
    - 0.04714835648603677
    - 0.04844837117529832
    - 0.8746321502436369
  T_sim:
    quat_xyzw:
    - -0.7067328000256777
    - 0.7068735265900973
    - -0.021269377034559295
    - 0.020153917100803612
    translation:
    - 0.04803474247455597
    - 0.04844813421368599
    - 0.8717665672302246
T_center:
  quat_xyzw:
  - 0.0
  - 0.0
  - 0.0
  - 1.0
  translation:
  - -0.34474261823247737
  - -0.21355731484409302
  - 0.8366426086425781
Tasse_1:
  T_pre:
    quat_xyzw: [-0.0042, -0.0044, 0.7251, 0.6885]
    translation: [-0.0471, -0.0484, 0.8684]
  T_sim:
    quat_xyzw: [-0.0033116863291381264, -0.001830509226851571, 0.7067612647235437, 0.707442009394413]
    translation: [-0.04646540805697441, -0.05052389204502106, 0.863283097743988]
"""


def make_meshes(root, labels=('EIBA_1_4', 'Tasse_1')):
    assets = root / 'share' / 'realassets_scaled'
    for label in labels:
        (assets / label).mkdir(parents=True)
        (assets / label / 'scaled_mesh.usd').write_bytes(b'usd')
    return assets


def test_real_scene_takes_t_sim_as_it_stands(tmp_path):
    assets = make_meshes(tmp_path)
    doc, names, warnings = real_scene_doc(
        yaml.safe_load(SYNTH), ['Tasse_1', 'EIBA_1_4'], '/share/real_scenes/scene_0/grasps.hdf5', assets)
    assert names == ['Tasse_1', 'EIBA_1_4']  # the picked order
    assert warnings == []
    assert doc['grasp_path'] == '/share/real_scenes/scene_0/grasps.hdf5'
    tasse = doc['object0']
    assert tasse['name'] == 'Tasse_1'
    assert tasse['file_path'] == str(assets / 'Tasse_1' / 'scaled_mesh.usd')
    # position = T_sim.translation, orientation = T_sim.quat_xyzw unchanged (w, x, y, z already)
    assert tasse['position'] == [-0.04646540805697441, -0.05052389204502106, 0.863283097743988]
    assert tasse['orientation'] == [-0.0033116863291381264, -0.001830509226851571,
                                    0.7067612647235437, 0.707442009394413]
    assert tasse['scale'] == [0.001, 0.001, 0.001]
    assert doc['object1']['name'] == 'EIBA_1_4'
    assert doc['table']['file_path'] == '/share/assets/table/table.usd'
    assert doc['table']['scale'] == [0.01, 0.01, 0.01]


def test_real_scene_leaves_out_picked_objects_without_pose(tmp_path):
    assets = make_meshes(tmp_path)
    doc, names, warnings = real_scene_doc(
        yaml.safe_load(SYNTH), ['Tasse_1', 'Becher_9'], 'g', assets)
    assert names == ['Tasse_1']
    assert 'object1' not in doc
    assert any('Becher_9' in w for w in warnings)


def test_real_scene_without_labels_takes_every_registered_object_sorted(tmp_path):
    _, names, _ = real_scene_doc(yaml.safe_load(SYNTH), None, 'g', make_meshes(tmp_path))
    assert names == ['EIBA_1_4', 'Tasse_1']


def test_real_scene_warns_about_a_missing_mesh_and_a_turned_centre(tmp_path):
    poses = yaml.safe_load(SYNTH)
    poses['T_center']['quat_xyzw'] = [0.0, 0.0, 0.7071, 0.7071]
    _, _, warnings = real_scene_doc(poses, ['Tasse_1'], 'g', make_meshes(tmp_path, ('EIBA_1_4',)))
    assert any('Tasse_1' in w and 'fehlt' in w for w in warnings)
    assert any('T_center' in w for w in warnings)


def test_real_scene_takes_the_table_the_simulation_drew(tmp_path):
    meshes, tables = make_meshes(tmp_path), tmp_path / 'tables'
    (tables / 'Make').mkdir(parents=True)
    (tables / 'Make' / 'Make.usd').write_bytes(b'')

    def scene(**centre):
        poses = yaml.safe_load(SYNTH)
        poses['T_center'].update(centre)
        doc, _, warnings = real_scene_doc(poses, ['Tasse_1'], 'g', meshes, tables)
        return doc['table'], warnings

    low = [-0.37, -0.25, 0.249]
    table, warnings = scene(table='Make', translation=low)
    assert table == {**REAL_TABLE, 'file_path': str(tables / 'Make' / 'Make.usd')}
    assert warnings == []
    # A run that does not name its table: the one it always had, if the height is that one's
    assert scene() == (REAL_TABLE, [])
    for centre in ({'translation': low}, {'table': 'Danny'}, {'table': '../Make'}):
        table, warnings = scene(**centre)
        assert table == REAL_TABLE
        assert len(warnings) == 1


def test_real_scene_refuses_when_nothing_was_registered(tmp_path):
    with pytest.raises(ValueError):
        real_scene_doc({'T_center': {}}, None, 'g', tmp_path)
    with pytest.raises(ValueError):
        real_scene_doc(yaml.safe_load(SYNTH), ['Becher_9'], 'g', tmp_path)


def test_write_real_scene_writes_the_scene_sampler_form(tmp_path):
    assets = make_meshes(tmp_path)
    synth = tmp_path / 'synth.yaml'
    synth.write_text(SYNTH)
    target = tmp_path / 'share' / 'real_scenes' / 'scene_0'
    owned = []
    result = write_real_scene(synth, ['EIBA_1_4', 'Tasse_1'], target, assets, owned.append)

    assert result['dir'] == str(target)
    assert result['objects'] == ['EIBA_1_4', 'Tasse_1']
    # registration_poses.yaml is the simulation's file, byte for byte (the pendant export reads it).
    assert (target / REAL_POSES_FILE).read_text() == SYNTH
    text = (target / REAL_SCENE_FILE).read_text()
    lines = text.splitlines()
    # Keys sorted, the number lists inline and each on one line, as the export's reader needs.
    assert lines[0] == f'grasp_path: {target / "grasps.hdf5"}'
    assert lines[1] == 'object0:'
    assert all(not line.startswith('    ') for line in lines)
    assert '  scale: [0.001, 0.001, 0.001]' in lines
    scene = yaml.safe_load(text)
    assert list(scene) == ['grasp_path', 'object0', 'object1', 'table']
    assert scene['object1']['position'][2] == 0.863283097743988
    # The parent folder (made here), the scene folder and both files go to the host user.
    assert set(owned) == {target.parent, target, target / REAL_SCENE_FILE, target / REAL_POSES_FILE}


def test_assign_real_scene_reuses_its_folder_until_grasps_are_in_it(tmp_path):
    real = tmp_path / 'real_scenes'
    (real / 'scene_0').mkdir(parents=True)
    (real / 'scene_1').mkdir()
    assert assign_real_scene({}, real) == 2  # the lowest free one
    assert assign_real_scene({'real_scene_index': 1}, real) == 1
    assert assign_real_scene({'real_scene_index': 7}, real) == 7  # gone: made again
    (real / 'scene_1' / 'grasps_hand_e.hdf5').write_bytes(b'')
    assert assign_real_scene({'real_scene_index': 1}, real) == 2


def test_real_scene_index_reads_only_scene_folders():
    assert real_scene_index('scene_4') == 4
    assert real_scene_index('scene_12') == 12
    assert real_scene_index('scene_0004x') is None
    assert real_scene_index('setups') is None


def test_capture_of_real_scene_finds_the_capture_registered_last(tmp_path):
    captures = tmp_path / 'captures'
    for name, info in (
        ('20261209_144612_a', {'real_scene_index': 2, 'finished': '2026-12-09T14:52:50+00:00'}),
        ('20261209_150523_b', {'real_scene_index': 4, 'finished': '2026-12-09T15:11:31+00:00'}),
        ('20261209_165728_c', {'real_scene_index': 4, 'finished': '2026-12-09T17:02:08+00:00'}),
        ('20261209_170000_d', {'real_scene_index': True}),
    ):
        (captures / name).mkdir(parents=True)
        (captures / name / INFO_NAME).write_text(json.dumps(info))
    (captures / '20261209_180000_unregistered').mkdir()
    assert capture_of_real_scene(captures, 2).name == '20261209_144612_a'
    assert capture_of_real_scene(captures, 4).name == '20261209_165728_c'
    assert capture_of_real_scene(captures, 1) is None  # True is not scene_1
    assert capture_of_real_scene(captures, 9) is None
    assert capture_of_real_scene(tmp_path / 'missing', 2) is None


def test_copy_into_capture_replaces_an_earlier_copy(tmp_path):
    export = tmp_path / 'real_scenes' / 'scene_4' / 'setups' / 'ur5' / 'pendant_dataset.t.json'
    export.parent.mkdir(parents=True)
    run = tmp_path / 'captures' / '20261209_165728_c'
    run.mkdir(parents=True)
    (run / export.name).write_text('old')
    export.write_text('{"objects": []}\n')
    target = copy_into_capture(export, run, tmp_path)
    assert target == run / export.name
    assert target.read_text() == '{"objects": []}\n'
    assert sorted(p.name for p in run.iterdir()) == [export.name]  # no temporary file left
