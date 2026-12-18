"""Tests for the calibration tab's object catalog and the metadata.json it writes per run.

The format has to stay label.py's (schema_version 2): whatever read those files reads these.
"""
from datetime import datetime, timezone

from data_acquisition.calib_objects import (
    build_metadata,
    catalog_image,
    duplicate_labels,
    scan_catalog,
    selection_source,
    thumbnail_jpeg,
)
from data_acquisition.calib_session import CalibError
import pytest


@pytest.fixture
def catalog(tmp_path):
    for name in ('Tasse_1/Tasse_1.jpg', 'Becher_1/Becher_1.jpg', 'Hülse_1/Hülse_1.png',
                 'schere/Schere.JPG', 'notes/readme.txt', '.hidden/Geheim.jpg'):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b'x')
    return tmp_path


def test_scan_catalog_one_object_per_image_sorted_by_label(catalog):
    objects = scan_catalog(catalog)
    assert [o['label'] for o in objects] == ['Becher_1', 'Hülse_1', 'Schere', 'Tasse_1']
    assert objects[0] == {'key': 'Becher_1/Becher_1.jpg', 'label': 'Becher_1'}


def test_scan_catalog_missing_directory_is_empty(tmp_path):
    assert scan_catalog(tmp_path / 'fehlt') == []


def test_duplicate_labels():
    objects = [{'key': 'a/X.jpg', 'label': 'X'}, {'key': 'b/X.png', 'label': 'X'},
               {'key': 'c/Y.jpg', 'label': 'Y'}]
    assert duplicate_labels(objects) == ['X']


def test_catalog_image_stays_inside_the_catalog(catalog):
    assert catalog_image(catalog, 'Tasse_1/Tasse_1.jpg') == catalog / 'Tasse_1' / 'Tasse_1.jpg'
    for bad in ('', '../etc/passwd', '/etc/passwd', 'Tasse_1/../Tasse_1/Tasse_1.jpg',
                '.hidden/Geheim.jpg', 'notes/readme.txt', 'Tasse_1/fehlt.jpg', 'a\\b.jpg'):
        with pytest.raises(CalibError):
            catalog_image(catalog, bad)


def test_thumbnail_fits_the_box(tmp_path):
    cv2 = pytest.importorskip('cv2')
    np = pytest.importorskip('numpy')
    path = tmp_path / 'Groß.jpg'
    ok, buf = cv2.imencode('.jpg', np.full((1200, 900, 3), 128, np.uint8))
    assert ok
    path.write_bytes(buf.tobytes())
    thumb = cv2.imdecode(np.frombuffer(thumbnail_jpeg(path, 200), np.uint8), cv2.IMREAD_COLOR)
    assert max(thumb.shape[:2]) == 200
    assert thumb.shape[:2] == (200, 150)


def test_thumbnail_of_a_broken_file(tmp_path):
    pytest.importorskip('cv2')
    path = tmp_path / 'kaputt.jpg'
    path.write_bytes(b'kein bild')
    with pytest.raises(CalibError):
        thumbnail_jpeg(path)


def test_selection_source():
    assert selection_source(['a', 'b'], ['a', 'b']) == ('random', True)
    assert selection_source(['a', 'c'], ['a', 'b']) == ('random-edited', False)
    assert selection_source(['c'], ['a', 'b']) == ('manual', False)
    assert selection_source(['c'], []) == ('manual', False)
    assert selection_source([], []) == ('manual', False)


def test_build_metadata_in_label_py_format(catalog):
    objects = scan_catalog(catalog)
    now = datetime(2026, 12, 4, 13, 0, tzinfo=timezone.utc)
    meta = build_metadata(
        '20261204_140000_traj', objects,
        selected=['Tasse_1/Tasse_1.jpg', 'Becher_1/Becher_1.jpg'],
        suggested=['Tasse_1/Tasse_1.jpg', 'Hülse_1/Hülse_1.png'],
        suggest_range=[10, 5], notes='  Szene A  ', labeled_by='op',
        catalog_root='/labels', now=now)
    assert meta == {
        'schema_version': 2,
        'run': '20261204_140000_traj',
        'labeled_at': '2026-12-04T13:00:00+00:00',
        'labeled_by': 'op',
        'catalog_root': '/labels',
        'notes': 'Szene A',
        'object_count': 2,
        'labels': ['Becher_1', 'Tasse_1'],
        'objects': [{'label': 'Becher_1', 'image': 'Becher_1/Becher_1.jpg'},
                    {'label': 'Tasse_1', 'image': 'Tasse_1/Tasse_1.jpg'}],
        'selection_source': 'random-edited',
        'suggestion': {
            'enabled': True,
            'mode': 'fixed',
            'range': [5, 10],
            'count': 2,
            'labels': ['Hülse_1', 'Tasse_1'],
            'accepted': False,
        },
    }


def test_build_metadata_empty_and_without_suggestion(catalog):
    meta = build_metadata('run', scan_catalog(catalog), selected=[])
    assert meta['object_count'] == 0
    assert meta['objects'] == [] and meta['labels'] == []
    assert meta['selection_source'] == 'manual'
    assert meta['suggestion']['enabled'] is False
    assert meta['suggestion']['range'] is None


def test_build_metadata_rejects_unknown_objects(catalog):
    with pytest.raises(CalibError, match='Gibtsnicht'):
        build_metadata('run', scan_catalog(catalog), selected=['Gibtsnicht/Gibtsnicht.jpg'])
    with pytest.raises(CalibError, match='Zufallsvorschlag'):
        build_metadata('run', scan_catalog(catalog), selected=[], suggested=['weg.jpg'])
