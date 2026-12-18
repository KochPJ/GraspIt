#!/usr/bin/env python3
"""The object catalog behind the calibration tab's "Objekte wählen" window.

Replaces the standalone label.py (cali_demo/label.py), which watched captures/ and asked for the
objects of each new run folder afterwards. Here the operator picks the objects before
"Start + Fotos", and the replay writes them as metadata.json into the run folder it creates, next
to trajectory.json - in label.py's format (schema_version 2), so whatever read those still does.

Catalog: one object per image anywhere below the catalog directory (DATA_ACQUIS_CALIB_LABELS,
on the host CALIB_LABELS_DIR, by default registrierung/labels): the file name without its extension is the label, the path
relative to the catalog the object's key, e.g. "Tasse_1/Tasse_1.jpg".

No rclpy and no FastAPI in here, so it runs under plain pytest (test/test_calib_objects.py).
"""
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from data_acquisition.calib_session import CalibError

IMAGE_EXTS = {'.jpg', '.jpeg', '.png', '.bmp', '.gif', '.webp', '.tif', '.tiff'}
METADATA_NAME = 'metadata.json'
METADATA_SCHEMA = 2
THUMB_PX = 200


def scan_catalog(root: Path) -> List[Dict]:
    """[{'key', 'label'}], sorted by label (case ignored); empty if `root` does not exist."""
    if not root.is_dir():
        return []
    objects = []
    for path in sorted(root.rglob('*')):
        rel = path.relative_to(root)
        if any(part.startswith('.') for part in rel.parts):
            continue
        if path.suffix.lower() in IMAGE_EXTS and path.is_file():
            objects.append({'key': rel.as_posix(), 'label': path.stem})
    objects.sort(key=lambda o: (o['label'].lower(), o['key']))
    return objects


def duplicate_labels(objects: Iterable[Dict]) -> List[str]:
    """Labels that more than one image carries - they cannot be told apart in metadata.json."""
    counts = Counter(o['label'] for o in objects)
    return sorted(label for label, n in counts.items() if n > 1)


def catalog_image(root: Path, key: str) -> Path:
    """The image file of `key` - only inside `root`, only an image."""
    rel = PurePosixPath(str(key or ''))
    if (not rel.parts or rel.is_absolute() or '\\' in str(key)
            or any(part in ('', '.', '..') or part.startswith('.') for part in rel.parts)):
        raise CalibError(f'Ungültiges Objekt: {key!r}')
    path = root.joinpath(*rel.parts)
    if path.suffix.lower() not in IMAGE_EXTS or not path.is_file():
        raise CalibError(f'Kein Objektbild {key} im Katalog.')
    return path


def thumbnail_jpeg(path: Path, size: int = THUMB_PX) -> bytes:
    """A JPEG of `path` that fits in size x size - the catalog's photos are 12 MP each."""
    import cv2
    import numpy as np

    data = np.fromfile(str(path), dtype=np.uint8)
    # JPEGs decode straight at 1/4 or 1/8 of their size, which is most of the speed-up.
    image = None
    for flag in (cv2.IMREAD_REDUCED_COLOR_8, cv2.IMREAD_REDUCED_COLOR_4, cv2.IMREAD_COLOR):
        image = cv2.imdecode(data, flag)
        if image is not None and min(image.shape[:2]) >= size:
            break
    if image is None:
        raise CalibError(f'{path.name} lässt sich nicht lesen.')
    height, width = image.shape[:2]
    scale = min(1.0, size / max(height, width))
    if scale < 1.0:
        image = cv2.resize(image, (max(1, round(width * scale)), max(1, round(height * scale))),
                           interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise CalibError(f'{path.name}: Vorschaubild nicht erzeugt.')
    return buf.tobytes()


def resolve_objects(catalog: List[Dict], keys: Sequence[str], what: str) -> List[Dict]:
    """The catalog entries of `keys`, sorted like label.py did; unknown keys are an error."""
    by_key = {o['key']: o for o in catalog}
    unknown = sorted({k for k in keys if k not in by_key})
    if unknown:
        raise CalibError(f'{what}: nicht im Objektkatalog: {", ".join(unknown)}')
    chosen = [by_key[k] for k in set(keys)]
    chosen.sort(key=lambda o: (o['label'].lower(), o['key']))
    return chosen


def selection_source(selected: Iterable[str], suggested: Iterable[str]) -> Tuple[str, bool]:
    """('random' | 'random-edited' | 'manual', accepted) - label.py's classification."""
    selected, suggested = set(selected), set(suggested)
    accepted = bool(suggested) and selected == suggested
    if accepted:
        return 'random', True
    if selected & suggested:
        return 'random-edited', False
    return 'manual', False


def build_metadata(run: str, catalog: List[Dict], selected: Sequence[str],
                   suggested: Sequence[str] = (),
                   suggest_range: Optional[Sequence[int]] = None,
                   notes: str = '', labeled_by: str = '', catalog_root: str = '',
                   now: Optional[datetime] = None) -> Dict:
    """metadata.json of one run folder, as label.py wrote it."""
    objects = resolve_objects(catalog, selected, 'Gewählte Objekte')
    proposal = resolve_objects(catalog, suggested, 'Zufallsvorschlag')
    source, accepted = selection_source(selected, suggested)
    if suggest_range is not None:
        try:
            low, high = sorted(int(v) for v in suggest_range)
        except (TypeError, ValueError):
            raise CalibError('Der Bereich des Zufallsvorschlags ist ungültig.')
        suggest_range = [low, high]
    now = now or datetime.now(timezone.utc)
    return {
        'schema_version': METADATA_SCHEMA,
        'run': run,
        'labeled_at': now.isoformat(timespec='seconds'),
        'labeled_by': labeled_by,
        'catalog_root': catalog_root,
        'notes': str(notes or '').strip(),
        'object_count': len(objects),
        'labels': [o['label'] for o in objects],
        'objects': [{'label': o['label'], 'image': o['key']} for o in objects],
        'selection_source': source,
        'suggestion': {
            'enabled': suggest_range is not None,
            'mode': 'fixed',
            'range': suggest_range,
            'count': len(proposal),
            'labels': sorted(o['label'] for o in proposal),
            'accepted': accepted,
        },
    }
