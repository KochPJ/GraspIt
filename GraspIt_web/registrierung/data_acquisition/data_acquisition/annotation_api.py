#!/usr/bin/env python3
"""HTTP routes for reviewing and annotating recorded bags, under /api/annotation.

Mounted into api_server's app only when DATA_ACQUIS_ANNOTATION is on, so a robot cell that does
not need it never even imports this. It knows nothing about the robot, the recorder or the ROS
graph - everything it serves comes off disk through bag_library.

The handlers are plain `def`, not `async def`, on purpose: they block on SQLite and on file
moves, and FastAPI runs sync handlers on its threadpool. An async handler doing the same work
would stall the event loop - and with it the MJPEG camera streams and the once-a-second status
poll the acquisition tab depends on.
"""
from typing import Dict, List, Optional

from data_acquisition.bag_library import (
    BagLibrary,
    BagLibraryError,
    INFO_FIELDS,
    INFO_FILENAME,
    parse_roots,
    roots_from_env,
)
from fastapi import APIRouter, HTTPException
from fastapi.responses import PlainTextResponse, Response
from pydantic import BaseModel

# Used when DATA_ACQUIS_BAG_ROOTS is unset: the recorder's own output, mounted into the api
# container at the path docker-compose.yml gives it.
DEFAULT_ROOTS = 'recordings=Recordings=/bags/recordings'

# Frames of a bag never change while the bag exists, so the browser may reuse one it already has.
# Private and bounded rather than immutable: a bag can be deleted and a new one recorded under
# the same name.
FRAME_CACHE_CONTROL = 'private, max-age=3600'

router = APIRouter(prefix='/api/annotation', tags=['annotation'])
library = BagLibrary(roots_from_env() or parse_roots(DEFAULT_ROOTS))


class SegmentIn(BaseModel):
    stage: str
    t_start_s: float
    t_end_s: float
    source: Optional[str] = None


class BagAnnotationIn(BaseModel):
    root: str
    task: str = ''
    bag: str
    description: str = ''
    status: Optional[str] = None
    segments: List[SegmentIn] = []


class TaskAnnotationIn(BaseModel):
    root: str
    task: str = ''
    # Both optional: None leaves the stored value alone, so the stage editor and the info form
    # can each save without clobbering the other.
    stage_labels: Optional[List[str]] = None
    info: Optional[Dict[str, Optional[str]]] = None


class TaskRefIn(BaseModel):
    root: str
    task: str = ''


def _bad_request(exc: BagLibraryError) -> HTTPException:
    return HTTPException(status_code=400, detail=str(exc))


def _image_media_type(blob: bytes) -> str:
    return 'image/png' if blob[:8] == b'\x89PNG\r\n\x1a\n' else 'image/jpeg'


def _downscale(blob: bytes, max_width: int) -> bytes:
    """Shrink a frame for the player, leaving it untouched when it is already small enough.

    Decodes the bytes rather than trusting CompressedImage.format - compressed_image_transport
    writes e.g. "rgb8; jpeg compressed bgr8", which is easy to read backwards (see
    dump_sample_frames in bag_visualize.py).
    """
    import cv2
    import numpy as np

    image = cv2.imdecode(np.frombuffer(blob, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        return blob
    height, width = image.shape[:2]
    if width <= max_width:
        return blob
    size = (max_width, max(1, round(height * max_width / width)))
    resized = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode('.jpg', resized, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return encoded.tobytes() if ok else blob


@router.get('/roots')
def get_roots():
    return {'roots': [root.to_dict() for root in library.roots]}


@router.get('/tasks')
def get_tasks(root: str):
    try:
        return {'tasks': library.list_tasks(root)}
    except BagLibraryError as exc:
        raise _bad_request(exc)


@router.get('/bags')
def get_bags(root: str, task: str = ''):
    try:
        labels, source = library.stage_labels(root, task)
        return {
            'bags': library.list_bags(root, task),
            'task_annotation': library.load_task_annotation(root, task),
            'stage_labels': labels,
            'stage_labels_source': source,
            'info_fields': INFO_FIELDS,
            'writable': library.root(root).writable(),
        }
    except BagLibraryError as exc:
        raise _bad_request(exc)


@router.get('/bag')
def get_bag(root: str, bag: str, task: str = '', image_topic: Optional[str] = None):
    try:
        detail = library.bag_detail(root, task, bag, image_topic=image_topic)
        detail['writable'] = library.root(root).writable()
    except BagLibraryError as exc:
        raise _bad_request(exc)
    return detail


@router.get('/bag/frame')
def get_bag_frame(root: str, bag: str, topic: str, index: int, task: str = '',
                  max_width: int = 0):
    try:
        blob = library.frame_blob(root, task, bag, topic, index)
    except BagLibraryError as exc:
        raise _bad_request(exc)
    if max_width > 0:
        blob = _downscale(blob, max_width)
    return Response(content=blob, media_type=_image_media_type(blob),
                    headers={'Cache-Control': FRAME_CACHE_CONTROL})


@router.get('/bag/motion')
def get_bag_motion(root: str, bag: str, task: str = ''):
    try:
        return library.bag_motion(root, task, bag)
    except BagLibraryError as exc:
        raise _bad_request(exc)


@router.put('/bag/annotation')
def put_bag_annotation(body: BagAnnotationIn):
    segments = [
        {'stage': s.stage, 't_start_s': s.t_start_s, 't_end_s': s.t_end_s, 'source': s.source}
        for s in body.segments
    ]
    try:
        return library.save_annotation(
            body.root, body.task, body.bag, description=body.description,
            segments=segments, status=body.status)
    except BagLibraryError as exc:
        raise _bad_request(exc)


@router.put('/task/annotation')
def put_task_annotation(body: TaskAnnotationIn):
    try:
        record = library.save_task_annotation(
            body.root, body.task, stage_labels=body.stage_labels, info=body.info)
        labels, source = library.stage_labels(body.root, body.task)
    except BagLibraryError as exc:
        raise _bad_request(exc)
    return dict(record, stage_labels=labels, stage_labels_source=source)


@router.get('/task/info/suggest')
def get_task_info_suggestions(root: str, task: str = ''):
    try:
        return {'suggestions': library.suggest_task_info(root, task)}
    except BagLibraryError as exc:
        raise _bad_request(exc)


@router.get('/task/info.txt', response_class=PlainTextResponse)
def get_task_info_txt(root: str, task: str = ''):
    try:
        text = library.render_task_info(root, task)
    except BagLibraryError as exc:
        raise _bad_request(exc)
    filename = f'{task or "ungrouped"}_{INFO_FILENAME}'
    return PlainTextResponse(
        text, headers={'Content-Disposition': f'attachment; filename="{filename}"'})


@router.post('/task/info/write')
def post_task_info_write(body: TaskRefIn):
    try:
        return {'path': library.write_task_info(body.root, body.task)}
    except BagLibraryError as exc:
        raise _bad_request(exc)


@router.delete('/bag')
def delete_bag(root: str, bag: str, task: str = ''):
    """Move a bag to <root>/.trash. The GUI asks the operator to confirm before calling this.

    A bag that is still being recorded cannot be hit: rosbag2 writes metadata.yaml only when the
    recording closes, and without it the directory is not a bag as far as bag_library is concerned.
    """
    try:
        return library.delete_bag(root, task, bag)
    except BagLibraryError as exc:
        raise _bad_request(exc)
