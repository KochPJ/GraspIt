"""scene_store: the scene representation.

WHY THIS EXISTS
---------------
Every piece of the perception chain is stateless. The camera's detector answers "which
instruments are in frame" only while you are asking; grasp_transformer's answer lives for the
duration of one service call; pixel_to_base reprojects one pixel and forgets it. So the system
could plan a pick and had no way at all to describe a place - nothing held "there are four
instruments, here, and Ablageort B is over there".

This module is that missing memory. It holds two things:

    objects     the last detection cycle, enriched with a grasp and a base-frame position
    containers  named rectangles an operator drew, reprojected onto the work plane

and it persists them to JSON so a container drawn once outlives the container it was drawn in.

DELIBERATELY NO rclpy IN THIS FILE
----------------------------------
Nothing here talks to ROS. The reprojection - the one part that needs a live camera, live TF and
a running pixel_to_base_node - is done by the caller (api_server.py) and handed in already
computed. That keeps the model, the validation and the file format testable without a robot,
which is the whole of test_scene_store.py. scene_ros.py does the ROS message conversion; it is a
separate file for the same reason.

COORDINATES - READ THIS BEFORE ADDING A FIELD
---------------------------------------------
Two coordinate systems meet in here and they must not be confused:

    *_px / rect / bbox    pixels of the image published on /cirlog/image_raw/compressed. NOT the
                          raw sensor resolution - the CirLog node rescales to its max_width
                          parameter, and /cirlog/camera_info reports the size that matches. This
                          is the same convention as PixelToBase's u/v and DetectGrasp's roi, so
                          these numbers can be passed to either with no conversion.
    *_m / position        metres in a robot frame, named by `frame` on each entry. api_server
                          stores `base` (the UR teach-pendant frame that /move_to_pose expects),
                          not base_link - the two differ by 180 deg about Z.

A stored rect is only meaningful against the image size it was drawn at, which is why
`image_size` travels with every container. See rescale_polygon().
"""
from datetime import datetime
import json
import math
import os
import re
import threading
import time
from typing import Dict, List, Optional, Tuple

SCENE_VERSION = 1

# Corner order used everywhere for a container footprint, in image terms. Kept as a named
# constant because the point-in-polygon test and the GUI overlay both depend on the four points
# being a traversal of the quadrilateral rather than an arbitrary set - reorder these and the
# polygon self-intersects into a bowtie whose "inside" is nonsense.
CORNER_ORDER = ('top_left', 'top_right', 'bottom_right', 'bottom_left')


def _now_iso() -> str:
    return datetime.now().isoformat(timespec='seconds')


def slugify(name: str) -> str:
    """Slugify a name: 'Ablageort A' -> 'ablageort_a'.

    Container ids are slugs of the name at creation time and then never change, so that a rename
    cannot orphan a SceneObject.container_id that points at it. Non-ASCII is transliterated for
    the German the operators actually type; anything left over becomes an underscore.
    """
    text = name.strip().lower()
    for src, dst in (('ä', 'ae'), ('ö', 'oe'), ('ü', 'ue'), ('ß', 'ss')):
        text = text.replace(src, dst)
    text = re.sub(r'[^a-z0-9]+', '_', text).strip('_')
    return text or 'container'


def rect_to_polygon(rect: Dict) -> List[Dict]:
    """Convert an axis-aligned rect to its four corner pixels, in CORNER_ORDER.

    Only used to migrate containers drawn before Ablageorte could be angled. Corners are the
    OUTER edge (x+width, not x+width-1): a container is a region of the bench, not a set of
    pixels to index, and the half-pixel this differs by is far below the reprojection's own
    accuracy.
    """
    x, y = float(rect['x']), float(rect['y'])
    w, h = float(rect['width']), float(rect['height'])
    return [
        {'u': x, 'v': y},
        {'u': x + w, 'v': y},
        {'u': x + w, 'v': y + h},
        {'u': x, 'v': y + h},
    ]


def polygon_center(polygon: List[Dict]) -> Dict:
    """Average of the corner pixels - the middle of the shape as drawn on screen.

    The vertex average, not the area centroid. For a quadrilateral the two differ, and it is the
    vertex average that lands where an operator points when they say "the middle of that box".
    """
    if not polygon:
        return {'u': 0.0, 'v': 0.0}
    return {
        'u': sum(float(pt['u']) for pt in polygon) / len(polygon),
        'v': sum(float(pt['v']) for pt in polygon) / len(polygon),
    }


def rescale_polygon(polygon: List[Dict], from_size: Dict, to_size: Dict) -> List[Dict]:
    """Rescale a drawn polygon from the image size it was drawn at to the one now published.

    Needed because the corners are in published-image pixels and the CirLog node's max_width
    decides what those are: raise max_width and every stored container silently shifts to a
    different patch of bench. Rescaling is an approximation - it assumes only the scale changed,
    not the crop or the intrinsics - so callers set a `warning` when they use it rather than
    treating the result as equivalent to a fresh drawing.
    """
    fw, fh = float(from_size.get('width') or 0), float(from_size.get('height') or 0)
    tw, th = float(to_size.get('width') or 0), float(to_size.get('height') or 0)
    if not fw or not fh or not tw or not th:
        return [dict(pt) for pt in polygon]
    sx, sy = tw / fw, th / fh
    return [{'u': float(pt['u']) * sx, 'v': float(pt['v']) * sy} for pt in polygon]


def longest_edge_angle(footprint: List[Dict]) -> Optional[float]:
    """Direction of the longest edge of a reprojected footprint, in the work plane's XY.

    Radians, from atan2(dy, dx) in the frame the footprint is stored in, wrapped to
    (-pi/2, +pi/2] because an edge has no head or tail - the same wrap GraspRect.angle uses, so
    the two can be compared without either being "the other way round".

    Measured on the REPROJECTED polygon, in metres, never on the drawn pixels. The camera looks
    at the bench at an angle, so the longest edge on screen is not necessarily the longest edge
    on the table - and it is the table the instrument has to fit on.

    None when there is no footprint (the reprojection failed) or every edge is degenerate.
    """
    if not footprint or len(footprint) < 2:
        return None
    best_angle, best_len = None, 0.0
    count = len(footprint)
    for index in range(count):
        a, b = footprint[index], footprint[(index + 1) % count]
        dx, dy = float(b['x']) - float(a['x']), float(b['y']) - float(a['y'])
        length = math.hypot(dx, dy)
        if length > best_len:
            best_len, best_angle = length, math.atan2(dy, dx)
    if best_angle is None or best_len <= 0.0:
        return None
    return wrap_half_pi(best_angle)


def wrap_half_pi(angle: float) -> float:
    """Wrap an undirected angle to (-pi/2, +pi/2]."""
    wrapped = (angle + math.pi / 2.0) % math.pi - math.pi / 2.0
    # The modulo puts exactly -pi/2 at the open end of the interval; fold it to the closed one so
    # the result is stable rather than flipping sign on rounding noise.
    return wrapped + math.pi if wrapped <= -math.pi / 2.0 else wrapped


def point_in_polygon(point: Dict, polygon: List[Dict]) -> bool:
    """Test whether `point` lies inside `polygon`, in the XY plane.

    Standard even-odd ray cast, ignoring z: a container's footprint is a patch of a horizontal
    work plane, so every point in it shares one height and the z coordinate carries no
    information for this test.

    Used to answer "which Ablageort is this instrument already lying in", which is why the
    footprint is stored as four reprojected corners rather than just a centre - under
    perspective the reprojected quadrilateral is not a rectangle, so there is no cheaper test
    that is also correct.
    """
    if not polygon or len(polygon) < 3:
        return False
    x, y = float(point['x']), float(point['y'])
    inside = False
    n = len(polygon)
    for i in range(n):
        ax, ay = float(polygon[i]['x']), float(polygon[i]['y'])
        bx, by = float(polygon[(i + 1) % n]['x']), float(polygon[(i + 1) % n]['y'])
        # Strict-above/at-or-below on one endpoint each, so a vertex is counted exactly once and
        # a point level with a vertex does not double-cross.
        if (ay > y) != (by > y):
            t = (y - ay) / (by - ay)
            if x < ax + t * (bx - ax):
                inside = not inside
    return inside


# Suffixes appended to duplicate object names to make a spoken vocabulary unique. Letters, not
# numbers, because that is the shape the command interpreter is built around: its prompt tells the
# model "a name usually ends with a short identifier, such as the A in Schere A", and its validator
# requires that identifier to match EXACTLY rather than fuzzily, so "Schere C" can never slip onto
# "Schere B". Feeding it "Schere 1"/"Schere 2" would work too, but letters are what an operator
# says out loud without thinking.
_LABEL_SUFFIXES = 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'


def spoken_labels(objects: List[Dict]) -> List[Dict]:
    """Build the unique, speakable name for each detected object.

    A voice command has to name a thing out loud, and the scene's own identifiers are no use for
    that: `id` changes every inference cycle, `stack_id` is a tracker handle, and `class_name` is a
    catalogue code ("BT623R") that nobody says. `display_name` is the human name - but a tray
    routinely holds two of the same instrument, and two objects called "Schere" make every command
    ambiguous.

    So: display_name where it is unique, and display_name + " A"/" B"/... where it is not.

    Duplicates are lettered LEFT TO RIGHT as they appear in the camera image, not in detection
    order, because detection order is arbitrary and changes between cycles while "the left one" is
    something an operator can actually see. Objects with no bbox sort last, in the order given.

    Returns the objects in vocabulary order, each a shallow copy with `label` added; the input is
    not touched. Objects without a usable name are skipped entirely - an unnameable object cannot
    be commanded, and inventing a name for it would only produce a word the operator has no way to
    guess.
    """
    return label_objects([dict(o) for o in objects])


def label_objects(objects: List[Dict]) -> List[Dict]:
    """Assign the same labels as spoken_labels(), writing them onto the objects IN PLACE.

    This is the version the store uses, so that the label an operator SAYS is the same string the
    GUI DRAWS on the detection box. Deriving it twice - once here, once in JavaScript - is exactly
    how the overlay ends up calling something "Schere B" that the interpreter thinks is "Schere A",
    and the arm then picks the other one.

    Returns the objects that got a label, in vocabulary order. The input list is not reordered.
    """
    # Clear first: this hands out a FRESH set of letters, so nothing an object carried from an
    # earlier labelling may survive into this one - including when it falls past the 26-suffix
    # limit below. The store calls this for a new detection only; between detections it leaves
    # letters alone (see SceneStore.take_object).
    for entry in objects:
        entry.pop('label', None)

    named = [o for o in objects if (o.get('display_name') or o.get('class_name'))]

    groups: Dict[str, List[Dict]] = {}
    for entry in named:
        groups.setdefault(entry.get('display_name') or entry.get('class_name'), []).append(entry)

    labelled: List[Dict] = []
    for name, group in groups.items():
        if len(group) == 1:
            group[0]['label'] = name
            labelled.append(group[0])
            continue
        # Left to right, then top to bottom, in published-image pixels. Sorted on a copy of the
        # list so the caller's ordering survives - the GUI colours boxes by their position in it.
        ordered = sorted(group, key=lambda e: ((e.get('bbox') or {}).get('x', 1 << 30),
                                               (e.get('bbox') or {}).get('y', 1 << 30)))
        for index, entry in enumerate(ordered):
            # Past 26 duplicates the suffix would wrap and two objects would share a label, which
            # is worse than being uncommandable: the arm would go to the wrong one. Drop them.
            if index >= len(_LABEL_SUFFIXES):
                break
            entry['label'] = f'{name} {_LABEL_SUFFIXES[index]}'
            labelled.append(entry)

    labelled.sort(key=lambda e: e['label'])
    return labelled


def current_labels(objects: List[Dict]) -> List[Dict]:
    """Return the objects that carry a stored label, as copies, in vocabulary order.

    Use this - not spoken_labels() - for anything that reads the CURRENT scene. spoken_labels()
    computes letters from scratch over whatever set it is given, so after "Schere A" is picked up
    it would call the remaining one "Schere", while the stored label, the overlay and the operator
    all still say "Schere B". Recomputing is only right when a detection has just run, and the
    store does that itself.
    """
    return sorted((dict(o) for o in objects if o.get('label')), key=lambda o: o['label'])


def _split_lookup(raw) -> Tuple[Dict[str, str], Dict[str, str]]:
    """Read instrument_names.json, in either the current or the original shape.

    It began life as a bare `{code: name}` map. It now also carries where each kind of instrument
    belongs - a sorting station needs both facts about a catalogue code - so the file is
    `{"names": {...}, "placements": {...}}`.

    The two are kept as separate maps rather than merged into one record per code because they are
    independent: a code can have a name and no assigned place (it goes anywhere), or an assigned
    place and no name (it is spoken as its bare code). Neither implies the other.

    An older file is a flat map whose values are strings, so a top-level "names" dict is the
    unambiguous marker of the new shape - no real catalogue code is called "names".
    """
    if not isinstance(raw, dict):
        return {}, {}
    if isinstance(raw.get('names'), dict):
        names = raw['names']
        placements = raw.get('placements') if isinstance(raw.get('placements'), dict) else {}
    else:
        names, placements = raw, {}
    return ({str(k): str(v) for k, v in names.items()},
            {str(k): str(v) for k, v in placements.items() if v})


def _migrate_container(entry: Dict) -> Dict:
    """Bring a stored container up to the current shape.

    Ablageorte used to be axis-aligned rectangles, drawn by dragging two corners, and were stored
    as `rect_px`. They are now four freely placed points, which is what lets one be angled - and,
    more usefully, lets an operator trace a rectangle that the camera sees as a trapezoid because
    it is looking at the bench from an angle.

    An old container is converted rather than discarded: it describes a real patch of bench that
    someone stood at the camera to draw, and its reprojected footprint is still correct. Its
    `place_yaw_rad` is derived here too, so an Ablageort drawn before this existed still orients
    the gripper.
    """
    entry = dict(entry)
    if not entry.get('polygon_px') and entry.get('rect_px'):
        entry['polygon_px'] = rect_to_polygon(entry['rect_px'])
    entry.pop('rect_px', None)
    if 'place_yaw_rad' not in entry:
        entry['place_yaw_rad'] = longest_edge_angle(entry.get('footprint_m') or [])
    return entry


def _bbox_contains(bbox: Optional[Dict], u: float, v: float) -> bool:
    if not bbox:
        return False
    return (bbox.get('x', 0) <= u <= bbox.get('x', 0) + bbox.get('width', 0)
            and bbox.get('y', 0) <= v <= bbox.get('y', 0) + bbox.get('height', 0))


def _atomic_write_json(path: str, payload: Dict) -> None:
    """Write via a temp file in the same directory, then os.replace.

    tasks.json gets a plain truncating write, which is survivable - a task is retyped in a
    minute. Losing scene.json loses every container an operator has drawn, and they are only
    re-creatable by hand at the camera. os.replace is atomic on the same filesystem, so a crash
    mid-write leaves the previous good file rather than half of a new one.
    """
    directory = os.path.dirname(path) or '.'
    os.makedirs(directory, exist_ok=True)
    tmp = f'{path}.tmp'
    with open(tmp, 'w') as f:
        json.dump(payload, f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _read_json(path: str, default):
    """Load JSON, treating a missing or unparseable file as absent.

    Corrupt is deliberately NOT fatal: this runs inside the GUI backend, and refusing to start
    because a hand-edited instrument_names.json has a trailing comma would take the whole
    operator interface down with it. The caller logs; the store carries on empty.
    """
    if not os.path.exists(path):
        return default
    try:
        with open(path, 'r') as f:
            value = json.load(f)
    except (json.JSONDecodeError, OSError):
        return default
    return value if isinstance(value, type(default)) else default


class SceneStore:
    """Thread-safe, file-backed scene state.

    Guarded by one lock for the same reason ApiServerNode has one: the rclpy executor thread
    writes objects from a detection callback while uvicorn's request threads read the snapshot
    and edit containers.
    """

    def __init__(self, scene_path: str, names_path: str):
        self.scene_path = scene_path
        self.names_path = names_path
        self._lock = threading.Lock()
        self._containers: Dict[str, Dict] = {}
        self._objects: Dict = self._empty_objects()
        self._held: Optional[Dict] = None
        self._region: Optional[Dict] = None
        self._names: Dict[str, str] = {}
        self._placements: Dict[str, str] = {}
        self.load()

    # --- persistence ---

    @staticmethod
    def _empty_objects() -> Dict:
        # stamp 0.0 is "no detection has ever run", which a caller must be able to tell apart
        # from "a detection ran and the tray was empty" (stamp set, objects []).
        #
        # Two counters, deliberately different:
        #   stamp     which LABELLING the objects carry - set by a detection, moved by a rename.
        #             A command spoken against labelling X stays valid while X is current.
        #   revision  anything at all changed - a pick, a container edit, a clear. Only ever goes
        #             up. This is what the GUI watches to know it must redraw.
        return {'stamp': 0.0, 'revision': 0, 'process_id': '', 'frame': '',
                'image_size': {'width': 0, 'height': 0}, 'objects': []}

    def load(self) -> None:
        data = _read_json(self.scene_path, {})
        containers = data.get('containers') or {}
        objects = data.get('objects') or {}
        held = data.get('held')
        region = data.get('detection_region')
        names, placements = _split_lookup(_read_json(self.names_path, {}))
        with self._lock:
            self._names = names
            self._placements = placements
            self._containers = {k: _migrate_container(v)
                                for k, v in containers.items() if isinstance(v, dict)}
            self._objects = objects if isinstance(objects, dict) and 'objects' in objects \
                else self._empty_objects()
            self._objects.setdefault('revision', 0)
            # A scene saved before labels were stored on the objects: label it once, the way the
            # detection that produced it would have. After this, only a detection hands out
            # letters.
            stored = self._objects.get('objects') or []
            if any('label' not in o for o in stored):
                self._name_and_label_locked(stored)
            self._held = held if isinstance(held, dict) else None
            self._region = region if isinstance(region, dict) else None

    def _save_locked(self) -> None:
        _atomic_write_json(self.scene_path, {
            'version': SCENE_VERSION,
            'containers': self._containers,
            'objects': self._objects,
            'held': self._held,
            'detection_region': self._region,
        })

    # --- containers ---

    def containers(self) -> List[Dict]:
        with self._lock:
            return [dict(c) for c in sorted(self._containers.values(),
                                            key=lambda c: c.get('name', ''))]

    def get_container(self, container_id: str) -> Optional[Dict]:
        with self._lock:
            entry = self._containers.get(container_id)
            return dict(entry) if entry else None

    def upsert_container(self, entry: Dict) -> Dict:
        """Insert or replace a container. `entry` must already carry its reprojected geometry.

        Without an `id` this is a create: the id is slugged from the name and, if that slug is
        taken, suffixed (`ablageort_a_2`). Drawing two boxes and calling both "Ablageort A" gives
        two containers rather than silently overwriting the first - the operator can see both on
        the picture and delete the one they did not mean.
        """
        entry = dict(entry)
        container_id = (entry.get('id') or '').strip()
        with self._lock:
            if not container_id:
                base = slugify(entry.get('name') or '')
                container_id = base
                suffix = 2
                while container_id in self._containers:
                    container_id = f'{base}_{suffix}'
                    suffix += 1
                entry['created'] = _now_iso()
            else:
                existing = self._containers.get(container_id)
                entry['created'] = (existing or {}).get('created', _now_iso())
            entry['id'] = container_id
            entry['updated'] = _now_iso()
            self._containers[container_id] = entry
            self._save_locked()
            return dict(entry)

    def delete_container(self, container_id: str) -> bool:
        with self._lock:
            if container_id not in self._containers:
                return False
            del self._containers[container_id]
            self._save_locked()
            return True

    def container_at(self, point: Optional[Dict]) -> str:
        """Id of the container whose footprint contains `point`, or '' for none.

        First match wins. Overlapping containers are an operator mistake rather than a case worth
        modelling - two Ablageorte covering the same bench would make "where is this instrument"
        ambiguous no matter how it were resolved.
        """
        with self._lock:
            return self._container_at_locked(point)

    def _container_at_locked(self, point: Optional[Dict]) -> str:
        if not point:
            return ''
        for container_id, container in self._containers.items():
            if point_in_polygon(point, container.get('footprint_m') or []):
                return container_id
        return ''

    # --- objects ---

    def set_objects(self, payload: Dict) -> None:
        """Replace the object snapshot wholesale.

        Replacement, never merge: the objects are one camera frame's worth of truth, and mixing
        two cycles would produce a scene that never existed - a stale instrument left behind at
        an old position after someone picked it up.
        """
        with self._lock:
            revision = int(self._objects.get('revision') or 0)
            self._objects = dict(payload)
            # Names and labels are derived HERE rather than trusted from the caller. The store is
            # what owns the lookup table, so anything that stores objects without having consulted
            # it would otherwise land raw catalogue codes in the scene and the mapping would
            # silently not apply.
            #
            # This is the ONLY place letters are handed out from scratch. It means the camera
            # looked again, which is the one moment renumbering is expected. Picks, container
            # edits and renames all keep the letters an operator may be speaking against.
            self._name_and_label_locked(self._objects.get('objects') or [])
            self._objects['revision'] = revision + 1
            self._save_locked()

    def clear_objects(self) -> None:
        """Forget the stored detection entirely.

        Resets to stamp 0.0 - "no detection stands" - rather than to a fresh stamp with an
        empty list, which would claim the camera looked and saw an empty bench. Clearing is
        the operator discarding a result, not an observation.

        Deliberately leaves `held` alone: what the gripper is holding is physical state, and
        dropping the bench view should not quietly assert the hand is empty.
        """
        with self._lock:
            revision = int(self._objects.get('revision') or 0)
            self._objects = self._empty_objects()
            # Never reset: a revision that went back to 0 would look like "nothing changed" to a
            # GUI that last saw 0, and the cleared boxes would stay on screen.
            self._objects['revision'] = revision + 1
            self._save_locked()

    def objects(self) -> Dict:
        with self._lock:
            return json.loads(json.dumps(self._objects))

    def _bump_revision_locked(self) -> None:
        self._objects['revision'] = int(self._objects.get('revision') or 0) + 1

    def reassign_object_containers(self) -> None:
        """Re-derive which Ablageort each stored object lies in, after a container changed.

        Its own method rather than a round trip through set_objects(): that is where a detection
        hands out fresh letters, so drawing or deleting an Ablageort would quietly renumber every
        instrument on the bench.
        """
        with self._lock:
            entries = self._objects.get('objects') or []
            if not entries:
                return
            for entry in entries:
                entry['container_id'] = self._container_at_locked(entry.get('position_m'))
            self._bump_revision_locked()
            self._save_locked()

    # --- the detection region -------------------------------------------------
    #
    # The rectangle the camera's instrument detector searches. It describes the physical work
    # area under the camera, so it changes far less often than anything else here - but it lived
    # ONLY in the operator's browser (localStorage), which meant nothing on the robot could start
    # a detection on its own. After a restart the very first voice command could not work, because
    # the one thing that knew where to look was a browser tab.

    def set_detection_region(self, rect: Optional[Dict], image_size: Dict) -> None:
        """Remember the region a detection was last started with.

        `rect` of None means the whole frame - the operator's choice to search unbounded, kept
        faithfully rather than second-guessed, even though it lets the detector find the bench and
        the robot's own arm.

        The image size travels with it because the rectangle is in PUBLISHED-image pixels and has
        to be normalised against the size it was drawn at, not against whatever is being published
        when it is replayed.
        """
        with self._lock:
            self._region = {
                'rect_px': dict(rect) if rect else None,
                'image_size': dict(image_size or {}),
                'updated': _now_iso(),
            }
            self._save_locked()

    def detection_region(self) -> Optional[Dict]:
        with self._lock:
            return dict(self._region) if self._region else None

    # --- what the gripper is holding -----------------------------------------
    #
    # Deliberately NOT an entry in the object list. That list is what the camera saw on the
    # bench in one frame; a held instrument is somewhere the camera never looked, at a position
    # nothing measured. Mixing the two would put an unobserved position in the same array as
    # observed ones, and the next command that named it would drive the arm to a guess.
    #
    # So a pick MOVES an object out of the list and into here. Its box and its grasp go with it,
    # because both describe pixels the instrument has left.

    def take_object(self, label: str) -> Optional[Dict]:
        """Move the object named `label` out of the scene and into the gripper.

        Returns the entry that was taken, or None if no object carries that label - which is
        normal, not an error: a grasp can close on empty bench, and a chain whose object was
        already removed must still be allowed to finish.

        The labels of what REMAINS do not change. They were handed out by the detection and stay
        fixed until the next one, for two reasons:

          * the operator is watching the stream; "Schere B" turning into "Schere" because its twin
            was picked up changes the very word they are about to say;
          * one sentence can name several objects - "nimm Schere A, leg in Box, nimm Schere B,
            leg in Box". The chain is resolved against the labels as spoken. If taking A renamed
            B, B's own pick would find nothing to remove and the scene would keep showing an
            instrument that is already in the Box.

        For the same reason the STAMP is left alone: no remaining label changed meaning, one just
        went away, and a command naming that one fails by itself because it is no longer in the
        scene. The REVISION moves, so the GUI still redraws.
        """
        with self._lock:
            entries = self._objects.get('objects') or []
            taken = next((o for o in entries if label and o.get('label') == label), None)
            return self._take_entry_locked(taken, label)

    def take_object_at(self, u: float, v: float) -> Optional[Dict]:
        """Take the object under a pixel, for the GUI's click-to-grasp path.

        The object taken is the one whose detection box contains that pixel; the smallest such
        box wins, so a grasp inside an instrument that overlaps a larger one takes the right
        thing. No box containing it means the jaws closed on bench, and nothing is removed.
        """
        with self._lock:
            entries = self._objects.get('objects') or []
            hits = [o for o in entries if _bbox_contains(o.get('bbox'), u, v)]
            if not hits:
                return None
            smallest = min(hits, key=lambda o: o['bbox']['width'] * o['bbox']['height'])
            return self._take_entry_locked(smallest, smallest.get('label') or '')

    def _take_entry_locked(self, taken: Optional[Dict], label: str) -> Optional[Dict]:
        if taken is None:
            return None
        entries = self._objects.get('objects') or []
        # By identity: labels are unique within a detection, but identity cannot be wrong, and
        # the camera's per-cycle ids are not guaranteed to be set.
        self._objects['objects'] = [o for o in entries if o is not taken]
        self._bump_revision_locked()
        self._held = {
            'label': label,
            'display_name': taken.get('display_name') or taken.get('class_name') or '',
            'class_name': taken.get('class_name') or '',
            'stack_id': taken.get('stack_id') or '',
            'picked_at': time.time(),
        }
        self._save_locked()
        return dict(taken)

    def release_held(self) -> Optional[Dict]:
        """Forget what the gripper was holding, and return it.

        The instrument is not added back to the scene. Where it landed was never observed - it
        was dropped from the release height and may have rolled - so the honest answer to "where
        is it now" is a fresh detection, not an inferred position.
        """
        with self._lock:
            held, self._held = self._held, None
            if held is not None:
                self._save_locked()
            return held

    def apply_gripper(self, action: str, label: str) -> Optional[Dict]:
        """Update the scene for a gripper action that has just SUCCEEDED.

        The single place the pick/release effect is decided, so the caller is one line and there
        is nothing to get subtly wrong at the call site. 'pick' takes the named instrument off
        the bench; anything else is a release and only forgets what was held.
        """
        return self.take_object(label) if action == 'pick' else self.release_held()

    def held(self) -> Optional[Dict]:
        with self._lock:
            return dict(self._held) if self._held else None

    # --- instrument name lookup ---

    def display_name(self, class_name: str) -> str:
        """Human-readable name for a camera catalogue code, falling back to the code itself.

        The fallback is not a degraded mode - it is today's behaviour, and an empty table is the
        supported default. The camera reports codes like "BT623R"; the table is how a site maps
        those to what its staff call them, and nothing breaks while it is empty.
        """
        with self._lock:
            return self._names.get(class_name) or class_name

    def names(self) -> Dict[str, str]:
        with self._lock:
            return dict(self._names)

    def set_names(self, names: Dict[str, str]) -> Dict[str, str]:
        """Replace the whole table, and relabel everything already in the scene.

        The relabel is the point. `display_name` is baked into each object when it is stored, so
        without this a rename would change nothing an operator can see - not the overlay chips,
        not the spoken vocabulary - until the next detection cycle happened to run. Typing a name
        and watching nothing happen reads as a broken feature.

        A blank VALUE removes the mapping rather than storing an empty one, so clearing the field
        in the GUI is how you revert a code to displaying as itself.
        """
        cleaned = {str(k).strip(): str(v).strip()
                   for k, v in (names or {}).items()
                   if str(k).strip() and str(v).strip()}
        with self._lock:
            self._names = cleaned
            self._write_lookup_locked()
            self._relabel_locked()
            self._save_locked()
            return dict(cleaned)

    def _write_lookup_locked(self) -> None:
        _atomic_write_json(self.names_path,
                           {'names': self._names, 'placements': self._placements})

    # --- where each kind of instrument belongs ------------------------------------
    #
    # A sorting station needs a second fact about a catalogue code: not just what to CALL it, but
    # where it BELONGS. Assign "Schere" to Ablageort "Box" and a spoken command to put one
    # anywhere else is refused - which is the point of a sorting station, and something no amount
    # of careful speaking can enforce on its own.
    #
    # Stored as the container's ID, not its name: ids are slugged once at creation and never
    # change, so renaming an Ablageort keeps every assignment pointing at it. No assignment at all
    # means "any" - the instrument may be placed wherever the operator says.

    def placements(self) -> Dict[str, str]:
        """Catalogue code -> container id. A code that is absent may go anywhere."""
        with self._lock:
            return dict(self._placements)

    def set_placements(self, placements: Dict[str, str]) -> Dict[str, str]:
        """Replace the whole assignment table.

        An assignment naming a container that does not exist is dropped rather than stored: a
        placement rule that can never be satisfied would reject every command for that instrument
        with no way for the operator to see why.
        """
        with self._lock:
            self._placements = {
                str(code).strip(): str(cid).strip()
                for code, cid in (placements or {}).items()
                if str(code).strip() and str(cid).strip()
                and str(cid).strip() in self._containers}
            self._write_lookup_locked()
            return dict(self._placements)

    def assigned_destination(self, class_name: str) -> Optional[str]:
        """Container id this kind of instrument belongs in, or None for "any"."""
        with self._lock:
            return self._placements.get(class_name) or None

    def clear_placements_for(self, container_id: str) -> List[str]:
        """Drop every assignment pointing at a container, and report which codes lost one.

        Called when an Ablageort is deleted. The alternative - leaving the assignment dangling -
        would reject every placement of those instruments, including into the container the
        operator then draws to replace it, and the reason would be invisible. Falling back to
        "any" fails open, which for a rule that only ever RESTRICTS is the safe direction.
        """
        with self._lock:
            freed = [code for code, cid in self._placements.items() if cid == container_id]
            for code in freed:
                del self._placements[code]
            if freed:
                self._write_lookup_locked()
            return freed

    def _name_and_label_locked(self, entries: List[Dict]) -> None:
        """Derive each object's display_name from the table, then its label from the set.

        Used for a NEW detection, where letters are handed out afresh. Order matters: labelling
        groups by display_name, so the names have to be applied first. A rename goes through
        _rename_keeping_letters_locked() instead, which keeps the letters already handed out.

        Caller holds the lock. Reads self._names directly rather than calling display_name(),
        which takes the same non-reentrant lock.
        """
        for entry in entries:
            code = entry.get('class_name') or ''
            # No code means nothing to look up, and whatever name the object already carries is
            # the best available - overwriting it with the empty code would erase the only name
            # it has.
            if code:
                entry['display_name'] = self._names.get(code) or code
        label_objects(entries)

    def _rename_keeping_letters_locked(self, entries: List[Dict]) -> None:
        """Apply the name table to already-labelled objects without moving their letters.

        A rename changes the NAME half of a label - "BT266R B" becomes "Schere B" - and keeps the
        letter the detection handed out, for the same reason a pick keeps it.

        The one exception is a collision. Naming two different codes the same thing can leave two
        objects both labelled "Schere", and a word that names two objects sends the arm to
        whichever is found first. Only that name's group is re-lettered, left to right; every
        other object keeps what it had.
        """
        for entry in entries:
            code = entry.get('class_name') or ''
            if not code:
                continue
            was_name = entry.get('display_name') or code
            was_label = entry.get('label') or ''
            suffix = was_label[len(was_name):] if was_label.startswith(was_name) else ''
            now = self._names.get(code) or code
            entry['display_name'] = now
            entry['label'] = f'{now}{suffix}'

        groups: Dict[str, List[Dict]] = {}
        for entry in entries:
            if entry.get('label'):
                groups.setdefault(entry.get('display_name') or '', []).append(entry)
        for group in groups.values():
            labels = [e['label'] for e in group]
            if len(set(labels)) != len(labels):
                label_objects(group)

    def _relabel_locked(self) -> None:
        """Re-derive every stored display_name from the current table. Caller holds the lock.

        Reads self._names directly rather than calling display_name(): that method takes the same
        lock, and it is not reentrant.

        Bumps the objects stamp, deliberately. The spoken vocabulary just changed - "BT266R" is
        now "Schere" - so a command already interpreted against the old words has to be refused
        rather than quietly resolve to something else. The existing stamp guards in the client's
        check_chain() and in execute_task() then do the refusing for free.
        """
        entries = self._objects.get('objects') or []
        self._rename_keeping_letters_locked(entries)
        if entries:
            self._objects['stamp'] = time.time()
            self._bump_revision_locked()

        if self._held:
            # The held instrument is not in the object list, so it would otherwise keep the name
            # it was picked under and the GUI's "holding ..." chip would go stale mid-task.
            code = self._held.get('class_name') or ''
            was = self._held.get('display_name') or code
            now = self._names.get(code) or code
            self._held['display_name'] = now
            # The label is the display name plus, when two of a kind were on the tray, a trailing
            # discriminator letter. Swap the name half and keep the letter - it still identifies
            # which of the two is in the jaws.
            label = self._held.get('label') or ''
            suffix = label[len(was):] if label.startswith(was) else ''
            self._held['label'] = f'{now}{suffix}'

    # --- whole scene ---

    def snapshot(self) -> Dict:
        with self._lock:
            return json.loads(json.dumps({
                'version': SCENE_VERSION,
                'containers': sorted(self._containers.values(),
                                     key=lambda c: c.get('name', '')),
                'objects': self._objects,
                'held': self._held,
                'detection_region': self._region,
            }))
