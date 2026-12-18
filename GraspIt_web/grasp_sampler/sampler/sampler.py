import time
import logging
import os
from typing import Iterator, List, Optional

import h5py
import numpy as np
import trimesh
import yaml
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree
from trimesh.sample import sample_surface

from clearance import GripperClearance
from scene import Scene
from gripper import DEFAULT_GRIPPER, GRIPPERS, Gripper, grasp_filename, parse_key, variant_key

logger = logging.getLogger(__name__)

# Constants
MIN_CLEARANCE = 0.00266
# A fingertip grasp's gripper ends up this much further from the table than MIN_CLEARANCE [m]: so
# that a check of it, computed in float, does not find it a hair too close
LIFT_MARGIN = 1e-5
# --fingertip_grip's default [mm]
DEFAULT_FINGERTIP_GRIP = 2.0
ROTATION_RESOLUTION = 360
VISUALIZATION_GRASPS = 10
GRASP_FILENAME = "grasps.hdf5"
# Each gripper's grasps beside the scene.yaml: the Franka's where they always were, the Hand-E's in
# a file of their own - GraspSim takes the one of its robot (graspsim/scene.py). A variant with
# longer fingers has its own as well (gripper.grasp_filename: grasps_hand_e_finger20mm.hdf5).
GRASP_FILENAMES = {key: grasp_filename(key) for key in GRIPPERS}
assert GRASP_FILENAMES == {"franka": GRASP_FILENAME, "hand_e": "grasps_hand_e.hdf5"}
# max_tilt (main.py --max_tilt) that leaves every approach direction in
MAX_TILT_ANY = 180.0


# The second contact point (main.py --contact_point). "sampled": the surface point drawn for the object
# (sample_surface) nearest to where the ray along -n1 last leaves it, with that point's normal - as
# the sampler always did. Those points lie a few mm apart, so across a thin wall the nearest one is
# mostly the first contact itself (width 0) or a point on the wrong side. "exact": where the ray
# leaves the object, with the normal there.
CONTACT_SAMPLED = "sampled"
CONTACT_EXACT = "exact"
CONTACT_CHOICES = (CONTACT_SAMPLED, CONTACT_EXACT)
# With exact contacts, pairs closer than this [m] are passed over: scanned meshes (realassets_scaled)
# have every surface twice, about 0.2 mm apart, and a pair across those two layers grips nothing.
MIN_CONTACT_WIDTH = 0.0005

# Where the first contact is looked for (main.py --contact_search). "surface": anywhere on the object,
# the gripper closing along the normal there - as the sampler always did. "focused": only on the faces
# a grasp within max_tilt can start from, and where the normal itself is too steep for that the
# gripper closes along a direction that is not, as long as friction holds it (_closing_axes).
SEARCH_FOCUSED = "focused"
SEARCH_SURFACE = "surface"
SEARCH_CHOICES = (SEARCH_FOCUSED, SEARCH_SURFACE)
# --max_misses' default. On 171 objects of scenes_4 the latest first grasp came after 276 pairs.
DEFAULT_MAX_MISSES = 300
# How steep the closing direction is where the normal is too steep, as a share of the steepest one
# max_tilt allows (its sine): at the limit itself a single rotation would be left to try
LEVEL_SHARE = 0.5
# Rays cast at once in the focused search: more are no faster, and 250 on a mesh of 158,000 triangles
# took over 1 GB
RAY_BATCH = 50


def smooth_normals(mesh: trimesh.Trimesh, points: np.ndarray, face_index: np.ndarray, radius: float,
                   tree: Optional[cKDTree] = None) -> np.ndarray:
    """The surface normal at each point averaged over the faces within `radius` [mesh units]:
    what a flat finger pad of about that size touches. A threaded shaft, a knurl or the noise of
    a scan then has the normal of its envelope instead of that of the flank a point lies on.
    Faces turned away from the point's own (the far side of a thin wall) are left out; the
    point's own face always counts. radius 0: the face normals as they are. `tree`: a cKDTree of
    the mesh's face centres, built here where not given."""
    own = mesh.face_normals[face_index]
    if radius <= 0:
        return own
    if tree is None:
        tree = cKDTree(mesh.triangles_center)
    rows, cols = [], []
    for i, near in enumerate(tree.query_ball_point(points, radius)):
        near.append(int(face_index[i]))
        rows.append(np.full(len(near), i))
        cols.append(np.asarray(near))
    rows, cols = np.concatenate(rows), np.concatenate(cols)
    same_side = np.einsum('ij,ij->i', own[rows], mesh.face_normals[cols]) > 0
    rows, cols = rows[same_side], cols[same_side]
    # The own face may be counted twice (also found within the radius): harmless for an average
    weights = csr_matrix((mesh.area_faces[cols], (rows, cols)), shape=(len(points), len(mesh.faces)))
    summed = weights @ mesh.face_normals
    length = np.linalg.norm(summed, axis=1, keepdims=True)
    return np.where(length > 0, summed / np.where(length > 0, length, 1), own)


class GraspSampler:
    """Samples antipodal grasps on object surfaces within a scene."""

    def __init__(self, args, scene: Scene, scene_path_yml: str):
        """
        Initializes the GraspSampler.

        Args:
            args: Configuration arguments with num_points, num_contacts, max_grasps,
                  max_rotations, friction, gripper, etc.
            scene: The scene containing the objects.
            scene_path_yml: Path to the YAML configuration file of the scene.
        """
        if scene is None:
            raise ValueError("scene must not be None.")

        self.scene = scene
        self.n_objects = len(scene)

        # The gripper, or its variant with longer fingers (--finger_extension): hand_e_finger20mm
        self.gripper_kind = variant_key(getattr(args, "gripper", DEFAULT_GRIPPER),
                                        getattr(args, "finger_extension", 0))
        self.gripper = Gripper(custom=False, kind=self.gripper_kind)
        self.gripper_custom = Gripper(custom=True, kind=self.gripper_kind)

        self.num_points = args.num_points
        # Per object the surface points tried as first contact, and at most how many of the
        # grasps they give are kept (0: all)
        self.num_contacts = args.num_contacts
        self.max_grasps = args.max_grasps
        # While an object is sampled: how many more grasps it may get (None: no limit), and how
        # many contact points were tried
        self._room: Optional[int] = None
        self._contacts_tried = 0
        self.max_rotations = max(args.max_rotations, 1)
        self.friction = args.friction
        # How far the approach may be off straight down (the scene's -z, into the table), degrees
        self.max_tilt = float(getattr(args, "max_tilt", MAX_TILT_ANY))
        # Contact normals averaged over this radius [mm] (smooth_normals); 0: the face normals
        self.normal_radius = float(getattr(args, "normal_radius", 0.0))
        # How the second contact is found (CONTACT_CHOICES)
        self.contact_point = getattr(args, "contact_point", CONTACT_SAMPLED)
        # Fingertip grasps (--fingertip_grip, mm -> m): how deep inside the fingers, from their
        # tips, the contacts must stay when a grasp is moved back from the table; 0: none
        self.fingertip_grip = float(getattr(args, "fingertip_grip", 0.0)) / 1000
        # How far the fingertips reach beyond the grasp point along the approach (the mesh's z,
        # untransformed here): 6.75 mm for the Hand-E, 9.81 mm for the Franka
        self.tip_reach = (float(self.gripper.marker.vertices[:, 2].max())
                          - (self.gripper.gripper_total_length - self.gripper.marker_radius))
        # Where first contacts are looked for (SEARCH_CHOICES), and after how many contact pairs
        # without a single grasp an object is given up (0: never)
        self.contact_search = getattr(args, "contact_search", SEARCH_FOCUSED)
        self.max_misses = getattr(args, "max_misses", DEFAULT_MAX_MISSES)
        # The steepest closing direction a grasp within max_tilt can have, as the sine of its angle
        # to the table: the approach is perpendicular to it
        self.max_steepness = float(np.sin(np.radians(min(self.max_tilt, 90.0))))
        # The middle between the contacts of a grasp lies above this [m] (_lowest_center)
        self.lowest_center = self._lowest_center()
        # The gripper's outermost points, for its distance to the table, and its check against
        # the objects
        self._gripper_hull = np.asarray(self.gripper.marker.convex_hull.vertices)
        self._gripper_clearance = GripperClearance(self.gripper.marker, scene, MIN_CLEARANCE)
        # Of the object being sampled: how many of its grasps are fingertip grasps, how many
        # contact pairs gave none, and why its sampling ended early
        self._fingertip_grasps = 0
        self._misses = 0
        self._ended = ""
        self._face_tree = None      # (mesh, cKDTree of its face centres) for smooth_normals
        self.visualize_single = args.visualize_single
        self.visualize_all = args.visualize_all

        root, _ = os.path.split(scene_path_yml)
        self.storage_path = root
        self.scene_path_yml = scene_path_yml

        if self.num_contacts > self.num_points:
            raise ValueError("num_points must be greater than or equal to num_contacts.")
        if self.max_grasps < 0:
            raise ValueError("max_grasps must not be negative (0: all grasps).")
        if not 0 <= self.max_tilt <= MAX_TILT_ANY:
            raise ValueError(f"max_tilt must be between 0 and {MAX_TILT_ANY:g} degrees.")
        if self.normal_radius < 0:
            raise ValueError("normal_radius must not be negative.")
        if self.fingertip_grip < 0:
            raise ValueError("fingertip_grip must not be negative (0: no fingertip grasps).")
        if self.contact_point not in CONTACT_CHOICES:
            raise ValueError(f"contact_point must be one of {', '.join(CONTACT_CHOICES)}.")
        if self.contact_search not in SEARCH_CHOICES:
            raise ValueError(f"contact_search must be one of {', '.join(SEARCH_CHOICES)}.")
        if self.max_misses < 0:
            raise ValueError("max_misses must not be negative (0: never give up).")
        if self.contact_search == SEARCH_FOCUSED:
            self.contact_point = CONTACT_EXACT      # its rays give the exact point anyway

    def sample(self) -> List[List[np.ndarray]]:
        """
        Samples grasps for all objects in the scene.

        Returns:
            List of grasp transformations per object.
        """
        start = time.perf_counter()
        grasps = []

        for obj_idx, obj in enumerate(self.scene.objects):
            grasps_obj = self._sample_object(obj, obj_idx)
            ended = f" ({self._ended})" if self._ended else ""
            tips = f", {self._fingertip_grasps} of them fingertip grasps" if self._fingertip_grasps else ""
            logger.info(f"{len(grasps_obj)} grasps for object '{obj.name}'{tips}{ended}")
            print(f"{len(grasps_obj)} grasps for object '{obj.name}'{tips}{ended}")
            grasps.append(grasps_obj)

        elapsed = time.perf_counter() - start
        n_grasps = sum(len(g) for g in grasps)
        logger.info(f"{n_grasps} grasps were sampled in {elapsed:.3f} s.")
        print(f"{n_grasps} grasps were sampled in {elapsed:.3f} s.")

        self._save_dataset(grasps)

        if self.visualize_all:
            self._visualize_all_grasps(grasps)

        return grasps

    def _sample_object(self, obj, obj_idx: int) -> List[np.ndarray]:
        """
        Samples grasps for a single object: num_contacts surface points in random order as first
        contact - until max_grasps grasps are found (0: all of them tried), or max_misses contact
        pairs gave not a single one. The contact points being drawn at random, the first ones
        spread over the whole object as well; a pair's rotations are taken only as far as there
        is room (_room), so no grasp is found - nor shown live in the web GUI - that is not kept.

        Args:
            obj: The object to grasp.
            obj_idx: Index of the current object in the scene.

        Returns:
            List of valid grasp transformations.
        """
        self._contacts_tried = self._fingertip_grasps = self._misses = 0
        self._ended = ""
        grasps_obj = []

        top, table = float(obj.mesh.bounds[1][2]), self.scene.table_height
        if top <= self.lowest_center:
            self._ended = ("below the table" if top <= table else
                           f"too low: its top is {(top - table) * 1000:.1f} mm above the table, "
                           f"a grasp needs {(self.lowest_center - table) * 1000:.1f} mm")
            return grasps_obj

        focused = self.contact_search == SEARCH_FOCUSED
        pairs = self._focused_pairs(obj.mesh) if focused else self._surface_pairs(obj.mesh)
        for p1, p2, n1, n2, axis in pairs:
            # How many grasps there is still room for (None: no limit)
            self._room = self.max_grasps - len(grasps_obj) if self.max_grasps else None
            grasps_obj.extend(self._evaluate_grasp_candidate(p1, p2, n1, n2, obj_idx, axis))
            if self.max_grasps and len(grasps_obj) >= self.max_grasps:
                self._ended = (f"max_grasps reached after {self._contacts_tried} of "
                               f"{self.num_contacts} contact points")
                break
            if self.max_misses and not grasps_obj and self._misses >= self.max_misses:
                self._ended = f"given up after {self._misses} contact pairs without a grasp"
                break

        if not grasps_obj and not self._ended:
            self._ended = (f"no room for the gripper at any of {self._misses} contact pairs" if self._misses else
                           "no contact pair the gripper could hold")
        self._room = None
        return grasps_obj

    def _lowest_center(self) -> float:
        """How high [m] the middle between a grasp's contacts must lie at least, for the fingertips
        to clear the table with the contacts still fingertip_grip inside the fingers - whatever
        the rotation, so leaving out lower ones loses no grasp."""
        if self.max_tilt >= 90:
            return self.scene.table_height
        below_center = self.tip_reach
        if self.fingertip_grip > 0:
            below_center = min(self.fingertip_grip, self.tip_reach)
        # A tilted finger reaches less far down; 0.1 mm for rounding
        return (self.scene.table_height + MIN_CLEARANCE
                + below_center * float(np.cos(np.radians(self.max_tilt))) - 1e-4)

    def _surface_pairs(self, mesh: trimesh.Trimesh) -> Iterator[tuple]:
        """
        contact_search "surface": first contacts from anywhere on the object, each with the second
        one opposite it along its normal.

        Yields:
            (p1, p2, n1, n2, axis): the contact points, the normals there and the closing axis.
        """
        points, face_index = sample_surface(mesh, self.num_points)
        # The scene is in metres, the radius in mm
        normals = smooth_normals(mesh, points, face_index, self.normal_radius / 1000, self._tree(mesh))
        sampled_idx = np.random.choice(self.num_points, self.num_contacts, replace=False)

        for i in range(self.num_contacts):
            self._contacts_tried = i + 1
            p1 = points[sampled_idx[i]]
            n1 = normals[sampled_idx[i]]
            # No approach within max_tilt is perpendicular to it (_within_tilt would be empty)
            if self.max_tilt < 90 and abs(n1[2]) > self.max_steepness + 1e-6:
                continue
            p2, n2 = self._find_second_contact_point(mesh, points, normals, p1, n1)
            if p2 is not None:
                yield p1, p2, n1, n2, n1

    def _focused_pairs(self, mesh: trimesh.Trimesh) -> Iterator[tuple]:
        """
        contact_search "focused": first contacts only from the faces a grasp within max_tilt can
        start from, each with the second one where the closing axis last leaves the object.

        Yields:
            As _surface_pairs.
        """
        if self.normal_radius > 0:
            # Averaged normals are only known at the points drawn: num_points of them, and of
            # those that can be used the first num_contacts
            points, face_index = sample_surface(mesh, self.num_points)
        else:
            usable = self._closing_axes(mesh.face_normals)[1]
            weights = mesh.area_faces * usable
            if weights.sum() <= 0:
                self._ended = f"no side a grasp within {self.max_tilt:g} degrees of straight down could hold"
                return
            points, face_index = sample_surface(mesh, self.num_contacts, face_weight=weights)
        tree = self._tree(mesh)
        normals = smooth_normals(mesh, points, face_index, self.normal_radius / 1000, tree)
        axes, usable = self._closing_axes(normals)
        points, normals, axes = (a[usable][:self.num_contacts] for a in (points, normals, axes))

        for start in range(0, len(points), RAY_BATCH):
            batch = slice(start, start + RAY_BATCH)
            p1, n1, axis = points[batch], normals[batch], axes[batch]
            faces, rays, hits = mesh.ray.intersects_id(
                ray_origins=p1, ray_directions=-axis, multiple_hits=True, return_locations=True, max_hits=1000,
            )
            if len(rays) == 0:
                self._contacts_tried = start + len(p1)
                continue
            # Of each ray the farthest hit
            widths = np.linalg.norm(hits - p1[rays], axis=1)
            order = np.lexsort((-widths, rays))
            rays, first = np.unique(rays[order], return_index=True)
            far = order[first]
            fits = (widths[far] >= MIN_CONTACT_WIDTH) & (widths[far] < self.gripper.width)
            rays, far = rays[fits], far[fits]
            if len(rays):
                n2 = smooth_normals(mesh, hits[far], faces[far], self.normal_radius / 1000, tree)
                for ray, hit, normal in zip(rays, hits[far], n2):
                    self._contacts_tried = start + int(ray) + 1
                    yield p1[ray], hit, n1[ray], normal, axis[ray]
            self._contacts_tried = start + len(p1)

    def _closing_axes(self, normals: np.ndarray) -> tuple:
        """
        Along which axis the gripper closes on a surface with these normals: the normal itself,
        or where that is too steep for an approach within max_tilt, the direction below it that is
        not (LEVEL_SHARE) - usable while friction holds the finger there, the axis inside the
        friction cone about the normal.

        Returns:
            (axes, usable): the unit axes (n, 3), and which of them can give a grasp.
        """
        axes = normals.copy()
        if self.max_tilt >= 90:
            return axes, np.ones(len(normals), dtype=bool)
        level = np.linalg.norm(normals[:, :2], axis=1)
        has_side = level > 1e-6
        steep = has_side & (np.abs(normals[:, 2]) > self.max_steepness)
        z = np.sign(normals[steep, 2]) * self.max_steepness * LEVEL_SHARE
        axes[steep, :2] = normals[steep, :2] / level[steep, None] * np.sqrt(1 - z ** 2)[:, None]
        axes[steep, 2] = z
        holds = np.einsum('ij,ij->i', axes, normals) > np.cos(np.arctan(self.friction))
        return axes, has_side & holds

    def _find_second_contact_point(
        self,
        mesh: trimesh.Trimesh,
        points: np.ndarray,
        normals: np.ndarray,
        p1: np.ndarray,
        n1: np.ndarray,
    ) -> tuple:
        """
        Finds the second contact point based on a ray cast along the inward normal: where it last
        leaves the object - with contact_point "sampled" the drawn surface point nearest to that.

        Returns:
            (p2, n2) or (None, None) if no intersection was found.
        """
        if getattr(self, "contact_point", CONTACT_SAMPLED) == CONTACT_EXACT:
            return self._exact_second_contact(mesh, p1, n1)

        intersections = self._calculate_intersection(mesh, p1, n1)
        if len(intersections) == 0:
            return None, None

        # Furthest intersection point from p1
        idx_max = np.linalg.norm(intersections - p1, axis=1).argmax()

        # Closest surface point to the intersection
        diff = points - intersections[idx_max]
        idx_min = np.sqrt(np.einsum('...i,...i', diff, diff)).argmin()

        p2 = points[idx_min]
        n2 = normals[idx_min]
        return p2, n2

    def _exact_second_contact(self, mesh: trimesh.Trimesh, p1: np.ndarray, n1: np.ndarray) -> tuple:
        """Where the ray along -n1 last leaves the object, and the normal there (averaged as the
        first contact's, normal_radius) - or (None, None) where that is closer than
        MIN_CONTACT_WIDTH: only the doubled skin of a scan behind p1."""
        faces, _, locations = mesh.ray.intersects_id(
            ray_origins=[p1], ray_directions=[-n1], multiple_hits=True, return_locations=True, max_hits=1000,
        )
        if len(locations) == 0:
            return None, None
        distances = np.linalg.norm(locations - p1, axis=1)
        far = int(distances.argmax())
        if distances[far] < MIN_CONTACT_WIDTH:
            return None, None
        n2 = smooth_normals(mesh, locations[far][None], faces[far:far + 1],
                            getattr(self, "normal_radius", 0.0) / 1000, self._tree(mesh))[0]
        return locations[far], n2

    def _tree(self, mesh: trimesh.Trimesh) -> Optional[cKDTree]:
        """The cKDTree of the mesh's face centres smooth_normals needs - built once per object,
        and only with a normal_radius."""
        if getattr(self, "normal_radius", 0.0) <= 0:
            return None
        cached = getattr(self, "_face_tree", None)
        if cached is None or cached[0] is not mesh:
            cached = (mesh, cKDTree(mesh.triangles_center))
            self._face_tree = cached
        return cached[1]

    def _evaluate_grasp_candidate(
        self,
        p1: np.ndarray,
        p2: np.ndarray,
        n1: np.ndarray,
        n2: np.ndarray,
        obj_idx: int,
        axis: Optional[np.ndarray] = None,
    ) -> List[np.ndarray]:
        """
        Evaluates a grasp candidate and returns valid transformations.

        Args:
            p1, p2: Contact points.
            n1, n2: Normals at the contact points.
            obj_idx: Index of the current object.
            axis: The axis the gripper closes along (None: n1).

        Returns:
            List of valid grasp transformations.
        """
        distance = np.linalg.norm(p1 - p2)
        if distance == 0 or distance >= self.gripper.width:
            return []

        if not self._is_antipodal(p1, p2, n1, n2):
            return []

        center = np.mean([p1, p2], axis=0)
        if center[2] <= self.lowest_center:
            return []

        grasps = self._try_rotations(p1, p2, n1, n2, center, obj_idx, n1 if axis is None else axis)
        if not grasps:
            self._misses += 1
        return grasps

    def _try_rotations(
        self,
        p1: np.ndarray,
        p2: np.ndarray,
        n1: np.ndarray,
        n2: np.ndarray,
        center: np.ndarray,
        obj_idx: int,
        axis: np.ndarray,
    ) -> List[np.ndarray]:
        """
        Tests different gripper rotations around the connecting line between contact points.

        Args:
            p1, p2: Contact points.
            n1, n2: Normals.
            center: TCP (Tool Center Point).
            obj_idx: Index of the current object.
            axis: The axis the gripper closes along, which the rotations turn about.

        Returns:
            List of valid grasp transformations.
        """
        results = []

        aligned, _ = trimesh.geometry.align_vectors(
            [0, 1, 0], axis, return_angle=True
        )
        aligned[:3, 3] = center

        # Rotations around the connecting line, on a grid of ROTATION_RESOLUTION steps (not
        # linspace to 2π: its last one would be the first again), spread over the allowed ones
        values = np.arange(ROTATION_RESOLUTION) * (2 * np.pi / ROTATION_RESOLUTION)
        if self.max_tilt < MAX_TILT_ANY:
            values = self._within_tilt(values, axis, aligned[:3, 2])
            if len(values) == 0:
                return results
        angles = self._spread(values)

        # The object's max_grasps: only as many as there is still room for (_sample_object)
        room = getattr(self, "_room", None)
        for rot_angle in angles:
            if room is not None and len(results) >= room:
                break
            grasp = self._test_single_rotation(
                rot_angle, n1, n2, center, p1, p2, aligned, obj_idx, axis
            )
            if grasp is not None:
                results.append(grasp)

        return results

    def _spread(self, allowed: np.ndarray) -> np.ndarray:
        """
        max_rotations of the `allowed` rotation angles, spread over them: the arc they make split
        into max_rotations equal parts and a random angle of each - random picks of the whole arc
        would often bunch up (of 4 on a half circle two are within 10° more often than not), and
        the grasps of a contact pair would look alike. In random order, so that a pair cut short
        by max_grasps (_room) does not always get the arc's first part.

        Args:
            allowed: Rotation angles (radians), ascending on the grid - those within max_tilt make
                     one arc, which may run across 0.

        Returns:
            The angles to try.
        """
        n = min(self.max_rotations, len(allowed))
        # Along the arc: from the angle after the widest gap between neighbours (the full circle
        # has none wider than the grid's: it starts anywhere)
        gaps = np.diff(np.append(allowed, allowed[0] + 2 * np.pi))
        ordered = np.roll(allowed, -((int(np.argmax(gaps)) + 1) % len(allowed)))
        if len(ordered) == ROTATION_RESOLUTION:
            # The full circle: its parts begin at a random angle, not always at the same one
            ordered = np.roll(ordered, -np.random.randint(len(ordered)))
        return np.random.permutation([np.random.choice(part) for part in np.array_split(ordered, n)])

    def _within_tilt(self, angles: np.ndarray, axis: np.ndarray, approach: np.ndarray) -> np.ndarray:
        """
        The rotations around the closing axis whose approach is at most max_tilt off straight down.

        Args:
            angles: Rotation angles around the axis (radians), as _test_single_rotation takes them.
            axis: The axis the gripper closes along - the rotations turn about it.
            approach: The approach before any rotation (perpendicular to the axis).

        Returns:
            The angles within max_tilt.
        """
        # Turning by a about the axis takes the approach to approach·cos(a) + (axis × approach)·sin(a);
        # its angle to straight down (0, 0, -1) follows from its z alone.
        side = np.cross(axis, approach)
        approach_z = np.cos(angles) * approach[2] + np.sin(angles) * side[2]
        return angles[-approach_z >= np.cos(np.radians(self.max_tilt)) - 1e-9]

    def _test_single_rotation(
        self,
        rot_angle: float,
        n1: np.ndarray,
        n2: np.ndarray,
        center: np.ndarray,
        p1: np.ndarray,
        p2: np.ndarray,
        aligned: np.ndarray,
        obj_idx: int,
        axis: np.ndarray,
    ) -> Optional[np.ndarray]:
        """
        Tests a single rotation and returns the transformation if valid.

        Args:
            rot_angle: Rotation angle around the closing axis.
            n1, n2: Normals.
            center: TCP.
            p1, p2: Contact points.
            aligned: The gripper at the center, its closing direction along the axis.
            obj_idx: Index of the current object.
            axis: The axis the gripper closes along.

        Returns:
            Grasp transformation (shape: (1, 2, 4, 4)) or None.
        """
        r = np.dot(trimesh.transformations.rotation_matrix(rot_angle, axis, center), aligned)
        rotation, approach_vector = r[:3, :3], r[:3, 2].copy()
        # Where the gripper's own frame lies for its grasp point to be at the center
        base = r[:3, 3] + (-self.gripper.gripper_total_length + self.gripper.marker_radius) * approach_vector

        # Too close to the table: moved back along the approach (a fingertip grasp), or not a
        # grasp at all - then without the check against the objects
        lift = self._lift_off_table(rotation, base)
        if lift is None or not self._gripper_clearance.is_clear(rotation, base - lift * approach_vector):
            return None

        # The grasp pose is the TCP's: moved back with the gripper, the contacts nearer the tips
        r[:3, 3] = center - lift * approach_vector
        if lift:
            self._fingertip_grasps += 1

        t_all = np.zeros((1, 2, 4, 4))
        t_all[0, 0] = r
        t_all[0, 1] = np.dot(trimesh.transformations.rotation_matrix(np.pi, approach_vector, center), r)

        if self.visualize_single:
            placed = r.copy()
            placed[:3, 3] = base - lift * approach_vector
            self._visualize_single_grasp(center, p1, p2, n1, n2, obj_idx, placed)
        return t_all

    def _lift_off_table(self, rotation: np.ndarray, position: np.ndarray) -> Optional[float]:
        """
        How far the gripper placed at (rotation, position), the grasp point at the contacts, must
        move back along its approach to stay MIN_CLEARANCE off the table [m]: 0 where it does
        already. Otherwise a fingertip grasp (fingertip_grip): the gripper rigid, its lowest point
        rises by cos(tilt) of the way back, so the way follows at once from what is missing - no
        trying step by step. The contacts then sit that much nearer the fingertips; at least
        fingertip_grip inside the fingers they must stay, so that the fingers close on the object
        and not on the air below it.

        The table is taken as unbounded, from the gripper's lowest point. Scene.plane is only a
        plate 1.5 mm thick over 1.5 times the scene's extent: measured against that, a gripper
        reaching past its edge dipped under it, down to 85 mm below the table top - impossible at
        the real table GraspSim has (2026-12-03).

        Returns:
            The way back [m] - or None where there is no grasp: fingertip grasps off, an
            approach that does not point down (going back would not lift the gripper), or the
            contacts would end up less than fingertip_grip inside the fingers.
        """
        lowest = float((self._gripper_hull @ rotation[2]).min() + position[2])
        deficit = self.scene.table_height + MIN_CLEARANCE - lowest
        if deficit <= 0:
            return 0.0
        down = -float(rotation[2, 2])
        if self.fingertip_grip <= 0 or down < 1e-6:
            return None
        lift = deficit / down + LIFT_MARGIN
        if lift > self.tip_reach - self.fingertip_grip:
            return None
        return lift

    def _visualize_single_grasp(
        self,
        center: np.ndarray,
        p1: np.ndarray,
        p2: np.ndarray,
        n1: np.ndarray,
        n2: np.ndarray,
        obj_idx: int,
        placed: np.ndarray,
    ) -> None:
        """
        Visualizes a single grasp with contact points and normals.

        Args:
            center: TCP.
            p1, p2: Contact points.
            n1, n2: Normals.
            obj_idx: Index of the current object (parent_id).
            placed: Where the gripper's own frame lies.
        """
        marker = self.gripper.marker.copy()
        marker.apply_transform(placed)
        self.scene.add(marker, obj_idx)
        self.scene.add(trimesh.PointCloud([center]), obj_idx)
        self.scene.add(trimesh.load_path([p1, p1 + 0.01 * n1]), obj_idx)
        self.scene.add(trimesh.load_path([p2, p2 + 0.01 * n2]), obj_idx)

        self.scene.show()

        self.scene.delete(obj_idx)

    def _is_antipodal(
        self,
        p1: np.ndarray,
        p2: np.ndarray,
        n1: np.ndarray,
        n2: np.ndarray,
    ) -> bool:
        """
        Checks the antipodal condition based on the friction coefficient.

        Reference: https://ieeexplore.ieee.org/stamp/stamp.jsp?tp=&arnumber=246063
        """
        cf = np.cos(np.arctan(self.friction))

        p_unit_12 = self._normalize(p1 - p2)
        if np.dot(n1, p_unit_12) <= cf:
            return False

        p_unit_21 = self._normalize(p2 - p1)
        if np.dot(n2, p_unit_21) <= cf:
            return False

        return True

    def _calculate_intersection(
        self,
        mesh: trimesh.Trimesh,
        p1: np.ndarray,
        n1: np.ndarray,
    ) -> np.ndarray:
        """
        Computes intersections of a ray along -n1 with the mesh.

        Returns:
            Array of intersection points.
        """
        _, _, intersections = mesh.ray.intersects_id(
            ray_origins=[p1],
            ray_directions=[-n1],
            multiple_hits=True,
            return_locations=True,
            max_hits=1000,
        )
        return intersections

    @staticmethod
    def _normalize(v: np.ndarray) -> np.ndarray:
        """Normalizes a vector. Returns zero vector if norm is 0."""
        norm = np.linalg.norm(v)
        if norm == 0:
            return v
        return v / norm

    def _visualize_all_grasps(self, grasps: List[List[np.ndarray]]) -> None:
        """Visualizes a limited number of grasps per object."""
        for obj_idx, grasps_obj in enumerate(grasps):
            for t_all in grasps_obj[:VISUALIZATION_GRASPS]:
                t = t_all[0, 1]

                self.gripper_custom.transform(t)

                approach_vector = t[:3, 2]
                translation = np.eye(4)
                offset = (-self.gripper_custom.gripper_total_length + self.gripper_custom.marker_radius) * approach_vector
                translation[:3, 3] = offset
                self.gripper_custom.transform(translation)

                self.scene.add(self.gripper_custom.marker.copy(), obj_idx)

                # Reset gripper to initial position
                total_t = np.dot(translation, t)
                t_inv = trimesh.transformations.inverse_matrix(total_t)
                self.gripper_custom.transform(t_inv)

        self.scene.show()

    def _save_dataset(self, grasps: List[List[np.ndarray]]) -> None:
        """
        Saves the grasps as an HDF5 file - the gripper's (grasp_filename: its variant's with longer
        fingers), with the gripper as an attribute - and, for the Franka, its path into the YAML
        configuration (grasp_path). The Hand-E's files are found beside the scene.yaml.

        Args:
            grasps: List of grasp transformations per object.
        """
        grasp_path = os.path.join(self.storage_path, grasp_filename(self.gripper_kind))

        with h5py.File(grasp_path, 'w') as f:
            f.attrs["gripper"] = self.gripper_kind
            f.attrs["gripper_width"] = self.gripper.width
            # [mm], graspsim/fingers.py
            f.attrs["finger_extension"] = self.gripper.finger_extension
            f.attrs["max_tilt"] = self.max_tilt
            # main.py --num_contacts, --max_rotations, --max_grasps (0: all kept)
            f.attrs["num_contacts"] = self.num_contacts
            f.attrs["max_rotations"] = self.max_rotations
            f.attrs["max_grasps"] = self.max_grasps
            # main.py --normal_radius [mm]: contact normals averaged over it (0: face normals)
            f.attrs["normal_radius"] = self.normal_radius
            # main.py --contact_point: how the second contact was found
            f.attrs["contact_point"] = self.contact_point
            # main.py --contact_search and --max_misses: where first contacts were looked for, and
            # after how many pairs without a grasp an object was given up (0: never)
            f.attrs["contact_search"] = self.contact_search
            f.attrs["max_misses"] = self.max_misses
            # [m] in the scene's frame: the table the grasps stay clear of (Scene.table_height)
            f.attrs["table_height"] = self.scene.table_height
            # main.py --fingertip_grip [mm]: grasps moved back from the table, the contacts at
            # least that deep inside the fingers (0: none)
            f.attrs["fingertip_grip"] = self.fingertip_grip * 1000
            # main.py --mesh_detail: "simplified" where any object was sampled on its simplified
            # copy (mesh_detail.py), those objects' names with it
            f.attrs["mesh_detail"] = "simplified" if self.scene.simplified else "full"
            if self.scene.simplified:
                f.attrs["simplified_objects"] = np.array(self.scene.simplified, dtype=h5py.string_dtype())
            for i, grasps_obj in enumerate(grasps):
                if len(grasps_obj) == 0:
                    t_all = np.zeros((0, 2, 4, 4))
                else:
                    t_all = np.concatenate(grasps_obj, axis=0)
                logger.info(f"Object '{self.scene.objects[i].name}': shape {t_all.shape}")
                print(f"Object '{self.scene.objects[i].name}': shape {t_all.shape}")
                f.create_dataset(self.scene.objects[i].name, data=t_all)

        # Update YAML configuration - grasp_path is the Franka's
        if self.gripper_kind == DEFAULT_GRIPPER:
            with open(self.scene_path_yml, 'r') as yaml_file:
                config = yaml.load(yaml_file, Loader=yaml.Loader)

            config['grasp_path'] = grasp_path

            with open(self.scene_path_yml, 'w') as yaml_file:
                yaml.dump(config, yaml_file, default_flow_style=None, Dumper=yaml.Dumper)

        logger.info("Dataset was saved successfully.")
        print("Dataset was saved successfully.")