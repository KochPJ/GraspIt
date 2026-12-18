"""A scene's best grasps in the UR controller's coordinates (its pendant's "Base"), from graspsim's
results and the registration of the real objects.

The grasp poses are the sampler's (the grasps file graspsim tested): the TCP's pose at the grasp in
the scene.yaml's frame. The TCP is tool0 moved along its z by the setup's tcp_offset (Hand-E: 0.145 m,
with longer fingers more), y the direction the fingers close, z the approach. They go to the real
robot through each object, not through the simulated robot:

    T_base_grasp = Trans(-T_center) . T_pre . T_sim^-1 . T_grasp_sim

- T_sim: the object's pose in the scene (scene.yaml), T_grasp_sim the grasp there; T_sim^-1 . T_grasp
  is the grasp in the object's own frame.
- T_pre: the object as registered on the real table, T_center the registration's centre; both from
  registration_poses.yaml next to the scene.yaml. Trans(-T_center) . T_pre is the object in the
  controller's Base frame (checked on the real UR5e against its pendant). T_center is a pure
  translation (its quaternion must be the identity); the objects' quaternions are w, x, y, z in spite
  of their key quat_xyzw (only that reading puts every object onto the table).

Each grasp comes as p[x, y, z, rx, ry, rz] - metres and an axis-angle rotation vector in radians, as
URScript and the pendant take poses - for the TCP (the pendant's TCP set to tcp_offset) and for the
flange (TCP zero). The TCP poses are the grasp points themselves; only the flange poses depend on how
far the TCP is from the flange - the setup's tcp_offset, or the real robot's (tcp_z: e.g. with a
coupling the simulation does not have, flange to fingertip measured less 6.75 mm for the Hand-E's
standard fingers). For comparison also as the simulated robot stood (the setup's placement): the
difference is what the registration corrects.

Height from the simulation (sim_height_mm): the registration puts the objects a few millimetres too
low. On 2026-12-15 the fused depth clouds had the table 5-6 mm under the robot's base plane, since
the flange camera's depth reads too far, and in the simulation the objects fell a median 4.8 of
the 10 mm they are dropped from. With it, each grasp's z is its height above the table in the
simulation, where the object lies on the table, plus sim_height_mm, with the real table taken as
the robot's base plane (the robot stands on it). x, y and the rotation stay the registration's.
The extra 2 mm used there is for the real fingertips: with the gripper upright and the tips on the
table, the pendant showed TCP z 8.8 mm at TCP 151.8 mm, against 6.75 mm in the simulation.

Standard library, numpy and h5py - Isaac Sim's Python as the API runs it, which has no YAML: the
two YAML files are read by a small reader of their plain block style.
"""

from __future__ import annotations

import csv
import io
import json
import math
import os
import re
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

import grasp_results
import scene_list

REGISTRATION_FILE = "registration_poses.yaml"
DEFAULT_TCP_OFFSET = (0.0, 0.0, 0.145)
# A scene pose further than this from the registration's T_sim gets a warning
POSE_TOLERANCE_MM = 1.0
POSE_TOLERANCE_DEG = 0.5


# ---- a reader for the plain YAML of scene.yaml and registration_poses.yaml ----------------------

def _scalar(text: str) -> Any:
    text = text.strip()
    if text in ("", "~", "null", "None"):
        return None
    if text in ("true", "True"):
        return True
    if text in ("false", "False"):
        return False
    if len(text) >= 2 and text[0] == text[-1] and text[0] in "'\"":
        return text[1:-1]
    if text.startswith("[") and text.endswith("]"):
        inner = text[1:-1].strip()
        return [_scalar(part) for part in inner.split(",")] if inner else []
    try:
        return int(text)
    except ValueError:
        pass
    try:
        return float(text)
    except ValueError:
        return text


def load_yaml(path: str) -> Any:
    """Mappings by indentation, `key: value`, flow lists `[a, b]` and block lists `- a` (indented or
    at the key's own indentation, as PyYAML writes them). Lines starting with # are left out."""
    lines = []
    with open(path) as f:
        for raw in f:
            stripped = raw.strip()
            if not stripped or stripped.startswith("#") or stripped in ("---", "..."):
                continue
            lines.append((len(raw) - len(raw.lstrip(" ")), stripped))

    def block(i: int, indent: int) -> Tuple[Any, int]:
        if lines[i][1].startswith("- ") or lines[i][1] == "-":
            items = []
            while i < len(lines) and lines[i][0] == indent and (lines[i][1].startswith("- ") or lines[i][1] == "-"):
                items.append(_scalar(lines[i][1][1:]))
                i += 1
            return items, i
        mapping = {}
        while i < len(lines) and lines[i][0] == indent and not lines[i][1].startswith("- "):
            key, _, rest = lines[i][1].partition(":")
            key = key.strip().strip("'\"")
            i += 1
            if rest.strip():
                mapping[key] = _scalar(rest)
            elif i < len(lines) and (lines[i][0] > indent or (lines[i][0] == indent and lines[i][1].startswith("- "))):
                mapping[key], i = block(i, lines[i][0])
            else:
                mapping[key] = None
        return mapping, i

    if not lines:
        return {}
    value, _ = block(0, lines[0][0])
    return value


# ---- poses --------------------------------------------------------------------------------------

def _matrix(position, quat_wxyz) -> np.ndarray:
    w, x, y, z = (float(v) for v in quat_wxyz)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n == 0:
        raise ValueError("Quaternion der Länge 0")
    w, x, y, z = w / n, x / n, y / n, z / n
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [float(v) for v in position]
    return m


def _rotvec(rotation: np.ndarray) -> np.ndarray:
    """The rotation as an axis-angle vector [rad], as UR poses have it."""
    cos = max(-1.0, min(1.0, (np.trace(rotation) - 1) / 2))
    angle = math.acos(cos)
    if angle < 1e-9:
        return np.zeros(3)
    if math.pi - angle < 1e-6:
        # Near 180°: the axis from the matrix's diagonal
        axis = np.sqrt(np.maximum((np.diag(rotation) + 1) / 2, 0))
        i = int(np.argmax(axis))
        for j in range(3):
            if j != i:
                axis[j] = math.copysign(axis[j], rotation[i, j] + rotation[j, i])
        return axis / np.linalg.norm(axis) * angle
    axis = np.array([rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
                     rotation[1, 0] - rotation[0, 1]]) / (2 * math.sin(angle))
    return axis * angle


def _ur_pose(m: np.ndarray) -> List[float]:
    return [round(float(v), 6) for v in (*m[:3, 3], *_rotvec(m[:3, :3]))]


def _p(pose: List[float]) -> str:
    return "p[" + ", ".join(f"{v:.6f}" for v in pose) + "]"


def _difference(a: np.ndarray, b: np.ndarray) -> Tuple[float, float]:
    """Distance [mm] and angle [deg] between two poses."""
    d = float(np.linalg.norm(a[:3, 3] - b[:3, 3])) * 1000
    cos = max(-1.0, min(1.0, (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2))
    return d, math.degrees(math.acos(cos))


def _rot_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    m = np.eye(4)
    m[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return m


# ---- the export ---------------------------------------------------------------------------------

def registration(scene_dir: str) -> Tuple[np.ndarray, Dict[str, dict]]:
    """Trans(-T_center), and the registration's entries by object name."""
    path = os.path.join(scene_dir, REGISTRATION_FILE)
    if not os.path.isfile(path):
        raise ValueError(f"Keine {REGISTRATION_FILE} neben der scene.yaml - ohne Registrierung der echten "
                         "Objekte keine Pendant-Koordinaten.")
    data = load_yaml(path)
    centre = data.get("T_center") if isinstance(data, dict) else None
    if not isinstance(centre, dict) or len(centre.get("translation") or []) != 3:
        raise ValueError(f"{REGISTRATION_FILE}: T_center fehlt oder hat keine translation.")
    quat = [float(v) for v in centre.get("quat_xyzw") or [0, 0, 0, 1]]
    if max(abs(v - e) for v, e in zip(quat, (0, 0, 0, 1))) > 1e-6:
        raise ValueError(f"{REGISTRATION_FILE}: T_center ist keine reine Verschiebung (quat {quat}) - "
                         "diese Umrechnung kennt nur die.")
    to_base = np.eye(4)
    to_base[:3, 3] = [-float(v) for v in centre["translation"]]
    return to_base, {k: v for k, v in data.items() if k != "T_center" and isinstance(v, dict)}


def sim_table_z(record: Optional[dict]) -> Optional[float]:
    """The table top's height in the scene.yaml's frame, as graspsim found it for the setup's robot
    (setup.json): the robot's base stands on it."""
    record = record or {}
    top = record.get("table_top")
    if isinstance(top, dict) and top.get("z") is not None:
        return float(top["z"])
    base = record.get("robot_base")
    return float(base[2]) if isinstance(base, list) and len(base) == 3 else None


def export(scene_file: str, results: grasp_results.Results, setup=None, per_object: int = 5,
           min_stage: Optional[int] = None, tcp_z: Optional[float] = None,
           sim_height_mm: Optional[float] = None) -> dict:
    """The best `per_object` grasps of each object that passed at least `min_stage` tests (all of
    its test set where None), best first (grasp_results.Grasp.rank_key: furthest, then least slip),
    in the controller's Base frame. `tcp_z` [m]: the pendant's TCP along the flange's z, where it is
    not the setup's. `sim_height_mm`: where given, each grasp's z is its height above the table in
    the simulation plus this many millimetres, in place of the registration's (see the module's
    docstring)."""
    import h5py

    scene_dir = os.path.dirname(scene_file)
    to_base, registered = registration(scene_dir)
    scene = load_yaml(scene_file)
    tests = results.test_set.names
    if min_stage is None:
        min_stage = len(tests)
    ranked = results.ranked(min_stage)
    trajectories = grasp_results.load_trajectories(results)
    idx_lists = trajectories.get("idx_lists") or []
    record = results.record or {}
    tcp_sim = [float(v) for v in (record.get("tcp_offset") or DEFAULT_TCP_OFFSET)]
    tcp = [tcp_sim[0], tcp_sim[1], float(tcp_z) if tcp_z is not None else tcp_sim[2]]
    tcp_turn = _rot_z(setup.gripper_yaw if setup is not None else 0.0)
    flange_from_tcp = np.linalg.inv(_translation(tcp) @ tcp_turn)
    # Where the simulated robot's Base was: base_link on the table turned by robot_yaw, the
    # controller's Base turned 180° further
    sim_base = None
    if setup is not None and record.get("robot_base"):
        sim_base = _translation(record["robot_base"]) @ _rot_z(setup.robot_yaw + 180.0)
    table_z = sim_table_z(record)
    if sim_height_mm is not None and table_z is None:
        raise ValueError("Höhe aus der Simulation: GraspSims Ergebnis nennt keine Tischhöhe - es braucht einen "
                         "Lauf mit Setup (setup.json mit table_top).")
    grasp_path = os.path.join(scene_dir, results.grasp_file)

    objects, warnings = [], []
    with h5py.File(grasp_path, "r") as grasps_file:
        for index, obj in enumerate(scene_list.scene_objects(scene_file)):
            entry = {"index": index, "name": obj.name, "grasps": []}
            objects.append(entry)
            reg = registered.get(obj.name)
            yaml_obj = next((v for k, v in scene.items() if isinstance(v, dict) and v.get("name") == obj.name
                             and "object" in k), None)
            if reg is None or "T_pre" not in reg:
                entry["problem"] = f"nicht in {REGISTRATION_FILE}"
                continue
            if yaml_obj is None:
                entry["problem"] = "Pose in der scene.yaml nicht gefunden"
                continue
            t_sim = _matrix(yaml_obj["position"], yaml_obj["orientation"])
            t_pre = _matrix(reg["T_pre"]["translation"], reg["T_pre"]["quat_xyzw"])
            if "T_sim" in reg:
                d, a = _difference(t_sim, _matrix(reg["T_sim"]["translation"], reg["T_sim"]["quat_xyzw"]))
                if d > POSE_TOLERANCE_MM or a > POSE_TOLERANCE_DEG:
                    warnings.append(f"{obj.name}: Pose in der Szene weicht {d:.1f} mm / {a:.1f}° vom T_sim der "
                                    "Registrierung ab - T_pre gehört zu dessen Lage")
            d, a = _difference(t_sim, t_pre)
            entry["registration_correction"] = {"mm": round(d, 1), "deg": round(a, 1)}
            object_to_base = to_base @ t_pre @ np.linalg.inv(t_sim)
            sampled = grasps_file[obj.name][()] if obj.name in grasps_file else None
            for rank, grasp in enumerate(ranked.get(index, [])[:per_object], start=1):
                try:
                    pose_index = int(idx_lists[index][grasp.trajectory])
                except (IndexError, TypeError, ValueError):
                    continue
                if sampled is None or pose_index // 2 >= len(sampled):
                    continue
                g_sim = np.asarray(sampled[pose_index // 2][pose_index % 2], dtype=float)
                g_base = object_to_base @ g_sim
                registered_z = float(g_base[2, 3])
                if sim_height_mm is not None:
                    g_base[2, 3] = float(g_sim[2, 3]) - table_z + sim_height_mm / 1000
                tcp_pose = _ur_pose(g_base)
                flange_pose = _ur_pose(g_base @ flange_from_tcp)
                item = {
                    "rank": rank,
                    "tests_passed": grasp.stage,
                    "slip_mm": round(grasp.slip_position * 1000, 2),
                    "slip_deg": round(grasp.slip_orientation, 2),
                    "closing_slip_mm": round(grasp.closing_position * 1000, 2),
                    "closing_slip_deg": round(grasp.closing_orientation, 2),
                    "trajectory": grasp.trajectory,
                    "grasp": pose_index // 2,
                    "pose_index": pose_index,
                    "tcp": tcp_pose,
                    "tcp_p": _p(tcp_pose),
                    "flange": flange_pose,
                    "flange_p": _p(flange_pose),
                }
                if sim_base is not None:
                    item["tcp_sim_robot"] = _ur_pose(np.linalg.inv(sim_base) @ g_sim)
                if sim_height_mm is not None:
                    # How far the height from the simulation lifts the registration's grasp
                    item["registered_z_mm"] = round(registered_z * 1000, 1)
                    item["lifted_mm"] = round((float(g_base[2, 3]) - registered_z) * 1000, 1)
                if grasp.pose is not None:
                    d, a = _difference(np.asarray(grasp.pose, dtype=float), g_sim)
                    item["sim_reached"] = {"mm": round(d, 1), "deg": round(a, 1)}
                entry["grasps"].append(item)

    return {
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "scene": scene_dir,
        "setup": setup.name if setup is not None else None,
        "dataset": results.dataset,
        "trajectories": results.trajectories,
        "grasp_file": results.grasp_file,
        "test_set": results.test_set.name,
        "tests": tests,
        "min_tests_passed": min_stage,
        # slip_mm/_deg: the largest in the tests passed, since the lift began ("lift") - or, in
        # datasets before 2026-12-03, since closing began, closing included ("close");
        # closing_slip_mm/_deg: while closing
        "slip_from": "lift" if results.slip_from_lift else "close",
        "per_object": per_object,
        "frame": "UR-Steuerung „Base“ (Pendant), aus der Registrierung",
        "units": "p[x, y, z, rx, ry, rz]: m und Rotationsvektor in rad",
        "chain": "T_base_grasp = Trans(-T_center) · T_pre · T_sim⁻¹ · T_grasp_sim",
        "t_center": [round(-float(v), 6) for v in to_base[:3, 3]],
        "tcp_offset": tcp,
        # The simulation's (the setup's), and whether tcp_offset was given instead
        "tcp_offset_sim": tcp_sim,
        "tcp_given": tcp_z is not None,
        "tcp_p": _p([*tcp, *_rotvec(tcp_turn[:3, :3])]),
        # None: the heights are the registration's; otherwise each grasp's height above the
        # simulation's table plus extra_mm (table_z: that table's top in the scene.yaml's frame)
        "height_from_sim": None if sim_height_mm is None else {
            "extra_mm": sim_height_mm, "table_z": round(table_z, 6)},
        "objects": objects,
        "warnings": warnings,
    }


def _translation(xyz) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = [float(v) for v in xyz]
    return m


def to_csv(data: dict) -> str:
    out = io.StringIO()
    writer = csv.writer(out, delimiter=";")
    writer.writerow(["objekt", "rang", "tests_bestanden", "schlupf_mm", "schlupf_grad", "griff", "trajektorie",
                     "tcp_x", "tcp_y", "tcp_z", "tcp_rx", "tcp_ry", "tcp_rz", "tcp_p", "flansch_p",
                     # Added last, the columns before keep their places
                     "schlupf_schliessen_mm", "schlupf_schliessen_grad",
                     # With the height from the simulation: the registration's z and the lift
                     "z_registrierung_mm", "angehoben_mm"])
    for obj in data["objects"]:
        for g in obj["grasps"]:
            writer.writerow([obj["name"], g["rank"], g["tests_passed"], g["slip_mm"], g["slip_deg"], g["grasp"],
                             g["trajectory"], *g["tcp"], g["tcp_p"], g["flange_p"],
                             g.get("closing_slip_mm"), g.get("closing_slip_deg"),
                             g.get("registered_z_mm"), g.get("lifted_mm")])
    return out.getvalue()


def file_names(results: grasp_results.Results) -> Tuple[str, str]:
    """pendant_<dataset stem>.json / .csv next to the dataset."""
    stem = re.sub(r"\.json$", "", results.dataset)
    return f"pendant_{stem}.json", f"pendant_{stem}.csv"


def write(results: grasp_results.Results, data: dict, owner: Optional[Tuple[int, int]] = None) -> List[str]:
    """Both files next to the dataset, written beside and renamed; `owner`: (uid, gid) they get."""
    written = []
    for name, text in zip(file_names(results), (json.dumps(data, indent=2, ensure_ascii=False) + "\n", to_csv(data))):
        path = os.path.join(results.directory, name)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            f.write(text)
        os.chmod(tmp, 0o664)
        if owner is not None:
            try:
                os.chown(tmp, *owner)
            except OSError:
                pass
        os.replace(tmp, path)
        written.append(path)
    return written
