import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import GeomPrim, RigidPrim
from isaacsim.core.simulation_manager import PhysxScene
from isaacsim.storage.native import get_assets_root_path
from isaacsim.core.experimental.utils.semantics import add_labels
import isaacsim.core.experimental.utils.bounds as bounds_utils
from isaacsim.core.experimental.utils.semantics import upgrade_prim_semantics_to_labels
from pxr import Sdf, UsdShade

from scene_sampler.mesh_utils import kill_bogus_opacity
from scene_sampler.pose import Pose

import json
import yaml
import os
from dataclasses import dataclass
from scipy.spatial.transform import Rotation as R
from shutil import move
from PIL import Image
import numpy as np
import matplotlib.pyplot as plt

@dataclass
class SceneUtils:
    @staticmethod
    def load_from_json(path):
        object_dict = {}

        with open(path, "r") as f:
            data = json.load(f) 

        
        objects = data["objects"]

        for key in objects:
            name = key
            mesh = os.path.join(f"/realassets_scaled/{name}/scaled_mesh.usd")
            pose = np.array(objects[key]["T_BO_final"]).reshape((4, 4))
            object_dict[name] = {}
            translation = pose[:3, 3]
            orientation = R.from_matrix(pose[:3, :3]).as_quat()
            object_pose = Pose(translation, orientation)
            object_dict[name]["path"] = mesh
            object_dict[name]["pose"] = object_pose
        return object_dict
    
    @staticmethod
    def load_from_yaml(path):
        object_dict = {}

        with open(path, "r") as f:
            data = yaml.safe_load(f)


    def center_scene(object_dict):
        points = []
        for key in object_dict:
            points.append(object_dict[key]["pose"].t[:2])
        centroid = np.array(points).mean(axis=0)
        return centroid
    
    def mod_params(cam_path, final_path):
        (w, h), (fx, fy, cx, cy), V_wc, meters_per_unit, cam_params = SceneUtils.load_cam(cam_path)
        cam_params["fx"] = fx
        cam_params["fy"] = fy
        cam_params["cx"] = cx
        cam_params["cy"] = cy
        cam_params["ViewTransformWorldCamera"] = [float(v) for v in V_wc.flatten()]
        with open(final_path, "w+") as f:
            json.dump(cam_params, f)


    def load_cam(cam_path):
        with open(cam_path, "r") as f:
            d = json.load(f)
        
        w, h = d["renderProductResolution"]
        P = np.array(d["cameraProjection"]).reshape(4, 4)
        V = np.array(d["cameraViewTransform"]).reshape(4, 4).T
        ang = np.deg2rad(180.0)
        Rx = np.array([[1, 0, 0, 0],
                       [0, np.cos(ang), -np.sin(ang), 0],
                       [0, np.sin(ang), np.cos(ang), 0],
                       [0, 0, 0, 1]], dtype=np.float64)
        V = Rx @ V

        fx, fy, cx, cy = SceneUtils.parse_intrinsics_from_projection(P, w, h)
        m_per_unit = float(d.get("metersPerSceneUnit", 1.0))

        return (w, h), (fx, fy, cx, cy), V, m_per_unit, d

    def parse_intrinsics_from_projection(P, w, h):
        fx = P[0, 0] * w/2
        fy = P[1, 1] * h/2
        cx = w/2
        cy = h/2
        return fx, fy, cx, cy


class Scene:
    def __init__(self, object_dict, scene_name):
        self.stage = stage_utils.get_current_stage()
        self.object_dict = object_dict

        self.physics_scene = PhysxScene("/World/PhysicsScene")
        self.physics_scene.set_gravity([0.0, 0.0, -9.81])
        self.ground_plane = stage_utils.add_reference_to_stage(
            usd_path = get_assets_root_path() + "/Isaac/Environments/Grid/default_environment.usd",
            path = "/World/ground"
        )
        self.geom_prims = {}
        self.pre_sim_poses = {}
        self.rigid_objects = {}
        self.sim_poses = {}
        self.scene_name = scene_name
        self.populate_scene()


    def populate_scene(self):
        table_prim = "/World/table"
        tables = ["Danny.usd", "Appleseed_CoffeeTable.usd", "EastRural_Table.usd", "Make.usd",
                  "Midtown.usd", "OakTableSmall.usd", "Roxana_CoffeeTable.usd", "Roxana_DiningTable.usd", "Willow.usd",
                  "table.usd"]
        choice = np.random.choice(tables)
        self.table_name = os.path.splitext(str(choice))[0]
        table = self.stage.DefinePrim(table_prim, "Xform")
        add_labels(table, labels="table", taxonomy="class")
        self.table_asset_path = f"/assets/{choice.rstrip(".usd")}/{choice}"
        geom_prim = GeomPrim(str(table.GetPath()),
                             scales=[0.01, 0.01, 0.01],
                             reset_xform_op_properties=True,
                             apply_collision_apis=True)
        geom_prim.set_collision_approximations(["convexHull"])
        ridgid_prim = RigidPrim(str(table.GetPath()))
        ridgid_prim.set_masses([1.0])
        table.GetReferences().AddReference(self.table_asset_path)
        table_aabb = bounds_utils.compute_aabb(str(table.GetPath()))
        table_size = table_aabb[3:] - table_aabb[:3]
        centroid = SceneUtils.center_scene(self.object_dict)
        self.offset = np.array([-centroid[0], -centroid[1], table_size[-1] + 0.01])
        r_center = R.from_matrix(np.eye(3)).as_quat()
        self.T_center = Pose(self.offset, r_center)   


        for key in self.object_dict:
            prim_path = "/World/" + key
            prim = self.stage.DefinePrim(prim_path, "Xform")
            asset_path = self.object_dict[key]["path"]
            prim.GetReferences().AddReference(asset_path)
            self.stage.Flatten()
            

            pose = self.T_center.compose(self.object_dict[key]["pose"])
            self.pre_sim_poses[key] = pose
            geom_prim = GeomPrim(str(prim.GetPath()),
                                apply_collision_apis=True,
                                translations=pose.t,
                                orientations=pose.rot.as_quat(),
                                scales=[0.001, 0.001, 0.001],
                                reset_xform_op_properties=True)
            geom_prim.set_collision_approximations(["convexDecomposition"])
            rigid_prim = RigidPrim(str(prim.GetPath()))
            rigid_prim.set_masses([1.0])
            self.rigid_objects[key] = rigid_prim
            self.geom_prims[key] = geom_prim
            add_labels(prim, labels=key, taxonomy="class")
            upgrade_prim_semantics_to_labels(prim, include_descendants=True)
        kill_bogus_opacity(self.stage, "/World")

    def get_object_poses(self):
        for prim in self.geom_prims:
            pos, ori = self.geom_prims[prim].get_world_poses()
            T_sim = Pose(pos.flatten(), ori.flatten())
            self.sim_poses[prim] = T_sim
    
    def save_scene(self, outpath, args):
        ret = {}
        for prim in self.geom_prims:
            ret[prim] = {"T_sim" : {"translation" : None, "quat_xyzw": None},
                         "T_pre" : {"translation" : None, "quat_xyzw" : None},
                         "T_drift": {"translation" : None, "quat_xyzw": None}}
            # "table": the table drawn - the poses' height is this one's (read by GraspIt_web's registration.py)
            ret["T_center"] = {"translation" : self.T_center.t.tolist(), "quat_xyzw": self.T_center.rot.as_quat().tolist(),
                               "table": self.table_name}
            T_sim = self.sim_poses[prim]
            T_pre = self.pre_sim_poses[prim]
            T_drift = T_sim.relative_to(T_pre)

            ret[prim]["T_sim"]["translation"] = T_sim.t.tolist()
            ret[prim]["T_sim"]["quat_xyzw"] = T_sim.rot.as_quat().tolist()

            ret[prim]["T_pre"]["translation"] = T_pre.t.tolist()
            ret[prim]["T_pre"]["quat_xyzw"] = T_pre.rot.as_quat().tolist()

            ret[prim]["T_drift"]["translation"] = T_drift.t.tolist()
            ret[prim]["T_drift"]["quat_xyzw"] = T_drift.rot.as_quat().tolist()

        ret["table"] = {"scale": [0.01, 0.01, 0.01], "asset_path": self.table_asset_path}
        
        os.makedirs(outpath, exist_ok=True)
        with open(os.path.join(outpath, "scene.yaml"), "w+") as f:
            yaml.dump(ret, f)
        if not args.skip_images:
            for _ in range(512):
                number = f"{_:04d}"

                frame_path = os.path.join(outpath, f"frame_{_}")
                os.makedirs(frame_path, exist_ok=True)

                cam_params = "camera_params_{}.json".format(number)
                depth = "distance_to_image_plane_{}.npy".format(number)
                rgb = "rgb_{}.png".format(number)
                mask_labels = "semantic_segmentation_labels_{}.json".format(number)
                mask = "semantic_segmentation_{}.png".format(number)

                move(os.path.join(outpath, rgb), os.path.join(frame_path, rgb))
                move(os.path.join(outpath, mask), os.path.join(frame_path, mask))
                move(os.path.join(outpath, mask_labels), os.path.join(frame_path, mask_labels))
                SceneUtils.mod_params(os.path.join(outpath, cam_params), os.path.join(frame_path, cam_params))

                depth_image = np.load(os.path.join(outpath, depth))

                os.remove(os.path.join(outpath, depth))
                os.remove(os.path.join(outpath, cam_params))

                depth_image[depth_image < 0] = 0
                depth_image[depth_image > 65000/5000] = 0
                depth_m = np.nan_to_num(depth_image, nan=0.0, posinf=0.0, neginf=0.0)
                depth_u16 = np.clip(np.round(depth_m * 5000), 0, 65535).astype(np.uint16)

                depth = Image.fromarray(depth_u16)
                depth.save(os.path.join(frame_path, "depth_{}.png".format(number)))
    

class RandomScene:
    def __init__(self, *args):
        pass