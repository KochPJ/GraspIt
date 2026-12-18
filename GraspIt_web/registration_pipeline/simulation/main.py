
## ISAACSIM IMPORTS
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})
import carb
s = carb.settings.get_settings()
s.set("/rtx/rendermode", "RaytracedLighting")
s.set("/rtx/post/aa/op", 3)                    # 0=off, 1=TAA, 2=FXAA, 3=DLSS, 4=DLAA
s.set("/rtx/raytracing/fractionalCutoutOpacity", False)
s.set("/rtx/translucency/enabled", False)

import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
from dataclasses import dataclass
import omni
import omni.replicator.core as rep
from pxr import UsdGeom, UsdShade, Sdf, Vt
from isaacsim.core.experimental.objects import GroundPlane
from isaacsim.core.experimental.prims import GeomPrim, RigidPrim
from isaacsim.core.simulation_manager import PhysxScene
from isaacsim.storage.native import get_assets_root_path
import isaacsim.core.experimental.utils.bounds as bounds_utils
from isaacsim.core.experimental.utils.semantics import add_labels
from pxr import UsdGeom, Usd
from isaacsim.core.experimental.utils.semantics import upgrade_prim_semantics_to_labels
import isaacsim.core.experimental.utils.app as app_utils

#GENERIC IMPORTS
import json
import argparse
import asyncio
import os
from dataclasses import dataclass
import asyncio
import numpy as np
from typing import *
import yaml
from scipy.spatial.transform import Rotation as R

#PROJECT IMPORTS
from scene_sampler.scene import Scene, SceneUtils





RESOLUTION = (1280, 720)
NUM_CAPTURES = 512
RT_SUBFRAMES = 8

def parse_args():
    parser = argparse.ArgumentParser()

    parser.add_argument("--scene_index", default=None)
    parser.add_argument("--skip_images", action="store_true")
    return parser.parse_args()

def run_replicator(scene, outpath):
    rep.orchestrator.set_capture_on_play(False)
    rep.functional.create.scope(name="Cameras", parent="/World")
    cam = rep.functional.create.camera(
        name="MainCam",
        parent="/World",
        focal_length=40,
        clipping_range=(0.1, 10.0)
    )
    cam_rp = rep.create.render_product(cam, RESOLUTION, name="main")
    backend = rep.backends.get("DiskBackend")
    backend.initialize(output_dir=os.path.join(os.getcwd(), outpath))
    writer = rep.writers.get("BasicWriter")
    writer.initialize(
        backend=backend,
        rgb=True,
        semantic_segmentation=True,
        colorize_semantic_segmentation=True,
        distance_to_image_plane=True,
        camera_params=True
    )
    writer.attach(cam_rp)
    look_at = []
    for prim in scene.geom_prims:
        look_at.append(scene.sim_poses[prim].t)
    look_at = np.array(look_at)

    for _ in range(50):
        simulation_app.update()
    cam_rp.hydra_texture.set_updates_enabled(True)
    try:
        for i in range(NUM_CAPTURES):
            print("Caputuring frame {} / {}".format(i+1, NUM_CAPTURES))
            if i < 256:
                min_rad = 0.3
                max_rad = 0.7
            else:
                min_rad=0.7
                max_rad=1.4
            randomize_camera(cam, look_at, min_rad, max_rad)

            rep.orchestrator.step(rt_subframes=RT_SUBFRAMES)
            if (i+ 1) % 50 == 0:
                rep.orchestrator.wait_until_complete()
    finally:
        cam_rp.hydra_texture.set_updates_enabled(False)
        rep.orchestrator.wait_until_complete()
        writer.detach()
        cam_rp.destroy()


def randomize_camera(camera: Any, obj_poses: Any, min_rad: float, max_rad:float) -> None:
    """Randomize the camera pose while keeping it aimed at the target."""
    rand = np.arange(len(obj_poses))
    obj_pose = obj_poses[np.random.choice(rand)]
    theta = float(np.random.uniform(-(9/20) * np.pi, (9/20) * np.pi))
    phi = float(np.random.uniform(0.0, 2.0 * np.pi))
    radius = float(np.random.uniform(min_rad, max_rad))
    cam_pose = (
        obj_pose[0] + radius * np.sin(theta) * np.cos(phi),
        obj_pose[1] + radius * np.sin(theta) * np.sin(phi),
        obj_pose[2] + radius * np.cos(theta),
    )
    
    rep.functional.modify.pose(
        camera,
        position_value=cam_pose,
        look_at_value=obj_pose,
        look_at_up_axis=(0, 0, 1),
        write_to_usd=True,
    )


def main(scene_index, args):
    object_dict = SceneUtils.load_from_json(f"/Runs/scene_{scene_index}/outputs/poses.json")
    print(object_dict)
    scene = Scene(object_dict, f"scene_{args.scene_index}")
    #default_poses = scene.get_object_poses()    
    while simulation_app.is_running():
        app_utils.play()
        app_utils.update_app(steps=200)
        scene.get_object_poses()
        break
    for prim in scene.geom_prims:
        T_sim = scene.sim_poses[prim]
        T_pre = scene.pre_sim_poses[prim]
        

        T_drift = T_sim.relative_to(T_pre)
        diff_info = T_sim.diff(T_pre)
        print(prim)
        print("translation_diff [m]:", diff_info["translation_diff"])
        print("rotation_diff [deg]:", diff_info["rotation_diff_deg"])
    if not args.skip_images:
        while simulation_app.is_running():
            run_replicator(scene, outpath=f"/scenes/scene_{scene_index:04d}/synth")
            rep.orchestrator.wait_until_complete()
            break
        #app_utils.play()
    scene.save_scene(outpath=f"/scenes/scene_{scene_index:04d}/synth", args=args)

def reset_stage():
    omni.timeline.get_timeline_interface().stop()
    simulation_app.update()

    omni.usd.get_context().new_stage()
    # Alternative: stage_utils.create_new_stage()

    # Let Kit, Hydra and Replicator settle on the new stage
    for _ in range(10):
        simulation_app.update()

if __name__ == "__main__":
    args = parse_args()

    if args.scene_index:
        main(int(args.scene_index), args)
    else:
        for scene_index in range(101):
            main(scene_index)
            reset_stage()



