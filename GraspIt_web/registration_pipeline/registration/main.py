import os
import json
import glob
import argparse
import subprocess
import imageio
import threading
import trimesh
import logging
import shutil
import time
import hashlib

from PIL import Image

import numpy as np
import open3d as o3d

from scipy.spatial.transform import Rotation as R
from concurrent.futures import ThreadPoolExecutor, as_completed

import scene_utils as s_utils
import cam_utils as c_utils
import vis_utils as v_utils
import avg_utils as a_utils
import argparse
from DataLoader import DataLoader
import gc, torch
import cv2


ISM = "/workspace/Instance_Segmentation_Model"
PEM = "/workspace/Pose_Estimation_Model"


import sys
from contextlib import contextmanager

def _from_dir(mod, root):
    f = getattr(mod, "__file__", None) or ""
    return f.startswith(os.path.realpath(root) + os.sep)

@contextmanager
def project(root):
    """chdir + sys.path into a repo; fully unimport it on exit."""
    root = os.path.realpath(root)
    prev_cwd, prev_path = os.getcwd(), list(sys.path)
    saved = {n: m for n, m in sys.modules.items() if _from_dir(m, root)}

    for n in saved:                      # start clean
        del sys.modules[n]
    sys.path.insert(0, root)
    os.chdir(root)
    try:
        yield
    finally:
        os.chdir(prev_cwd)
        sys.path[:] = prev_path
        for n in [n for n, m in sys.modules.items() if _from_dir(m, root)]:
            del sys.modules[n] 

def gpu_report(tag):
    torch.cuda.synchronize()
    print(f"[{tag}] alloc={torch.cuda.memory_allocated()/1e9:.2f}GB "
          f"reserved={torch.cuda.memory_reserved()/1e9:.2f}GB")

class bidict(dict):
    def __init__(self, *args, **kwargs):
        super(bidict, self).__init__(*args, **kwargs)
        self.inverse = {}
        for key, value in self.items():
            self.inverse.setdefault(value, []).append(key) 

    def __setitem__(self, key, value):
        if key in self:
            self.inverse[self[key]].remove(key) 
        super(bidict, self).__setitem__(key, value)
        self.inverse.setdefault(value, []).append(key)        

    def __delitem__(self, key):
        self.inverse.setdefault(self[key], []).remove(key)
        if self[key] in self.inverse and not self.inverse[self[key]]: 
            del self.inverse[self[key]]
        super(bidict, self).__delitem__(key)

def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--save_pcd", action="store_true")
    parser.add_argument("--load_pcd", action="store_true")
    parser.add_argument("--skip_ISM", action="store_true")
    parser.add_argument("--scene_index", type=int)

    return parser.parse_args()

def run_blenderproc(obj, run_path, object_root, use_cache=False):
    if use_cache:
        logger.info("Skipping template generation, using cached templates")
        return

    cad_path = os.path.join(object_root, obj, "scaled_mesh.obj")
    output_dir = os.path.join(run_path, "objects", obj)
    os.makedirs(output_dir, exist_ok=True)

    log_path = os.path.join(run_path, f"{obj}.log")
    logger.info(f"Running template generation for: {obj}")

    with open(log_path, "w") as log:
        rc = subprocess.run(
            ["blenderproc", "run", "./Render/render_custom_templates.py",
             "--cad_path", cad_path, "--output_dir", output_dir],
            stdout=log, stderr=subprocess.STDOUT,
        ).returncode

    if rc != 0:
        raise RuntimeError(f"{obj} failed (exit {rc}, OOM?) — see {log_path}")


def generate_all(objects, run_path, object_root, workers=4):
    failed = []
    with ThreadPoolExecutor(max_workers=workers) as pool:
        futures = {pool.submit(run_blenderproc, o, run_path, object_root): o
                   for o in objects}
        for fut in as_completed(futures):
            try:
                fut.result()
            except Exception as e:
                logger.error(e)
                failed.append(futures[fut])

    if failed:
        logger.warning(f"Retrying {len(failed)} failures serially")
        for obj in list(failed):
            try:
                run_blenderproc(obj, run_path, object_root)
                failed.remove(obj)
            except Exception as e:
                logger.error(e)

    return failed

def interpolate_poses(detections_ism, detections_pem, batch_dir, objs, root, views):
    meshes = {}
    res = {
        "objects": {}
    }
    for index, obj in enumerate(objs):
        meshes[index] = f"/realassets_scaled/{obj}/scaled_mesh.obj"
        

    returns = a_utils.construct_arrays(detections_ism, detections_pem, objs, batch_dir)
    arrays = a_utils.transform_poses_to_base(returns)
    pcd = s_utils.build_scene_pcd(root, ret=True, vis=False, order=views)
    for obj_id in np.unique(arrays["obj_ids"]):
        object_mask = arrays["obj_ids"] == obj_id

        raw_weights = (
        arrays["ism_scores"][object_mask]
        * arrays["pem_scores"][object_mask]
        )

        result = a_utils.select_pose_consensus(
            translations=arrays["t_BO"][object_mask],
            quaternions=arrays["q_BO"][object_mask],
            raw_weights=raw_weights,
            translation_threshold_mm=0.03,
            rotation_threshold_deg=15.0,
        )
        
        mesh = o3d.io.read_triangle_mesh(meshes[obj_id])
        T_bo_init = np.eye(4)
        T_bo_init[:3, 3] = result["t_mean"]
        T_bo_init[:3, :3] = R.from_quat(result["q_mean"]).as_matrix()
        result = s_utils.refine_pose_icp(
            mesh=mesh,
            scene_pcd=pcd,
            T_BO_init=T_bo_init,
            mesh_scale=1e-3,
        )
        T_BO_final = result["T_BO_refined"]
        res["objects"][objs.inverse[obj_id][0]] = {
            "T_BO_final": T_BO_final.flatten().tolist(),
            "fitness" : result["fitness"],
            "RMSE_mm" : result["inlier_rmse_m"],
            "Path" : f"/realassets/{objs.inverse[obj_id][0]}/scaled_mesh.obj"

        }
    res["cam_K"] = batch_dir["view_0"]["cam_K"].flatten().tolist()
    return res

def test(scene_path, scene_index, object_root):
    logger.info(f"Running PEM-Pipeline for scene: {scene_index, scene_path}, object_root : {object_root}")

    with open(os.path.join(scene_path, "metadata.json"), "r") as f:
        meta_data = json.load(f)
    objects = {}
    for index, obj in enumerate(meta_data["labels"]):
        objects[obj] = index
    objects = bidict(objects)

    
    loader = DataLoader(
        root=scene_path,
        run_dir_root="./Runs",
        scene_index=scene_index,
        objects=objects,
        object_root=object_root
    )  
    loader.clean()
    batch_dir = loader.create_run_dir()

    root_dir = "/workspace"
    run_path = f"/workspace/Runs/scene_{scene_index}"


    ret = c_utils.fps_subset_deterministic(batch_dir, 60)
    order = ret["keys"]
    indices = ret["indices"]
    h = hashlib.sha1(",".join(order).encode()).hexdigest()[:12]
    if h != EXPECTED_SUBSET_HASH:
        logger.warning(f"view subset changed: {h} != {EXPECTED_SUBSET_HASH}")
    logger.info("view subset %s selector=fps_det_v1 n=%d", h, 30)
    logger.info(f"view subset: {order[:50]}")
    logger.info(f"view subset indices: {indices[:50]}")
    order = order[:50]

    detections_ism = {}
    ISM_start = time.time()
    with project(ISM):
        from run_inference_test import run_batch_inference
        for obj in objects:
        
            cad_path = os.path.join(object_root, obj, "scaled_mesh.obj")
            mesh = trimesh.load_mesh(cad_path)

            detections_ism[obj] = run_batch_inference(
                segmentor_model="fastsam",
                output_dir=run_path,
                batch_dir=batch_dir,
                selected_views=order,
                mesh=mesh,
                obj_id=obj,
                stability_score_thresh=0.96,
                template_dir=(f"{run_path}/objects/{obj}/templates")
            )
    logger.info(f"ISM for {len(objects)} objects took {time.time() - ISM_start} s")
    with project(PEM):
        from custom_inference_utils import build_cfg, build_pem_model, run_inference
        cfg = build_cfg()
        model = build_pem_model(cfg)
        detections_pem = {}
        for obj in objects:
            detections_pem[obj] = {}
            print(f"Running PEM for {obj}...")
            run_inference(
                model,
                cfg,
                f"{run_path}/objects/{obj}/templates",
                f"{object_root}/{obj}/scaled_mesh.obj",
                obj, 
                detections_ism,
                batch_dir, 
                detections_pem,
                scene_index
            )  
    res = interpolate_poses(detections_ism, detections_pem, batch_dir, objects, root=scene_path, views=np.array(indices))
    with open(os.path.join(run_path, "outputs", "poses.json"), "w+") as f:
        json.dump(res, f)

def main(scene_path, scene_index, object_root):
    logger.info(f"Running PEM-Pipeline for scene: {scene_index, scene_path}, object_root : {object_root}")

    with open(os.path.join(scene_path, "metadata.json"), "r") as f:
        meta_data = json.load(f)
    objects = {}
    for index, obj in enumerate(meta_data["labels"]):
        objects[obj] = index
    objects = bidict(objects)

    
    loader = DataLoader(
        root=scene_path,
        run_dir_root="./Runs",
        scene_index=scene_index,
        objects=objects,
        object_root=object_root
    )  
    loader.clean()
    batch_dir = loader.create_run_dir()

    root_dir = "/workspace"
    run_path = f"/Runs/scene_{scene_index}"


    ret = c_utils.fps_subset_deterministic(batch_dir, 48)
    order = ret["keys"]
    indices = ret["indices"]
    h = hashlib.sha1(",".join(order).encode()).hexdigest()[:12]
    if h != EXPECTED_SUBSET_HASH:
        logger.warning(f"view subset changed: {h} != {EXPECTED_SUBSET_HASH}")
    logger.info("view subset %s selector=fps_det_v1 n=%d", h, 30)
    logger.info(f"view subset: {order[:30]}")
    logger.info(f"view subset indices: {indices[:30]}")
    order = order[:30]

    detections_ism = {} 

    ISM_start = time.time()
    with project(ISM):
        from run_inference_custom import run_batch_inference
        for obj in objects:
        
            cad_path = os.path.join(object_root, obj, "scaled_mesh.obj")
            mesh = trimesh.load_mesh(cad_path)
            print(f"Running ISM for {obj}...")

            detections_ism[obj] = run_batch_inference(
                segmentor_model="fastsam",
                output_dir=run_path,
                batch_dir=batch_dir,
                selected_views=order,
                mesh=mesh,
                obj_id=obj,
                stability_score_thresh=0.96,
                template_dir=(f"{run_path}/objects/{obj}/templates")
            )

    logger.info(f"ISM for {len(objects)} objects took {time.time() - ISM_start} s")
    with project(PEM):
        from custom_inference_utils import build_cfg, build_pem_model, run_inference
        cfg = build_cfg()
        model = build_pem_model(cfg)
        detections_pem = {}
        for obj in objects:
            detections_pem[obj] = {}
            print(f"Running PEM for {obj}...")
            run_inference(
                model,
                cfg,
                f"{run_path}/objects/{obj}/templates",
                f"{object_root}/{obj}/scaled_mesh.obj",
                obj, 
                detections_ism,
                batch_dir, 
                detections_pem,
                scene_index
            )  
    res = interpolate_poses(detections_ism, detections_pem, batch_dir, objects, root=scene_path, views=np.array(indices))
    with open(os.path.join(run_path, "outputs", "poses.json"), "w+") as f:
        json.dump(res, f)

if __name__ == "__main__":
    start_time = time.time()
    args = parse_args()
    LOG_FILE = f"Runs/scene_{args.scene_index}/Run.log"
    EXPECTED_SUBSET_HASH = "5cb315f93fae"
    if os.path.exists(LOG_FILE):
        os.remove(LOG_FILE)
    else:
        os.makedirs(f"Runs/scene_{args.scene_index}")

    logging.basicConfig(
        filename=LOG_FILE,
        filemode="a",
        format='%(asctime)s,%(msecs)03d %(name)s %(levelname)s %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S',
        level=logging.DEBUG
    )
    logger = logging.getLogger(__name__)
    scene_path = f"/scenes/scene_{args.scene_index:04d}"
    test(scene_path, args.scene_index, "/realassets_scaled")
    dt = time.time() - start_time
    logger.info(f"RUN COMPLETE, DT: {dt}s")
