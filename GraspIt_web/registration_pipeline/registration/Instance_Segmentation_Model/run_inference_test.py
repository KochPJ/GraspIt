import glob
import logging
import os
import time

from time import perf_counter

import numpy as np
import torch
from PIL import Image
from hydra import compose, initialize
from hydra.utils import instantiate
import os, sys
import numpy as np
import shutil
from tqdm import tqdm
import time
import torch
from PIL import Image
import os, sys
import os.path as osp
from hydra import initialize, compose
import time
import logging
logger = logging.getLogger(__name__)
import trimesh
import numpy as np
from hydra.utils import instantiate
import argparse
import glob
from omegaconf import DictConfig, OmegaConf
from torchvision.utils import save_image
import torchvision.transforms as T
import cv2
import imageio
import distinctipy
from skimage.feature import canny
from skimage.morphology import binary_dilation
from segment_anything.utils.amg import rle_to_mask

from utils.poses.pose_utils import get_obj_poses_from_template_level, load_index_level_in_level2
from utils.bbox_utils import CropResizePad
from model.utils import Detections, convert_npz_to_json
from model.loss import Similarity
from utils.inout import load_json, save_json_bop23


import functools

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True
torch.backends.cudnn.benchmark = True

_MODEL_CACHE, _REF_CACHE = {}, {}

def visualize(rgb, detections, color=(255, 0, 0), alpha=0.33):
    rgb = np.array(rgb)
    best = max(detections, key=lambda d: d["score"])
    mask = rle_to_mask(best["segmentation"]).astype(bool)

    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    img = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB).astype(np.float32)
    img[mask] = alpha * np.array(color, np.float32) + (1 - alpha) * img[mask]

    edge = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_GRADIENT,
                            np.ones((3, 3), np.uint8)).astype(bool)
    img[edge] = 255
    return Image.fromarray(np.concatenate([rgb, img.astype(np.uint8)], axis=1))

def batch_input_data(depth_path, cam_path, device):
    batch = {}
    cam_info = load_json(cam_path)
    depth = np.array(imageio.imread(depth_path)).astype(np.int32)
    cam_K = np.array(cam_info['cam_K']).reshape((3, 3))
    depth_scale = np.array(cam_info['depth_scale'])

    batch["depth"] = torch.from_numpy(depth).unsqueeze(0).to(device)
    batch["cam_intrinsic"] = torch.from_numpy(cam_K).unsqueeze(0).to(device)
    batch['depth_scale'] = torch.from_numpy(depth_scale).unsqueeze(0).to(device)
    return batch

def convert_input_data(depth, cam_K, depth_scale, device):
    batch = {}
    batch["depth"] = torch.from_numpy(depth).unsqueeze(0).to(device)
    batch["cam_intrinsic"] = torch.from_numpy(cam_K).unsqueeze(0).to(device)
    batch['depth_scale'] = torch.from_numpy(depth_scale).unsqueeze(0).to(device)
    return batch


def get_model(segmentor_model, stability_score_thresh, device):
    key = (segmentor_model, stability_score_thresh)
    if key in _MODEL_CACHE:
        return _MODEL_CACHE[key]

    with initialize(version_base=None, config_path="configs"):
        cfg = compose(config_name="run_inference.yaml")
    with initialize(version_base=None, config_path="configs/model"):
        if segmentor_model == "sam":
            cfg.model = compose(config_name="ISM_sam.yaml")
            cfg.model.segmentor_model.stability_score_thresh = stability_score_thresh
        elif segmentor_model == "fastsam":
            cfg.model = compose(config_name="ISM_fastsam.yaml")
        else:
            raise ValueError(f"The segmentor_model {segmentor_model} is not supported now!")

    model = instantiate(cfg.model)
    model.descriptor_model.model = model.descriptor_model.model.to(device).eval()
    model.descriptor_model.model.device = device
    if hasattr(model.segmentor_model, "predictor"):
        model.segmentor_model.predictor.model = model.segmentor_model.predictor.model.to(device)
    else:
        model.segmentor_model.model.setup_model(device=device, verbose=True)

    _MODEL_CACHE[key] = model
    return model


@torch.inference_mode()
def get_ref_data(model, template_dir, device):
    if template_dir in _REF_CACHE:
        return _REF_CACHE[template_dir]

    num_templates = len(glob.glob(f"{template_dir}/*.npy"))
    boxes, masks, templates = [], [], []
    for idx in range(num_templates):
        image = Image.open(os.path.join(template_dir, f"rgb_{idx}.png"))
        mask = Image.open(os.path.join(template_dir, f"mask_{idx}.png"))
        boxes.append(mask.getbbox())
        image = torch.from_numpy(np.array(image.convert("RGB")) / 255).float()
        mask = torch.from_numpy(np.array(mask.convert("L")) / 255).float()
        templates.append(image * mask[:, :, None])
        masks.append(mask.unsqueeze(-1))

    templates = torch.stack(templates).permute(0, 3, 1, 2)
    masks = torch.stack(masks).permute(0, 3, 1, 2)
    boxes = torch.tensor(np.array(boxes))

    proc = CropResizePad(224)
    templates = proc(images=templates, boxes=boxes).to(device)
    masks_cropped = proc(images=masks, boxes=boxes).to(device)

    ref = {
        "descriptors": model.descriptor_model.compute_features(
            templates, token_name="x_norm_clstoken").unsqueeze(0),
        "appe_descriptors": model.descriptor_model.compute_masked_patch_feature(
            templates, masks_cropped[:, 0]).unsqueeze(0),
    }
    _REF_CACHE[template_dir] = ref
    return ref


@functools.lru_cache(maxsize=None)
def get_template_poses(device):
    poses = get_obj_poses_from_template_level(level=2, pose_distribution="all")
    poses[:, :3, 3] *= 0.4
    poses = torch.tensor(poses, dtype=torch.float32, device=device)
    return poses[load_index_level_in_level2(0, "all")]


@torch.inference_mode()
def run_batch_inference(segmentor_model, output_dir, mesh, obj_id, batch_dir,
                        stability_score_thresh, template_dir, selected_views,
                        score_thresh=0.2, do_visualize=False):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model = get_model(segmentor_model, stability_score_thresh, device)

    # Loop-invariant data: computed once per call, not per view
    model.ref_data = dict(get_ref_data(model, template_dir, device))
    model.ref_data["poses"] = get_template_poses(device)
    model_points = mesh.sample(2048).astype(np.float32) / 1000.0
    model.ref_data["pointcloud"] = torch.from_numpy(model_points).unsqueeze(0).to(device)

    obj_detections = {}
    for view in selected_views:

        start = time.time()
        rgb = batch_dir[view]["image"]
        rgb_np = np.array(rgb)
        batch = convert_input_data(batch_dir[view]["depth"], batch_dir[view]["cam_K"],
                                   batch_dir[view]["depth_scale"], device)

      
        detections = Detections(model.segmentor_model.generate_masks(rgb_np))
        # optional: cheap prefilter here (see section 4)

        
        query_desc, query_appe_desc = model.descriptor_model.forward(rgb_np, detections)
        idx_sel, pred_idx_objects, semantic_score, best_template = \
            model.compute_semantic_score(query_desc)
        detections.filter(idx_sel)
        query_appe_desc = query_appe_desc[idx_sel, :]
        appe_scores, ref_aux_desc = model.compute_appearance_score(
            best_template, pred_idx_objects, query_appe_desc)
        try:
            image_uv = model.project_template_to_image(
                best_template, pred_idx_objects, batch, detections.masks)
        except Exception as e:
            logger.info(f"Failed ISM on {view}: {e}, skipping..")
            continue
    

        
        geometric_score, visible_ratio = model.compute_geometric_score(
            image_uv, detections, query_appe_desc, ref_aux_desc,
            visible_thred=model.visible_thred)
        final_score = (semantic_score + appe_scores + geometric_score * visible_ratio) \
                      / (2 + visible_ratio)

        detections.add_attribute("scores", final_score)
        detections.add_attribute("object_ids", torch.zeros_like(final_score))

        # Keep only relevant detections BEFORE CPU transfer + RLE encoding
        keep = torch.nonzero(final_score > score_thresh).squeeze(1)
        if keep.numel() == 0:
            keep = final_score.argmax().unsqueeze(0)
        detections.filter(keep)
        detections.to_numpy()

         
        dets = detections.to_json_results(
            scene_id=0,
            frame_id=0,
            runtime=0,
            dataset_name="Custom",
        )
        obj_detections[view] = dets

        t = perf_counter()
        obj_detections[view] = dets

        if do_visualize:
            output_path = os.path.join(output_dir, view, "detections")
            os.makedirs(output_path, exist_ok=True)
            t = perf_counter()
            vis_image = visualize(rgb, dets)
            logger.info("Visualization rendering took %.3f s", perf_counter() - t)

            t = perf_counter()
            vis_image.save(f"{output_path}/vis_ism_{obj_id}.png")
            logger.info("PNG save took %.3f s", perf_counter() - t)
    
        print(f"Processes View : {view}")

        logger.info(f"Finished ISM for view {view}, dt: {time.time() - start}")
    return obj_detections