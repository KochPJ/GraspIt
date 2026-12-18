import gorilla
import argparse
import os
import sys
from PIL import Image
import os.path as osp
import numpy as np
import random
import importlib
import json
import gc
import time
import logging
logger = logging.getLogger(__name__)


from utils.data_utils import (
    load_im,
    get_bbox,
    get_point_cloud_from_depth,
    get_resize_rgb_choose,
)
from utils.draw_utils import draw_detections
import pycocotools.mask as cocomask
import trimesh

import torch
import torchvision.transforms as transforms
import cv2


def project_points(pts3d, R, t, K):
    """pts3d: (N,3) in meters (object frame). R:(3,3), t:(3,) mm. K:(3,3).
    Returns (N,2) pixel coords."""
    t_m = np.asarray(t, dtype=np.float64) / 1000.0        # mm -> m
    cam = (np.asarray(R) @ pts3d.T).T + t_m[None, :]      # (N,3)
    cam = cam[cam[:, 2] > 1e-6]                           # drop points behind cam
    proj = (K @ cam.T).T
    proj = proj[:, :2] / proj[:, 2:3]
    return proj


def draw_bbox_3d(img, model_points, R, t, K, color=(0, 255, 0), thickness=2):
    """Draw the object's 3D bounding box edges projected into the image."""
    mn, mx = model_points.min(0), model_points.max(0)
    corners = np.array([[x, y, z]
                        for x in (mn[0], mx[0])
                        for y in (mn[1], mx[1])
                        for z in (mn[2], mx[2])], dtype=np.float64)  # (8,3)

    t_m = np.asarray(t) / 1000.0
    cam = (np.asarray(R) @ corners.T).T + t_m[None, :]
    proj = (K @ cam.T).T
    proj = (proj[:, :2] / proj[:, 2:3]).astype(int)

    # 8-corner cube edges (ordering matches the loop above)
    edges = [(0,1),(0,2),(1,3),(2,3),          # one face
             (4,5),(4,6),(5,7),(6,7),          # opposite face
             (0,4),(1,5),(2,6),(3,7)]          # connectors
    for a, b in edges:
        cv2.line(img, tuple(proj[a]), tuple(proj[b]), color, thickness, cv2.LINE_AA)
    return img


def draw_pose_axes(img, R, t, K, length=0.05, thickness=2):
    """Draw XYZ axes at the object origin (length in meters)."""
    axes = np.float64([[0,0,0],[length,0,0],[0,length,0],[0,0,length]])
    t_m = np.asarray(t) / 1000.0
    cam = (np.asarray(R) @ axes.T).T + t_m[None, :]
    proj = (K @ cam.T).T
    proj = (proj[:, :2] / proj[:, 2:3]).astype(int)
    o, x, y, z = proj
    cv2.line(img, tuple(o), tuple(x), (0,0,255), thickness, cv2.LINE_AA)   # X red
    cv2.line(img, tuple(o), tuple(y), (0,255,0), thickness, cv2.LINE_AA)   # Y green
    cv2.line(img, tuple(o), tuple(z), (255,0,0), thickness, cv2.LINE_AA)   # Z blue
    return img


def draw_model_overlay(img, model_points, R, t, K, color=(0,255,0), alpha=0.5):
    """Splat projected model points as a translucent mask (dense overlay)."""
    proj = project_points(model_points, R, t, K).astype(int)
    h, w = img.shape[:2]
    m = (proj[:,0]>=0)&(proj[:,0]<w)&(proj[:,1]>=0)&(proj[:,1]<h)
    proj = proj[m]
    layer = img.copy()
    for u, v in proj:
        cv2.circle(layer, (int(u),int(v)), 1, color, -1)
    return cv2.addWeighted(layer, alpha, img, 1-alpha, 0)

def visualize_view(
    image_bgr,
    K,
    dets_results,
    model_points,
    score_thresh=0.3,
    mode="bbox",
    save_path=None,
    show_up=True,
    object_up=(0.0, 0.0, 1.0),
    up_length=None,
):
    """
    R, t        : object-to-camera transform.
    object_up   : up direction in the CAD/object coordinate frame.
    up_length   : arrow length, in the same units as model_points and t.
                  Defaults to 30% of the model bounding-box diagonal.
    mode        : "bbox" | "axes" | "overlay" | "all"

    The magenta arrow represents object-up, not necessarily gravity-up.
    """
    vis = image_bgr.copy()

    if show_up:
        object_up = np.asarray(object_up, dtype=np.float64).reshape(3)
        up_norm = np.linalg.norm(object_up)

        if not np.isfinite(up_norm) or up_norm <= 1e-12:
            raise ValueError("object_up must be finite and nonzero.")

        object_up = object_up / up_norm

        if up_length is None:
            points = np.asarray(model_points, dtype=np.float64).reshape(-1, 3)
            if len(points) == 0:
                raise ValueError("Cannot infer up_length from an empty model.")
            up_length = 0.3 * np.linalg.norm(np.ptp(points, axis=0))

        if not np.isfinite(up_length) or up_length <= 0:
            raise ValueError("up_length must be finite and positive.")

        # Arrow endpoints in object coordinates.
        up_points = np.array([
            np.zeros(3),
            up_length * object_up,
        ])

    for det in dets_results:
        if det["score"] < score_thresh:
            continue

        R = np.asarray(det["R"], dtype=np.float64).reshape(3, 3)
        t = np.asarray(det["t"], dtype=np.float64).reshape(3)

        if mode in ("bbox", "all"):
            vis = draw_bbox_3d(vis, model_points, R, t, K)
        if mode in ("axes", "all"):
            vis = draw_pose_axes(vis, R, t, K)
        if mode in ("overlay", "all"):
            vis = draw_model_overlay(vis, model_points, R, t, K)

        if show_up:
            # OpenCV optical frame: points in front have positive Z.
            up_points_camera = (R @ up_points.T).T + t

            if np.all(up_points_camera[:, 2] > 1e-6):
                projected = np.asarray(
                    project_points(up_points, R, t, K)
                )

                if projected.shape == (2, 2) and np.all(np.isfinite(projected)):
                    p0, p1 = np.rint(projected).astype(int)
                    color = (255, 0, 255)  # Magenta, BGR.

                    cv2.arrowedLine(
                        vis, tuple(p0), tuple(p1), color,
                        thickness=3,
                        line_type=cv2.LINE_AA,
                        tipLength=0.2,
                    )
                    cv2.putText(
                        vis, "object up", tuple(p1 + [5, -5]),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, color, 1, cv2.LINE_AA,
                    )

        # Score label at projected object origin.
        if t[2] > 1e-6:
            origin = np.asarray(
                project_points(np.zeros((1, 3)), R, t, K)
            )
            if origin.shape == (1, 2) and np.all(np.isfinite(origin)):
                u, v = np.rint(origin[0]).astype(int)
                cv2.putText(
                    vis, f"{det['score']:.2f}", (u, v - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 255, 255), 1, cv2.LINE_AA,
                )

    if save_path:
        cv2.imwrite(save_path, vis)

    return vis

def visualize(rgb, pred_rot, pred_trans, model_points, K, save_path):
    img = draw_detections(rgb, pred_rot, pred_trans, model_points, K, color=(255, 0, 0))
    img = Image.fromarray(np.uint8(img))
    img.save(save_path)
    prediction = Image.open(save_path)
    
    # concat side by side in PIL
    rgb = Image.fromarray(np.uint8(rgb))
    img = np.array(img)
    concat = Image.new('RGB', (img.shape[1] + prediction.size[0], img.shape[0]))
    concat.paste(rgb, (0, 0))
    concat.paste(prediction, (img.shape[1], 0))
    return concat

def build_cfg(config_path="config/base.yaml", model_name="pose_estimation_model",
              det_score_thresh=0.2, gpus="0"):
    cfg = gorilla.Config.fromfile(config_path)
    cfg.model_name = model_name
    cfg.det_score_thresh = det_score_thresh
    cfg.gpus = gpus
    gorilla.utils.set_cuda_visible_devices(gpu_ids=gpus)
    return cfg

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

rgb_transform = transforms.Compose([transforms.ToTensor(),
                                transforms.Normalize(mean=[0.485, 0.456, 0.406],
                                                    std=[0.229, 0.224, 0.225])])

def build_pem_model(cfg):
    MODEL = importlib.import_module("model." + cfg.model_name)
    model = MODEL.Net(cfg.model).cuda().eval()
    ckpt = os.path.join(BASE_DIR, 'checkpoints', 'sam-6d-pem-base.pth')
    gorilla.solver.load_checkpoint(model=model, filename=ckpt)
    model.eval()
    return model

def prepare_object(model, cfg, obj_template_dir, cad_path):
    """Extract template features + sample model points once per object."""
    all_tem, all_tem_pts, all_tem_choose = get_templates(obj_template_dir, cfg.test_dataset)
    with torch.no_grad():
        tem_pts, tem_feat = model.feature_extraction.get_obj_feats(
            all_tem, all_tem_pts, all_tem_choose)

    mesh = trimesh.load_mesh(cad_path)
    model_points = mesh.sample(cfg.test_dataset.n_sample_model_point).astype(np.float32) / 1000.0
    return {
        "tem_pts": tem_pts,          # [1, Nt, 3]
        "tem_feat": tem_feat,        # [1, Nt, C]
        "model_points": model_points,
        "radius": float(np.max(np.linalg.norm(model_points, axis=1))),
    }

def select_views_for_object(obj, detections, views,
                            score_thresh=0.2, min_valid_px=32, top_n=12):
    scored = []
    for view_name, dets in detections.get(obj, {}).items():
        depth = views[view_name]["depth"]
        best = 0.0
        for inst in dets:                      
            if inst["score"] <= score_thresh:
                continue
            m = decode_seg(inst["segmentation"])
            valid = int(np.logical_and(m, depth > 0).sum())
            if valid >= min_valid_px:
                inst["mask"] = m
                best = max(best, inst["score"] * valid)
        if best > 0:
            scored.append((view_name, best))

    scored.sort(key=lambda x: x[1], reverse=True)
    if top_n:
        scored = scored[:top_n]
    return [v for v, _ in scored]

def get_mask(inst):
    if "mask" not in inst:
        inst["mask"] = decode_seg(inst["segmentation"])
    return inst["mask"]

def decode_seg(seg):
    """RLE (or polygon) segmentation -> bool mask HxW."""
    h, w = seg['size']
    try:
        rle = cocomask.frPyObjects(seg, h, w)
    except Exception:
        rle = seg
    return cocomask.decode(rle).astype(bool)


def _get_template(path, cfg, tem_index=1):
    rgb_path = os.path.join(path, 'rgb_'+str(tem_index)+'.png')
    mask_path = os.path.join(path, 'mask_'+str(tem_index)+'.png')
    xyz_path = os.path.join(path, 'xyz_'+str(tem_index)+'.npy')

    rgb = load_im(rgb_path).astype(np.uint8)
    xyz = np.load(xyz_path).astype(np.float32) / 1000.0  
    mask = load_im(mask_path).astype(np.uint8) == 255

    bbox = get_bbox(mask)
    y1, y2, x1, x2 = bbox
    mask = mask[y1:y2, x1:x2]

    rgb = rgb[:,:,::-1][y1:y2, x1:x2, :]
    if cfg.rgb_mask_flag:
        rgb = rgb * (mask[:,:,None]>0).astype(np.uint8)

    rgb = cv2.resize(rgb, (cfg.img_size, cfg.img_size), interpolation=cv2.INTER_LINEAR)
    rgb = rgb_transform(np.array(rgb))

    choose = (mask>0).astype(np.float32).flatten().nonzero()[0]
    if len(choose) <= cfg.n_sample_template_point:
        choose_idx = np.random.choice(np.arange(len(choose)), cfg.n_sample_template_point)
    else:
        choose_idx = np.random.choice(np.arange(len(choose)), cfg.n_sample_template_point, replace=False)
    choose = choose[choose_idx]
    xyz = xyz[y1:y2, x1:x2, :].reshape((-1, 3))[choose, :]

    rgb_choose = get_resize_rgb_choose(choose, [y1, y2, x1, x2], cfg.img_size)
    return rgb, rgb_choose, xyz

def get_templates(path, cfg):
    n_template_view = cfg.n_template_view
    all_tem = []
    all_tem_choose = []
    all_tem_pts = []

    total_nView = 42
    for v in range(n_template_view):
        i = int(total_nView / n_template_view * v)
        tem, tem_choose, tem_pts = _get_template(path, cfg, i)
        all_tem.append(torch.FloatTensor(tem).unsqueeze(0).cuda())
        all_tem_choose.append(torch.IntTensor(tem_choose).long().unsqueeze(0).cuda())
        all_tem_pts.append(torch.FloatTensor(tem_pts).unsqueeze(0).cuda())
    return all_tem, all_tem_pts, all_tem_choose

def get_test_data_inmem(view_data, dets_list, obj_ctx, cfg, det_score_thresh=0.2):
    K = np.asarray(view_data["cam_K"], dtype=np.float32).reshape(3, 3)

    whole_image = np.asarray(view_data["image"], dtype=np.uint8)
    if whole_image.ndim == 2:
        whole_image = np.repeat(whole_image[:, :, None], 3, axis=2)

    whole_depth = view_data["depth"].astype(np.float32) * float(view_data["depth_scale"]) / 1000.0
    whole_pts = get_point_cloud_from_depth(whole_depth, K)

    model_points = obj_ctx["model_points"]
    radius = obj_ctx["radius"]

    all_rgb, all_cloud, all_rgb_choose, all_score, kept = [], [], [], [], []

    for inst in dets_list:
        if inst["score"] <= det_score_thresh:
            continue

        mask = get_mask(inst)                                   # reuse cached decode
        mask = np.logical_and(mask, whole_depth > 0)
        if mask.sum() <= 32:
            continue

        y1, y2, x1, x2 = get_bbox(mask)
        mask_c = mask[y1:y2, x1:x2]
        choose = mask_c.astype(np.float32).flatten().nonzero()[0]

        cloud = whole_pts[y1:y2, x1:x2, :].reshape(-1, 3)[choose, :]
        center = cloud.mean(axis=0)
        flag = np.linalg.norm(cloud - center[None, :], axis=1) < radius * 1.2
        if flag.sum() < 4:
            continue
        choose, cloud = choose[flag], cloud[flag]

        n_obs = cfg.n_sample_observed_point
        replace = len(choose) <= n_obs
        idx = np.random.choice(len(choose), n_obs, replace=replace)
        choose, cloud = choose[idx], cloud[idx]

        rgb = whole_image[y1:y2, x1:x2, :][:, :, ::-1]
        if cfg.rgb_mask_flag:
            rgb = rgb * (mask_c[:, :, None] > 0).astype(np.uint8)
        rgb = cv2.resize(rgb, (cfg.img_size, cfg.img_size), interpolation=cv2.INTER_LINEAR)
        rgb = rgb_transform(np.array(rgb))
        rgb_choose = get_resize_rgb_choose(choose, [y1, y2, x1, x2], cfg.img_size)

        all_rgb.append(torch.FloatTensor(rgb))
        all_cloud.append(torch.FloatTensor(cloud))
        all_rgb_choose.append(torch.IntTensor(rgb_choose).long())
        all_score.append(float(inst["score"]))
        kept.append(inst)

    if len(all_cloud) == 0:
        return None, whole_image, whole_pts.reshape(-1, 3), model_points, []

    n = len(all_cloud)
    ret = {
        "pts":        torch.stack(all_cloud).cuda(),
        "rgb":        torch.stack(all_rgb).cuda(),
        "rgb_choose": torch.stack(all_rgb_choose).cuda(),
        "score":      torch.FloatTensor(all_score).cuda(),
        "model":      torch.FloatTensor(model_points).unsqueeze(0).repeat(n, 1, 1).cuda(),
        "K":          torch.FloatTensor(K).unsqueeze(0).repeat(n, 1, 1).cuda(),
    }
    return ret, whole_image, whole_pts.reshape(-1, 3), model_points, kept

@torch.inference_mode()
def run_pem_on_view(model, cfg, obj_ctx, view_data, dets_list, max_bs=6):
    logger.info(f"Running PEM")
    start = time.time()
    input_data, img, whole_pts, model_points, dets = get_test_data_inmem(
        view_data, dets_list, obj_ctx, cfg.test_dataset, cfg.det_score_thresh)
    if input_data is None:
        return None
    logger.info(f"Preping data took {time.time() - start} s")

    n = input_data['pts'].size(0)
    all_scores, all_R, all_t = [], [], []
    print(f"Current instance count for iteration: {n}")
    logger.info(f"Current PEM iteration instance count: {n}")
    for s in range(0, n, max_bs):
        e = min(s + max_bs, n)
        bs = e - s
        chunk = {k: v[s:e] for k, v in input_data.items()}
        with torch.no_grad():
            chunk['dense_po'] = obj_ctx["tem_pts"].expand(bs, -1, -1)
            chunk['dense_fo'] = obj_ctx["tem_feat"].expand(bs, -1, -1)
            out = model(chunk)


        sc = (out['pred_pose_score'] * out['score']
              if 'pred_pose_score' in out else out['score']).cpu().numpy()
        all_scores.append(sc)
        all_R.append(out['pred_R'].cpu().numpy())
        all_t.append(out['pred_t'].cpu().numpy() * 1000.0)

        del out, chunk
        #torch.cuda.empty_cache()

    scores = np.concatenate(all_scores)
    R = np.concatenate(all_R)
    t = np.concatenate(all_t)
    del input_data
    results = [{"score": float(scores[i]), "R": R[i].tolist(), "t": t[i].tolist()}
            for i in range(len(dets))]
    if results:
        results = [max(results, key=lambda d: d["score"])]
    end = time.time()
    logger.info(f"Finished PEM for current view, took {end - start} sec")
    return results

@torch.inference_mode()
def run_inference(model, cfg, template_path, cad_path, obj, detections, view_dir, all_results, scene_index):
    obj_ctx = prepare_object(model, cfg, template_path, cad_path)
    candidate_views = select_views_for_object(obj, detections, view_dir)
    for view_name in candidate_views:
        res = run_pem_on_view(
            model, cfg, obj_ctx, view_dir[view_name], detections[obj][view_name]
        )
        if res is not None:
            all_results[obj][view_name] = res
        gc.collect()

        img = np.asarray(view_dir[view_name]["image"], dtype=np.uint8)
        if img.ndim == 2:
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        else:
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)   # stored RGB -> cv2 BGR
        K = np.asarray(view_dir[view_name]["cam_K"], np.float32).reshape(3, 3)

        visualize_view(
            img, K, res, obj_ctx["model_points"],
            score_thresh=cfg.det_score_thresh, mode="bbox",
            save_path=os.path.join(f"/workspace/Runs/scene_{scene_index}/outputs", f"{obj}_{view_name}.png"))
        