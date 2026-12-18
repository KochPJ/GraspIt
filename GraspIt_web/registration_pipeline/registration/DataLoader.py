import glob
import os
import json
import logging
logger = logging.getLogger(__name__)
import shutil
import imageio
from PIL import Image
from pathlib import Path
logging.getLogger("PIL").setLevel(logging.WARNING)
import cam_utils as c_utils
import numpy as np

class DataLoader:
    def __init__(self, root, run_dir_root ,scene_index, objects, object_root):
        self.root_path = root
        self.run_dir_root = run_dir_root
        self.scene_index = scene_index
        self.objects = objects
        self.object_root = object_root
        logger.info(f"Creating Dataloader for root_dir: {self.root_path}, at run directory: {self.run_dir_root}")
        self.n_rgb = []
        self.n_depth = []
        self.n_json = []
        self.run_path = None
    
    def create_run_dir(self):
        n_rgb = sorted(glob.glob(os.path.join(self.root_path, "cam_*.png")))
        n_depth = sorted(glob.glob(os.path.join(self.root_path, "depth_*.png")))
        n_json = sorted(glob.glob(os.path.join(self.root_path, "[0-9]*.json")))

        os.makedirs(self.run_path, exist_ok=True) ##Change for production !!!

        batch_dir = {}

        
        if not n_depth or not n_rgb or not n_json:
            logger.critical(f"COULD NOT FIND ANY IMAGES AT ROOT: {self.root_path}")
        logger.debug(f"Found {len(n_rgb)} rgb-images, {len(n_depth)} depth-images, {len(n_json)} json-files at root")

        for index, (rgb_path, depth_path, _json) in enumerate(zip(n_rgb, n_depth, n_json)):
            view_path = os.path.join(self.run_path, f"view_{index}")
            os.makedirs(view_path, exist_ok=True) ##Change for production!!!
            batch_dir[f"view_{index}"] = {}

            fx, fy, cx, cy = c_utils.load_intrinsics(_json)
            T_bc = c_utils.load_extrinsics(_json)
            
            K = np.eye(3)
            K[0][0] = fx
            K[0][2] = cx
            K[1][1] = fy
            K[1][2] = cy
            
            depth = np.array(imageio.imread(depth_path)).astype(np.int32)
            logger.info(f"Opened depth Image at {depth_path}, {depth.shape}")
            image = Image.open(rgb_path).convert("RGB")
            logger.info(f"Opened RGB Image at {rgb_path, image.size}")
            batch_dir[f"view_{index}"]["depth"] = depth
            batch_dir[f"view_{index}"]["cam_K"] = K
            batch_dir[f"view_{index}"]["depth_scale"] = np.array(0.1)
            batch_dir[f"view_{index}"]["image"] = image
            batch_dir[f"view_{index}"]["T_BC"] = T_bc

        for _object in self.objects:
            cache_dir = Path("/workspace/templates") / "objects" / _object / "templates"
            cache_dir = cache_dir.resolve()
            logger.info(os.listdir(cache_dir))
            link = Path(self.run_path) / "objects" / _object / "templates"
            logger.info(f"Linking: {cache_dir} -> {link}")

            link.parent.mkdir(parents=True, exist_ok=True)
            if link.is_symlink() or link.exists():
                link.unlink()
            os.symlink(cache_dir, link, target_is_directory=True)
            logger.info(f"Source: {cache_dir.resolve()}")
            logger.info(f"Destination: {link.absolute()}")

            logger.info(f"Source inode: {cache_dir.stat().st_ino}")
            logger.info(f"Link target inode: {link.stat().st_ino}")

            logger.info(f"Source entries: {os.listdir(cache_dir)}")
            logger.info(f"Link entries: {os.listdir(link)}")

            logger.info(f"Same directory: {os.path.samefile(cache_dir, link)}")
            logger.info(f"Link exists: {link.exists()}")

        os.makedirs(os.path.join(self.run_path, "outputs"), exist_ok=True) ##Change for production
        return batch_dir

    def clean(self):
        self.run_path = os.path.join(self.run_dir_root, f"scene_{self.scene_index}")
        for _dir in os.listdir(self.run_path):
            if _dir != "Run.log":
                try:
                    shutil.rmtree(os.path.join(self.run_path, _dir))
                except:
                    os.remove(os.path.join(self.run_path, _dir))
        logger.info(f"cleaned run directory")
    
    def get_rgb(self):
        if self.n_rgb is None:
            print("Run directory not set up yet...")
        return self.n_rgb 

    def get_depth(self):
        if self.n_depth is None:
            print("Run directory not set up yet...")
        return self.n_depth

    def get_json(self):
        if self.n_json is None:
            print("Run directory not set up yet...")
        return self.n_json


