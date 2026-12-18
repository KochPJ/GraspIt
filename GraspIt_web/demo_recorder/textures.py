"""Random textures on a scene's objects (--textures): each object an OmniPBR material of its own,
bound over the object's own materials, with an image chosen at random once for the scene - every
episode of the scene sees the same ones, the next scene others.

The images are those of a directory (demo_plan.texture_images: .jpg, .jpeg, .png). The objects'
meshes have no UV coordinates (the scene_sampler's): OmniPBR projects the image in the object's
own frame (project_uvw, world_or_object off), so that it moves with the object - one image every
--texture_size metres, turned and shifted at random.
"""

from __future__ import annotations

import os
import random
from typing import Dict

import carb
import numpy as np
from pxr import Sdf

from omni.isaac.core.materials import OmniPBR

import demo_plan

LOOKS = "/World/Looks/Textures"
# Materials and their images loaded within the render that needs them, not later: the frame after
# randomize() shows the new images.
SYNC_LOAD_SETTINGS = ("/rtx/materialDb/syncLoads", "/rtx/hydra/materialSyncLoads", "/omni.kit.plugin/syncUsdLoads")


class ObjectTextures:
    """`bodies`: the objects by name (XFormPrims: RigidPrim), `size`: how large one image is on
    them [m]."""

    def __init__(self, directory: str, bodies: Dict[str, object], size: float):
        self.images = demo_plan.texture_images(directory)
        if not self.images:
            raise ValueError(f"Keine Texturbilder ({', '.join(demo_plan.TEXTURE_SUFFIXES)}) in {directory}")
        settings = carb.settings.get_settings()
        for path in SYNC_LOAD_SETTINGS:
            settings.set(path, True)
        self.size = size
        # What randomize() gave each object
        self.chosen: Dict[str, dict] = {}
        self.materials: Dict[str, OmniPBR] = {}
        for index, name in enumerate(sorted(bodies)):
            material = OmniPBR(
                f"{LOOKS}/object_{index}", name=f"texture_{index}",
                texture_scale=np.array([1.0 / size, 1.0 / size]),
            )
            # In the object's own frame (OmniPBR's project_uvw is on): the image stays where it is on it
            material.shaders_list[0].CreateInput("world_or_object", Sdf.ValueTypeNames.Bool).Set(False)
            # Over the materials of the object's own meshes (stronger than its descendants)
            bodies[name].apply_visual_material(material, weaker_than_descendants=False)
            self.materials[name] = material

    def randomize(self, rng: random.Random) -> Dict[str, dict]:
        """A new image for every object, turned and shifted at random. Returns what each got (for
        the episodes' meta, also in `chosen`): the image's file name, its turn [deg] and shift
        [images]."""
        chosen = {}
        for name in sorted(self.materials):
            material = self.materials[name]
            image = rng.choice(self.images)
            rotate = rng.uniform(0.0, 360.0)
            translate = (rng.random(), rng.random())
            material.set_texture(image)
            material.set_texture_translate(*translate)
            material.shaders_list[0].CreateInput("texture_rotate", Sdf.ValueTypeNames.Float).Set(rotate)
            chosen[name] = {
                "image": os.path.basename(image),
                "rotate": round(rotate, 1),
                "translate": [round(v, 3) for v in translate],
            }
        self.chosen = chosen
        return chosen

    def describe(self, directory: str) -> dict:
        """What every episode's textures come from (for its meta)."""
        return {"directory": directory, "images": len(self.images), "size": self.size}


def scene_rng(seed: int, scene_dir: str) -> random.Random:
    """The textures of a scene: the same ones for the same seed and scene (by its name), built to
    look at or recorded."""
    return random.Random(f"{seed}:{os.path.basename(os.path.normpath(scene_dir))}")
