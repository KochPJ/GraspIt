"""Runs grasp_sampler/main.py for the GUI, exactly as `python main.py <args>` would - with three
additions, all made from outside, so grasp_sampler itself stays as it is:

1. No trimesh windows. main.py's process_scene() calls scene.show() for every scene,
   unconditionally. Started from the GUI that would be a window on whatever display the server
   has - blocking the worker until someone closes it there - or, with no display at all (the
   container), an exception that fails every scene. The GUI shows the scene in the browser.

2. Every grasp the sampler accepts is appended to a file for its scene (GSW_LIVE_DIR) the moment
   it is found, so the browser can draw it while the scene is still being sampled - grasps.hdf5
   is only written once a scene is finished.

3. A .usd with no .obj next to it is converted with pxr (usd_mesh.py), not with aspose-3d, whose
   .NET dies in this image and takes the pool worker with it - main.py's pool would then wait for
   that scene forever.
"""

import json
import multiprocessing as mp
import os
import runpy
import sys

import numpy as np

import sampler_env
import usd_mesh


def suppress_windows() -> None:
    from scene import Scene
    Scene.show = lambda self, obj_ids=None: None


def stream_found_grasps(live_dir: str) -> None:
    from sampler import GraspSampler

    evaluate = getattr(GraspSampler, '_evaluate_grasp_candidate', None)
    if evaluate is None:
        # Renamed in sampler.py: the run still works, its grasps just appear once a scene is done.
        print('GUI: GraspSampler._evaluate_grasp_candidate not found - no live grasps', flush=True)
        return

    def evaluate_and_stream(self, p1, p2, n1, n2, obj_idx, *args, **kwargs):
        found = evaluate(self, p1, p2, n1, n2, obj_idx, *args, **kwargs)
        if found:
            records_file, names_file = sampler_env.live_grasp_files(live_dir, self.scene_path_yml)
            if not names_file.exists():
                # Written whole, before the first record: a reader never sees indices without names.
                tmp = names_file.with_suffix('.tmp')
                tmp.write_text(json.dumps([obj.name for obj in self.scene.objects]))
                tmp.replace(names_file)
            # Each grasp is (1, 2, 4, 4): the pose and its 180° flip about the approach axis, which
            # puts the Franka hand onto itself - the first is all the view needs.
            poses = np.concatenate(found)[:, 0]
            records = np.empty((len(poses), sampler_env.LIVE_RECORD_FLOATS), dtype='<f4')
            records[:, 0] = obj_idx
            records[:, 1:] = poses.transpose(0, 2, 1).reshape(len(poses), 16)
            with open(records_file, 'ab') as f:
                f.write(records.tobytes())
        return found

    GraspSampler._evaluate_grasp_candidate = evaluate_and_stream


if __name__ == '__main__':
    suppress_windows()
    usd_mesh.patch()
    if os.environ.get('GSW_LIVE_DIR'):
        stream_found_grasps(os.environ['GSW_LIVE_DIR'])

    # The patches, and main.py's process_scene, reach the pool workers by fork - main.py's default
    # on Linux up to Python 3.13, pinned here so a newer Python does not quietly change it.
    mp.set_start_method('fork')

    sys.argv = [str(sampler_env.SAMPLER_DIR / 'main.py'), *sys.argv[1:]]
    runpy.run_path(sys.argv[0], run_name='__main__')
