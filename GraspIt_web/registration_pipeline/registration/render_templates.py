import os
import subprocess
import logging
import json

from concurrent.futures import ThreadPoolExecutor, as_completed


logger = logging.getLogger(__name__)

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

if __name__ == "__main__":
    objects = []
    for scene in os.listdir("/workspace/scenes"):
        with open(os.path.join("/workspace/scenes", scene, "metadata.json")) as f:
            data = json.load(f)
        objects += data["labels"]

    generate_all(list(set(objects)), run_path="/workspace/templates", object_root="/workspace/Data/realassets_scaled")


    

