import os, asyncio
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension
enable_extension("omni.kit.asset_converter")
import omni.kit.asset_converter as converter

def make_ctx():
    c = converter.AssetConverterContext()
    c.merge_all_meshes = False
    c.smooth_normals = True
    c.keep_all_materials = True
    c.ignore_animations = True
    c.ignore_camera = True
    c.ignore_light = True
    c.use_meter_as_world_unit = True
    return c

def convert_sync(in_path, out_path):
    mgr = converter.get_instance()
    task = mgr.create_converter_task(in_path, out_path, lambda a, b: None, make_ctx())
    fut = asyncio.ensure_future(task.wait_until_finished())
    while not fut.done():                 # <-- pump the app, otherwise it stalls
        simulation_app.update()
    return fut.result(), task.get_status()

root = os.path.expanduser("~/RegistrationPipeline/Data/realassets_scaled/")
print(root)
for dirpath, _, files in os.walk(root):
    for f in files:
        if f.lower().endswith(".obj"):
            src = os.path.join(dirpath, f)
            dst = os.path.splitext(src)[0] + ".usd"
            ok, status = convert_sync(src, dst)
            print(("[OK] " if ok else "[FAIL] ") + f, status)

simulation_app.close()