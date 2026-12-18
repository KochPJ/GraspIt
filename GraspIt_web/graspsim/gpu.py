"""The one GPU a run takes (--gpu of graspsim.py and of demo_recorder's demo_setup.py), by its index
as nvidia-smi counts the GPUs - and which ones there are, for the APIs' forms.

Standard library only: the APIs and both scripts' option parsers use it before Isaac Sim.
"""

import os
import subprocess


def default() -> int:
    """--gpu's default: GRASPSIM_GPU, else 0."""
    return int(os.environ.get("GRASPSIM_GPU") or 0)


def app_config(gpu: int) -> dict:
    """SimulationApp's config for GPU `gpu` alone: its renderer and its physics there, the renderer
    on no other one. Called before anything in the process starts CUDA (before SimulationApp).

    CUDA sees GPU `gpu` alone from now on, as its device 0: cuRobo puts its tensors on cuda:0
    wherever it is not handed a device (TensorDeviceType()'s default), warp too - with the other
    GPUs visible, all that lands on the first one, whichever --gpu says. The renderer is Vulkan's,
    which still sees every GPU (as nvidia-smi counts them): its active_gpu stays `gpu`."""
    os.environ["CUDA_DEVICE_ORDER"] = "PCI_BUS_ID"
    os.environ["CUDA_VISIBLE_DEVICES"] = str(gpu)
    return {"active_gpu": gpu, "physics_gpu": 0, "multi_gpu": False}


def available() -> list:
    """The GPUs of this container as nvidia-smi counts them: [{ index, name, memory_total_mb,
    memory_used_mb }] - empty where nvidia-smi is missing or fails."""
    try:
        out = subprocess.run(
            ["nvidia-smi", "--query-gpu=index,name,memory.total,memory.used", "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=10, check=True,
        ).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    found = []
    for line in out.splitlines():
        # The name may hold commas of its own: index first, the two numbers last.
        parts = [part.strip() for part in line.split(",")]
        if len(parts) < 4 or not parts[0].isdigit():
            continue
        index, *name, total, used = parts
        found.append({
            "index": int(index),
            "name": ", ".join(name),
            "memory_total_mb": int(total) if total.isdigit() else None,
            "memory_used_mb": int(used) if used.isdigit() else None,
        })
    return found
