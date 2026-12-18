"""cuRobo's GPU memory in graspsim: an estimate before its warmup, and a clear error when the GPU
runs out - not the CUDA error repeated every physics step until the run is stopped.

cuRobo lays its buffers out for the planning batch (--controller_batch_size) when it warms up
(controller.warmup), each MotionGen its own: the straight approach (setups.Setup.approach, two
plans) plans its way in on a second one. Measured on 2026-11-10 (UR5e, Hand-E with the D405 camera,
ESDF at 5 mm, trajectory optimisation over 32 steps, 32 IK seeds) per MotionGen: batch 30 1.9 GB,
60 3.6, 120 7.3, 200 12.3 - about 62 MB per grasp of the batch: trajectory optimisation 45 %, its
finetuning 25 %, IK 23 %. The way in's MotionGen goes without finetuning and with 8 IK seeds
(controller.APPROACH_IK_SEEDS): WAY_IN of that. Other robots, more collision spheres or other
settings take more or less, so the estimate only warns; the measured warmup of the first MotionGen
decides for the second.

A planner's size below is its share of a full MotionGen's memory (1.0, or WAY_IN).
"""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

import torch

GB = 1024 ** 3
# cuRobo's buffers per grasp of the batch and MotionGen after its warmup [GB] (see above)
GB_PER_GRASP = 0.062
# The way in's MotionGen against a full one: without finetuning, 8 IK seeds (warmups measured on
# 2026-11-11: batch 60 1.9 against 3.5 GB, 120 3.5 against 7.0, 160 4.7 against 9.5)
WAY_IN = 0.55
# What a MotionGen's warmup may take of the free memory: the rest for the scene's ESDF, the
# grasp tests' environments, the allocator's slack
SHARE = 0.9


class GpuMemoryError(RuntimeError):
    """The run's GPU has too little memory for cuRobo at this batch size."""


def is_out_of_memory(error: BaseException) -> bool:
    """CUDA out of memory, from torch or from the CUDA kernels cuRobo and warp launch."""
    return isinstance(error, torch.cuda.OutOfMemoryError) or "out of memory" in str(error).lower()


def free() -> Tuple[float, float]:
    """The GPU's free and total memory [GB] (all processes on it)."""
    free_bytes, total_bytes = torch.cuda.mem_get_info()
    return free_bytes / GB, total_bytes / GB


def fitting_batch(free_gb: float, sizes: Sequence[float], per_grasp_gb: float = GB_PER_GRASP) -> int:
    """The largest batch whose warmup fits into `free_gb` with MotionGens of these sizes."""
    return max(0, int(SHARE * free_gb / (sum(sizes) * per_grasp_gb)))


def _planners(sizes: Sequence[float]) -> str:
    if len(sizes) == 2:
        return "2 Planern (gerade Anfahrt: ein schlanker zweiter für das gerade Stück)"
    return f"{len(sizes)} Planer{'n' if len(sizes) != 1 else ''}"


def check(batch: int, sizes: Sequence[float]) -> float:
    """Before the warmup: what it will take, and a warning where that is more than is free.
    The free memory [GB]."""
    free_gb, total_gb = free()
    need = sum(sizes) * GB_PER_GRASP * batch
    print(f"cuRobo: Batch {batch} mit {_planners(sizes)}: geschätzt {need:.1f} GB GPU-Speicher, "
          f"frei {free_gb:.1f} von {total_gb:.1f} GB")
    if need > SHARE * free_gb:
        print(f"WARNUNG: cuRobo passt bei Batch {batch} vermutlich nicht auf die GPU - "
              f"--controller_batch_size höchstens etwa {fitting_batch(free_gb, sizes)}")
    return free_gb


def error(batch: int, sizes: Sequence[float], free_at_start: Optional[float],
          first_gb: Optional[float] = None) -> GpuMemoryError:
    """The error to stop the run with; `first_gb` as measured on the first MotionGen (size 1.0)."""
    _, total_gb = free()
    per_grasp = first_gb / batch if first_gb else GB_PER_GRASP
    need = sum(sizes) * per_grasp * batch
    text = (f"GPU-Speicher reicht nicht: cuRobo braucht bei --controller_batch_size {batch} mit "
            f"{_planners(sizes)} etwa {need:.1f} GB")
    if free_at_start is not None:
        text += (f", frei waren {free_at_start:.1f} von {total_gb:.1f} GB. Kleinere Batch-Größe wählen: "
                 f"höchstens etwa {fitting_batch(free_at_start, sizes, per_grasp)}")
    return GpuMemoryError(text + ".")
