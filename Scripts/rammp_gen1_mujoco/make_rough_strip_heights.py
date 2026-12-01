"""Heights for the rough strip in Map_RammpGen1Rough_URL: a cobblestone patch and a rough-ground patch.

Step 1 of 2; run outside the editor (needs numpy, which the editor's Python lacks):
    python Scripts/rammp_gen1_mujoco/make_rough_strip_heights.py [--relief 0.02] [--rough 0.03] [--seed 1]
then step 2, inside the editor with PIE stopped:
    python Scripts/editor_remote_exec.py --file Scripts/rammp_gen1_mujoco/make_rammp_gen1_rough_map.py

Uses the same generators as the MuJoCo scene (mujoco/rammp_gen1/make_rough_scene.py). Writes
Scripts/rammp_gen1_mujoco/rough_strip/{cobble,rough}.bin: int32 nrow, int32 ncol, then nrow*ncol float32
heights in cm above the floor, 1 cm apart, row-major with rows along the strip's width.
"""

import argparse
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "mujoco", "rammp_gen1"))
import make_rough_scene as mrs  # noqa: E402

LENGTH, WIDTH = 3.0, 1.5   # m, each patch


def write(path, h_m):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(struct.pack("<ii", h_m.shape[0], h_m.shape[1]))
        f.write(np.ascontiguousarray(h_m * 100.0, dtype="<f4").tobytes())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--stone", type=float, default=0.12)
    ap.add_argument("--joint", type=float, default=0.015)
    ap.add_argument("--relief", type=float, default=0.02)
    ap.add_argument("--rough", type=float, default=0.03)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    hc = mrs.cobbles(LENGTH, WIDTH, a.stone, a.joint, a.relief, rng)
    hr = mrs.rough_ground(LENGTH, WIDTH, a.rough, rng)
    out = os.path.join(HERE, "rough_strip")
    write(os.path.join(out, "cobble.bin"), hc)
    write(os.path.join(out, "rough.bin"), hr)
    for n, h in (("cobble", hc), ("rough", hr)):
        print("%s: %dx%d samples, %.1f to %+.1f cm" % (n, h.shape[1], h.shape[0], h.min() * 100, h.max() * 100))


if __name__ == "__main__":
    main()
