"""Heights for every environment preset in environments.json (step 1 of 2).

Run outside the editor (needs numpy, which the editor's Python lacks):
    python Scripts/environments/make_environment_heights.py [--seed 1] [--only Cobblestone] [--preview]
then step 2, inside the editor with PIE stopped:
    python Scripts/editor_remote_exec.py --file Scripts/environments/make_environment_maps.py

Writes Scripts/environments/heights/<Name>.bin in the rough strip's format (make_rough_strip_heights.py):
int32 nrow, int32 ncol, then nrow*ncol float32 heights in cm above the floor, 1 cm apart, row-major,
rows across the lane's width. The cobblestone generator is the MuJoCo scene's own
(mujoco/rammp_gen1/make_rough_scene.py), so the Unreal lane and the MuJoCo-only scene match.
"""

import argparse
import json
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "mujoco", "rammp_gen1"))
import make_rough_scene as mrs  # noqa: E402

CELL = mrs.CELL  # 1 cm
FEATHER = 0.2    # m: the first and last 20 cm blend down to the floor so the lane's ends are not a step


def grid(lx, ly):
    nx, ny = int(round(lx / CELL)) + 1, int(round(ly / CELL)) + 1
    X, Y = np.meshgrid(np.linspace(0.0, lx, nx), np.linspace(0.0, ly, ny))
    return nx, ny, X, Y


def noise(lx, ly, rng, relief, scale_cells):
    """Smooth undulation: grass swales, a slightly wavy slab, carpet pile."""
    nx, ny, _, _ = grid(lx, ly)
    h = mrs.smooth_noise(nx, ny, int(scale_cells), rng)
    return h / max(np.abs(h).max(), 1e-9) * relief


def rough(lx, ly, rng, relief, potholes=6, chatter=None):
    """mrs.rough_ground with the pothole count and the fine chatter as settings."""
    nx, ny, X, Y = grid(lx, ly)
    h = 0.6 * mrs.smooth_noise(nx, ny, 40, rng) + 0.3 * mrs.smooth_noise(nx, ny, 10, rng) + 0.1 * mrs.smooth_noise(nx, ny, 2, rng)
    h = h / np.abs(h).max() * relief
    if chatter:
        c = mrs.smooth_noise(nx, ny, 2, rng)
        h = h + c / np.abs(c).max() * chatter
    for _ in range(int(potholes)):
        px, py = rng.uniform(0.3, lx - 0.3), rng.uniform(0.3, ly - 0.3)
        rad = rng.uniform(0.10, 0.20)
        d = np.hypot(X - px, Y - py) / rad
        h = np.where(d < 1.0, np.minimum(h, -relief * 1.5 * (1.0 - d ** 4)), h)
    return h


def tiles(lx, ly, rng, tile_x, tile_y, joint, joint_depth, lift, running_bond=False):
    """Slabs, tiles or floor boards: flat units, each raised a random 0..lift, with recessed joints between."""
    _, _, X, Y = grid(lx, ly)
    row = np.floor(Y / tile_y)
    shift = np.where((row % 2 == 1) & running_bond, 0.5 * tile_x, 0.0)
    col = np.floor((X + shift) / tile_x)
    ncol_t, nrow_t = int(lx / tile_x) + 3, int(ly / tile_y) + 3
    lifts = rng.uniform(0.0, lift, (nrow_t, ncol_t))
    h = lifts[row.astype(int) % nrow_t, (col.astype(int) + 1) % ncol_t]
    # distance to the nearest joint line in each direction
    fx = np.minimum((X + shift) % tile_x, tile_x - (X + shift) % tile_x)
    fy = np.minimum(Y % tile_y, tile_y - Y % tile_y)
    in_joint = (fx < joint / 2) | (fy < joint / 2)
    return np.where(in_joint, -joint_depth, h)


def make(env, lx, ly, rng):
    t = dict(env["terrain"])
    kind = t.pop("type")
    if kind == "cobbles":
        h = mrs.cobbles(lx, ly, t["stone"], t["joint"], t["relief"], rng)
    elif kind == "rough":
        h = rough(lx, ly, rng, **t)
    elif kind == "noise":
        h = noise(lx, ly, rng, **t)
    elif kind == "tiles":
        h = tiles(lx, ly, rng, **t)
    elif kind == "flat":
        h = np.zeros(grid(lx, ly)[2].shape)
    else:
        raise SystemExit("%s: unknown terrain type %r" % (env["name"], kind))
    _, _, X, _ = grid(lx, ly)
    ramp = np.clip(np.minimum(X, lx - X) / FEATHER, 0.0, 1.0)
    return h * ramp


def write(path, h_m):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(struct.pack("<ii", h_m.shape[0], h_m.shape[1]))
        f.write(np.ascontiguousarray(h_m * 100.0, dtype="<f4").tobytes())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--only", help="build only this preset (its name in environments.json)")
    ap.add_argument("--preview", action="store_true", help="also save heights/preview.png (needs matplotlib)")
    a = ap.parse_args()
    with open(os.path.join(HERE, "environments.json"), encoding="utf-8") as f:
        cfg = json.load(f)
    lx, ly = cfg["lane"]["length_m"], cfg["lane"]["width_m"]
    envs = [e for e in cfg["environments"] if not a.only or e["name"] == a.only]
    if not envs:
        raise SystemExit("no preset named %r" % a.only)
    out = {}
    for i, env in enumerate(envs):
        rng = np.random.default_rng(a.seed + i)
        h = make(env, lx, ly, rng)
        write(os.path.join(HERE, "heights", env["name"] + ".bin"), h)
        out[env["name"]] = h
        print("%-15s %dx%d samples, %+.1f to %+.1f cm, RMS %.2f cm"
              % (env["name"], h.shape[1], h.shape[0], h.min() * 100, h.max() * 100, np.sqrt((h ** 2).mean()) * 100))
    if a.preview:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(len(out), 1, figsize=(10, 1.9 * len(out)))
        for ax, (name, h) in zip(np.atleast_1d(axes), out.items()):
            seg = h[:, :200] * 1000  # first 2 m, in mm
            im = ax.imshow(seg, cmap="terrain", origin="lower", extent=(0, 2, 0, ly), aspect="equal")
            ax.set_title("%s (first 2 m), mm" % name, fontsize=9)
            fig.colorbar(im, ax=ax, fraction=0.02)
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, "heights", "preview.png"), dpi=90)


if __name__ == "__main__":
    main()
