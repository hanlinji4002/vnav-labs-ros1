#!/opt/homebrew/bin/python3.11
"""Crop the desktop screenshots (../shots) to the application windows and copy the evo plots into figures/."""
import shutil
from pathlib import Path

from PIL import Image

HERE = Path(__file__).resolve().parent.parent
SHOTS = HERE.parent / "shots"
EVO = HERE.parent / "results" / "evo_plots"
FIG = HERE / "figures"

# output name: (screenshot, crop box left, top, right, bottom)
CROPS = {
    "shot_orb_frame.png": ("orb_frame_t5.png", (110, 66, 862, 602)),
    "shot_orb_map.png": ("orb2_map_t5.png", (72, 27, 1176, 819)),
    "shot_orb_map_early.png": ("orb_map_t2.png", (72, 27, 1176, 819)),
    "shot_kimera_tracks.png": ("kim_feat_t4.png", (72, 303, 826, 819)),
    "shot_docker.png": ("docker_terminal_full.png", (90, 40, 1004, 574)),
    "shot_ldso.png": ("ldso_final.png", (72, 27, 1176, 819)),
}

EVO_PLOTS = ["unaligned_xyz_trajectories", "unaligned_xy_trajectories", "unaligned_xyz_xyz",
             "aligned_xyz_trajectories", "aligned_xy_trajectories", "aligned_xyz_xyz",
             "ape_kimera_map", "ape_orb_slam3_map", "ape_ldso_map",
             "all_xy_trajectories", "all_xyz_trajectories", "all_xyz_xyz"]


def main():
    FIG.mkdir(exist_ok=True)
    # Kimera: 3D visualizer window above the feature-track window, on a white canvas
    src = SHOTS / "kim_t1.png"
    if src.exists():
        im = Image.open(src).convert("RGB")
        viz, trk = im.crop((72, 27, 660, 303)), im.crop((72, 303, 826, 819))
        canvas = Image.new("RGB", (trk.width, viz.height + trk.height + 8), "white")
        canvas.paste(viz, ((trk.width - viz.width) // 2, 0))
        canvas.paste(trk, (0, viz.height + 8))
        canvas.save(FIG / "shot_kimera.png")
        print("saved shot_kimera.png", canvas.size)
    for out, (src, box) in CROPS.items():
        p = SHOTS / src
        if not p.exists():
            print("missing", src)
            continue
        im = Image.open(p).convert("RGB")
        if box:
            im = im.crop(box)
        im.save(FIG / out)
        print("saved", out, im.size)
    for name in EVO_PLOTS:
        p = EVO / f"{name}.png"
        if p.exists():
            shutil.copy(p, FIG / f"evo_{name}.png")
        else:
            print("missing evo plot", name)


if __name__ == "__main__":
    main()
