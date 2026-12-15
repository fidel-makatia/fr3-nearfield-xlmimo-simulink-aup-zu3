"""
Stage 6a (Project #4) — Export `video_data.json` + 2D XY Near-Field Focal-Spot
HUD thumbnails for the 1920x1080 @ 24 fps Blender 5.2 Cycles OptiX film.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
THUMB_DIR = HERE / "focal_thumbs"
THUMB_DIR.mkdir(parents=True, exist_ok=True)


def load_geojson_city(scene_dir: Path) -> tuple[list[dict], list[list[list[float]]]]:
    b_geo = json.loads((scene_dir / "canyon_buildings.geojson").read_text(encoding="utf-8"))
    s_geo = json.loads((scene_dir / "canyon_streets.geojson").read_text(encoding="utf-8"))
    buildings: list[dict] = []
    for feat in b_geo["features"]:
        h = float(feat["properties"].get("height_m", 18.0))
        geom = feat["geometry"]
        polys = geom["coordinates"] if geom["type"] == "Polygon" else [p[0] for p in geom["coordinates"]]
        ring = polys[0]
        pts = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in ring[:-1]]
        if len(pts) >= 3:
            buildings.append({"pts": pts, "h": round(h, 2), "is_glass": bool(h >= 38.0)})
    streets = [
        [[round(float(c[0]), 3), round(float(c[1]), 3)] for c in feat["geometry"]["coordinates"]]
        for feat in s_geo["features"]
    ]
    return buildings, streets


def main() -> None:
    npz = np.load(ROOT / "02_sionna_nearfield" / "export" / "sionna_nearfield_15GHz.npz")
    with (ROOT / "02_sionna_nearfield" / "export" / "nearfield_40snap_results.csv").open("r", encoding="utf-8") as fp:
        snaps = list(csv.DictReader(fp))
    sil_re = np.loadtxt(ROOT / "04_fpga_hil" / "export" / "fpga_silicon_wre_80x64.csv", delimiter=",")
    sil_im = np.loadtxt(ROOT / "04_fpga_hil" / "export" / "fpga_silicon_wim_80x64.csv", delimiter=",")
    hil_sum = json.loads((ROOT / "04_fpga_hil" / "export" / "hardware_hil_summary.json").read_text(encoding="utf-8"))
    sio_sum = json.loads((ROOT / "02_sionna_nearfield" / "export" / "sionna_nearfield_summary.json").read_text(encoding="utf-8"))
    hfss_sum = json.loads((ROOT / "01_hfss_nearfield" / "export" / "hfss_nearfield_summary.json").read_text(encoding="utf-8"))

    cmap = matplotlib.colormaps["turbo"]
    for nm, mp in [("ff", npz["map_ff_db"]), ("nf1", npz["map_nf1_db"]), ("nf2", npz["map_nf2_db"])]:
        vmax = float(np.max(mp))
        norm = np.clip((mp - (vmax - 28.0)) / 28.0, 0.0, 1.0)
        rgb = (cmap(norm[::-1, :])[:, :, :3] * 255.0).astype(np.uint8)
        Image.fromarray(rgb).resize((196, 152), resample=Image.BILINEAR).save(THUMB_DIR / f"map_{nm}.png")

    # Extract unwrapped silicon spherical phase curves [40, 64] for UE1 and UE2
    ph_ue1_list, ph_ue2_list = [], []
    for s in range(40):
        p1 = np.unwrap(np.angle(sil_re[2 * s] + 1j * sil_im[2 * s])) * 180.0 / np.pi
        p2 = np.unwrap(np.angle(sil_re[2 * s + 1] + 1j * sil_im[2 * s + 1])) * 180.0 / np.pi
        p1 -= p1[32]
        p2 -= p2[32]
        ph_ue1_list.append([round(float(x), 1) for x in p1])
        ph_ue2_list.append([round(float(x), 1) for x in p2])

    buildings, streets = load_geojson_city(ROOT / "02_sionna_nearfield" / "scene")
    vdata = {
        "bs_center": npz["bs_center"].tolist(),
        "u_bore": npz["u_bore"].tolist(),
        "u_arr": npz["u_arr"].tolist(),
        "ue1_pos": npz["ue1_pos"].tolist(),
        "ue2_pos": npz["ue2_pos"].tolist(),
        "buildings": buildings,
        "streets": streets,
        "snaps": snaps,
        "ph_ue1_deg": ph_ue1_list,
        "ph_ue2_deg": ph_ue2_list,
        "hil_summary": hil_sum,
        "sio_summary": sio_sum,
        "hfss_summary": hfss_sum,
    }
    (HERE / "video_data.json").write_text(json.dumps(vdata, indent=2), encoding="utf-8")
    print("[Stage 6a — Project #4] Prepared video_data.json & near-field focal HUD maps.", flush=True)


if __name__ == "__main__":
    main()
