#!/usr/bin/env python3
"""Rebuild the pictures of a saved head-mode pick folder with that run's own saved settings: plots/grasp_overlay.png (the plan on the close camera view),
plots/scan_cloud.png (the merged scan around the crib), plots/plan_cloud.png (the close-view points and the pads).
python3 tools/cloud_overlay.py PICK_DIR [PICK_DIR ...]      e.g. Media/Grasp/all/run_20261201_132911_head/01_usb_a"""
import json
import pathlib
import sys

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from housing_grasp import cables  # noqa: E402
from housing_grasp.cad_fit import backproject  # noqa: E402
from housing_grasp.cloud_overlay import cloud_overlay  # noqa: E402
from housing_grasp.cloud_plots import plan_cloud, scan_cloud  # noqa: E402
from housing_grasp.color_marker import analyze_scan  # noqa: E402
from housing_grasp.config import load_config  # noqa: E402


def rebuild(pick):
    pick = pathlib.Path(pick)
    plan_json = sorted(pick.glob("plan/*/plan.json"))[-1]
    plan, frame = json.load(open(plan_json)), np.load(plan_json.parent / "frame.npz")
    target = np.array(json.load(open(sorted(pick.glob("color_views/*/target.json"))[-1]))["sticker_m"])
    marker_cfg = yaml.safe_load(open(pick / "config_grasp.yaml"))["color_marker"]      # that run's colour settings
    ccfg, cable = cables.load(json.load(open(sorted(pick.glob("color_views/*/target.json"))[-1]))["connector"], pick / "config_cables.yaml")
    g = {**marker_cfg, **ccfg["search"], **cable["marker"], **cable.get("head", {})}
    k = plan["candidates"][0]
    sz, how = plan.get("support_z_m"), "measured or nominal, see the log"
    if sz is None:
        sz, how = ccfg["search"]["support_z_m"], "fixed value of that run's config"
    off = np.linalg.norm(np.array(k["p"])[:2] - target[:2]) * 1e3
    caption = "jaw %.0f deg (base frame), gap %.1f mm, TCP (%.0f, %.0f, %.0f) mm\ncrib top %.1f mm (%s); the grasp point is %.0f mm from where the scan located the cable" % (
        np.degrees(np.arctan2(k["jaw"][1], k["jaw"][0])) % 180, k["width_m"] * 1e3, *(np.array(k["p"]) * 1e3), sz * 1e3, how, off)
    gr = load_config(HERE / "config" / "grasp.yaml", allow_unscanned=True)["gripper"]      # the gripper is the same gripper (sizes come from the gripper scan)
    out = cloud_overlay(pick / "plots" / "grasp_overlay.png", frame["color"], frame["K"], frame["T_BC"], g, target, k, caption, gr["finger_width_m"] * 1e3, gr["finger_thickness_m"] * 1e3)
    colour = cable["colour"]
    scan = sorted(pick.glob("scan/*/fused_cloud.npy"))
    if scan:
        P, G = np.load(scan[-1]).astype(float), np.load(scan[-1].parent / "marker_cloud.npy").astype(float)
        x0, x1, y0, y1 = np.array(ccfg["search"]["region_mm"]) / 1000
        G = G[(G[:, 0] > x0) & (G[:, 0] < x1) & (G[:, 1] > y0) & (G[:, 1] < y1)]
        full = load_config(HERE / "config" / "grasp.yaml", allow_unscanned=True)
        r = analyze_scan(P, G, dict(full, color_marker=g))
        scan_cloud(pick / "plots" / "scan_cloud.png", P, G, r["marker_clusters"][0] if r["n_sticker_sized"] else None, target, ccfg["search"]["region_mm"], cable["name"], colour)
    Pc = backproject(frame["depth"], np.ones(frame["depth"].shape, bool), frame["K"], frame["T_BC"]) / 1000
    plan_cloud(pick / "plots" / "plan_cloud.png", Pc, np.load(plan_json.parent / "marker_close_points.npy").astype(float), k,
               (gr["finger_width_m"], gr["finger_thickness_m"], gr["finger_length_m"]), cable["name"], colour, sz)
    return out



if __name__ == "__main__":
    for p in sys.argv[1:]:
        print(rebuild(p))
