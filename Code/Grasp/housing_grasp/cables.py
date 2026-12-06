"""config/cables.yaml: which sticker colour is which cable, the close views, and loading. YAML only."""
import pathlib

import yaml

CONFIG = pathlib.Path(__file__).resolve().parents[1] / "config" / "cables.yaml"


def _need(ok, msg):
    if not ok:
        raise ValueError(msg)


def validate(cfg):
    v, s = cfg["views"], cfg["search"]
    _need(len(v["list"]) >= 2 and all({"az_deg", "tilt_deg"} <= set(e) and 0 <= e["tilt_deg"] <= 70 for e in v["list"]), "views.list needs >= 2 entries with az_deg and tilt_deg (0-70)")
    _need(v["distance_m"] >= 0.07 and v["frames"] >= 1 and v["tip_clear_mm"] >= 0, "views: distance_m >= 0.07 (D405 minimum range), frames >= 1, tip_clear_mm >= 0")
    _need(s["min_marker_points"] > 0 and len(s["region_mm"]) == 4 and s["region_mm"][0] < s["region_mm"][1] and s["region_mm"][2] < s["region_mm"][3] and s["near_target_m"] > 0 and s["tip_above_support_m"] > 0 and s["contact_faces"] in ("edge_prior", "larger", "smaller"), "search: region_mm [x0, x1, y0, y1], min_marker_points, near_target_m, tip_above_support_m > 0 and contact_faces edge_prior | larger | smaller")
    _need(cfg["cables"], "cables.yaml: no cables")
    for name, c in cfg["cables"].items():
        m = c.get("marker", {})
        _need({"h", "s_min", "v_min"} <= set(m) and len(m["h"]) == 2, "cable '%s': marker needs h [lo, hi], s_min, v_min" % name)
        if "blob_median_h" in m:
            _need(len(m["blob_median_h"]) == 2 and m.get("blob_min_px", 0) > 0 and {"h", "s_min", "v_min", "grow_px"} <= set(s.get("blob_group", {})), "cable '%s': blob_median_h [lo, hi] needs blob_min_px > 0 and search.blob_group {h, s_min, v_min, grow_px}" % name)


def load(name=None, path=None):
    """(cfg, cable) of the cable `name`, or (cfg, None) without a name. Unknown names list the available ones."""
    cfg = yaml.safe_load(open(path or CONFIG))
    validate(cfg)
    if name is None:
        return cfg, None
    _need(name in cfg["cables"], "unknown cable '%s' (available: %s)" % (name, ", ".join(cfg["cables"])))
    return cfg, dict(cfg["cables"][name], name=name)


def names(path=None):
    return list(yaml.safe_load(open(path or CONFIG))["cables"])
