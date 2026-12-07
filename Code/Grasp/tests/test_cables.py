import copy
import pathlib
import sys

import cv2
import numpy as np
import pytest
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from housing_grasp import cables  # noqa: E402
from housing_grasp.color_marker import marker_mask  # noqa: E402


def test_the_three_cables_have_their_colours_and_an_unknown_one_lists_them():
    assert cables.names() == ["usb_a", "aux", "power"]
    assert [cables.load(n)[1]["colour"] for n in cables.names()] == ["green", "pink", "blue"]
    with pytest.raises(ValueError, match="unknown cable 'x' \\(available: usb_a, aux, power\\)"):
        cables.load("x")


def test_a_bad_colour_entry_is_refused():
    cfg = yaml.safe_load(open(cables.CONFIG))
    bad = copy.deepcopy(cfg)
    del bad["cables"]["aux"]["marker"]["s_min"]
    with pytest.raises(ValueError, match="cable 'aux'"):
        cables.validate(bad)


def test_each_colour_range_picks_up_only_its_own_sticker():
    hsv = {"green": (94, 129, 46), "pink": (168, 60, 155), "blue": (112, 200, 80), "wood": (17, 93, 150)}      # the dark green sticker, the pale pink one, a blue bluer than the teal, the table wood (no cable may match it)
    for name in cables.names():
        m = {**cables.load()[0]["search"], **cables.load(name)[1]["marker"]}
        for colour, h in hsv.items():
            img = cv2.cvtColor(np.full((20, 20, 3), h, np.uint8), cv2.COLOR_HSV2BGR)
            assert bool(marker_mask(img, m).any()) == (colour == cables.load(name)[1]["colour"]), (name, colour)


def test_jaws_close_across_the_short_side_of_the_sticker_when_asked_to():
    from housing_grasp.color_marker import sticker_candidates
    rect = dict(long_axis=np.array([1.0, 0.0]), short_axis=np.array([0.0, 1.0]), long_m=0.0147, short_m=0.0036, center_xy=np.array([0.25, 0.07]))   # the USB's sticker
    g = dict({k: v for k, v in cables.load("usb_a")[0]["search"].items()}, jaw_edge="long", offset_span_m=0.006, yaw_steps_deg=[-10, 0, 10], n_offsets=5, yaw_penalty=0.3)
    c = sticker_candidates(rect, np.array([0.25, 0.07, 0.018]), g, 0.006, 0.085, 0.012, 0.024)[0]
    assert abs(c["jaw"][1]) > 0.99 and abs(c["width_m"] - 0.0036) < 1e-9 and abs(c["p"][2] - (0.018 - 0.024)) < 1e-9   # jaw along the short (y) side, 3.6 mm gap, tip `drop` below the top


def test_the_crib_top_is_the_most_common_level_around_the_plug_not_the_table_or_the_wire():
    from housing_grasp.color_marker import support_height
    rng = np.random.default_rng(0)
    xy = rng.uniform(-0.04, 0.04, (6000, 2))
    z = np.where(np.abs(xy[:, 0]) < 0.025, -0.012, -0.041) + rng.normal(0, 0.0005, 6000)     # crib top at -12 mm in the middle, table at -41 mm beside it
    z[:300] = -0.004                                                                           # a wire lying on the crib
    c = np.array([0.0, 0.0, 0.002])
    assert abs(support_height(np.c_[xy, z], c, [0.012, 0.035], -0.026, c[2] - 0.002) + 0.012) < 0.001
    assert support_height(np.c_[xy[:50], z[:50]], c, [0.012, 0.035], -0.026, 0.0) is None


def hsv_img(h, w, blobs):
    """BGR image from (x0, x1, y0, y1, hue, sat, val) rectangles on a grey background."""
    hsv = np.full((h, w, 3), (0, 0, 120), np.uint8)
    for x0, x1, y0, y1, hh, ss, vv in blobs:
        hsv[y0:y1, x0:x1] = (hh, ss, vv)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def masks(img):
    search = cables.load()[0]["search"]
    g, b = ({**search, **cables.load(n)[1]["marker"]} for n in ("usb_a", "power"))
    plain = lambda x: {k: v for k, v in x.items() if not k.startswith("blob")}
    return marker_mask(img, g), marker_mask(img, b), marker_mask(img, plain(g))


def test_the_edge_of_the_blue_plug_is_not_taken_for_green_but_a_real_green_sticker_still_is():
    plug = (40, 100, 40, 100, 102, 200, 120)                      # blue plug, hue 102
    edge = (100, 103, 50, 90, 97, 255, 100)                       # its saturated edge: hue 97 (the plug's tail reaches 95-99), inside the green range, touching the plug
    sticker = (150, 190, 50, 90, 91, 200, 110)                    # the teal sticker, hue 91
    green, blue, green_plain = masks(hsv_img(140, 220, [plug, edge, sticker]))
    assert green_plain[50:90, 100:103].sum() > 0                  # without the blob step the plug edge IS green (what picked the wrong cable)
    assert green[40:100, 40:104].sum() == 0 and green[50:90, 150:190].sum() > 1000     # with it: nothing of the plug, all of the sticker
    assert blue[40:100, 40:100].sum() > 3000 and blue[50:90, 150:190].sum() == 0


def test_no_green_sticker_in_the_crib_means_no_green_pixels_at_all():
    plug, edge = (40, 100, 40, 100, 102, 200, 120), (100, 103, 50, 90, 97, 255, 100)
    green, blue, _ = masks(hsv_img(140, 160, [plug, edge]))
    assert green.sum() == 0 and blue.sum() > 3000


def test_a_green_speck_is_not_a_sticker():
    green, _, plain = masks(hsv_img(100, 100, [(20, 26, 20, 26, 91, 200, 110)]))      # 6 x 6 px, under blob_min_px
    assert plain.sum() > 0 and green.sum() == 0


def test_a_blob_colour_setting_without_its_colour_group_is_refused():
    bad = cables.load()[0]
    del bad["search"]["blob_group"]
    with pytest.raises(ValueError, match="blob_group"):
        cables.validate(bad)


def test_only_aux_closes_its_jaws_across_the_barrel_and_averages_the_views():
    cfg = cables.load()[0]
    merged = {n: {**cfg["search"], **cables.load(n)[1].get("head", {})} for n in cables.names()}
    assert [merged[n]["jaw_yaw_deg"] for n in ("usb_a", "aux", "power")] == [93, 3, 93]
    assert [bool(merged[n].get("average_views")) for n in ("usb_a", "aux", "power")] == [True, True, True]      # all three plan at the mean centre of the views that see the cable
