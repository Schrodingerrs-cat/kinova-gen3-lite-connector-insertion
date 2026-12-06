"""Finger pad corners and the base-frame -> pixel projection, for the head-mode pictures (cloud_overlay, cloud_plots). mm, base frame."""

import numpy as np


def box(p, jaw_xy, width, fw, ft, z):
    """The two finger pads (4 corners each, mm, xyz) closed on a gap of `width` mm, centred at p (mm)."""
    a = np.array([-jaw_xy[1], jaw_xy[0]])
    out = []
    for s in (-1, 1):
        c = p[:2] + s * jaw_xy * (width / 2 + ft / 2)
        out.append(np.array([np.r_[c + i * a * fw / 2 + j * jaw_xy * ft / 2, z] for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]))
    return out


def project(P_mm, v):
    c = (P_mm / 1000 - v["T_BC"][:3, 3]) @ v["T_BC"][:3, :3]
    K = v["K"]
    return np.c_[K[0, 0] * c[:, 0] / c[:, 2] + K[0, 2], K[1, 1] * c[:, 1] / c[:, 2] + K[1, 2]]
