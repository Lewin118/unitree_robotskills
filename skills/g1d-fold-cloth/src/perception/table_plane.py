"""Project normalized head-image coordinates onto a calibrated horizontal table."""

import numpy as np


def point(scene, uv):
    uv = np.asarray(uv, dtype=float)
    if uv.shape != (2,) or not np.all(np.isfinite(uv) & (uv >= 0) & (uv <= 1)):
        raise ValueError("expected normalized head-image [u,v]")
    xyw = np.asarray(scene["head_uv_to_table_xy"]) @ np.r_[uv, 1.0]
    if abs(xyw[2]) < 1e-8:
        raise ValueError("point lies on the projection horizon")
    xy = xyw[:2] / xyw[2]
    check_bounds(scene, xy)
    return xy


def check_bounds(scene, xy):
    low, high = np.asarray(scene["workspace_xy_m"], dtype=float)
    if not np.all((low <= xy) & (xy <= high)):
        raise ValueError("target outside calibrated table workspace")
