"""Fail-closed LiDAR range corroboration, not a person/identity detector.

Inputs share a calibrated and rectified pinhole camera optical frame (+Z forward).
The returned interval brackets the observed surface in the horizontal plane
from the optical origin, not the person's centre or their range at a later time.
A curved, person-sized obstruction can still pass: never use this as identity.
"""
import numpy as np


def estimate_lidar_slant(points_optical, bbox_xyxy, intrinsics, *,
                         up_optical, age_s, max_age_s, on_reject=None, plausible_slant_m=None):
    """Return (min, max) metres for one supported surface, or None.

    Reject sparse or conflicting evidence rather than select the nearest layer.
    At long range a 16-ring sensor may not resolve two torso bands. Abstention
    there is intended. The caller must enforce time alignment, reject unknown
    calibration, and budget object motion and surface-to-centre uncertainty.
    """
    def reject(reason):
        if on_reject is not None:
            on_reject(reason)
        return None

    try:
        p = np.asarray(points_optical)
        if p.ndim != 2 or p.shape[1] != 3 or not 6 <= len(p) <= 200000:
            return reject("input_shape")
        if p.dtype.kind not in "iuf":
            return reject("input_dtype")
        p = np.asarray(p, dtype=float)
        up = np.asarray(up_optical, dtype=float)
        x0, y0, x1, y1 = map(float, bbox_xyxy)
        w,h,fx,fy,cx,cy = map(float, (intrinsics.width, intrinsics.height,
                                intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy))
        age, budget = float(age_s), float(max_age_s)
        if not np.all(np.isfinite([x0,y0,x1,y1,w,h,fx,fy,cx,cy,age,budget])):
            return reject("nonfinite_metadata")
        if (up.shape != (3,) or not 0.99 <= np.linalg.norm(up) <= 1.01
                or not 0 <= age <= budget or budget <= 0 or min(fx,fy) <= 0
                or not (0 <= cx < w and 0 <= cy < h)
                or not (0 <= x0 < x1 <= w and 0 <= y0 < y1 <= h)):
            return reject("invalid_metadata")
    except (TypeError, ValueError, AttributeError, OverflowError):
        return reject("invalid_input")
    up = up / np.linalg.norm(up)
    p = p[np.all(np.isfinite(p),axis=1) & (p[:,2] > 0.1) & (p[:,2] < 50)]
    with np.errstate(over="ignore", invalid="ignore"):
        u = (fx * (p[:,0]/p[:,2]) + cx - x0) / (x1-x0)
        v = (fy * (p[:,1]/p[:,2]) + cy - y0) / (y1-y0)
    # Use the fixed central torso, not extended arms and lateral silhouette gaps.
    # Do not search progressively smaller boxes when multiple layers conflict.
    mask = (u >= .30) & (u <= .70) & (v >= .18) & (v <= .65)
    p,u,v = p[mask],u[mask],v[mask]
    if len(p) < 6 or len(p) > 8192:
        return reject("roi_count")
    if plausible_slant_m is not None:
        try:
            lo, hi = map(float, plausible_slant_m)
        except (TypeError, ValueError, OverflowError):
            return reject("invalid_slant_prior")
        if not (0 < lo < hi and np.isfinite(hi)):
            return reject("invalid_slant_prior")
        # Partition all measured returns FIRST. Cropping points at a prior
        # bound would invent a narrow foreground layer from a broad wall.
        radii = np.linalg.norm(p - (p @ up)[:,None]*up, axis=1)
        if not np.all(np.isfinite(radii)):
            return reject("radial_spread")
        order = np.argsort(radii)
        # Two padded (10 cm) surface intervals must be disjoint, as well
        # as resolving the existing .18 m minimum layer gap.
        groups = np.split(order, np.flatnonzero(np.diff(radii[order]) > .20)+1)
        kept = None
        for g in groups:
            near, far = radii[g[0]]-.10, radii[g[-1]]+.10
            if far < lo:
                return reject("near_occluder")
            if near > hi:
                continue
            if kept is not None:
                return reject("ambiguous_slant_layers")
            kept = g
        if kept is None or len(kept) < 6:
            return reject("no_supported_slant_layer")
        p,u,v = p[kept],u[kept],v[kept]
    # Spatial support: require three distinct horizontal samples in each of
    # two separated vertical bands. Repeated packets do not add ray support.
    band = np.floor((u-.30)/.40*6).astype(int).clip(0,5)
    if any(len(np.unique(band[region])) < 3 for region in (v < .38, v > .44)):
        return reject("support_upper_lower")
    # Never cherry-pick the bigger/closer component: unexplained foreground
    # or background returns, even if weak, invalidate a mixed torso ROI.
    z = np.sort(p[:,2])
    if np.max(np.diff(z)) > .18 or np.ptp(z) > .48:
        return reject("depth_layers")
    # A flat wall (including tilted walls) or a narrow line is insufficient
    # evidence. The smallest principal-axis RMS measures non-planarity in m.
    singular = np.linalg.svd(p-p.mean(axis=0), compute_uv=False)
    if singular[-1] / np.sqrt(len(p)) < .012:
        return reject("plane")
    horizontal = p - (p @ up)[:,None]*up
    r = np.linalg.norm(horizontal,axis=1)
    if not np.all(np.isfinite(r)) or np.ptp(r) > .5 or r.min() <= .12:
        return reject("radial_spread")
    # Conservative surface range allowance for measurement/calibration error;
    # not a statistical confidence interval or a human body-centre estimate.
    return float(r.min()-.10), float(r.max()+.10)
