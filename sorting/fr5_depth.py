"""Aligned metric depth, point clouds and object centers in the FR5 base frame."""

import numpy as np

from .fr5_scene import BELT_TOP, RADIUS


class DepthPairs:
    """Join by exact capture time in either arrival order, with one pending RPC."""

    def __init__(self):
        self.frames = {}
        self.pending = None
        self.latest = -1

    def push(self, ns, depth):
        if ns < self.latest:  # new run after a scene reset
            self.frames.clear()
        self.latest = ns
        if self.pending is not None and ns == self.pending[0]:
            _, callback = self.pending
            self.pending = None
            callback(depth)
        else:
            self.frames[ns] = depth
            # Direction changes can invalidate a request before it is sent.
            if len(self.frames) > 4:
                self.frames.pop(min(self.frames))

    def request(self, ns, callback):
        if self.pending is not None:
            raise RuntimeError("Overlapping FR5 depth requests")
        if ns in self.frames:
            callback(self.frames.pop(ns))
        else:
            self.pending = ns, callback


def cloud_xyz(origin, rays, depth, stride=3):
    """Return finite XYZ points (meters), excluding background and far clip."""
    z = depth[::stride, ::stride]
    valid = np.isfinite(z) & (z > .05) & (z < 2.)
    xyz = origin + rays[::stride, ::stride][valid]*z[valid, None]
    return np.ascontiguousarray(xyz, dtype="<f4")


def object_center(origin, rays, depth, row, col, label):
    """Estimate a center from the visible surface, without a fixed center height."""
    if min(row, col, depth.shape[0]-row-1, depth.shape[1]-col-1) < 6:
        return None
    window = np.s_[row-6:row+7, col-6:col+7]
    z = depth[window]
    valid = np.isfinite(z) & (z > .05) & (z < 2.)
    if valid.sum() < 80:
        return None
    points = origin + rays[window][valid]*z[valid, None]
    ray = rays[row, col]
    direction = ray/np.linalg.norm(ray)
    if label == "other":
        # Axis-aligned 48 mm cube: the front surface ends at the closest face.
        near = np.percentile(z[valid], 10)
        center = origin + ray*near + direction*RADIUS/np.max(np.abs(direction))
    else:
        # Known 24 mm fruit radius. Fit a sphere to a small patch of the
        # visible surface, rejecting background and edge occlusions.
        center = origin + ray*np.median(z[valid]) + direction*RADIUS
        for _ in range(4):
            delta = center-points
            distance = np.linalg.norm(delta, axis=1)
            keep = np.abs(distance-RADIUS) < .006
            if keep.sum() < 80:
                return None
            normals = delta[keep]/distance[keep, None]
            step, _, rank, _ = np.linalg.lstsq(normals, RADIUS-distance[keep], rcond=None)
            if rank < 3 or np.linalg.norm(step) > .008:
                return None
            center += step
        residuals = np.abs(np.linalg.norm(center-points, axis=1)-RADIUS)
        if np.median(residuals) > .0008:
            return None
    if np.isfinite(center).all() and BELT_TOP+.017 < center[2] < BELT_TOP+.07:
        return center
    return None
