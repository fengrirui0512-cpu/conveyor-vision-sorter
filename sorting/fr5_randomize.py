"""Seeded changes to the rendered camera. Physical dynamics stay unchanged."""

import numpy as np

from .fr5_scene import BELT_CAMERA


def vary_camera(model, seed):
    rng = np.random.default_rng(seed)
    cam = model.camera(BELT_CAMERA).id
    model.cam_pos[cam] += rng.uniform(-.035, .035, 3)
    model.cam_fovy[cam] = rng.uniform(25, 33)
    model.vis.headlight.diffuse[:] *= rng.uniform(.45, 1.2)
    model.vis.headlight.ambient[:] *= rng.uniform(.5, 1.25)
    for i in range(model.ngeom):
        geom = model.geom(i)
        if geom.name.startswith("item_") or geom.name == "belt_deck":
            geom.rgba[:3] = np.clip(geom.rgba[:3]*rng.uniform(.67, 1.23, 3), 0, 1)


def vary_frame(rgb, rng):
    # A soft-edged shadow and sensor noise preserve the segmentation silhouette.
    y, x = np.ogrid[:rgb.shape[0], :rgb.shape[1]]
    offset = x + y*rng.uniform(-.4, .4) - rng.uniform(40, 440)
    shadow = np.exp(-.5*(offset/rng.uniform(18, 80))**2)
    gain = rng.uniform(.68, 1.15)*(1 - rng.uniform(0, .57)*shadow)
    return np.clip(rgb*gain[..., None] + rng.normal(0, 2, rgb.shape), 0, 255).astype(np.uint8)
