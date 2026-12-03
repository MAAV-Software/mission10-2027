"""Fake camera + YOLO for testing without the drone.

Simulates the secondary drone flying past the field: for each frame it works
out where every real mine would appear in the photo (the reverse of
angled_mine_math.mine_position), adds noise, and packages the boxes like an
Ultralytics Results object. Feeding those frames through
yolo_to_mines.detections_to_mines then runs the real math end to end.
"""
import math
import random

import numpy as np

HFOV, VFOV = 62.2, 48.8               # must match mine_position's defaults


def project_to_image(x, y, cam_x, cam_y, height, tilt, heading, hfov=HFOV, vfov=VFOV):
    """Reverse of mine_position: ground point (x, y) -> (u, v) in the photo, or None if out of view."""
    t = math.radians(tilt)
    h = math.radians(heading)

    # undo step 4: offset from the drone, rotated back into the camera's frame
    ex, ey = x - cam_x, y - cam_y
    dx = ex * math.cos(h) + ey * math.sin(h)      # meters to the camera's right
    dy = -ex * math.sin(h) + ey * math.cos(h)     # meters ahead of the camera

    # undo steps 2-3: solve forward/drop = dy/height for "down"
    r = dy / height
    denom = r * math.sin(t) + math.cos(t)
    if denom <= 0:
        return None
    down = (math.sin(t) - r * math.cos(t)) / denom
    drop_per_step = math.cos(t) + down * math.sin(t)
    if drop_per_step <= 0:
        return None                               # behind the camera
    steps = height / drop_per_step
    right = dx / steps

    # undo step 1: direction -> fraction of the photo
    u = (right / math.tan(math.radians(hfov) / 2) + 1) / 2
    v = (down / math.tan(math.radians(vfov) / 2) + 1) / 2
    if not (0 <= u <= 1 and 0 <= v <= 1):
        return None
    return u, v


class _Boxes:
    def __init__(self, xywhn, conf):
        self.xywhn = np.array(xywhn, dtype=float).reshape(-1, 4)
        self.conf = np.array(conf, dtype=float)


class FakeResult:
    """Has the two fields detections_to_mines reads: boxes.xywhn and boxes.conf."""

    def __init__(self, xywhn, conf):
        self.boxes = _Boxes(xywhn, conf)


def fake_flight(mines, path, height=3.16, tilt=45.0, max_range=6.0, miss_rate=0.2,
                pixel_noise=0.004, pose_noise=0.03, heading_noise=0.5, junk_rate=0.3, seed=0):
    """Yields (FakeResult, reported_pose) for each point on the flight path.

    mines: true mine positions [(x, y), ...] in meters.
    path: [(cam_x, cam_y, heading), ...], one per frame.
    The photo is taken from the TRUE pose, but the pose handed back has
    GPS/compass error added -- just like the real drone, the detector only
    knows where it *thinks* it is.
    """
    rng = random.Random(seed)
    for cam_x, cam_y, heading in path:
        boxes, confs = [], []
        for mx, my in mines:
            if math.hypot(mx - cam_x, my - cam_y) > max_range:
                continue                          # too far away for YOLO to pick out
            uv = project_to_image(mx, my, cam_x, cam_y, height, tilt, heading)
            if uv is None or rng.random() < miss_rate:
                continue
            u = min(max(uv[0] + rng.gauss(0, pixel_noise), 0.0), 1.0)
            v = min(max(uv[1] + rng.gauss(0, pixel_noise), 0.0), 1.0)
            boxes.append([u, v, 0.04, 0.04])
            confs.append(rng.uniform(0.6, 0.95))
        if rng.random() < junk_rate:              # low-confidence false positive (should be filtered out)
            boxes.append([rng.random(), rng.random(), 0.04, 0.04])
            confs.append(rng.uniform(0.1, 0.4))

        reported_pose = {
            "cam_x": cam_x + rng.gauss(0, pose_noise),
            "cam_y": cam_y + rng.gauss(0, pose_noise),
            "height": height,
            "tilt": tilt,
            "heading": heading + rng.gauss(0, heading_noise),
        }
        yield FakeResult(boxes, confs), reported_pose
