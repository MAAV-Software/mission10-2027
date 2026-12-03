from mapping.angled_mine_math import mine_position

MIN_CONF = 0.5


def detections_to_mines(result, pose, min_conf=MIN_CONF):
    """Turn one YOLO frame's detections into mine positions on the field.

    result: one Ultralytics Results object (e.g. model(frame)[0]).
    pose: dict with cam_x, cam_y, height, tilt, heading -- the secondary drone's pose
          at the moment the frame was taken.
    Returns a list of (x, y, conf), x and y in meters.
    """
    mines = []
    centers = result.boxes.xywhn[:, :2].tolist()   # box centers as fractions of the image (0-1)
    confs = result.boxes.conf.tolist()
    for (u, v), conf in zip(centers, confs):
        if conf < min_conf:
            continue
        pos = mine_position(u, v, pose["cam_x"], pose["cam_y"],
                            pose["height"], pose["tilt"], pose["heading"])
        if pos is None:            # at or above the horizon
            continue
        mines.append((pos[0], pos[1], conf))
    return mines
