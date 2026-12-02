#HUMAN VERSION

# import math
# import numpy

# camera_pos = {'x': 0, 'y': 3.0338, 'z': 2}
# camera_resolution = {'x': 3280, 'y': 2464}
# camera_angle = math.radians(45);
# drone_rotation = math.radians(45);
# drone_mid_dist = camera_pos['z'] * math.tan(camera_angle)
# middle_pos = {'x': camera_pos['x'] + drone_mid_dist * math.sin(drone_rotation), 'y': camera_pos['y'] + drone_mid_dist * math.cos(drone_rotation)}

# HFOV = 62.2
# VFOV = 48.8

# x_prime = 2 * camera_pos['z'] * math.tan(math.radians(HFOV / 2))
# y_prime = 2 * camera_pos['z'] * math.tan(math.radians(VFOV / 2))

# bounding_box = {'x_min': 2301.284912109375, 'y_min': 1487.0400390625, 
#                 'x_max': 2487.232666015625, 'y_max': 1679.614013671875}

# local_pos = {'x_min': bounding_box['x_min'] / camera_resolution['x'], 
#              'y_min': bounding_box['y_min'] / camera_resolution['y'], 
#              'x_max': bounding_box['x_max'] / camera_resolution['x'], 
#              'y_max': bounding_box['y_max'] / camera_resolution['y']}

# mine_x_local = (local_pos['x_min'] + local_pos['x_max']) / 2
# mine_y_local = (local_pos['y_min'] + local_pos['y_max']) / 2

# x_local_dist = mine_x_local - 0.5
# y_local_dist = mine_y_local - 0.5

# x_global_dist = x_local_dist * x_prime
# y_global_dist = y_local_dist * y_prime


# mine_global_x = middle_pos['x'] + x_global_dist
# mine_global_y = middle_pos['y'] - y_global_dist

# print(f'mine_global_x: {mine_global_x}, mine_global_y: {mine_global_y}')

#AI VERSION

import math

def pixel_to_ground(u, v, cam_pos, heading, tilt, hfov, vfov):
    """
    u, v     : normalized YOLO coords in [0,1], (0,0) = top-left of image
    cam_pos  : (x, y, z), z = height above flat ground (meters)
    heading  : drone yaw in radians, 0 = north (+y), clockwise positive
    tilt     : camera angle from straight down, radians (0 = nadir, 90° = horizon)
    hfov/vfov: radians
    """
    # Pinhole ray through the pixel, camera frame: x = right, y = forward, z = up
    # (camera pointing straight down, image-up = forward)
    right   = (u - 0.5) * 2 * math.tan(hfov / 2)
    forward = -(v - 0.5) * 2 * math.tan(vfov / 2)
    up      = -1.0

    # Tilt the camera forward by `tilt` (rotation about the right axis)
    fwd_t = forward * math.cos(tilt) - up * math.sin(tilt)
    up_t  = forward * math.sin(tilt) + up * math.cos(tilt)

    if up_t >= 0:
        raise ValueError("Ray points at or above the horizon, never hits the ground")

    # Scale the ray so it reaches the ground
    s = cam_pos[2] / -up_t
    dist_right, dist_fwd = right * s, fwd_t * s

    # Rotate (right, forward) into world (x, y) using the drone heading
    dx = dist_right * math.cos(heading) + dist_fwd * math.sin(heading)
    dy = -dist_right * math.sin(heading) + dist_fwd * math.cos(heading)

    return cam_pos[0] + dx, cam_pos[1] + dy


# Your data
bb = dict(x_min=2301.284912109375, y_min=1487.0400390625,
          x_max=2487.232666015625, y_max=1679.614013671875)
res = dict(x=3280, y=2464)

u = (bb['x_min'] + bb['x_max']) / 2 / res['x']
v = (bb['y_min'] + bb['y_max']) / 2 / res['y']

pos = (0, 3.0338, 2)
args = (pos, math.radians(45), math.radians(45),
        math.radians(62.2), math.radians(48.8))

print("image center:", pixel_to_ground(0.5, 0.5, *args))
print("mine:        ", pixel_to_ground(u, v, *args))
