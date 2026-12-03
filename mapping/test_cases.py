import math
from angled_mine_math import mine_position   # your function's file

TRUE = (4.1072, 1.2298)
TOLERANCE = 0.06  
CASES = [
    (0.497172, 0.551299, 9.2162, 2.2174, 13.0143, 24.305, 100.652),
    (0.477212, 0.483891, 13.1053, -2.1925, 17.4240, 27.955, 65.819),
    (0.422252, 0.414990, 3.6271, -3.6271, 15.4785, 12.240, 336.296),
    (0.489261, 0.523327, 0.9129, 2.0290, 15.8457, 12.856, 252.125),
    (0.531139, 0.582938, 1.1374, 1.1538, 17.3624, 13.702, 284.489),
    (0.530090, 0.556590, 4.7380, 1.2679, 15.7200, 3.922, 157.726),
    (0.479047, 0.441581, 5.9262, -4.8744, 14.7739, 20.204, 13.015),
    (0.569355, 0.579965, 5.1334, -0.9283, 12.8533, 13.454, 52.238),
    (0.553171, 0.475551, 5.9643, 2.4945, 16.6843, 5.451, 152.902),
    (0.403879, 0.592351, 4.7571, -0.5366, 13.4402, 9.227, 324.431),
]

def error_for(case):
    x, y = mine_position(*case)
    return x, y, math.hypot(x - TRUE[0], y - TRUE[1])


def test_mine_position():
    for case in CASES:
        _, _, err = error_for(case)
        assert err < TOLERANCE


if __name__ == "__main__":
    for i, case in enumerate(CASES):
        x, y, err = error_for(case)
        status = "PASS" if err < TOLERANCE else "FAIL"
        print(f"image {i}: ({x:.4f}, {y:.4f})  error {err:.4f} m  {status}")