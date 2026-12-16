import math
from sim_core.joystick import apply_deadzone
from sim_core.vision_math import camera_to_ned, wrap_angle


def test_deadzone():
    assert apply_deadzone(0.05) == 0.0
    assert apply_deadzone(-0.11) == 0.0
    assert math.isclose(apply_deadzone(1.0), 1.0)
    assert math.isclose(apply_deadzone(-1.0), -1.0)


def test_camera_to_ned_downward():
    # Drone at (10N, 5E) facing North (yaw=0), marker 2m ahead (-cam_y=2) and 1m right (cam_x=1)
    n, e = camera_to_ned((10.0, 5.0, -3.0), 0.0, cam_x=1.0, cam_y=-2.0, cam_z=3.0, mount="down")
    assert math.isclose(n, 12.0, abs_tol=1e-6)
    assert math.isclose(e, 6.0, abs_tol=1e-6)


def test_camera_to_ned_forward_east():
    # Rover at (0N, 0E) facing East (yaw=pi/2), marker 4m straight ahead (cam_z=4)
    n, e = camera_to_ned((0.0, 0.0, 0.0), math.pi / 2.0, cam_x=0.0, cam_y=0.0, cam_z=4.0, mount="front")
    assert math.isclose(n, 0.0, abs_tol=1e-6)
    assert math.isclose(e, 4.0, abs_tol=1e-6)


def test_wrap_angle():
    assert math.isclose(wrap_angle(3 * math.pi), math.pi, abs_tol=1e-6)
    assert math.isclose(wrap_angle(-3 * math.pi / 2), math.pi / 2, abs_tol=1e-6)
