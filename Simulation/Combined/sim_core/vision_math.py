import math


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def camera_to_ned(
    vehicle_pos_ned: tuple[float, float, float],
    vehicle_yaw_rad: float,
    cam_x: float,
    cam_y: float,
    cam_z: float,
    mount: str = "down",
) -> tuple[float, float]:
    """
    Convert OpenCV camera-frame marker coordinates (cam_x right, cam_y down, cam_z depth)
    into local NED (North, East) ground coordinates.
    """
    if mount == "down":
        # Downward camera aligned with body FRD: -cam_y is body forward, +cam_x is body right
        body_fwd = -cam_y
        body_right = cam_x
    else:
        # Forward-facing camera: +cam_z is body forward, +cam_x is body right
        body_fwd = cam_z
        body_right = cam_x

    cos_y = math.cos(vehicle_yaw_rad)
    sin_y = math.sin(vehicle_yaw_rad)
    north = vehicle_pos_ned[0] + body_fwd * cos_y - body_right * sin_y
    east = vehicle_pos_ned[1] + body_fwd * sin_y + body_right * cos_y
    return north, east
