import json
import math
import socket
import struct
import time

import cv2
import mujoco
import mujoco.viewer
import numpy as np
import ros3 as rose
from scipy.spatial.transform import Rotation


LISTEN_IP = "0.0.0.0"
LISTEN_PORT = 9002

# Computer Vision & ROS3 Settings
TOPIC = "aruco_detections"
CAMERA_NAME = "down_cam"
WIDTH, HEIGHT = 640, 480
FOVY_DEG = 75.0
MARKER_SIZE = 0.24 * (200.0 / 280.0)
CAM_HZ = 15.0               # 15 Hz keeps lockstep latency low for ArduPilot SITL
SHOW_OPENCV_WINDOW = True  # Press '[' or ']' in the MuJoCo window to switch to down_cam, esc to exit


def apply_pwm_packet(packet, data, model):
    """Decode an ArduPilot PWM packet and apply its first four channels."""
    if len(packet) < 8:
        return

    magic = struct.unpack_from("<H", packet, 0)[0]

    if magic == 18458 and len(packet) >= 40:
        channel_count = 16
    elif magic == 29569 and len(packet) >= 72:
        channel_count = 32
    else:
        return

    pwms = struct.unpack_from(f"<{channel_count}H", packet, 8)

    for i in range(min(4, model.nu, len(pwms))):
        thrust = (pwms[i] - 1000) / 1000.0
        data.ctrl[i] = max(0.0, min(1.0, thrust))


def main():
    if not hasattr(cv2, "aruco"):
        raise RuntimeError(
            "OpenCV ArUco is unavailable. Install opencv-contrib-python "
            "in the active virtual environment."
        )

    model = mujoco.MjModel.from_xml_path("quadcopter.xml")
    data = mujoco.MjData(model)

    body_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_BODY, "quadcopter"
    )
    gyro_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_SENSOR, "gyro"
    )
    accel_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_SENSOR, "accelerometer"
    )

    for name, obj_id in (
        ("body 'quadcopter'", body_id),
        ("sensor 'gyro'", gyro_id),
        ("sensor 'accelerometer'", accel_id),
    ):
        if obj_id < 0:
            raise ValueError(f"Could not find {name} in quadcopter.xml")

    # Offscreen renderer & synthetic camera intrinsics
    renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)
    f_y = (HEIGHT / 2.0) / math.tan(math.radians(FOVY_DEG / 2.0))
    camera_matrix = np.array([
        [f_y, 0.0, WIDTH / 2.0],
        [0.0, f_y, HEIGHT / 2.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    dist_coeffs = np.zeros((5, 1), dtype=np.float64)

    # ArUco detector & 3D marker geometry
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters()
    parameters.adaptiveThreshWinSizeMin = 3
    parameters.adaptiveThreshWinSizeMax = 53
    parameters.adaptiveThreshWinSizeStep = 5
    parameters.minMarkerPerimeterRate = 0.01
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(dictionary, parameters)

    half = MARKER_SIZE / 2.0
    object_points = np.array([
        [-half,  half, 0.0],
        [ half,  half, 0.0],
        [ half, -half, 0.0],
        [-half, -half, 0.0],
    ], dtype=np.float32)

    # ROS3 publisher
    node = rose.Node("quad_aruco_publisher")
    publisher = node.publisher(TOPIC, message_size=1024, rate=30)

    # Convert MuJoCo world ENU -> ArduPilot world NED.
    ENU_TO_NED = np.array([
        [0.0, 1.0,  0.0],
        [1.0, 0.0,  0.0],
        [0.0, 0.0, -1.0],
    ])

    # Convert MuJoCo body FLU -> ArduPilot body FRD.
    FLU_TO_FRD = np.diag([1.0, -1.0, -1.0])

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_IP, LISTEN_PORT))
    sock.settimeout(0.05)

    print(f"MuJoCo bridge listening on UDP {LISTEN_PORT}")
    print(f"Publishing ArUco 3D detections on '{TOPIC}' at {CAM_HZ:.0f} Hz")
    print("Tip: Press '[' or ']' in the MuJoCo window to switch to 'down_cam'")

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            last_sync = time.perf_counter()
            last_cam = time.perf_counter()
            last_report = 0.0
            latest_detections = []

            while viewer.is_running() and node.ok():
                try:
                    packet, reply_addr = sock.recvfrom(2048)
                except socket.timeout:
                    now = time.perf_counter()
                    if now - last_sync >= 1.0 / 60.0:
                        viewer.sync()
                        last_sync = now
                    continue

                apply_pwm_packet(packet, data, model)

                # Advance MuJoCo by 1 step per ArduPilot lockstep packet.
                mujoco.mj_step(model, data)

                # Position: MuJoCo world ENU -> ArduPilot world NED.
                pos_ned = ENU_TO_NED @ data.xpos[body_id]

                # Translational velocity in world NED.
                vel_ned = ENU_TO_NED @ data.qvel[:3]

                # Body-frame IMU sensors: FLU -> FRD.
                gyro_start = model.sensor_adr[gyro_id]
                gyro_flu = data.sensordata[gyro_start:gyro_start + 3]
                gyro_frd = FLU_TO_FRD @ gyro_flu

                accel_start = model.sensor_adr[accel_id]
                accel_flu = data.sensordata[accel_start:accel_start + 3]
                accel_frd = FLU_TO_FRD @ accel_flu

                # Orientation: FRD-body -> NED-world (w, x, y, z).
                R_world_body = data.xmat[body_id].reshape(3, 3)
                R_ned_frd = ENU_TO_NED @ R_world_body @ FLU_TO_FRD
                q_xyzw = Rotation.from_matrix(R_ned_frd).as_quat()
                q_wxyz = [q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]]

                sensor_packet = {
                    "timestamp": float(data.time),
                    "imu": {
                        "gyro": [float(v) for v in gyro_frd],
                        "accel_body": [float(v) for v in accel_frd],
                    },
                    "position": [float(v) for v in pos_ned],
                    "velocity": [float(v) for v in vel_ned],
                    "quaternion": [float(v) for v in q_wxyz],
                }

                # Reply immediately to ArduPilot before running camera rendering
                message = json.dumps(sensor_packet).encode("utf-8") + b"\n"
                sock.sendto(message, reply_addr)

                now = time.perf_counter()

                # Render & run ArUco detection at CAM_HZ
                if now - last_cam >= 1.0 / CAM_HZ:
                    last_cam = now
                    renderer.update_scene(data, camera=CAMERA_NAME)
                    rgb_frame = renderer.render()
                    gray = cv2.cvtColor(rgb_frame, cv2.COLOR_RGB2GRAY)
                    processed = cv2.createCLAHE(
                        clipLimit=3.0, tileGridSize=(8, 8)
                    ).apply(gray)

                    corners, ids, _ = detector.detectMarkers(processed)
                    detections = []

                    if ids is not None:
                        for marker_corners, marker_id in zip(corners, ids.flatten()):
                            points = marker_corners.reshape(4, 2)
                            success, rvec, tvec = cv2.solvePnP(
                                object_points,
                                points.astype(np.float32),
                                camera_matrix,
                                dist_coeffs,
                                flags=cv2.SOLVEPNP_IPPE_SQUARE,
                            )

                            if success:
                                x, y, z = tvec.flatten()
                                detections.append([
                                    int(marker_id),
                                    float(x),
                                    float(y),
                                    float(z),
                                ])

                    latest_detections = detections
                    publisher.publish(detections)

                    if SHOW_OPENCV_WINDOW:
                        frame = cv2.cvtColor(rgb_frame, cv2.COLOR_RGB2BGR)
                        if ids is not None:
                            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                        cv2.imshow("Quadcopter Downward Camera", frame)
                        cv2.waitKey(1)

                now_mono = time.monotonic()
                if now_mono - last_report >= 1.0:
                    det_str = (
                        f"aruco={latest_detections}"
                        if latest_detections
                        else "aruco=none"
                    )
                    print(
                        f"ctrl={data.ctrl[:4].round(2)} "
                        f"pos={data.qpos[:3].round(2)} "
                        f"{det_str}"
                    )
                    last_report = now_mono

                if now - last_sync >= 1.0 / 60.0:
                    viewer.sync()
                    last_sync = now
    finally:
        renderer.close()
        if SHOW_OPENCV_WINDOW:
            cv2.destroyAllWindows()
        sock.close()


if __name__ == "__main__":
    main()
