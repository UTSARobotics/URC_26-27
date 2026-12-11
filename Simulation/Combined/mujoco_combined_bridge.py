import json
import math
import select
import socket
import struct
import threading
import time

import cv2
import mujoco
import mujoco.viewer
import numpy as np
import ros3 as rose
from scipy.spatial.transform import Rotation

LISTEN_IP = "0.0.0.0"
QUAD_PORT = 9002
ROVER_PORT = 9012

# ROS3 Topics
QUAD_TOPIC = "quad_aruco_detections"
ROVER_TOPIC = "rover_aruco_detections"
WRIST_TOPIC = "rover_wrist_detections"
ARM_CMD_TOPIC = "rover_arm_cmd"
TASK_SCORE_TOPIC = "urc_task_status"

# Camera & Vision Settings
WIDTH, HEIGHT = 320, 240
CAM_HZ = 10.0
QUAD_FOVY_DEG = 75.0
ROVER_FOVY_DEG = 78.0
WRIST_FOVY_DEG = 70.0
MARKER_SIZE = 0.28 * (200.0 / 280.0)
SHOW_OPENCV_WINDOWS = False

# Actuator Control Indices (data.ctrl)
CTRL_ARM_YAW = 8
CTRL_ARM_SHOULDER = 9
CTRL_ARM_ELBOW = 10
CTRL_ARM_WRIST = 11
CTRL_GRIP_LEFT = 12
CTRL_GRIP_RIGHT = 13

# Default Stowed Arm Pose: [yaw, shoulder, elbow, wrist_pitch, grip_open_m]
ARM_HOME_POSE = [0.0, -0.85, 1.45, -0.60, 0.030]

ENU_TO_NED = np.array([
    [0.0, 1.0,  0.0],
    [1.0, 0.0,  0.0],
    [0.0, 0.0, -1.0],
])
FLU_TO_FRD = np.diag([1.0, -1.0, -1.0])


def unpack_pwms(packet):
    if len(packet) < 8:
        return None
    magic = struct.unpack_from("<H", packet, 0)[0]
    if magic == 18458 and len(packet) >= 40:
        count = 16
    elif magic == 29569 and len(packet) >= 72:
        count = 32
    else:
        return None
    return struct.unpack_from(f"<{count}H", packet, 8)


def apply_quad_pwm(packet, data):
    pwms = unpack_pwms(packet)
    if pwms is None:
        return
    for i in range(4):
        thrust = (pwms[i] - 1000) / 1000.0
        data.ctrl[i] = max(0.0, min(1.0, thrust))


def apply_rover_pwm(packet, data):
    pwms = unpack_pwms(packet)
    if pwms is None or len(pwms) < 3:
        return
    raw_steer = pwms[0] if pwms[0] >= 1050 else 1500
    raw_throt = pwms[2] if pwms[2] >= 1050 else 1500

    steer = max(-1.0, min(1.0, (raw_steer - 1500.0) / 400.0))
    throttle = max(-1.0, min(1.0, (raw_throt - 1500.0) / 400.0))

    if abs(steer) < 0.03:
        steer = 0.0
    if abs(throttle) < 0.03:
        throttle = 0.0

    left_cmd = max(-1.0, min(1.0, throttle + 0.85 * steer))
    right_cmd = max(-1.0, min(1.0, throttle - 0.85 * steer))

    data.ctrl[4] = left_cmd   # motor_fl
    data.ctrl[5] = right_cmd  # motor_fr
    data.ctrl[6] = left_cmd   # motor_rl
    data.ctrl[7] = right_cmd  # motor_rr


def apply_arm_pose(data, pose):
    """Apply [yaw, shoulder, elbow, wrist_pitch, grip_open_m] to data.ctrl[8..13]."""
    if len(pose) < 5:
        return
    data.ctrl[CTRL_ARM_YAW] = float(np.clip(pose[0], -2.6, 2.6))
    data.ctrl[CTRL_ARM_SHOULDER] = float(np.clip(pose[1], -1.4, 1.4))
    data.ctrl[CTRL_ARM_ELBOW] = float(np.clip(pose[2], -2.2, 2.2))
    data.ctrl[CTRL_ARM_WRIST] = float(np.clip(pose[3], -1.8, 1.8))
    grip = float(np.clip(pose[4], 0.0, 0.035))
    data.ctrl[CTRL_GRIP_LEFT] = grip
    data.ctrl[CTRL_GRIP_RIGHT] = grip


def build_sensor_json(model, data, body_id, qvel_adr, gyro_id, accel_id):
    pos_ned = ENU_TO_NED @ data.xpos[body_id]
    vel_ned = ENU_TO_NED @ data.qvel[qvel_adr:qvel_adr + 3]

    gyro_start = model.sensor_adr[gyro_id]
    gyro_frd = FLU_TO_FRD @ data.sensordata[gyro_start:gyro_start + 3]

    accel_start = model.sensor_adr[accel_id]
    accel_frd = FLU_TO_FRD @ data.sensordata[accel_start:accel_start + 3]

    R_world_body = data.xmat[body_id].reshape(3, 3)
    R_ned_frd = ENU_TO_NED @ R_world_body @ FLU_TO_FRD
    q_xyzw = Rotation.from_matrix(R_ned_frd).as_quat()
    q_wxyz = [q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]]

    packet = {
        "timestamp": float(data.time),
        "imu": {
            "gyro": [float(v) for v in gyro_frd],
            "accel_body": [float(v) for v in accel_frd],
        },
        "position": [float(v) for v in pos_ned],
        "velocity": [float(v) for v in vel_ned],
        "quaternion": [float(v) for v in q_wxyz],
    }
    return json.dumps(packet).encode("utf-8") + b"\n"


def make_camera_matrix(fovy_deg):
    f_y = (HEIGHT / 2.0) / math.tan(math.radians(fovy_deg / 2.0))
    return np.array([
        [f_y, 0.0, WIDTH / 2.0],
        [0.0, f_y, HEIGHT / 2.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)


def detect_from_camera(renderer, data, cam_name, detector, obj_pts, cam_mat, dist_coeffs, win_title=None):
    renderer.update_scene(data, camera=cam_name)
    rgb = renderer.render()
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    proc = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8)).apply(gray)

    corners, ids, _ = detector.detectMarkers(proc)
    detections = []
    if ids is not None:
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            pts = marker_corners.reshape(4, 2).astype(np.float32)
            ok, _, tvec = cv2.solvePnP(
                obj_pts, pts, cam_mat, dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if ok:
                x, y, z = tvec.flatten()
                detections.append([int(marker_id), float(x), float(y), float(z)])

    if SHOW_OPENCV_WINDOWS and win_title:
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
        cv2.imshow(win_title, bgr)

    return detections


class SharedSimState:
    """Thread-safe snapshot buffer for decoupling physics lockstep from offscreen rendering."""

    def __init__(self, model):
        self.lock = threading.Lock()
        self.qpos = np.zeros(model.nq, dtype=np.float64)
        self.qvel = np.zeros(model.nv, dtype=np.float64)
        self.sim_time = 0.0
        self.quad_dets = []
        self.rover_dets = []
        self.wrist_dets = []
        self.running = True


def camera_worker(model, shared, quad_pub, rover_pub, wrist_pub, node):
    """Background worker owning its own MjData and OpenGL Renderer."""
    cam_data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)

    quad_cam_mat = make_camera_matrix(QUAD_FOVY_DEG)
    rover_cam_mat = make_camera_matrix(ROVER_FOVY_DEG)
    wrist_cam_mat = make_camera_matrix(WRIST_FOVY_DEG)
    dist_coeffs = np.zeros((5, 1), dtype=np.float64)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters()
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 53
    params.adaptiveThreshWinSizeStep = 5
    params.minMarkerPerimeterRate = 0.01
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(dictionary, params)

    half = MARKER_SIZE / 2.0
    obj_pts = np.array([
        [-half,  half, 0.0],
        [ half,  half, 0.0],
        [ half, -half, 0.0],
        [-half, -half, 0.0],
    ], dtype=np.float32)

    period = 1.0 / CAM_HZ
    try:
        while shared.running and node.ok():
            t0 = time.perf_counter()

            with shared.lock:
                cam_data.qpos[:] = shared.qpos
                cam_data.qvel[:] = shared.qvel
                cam_data.time = shared.sim_time

            mujoco.mj_forward(model, cam_data)

            q_dets = detect_from_camera(
                renderer, cam_data, "down_cam", detector, obj_pts,
                quad_cam_mat, dist_coeffs, "Quad Downward Cam"
            )
            r_dets = detect_from_camera(
                renderer, cam_data, "front_cam", detector, obj_pts,
                rover_cam_mat, dist_coeffs, "Rover Forward Cam"
            )
            w_dets = detect_from_camera(
                renderer, cam_data, "wrist_cam", detector, obj_pts,
                wrist_cam_mat, dist_coeffs, "Rover Wrist Cam"
            )

            quad_pub.publish(q_dets)
            rover_pub.publish(r_dets)
            wrist_pub.publish(w_dets)

            with shared.lock:
                shared.quad_dets = q_dets
                shared.rover_dets = r_dets
                shared.wrist_dets = w_dets

            if SHOW_OPENCV_WINDOWS:
                cv2.waitKey(1)

            elapsed = time.perf_counter() - t0
            if elapsed < period:
                time.sleep(period - elapsed)
    finally:
        renderer.close()
        if SHOW_OPENCV_WINDOWS:
            cv2.destroyAllWindows()


def evaluate_task_status(model, data, site_ids, switch_jnt_id):
    """Evaluate live URC competition task metrics from MuJoCo sites & joints."""
    usb_tip = data.site_xpos[site_ids["usb_tip"]]
    usb_port = data.site_xpos[site_ids["usb_port"]]
    usb_dist = float(np.linalg.norm(usb_tip - usb_port))

    rock_pos = data.site_xpos[site_ids["rock"]]
    bin_pos = data.site_xpos[site_ids["bin"]]
    rock_bin_dist = float(np.linalg.norm(rock_pos - bin_pos))

    switch_qpos = float(data.qpos[model.jnt_qposadr[switch_jnt_id]])

    return {
        "usb_dist_m": round(usb_dist, 4),
        "usb_inserted": bool(usb_dist < 0.030),
        "switch_rad": round(switch_qpos, 3),
        "switch_flipped": bool(abs(switch_qpos) > 0.35),
        "rock_bin_dist_m": round(rock_bin_dist, 4),
        "rock_collected": bool(rock_bin_dist < 0.080),
    }


def main():
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("Install opencv-contrib-python in your active virtual environment.")

    model = mujoco.MjModel.from_xml_path("combined_world.xml")
    data = mujoco.MjData(model)

    # Move arm to stowed pose and settle initial floor contact forces before EKF3 reads packet 1
    apply_arm_pose(data, ARM_HOME_POSE)
    for _ in range(250):
        mujoco.mj_step(model, data)
    data.time = 0.0

    quad_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "quadcopter")
    rover_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "rover")

    quad_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "quad_root")
    rover_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rover_root")
    quad_qvel_adr = model.jnt_dofadr[quad_jnt]
    rover_qvel_adr = model.jnt_dofadr[rover_jnt]

    quad_gyro = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "quad_gyro")
    quad_accel = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "quad_accel")
    rover_gyro = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "rover_gyro")
    rover_accel = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "rover_accel")

    site_ids = {
        "usb_tip": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "usb_tip_site"),
        "usb_port": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "usb_port_site"),
        "rock": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "rock_center_site"),
        "bin": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "sample_bin_site"),
    }
    switch_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "panel_switch_joint")

    node = rose.Node("combined_world_bridge")
    quad_pub = node.publisher(QUAD_TOPIC, message_size=1024, rate=30)
    rover_pub = node.publisher(ROVER_TOPIC, message_size=1024, rate=30)
    wrist_pub = node.publisher(WRIST_TOPIC, message_size=1024, rate=30)
    score_pub = node.publisher(TASK_SCORE_TOPIC, message_size=512, rate=10)
    arm_sub = None

    shared = SharedSimState(model)
    with shared.lock:
        shared.qpos[:] = data.qpos
        shared.qvel[:] = data.qvel

    cam_thread = threading.Thread(
        target=camera_worker,
        args=(model, shared, quad_pub, rover_pub, wrist_pub, node),
        daemon=True,
    )
    cam_thread.start()

    quad_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    quad_sock.bind((LISTEN_IP, QUAD_PORT))
    quad_sock.setblocking(False)

    rover_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rover_sock.bind((LISTEN_IP, ROVER_PORT))
    rover_sock.setblocking(False)

    print(f"Combined MuJoCo Bridge listening on Quad:{QUAD_PORT} & Rover:{ROVER_PORT}")
    print(f"Publishing '{QUAD_TOPIC}', '{ROVER_TOPIC}', '{WRIST_TOPIC}', '{TASK_SCORE_TOPIC}'")

    quad_addr = None
    rover_addr = None
    quad_ready = False
    rover_ready = False
    last_arm_ts = 0.0

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            last_sync = time.perf_counter()
            last_score = time.perf_counter()
            last_report = 0.0

            while viewer.is_running() and node.ok():
                # Poll incoming Rover Arm commands over ROS3
                if arm_sub is None:
                    try:
                        arm_sub = node.subscriber(ARM_CMD_TOPIC)
                    except Exception:
                        arm_sub = None

                if arm_sub is not None:
                    arm_msg = arm_sub.recv(timeout=0.0) if hasattr(arm_sub, "recv") else arm_sub.read()
                    if isinstance(arm_msg, dict):
                        ts = float(arm_msg.get("ts", 0.0))
                        if ts > last_arm_ts and "pose" in arm_msg:
                            last_arm_ts = ts
                            apply_arm_pose(data, arm_msg["pose"])

                readable, _, _ = select.select([quad_sock, rover_sock], [], [], 0.001)
                for s in readable:
                    while True:
                        try:
                            pkt, addr = s.recvfrom(2048)
                            if s is quad_sock:
                                apply_quad_pwm(pkt, data)
                                quad_addr = addr
                                quad_ready = True
                            else:
                                apply_rover_pwm(pkt, data)
                                rover_addr = addr
                                rover_ready = True
                        except BlockingIOError:
                            break

                can_step = (
                    (quad_ready and rover_ready)
                    or (quad_ready and rover_addr is None)
                    or (rover_ready and quad_addr is None)
                )

                if can_step:
                    mujoco.mj_step(model, data)

                    with shared.lock:
                        shared.qpos[:] = data.qpos
                        shared.qvel[:] = data.qvel
                        shared.sim_time = data.time

                    if quad_ready and quad_addr is not None:
                        msg = build_sensor_json(
                            model, data, quad_body, quad_qvel_adr, quad_gyro, quad_accel
                        )
                        quad_sock.sendto(msg, quad_addr)
                        quad_ready = False

                    if rover_ready and rover_addr is not None:
                        msg = build_sensor_json(
                            model, data, rover_body, rover_qvel_adr, rover_gyro, rover_accel
                        )
                        rover_sock.sendto(msg, rover_addr)
                        rover_ready = False

                now = time.perf_counter()
                if now - last_score >= 0.1:
                    last_score = now
                    score_pub.publish(evaluate_task_status(model, data, site_ids, switch_jnt_id))

                if now - last_sync >= 1.0 / 30.0:
                    viewer.sync()
                    last_sync = now

                now_mono = time.monotonic()
                if now_mono - last_report >= 1.0:
                    with shared.lock:
                        q_dets = list(shared.quad_dets)
                        r_dets = list(shared.rover_dets)
                        w_dets = list(shared.wrist_dets)
                    q_pos = data.xpos[quad_body].round(2)
                    r_pos = data.xpos[rover_body][:2].round(2)
                    print(
                        f"Quad pos={q_pos} det={q_dets} | "
                        f"Rover pos={r_pos} front={r_dets} wrist={w_dets}"
                    )
                    last_report = now_mono
    finally:
        shared.running = False
        cam_thread.join(timeout=1.5)
        quad_sock.close()
        rover_sock.close()


if __name__ == "__main__":
    main()
