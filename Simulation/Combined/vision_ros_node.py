import ctypes
import math
import mmap
import os
import time

import cv2
import mujoco
import mujoco.viewer
import numpy as np
import ros3 as rose
from sim_core.logger import get_sector_logger

SHM_PATH = "/dev/shm/urc_sim_shm"
MAX_QPOS = 128
MAX_QVEL = 128

# ROS3 Topics
QUAD_TOPIC = "quad_aruco_detections"
ROVER_TOPIC = "rover_aruco_detections"
WRIST_TOPIC = "rover_wrist_detections"
ARM_CMD_TOPIC = "rover_arm_cmd"
TASK_SCORE_TOPIC = "urc_task_status"

# Camera & Vision Settings
WIDTH, HEIGHT = 640, 480
CAM_HZ = 12.0
QUAD_FOVY_DEG = 75.0
ROVER_FOVY_DEG = 78.0
WRIST_FOVY_DEG = 70.0
SHOW_VIEWER = os.environ.get("HEADLESS", "0") != "1"
SHOW_OPENCV_WINDOWS = False

# Marker outer physical widths (m) * inner black border ratio (200/280)
INNER_RATIO = 200.0 / 280.0
GROUND_OBJ_PTS = np.array([
    [-0.14 * INNER_RATIO,  0.14 * INNER_RATIO, 0.0],
    [ 0.14 * INNER_RATIO,  0.14 * INNER_RATIO, 0.0],
    [ 0.14 * INNER_RATIO, -0.14 * INNER_RATIO, 0.0],
    [-0.14 * INNER_RATIO, -0.14 * INNER_RATIO, 0.0],
], dtype=np.float32)

ROOF_OBJ_PTS = np.array([
    [-0.09 * INNER_RATIO,  0.09 * INNER_RATIO, 0.0],
    [ 0.09 * INNER_RATIO,  0.09 * INNER_RATIO, 0.0],
    [ 0.09 * INNER_RATIO, -0.09 * INNER_RATIO, 0.0],
    [-0.09 * INNER_RATIO, -0.09 * INNER_RATIO, 0.0],
], dtype=np.float32)


class SharedSimBuffer(ctypes.Structure):
    _align_ = 64
    _fields_ = [
        ("state_seq", ctypes.c_uint64),
        ("running", ctypes.c_uint32),
        ("nq", ctypes.c_uint32),
        ("nv", ctypes.c_uint32),
        ("_pad0", ctypes.c_uint32),
        ("sim_time", ctypes.c_double),
        ("qpos", ctypes.c_double * MAX_QPOS),
        ("qvel", ctypes.c_double * MAX_QVEL),
        ("usb_dist_m", ctypes.c_double),
        ("switch_rad", ctypes.c_double),
        ("rock_bin_dist_m", ctypes.c_double),
        ("usb_inserted", ctypes.c_uint8),
        ("switch_flipped", ctypes.c_uint8),
        ("rock_collected", ctypes.c_uint8),
        ("_pad1", ctypes.c_uint8 * 5),
        ("arm_cmd_seq", ctypes.c_uint64),
        ("arm_pose", ctypes.c_double * 5),
    ]


def make_camera_matrix(fovy_deg: float) -> np.ndarray:
    f_y = (HEIGHT / 2.0) / math.tan(math.radians(fovy_deg / 2.0))
    return np.array([
        [f_y, 0.0, WIDTH / 2.0],
        [0.0, f_y, HEIGHT / 2.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)


def detect_from_camera(renderer, data, cam_name, detector, cam_mat, dist_coeffs):
    renderer.update_scene(data, camera=cam_name)
    rgb = renderer.render()
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    proc = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8)).apply(gray)

    corners, ids, _ = detector.detectMarkers(proc)
    detections = []
    if ids is not None:
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            mid = int(marker_id)
            obj_pts = ROOF_OBJ_PTS if (cam_name == "down_cam" and mid == 0) else GROUND_OBJ_PTS
            pts = marker_corners.reshape(4, 2).astype(np.float32)
            ok, _, tvec = cv2.solvePnP(
                obj_pts, pts, cam_mat, dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if ok:
                x, y, z = tvec.flatten()
                detections.append([mid, float(x), float(y), float(z)])

    # Create annotated PiP thumbnail (RGB) for the main MuJoCo viewer
    thumb = cv2.resize(rgb, (213, 160), interpolation=cv2.INTER_AREA)
    if ids is not None:
        scale_x, scale_y = 213.0 / WIDTH, 160.0 / HEIGHT
        scaled_corners = [c * np.array([scale_x, scale_y], dtype=np.float32) for c in corners]
        cv2.aruco.drawDetectedMarkers(thumb, scaled_corners, ids)
    cv2.putText(thumb, cam_name, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

    return detections, thumb



def read_consistent_state(shm: SharedSimBuffer, data: mujoco.MjData, nq: int, nv: int) -> dict:
    """Lock-free seqlock read from C++ shared memory."""
    while True:
        seq1 = shm.state_seq
        if seq1 & 1:
            continue

        data.time = shm.sim_time
        ctypes.memmove(data.qpos.ctypes.data, ctypes.addressof(shm.qpos), nq * 8)
        ctypes.memmove(data.qvel.ctypes.data, ctypes.addressof(shm.qvel), nv * 8)

        status = {
            "usb_dist_m": round(float(shm.usb_dist_m), 4),
            "usb_inserted": bool(shm.usb_inserted),
            "switch_rad": round(float(shm.switch_rad), 3),
            "switch_flipped": bool(shm.switch_flipped),
            "rock_bin_dist_m": round(float(shm.rock_bin_dist_m), 4),
            "rock_collected": bool(shm.rock_collected),
        }

        seq2 = shm.state_seq
        if seq1 == seq2:
            return status


def main():
    log = get_sector_logger("vision_node")
    deadline = time.monotonic() + 5.0
    while not os.path.exists(SHM_PATH):
        if time.monotonic() > deadline:
            raise FileNotFoundError(f"Timed out waiting for {SHM_PATH} from C++ physics bridge.")
        time.sleep(0.05)

    fd = os.open(SHM_PATH, os.O_RDWR)
    mm = mmap.mmap(fd, ctypes.sizeof(SharedSimBuffer), mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
    shm = SharedSimBuffer.from_buffer(mm)

    model = mujoco.MjModel.from_xml_path("combined_world.xml")
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)

    quad_cam_mat = make_camera_matrix(QUAD_FOVY_DEG)
    rover_cam_mat = make_camera_matrix(ROVER_FOVY_DEG)
    wrist_cam_mat = make_camera_matrix(WRIST_FOVY_DEG)
    dist_coeffs = np.zeros((5, 1), dtype=np.float64)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters()
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 35
    params.adaptiveThreshWinSizeStep = 4
    params.minMarkerPerimeterRate = 0.005
    params.polygonalApproxAccuracyRate = 0.05
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(dictionary, params)

    node = rose.Node("vision_ros_node")
    quad_pub = node.publisher(QUAD_TOPIC, message_size=1024, rate=30)
    rover_pub = node.publisher(ROVER_TOPIC, message_size=1024, rate=30)
    wrist_pub = node.publisher(WRIST_TOPIC, message_size=1024, rate=30)
    score_pub = node.publisher(TASK_SCORE_TOPIC, message_size=512, rate=10)
    arm_sub = None
    last_arm_ts = 0.0

    viewer = mujoco.viewer.launch_passive(model, data) if SHOW_VIEWER else None
    cam_names = [
        ("down_cam", quad_pub, "Quad Downward Cam"),
        ("front_cam", rover_pub, "Rover Forward Cam"),
        ("wrist_cam", wrist_pub, "Rover Wrist Cam"),
    ]
    cam_idx = 0
    sub_cam_period = 1.0 / (CAM_HZ * len(cam_names))
    last_cam = 0.0
    last_score = 0.0
    last_sync = 0.0
    last_log = time.perf_counter()
    frames_rendered = 0
    latest_dets = {"down_cam": [], "front_cam": [], "wrist_cam": []}
    pip_frames = {}  # {"down_cam": thumb, "front_cam": thumb, "wrist_cam": thumb}

    log.info(f"Vision ROS Node attached to {SHM_PATH} (viewer={SHOW_VIEWER}, res={WIDTH}x{HEIGHT})")

    try:
        while node.ok() and shm.running == 1:
            if viewer is not None and not viewer.is_running():
                break

            if arm_sub is None:
                try:
                    arm_sub = node.subscriber(ARM_CMD_TOPIC)
                except Exception:
                    arm_sub = None

            if arm_sub is not None:
                arm_msg = arm_sub.recv(timeout=0.0) if hasattr(arm_sub, "recv") else arm_sub.read()
                if isinstance(arm_msg, dict):
                    ts = float(arm_msg.get("ts", 0.0))
                    pose = arm_msg.get("pose")
                    if ts > last_arm_ts and pose and len(pose) >= 5:
                        last_arm_ts = ts
                        for i in range(5):
                            shm.arm_pose[i] = float(pose[i])
                        shm.arm_cmd_seq += 1

            status = read_consistent_state(shm, data, model.nq, model.nv)
            mujoco.mj_forward(model, data)

            now = time.perf_counter()
            if now - last_score >= 0.1:
                last_score = now
                score_pub.publish(status)

            if now - last_cam >= sub_cam_period:
                last_cam = now
                cname, pub, wtitle = cam_names[cam_idx]
                cmat = quad_cam_mat if cname == "down_cam" else (
                    rover_cam_mat if cname == "front_cam" else wrist_cam_mat
                )
                dets, thumb = detect_from_camera(renderer, data, cname, detector, cmat, dist_coeffs)
                pub.publish(dets)
                pip_frames[cname] = thumb
                latest_dets[cname] = dets
                frames_rendered += 1
                cam_idx = (cam_idx + 1) % len(cam_names)

            if viewer is not None and (now - last_sync >= 1.0 / 30.0):
                last_sync = now
                if pip_frames and hasattr(viewer, "set_images"):
                    vp_w, vp_h = 213, 160
                    # Query actual framebuffer width from viewer.viewport; fallback to 1920
                    vp = getattr(viewer, "viewport", None)
                    win_w = vp.width if (vp is not None and getattr(vp, "width", 0) > 0) else 1920
                    # Offset 285px from the right edge so it sits cleanly beside the right UI panel
                    x_pos = max(0, win_w - vp_w - 285)
                    overlays = []
                    for idx, key in enumerate(("down_cam", "front_cam", "wrist_cam")):
                        if key in pip_frames:
                            rect = mujoco.MjrRect(x_pos, idx * (vp_h + 4), vp_w, vp_h)
                            overlays.append((rect, pip_frames[key]))
                    if overlays:
                        viewer.set_images(overlays)
                viewer.sync()

            if now - last_log >= 2.0:
                cam_fps = frames_rendered / (now - last_log)
                log.info(
                    f"sim_t={data.time:.2f}s | cam_fps={cam_fps:.1f} | "
                    f"down={latest_dets['down_cam']} front={latest_dets['front_cam']} wrist={latest_dets['wrist_cam']}"
                )
                frames_rendered = 0
                last_log = now

            time.sleep(0.005)
    finally:
        log.info("Shutting down Vision ROS Node.")
        if viewer is not None:
            viewer.close()
        renderer.close()
        if SHOW_OPENCV_WINDOWS:
            cv2.destroyAllWindows()
        del shm
        mm.close()
        os.close(fd)


if __name__ == "__main__":
    main()
