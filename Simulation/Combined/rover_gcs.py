import curses
import fcntl
import math
import os
import struct
import time

import ros3 as rose
from pymavlink import mavutil

# Connection & Control Settings
MAVLINK_CONN = "tcp:127.0.0.1:5770"
JOY_DEVICE = "/dev/input/js0"

VEHICLE_ID = "rover"
OTHER_VEHICLE_ID = "quad"
ACTIVE_LOCK_FILE = "/tmp/urc_active_vehicle"
BTN_R2 = 7

# Topics
ROS_TOPIC = "rover_aruco_detections"
WRIST_TOPIC = "rover_wrist_detections"
CMD_TOPIC = "urc_vehicle_cmd"
ARM_CMD_TOPIC = "rover_arm_cmd"
TASK_SCORE_TOPIC = "urc_task_status"
RENDEZVOUS_TOL_M = 0.60

# Rover Speeds (m/s and rad/s)
MAX_FWD_SPEED = 1.6
MAX_YAW_RATE = math.radians(75.0)
DEADZONE = 0.12
KEY_HOLD_TIMEOUT = 0.25

# Vision Servoing Gains (Forward camera: +cam_x is right in image, cam_z is range)
KP_STEER = 1.35
KP_APPROACH = 0.75
MAX_AUTO_SPEED = 0.85
MAX_AUTO_YAW = math.radians(55.0)

# Known Marker Coordinates in ArduRover Local NED (North, East) for Auto-Tour
MARKER_WAYPOINTS_NED = [
    (3.0, 0.0),     # ID 0 (North)
    (0.0, 3.5),     # ID 1 (East)
    (3.0, -2.5),    # ID 2 (North-West)
    (-3.0, 0.0),    # ID 3 (South)
]

# Competition Task Waypoints in ArduRover Local NED (North, East)
USB_STATION_NED = (2.15, 2.15)
SOIL_ZONE_NED = (-2.10, -2.10)

# Preset Arm Poses: [yaw, shoulder, elbow, wrist_pitch, grip_width_m]
ARM_PRESETS = {
    "STOW":      [0.0, -0.85,  1.45, -0.60, 0.030],
    "PRE_GRASP": [0.0,  0.35,  0.55, -0.90, 0.035],
    "USB_ALIGN": [0.0,  0.20,  0.30, -0.50, 0.005],
    "SOIL_DIG":  [0.0,  0.75,  0.45, -1.20, 0.035],
    "BIN_DROP":  [2.35, -0.35, 1.15, -0.80, 0.035],
}

# Linux Joystick ioctl constants
JSIOCGNAME = lambda len_: 0x80006A13 | (len_ << 16)
JSIOCGAXES = 0x80016A11
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

def apply_deadzone(val: float, dz: float = DEADZONE) -> float:
    if abs(val) < dz:
        return 0.0
    sign = 1.0 if val > 0 else -1.0
    return sign * (abs(val) - dz) / (1.0 - dz)

def get_active_vehicle() -> str:
    try:
        with open(ACTIVE_LOCK_FILE, "r") as f:
            val = f.read().strip()
            if val in ("quad", "rover"):
                return val
    except OSError:
        pass
    set_active_vehicle("quad")
    return "quad"

def set_active_vehicle(vehicle: str):
    try:
        with open(ACTIVE_LOCK_FILE, "w") as f:
            f.write(vehicle)
    except OSError:
        pass

class LinuxJoystick:
    """Zero-dependency reader for PS3 / Linux /dev/input/js0."""

    def __init__(self, device: str = JOY_DEVICE):
        self.device = device
        self.fd = None
        self.name = "None (Keyboard WASD)"
        self.axes = {}
        self.num_axes = 0
        self.last_probe = 0.0
        self.try_open()

    def try_open(self):
        if get_active_vehicle() != VEHICLE_ID:
            self.name = "Inactive (Press R2 or Tab to claim)"
            return
        if self.fd is not None or not os.path.exists(self.device):
            return
        try:
            self.fd = os.open(self.device, os.O_RDONLY | os.O_NONBLOCK)
            buf = bytearray(128)
            fcntl.ioctl(self.fd, JSIOCGNAME(len(buf)), buf)
            self.name = buf.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            ax_buf = bytearray(1)
            fcntl.ioctl(self.fd, JSIOCGAXES, ax_buf)
            self.num_axes = ax_buf[0]
            self.axes = {i: 0.0 for i in range(self.num_axes)}
        except OSError:
            self.close()

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
        self.axes.clear()
        self.num_axes = 0
        self.name = "None (Keyboard WASD)"

    def poll(self) -> list[int]:
        if get_active_vehicle() != VEHICLE_ID:
            if self.fd is not None:
                self.close()
            self.name = "Inactive (Press R2 or Tab to claim)"
            return []

        now = time.monotonic()
        if self.fd is None:
            if now - self.last_probe >= 0.25:
                self.last_probe = now
                self.try_open()
            return []

        pressed_buttons = []
        event_size = struct.calcsize("IhBB")
        while True:
            try:
                raw = os.read(self.fd, event_size)
                if len(raw) < event_size:
                    break
                _, value, ev_type, number = struct.unpack("IhBB", raw)
                base_type = ev_type & ~JS_EVENT_INIT
                if base_type == JS_EVENT_AXIS:
                    self.axes[number] = max(-1.0, min(1.0, value / 32767.0))
                elif base_type == JS_EVENT_BUTTON and not (ev_type & JS_EVENT_INIT):
                    if value == 1:
                        pressed_buttons.append(number)
            except BlockingIOError:
                break
            except OSError:
                self.close()
                break

        return pressed_buttons

class RoverController:
    def __init__(self):
        self.master = mavutil.mavlink_connection(MAVLINK_CONN)
        self.master.wait_heartbeat()
        if self.master.target_component == 0:
            self.master.target_component = 1

        for msg_id, interval_us in (
            (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 500000),
            (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 200000),
            (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 100000),
            (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 100000),
        ):
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                interval_us,
                0, 0, 0, 0, 0,
            )

        self.node = rose.Node("rover_controller")
        self.sub = self.node.subscriber(ROS_TOPIC)
        self.wrist_sub = None
        self.cmd_sub = None
        self.score_sub = None
        self.arm_pub = self.node.publisher(ARM_CMD_TOPIC, message_size=512, rate=20)
        self.joy = LinuxJoystick(JOY_DEVICE)

        # Modes: "MANUAL", "TASK_DOCK_0", "TASK_ORBIT_1", "TASK_SCAN_2", "TASK_DROP_3", "AUTO_TOUR", "GOTO_QUAD"
        self.control_mode = "MANUAL"
        self.quad_target_ned = (0.0, 0.0)
        self.last_cmd_ts = 0.0
        self.pivot_dir = 0

        self.task_phase = 0
        self.task_timer = 0.0
        self.tour_idx = 0

        self.status_msg = "Ready. Press PS3 [Start] or [T] to Arm Rover."
        self.ap_mode = "UNKNOWN"
        self.armed = False
        self.speed_mps = 0.0
        self.pos_ned = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.visible_markers = {}
        self.wrist_markers = {}
        self.task_status = {}

        # Arm state: [yaw, shoulder, elbow, wrist_pitch, grip_open_m]
        self.arm_pose = list(ARM_PRESETS["STOW"])
        self.arm_preset_name = "STOW"
        self.send_arm_pose("STOW")

        # EKF & Arming state machine
        self.ekf_pos_ok = False
        self.gps_pos_ok = False
        self.arm_stage = None
        self.last_cmd_time = 0.0

        # Active manual drive commands
        self.vx = 0.0
        self.yaw_rate = 0.0
        self.last_key_time = 0.0
        self.joy_active = False

    def send_arm_pose(self, preset_name=None):
        if preset_name and preset_name in ARM_PRESETS:
            self.arm_pose = list(ARM_PRESETS[preset_name])
            self.arm_preset_name = preset_name
        else:
            self.arm_preset_name = "CUSTOM"

        self.arm_pose[0] = max(-2.6, min(2.6, self.arm_pose[0]))
        self.arm_pose[1] = max(-1.4, min(1.4, self.arm_pose[1]))
        self.arm_pose[2] = max(-2.2, min(2.2, self.arm_pose[2]))
        self.arm_pose[3] = max(-1.8, min(1.8, self.arm_pose[3]))
        self.arm_pose[4] = max(0.0, min(0.035, self.arm_pose[4]))

        self.arm_pub.publish({
            "pose": list(self.arm_pose),
            "ts": time.time(),
        })

    def set_ap_mode(self, mode_name: str):
        mapping = self.master.mode_mapping()
        if mode_name not in mapping:
            return
        self.master.mav.set_mode_send(
            self.master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mapping[mode_name],
        )

    def start_arming(self):
        self.control_mode = "MANUAL"
        self.arm_stage = "WAIT_EKF"
        self.last_cmd_time = 0.0
        self.status_msg = "Arming rover queued..."

    def trigger_marker_task(self, req_id: int, task_mode: str, task_label: str):
        """Start a marker-specific rover task only if that marker ID is visible."""
        if req_id not in self.visible_markers:
            self.status_msg = f"Cannot start {task_label}: Marker ID {req_id} NOT in view!"
            return
        self.arm_stage = None
        self.set_ap_mode("GUIDED")
        self.control_mode = task_mode
        self.task_phase = 0
        self.task_timer = time.monotonic()
        self.status_msg = f"Detected ID {req_id}! Running {task_label}..."

    def send_body_drive(self, vx_fwd: float, yaw_r: float = 0.0):
        """Command forward speed (m/s) and yaw rate (rad/s) in ArduRover GUIDED mode."""
        type_mask = 0b0000011111000111
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            type_mask,
            0, 0, 0,
            vx_fwd, 0.0, 0.0,
            0, 0, 0,
            0, yaw_r,
        )

    def send_heading_drive(self, vx_fwd: float, target_yaw: float):
        """Command forward speed (m/s) and target NED heading (rad) in ArduRover GUIDED mode."""
        type_mask = 0b0000101111000111
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            type_mask,
            0, 0, 0,
            vx_fwd, 0.0, 0.0,
            0, 0, 0,
            target_yaw, 0.0,
        )

    def send_local_ned_pos(self, north: float, east: float):
        """Command a ground waypoint (North, East) in ArduRover GUIDED mode."""
        type_mask = 0b0000111111111000
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            north, east, 0.0,
            0, 0, 0,
            0, 0, 0,
            0, 0,
        )

    def _lazy_read(self, sub_attr: str, topic_name: str):
        sub = getattr(self, sub_attr)
        if sub is None:
            try:
                sub = self.node.subscriber(topic_name)
                setattr(self, sub_attr, sub)
            except Exception:
                return None
        return sub.recv(timeout=0.0) if hasattr(sub, "recv") else sub.read()

    def poll_telemetry(self):
        while True:
            msg = self.master.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "HEARTBEAT" and msg.get_srcComponent() in (0, 1):
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                inv_map = {v: k for k, v in self.master.mode_mapping().items()}
                self.ap_mode = inv_map.get(msg.custom_mode, str(msg.custom_mode))
            elif mtype == "GLOBAL_POSITION_INT":
                if msg.lat != 0 and msg.lon != 0:
                    self.gps_pos_ok = True
            elif mtype == "LOCAL_POSITION_NED":
                self.pos_ned = (msg.x, msg.y, msg.z)
                self.speed_mps = math.hypot(msg.vx, msg.vy)
            elif mtype == "ATTITUDE":
                self.yaw = msg.yaw
            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_pos_ok = bool(msg.flags & 16) and bool(msg.flags & 32)
            elif mtype == "STATUSTEXT":
                self.status_msg = f"[AP] {msg.text}"
                if "using GPS" in msg.text:
                    self.ekf_pos_ok = True

        detections = self.sub.recv(timeout=0.0) if hasattr(self.sub, "recv") else self.sub.read()
        if detections is not None:
            self.visible_markers = {int(d[0]): d for d in detections}

        wrist_dets = self._lazy_read("wrist_sub", WRIST_TOPIC)
        if wrist_dets is not None:
            self.wrist_markers = {int(d[0]): d for d in wrist_dets}

        score_msg = self._lazy_read("score_sub", TASK_SCORE_TOPIC)
        if isinstance(score_msg, dict):
            self.task_status = score_msg

        cmd_msg = self._lazy_read("cmd_sub", CMD_TOPIC)
        if isinstance(cmd_msg, dict) and cmd_msg.get("target") == "rover":
            ts = float(cmd_msg.get("ts", 0.0))
            if ts > self.last_cmd_ts and cmd_msg.get("cmd") == "GOTO_QUAD":
                self.last_cmd_ts = ts
                self.pivot_dir = 0
                self.quad_target_ned = (float(cmd_msg["north"]), float(cmd_msg["east"]))
                self.arm_stage = None
                self.set_ap_mode("GUIDED")
                self.control_mode = "GOTO_QUAD"
                self.status_msg = (
                    f"[CMD] Driving to Drone at ({self.quad_target_ned[0]:.2f}N, {self.quad_target_ned[1]:.2f}E)..."
                )

    def poll_joystick(self):
        """Read PS3 controller buttons and analog sticks."""
        pressed = self.joy.poll()
        for btn in pressed:
            if btn == BTN_R2:
                self.vx = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.status_msg = "Controller handed off to QUADCOPTER [R2]"
                return
            elif btn == 0:    # Cross (X) -> Precision Dock & Park (ID 0)
                self.trigger_marker_task(0, "TASK_DOCK_0", "Precision Dock (ID 0)")
            elif btn == 1:  # Circle (O) -> 360 Perimeter Orbit (ID 1)
                self.trigger_marker_task(1, "TASK_ORBIT_1", "360 Orbit Inspect (ID 1)")
            elif btn == 3:  # Square -> Close-Up Sample Inspection (ID 2)
                self.trigger_marker_task(2, "TASK_SCAN_2", "Sample Inspection (ID 2)")
            elif btn == 2:  # Triangle -> Touch-and-Go Payload Drop (ID 3)
                self.trigger_marker_task(3, "TASK_DROP_3", "Payload Drop (ID 3)")
            elif btn == 4:  # L1 -> Emergency Brake (HOLD)
                self.arm_stage = None
                self.control_mode = "MANUAL"
                self.vx = self.yaw_rate = 0.0
                self.set_ap_mode("HOLD")
                self.status_msg = "PS3 [L1] E-BRAKE: Rover in HOLD"
            elif btn == 5:  # R1 -> Auto Tour all 4 marker zones
                self.arm_stage = None
                self.set_ap_mode("GUIDED")
                self.control_mode = "AUTO_TOUR"
                self.tour_idx = 0
                self.status_msg = "PS3 [R1]: Auto-Touring all 4 ground zones!"
            elif btn == 8:  # Select -> Disarm / HOLD
                self.arm_stage = None
                self.control_mode = "MANUAL"
                self.set_ap_mode("HOLD")
                self.status_msg = "PS3 [Select]: Parked (HOLD)"
            elif btn == 9:  # Start -> Arm & Set GUIDED
                self.start_arming()

        if self.joy.fd is None:
            self.joy_active = False
            return

        # PS3 DualShock 3 Linux Axes:
        # Left Stick Y (Axis 1): Throttle | Right Stick X (Axis 3 or 2): Steering
        raw_throttle = self.joy.axes.get(1, 0.0)
        raw_steer = self.joy.axes.get(3, 0.0) if self.joy.num_axes >= 5 else self.joy.axes.get(2, 0.0)

        vx_cmd = -apply_deadzone(raw_throttle) * MAX_FWD_SPEED
        yaw_cmd = apply_deadzone(raw_steer) * MAX_YAW_RATE

        if abs(vx_cmd) > 1e-4 or abs(yaw_cmd) > 1e-4:
            self.joy_active = True
            self.arm_stage = None
            if self.control_mode != "MANUAL" or self.ap_mode != "GUIDED":
                self.control_mode = "MANUAL"
                self.set_ap_mode("GUIDED")
                self.status_msg = "PS3 Stick Override -> MANUAL (GUIDED)"
            self.vx, self.yaw_rate = vx_cmd, yaw_cmd
        else:
            if self.joy_active:
                self.vx = self.yaw_rate = 0.0
            self.joy_active = False

    def handle_key(self, key: int) -> bool:
        if key == -1:
            return True

        now = time.monotonic()
        if key == 27:  # ESC
            return False
        if key == 9:   # Tab -> Toggle PS3 controller ownership
            if get_active_vehicle() == VEHICLE_ID:
                self.vx = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.status_msg = "[Tab] Handed PS3 controller to QUADCOPTER"
            else:
                set_active_vehicle(VEHICLE_ID)
                self.joy.try_open()
                self.status_msg = "[Tab] Claimed PS3 controller for ROVER"
            return True

        # Rover Drive Modes
        if key == ord("1"):
            self.control_mode = "MANUAL"
            self.vx = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.status_msg = "[1] MANUAL drive mode"
            return True
        elif key == ord("2"):
            self.trigger_marker_task(0, "TASK_DOCK_0", "Precision Dock (ID 0)")
            return True
        elif key == ord("3"):
            self.trigger_marker_task(1, "TASK_ORBIT_1", "360 Orbit Inspect (ID 1)")
            return True
        elif key == ord("4"):
            self.trigger_marker_task(2, "TASK_SCAN_2", "Sample Inspection (ID 2)")
            return True
        elif key == ord("5"):
            self.trigger_marker_task(3, "TASK_DROP_3", "Payload Drop (ID 3)")
            return True
        elif key == ord("6"):
            self.arm_stage = None
            self.set_ap_mode("GUIDED")
            self.control_mode = "AUTO_TOUR"
            self.tour_idx = 0
            self.status_msg = "[6] Auto-Touring all 4 ground zones!"
            return True

        # Arm Pose Presets
        elif key == ord("7"):
            self.send_arm_pose("STOW")
            self.status_msg = "[7] Arm -> STOW"
            return True
        elif key == ord("8"):
            self.send_arm_pose("PRE_GRASP")
            self.status_msg = "[8] Arm -> PRE_GRASP"
            return True
        elif key == ord("9"):
            self.send_arm_pose("USB_ALIGN")
            self.status_msg = "[9] Arm -> USB_ALIGN"
            return True
        elif key == ord("0"):
            self.send_arm_pose("SOIL_DIG")
            self.status_msg = "[0] Arm -> SOIL_DIG"
            return True
        elif key == ord("-"):
            self.send_arm_pose("BIN_DROP")
            self.status_msg = "[-] Arm -> BIN_DROP"
            return True

        # Manual Arm Joint Jogging & Gripper Toggle
        elif key in (ord("g"), ord("G")):
            self.arm_pose[4] = 0.0 if self.arm_pose[4] > 0.015 else 0.035
            self.send_arm_pose()
            state = "OPEN" if self.arm_pose[4] > 0.015 else "CLOSED"
            self.status_msg = f"[G] Gripper {state} ({self.arm_pose[4]:.3f}m)"
            return True
        elif key in (ord("i"), ord("I")):
            self.arm_pose[1] += 0.08
            self.send_arm_pose()
            return True
        elif key in (ord("k"), ord("K")):
            self.arm_pose[1] -= 0.08
            self.send_arm_pose()
            return True
        elif key in (ord("u"), ord("U")):
            self.arm_pose[2] += 0.08
            self.send_arm_pose()
            return True
        elif key in (ord("o"), ord("O")):
            self.arm_pose[2] -= 0.08
            self.send_arm_pose()
            return True
        elif key in (ord("j"), ord("J")):
            self.arm_pose[0] += 0.10
            self.send_arm_pose()
            return True
        elif key in (ord("l"), ord("L")):
            self.arm_pose[0] -= 0.10
            self.send_arm_pose()
            return True

        if key in (ord("t"), ord("T")):
            self.start_arming()
            return True
        elif key == ord(" "):
            self.arm_stage = None
            self.control_mode = "MANUAL"
            self.vx = self.yaw_rate = 0.0
            self.set_ap_mode("HOLD")
            self.status_msg = "BRAKE: Rover in HOLD"
            return True

        manual_override = False
        if key in (ord("w"), ord("W"), curses.KEY_UP):
            self.vx, self.yaw_rate = MAX_FWD_SPEED * 0.75, 0.0
            manual_override = True
        elif key in (ord("s"), ord("S"), curses.KEY_DOWN):
            self.vx, self.yaw_rate = -MAX_FWD_SPEED * 0.6, 0.0
            manual_override = True
        elif key in (ord("a"), ord("A"), curses.KEY_LEFT):
            self.vx, self.yaw_rate = 0.35, -MAX_YAW_RATE * 0.8
            manual_override = True
        elif key in (ord("d"), ord("D"), curses.KEY_RIGHT):
            self.vx, self.yaw_rate = 0.35, MAX_YAW_RATE * 0.8
            manual_override = True
        elif key in (ord("q"), ord("Q")):
            self.vx, self.yaw_rate = 0.0, -MAX_YAW_RATE * 0.8
            manual_override = True
        elif key in (ord("e"), ord("E")):
            self.vx, self.yaw_rate = 0.0, MAX_YAW_RATE * 0.8
            manual_override = True

        if manual_override:
            self.arm_stage = None
            if self.control_mode != "MANUAL" or self.ap_mode != "GUIDED":
                self.control_mode = "MANUAL"
                self.set_ap_mode("GUIDED")
                self.status_msg = "Keyboard WASD override -> MANUAL"
            self.last_key_time = now

        return True

    def step_arming_sm(self, now: float) -> bool:
        if self.arm_stage is None:
            return False

        if self.arm_stage == "WAIT_EKF":
            if self.ekf_pos_ok and self.gps_pos_ok:
                self.arm_stage = "WAIT_GUIDED"
                self.last_cmd_time = 0.0
            else:
                self.status_msg = "Waiting for EKF3 GPS lock..."
            return True

        if self.arm_stage == "WAIT_GUIDED":
            if self.ap_mode == "GUIDED":
                self.arm_stage = "ARMING"
                self.last_cmd_time = 0.0
            elif now - self.last_cmd_time >= 1.0:
                self.set_ap_mode("GUIDED")
                self.last_cmd_time = now
            return True

        if self.arm_stage == "ARMING":
            if self.armed:
                self.arm_stage = None
                self.status_msg = "Rover Armed & Ready in GUIDED!"
                return False
            elif now - self.last_cmd_time >= 1.0:
                self.master.mav.command_long_send(
                    self.master.target_system,
                    self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1, 0, 0, 0, 0, 0, 0,
                )
                self.last_cmd_time = now
                self.status_msg = "Arming rover drive motors..."
            return True

        return False

    def _track_marker_ground(self, marker_id: int, target_dist: float) -> tuple[bool, float, float, float]:
        """
        Compute forward speed and yaw rate to align with marker_id at target_dist (m).
        Camera coordinates: cam_x (+right), cam_z (+forward depth).
        """
        det = self.visible_markers.get(marker_id)
        if det is None:
            return False, 0.0, 0.0, 0.0
        _, cam_x, _, cam_z = det

        bearing_err = math.atan2(cam_x, max(0.1, cam_z))
        yaw_cmd = max(-MAX_AUTO_YAW, min(MAX_AUTO_YAW, KP_STEER * bearing_err))

        dist_err = cam_z - target_dist
        align_scale = max(0.25, math.cos(bearing_err))
        vx_cmd = max(-0.4, min(MAX_AUTO_SPEED, KP_APPROACH * dist_err * align_scale))
        return True, vx_cmd, yaw_cmd, cam_z

    def step_control(self):
        now = time.monotonic()
        if self.step_arming_sm(now):
            return

        if not self.armed or self.ap_mode != "GUIDED":
            return

        if self.control_mode == "MANUAL":
            if not self.joy_active and (now - self.last_key_time > KEY_HOLD_TIMEOUT):
                self.vx = self.yaw_rate = 0.0
            self.send_body_drive(self.vx, self.yaw_rate)

        # --- AUTO TOUR: Drive through all 4 marker zones ---
        elif self.control_mode == "AUTO_TOUR":
            target_n, target_e = MARKER_WAYPOINTS_NED[self.tour_idx]
            self.send_local_ned_pos(target_n, target_e)
            dist = math.hypot(target_n - self.pos_ned[0], target_e - self.pos_ned[1])
            self.status_msg = f"Touring WP {self.tour_idx} ({target_n}, {target_e}) | Dist: {dist:.2f}m"
            if dist < 0.45:
                self.tour_idx = (self.tour_idx + 1) % len(MARKER_WAYPOINTS_NED)

        # --- ID 0 + PS3 Cross (X): Precision Dock & Park ---
        elif self.control_mode == "TASK_DOCK_0":
            vis, vx, yaw_r, z = self._track_marker_ground(0, target_dist=0.50)
            if not vis:
                self.send_body_drive(0.0, 0.0)
                return
            if abs(z - 0.50) < 0.08 and abs(yaw_r) < 0.15:
                self.control_mode = "MANUAL"
                self.set_ap_mode("HOLD")
                self.status_msg = "ID 0 Docked -> Parking brake engaged (HOLD)!"
                return
            self.send_body_drive(vx, yaw_r)

        # --- ID 1 + PS3 Circle (O): Approach then 360-deg Perimeter Orbit ---
        elif self.control_mode == "TASK_ORBIT_1":
            if self.task_phase == 0:
                vis, vx, yaw_r, z = self._track_marker_ground(1, target_dist=1.10)
                if not vis:
                    self.send_body_drive(0.0, 0.0)
                    return
                if abs(z - 1.10) < 0.15 and abs(yaw_r) < 0.18:
                    self.task_phase = 1
                    self.task_timer = now
                    self.status_msg = "ID 1 Reached -> Starting 360 Perimeter Circle!"
                else:
                    self.send_body_drive(vx, yaw_r)
            elif self.task_phase == 1:
                elapsed = now - self.task_timer
                if elapsed >= 12.0:
                    self.control_mode = "MANUAL"
                    self.send_body_drive(0.0, 0.0)
                    self.status_msg = "ID 1 Perimeter Orbit Complete -> Stopped"
                else:
                    self.send_body_drive(0.58, math.radians(30.0))

        # --- ID 2 + PS3 Square: Close-Up Sample Inspection & Back Up ---
        elif self.control_mode == "TASK_SCAN_2":
            if self.task_phase == 0:
                vis, vx, yaw_r, z = self._track_marker_ground(2, target_dist=0.55)
                if not vis:
                    self.send_body_drive(0.0, 0.0)
                    return
                if abs(z - 0.55) < 0.08:
                    self.task_phase = 1
                    self.task_timer = now
                    self.status_msg = "ID 2 at 0.55m -> Holding 2s for sample scan..."
                else:
                    self.send_body_drive(vx, yaw_r)
            elif self.task_phase == 1:
                self.send_body_drive(0.0, 0.0)
                if now - self.task_timer >= 2.0:
                    self.task_phase = 2
                    self.task_timer = now
                    self.status_msg = "ID 2 Scan done -> Reversing clear..."
            elif self.task_phase == 2:
                if now - self.task_timer >= 1.5:
                    self.control_mode = "MANUAL"
                    self.send_body_drive(0.0, 0.0)
                    self.status_msg = "ID 2 Inspection Complete -> Ready"
                else:
                    self.send_body_drive(-0.45, 0.0)

        # --- ID 3 + PS3 Triangle: Touch-and-Go Payload Drop ---
        elif self.control_mode == "TASK_DROP_3":
            if self.task_phase == 0:
                vis, vx, yaw_r, z = self._track_marker_ground(3, target_dist=0.45)
                if not vis:
                    self.send_body_drive(0.0, 0.0)
                    return
                if abs(z - 0.45) < 0.08:
                    self.task_phase = 1
                    self.task_timer = now
                    self.status_msg = "ID 3 Reached -> Releasing ground payload..."
                else:
                    self.send_body_drive(vx, yaw_r)
            elif self.task_phase == 1:
                self.send_body_drive(0.0, 0.0)
                if now - self.task_timer >= 1.5:
                    self.task_phase = 2
                    self.task_timer = now
                    self.status_msg = "Payload dropped -> Pulling away..."
            elif self.task_phase == 2:
                if now - self.task_timer >= 1.5:
                    self.control_mode = "MANUAL"
                    self.send_body_drive(0.0, 0.0)
                    self.status_msg = "ID 3 Drop Complete -> Ready"
                else:
                    self.send_body_drive(-0.50, 0.0)

        elif self.control_mode == "GOTO_QUAD":
            target_n, target_e = self.quad_target_ned
            dn = target_n - self.pos_ned[0]
            de = target_e - self.pos_ned[1]
            dist = math.hypot(dn, de)

            if dist <= RENDEZVOUS_TOL_M:
                self.control_mode = "MANUAL"
                self.pivot_dir = 0
                self.send_body_drive(0.0, 0.0)
                self.set_ap_mode("HOLD")
                self.status_msg = f"Arrived at Drone ({dist:.2f}m away) -> HOLD"
            else:
                desired_yaw = math.atan2(de, dn)
                yaw_err = math.atan2(
                    math.sin(desired_yaw - self.yaw),
                    math.cos(desired_yaw - self.yaw),
                )

                if abs(yaw_err) > math.radians(140.0):
                    if self.pivot_dir == 0:
                        self.pivot_dir = 1 if yaw_err >= 0 else -1
                elif abs(yaw_err) < math.radians(35.0):
                    self.pivot_dir = 0

                if self.pivot_dir != 0:
                    step_yaw = self.yaw + self.pivot_dir * math.radians(60.0)
                    self.send_heading_drive(0.0, step_yaw)
                elif abs(yaw_err) > math.radians(35.0):
                    self.send_heading_drive(0.0, desired_yaw)
                else:
                    vx_cmd = min(MAX_FWD_SPEED * 0.75, max(0.35, 0.85 * dist)) * math.cos(yaw_err)
                    self.send_heading_drive(vx_cmd, desired_yaw)

                self.status_msg = (
                    f"Going to Drone ({target_n:.1f}N, {target_e:.1f}E) | "
                    f"Dist: {dist:.2f}m | Hdg err: {math.degrees(yaw_err):+.0f}deg"
                )


def safe_addstr(stdscr, row: int, col: int, text: str):
    max_y, max_x = stdscr.getmaxyx()
    if row >= max_y - 1 or col >= max_x - 1:
        return
    try:
        stdscr.addstr(row, col, text[: max_x - col - 1])
    except curses.error:
        pass


def ui_loop(stdscr):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    ctrl = RoverController()
    last_tick = 0.0

    try:
        while ctrl.node.ok():
            ctrl.poll_telemetry()
            ctrl.poll_joystick()

            key = stdscr.getch()
            if not ctrl.handle_key(key):
                break

            now = time.monotonic()
            if now - last_tick >= 1.0 / 20.0:
                ctrl.step_control()
                last_tick = now

                stdscr.erase()
                state_tag = "[ACTIVE]" if get_active_vehicle() == VEHICLE_ID else "[STANDBY]"
                safe_addstr(stdscr, 0, 0, f"=== URC Rover GCS {state_tag} (R2/Tab to Switch) ===")
                safe_addstr(
                    stdscr, 1, 0,
                    f"AP: {ctrl.ap_mode:<8} | Armed: {ctrl.armed} | Spd: {ctrl.speed_mps:.2f}m/s | Mode: {ctrl.control_mode}",
                )
                safe_addstr(stdscr, 2, 0, f"PS3/Joy: {ctrl.joy.name[:45]}")

                front_str = (
                    " ".join(f"ID{m}:({d[1]:+.1f},{d[3]:.1f}m)" for m, d in sorted(ctrl.visible_markers.items()))
                    if ctrl.visible_markers else "None"
                )
                wrist_str = (
                    " ".join(f"ID{m}:({d[1]:+.2f},{d[2]:+.2f},{d[3]:.2f}m)" for m, d in sorted(ctrl.wrist_markers.items()))
                    if ctrl.wrist_markers else "None"
                )
                safe_addstr(stdscr, 3, 0, f"Front Cam: {front_str} | Wrist Cam: {wrist_str}")

                p = ctrl.arm_pose
                safe_addstr(
                    stdscr, 4, 0,
                    f"Arm [{ctrl.arm_preset_name}]: Yaw={p[0]:+.2f} Sh={p[1]:+.2f} El={p[2]:+.2f} Wr={p[3]:+.2f} Grip={p[4]:.3f}m",
                )

                ts = ctrl.task_status
                if ts:
                    safe_addstr(
                        stdscr, 5, 0,
                        f"Tasks: USB={ts.get('usb_inserted')} ({ts.get('usb_dist_m', 0):.3f}m) | "
                        f"Switch={ts.get('switch_flipped')} | RockInBin={ts.get('rock_collected')} ({ts.get('rock_bin_dist_m', 0):.3f}m)",
                    )
                else:
                    safe_addstr(stdscr, 5, 0, "Tasks: Waiting for bridge telemetry...")

                safe_addstr(stdscr, 7, 0, "Drive: [Start/T] Arm | [1] Man | [2-5] ID0-3 | [6] Tour | [Space] Brake")
                safe_addstr(stdscr, 8, 0, "Arm  : [7] Stow | [8] PreGrasp | [9] USB | [0] Soil | [-] Bin | [G] Grip | [I/K/U/O/J/L] Jog")
                safe_addstr(stdscr, 10, 0, f"Status: {ctrl.status_msg}")
                stdscr.refresh()

            time.sleep(0.01)
    finally:
        ctrl.joy.close()


if __name__ == "__main__":
    curses.wrapper(ui_loop)
