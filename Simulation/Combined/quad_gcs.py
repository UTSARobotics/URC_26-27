import curses
import fcntl
import math
import os
import struct
import time

import ros3 as rose
from pymavlink import mavutil

# Connection & Control Settings
MAVLINK_CONN = "tcp:127.0.0.1:5760"
JOY_DEVICE = "/dev/input/js0"

# Vehicle IDs and Active Lock File
VEHICLE_ID = "quad"
OTHER_VEHICLE_ID = "rover"
ACTIVE_LOCK_FILE = "/tmp/urc_active_vehicle"

# Topics
ROS_TOPIC = "quad_aruco_detections"
CMD_TOPIC = "urc_vehicle_cmd"


# Manual Speeds (m/s and rad/s)
MAX_XY_SPEED = 2.0
MAX_Z_SPEED = 1.2
MAX_YAW_RATE = math.radians(60.0)
DEADZONE = 0.12
KEY_HOLD_TIMEOUT = 0.25

# Vision Control Gains
KP_XY = 0.85
MAX_AUTO_XY = 0.65
DESCENT_RATE = 0.30
CENTER_TOL = 0.15

# Known Marker Coordinates in ArduPilot Local NED (North, East, Down) for Auto-Tour
MARKER_WAYPOINTS_NED = [
    (2.0, 0.0, -3.0),    # ID 0 (North)
    (0.0, 2.5, -3.0),    # ID 1 (East)
    (2.5, -2.0, -3.0),   # ID 2 (North-West)
    (-2.5, 0.0, -3.0),   # ID 3 (South)
]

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


class QuadController:
    def __init__(self):
        self.master = mavutil.mavlink_connection(MAVLINK_CONN)
        self.master.wait_heartbeat()
        if self.master.target_component == 0:
            self.master.target_component = 1

        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT,
            500000,
            0, 0, 0, 0, 0,
        )

        for msg_id, interval_us in (
            (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 500000),
            (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 200000),
            (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 100000),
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

        self.node = rose.Node("drone_controller")
        self.sub = self.node.subscriber(ROS_TOPIC)
        self.cmd_pub = self.node.publisher(CMD_TOPIC, message_size=512, rate=10)
        self.joy = LinuxJoystick(JOY_DEVICE)

        # Modes: "MANUAL", "TASK_LAND_0", "TASK_ORBIT_1", "TASK_SCAN_2", "TASK_DROP_3", "AUTO_TOUR"
        self.control_mode = "MANUAL"
        self.task_phase = 0
        self.task_timer = 0.0
        self.tour_idx = 0

        self.status_msg = "Ready. Press PS3 [Start] or [T] to Takeoff."
        self.ap_mode = "UNKNOWN"
        self.armed = False
        self.alt_m = 0.0
        self.pos_ned = (0.0, 0.0, 0.0)
        self.visible_markers = {}  # {marker_id: [id, x, y, z]}

        # EKF & Takeoff state machine
        self.ekf_pos_ok = False
        self.gps_pos_ok = False
        self.takeoff_stage = None
        self.pending_takeoff_alt = 3.0
        self.last_cmd_time = 0.0
        self.climbing_until = 0.0

        # Active manual velocities
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.yaw_rate = 0.0
        self.last_key_time = 0.0
        self.joy_active = False

    def set_ap_mode(self, mode_name: str):
        mapping = self.master.mode_mapping()
        if mode_name not in mapping:
            return
        self.master.mav.set_mode_send(
            self.master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mapping[mode_name],
        )

    def start_takeoff(self, target_alt: float = 3.0):
        self.control_mode = "MANUAL"
        self.pending_takeoff_alt = target_alt
        self.takeoff_stage = "WAIT_EKF"
        self.last_cmd_time = 0.0
        self.status_msg = f"Takeoff ({target_alt:.1f}m) queued..."

    def trigger_marker_task(self, req_id: int, task_mode: str, task_label: str):
        """Start a marker-specific task only if that marker ID is currently detected."""
        if req_id not in self.visible_markers:
            self.status_msg = f"Cannot start {task_label}: Marker ID {req_id} NOT in view!"
            return
        self.takeoff_stage = None
        self.set_ap_mode("GUIDED")
        self.control_mode = task_mode
        self.task_phase = 0
        self.task_timer = time.monotonic()
        self.status_msg = f"Detected ID {req_id}! Running {task_label}..."

    def send_body_velocity(self, vx_fwd: float, vy_right: float, vz_down: float, yaw_r: float = 0.0):
        type_mask = 0b0000011111000111
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            type_mask,
            0, 0, 0,
            vx_fwd, vy_right, vz_down,
            0, 0, 0,
            0, yaw_r,
        )

    def send_local_ned_pos(self, north: float, east: float, down: float):
        type_mask = 0b0000111111111000
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            north, east, down,
            0, 0, 0,
            0, 0, 0,
            0, 0,
        )

    def summon_rover(self):
        """Send the quadcopter's current (North, East) ground position to the rover."""
        north, east = float(self.pos_ned[0]), float(self.pos_ned[1])
        payload = {
            "target": "rover",
            "cmd": "GOTO_QUAD",
            "north": north,
            "east": east,
            "ts": time.time(),
        }
        self.cmd_pub.publish(payload)
        self.status_msg = f"Sent GOTO_QUAD ({north:.2f}N, {east:.2f}E) to Rover!"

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
                self.alt_m = msg.relative_alt / 1000.0
                if msg.lat != 0 and msg.lon != 0:
                    self.gps_pos_ok = True
            elif mtype == "LOCAL_POSITION_NED":
                self.pos_ned = (msg.x, msg.y, msg.z)
            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_pos_ok = bool(msg.flags & 16) and bool(msg.flags & 32)
            elif mtype == "STATUSTEXT":
                self.status_msg = f"[AP] {msg.text}"
                if "using GPS" in msg.text:
                    self.ekf_pos_ok = True

        detections = None
        if hasattr(self.sub, "recv"):
            detections = self.sub.recv(timeout=0.0)
        elif hasattr(self.sub, "read"):
            detections = self.sub.read()

        if detections is not None:
            self.visible_markers = {int(d[0]): d for d in detections}

    def poll_joystick(self):
        """Read PS3 controller buttons and analog sticks."""
        pressed = self.joy.poll()
        for btn in pressed:
            # PS3 Linux joydev button indices:
            # 0 = Cross (X), 1 = Circle (O), 2 = Triangle, 3 = Square
            # 4 = L1, 5 = R1, 8 = Select, 9 = Start
            if btn == 7:  # R2 -> Hand off controller to Rover GCS
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.status_msg = "Controller handed off to ROVER [R2]"
                return
            elif btn == 0:    # Cross (X) -> Task for Marker ID 0
                self.trigger_marker_task(0, "TASK_LAND_0", "Precision Land (ID 0)")
            elif btn == 1:  # Circle (O) -> Task for Marker ID 1
                self.trigger_marker_task(1, "TASK_ORBIT_1", "360 Orbit Inspect (ID 1)")
            elif btn == 3:  # Square -> Task for Marker ID 2
                self.trigger_marker_task(2, "TASK_SCAN_2", "Low-Alt Scan (ID 2)")
            elif btn == 2:  # Triangle -> Task for Marker ID 3
                self.trigger_marker_task(3, "TASK_DROP_3", "Payload Drop (ID 3)")
            elif btn == 4:  # L1 -> Emergency Brake & Hover
                self.takeoff_stage = None
                self.control_mode = "MANUAL"
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.set_ap_mode("GUIDED")
                self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                self.status_msg = "PS3 [L1] BRAKE: Holding position"
            elif btn == 5:  # R1 -> Auto Tour all 4 marker zones
                self.takeoff_stage = None
                self.set_ap_mode("GUIDED")
                self.control_mode = "AUTO_TOUR"
                self.tour_idx = 0
                self.status_msg = "PS3 [R1]: Auto-Touring all 4 marker zones!"
            elif btn == 6:  # L2 -> Summon Rover to current quad position
                self.summon_rover()
                self.status_msg = "PS3 [L2]: Summoning Rover to current position..."
            elif btn == 8:  # Select -> Land
                self.takeoff_stage = None
                self.control_mode = "MANUAL"
                self.set_ap_mode("LAND")
                self.status_msg = "PS3 [Select]: Landing..."
            elif btn == 9:  # Start -> Arm & Takeoff
                self.start_takeoff(3.0)

        if self.joy.fd is None:
            self.joy_active = False
            return

        # PS3 DualShock 3 Linux Axes:
        # Axis 0: Left X (Yaw), Axis 1: Left Y (Throttle/Alt)
        # Axis 3: Right X (Roll), Axis 4: Right Y (Pitch)
        raw_yaw = self.joy.axes.get(0, 0.0)
        raw_alt = self.joy.axes.get(1, 0.0)
        if self.joy.num_axes >= 5:
            raw_roll = self.joy.axes.get(3, 0.0)
            raw_pitch = self.joy.axes.get(4, 0.0)
        else:
            raw_roll = self.joy.axes.get(2, 0.0)
            raw_pitch = self.joy.axes.get(3, 0.0)

        yaw_cmd = apply_deadzone(raw_yaw) * MAX_YAW_RATE
        vz_cmd = apply_deadzone(raw_alt) * MAX_Z_SPEED
        vy_cmd = apply_deadzone(raw_roll) * MAX_XY_SPEED
        vx_cmd = -apply_deadzone(raw_pitch) * MAX_XY_SPEED

        if any(abs(v) > 1e-4 for v in (vx_cmd, vy_cmd, vz_cmd, yaw_cmd)):
            self.joy_active = True
            self.takeoff_stage = None
            if self.control_mode != "MANUAL":
                self.control_mode = "MANUAL"
                self.status_msg = "PS3 Stick Override -> MANUAL"
            self.vx, self.vy, self.vz, self.yaw_rate = vx_cmd, vy_cmd, vz_cmd, yaw_cmd
        else:
            if self.joy_active:
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.joy_active = False

    def handle_key(self, key: int) -> bool:
        if key == -1:
            return True

        now = time.monotonic()
        if key == 27:  # ESC
            return False
        if key == 9:   # Tab -> Toggle PS3 controller ownership
            if get_active_vehicle() == VEHICLE_ID:
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.status_msg = "[Tab] Handed PS3 controller to ROVER"
            else:
                set_active_vehicle(VEHICLE_ID)
                self.joy.try_open()
                self.status_msg = "[Tab] Claimed PS3 controller for QUAD"
            return True

        # Keyboard shortcuts matching PS3 buttons
        if key == ord("1"):
            self.control_mode = "MANUAL"
            self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.status_msg = "[1] MANUAL mode"
            return True
        elif key == ord("2"):
            self.trigger_marker_task(0, "TASK_LAND_0", "Precision Land (ID 0)")
            return True
        elif key == ord("3"):
            self.trigger_marker_task(1, "TASK_ORBIT_1", "360 Orbit Inspect (ID 1)")
            return True
        elif key == ord("4"):
            self.trigger_marker_task(2, "TASK_SCAN_2", "Low-Alt Scan (ID 2)")
            return True
        elif key == ord("5"):
            self.trigger_marker_task(3, "TASK_DROP_3", "Payload Drop (ID 3)")
            return True
        elif key == ord("6"):
            self.takeoff_stage = None
            self.set_ap_mode("GUIDED")
            self.control_mode = "AUTO_TOUR"
            self.tour_idx = 0
            self.status_msg = "[6] Auto-Touring all 4 marker zones!"
            return True

        if key in (ord("t"), ord("T")):
            self.start_takeoff(3.0)
            return True
        elif key in (ord("l"), ord("L")):
            self.takeoff_stage = None
            self.control_mode = "MANUAL"
            self.set_ap_mode("LAND")
            self.status_msg = "[L] Landing..."
            return True
        elif key == ord(" "):
            self.takeoff_stage = None
            self.control_mode = "MANUAL"
            self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
            self.status_msg = "BRAKE: Holding position"
            return True
        elif key in (ord("c"), ord("C")):
            self.summon_rover()
            return True

        manual_override = False
        if key in (ord("w"), ord("W")):
            self.vx, self.vy, self.vz, self.yaw_rate = MAX_XY_SPEED * 0.6, 0.0, 0.0, 0.0
            manual_override = True
        elif key in (ord("s"), ord("S")):
            self.vx, self.vy, self.vz, self.yaw_rate = -MAX_XY_SPEED * 0.6, 0.0, 0.0, 0.0
            manual_override = True
        elif key in (ord("a"), ord("A")):
            self.vx, self.vy, self.vz, self.yaw_rate = 0.0, -MAX_XY_SPEED * 0.6, 0.0, 0.0
            manual_override = True
        elif key in (ord("d"), ord("D")):
            self.vx, self.vy, self.vz, self.yaw_rate = 0.0, MAX_XY_SPEED * 0.6, 0.0, 0.0
            manual_override = True
        elif key in (ord("q"), ord("Q")):
            self.vx, self.vy, self.vz, self.yaw_rate = 0.0, 0.0, 0.0, -MAX_YAW_RATE * 0.75
            manual_override = True
        elif key in (ord("e"), ord("E")):
            self.vx, self.vy, self.vz, self.yaw_rate = 0.0, 0.0, 0.0, MAX_YAW_RATE * 0.75
            manual_override = True
        elif key == curses.KEY_UP:
            self.vx, self.vy, self.vz, self.yaw_rate = 0.0, 0.0, -MAX_Z_SPEED * 0.7, 0.0
            manual_override = True
        elif key == curses.KEY_DOWN:
            self.vx, self.vy, self.vz, self.yaw_rate = 0.0, 0.0, MAX_Z_SPEED * 0.7, 0.0
            manual_override = True

        if manual_override:
            self.takeoff_stage = None
            if self.control_mode != "MANUAL":
                self.control_mode = "MANUAL"
                self.status_msg = "Keyboard WASD override -> MANUAL"
            self.last_key_time = now

        return True

    def step_takeoff_sm(self, now: float) -> bool:
        if self.takeoff_stage is None:
            return False

        if self.takeoff_stage == "WAIT_EKF":
            if self.ekf_pos_ok or self.gps_pos_ok:
                self.takeoff_stage = "WAIT_GUIDED"
                self.last_cmd_time = 0.0
            else:
                self.status_msg = "Waiting for EKF3 GPS lock..."
            return True

        if self.takeoff_stage == "WAIT_GUIDED":
            if self.ap_mode == "GUIDED":
                self.takeoff_stage = "ARMING"
                self.last_cmd_time = 0.0
            elif now - self.last_cmd_time >= 1.0:
                self.set_ap_mode("GUIDED")
                self.last_cmd_time = now
            return True

        if self.takeoff_stage == "ARMING":
            if self.armed:
                self.takeoff_stage = "CLIMBING"
                self.last_cmd_time = 0.0
            elif now - self.last_cmd_time >= 1.0:
                self.master.mav.command_long_send(
                    self.master.target_system,
                    self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1, 0, 0, 0, 0, 0, 0,
                )
                self.last_cmd_time = now
                self.status_msg = "Arming motors..."
            return True

        if self.takeoff_stage == "CLIMBING":
            if self.alt_m >= 0.4:
                self.takeoff_stage = None
                self.climbing_until = now + 2.5
                self.status_msg = f"Climbing to {self.pending_takeoff_alt:.1f}m!"
                return False

            if now - self.last_cmd_time >= 1.0:
                self.master.mav.command_long_send(
                    self.master.target_system,
                    self.master.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0,
                    0, 0, 0, 0, 0, 0, self.pending_takeoff_alt,
                )
                self.last_cmd_time = now
                self.status_msg = f"Commanding takeoff to {self.pending_takeoff_alt:.1f}m..."
            return True

        return False

    def _center_on_marker(self, marker_id: int) -> tuple[bool, float, float, float]:
        """Compute body XY centering velocities for marker_id. Returns (visible, vx, vy, z)."""
        det = self.visible_markers.get(marker_id)
        if det is None:
            return False, 0.0, 0.0, 0.0
        _, cam_x, cam_y, cam_z = det
        vx_fwd = max(-MAX_AUTO_XY, min(MAX_AUTO_XY, -KP_XY * cam_y))
        vy_right = max(-MAX_AUTO_XY, min(MAX_AUTO_XY, KP_XY * cam_x))
        return True, vx_fwd, vy_right, cam_z

    def step_control(self):
        now = time.monotonic()
        if self.step_takeoff_sm(now):
            return

        if not self.armed or self.ap_mode != "GUIDED":
            return

        if now < self.climbing_until and not self.joy_active and (now - self.last_key_time > KEY_HOLD_TIMEOUT):
            return

        if self.control_mode == "MANUAL":
            if not self.joy_active and (now - self.last_key_time > KEY_HOLD_TIMEOUT):
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.send_body_velocity(self.vx, self.vy, self.vz, self.yaw_rate)

        # --- AUTO TOUR: Visit all 4 marker zones ---
        elif self.control_mode == "AUTO_TOUR":
            target_n, target_e, target_d = MARKER_WAYPOINTS_NED[self.tour_idx]
            self.send_local_ned_pos(target_n, target_e, target_d)
            dist = math.hypot(target_n - self.pos_ned[0], target_e - self.pos_ned[1])
            self.status_msg = f"Touring WP {self.tour_idx} ({target_n}, {target_e}) | Dist: {dist:.2f}m"
            if dist < 0.35:
                self.tour_idx = (self.tour_idx + 1) % len(MARKER_WAYPOINTS_NED)

        # --- ID 0 + PS3 Cross (X): Precision Landing ---
        elif self.control_mode == "TASK_LAND_0":
            vis, vx, vy, z = self._center_on_marker(0)
            if not vis:
                self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                return
            err = math.hypot(vx, vy) / KP_XY
            vz = DESCENT_RATE if err < CENTER_TOL else 0.0
            if z < 0.45 and err < CENTER_TOL:
                self.control_mode = "MANUAL"
                self.set_ap_mode("LAND")
                self.status_msg = "ID 0 Centered -> Touching down (LAND)!"
                return
            self.send_body_velocity(vx, vy, vz, 0.0)

        # --- ID 1 + PS3 Circle (O): Center then 360-deg Orbit Inspection ---
        elif self.control_mode == "TASK_ORBIT_1":
            if self.task_phase == 0:
                vis, vx, vy, z = self._center_on_marker(1)
                if not vis:
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    return
                err = math.hypot(vx, vy) / KP_XY
                if err < CENTER_TOL:
                    self.task_phase = 1
                    self.task_timer = now
                    self.status_msg = "ID 1 Centered -> Starting 360 Orbit Inspection!"
                else:
                    self.send_body_velocity(vx, vy, 0.0, 0.0)
            elif self.task_phase == 1:
                # Tangential right velocity + yaw left keeps nose pointed at center of circle
                elapsed = now - self.task_timer
                if elapsed >= 10.0:
                    self.control_mode = "MANUAL"
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    self.status_msg = "ID 1 Orbit Complete -> Hovering"
                else:
                    self.send_body_velocity(0.0, 0.55, 0.0, -math.radians(36.0))

        # --- ID 2 + PS3 Square: Low-Alt Close-Up Scan & Return ---
        elif self.control_mode == "TASK_SCAN_2":
            vis, vx, vy, z = self._center_on_marker(2)
            if self.task_phase == 0:
                if not vis:
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    return
                vz = 0.35 if z > 1.05 else 0.0
                if z <= 1.05:
                    self.task_phase = 1
                    self.task_timer = now
                    self.status_msg = "ID 2 at 1.0m -> Holding 2s for high-res scan..."
                self.send_body_velocity(vx, vy, vz, 0.0)
            elif self.task_phase == 1:
                self.send_body_velocity(vx, vy, 0.0, 0.0)
                if now - self.task_timer >= 2.0:
                    self.task_phase = 2
                    self.status_msg = "ID 2 Scan done -> Climbing back to 3.0m..."
            elif self.task_phase == 2:
                if self.alt_m >= 2.9:
                    self.control_mode = "MANUAL"
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    self.status_msg = "ID 2 Scan Complete -> Hovering at 3.0m"
                else:
                    self.send_body_velocity(0.0, 0.0, -0.5, 0.0)

        # --- ID 3 + PS3 Triangle: Touch-and-Go Drop ---
        elif self.control_mode == "TASK_DROP_3":
            vis, vx, vy, z = self._center_on_marker(3)
            if self.task_phase == 0:
                if not vis:
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    return
                vz = 0.40 if z > 0.55 else 0.0
                if z <= 0.55:
                    self.task_phase = 1
                    self.task_timer = now
                    self.status_msg = "ID 3 at 0.5m -> Releasing payload..."
                self.send_body_velocity(vx, vy, vz, 0.0)
            elif self.task_phase == 1:
                self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                if now - self.task_timer >= 1.5:
                    self.task_phase = 2
                    self.status_msg = "Payload dropped -> Climbing back to 3.0m..."
            elif self.task_phase == 2:
                if self.alt_m >= 2.9:
                    self.control_mode = "MANUAL"
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    self.status_msg = "ID 3 Drop Complete -> Hovering at 3.0m"
                else:
                    self.send_body_velocity(0.0, 0.0, -0.6, 0.0)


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

    ctrl = QuadController()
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
                safe_addstr(stdscr, 0, 0, f"=== URC Quadcopter GCS {state_tag} (R2/Tab to Switch) ===")
                safe_addstr(
                    stdscr, 1, 0,
                    f"AP: {ctrl.ap_mode:<8} | Armed: {ctrl.armed} | Alt: {ctrl.alt_m:.2f}m | Mode: {ctrl.control_mode}",
                )
                safe_addstr(stdscr, 2, 0, f"PS3/Joy: {ctrl.joy.name[:45]}")

                if ctrl.visible_markers:
                    summary = " | ".join(
                        f"ID {mid}:({d[1]:+.1f},{d[2]:+.1f},{d[3]:.1f}m)"
                        for mid, d in sorted(ctrl.visible_markers.items())
                    )
                    safe_addstr(stdscr, 3, 0, f"Detected: {summary}")
                else:
                    safe_addstr(stdscr, 3, 0, "Detected: None")

                safe_addstr(stdscr, 5, 0, "PS3 Tasks: [X/2] ID0 Land | [O/3] ID1 Orbit | [Sq/4] ID2 Scan | [Tri/5] ID3 Drop")
                safe_addstr(stdscr, 6, 0, "Flight   : [Start/T] Takeoff | [Sel/L] Land | [R1/6] Tour | [L2/C] Summon Rover")
                safe_addstr(stdscr, 7, 0, "Controls : [L1/Space] Brake | [R2/Tab] Switch Vehicle")
                safe_addstr(stdscr, 8, 0, f"Status: {ctrl.status_msg}")
                stdscr.refresh()

            time.sleep(0.01)
    finally:
        ctrl.joy.close()


if __name__ == "__main__":
    curses.wrapper(ui_loop)
