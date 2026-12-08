import curses
import fcntl
import math
import os
import struct
import time

import ros3 as rose
from pymavlink import mavutil

# Connection & Control Settings
MAVLINK_CONN = "udp:127.0.0.1:14551"
ROS_TOPIC = "aruco_detections"
TARGET_MARKER_ID = 0
JOY_DEVICE = "/dev/input/js0"

# Max Manual Speeds (m/s and rad/s)
MAX_XY_SPEED = 2.0
MAX_Z_SPEED = 1.2
MAX_YAW_RATE = math.radians(60.0)
DEADZONE = 0.12
KEY_HOLD_TIMEOUT = 0.25

# Autonomous Vision Landing Gains
KP_XY = 0.8
MAX_AUTO_XY = 0.6
DESCENT_RATE = 0.25
CENTER_TOL = 0.12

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


class LinuxJoystick:
    """Zero-dependency reader for /dev/input/js0 on Linux."""

    def __init__(self, device: str = JOY_DEVICE):
        self.device = device
        self.fd = None
        self.name = "None (Keyboard WASD)"
        self.axes = {}
        self.num_axes = 0
        self.last_probe = 0.0
        self.try_open()

    def try_open(self):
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
        """Drain joystick events. Returns list of newly pressed button indices."""
        now = time.monotonic()
        if self.fd is None:
            if now - self.last_probe >= 1.0:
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

        self.node = rose.Node("drone_controller")
        self.sub = self.node.subscriber(ROS_TOPIC)
        self.joy = LinuxJoystick(JOY_DEVICE)

        # Modes: "MANUAL", "AUTO_GOTO", "AUTO_VISION_LAND"
        self.control_mode = "MANUAL"
        self.status_msg = "Connected. Press T or Gamepad [A] to Takeoff."
        self.ap_mode = "UNKNOWN"
        self.armed = False
        self.alt_m = 0.0
        self.latest_marker = None

        # EKF & Takeoff state machine
        self.ekf_pos_ok = False
        self.gps_pos_ok = False
        self.prearm_ok = False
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
            self.status_msg = f"Unknown mode: {mode_name}"
            return
        mode_id = mapping[mode_name]
        self.master.mav.set_mode_send(
            self.master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        self.status_msg = f"Requested AP mode: {mode_name}"

    def start_takeoff(self, target_alt: float = 3.0):
        self.control_mode = "MANUAL"
        self.pending_takeoff_alt = target_alt
        self.takeoff_stage = "WAIT_EKF"
        self.last_cmd_time = 0.0
        self.status_msg = f"Takeoff ({target_alt:.1f}m) queued — checking EKF/GPS..."

    def send_body_velocity(self, vx_fwd: float, vy_right: float, vz_down: float, yaw_r: float = 0.0):
        """Send velocity setpoint in drone body frame (Forward, Right, Down) + Yaw Rate."""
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
        """Send position setpoint in local NED frame relative to Home."""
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

    def poll_telemetry(self):
        """Drain incoming MAVLink and ROS3 messages without blocking."""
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
            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_pos_ok = bool(msg.flags & 16) and bool(msg.flags & 32)
            elif mtype == "SYS_STATUS":
                self.prearm_ok = bool(msg.onboard_control_sensors_health & (1 << 25))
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
            found = None
            for det in detections:
                if int(det[0]) == TARGET_MARKER_ID:
                    found = det
                    break
            self.latest_marker = found

    def poll_joystick(self):
        """Read analog sticks and buttons from /dev/input/js0."""
        pressed = self.joy.poll()
        for btn in pressed:
            if btn == 0:    # A / Cross -> Takeoff
                self.start_takeoff(3.0)
            elif btn == 1:  # B / Circle -> Land
                self.takeoff_stage = None
                self.control_mode = "MANUAL"
                self.set_ap_mode("LAND")
            elif btn == 2:  # X / Square -> Auto Goto Marker
                self.control_mode = "AUTO_GOTO"
                self.set_ap_mode("GUIDED")
                self.send_local_ned_pos(2.0, 0.0, -3.0)
                self.status_msg = "Gamepad [X]: AUTO Fly to Marker"
            elif btn == 3:  # Y / Triangle -> Auto Vision Land
                self.control_mode = "AUTO_VISION_LAND"
                self.set_ap_mode("GUIDED")
                self.status_msg = "Gamepad [Y]: AUTO Vision Land"
            elif btn in (6, 7):  # Back / Start -> Emergency Hover
                self.takeoff_stage = None
                self.control_mode = "MANUAL"
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.set_ap_mode("GUIDED")
                self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                self.status_msg = "Gamepad BRAKE: Holding position"

        if self.joy.fd is None:
            self.joy_active = False
            return

        # Standard Linux joydev axis mapping (Xbox/PS/Logitech):
        # Axis 0: Left X (Yaw), Axis 1: Left Y (Throttle/Alt)
        # Axis 3: Right X (Roll), Axis 4: Right Y (Pitch) [fallback to 2 & 3 on 4-axis sticks]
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
                self.status_msg = "Joystick stick override -> MANUAL"
            self.vx, self.vy, self.vz, self.yaw_rate = vx_cmd, vy_cmd, vz_cmd, yaw_cmd
        else:
            if self.joy_active:
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.joy_active = False

    def handle_key(self, key: int) -> bool:
        """Process keypress. Returns False if user pressed ESC to quit."""
        if key == -1:
            return True

        now = time.monotonic()

        if key == 27:  # ESC
            return False

        if key == ord("1"):
            self.control_mode = "MANUAL"
            self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.status_msg = "Switched to [1] MANUAL mode"
            return True
        elif key == ord("2"):
            self.control_mode = "AUTO_GOTO"
            self.set_ap_mode("GUIDED")
            self.send_local_ned_pos(2.0, 0.0, -3.0)
            self.status_msg = "Switched to [2] AUTO: Flying to Marker"
            return True
        elif key == ord("3"):
            self.control_mode = "AUTO_VISION_LAND"
            self.set_ap_mode("GUIDED")
            self.status_msg = "Switched to [3] AUTO: Vision Land"
            return True

        if key in (ord("t"), ord("T")):
            self.start_takeoff(3.0)
            return True
        elif key in (ord("l"), ord("L")):
            self.takeoff_stage = None
            self.control_mode = "MANUAL"
            self.set_ap_mode("LAND")
            return True
        elif key in (ord("r"), ord("R")):
            self.takeoff_stage = None
            self.control_mode = "MANUAL"
            self.set_ap_mode("RTL")
            return True
        elif key == ord(" "):
            self.takeoff_stage = None
            self.control_mode = "MANUAL"
            self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
            self.status_msg = "BRAKE: Holding position in GUIDED"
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
                self.status_msg = "Keyboard WASD override active!"
            self.last_key_time = now

        return True

    def step_takeoff_sm(self, now: float) -> bool:
        """Advance non-blocking takeoff state machine. Returns True while busy."""
        if self.takeoff_stage is None:
            return False

        if self.takeoff_stage == "WAIT_EKF":
            if self.ekf_pos_ok and self.gps_pos_ok:
                self.takeoff_stage = "WAIT_GUIDED"
                self.last_cmd_time = 0.0
            else:
                self.status_msg = "Waiting for EKF3 GPS lock before GUIDED..."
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
                self.status_msg = "GUIDED ready — sending ARM command..."
            return True

        if self.takeoff_stage == "CLIMBING":
            if self.alt_m >= 0.4:
                self.takeoff_stage = None
                self.climbing_until = now + 2.5
                self.status_msg = f"Climbing to {self.pending_takeoff_alt:.1f}m! Sticks/WASD ready."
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
                self.status_msg = f"Armed! Commanding takeoff to {self.pending_takeoff_alt:.1f}m..."
            return True

        return False

    def step_control(self):
        """Execute active control loop at 20 Hz."""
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

        elif self.control_mode == "AUTO_GOTO":
            self.send_local_ned_pos(2.0, 0.0, -3.0)

        elif self.control_mode == "AUTO_VISION_LAND":
            if self.latest_marker is None:
                self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                return

            _, cam_x, cam_y, cam_z = self.latest_marker
            vx_fwd = max(-MAX_AUTO_XY, min(MAX_AUTO_XY, -KP_XY * cam_y))
            vy_right = max(-MAX_AUTO_XY, min(MAX_AUTO_XY, KP_XY * cam_x))
            horiz_err = math.hypot(cam_x, cam_y)
            vz_down = DESCENT_RATE if horiz_err < CENTER_TOL else 0.0

            if cam_z < 0.45 and horiz_err < CENTER_TOL:
                self.control_mode = "MANUAL"
                self.set_ap_mode("LAND")
                self.status_msg = "Target aligned! Switched to LAND."
                return

            self.send_body_velocity(vx_fwd, vy_right, vz_down, 0.0)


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
                safe_addstr(stdscr, 0, 0, "=== URC Quadcopter GCS (Linux Joydev + WASD + ROS3) ===")
                safe_addstr(
                    stdscr, 1, 0,
                    f"AP: {ctrl.ap_mode:<8} | Armed: {ctrl.armed} | Alt: {ctrl.alt_m:.2f}m | Mode: {ctrl.control_mode}",
                )
                safe_addstr(
                    stdscr, 2, 0,
                    f"Joy: {ctrl.joy.name[:38]} | Cmd: vx={ctrl.vx:+.1f} vy={ctrl.vy:+.1f} vz={ctrl.vz:+.1f}",
                )

                if ctrl.latest_marker:
                    mid, mx, my, mz = ctrl.latest_marker
                    safe_addstr(stdscr, 3, 0, f"ArUco ID {mid}: x={mx:+.2f}m y={my:+.2f}m z={mz:.2f}m")
                else:
                    safe_addstr(stdscr, 3, 0, "ArUco: None")

                safe_addstr(stdscr, 5, 0, "Modes: [1] MANUAL  [2/X] AUTO Goto Marker  [3/Y] AUTO Vision Land")
                safe_addstr(stdscr, 6, 0, "Act  : [T/A] Takeoff  [L/B] Land  [R] RTL  [SPACE/Start] Brake  [ESC] Quit")
                safe_addstr(stdscr, 8, 0, f"Status: {ctrl.status_msg}")
                stdscr.refresh()

            time.sleep(0.01)
    finally:
        ctrl.joy.close()


if __name__ == "__main__":
    curses.wrapper(ui_loop)
