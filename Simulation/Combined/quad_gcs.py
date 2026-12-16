import curses
import math
import os
import time

from pymavlink import mavutil
from sim_core import (
    BaseVehicleController,
    apply_deadzone,
    camera_to_ned,
    get_active_vehicle,
    safe_addstr,
    set_active_vehicle,
)

MAVLINK_CONN = os.environ.get("QUAD_MAVLINK", "tcp:127.0.0.1:5760")
VEHICLE_ID = "quad"
OTHER_VEHICLE_ID = "rover"

ROS_TOPIC = "quad_aruco_detections"
CMD_TOPIC = "urc_vehicle_cmd"

MAX_XY_SPEED = 2.0
MAX_Z_SPEED = 1.2
MAX_YAW_RATE = math.radians(60.0)
KEY_HOLD_TIMEOUT = 0.25

KP_XY = 0.85
MAX_AUTO_XY = 0.65
DESCENT_RATE = 0.30
CENTER_TOL = 0.15

MARKER_WAYPOINTS_NED = [
    (2.0, 0.0, -3.0),    # ID 0 (North)
    (0.0, 2.5, -3.0),    # ID 1 (East)
    (2.5, -2.0, -3.0),   # ID 2 (North-West)
    (-2.5, 0.0, -3.0),   # ID 3 (South)
]


class QuadController(BaseVehicleController):
    def __init__(self, master=None, node=None):
        super().__init__(VEHICLE_ID, MAVLINK_CONN, ROS_TOPIC, master=master, node=node)
        self.cmd_pub = self.node.publisher(CMD_TOPIC, message_size=512, rate=10)

        self.control_mode = "MANUAL"
        self.task_phase = 0
        self.task_timer = 0.0
        self.tour_idx = 0
        self.handoff_target_id = 2
        self.last_handoff_ned = None

        self.takeoff_stage = None
        self.pending_takeoff_alt = 3.0
        self.last_cmd_time = 0.0
        self.climbing_until = 0.0

        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.yaw_rate = 0.0
        self.last_key_time = 0.0
        self.joy_active = False

        self.set_status("Ready. Press PS3 [Start] or [T] to Takeoff.")

    def start_takeoff(self, target_alt: float = 3.0):
        self.control_mode = "MANUAL"
        self.pending_takeoff_alt = target_alt
        self.takeoff_stage = "WAIT_EKF"
        self.last_cmd_time = 0.0
        self.set_status(f"Takeoff ({target_alt:.1f}m) queued...")

    def start_autonomous_handoff(self, target_marker_id: int = 2):
        self.takeoff_stage = None
        self.handoff_target_id = target_marker_id
        self.last_handoff_ned = None
        self.tour_idx = 0
        self.set_ap_mode("GUIDED")
        self.control_mode = "AUTO_HANDOFF"
        self.set_status(f"Searching for Marker ID {target_marker_id} to dispatch Rover...")

    def trigger_marker_task(self, req_id: int, task_mode: str, task_label: str):
        if req_id not in self.visible_markers:
            self.set_status(f"Cannot start {task_label}: Marker ID {req_id} NOT in view!")
            return
        self.takeoff_stage = None
        self.set_ap_mode("GUIDED")
        self.control_mode = task_mode
        self.task_phase = 0
        self.task_timer = time.monotonic()
        self.set_status(f"Detected ID {req_id}! Running {task_label}...")

    def dispatch_rover_to_ned(self, north: float, east: float, reason: str = "GOTO_QUAD"):
        payload = {
            "target": "rover",
            "cmd": reason,
            "north": float(north),
            "east": float(east),
            "ts": time.time(),
        }
        self.cmd_pub.publish(payload)
        self.log.info(f"DISPATCH_ROVER [{reason}]: ({north:.2f}N, {east:.2f}E)")
        self.set_status(f"Dispatched Rover [{reason}] -> ({north:.2f}N, {east:.2f}E)")

    def summon_rover(self):
        self.dispatch_rover_to_ned(self.pos_ned[0], self.pos_ned[1], reason="GOTO_QUAD")

    def poll_joystick(self):
        pressed = self.joy.poll()
        for btn in pressed:
            if btn == 7:  # R2 -> Hand off controller to Rover GCS
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.set_status("Controller handed off to ROVER [R2]")
                return
            elif btn == 0:
                self.trigger_marker_task(0, "TASK_LAND_0", "Precision Land (ID 0)")
            elif btn == 1:
                self.trigger_marker_task(1, "TASK_ORBIT_1", "360 Orbit Inspect (ID 1)")
            elif btn == 3:
                self.trigger_marker_task(2, "TASK_SCAN_2", "Low-Alt Scan (ID 2)")
            elif btn == 2:
                self.trigger_marker_task(3, "TASK_DROP_3", "Payload Drop (ID 3)")
            elif btn == 4:  # L1 -> Brake
                self.takeoff_stage = None
                self.control_mode = "MANUAL"
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.set_ap_mode("GUIDED")
                self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                self.set_status("PS3 [L1] BRAKE: Holding position")
            elif btn == 5:  # R1 -> Auto Tour
                self.takeoff_stage = None
                self.set_ap_mode("GUIDED")
                self.control_mode = "AUTO_TOUR"
                self.tour_idx = 0
                self.set_status("PS3 [R1]: Auto-Touring all 4 marker zones!")
            elif btn == 10:  # L3 -> Autonomous Search & Handoff
                self.start_autonomous_handoff(2)
            elif btn == 11:  # R3 -> Summon Rover to current quad position
                self.summon_rover()
            elif btn == 8:   # Select -> Land
                self.takeoff_stage = None
                self.control_mode = "MANUAL"
                self.set_ap_mode("LAND")
                self.set_status("PS3 [Select]: Landing...")
            elif btn == 9:   # Start -> Takeoff
                self.start_takeoff(3.0)

        if self.joy.fd is None:
            self.joy_active = False
            return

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
                self.set_status("PS3 Stick Override -> MANUAL")
            self.vx, self.vy, self.vz, self.yaw_rate = vx_cmd, vy_cmd, vz_cmd, yaw_cmd
        else:
            if self.joy_active:
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.joy_active = False

    def handle_key(self, key: int) -> bool:
        if key == -1:
            return True

        now = time.monotonic()
        if key == 27:
            return False
        if key == 9:
            if get_active_vehicle() == VEHICLE_ID:
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.set_status("[Tab] Handed PS3 controller to ROVER")
            else:
                set_active_vehicle(VEHICLE_ID)
                self.joy.try_open()
                self.set_status("[Tab] Claimed PS3 controller for QUAD")
            return True

        if key == ord("1"):
            self.control_mode = "MANUAL"
            self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.set_status("[1] MANUAL mode")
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
            self.set_status("[6] Auto-Touring all 4 marker zones!")
            return True
        elif key in (ord("h"), ord("H")):
            self.start_autonomous_handoff(2)
            return True
        elif key in (ord("t"), ord("T")):
            self.start_takeoff(3.0)
            return True
        elif key in (ord("l"), ord("L")):
            self.takeoff_stage = None
            self.control_mode = "MANUAL"
            self.set_ap_mode("LAND")
            self.set_status("[L] Landing...")
            return True
        elif key == ord(" "):
            self.takeoff_stage = None
            self.control_mode = "MANUAL"
            self.vx = self.vy = self.vz = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
            self.set_status("BRAKE: Holding position")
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
                self.set_status("Keyboard WASD override -> MANUAL")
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
                self.set_status("Waiting for EKF3 GPS lock...")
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
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    1, 0, 0, 0, 0, 0, 0,
                )
                self.last_cmd_time = now
                self.set_status("Arming motors...")
            return True
        if self.takeoff_stage == "CLIMBING":
            if self.alt_m >= 0.4:
                self.takeoff_stage = None
                self.climbing_until = now + 2.5
                self.set_status(f"Climbing to {self.pending_takeoff_alt:.1f}m!")
                return False
            if now - self.last_cmd_time >= 1.0:
                self.master.mav.command_long_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                    0, 0, 0, 0, 0, 0, self.pending_takeoff_alt,
                )
                self.last_cmd_time = now
                self.set_status(f"Commanding takeoff to {self.pending_takeoff_alt:.1f}m...")
            return True
        return False

    def _center_on_marker(self, marker_id: int) -> tuple[bool, float, float, float]:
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

        elif self.control_mode == "AUTO_TOUR":
            target_n, target_e, target_d = MARKER_WAYPOINTS_NED[self.tour_idx]
            self.send_local_ned_pos(target_n, target_e, target_d)
            dist = math.hypot(target_n - self.pos_ned[0], target_e - self.pos_ned[1])
            self.status_msg = f"Touring WP {self.tour_idx} ({target_n}, {target_e}) | Dist: {dist:.2f}m"
            if dist < 0.35:
                self.tour_idx = (self.tour_idx + 1) % len(MARKER_WAYPOINTS_NED)

        elif self.control_mode == "AUTO_HANDOFF":
            det = self.visible_markers.get(self.handoff_target_id)
            if det is not None:
                _, cam_x, cam_y, cam_z = det
                target_n, target_e = camera_to_ned(
                    self.pos_ned, self.yaw, cam_x, cam_y, cam_z, mount="down"
                )
                self.last_handoff_ned = (target_n, target_e)
                self.dispatch_rover_to_ned(target_n, target_e, reason="GOTO_TARGET")
                self.send_local_ned_pos(target_n, target_e, -3.5)
                self.control_mode = "MANUAL"
                self.vx = self.vy = self.vz = self.yaw_rate = 0.0
                self.set_status(
                    f"Spotted ID {self.handoff_target_id} at ({target_n:.2f}N, {target_e:.2f}E) -> Rover Dispatched!"
                )
            else:
                target_n, target_e, target_d = MARKER_WAYPOINTS_NED[self.tour_idx]
                self.send_local_ned_pos(target_n, target_e, target_d)
                dist = math.hypot(target_n - self.pos_ned[0], target_e - self.pos_ned[1])
                self.status_msg = f"Handoff Search WP {self.tour_idx} for ID {self.handoff_target_id} | Dist: {dist:.2f}m"
                if dist < 0.40:
                    self.tour_idx = (self.tour_idx + 1) % len(MARKER_WAYPOINTS_NED)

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
                self.set_status("ID 0 Centered -> Touching down (LAND)!")
                return
            self.send_body_velocity(vx, vy, vz, 0.0)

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
                    self.set_status("ID 1 Centered -> Starting 360 Orbit Inspection!")
                else:
                    self.send_body_velocity(vx, vy, 0.0, 0.0)
            elif self.task_phase == 1:
                if now - self.task_timer >= 10.0:
                    self.control_mode = "MANUAL"
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    self.set_status("ID 1 Orbit Complete -> Hovering")
                else:
                    self.send_body_velocity(0.0, 0.55, 0.0, -math.radians(36.0))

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
                    self.set_status("ID 2 at 1.0m -> Holding 2s for high-res scan...")
                self.send_body_velocity(vx, vy, vz, 0.0)
            elif self.task_phase == 1:
                self.send_body_velocity(vx, vy, 0.0, 0.0)
                if now - self.task_timer >= 2.0:
                    self.task_phase = 2
                    self.set_status("ID 2 Scan done -> Climbing back to 3.0m...")
            elif self.task_phase == 2:
                if self.alt_m >= 2.9:
                    self.control_mode = "MANUAL"
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    self.set_status("ID 2 Scan Complete -> Hovering at 3.0m")
                else:
                    self.send_body_velocity(0.0, 0.0, -0.5, 0.0)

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
                    self.set_status("ID 3 at 0.5m -> Releasing payload...")
                self.send_body_velocity(vx, vy, vz, 0.0)
            elif self.task_phase == 1:
                self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                if now - self.task_timer >= 1.5:
                    self.task_phase = 2
                    self.set_status("Payload dropped -> Climbing back to 3.0m...")
            elif self.task_phase == 2:
                if self.alt_m >= 2.9:
                    self.control_mode = "MANUAL"
                    self.send_body_velocity(0.0, 0.0, 0.0, 0.0)
                    self.set_status("ID 3 Drop Complete -> Hovering at 3.0m")
                else:
                    self.send_body_velocity(0.0, 0.0, -0.6, 0.0)


def ui_loop(stdscr):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    ctrl = QuadController()
    last_tick = 0.0

    try:
        while ctrl.node.ok():
            ctrl.poll_base_telemetry()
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
                safe_addstr(stdscr, 6, 0, "Flight   : [Start/T] Takeoff | [Sel/L] Land | [R1/6] Tour | [L3/H] Handoff | [R3/C] Summon")
                safe_addstr(stdscr, 7, 0, "Controls : [L1/Space] Brake | [R2/Tab] Switch Vehicle | Logs: logs/quad_gcs.log")
                safe_addstr(stdscr, 8, 0, f"Status: {ctrl.status_msg}")
                stdscr.refresh()

            time.sleep(0.01)
    finally:
        ctrl.joy.close()


if __name__ == "__main__":
    curses.wrapper(ui_loop)
