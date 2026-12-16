import curses
import math
import os
import time

from pymavlink import mavutil
from sim_core import (
    BaseVehicleController,
    apply_deadzone,
    get_active_vehicle,
    safe_addstr,
    set_active_vehicle,
    wrap_angle,
)

MAVLINK_CONN = os.environ.get("ROVER_MAVLINK", "tcp:127.0.0.1:5770")
VEHICLE_ID = "rover"
OTHER_VEHICLE_ID = "quad"
BTN_R2 = 7

ROS_TOPIC = "rover_aruco_detections"
WRIST_TOPIC = "rover_wrist_detections"
CMD_TOPIC = "urc_vehicle_cmd"
ARM_CMD_TOPIC = "rover_arm_cmd"
TASK_SCORE_TOPIC = "urc_task_status"
RENDEZVOUS_TOL_M = 0.60

MAX_FWD_SPEED = 1.6
MAX_YAW_RATE = math.radians(75.0)
KEY_HOLD_TIMEOUT = 0.25

KP_STEER = 1.35
KP_APPROACH = 0.75
MAX_AUTO_SPEED = 0.85
MAX_AUTO_YAW = math.radians(55.0)

MARKER_WAYPOINTS_NED = [
    (3.0, 0.0),     # ID 0 (North)
    (0.0, 3.5),     # ID 1 (East)
    (3.0, -2.5),    # ID 2 (North-West)
    (-3.0, 0.0),    # ID 3 (South)
]

ARM_PRESETS = {
    "STOW":      [0.0, -0.85,  1.45, -0.60, 0.030],
    "PRE_GRASP": [0.0,  0.45,  0.45, -0.90, 0.035],
    "USB_ALIGN": [0.0,  0.25,  0.25, -0.50, 0.005],
    "SOIL_DIG":  [0.0,  1.25,  0.85, -0.85, 0.035],
    "BIN_DROP":  [2.35, -0.35, 1.15, -0.80, 0.035],
}

# Task Station Coords
USB_STATION_NED = (2.15, 2.15)
SOIL_ZONE_NED = (-2.45, -2.45)

# Wrist-Camera Visual Servoing Gains (wrist_cam: +cam_x right, +cam_y down, +cam_z forward)
KP_WRIST_YAW = 0.45
KP_WRIST_VERT = 0.40
KP_WRIST_DEPTH = 0.35



class RoverController(BaseVehicleController):
    def __init__(self, master=None, node=None):
        super().__init__(VEHICLE_ID, MAVLINK_CONN, ROS_TOPIC, master=master, node=node)
        self.wrist_sub = None
        self.cmd_sub = None
        self.score_sub = None
        self.arm_pub = self.node.publisher(ARM_CMD_TOPIC, message_size=512, rate=20)

        self.control_mode = "MANUAL"
        self.quad_target_ned = (0.0, 0.0)
        self.target_label = "Drone"
        self.last_cmd_ts = time.time()
        self.pivot_dir = 0

        self.task_phase = 0
        self.task_timer = 0.0
        self.tour_idx = 0

        self.wrist_markers = {}
        self.task_status = {}
        self.prev_milestones = (False, False, False)

        self.arm_pose = list(ARM_PRESETS["STOW"])
        self.arm_preset_name = "STOW"
        self.send_arm_pose("STOW")

        self.arm_stage = None
        self.last_cmd_time = 0.0

        self.vx = 0.0
        self.yaw_rate = 0.0
        self.last_key_time = 0.0
        self.joy_active = False

        self.set_status("Ready. Press PS3 [Start] or [T] to Arm Rover.")

    def send_arm_pose(self, preset_name=None):
        if preset_name and preset_name in ARM_PRESETS:
            self.arm_pose = list(ARM_PRESETS[preset_name])
            self.arm_preset_name = preset_name
        else:
            self.arm_preset_name = "CUSTOM"

        self.arm_pose[0] = max(-2.6, min(2.6, self.arm_pose[0]))
        self.arm_pose[1] = max(-1.8, min(1.8, self.arm_pose[1]))
        self.arm_pose[2] = max(-2.4, min(2.4, self.arm_pose[2]))
        self.arm_pose[3] = max(-2.0, min(2.0, self.arm_pose[3]))
        self.arm_pose[4] = max(0.0, min(0.035, self.arm_pose[4]))

        self.log.info(f"ARM_CMD [{self.arm_preset_name}]: {[round(x, 3) for x in self.arm_pose]}")
        self.arm_pub.publish({
            "pose": list(self.arm_pose),
            "ts": time.time(),
        })

    def start_arming(self):
        self.control_mode = "MANUAL"
        self.arm_stage = "WAIT_EKF"
        self.last_cmd_time = 0.0
        self.set_status("Arming rover queued...")

    def _drive_to_ned_point(self, target_n: float, target_e: float, tol_m: float = 0.35) -> tuple[bool, float]:
        """Drive rover to (target_n, target_e) using latched pivot + proportional steering. Returns (arrived, dist)."""
        dn = target_n - self.pos_ned[0]
        de = target_e - self.pos_ned[1]
        dist = math.hypot(dn, de)

        if dist <= tol_m:
            self.pivot_dir = 0
            self.send_body_drive(0.0, 0.0)
            return True, dist

        desired_yaw = math.atan2(de, dn)
        yaw_err = wrap_angle(desired_yaw - self.yaw)

        if abs(yaw_err) > math.radians(140.0):
            if self.pivot_dir == 0:
                self.pivot_dir = 1 if yaw_err >= 0 else -1
        elif abs(yaw_err) < math.radians(30.0):
            self.pivot_dir = 0

        if self.pivot_dir != 0:
            yaw_cmd = self.pivot_dir * MAX_YAW_RATE * 0.75
            vx_cmd = 0.0
        else:
            yaw_cmd = max(-MAX_YAW_RATE, min(MAX_YAW_RATE, 1.8 * yaw_err))
            vx_cmd = (
                min(MAX_FWD_SPEED * 0.75, max(0.30, 0.85 * dist)) * math.cos(yaw_err)
                if abs(yaw_err) < math.radians(45.0)
                else 0.0
            )

        self.send_body_drive(vx_cmd, yaw_cmd)
        return False, dist


    def trigger_marker_task(self, req_id: int, task_mode: str, task_label: str):
        if req_id not in self.visible_markers:
            self.set_status(f"Cannot start {task_label}: Marker ID {req_id} NOT in view!")
            return
        self.arm_stage = None
        self.set_ap_mode("GUIDED")
        self.control_mode = task_mode
        self.task_phase = 0
        self.task_timer = time.monotonic()
        self.set_status(f"Detected ID {req_id}! Running {task_label}...")

    def send_body_drive(self, vx_fwd: float, yaw_r: float = 0.0):
        self.send_body_velocity(vx_fwd, 0.0, 0.0, yaw_r)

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
        self.poll_base_telemetry()

        wrist_dets = self._lazy_read("wrist_sub", WRIST_TOPIC)
        if wrist_dets is not None:
            self.wrist_markers = {int(d[0]): d for d in wrist_dets}

        score_msg = self._lazy_read("score_sub", TASK_SCORE_TOPIC)
        if isinstance(score_msg, dict):
            self.task_status = score_msg
            milestones = (
                bool(score_msg.get("usb_inserted")),
                bool(score_msg.get("switch_flipped")),
                bool(score_msg.get("rock_collected")),
            )
            if milestones != self.prev_milestones:
                self.prev_milestones = milestones
                self.log.info(f"TASK_MILESTONE_UPDATE: {score_msg}")

        cmd_msg = self._lazy_read("cmd_sub", CMD_TOPIC)
        if isinstance(cmd_msg, dict) and cmd_msg.get("target") == "rover":
            ts = float(cmd_msg.get("ts", 0.0))
            cmd_type = cmd_msg.get("cmd")
            if ts > self.last_cmd_ts and (time.time() - ts) < 2.0 and cmd_type in ("GOTO_QUAD", "GOTO_TARGET"):
                self.last_cmd_ts = ts
                self.pivot_dir = 0
                self.quad_target_ned = (float(cmd_msg["north"]), float(cmd_msg["east"]))
                self.target_label = "Target" if cmd_type == "GOTO_TARGET" else "Drone"
                self.arm_stage = None
                self.set_ap_mode("GUIDED")
                self.control_mode = "GOTO_QUAD"
                self.set_status(
                    f"[{cmd_type}] Driving to {self.target_label} at ({self.quad_target_ned[0]:.2f}N, {self.quad_target_ned[1]:.2f}E)..."
                )

    def poll_joystick(self):
        pressed = self.joy.poll()
        for btn in pressed:
            if btn == BTN_R2:
                self.vx = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.set_status("Controller handed off to QUADCOPTER [R2]")
                return
            elif btn == 0:
                self.trigger_marker_task(0, "TASK_DOCK_0", "Precision Dock (ID 0)")
            elif btn == 1:
                self.trigger_marker_task(1, "TASK_ORBIT_1", "360 Orbit Inspect (ID 1)")
            elif btn == 3:
                self.trigger_marker_task(2, "TASK_SCAN_2", "Sample Inspection (ID 2)")
            elif btn == 2:
                self.trigger_marker_task(3, "TASK_DROP_3", "Payload Drop (ID 3)")
            elif btn == 4:
                self.arm_stage = None
                self.control_mode = "MANUAL"
                self.vx = self.yaw_rate = 0.0
                self.set_ap_mode("HOLD")
                self.set_status("PS3 [L1] E-BRAKE: Rover in HOLD")
            elif btn == 5:
                self.arm_stage = None
                self.set_ap_mode("GUIDED")
                self.control_mode = "AUTO_TOUR"
                self.tour_idx = 0
                self.set_status("PS3 [R1]: Auto-Touring all 4 ground zones!")
            elif btn == 8:
                self.arm_stage = None
                self.control_mode = "MANUAL"
                self.set_ap_mode("HOLD")
                self.set_status("PS3 [Select]: Parked (HOLD)")
            elif btn == 9:
                self.start_arming()

        if self.joy.fd is None:
            self.joy_active = False
            return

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
                self.set_status("PS3 Stick Override -> MANUAL (GUIDED)")
            self.vx, self.yaw_rate = vx_cmd, yaw_cmd
        else:
            if self.joy_active:
                self.vx = self.yaw_rate = 0.0
            self.joy_active = False

    def handle_key(self, key: int) -> bool:
        if key == -1:
            return True

        now = time.monotonic()
        if key == 27:
            return False
        if key == 9:
            if get_active_vehicle() == VEHICLE_ID:
                self.vx = self.yaw_rate = 0.0
                self.joy_active = False
                self.joy.close()
                set_active_vehicle(OTHER_VEHICLE_ID)
                self.set_status("[Tab] Handed PS3 controller to QUADCOPTER")
            else:
                set_active_vehicle(VEHICLE_ID)
                self.joy.try_open()
                self.set_status("[Tab] Claimed PS3 controller for ROVER")
            return True

        if key == ord("1"):
            self.control_mode = "MANUAL"
            self.vx = self.yaw_rate = 0.0
            self.set_ap_mode("GUIDED")
            self.set_status("[1] MANUAL drive mode")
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
            self.set_status("[6] Auto-Touring all 4 ground zones!")
            return True

        elif key == ord("7"):
            self.send_arm_pose("STOW")
            self.set_status("[7] Arm -> STOW")
            return True
        elif key == ord("8"):
            self.send_arm_pose("PRE_GRASP")
            self.set_status("[8] Arm -> PRE_GRASP")
            return True
        elif key == ord("9"):
            self.send_arm_pose("USB_ALIGN")
            self.set_status("[9] Arm -> USB_ALIGN")
            return True
        elif key == ord("0"):
            self.send_arm_pose("SOIL_DIG")
            self.set_status("[0] Arm -> SOIL_DIG")
            return True
        elif key == ord("-"):
            self.send_arm_pose("BIN_DROP")
            self.set_status("[-] Arm -> BIN_DROP")
            return True

        elif key in (ord("g"), ord("G")):
            self.arm_pose[4] = 0.0 if self.arm_pose[4] > 0.015 else 0.035
            self.send_arm_pose()
            state = "OPEN" if self.arm_pose[4] > 0.015 else "CLOSED"
            self.set_status(f"[G] Gripper {state} ({self.arm_pose[4]:.3f}m)")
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

        elif key in (ord("v"), ord("V")):
            self.arm_stage = None
            self.pivot_dir = 0
            self.set_ap_mode("GUIDED")
            self.control_mode = "AUTO_USB_SERVICING"
            self.task_phase = 0
            self.task_timer = now
            self.set_status("[V] Starting Autonomous USB Servicing & Switch Flip...")
            return True
        elif key in (ord("b"), ord("B")):
            self.arm_stage = None
            self.pivot_dir = 0
            self.set_ap_mode("GUIDED")
            self.control_mode = "AUTO_SAMPLE_COLLECT"
            self.task_phase = 0
            self.task_timer = now
            self.set_status("[B] Starting Autonomous Soil/Rock Retrieval...")
            return True


        if key in (ord("t"), ord("T")):
            self.start_arming()
            return True
        elif key == ord(" "):
            self.arm_stage = None
            self.control_mode = "MANUAL"
            self.vx = self.yaw_rate = 0.0
            self.set_ap_mode("HOLD")
            self.set_status("BRAKE: Rover in HOLD")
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
                self.set_status("Keyboard WASD override -> MANUAL")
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
                self.set_status("Waiting for EKF3 GPS lock...")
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
                self.set_status("Rover Armed & Ready in GUIDED!")
                return False
            elif now - self.last_cmd_time >= 1.0:
                self.master.mav.command_long_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    1, 0, 0, 0, 0, 0, 0,
                )
                self.last_cmd_time = now
                self.set_status("Arming rover drive motors...")
            return True
        return False

    def _track_marker_ground(self, marker_id: int, target_dist: float) -> tuple[bool, float, float, float]:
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

        elif self.control_mode == "AUTO_TOUR":
            target_n, target_e = MARKER_WAYPOINTS_NED[self.tour_idx]
            self.send_local_ned_pos(target_n, target_e, 0.0)
            dist = math.hypot(target_n - self.pos_ned[0], target_e - self.pos_ned[1])
            self.status_msg = f"Touring WP {self.tour_idx} ({target_n}, {target_e}) | Dist: {dist:.2f}m"
            if dist < 0.45:
                self.tour_idx = (self.tour_idx + 1) % len(MARKER_WAYPOINTS_NED)

        elif self.control_mode == "TASK_DOCK_0":
            vis, vx, yaw_r, z = self._track_marker_ground(0, target_dist=0.50)
            if not vis:
                self.send_body_drive(0.0, 0.0)
                return
            if abs(z - 0.50) < 0.08 and abs(yaw_r) < 0.15:
                self.control_mode = "MANUAL"
                self.set_ap_mode("HOLD")
                self.set_status("ID 0 Docked -> Parking brake engaged (HOLD)!")
                return
            self.send_body_drive(vx, yaw_r)

        elif self.control_mode == "TASK_ORBIT_1":
            if self.task_phase == 0:
                vis, vx, yaw_r, z = self._track_marker_ground(1, target_dist=1.10)
                if not vis:
                    self.send_body_drive(0.0, 0.0)
                    return
                if abs(z - 1.10) < 0.15 and abs(yaw_r) < 0.18:
                    self.task_phase = 1
                    self.task_timer = now
                    self.set_status("ID 1 Reached -> Starting 360 Perimeter Circle!")
                else:
                    self.send_body_drive(vx, yaw_r)
            elif self.task_phase == 1:
                if now - self.task_timer >= 12.0:
                    self.control_mode = "MANUAL"
                    self.send_body_drive(0.0, 0.0)
                    self.set_status("ID 1 Perimeter Orbit Complete -> Stopped")
                else:
                    self.send_body_drive(0.58, math.radians(30.0))

        elif self.control_mode == "TASK_SCAN_2":
            if self.task_phase == 0:
                vis, vx, yaw_r, z = self._track_marker_ground(2, target_dist=0.55)
                if not vis:
                    self.send_body_drive(0.0, 0.0)
                    return
                if abs(z - 0.55) < 0.08:
                    self.task_phase = 1
                    self.task_timer = now
                    self.set_status("ID 2 at 0.55m -> Holding 2s for sample scan...")
                else:
                    self.send_body_drive(vx, yaw_r)
            elif self.task_phase == 1:
                self.send_body_drive(0.0, 0.0)
                if now - self.task_timer >= 2.0:
                    self.task_phase = 2
                    self.task_timer = now
                    self.set_status("ID 2 Scan done -> Reversing clear...")
            elif self.task_phase == 2:
                if now - self.task_timer >= 1.5:
                    self.control_mode = "MANUAL"
                    self.send_body_drive(0.0, 0.0)
                    self.set_status("ID 2 Inspection Complete -> Ready")
                else:
                    self.send_body_drive(-0.45, 0.0)

        elif self.control_mode == "TASK_DROP_3":
            if self.task_phase == 0:
                vis, vx, yaw_r, z = self._track_marker_ground(3, target_dist=0.45)
                if not vis:
                    self.send_body_drive(0.0, 0.0)
                    return
                if abs(z - 0.45) < 0.08:
                    self.task_phase = 1
                    self.task_timer = now
                    self.set_status("ID 3 Reached -> Releasing ground payload...")
                else:
                    self.send_body_drive(vx, yaw_r)
            elif self.task_phase == 1:
                self.send_body_drive(0.0, 0.0)
                if now - self.task_timer >= 1.5:
                    self.task_phase = 2
                    self.task_timer = now
                    self.set_status("Payload dropped -> Pulling away...")
            elif self.task_phase == 2:
                if now - self.task_timer >= 1.5:
                    self.control_mode = "MANUAL"
                    self.send_body_drive(0.0, 0.0)
                    self.set_status("ID 3 Drop Complete -> Ready")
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
                self.set_status(f"Arrived at {self.target_label} ({dist:.2f}m away) -> HOLD")
            else:
                desired_yaw = math.atan2(de, dn)
                yaw_err = wrap_angle(desired_yaw - self.yaw)

                if abs(yaw_err) > math.radians(140.0):
                    if self.pivot_dir == 0:
                        self.pivot_dir = 1 if yaw_err >= 0 else -1
                elif abs(yaw_err) < math.radians(30.0):
                    self.pivot_dir = 0

                if self.pivot_dir != 0:
                    yaw_cmd = self.pivot_dir * MAX_YAW_RATE * 0.75
                    vx_cmd = 0.0
                else:
                    yaw_cmd = max(-MAX_YAW_RATE, min(MAX_YAW_RATE, 1.8 * yaw_err))
                    vx_cmd = (
                        min(MAX_FWD_SPEED * 0.75, max(0.35, 0.85 * dist)) * math.cos(yaw_err)
                        if abs(yaw_err) < math.radians(45.0)
                        else 0.0
                    )

                self.send_body_drive(vx_cmd, yaw_cmd)
                self.status_msg = (
                    f"Going to {self.target_label} ({target_n:.1f}N, {target_e:.1f}E) | "
                    f"Dist: {dist:.2f}m | Hdg err: {math.degrees(yaw_err):+.0f}deg"
                )

        # Drive to Equipment Servicing Station and HOLD
        elif self.control_mode == "AUTO_USB_SERVICING":
            arrived, dist = self._drive_to_ned_point(*USB_STATION_NED, tol_m=0.35)
            self.status_msg = f"[USB Station] Driving to ({USB_STATION_NED[0]:.2f}N, {USB_STATION_NED[1]:.2f}E) | Dist: {dist:.2f}m"
            if arrived:
                self.control_mode = "MANUAL"
                self.set_ap_mode("HOLD")
                self.set_status("Arrived at Equipment Servicing Station -> HOLD")

        # Drive to Soil & Rock Sampling Zone and HOLD
        elif self.control_mode == "AUTO_SAMPLE_COLLECT":
            arrived, dist = self._drive_to_ned_point(*SOIL_ZONE_NED, tol_m=0.52)
            self.status_msg = f"[Soil Zone] Driving to ({SOIL_ZONE_NED[0]:.2f}N, {SOIL_ZONE_NED[1]:.2f}E) | Dist: {dist:.2f}m"
            if arrived:
                self.control_mode = "MANUAL"
                self.set_ap_mode("HOLD")
                self.set_status("Arrived at Soil & Rock Sampling Zone -> HOLD")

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

                safe_addstr(stdscr, 7, 0, "Drive: [Start/T] Arm | [1] Man | [2-5] ID0-3 | [6] Tour | [V] AutoUSB | [B] AutoSample")
                safe_addstr(stdscr, 8, 0, "Arm  : [7] Stow | [8] PreGrasp | [9] USB | [0] Soil | [-] Bin | [G] Grip | [I/K/U/O/J/L] Jog")
                safe_addstr(stdscr, 9, 0, "Logs : logs/rover_gcs.log")
                safe_addstr(stdscr, 10, 0, f"Status: {ctrl.status_msg}")
                stdscr.refresh()

            time.sleep(0.01)
    finally:
        ctrl.joy.close()


if __name__ == "__main__":
    curses.wrapper(ui_loop)
