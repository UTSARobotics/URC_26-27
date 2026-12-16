import curses
import math
import ros3 as rose
from pymavlink import mavutil
from .joystick import LinuxJoystick
from .logger import get_sector_logger


def safe_addstr(stdscr, row: int, col: int, text: str):
    max_y, max_x = stdscr.getmaxyx()
    if row >= max_y - 1 or col >= max_x - 1:
        return
    try:
        stdscr.addstr(row, col, text[: max_x - col - 1])
    except curses.error:
        pass


class BaseVehicleController:
    def __init__(self, vehicle_id: str, mavlink_conn: str, ros_topic: str, master=None, node=None):
        self.vehicle_id = vehicle_id
        self.log = get_sector_logger(f"{vehicle_id}_gcs")
        self.log.info(f"Initializing {vehicle_id} GCS (MAVLink={mavlink_conn}, ROS={ros_topic})")

        self.master = master or mavutil.mavlink_connection(mavlink_conn)
        if master is None:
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
                    0, msg_id, interval_us, 0, 0, 0, 0, 0,
                )

        self.node = node or rose.Node(f"{vehicle_id}_controller")
        self.sub = self.node.subscriber(ros_topic)
        self.joy = LinuxJoystick(vehicle_id)

        self.ap_mode = "UNKNOWN"
        self.armed = False
        self.alt_m = 0.0
        self.speed_mps = 0.0
        self.pos_ned = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.ekf_pos_ok = False
        self.gps_pos_ok = False
        self.visible_markers = {}
        self.status_msg = "Ready."

    def set_status(self, msg: str):
        if msg != self.status_msg:
            self.status_msg = msg
            self.log.info(f"STATUS: {msg}")

    def set_ap_mode(self, mode_name: str):
        mapping = self.master.mode_mapping()
        if mode_name in mapping:
            self.log.info(f"Commanding AP mode -> {mode_name}")
            self.master.mav.set_mode_send(
                self.master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mapping[mode_name],
            )

    def send_body_velocity(self, vx_fwd: float, vy_right: float, vz_down: float, yaw_r: float = 0.0):
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            0b0000011111000111,
            0, 0, 0, vx_fwd, vy_right, vz_down, 0, 0, 0, 0, yaw_r,
        )

    def send_local_ned_pos(self, north: float, east: float, down: float = 0.0):
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,
            north, east, down, 0, 0, 0, 0, 0, 0, 0, 0,
        )

    def poll_base_telemetry(self):
        while True:
            msg = self.master.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "HEARTBEAT" and msg.get_srcComponent() in (0, 1):
                new_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                inv_map = {v: k for k, v in self.master.mode_mapping().items()}
                new_mode = inv_map.get(msg.custom_mode, str(msg.custom_mode))
                if new_armed != self.armed or new_mode != self.ap_mode:
                    self.log.info(f"TELEM: armed={new_armed}, mode={new_mode}")
                self.armed = new_armed
                self.ap_mode = new_mode
            elif mtype == "GLOBAL_POSITION_INT":
                self.alt_m = msg.relative_alt / 1000.0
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
                self.log.warning(f"AP_STATUSTEXT: {msg.text}")
                self.status_msg = f"[AP] {msg.text}"
                if "using GPS" in msg.text:
                    self.ekf_pos_ok = True

        dets = self.sub.recv(timeout=0.0) if hasattr(self.sub, "recv") else self.sub.read()
        if dets is not None:
            self.visible_markers = {int(d[0]): d for d in dets}
