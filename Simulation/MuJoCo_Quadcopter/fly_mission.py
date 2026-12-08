import time
from pymavlink import mavutil

# Connect to ArduPilot SITL (secondary MAVProxy output port)
master = mavutil.mavlink_connection("udp:127.0.0.1:14551")

print("Waiting for heartbeat...")
master.wait_heartbeat()
if master.target_component == 0:
    master.target_component = 1
print(f"Connected to system {master.target_system}, component {master.target_component}")


def set_mode(mode_name: str):
    mode_id = master.mode_mapping()[mode_name]
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
    )
    while True:
        hb = master.recv_match(type="HEARTBEAT", blocking=True)
        if hb.custom_mode == mode_id:
            print(f"Mode changed to {mode_name}")
            break


def wait_for_guided_ready():
    """Wait for EKF3 GPS position lock and Home origin before arming in GUIDED."""
    print("Waiting for EKF3 GPS position estimate & Home origin...")
    ekf_pos_ok = False
    home_set = False
    last_req = 0.0

    # 1. Wait until EKF3 reports horizontal & vertical position flags + Home origin
    while not (ekf_pos_ok and home_set):
        now = time.time()
        if now - last_req >= 1.0:
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_GET_HOME_POSITION,
                0,
                0, 0, 0, 0, 0, 0, 0,
            )
            last_req = now

        msg = master.recv_match(
            type=["EKF_STATUS_REPORT", "HOME_POSITION", "STATUSTEXT"],
            blocking=True,
            timeout=0.5,
        )
        if msg is None:
            continue

        mtype = msg.get_type()
        if mtype == "STATUSTEXT":
            print(f"[AP] {msg.text}")
            if "using GPS" in msg.text:
                ekf_pos_ok = True
        elif mtype == "HOME_POSITION":
            home_set = True
        elif mtype == "EKF_STATUS_REPORT":
            # Bit 4 (16): EKF_POS_HORIZ_ABS, Bit 5 (32): EKF_POS_VERT_ABS
            ekf_pos_ok = bool(msg.flags & 16) and bool(msg.flags & 32)

    # 2. Switch to GUIDED now that GPS position estimate is valid
    set_mode("GUIDED")

    # 3. Verify pre-arm health bit passes specifically inside GUIDED mode
    print("Verifying GUIDED pre-arm checks...")
    while True:
        msg = master.recv_match(type="SYS_STATUS", blocking=True, timeout=1.0)
        if msg and (msg.onboard_control_sensors_health & (1 << 25)):
            print("GUIDED pre-arm checks passed!")
            break
        time.sleep(0.2)


def arm_and_takeoff(target_alt: float):
    wait_for_guided_ready()

    print("Arming motors...")
    while not master.motors_armed():
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0,
        )

        deadline = time.time() + 2.0
        while time.time() < deadline:
            msg = master.recv_match(
                type=["COMMAND_ACK", "STATUSTEXT", "HEARTBEAT"],
                blocking=True,
                timeout=0.5,
            )
            if msg is None:
                continue
            if msg.get_type() == "STATUSTEXT":
                print(f"[AP] {msg.text}")
            elif (
                msg.get_type() == "COMMAND_ACK"
                and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
            ):
                if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print(f"Arm rejected (result={msg.result}), retrying...")
                break

        if master.motors_armed():
            break
        time.sleep(0.5)

    print("Armed!")

    print(f"Taking off to {target_alt}m...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0, target_alt,
    )

    while True:
        pos = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True)
        alt = pos.relative_alt / 1000.0
        print(f"Altitude: {alt:.2f} m")
        if alt >= target_alt * 0.95:
            print(f"Reached {target_alt}m!")
            break
        time.sleep(0.2)


def goto_local_ned(north: float, east: float, down: float):
    """Move to a position in meters relative to Home (NED frame: Down is negative for up)."""
    print(f"Flying to NED ({north}, {east}, {down})...")
    type_mask = 0b0000111111111000
    master.mav.set_position_target_local_ned_send(
        0,
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask,
        north, east, down,
        0, 0, 0,
        0, 0, 0,
        0, 0,
    )


if __name__ == "__main__":
    arm_and_takeoff(3.0)
    time.sleep(2)

    # Fly 2.0m North, 0.0m East, maintaining 3.0m altitude (directly over aruco_target)
    goto_local_ned(2.0, 0.0, -3.0)
    time.sleep(10)

    # Land cleanly at current location
    set_mode("LAND")
