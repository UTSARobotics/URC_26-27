import time
from pymavlink import mavutil

# Connect to ArduPilot SITL (secondary MAVProxy output port)
master = mavutil.mavlink_connection("udp:127.0.0.1:14551")

print("Waiting for heartbeat...")
master.wait_heartbeat()
print(f"Connected to system {master.target_system}, component {master.target_component}")


def set_mode(mode_name: str):
    mode_id = master.mode_mapping()[mode_name]
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
    )
    # Wait until flight controller confirms mode change
    while True:
        hb = master.recv_match(type="HEARTBEAT", blocking=True)
        if hb.custom_mode == mode_id:
            print(f"Mode changed to {mode_name}")
            break


def wait_for_ekf():
    """Wait until EKF has a valid position estimate (pre-arm good)."""
    print("Waiting for EKF/GPS lock...")
    while True:
        msg = master.recv_match(type="SYS_STATUS", blocking=True)
        # Check sensor health bits (bit 21 = AHRS, bit 25 = pre-arm)
        prearm_ok = bool(msg.onboard_control_sensors_health & (1 << 25))
        if prearm_ok:
            print("Pre-arm checks passed!")
            break
        time.sleep(0.2)


def arm_and_takeoff(target_alt: float):
    set_mode("GUIDED")
    wait_for_ekf()

    print("Arming motors...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0,
    )
    master.motors_armed_wait()
    print("Armed!")

    print(f"Taking off to {target_alt}m...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0, target_alt,
    )

    # Monitor relative altitude until we reach ~95% of target
    while True:
        pos = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True)
        alt = pos.relative_alt / 1000.0  # mm -> meters
        print(f"Altitude: {alt:.2f} m")
        if alt >= target_alt * 0.95:
            print(f"Reached {target_alt}m!")
            break
        time.sleep(0.2)


def goto_local_ned(north: float, east: float, down: float):
    """Move to a position in meters relative to Home (NED frame: Down is negative for up)."""
    print(f"Flying to NED ({north}, {east}, {down})...")
    # Bitmask: ignore velocity, acceleration, yaw, yaw_rate (position only)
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
    arm_and_takeoff(10.0)
    time.sleep(3)

    # Fly 15m North, 5m East, maintaining 10m altitude (Down = -10)
    goto_local_ned(15.0, 5.0, -10.0)
    time.sleep(8)

    # Land and auto-disarm
    set_mode("RTL")
