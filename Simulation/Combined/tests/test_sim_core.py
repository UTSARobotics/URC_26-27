import math
import os
import sys
import time
from types import SimpleNamespace

import pytest

# Ensure project root is importable when running pytest from any working directory
ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

from sim_core.joystick import apply_deadzone
from sim_core.vision_math import camera_to_ned, wrap_angle
from quad_gcs import QuadController
from rover_gcs import RoverController


# ---------------------------------------------------------------------------
# Lightweight Mocks for MAVLink & ROS3 (No sockets or shared memory required)
# ---------------------------------------------------------------------------
class DummyMavSender:
    def __init__(self):
        self.sent_modes = []
        self.sent_commands = []
        self.sent_targets = []

    def command_long_send(self, target_sys, target_comp, command, confirmation, *params):
        self.sent_commands.append((command, params))

    def set_mode_send(self, target_sys, base_mode, custom_mode):
        self.sent_modes.append(custom_mode)

    def set_position_target_local_ned_send(
        self, time_boot_ms, target_sys, target_comp, coord_frame, type_mask,
        x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate
    ):
        self.sent_targets.append({
            "frame": coord_frame,
            "mask": type_mask,
            "pos": (x, y, z),
            "vel": (vx, vy, vz),
            "yaw": yaw,
            "yaw_rate": yaw_rate,
        })


class FakeMavlinkMaster:
    def __init__(self):
        self.target_system = 1
        self.target_component = 1
        self.mav = DummyMavSender()
        self._rx_queue = []

    def mode_mapping(self):
        return {"MANUAL": 0, "HOLD": 4, "GUIDED": 15, "LAND": 9}

    def recv_match(self, blocking=False):
        return self._rx_queue.pop(0) if self._rx_queue else None


class FakeTopicHandle:
    def __init__(self, name: str, bus: dict):
        self.name = name
        self.bus = bus

    def publish(self, msg):
        self.bus[self.name] = msg

    def recv(self, timeout=0.0):
        return self.bus.get(self.name)

    def read(self):
        return self.bus.get(self.name)


class FakeRosNode:
    def __init__(self, bus=None):
        self.bus = bus if bus is not None else {}

    def ok(self):
        return True

    def subscriber(self, topic: str):
        return FakeTopicHandle(topic, self.bus)

    def publisher(self, topic: str, message_size=512, rate=10):
        return FakeTopicHandle(topic, self.bus)


# ---------------------------------------------------------------------------
# 1. Pure Math & Joystick Unit Tests
# ---------------------------------------------------------------------------
def test_apply_deadzone():
    assert apply_deadzone(0.0) == 0.0
    assert apply_deadzone(0.11, dz=0.12) == 0.0
    assert apply_deadzone(-0.11, dz=0.12) == 0.0
    assert math.isclose(apply_deadzone(1.0, dz=0.12), 1.0)
    assert math.isclose(apply_deadzone(-1.0, dz=0.12), -1.0)
    mid = apply_deadzone(0.56, dz=0.12)
    assert math.isclose(mid, 0.5, abs_tol=1e-6)


def test_wrap_angle():
    assert math.isclose(wrap_angle(0.0), 0.0, abs_tol=1e-9)
    assert math.isclose(abs(wrap_angle(math.pi)), math.pi, abs_tol=1e-9)
    assert math.isclose(wrap_angle(3.0 * math.pi / 2.0), -math.pi / 2.0, abs_tol=1e-6)
    assert math.isclose(wrap_angle(-3.0 * math.pi / 2.0), math.pi / 2.0, abs_tol=1e-6)


def test_camera_to_ned_downward_camera():
    # Quad at (10N, 5E) facing North (yaw=0):
    # -cam_y = +2.0m ahead (North), +cam_x = +1.0m right (East) -> (12N, 6E)
    n, e = camera_to_ned((10.0, 5.0, -3.0), 0.0, cam_x=1.0, cam_y=-2.0, cam_z=3.0, mount="down")
    assert math.isclose(n, 12.0, abs_tol=1e-6)
    assert math.isclose(e, 6.0, abs_tol=1e-6)

    # Quad facing East (yaw = +pi/2):
    # +2.0m ahead is East (+2E), +1.0m right is South (-1N) -> (9N, 7E)
    n2, e2 = camera_to_ned((10.0, 5.0, -3.0), math.pi / 2.0, cam_x=1.0, cam_y=-2.0, cam_z=3.0, mount="down")
    assert math.isclose(n2, 9.0, abs_tol=1e-6)
    assert math.isclose(e2, 7.0, abs_tol=1e-6)


def test_camera_to_ned_front_camera():
    # Rover at (0N, 0E) facing South (yaw = pi), marker 4m ahead (cam_z=4.0), 0.5m left (cam_x=-0.5)
    n, e = camera_to_ned((0.0, 0.0, 0.0), math.pi, cam_x=-0.5, cam_y=0.0, cam_z=4.0, mount="front")
    assert math.isclose(n, -4.0, abs_tol=1e-6)
    assert math.isclose(e, 0.5, abs_tol=1e-6)


# ---------------------------------------------------------------------------
# 2. Multi-Vehicle Handoff & State Machine Integration Tests
# ---------------------------------------------------------------------------
def test_autonomous_drone_to_rover_handoff():
    shared_ros_bus = {}
    quad = QuadController(master=FakeMavlinkMaster(), node=FakeRosNode(shared_ros_bus))
    rover = RoverController(master=FakeMavlinkMaster(), node=FakeRosNode(shared_ros_bus))

    # Put quad in armed GUIDED flight at (1.0N, 2.0E, -3.0D), yaw = 0 (North)
    quad.armed = True
    quad.ap_mode = "GUIDED"
    quad.pos_ned = (1.0, 2.0, -3.0)
    quad.yaw = 0.0

    # Start autonomous search for Marker ID 2, then simulate spotting it 1.5m North, 0.5m East
    quad.start_autonomous_handoff(target_marker_id=2)
    assert quad.control_mode == "AUTO_HANDOFF"
    quad.visible_markers = {2: [2, 0.5, -1.5, 3.0]}
    quad.step_control()

    # Quad should dispatch GOTO_TARGET (2.5N, 2.5E) and return to overhead hover
    assert quad.last_handoff_ned == pytest.approx((2.5, 2.5), abs=1e-5)
    assert quad.control_mode == "MANUAL"

    # Rover polls telemetry and automatically transitions to GOTO_QUAD -> target (2.5N, 2.5E)
    rover.armed = True
    rover.ap_mode = "GUIDED"
    rover.pos_ned = (0.0, 0.0, 0.0)
    rover.poll_telemetry()

    assert rover.control_mode == "GOTO_QUAD"
    assert rover.target_label == "Target"
    assert rover.quad_target_ned == pytest.approx((2.5, 2.5), abs=1e-5)

    # Stepping rover control should command positive forward velocity and positive yaw toward NE
    # Step 1: At exact 45 deg heading error, rover pivots toward target first
    rover.step_control()
    pivot_cmd = rover.master.mav.sent_targets[-1]
    assert pivot_cmd["yaw_rate"] > 0.0

    # Step 2: Once yaw turns within 45 deg of target, rover drives forward while steering
    rover.yaw = math.radians(30.0)
    rover.step_control()
    drive_cmd = rover.master.mav.sent_targets[-1]
    assert drive_cmd["vel"][0] > 0.0
    assert drive_cmd["yaw_rate"] > 0.0



def test_rover_ignores_stale_handoff_commands():
    shared_ros_bus = {
        "urc_vehicle_cmd": {
            "target": "rover",
            "cmd": "GOTO_QUAD",
            "north": 5.0,
            "east": 5.0,
            "ts": time.time() - 10.0,  # Stale message from 10s ago
        }
    }
    rover = RoverController(master=FakeMavlinkMaster(), node=FakeRosNode(shared_ros_bus))
    rover.poll_telemetry()
    assert rover.control_mode == "MANUAL"


def test_rover_dock_task_transitions_to_hold():
    rover = RoverController(master=FakeMavlinkMaster(), node=FakeRosNode({}))
    rover.armed = True
    rover.ap_mode = "GUIDED"

    # Rejects task when Marker ID 0 is not visible
    rover.trigger_marker_task(0, "TASK_DOCK_0", "Precision Dock (ID 0)")
    assert rover.control_mode == "MANUAL"

    # Accepts task when Marker ID 0 is visible and aligned at 0.50m
    rover.visible_markers = {0: [0, 0.01, 0.0, 0.50]}
    rover.trigger_marker_task(0, "TASK_DOCK_0", "Precision Dock (ID 0)")
    assert rover.control_mode == "TASK_DOCK_0"

    rover.step_control()
    assert rover.control_mode == "MANUAL"
    assert rover.master.mav.sent_modes[-1] == 4  # HOLD mode ID

def test_auto_usb_servicing_drives_and_holds():
    rover = RoverController(master=FakeMavlinkMaster(), node=FakeRosNode({}))
    rover.armed = True
    rover.ap_mode = "GUIDED"

    assert rover.handle_key(ord("v")) is True
    assert rover.control_mode == "AUTO_USB_SERVICING"

    rover.pos_ned = (2.15, 2.15, 0.0)
    rover.step_control()
    assert rover.control_mode == "MANUAL"
    assert rover.master.mav.sent_modes[-1] == 4  # HOLD

def test_auto_sample_collect_drives_and_holds():
    rover = RoverController(master=FakeMavlinkMaster(), node=FakeRosNode({}))
    rover.armed = True
    rover.ap_mode = "GUIDED"

    assert rover.handle_key(ord("b")) is True
    assert rover.control_mode == "AUTO_SAMPLE_COLLECT"

    rover.pos_ned = (-2.45, -2.45, 0.0)
    rover.step_control()
    assert rover.control_mode == "MANUAL"
    assert rover.master.mav.sent_modes[-1] == 4  # HOLD
