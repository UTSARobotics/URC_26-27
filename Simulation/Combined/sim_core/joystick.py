import fcntl
import os
import struct
import time

ACTIVE_LOCK_FILE = "/tmp/urc_active_vehicle"
JOY_DEVICE = "/dev/input/js0"
DEADZONE = 0.12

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
    """Zero-dependency non-blocking reader for PS3 / Linux /dev/input/js0."""

    def __init__(self, vehicle_id: str, device: str = JOY_DEVICE):
        self.vehicle_id = vehicle_id
        self.device = device
        self.fd = None
        self.name = "None (Keyboard WASD)"
        self.axes = {}
        self.num_axes = 0
        self.last_probe = 0.0
        self.try_open()

    def try_open(self):
        if get_active_vehicle() != self.vehicle_id:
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
        if get_active_vehicle() != self.vehicle_id:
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
                elif base_type == JS_EVENT_BUTTON and not (ev_type & JS_EVENT_INIT) and value == 1:
                    pressed_buttons.append(number)
            except BlockingIOError:
                break
            except OSError:
                self.close()
                break

        return pressed_buttons
