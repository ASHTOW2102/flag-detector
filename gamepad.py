"""Read and vibrate Xbox-style controllers (including USB dongle ones) on Windows."""
import ctypes
import time

STICK_DEADZONE = 12000   # stick range is -32768..32767
BUTTON_A = 0x1000


class _Pad(ctypes.Structure):
    _fields_ = [("buttons", ctypes.c_uint16), ("lt", ctypes.c_uint8), ("rt", ctypes.c_uint8),
                ("lx", ctypes.c_int16), ("ly", ctypes.c_int16),
                ("rx", ctypes.c_int16), ("ry", ctypes.c_int16)]


class _State(ctypes.Structure):
    _fields_ = [("packet", ctypes.c_uint32), ("pad", _Pad)]


class _Vibration(ctypes.Structure):
    _fields_ = [("strong", ctypes.c_uint16), ("weak", ctypes.c_uint16)]


class Gamepad:
    """Uses every connected controller: any stick can drive, and all of them vibrate."""

    def __init__(self):
        self.stop_at = 0.0
        self.slots, self.next_scan = [], 0.0
        self.a_was_down = False
        try:
            self.xinput = ctypes.WinDLL("xinput1_4")
        except (AttributeError, OSError):
            self.xinput = None
            print("Controller: not supported on this system")
            return
        self._scan()
        print(f"Controller: {len(self.slots)} found" if self.slots else "Controller: not found, is it switched on?")

    def _scan(self):
        state = _State()
        self.slots = [i for i in range(4) if self.xinput.XInputGetState(i, ctypes.byref(state)) == 0]
        self.next_scan = time.time() + 2   # looking at empty slots is slow, so not every frame

    def poll(self):
        """Return (stick letter f/b/l/r/s, True if button A was just pressed)."""
        if self.xinput is None:
            return "s", False
        now = time.time()
        if now > self.next_scan:
            self._scan()
        if self.stop_at and now > self.stop_at:
            self._set(0)
            self.stop_at = 0.0
        stick, a_down = "s", False
        for i in self.slots:
            state = _State()
            if self.xinput.XInputGetState(i, ctypes.byref(state)) != 0:
                continue
            x, y = state.pad.lx, state.pad.ly
            a_down |= bool(state.pad.buttons & BUTTON_A)
            if stick == "s" and max(abs(x), abs(y)) > STICK_DEADZONE:
                stick = ("r" if x > 0 else "l") if abs(x) > abs(y) else ("f" if y > 0 else "b")
        pressed, self.a_was_down = a_down and not self.a_was_down, a_down
        return stick, pressed

    def vibrate(self, seconds=0.5):
        """Start vibrating; poll() stops it. Returns how many controllers accepted it."""
        self.stop_at = max(self.stop_at, time.time() + seconds)
        return self._set(65535)

    def stop(self):
        self.stop_at = 0.0
        self._set(0)

    def _set(self, power):
        if self.xinput is None:
            return 0
        v = _Vibration(power, power)
        return sum(self.xinput.XInputSetState(i, ctypes.byref(v)) == 0 for i in self.slots)

    def close(self):
        self.stop()
