"""
TANK DASHBOARD - Raspberry Pi 4 + TWO LEGO EV3 bricks (single file)
 
  phone/laptop --external WiFi--> Pi web dashboard (arrows, servo, camera, motor test)
  Pi --USB(HID)--> EV3 #1 = RIGHT side, motors A + B + C + D
  Pi --USB(HID)--> EV3 #2 = LEFT  side, motors A + B
  Pi --GPIO--------> 1 servo (default GPIO 23)
  Pi USB camera ---> live MJPEG video inside the dashboard
 
HOW THE ARROWS DRIVE THE MOTORS
  FORWARD     right EV3 A B C D forward, left EV3 A B forward
  REVERSE     all configured motors reverse
  TURN LEFT   right EV3 forward, left EV3 reverse
  TURN RIGHT  left EV3 forward,  right EV3 reverse
  If a side physically runs the wrong way, flip INVERT_RIGHT / INVERT_LEFT below
  (or tick the "invert" boxes on the dashboard to try it live).
 
WHICH BRICK IS RIGHT, WHICH IS LEFT?
  Both bricks look the same to the Pi, so it tells them apart by their USB id
  (the EV3's Bluetooth MAC, shown in --list and on the dashboard).
    * Automatic (default): the id that sorts first is the RIGHT brick, the other is LEFT.
    * Fixed: put the ids into RIGHT_EV3_HOST / LEFT_EV3_HOST below.
  To see which physical brick got which side, run  python3 app.py --identify
  (right brick beeps ONCE, left brick beeps TWICE) or press "Beep" on the dashboard.
  Wrong way round? Press "Swap right/left EV3" on the dashboard, or swap the two ids in
  the config.
 
Run:
  sudo venv/bin/python3 app.py              # use the Pi's existing external WiFi
  sudo venv/bin/python3 app.py --hotspot    # create WiFi "shellturtank" + dashboard
  sudo venv/bin/python3 app.py --no-wifi    # same as the default (kept for compatibility)
  sudo venv/bin/python3 app.py --wifi-off   # turn the hotspot off again
  python3 app.py --list          # show the EV3 bricks the Pi can see
  python3 app.py --identify      # beep: 1 beep = RIGHT brick, 2 beeps = LEFT brick
  python3 app.py --check         # connect both bricks, report motor ports (no movement)
  python3 app.py --check --spin  # ALSO motor test: each motor alone, each brick, then
                                            # forward / reverse / left / right (tracks off the ground!)
 
Controls on the dashboard: arrow buttons (hold to drive) or arrow keys / WASD,
Space = stop, Q / E = servo left / right. Failsafe: tracks stop if the Pi gets
no drive command for 0.5 s (WiFi drop, closed tab, released button).
 
--- ONE-TIME SETUP ------------------------------------------------------
1) EV3 USB permission (then unplug and replug BOTH EV3s):
   sudo tee /etc/udev/rules.d/99-ev3.rules <<'EOF'
   SUBSYSTEM=="usb", ATTR{idVendor}=="0694", ATTR{idProduct}=="0005", MODE="0666"
   SUBSYSTEM=="hidraw", ATTRS{idVendor}=="0694", ATTRS{idProduct}=="0005", MODE="0666"
   EOF
   sudo udevadm control --reload-rules && sudo udevadm trigger
   Plug each EV3 into the Pi with a cable from the EV3's PC port (the mini-USB
   port next to the display). Both EV3s must be switched on.
 
2) WiFi: connect the Pi to the external WiFi before starting the app (for example,
   with the Raspberry Pi desktop or nmcli). The Pi and controlling device must be
   on the same network. The app serves the dashboard on the Pi's current WiFi IP.
   To create a temporary hotspot instead, run with --hotspot.

3) Run with the venv's python so the packages are found:
   sudo venv/bin/python3 app.py

4) Packages (inside the venv):
   pip install hidapi ev3_dc flask gpiozero opencv-python numpy smbus2 pyserial
   For steadier servo pulses (optional):  sudo pigpiod

5) Start automatically when the Pi boots using the existing WiFi:
   sudo bash install-startup.sh
   This installs and enables a systemd service. It runs app.py from this folder,
   restarts it if it exits, and starts it after the network is available.
 
--- SEA TURTLE EGG SENSORS: WIRING (power OFF the Pi while wiring) ------
   MLX90614 (GY-906 module)          Raspberry Pi 4 physical pin
     VIN  ------------------------>  pin 1   (3.3V)
     GND  ------------------------>  pin 6   (GND)
     SDA  ------------------------>  pin 3   (GPIO 2)
     SCL  ------------------------>  pin 5   (GPIO 3)
   MH-Z19C
     Vin  ------------------------>  pin 4   (5V, NOT 3.3V)
     GND  ------------------------>  pin 9   (GND)
     TX   ------------------------>  pin 10  (GPIO 15, Pi RXD)
     RX   ------------------------>  pin 8   (GPIO 14, Pi TXD)
   Optional buzzer (active, 3.3V module with its own driver)
     S    ------------------------>  pin 18  (GPIO 24)
     VCC  ------------------------>  pin 17  (3.3V)
     GND  ------------------------>  pin 14  (GND)
   (the servo signal stays on GPIO 23 = pin 16)

   Enable I2C and the serial port, then reboot:
     sudo raspi-config nonint do_i2c 0
     sudo raspi-config nonint do_serial_cons 1
     sudo raspi-config nonint do_serial_hw 0
     sudo reboot
   Packages (inside the venv):  pip install smbus2 pyserial

USING THE EGG DETECTOR
   1. Wait for the warm-up to finish (3 minutes).
   2. Park over NORMAL sand, wait 2 minutes, press "Set baseline" (30 s).
   3. Drive to a test spot, stop, and wait. EGG LIKELY needs BOTH:
        sand temperature  >= baseline + 0.6 C
        CO2               >= baseline + 40 ppm, held for 20 s
      Only one of the two = POSSIBLE.
-------------------------------------------------------------------------

NOTE: ev3_dc only supports EV3 LARGE and EV3 MEDIUM motors. A port the brick
reports as "nothing connected" (bad cable / loose plug / NXT motor) is rejected,
and the reason is shown in --check and on the dashboard.
-------------------------------------------------------------------------
"""
import os
import statistics
import socket
import struct
import subprocess
import sys
import threading
import time
 
os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")   # silence camera-probe warnings
 
import hid
import ev3_dc as ev3
import ev3_dc.ev3 as _ev3
from ev3_dc.exceptions import NoEV3
 
try:
    from ev3_dc.functions import port_motor_input
except Exception:                                    # only used for the port report
    port_motor_input = None
 
try:
    from ev3_dc.constants import opSound, TONE
    from ev3_dc.functions import LCX
    BEEP_OK = True
except Exception:
    BEEP_OK = False
 
try:
    import cv2
    import numpy as np
    CV_OK = True
except ImportError:
    CV_OK = False
 
try:
    from smbus2 import SMBus
except ImportError:
    SMBus = None

try:
    import serial
except ImportError:
    serial = None

try:
    from flask import Flask, Response, jsonify, request
    FLASK_ERROR = None
except ImportError as _exc:
    FLASK_ERROR = _exc
 
# ======================================================================
# CONFIG
# ======================================================================
PORT = 80                      # dashboard port (falls back to 8000 if 80 is not allowed)
 
RIGHT_EV3_HOST = None          # id of the RIGHT brick, e.g. "00:16:53:5B:F9:0B" (None = automatic)
LEFT_EV3_HOST = None           # id of the LEFT brick                              (None = automatic)
RIGHT_BRICK_MOTORS = "ABCD"     # motor ports used on the RIGHT brick
LEFT_BRICK_MOTORS = "AB"        # motor ports used on the LEFT brick
INVERT_LEFT = False            # set True if the left side drives backwards
INVERT_RIGHT = False           # set True if the right side drives backwards
 
SERVO_PIN = 23                 # BCM pin of the single servo
SERVO_START = 90               # angle at start (0-180)
 
CAMERA_INDEX = None            # None = auto-detect /dev/video0..5, or set a number
FAILSAFE_S = 0.5               # stop the tracks if no drive command for this long

WIFI_SSID = "shellturtank"     # WiFi name the Pi broadcasts
WIFI_PASSWORD = "tank12345"    # at least 8 characters
WIFI_IFACE = "wlan0"
WIFI_COUNTRY = "PH"            # radio regulatory country
WIFI_CHANNEL = 6               # 2.4 GHz: 1, 6 or 11
HOTSPOT_IP = "10.42.0.1"       # address of the Pi on its own WiFi
CAPTIVE_PORTAL = True          # open the dashboard automatically after joining
 
MLX_BUS = 1                    # I2C bus
MLX_ADDR = 0x5A                # MLX90614 address
CO2_PORT = "/dev/serial0"      # MH-Z19C serial port
BUZZER_PIN = 24                # BCM pin of the optional buzzer (None = no buzzer)
TEMP_DELTA_C = 0.6             # egg threshold: temperature rise over baseline
CO2_DELTA_PPM = 40             # egg threshold: CO2 rise over baseline
CO2_HOLD_S = 20                # CO2 rise must last this long
BASELINE_S = 30                # how long the baseline is averaged
WARMUP_S = 180                 # sensor warm-up after program start

TEST_SPEED = 0.30              # motor test speed (30 %)
TEST_SECONDS = 1.0             # run time of each test step
MOVED_DEG = 30                 # a motor counts as "moved" above this many degrees
 
# ======================================================================
# EV3 HID TRANSPORT (driver-free USB over hidapi, several bricks at once)
# ======================================================================
VID = 0x0694
PID = 0x0005
REPORT_SIZE = 1024
READ_TIMEOUT_MS = 400
 
UDEV_RULES = (
    'SUBSYSTEM=="usb", ATTR{idVendor}=="0694", ATTR{idProduct}=="0005", MODE="0666"\n'
    'SUBSYSTEM=="hidraw", ATTRS{idVendor}=="0694", ATTRS{idProduct}=="0005", MODE="0666"\n'
)
 
_original_connect_usb = _ev3._PhysicalEV3.connect_usb
_CONNECT_LOCK = threading.RLock()      # hid enumerate + the ev3_dc patch are not thread-safe
 
 
def _mac(entry):
    serial_no = (entry.get("serial_number") or "").strip().upper()
    if len(serial_no) != 12:
        return None
    return ":".join(serial_no[i:i + 2] for i in range(0, 12, 2))
 
 
def _path_str(path):
    return path.decode(errors="replace") if isinstance(path, bytes) else str(path)
 
 
def entry_id(entry):
    """stable id of an EV3: its MAC; if the serial is unreadable, its USB path"""
    return _mac(entry) or _path_str(entry["path"])
 
 
def list_brick_ids():
    with _CONNECT_LOCK:
        return sorted(entry_id(e) for e in hid.enumerate(VID, PID))
 
 
def pick_hosts(right_cfg=None, left_cfg=None):
    """-> (right_id, left_id); an id is None while that brick is not plugged in"""
    ids = list_brick_ids()
    right = right_cfg.upper() if right_cfg else None
    left = left_cfg.upper() if left_cfg else None
    free = [i for i in ids if i.upper() not in (right, left)]
    if right is None and left is None:
        right = ids[0] if len(ids) > 0 else None
        left = ids[1] if len(ids) > 1 else None
    elif right is None:
        right = free[0] if free else None
    elif left is None:
        left = free[0] if free else None
    return right, left
 
 
class HidEV3Device:
    """pyusb-shaped device object backed by hidapi"""
 
    def __init__(self, path):
        # set first so close()/__del__ are safe even if opening fails
        self._closed = True
        self._device = None
 
        dev = hid.device()
        try:
            dev.open_path(path)
        except Exception as exc:
            hint = ""
            if sys.platform.startswith("linux"):
                hint = (
                    " -- on Linux this is usually a permissions problem: install "
                    "this udev rule in /etc/udev/rules.d/99-ev3.rules, run 'sudo "
                    "udevadm control --reload-rules && sudo udevadm trigger', "
                    "replug the EV3, and make sure no other program is using "
                    "it:\n" + UDEV_RULES
                )
            raise NoEV3(f"could not open EV3 HID device ({exc}){hint}") from exc
 
        self._device = dev
        self._closed = False
 
    def write(self, endpoint, data, timeout_ms=None):
        # a command always starts on a fresh reply boundary; drop leftovers
        # from an unconsumed or timed-out reply first (timeout must be > 0)
        for _ in range(16):
            if not self._device.read(REPORT_SIZE + 1, 1):
                break
        # one report: payload up to 1024 bytes, prefixed by report id 0
        self._device.write(b"\x00" + bytes(data))
        return len(data)
 
    def read(self, endpoint, size=1024, timeout_ms=0):
        deadline = time.monotonic() + ((timeout_ms or READ_TIMEOUT_MS) / 1000)
        while True:
            remaining = deadline - time.monotonic()
            report = self._device.read(REPORT_SIZE + 1, max(1, int(remaining * 1000)))
            if report and any(report):
                total = struct.unpack("<H", bytes(report[:2]))[0] + 2
                return list(bytes(report[:total]))
            if time.monotonic() >= deadline:
                return []
 
    def close(self):
        if getattr(self, "_closed", True):
            return
        self._closed = True
        try:
            if self._device is not None:
                self._device.close()
        except Exception:
            pass
 
    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
 
 
def _connect_hid(self):
    entries = hid.enumerate(VID, PID)
    if not entries:
        raise NoEV3("No EV3 found on USB (HID)")
 
    if self._host is None and len(entries) > 1:
        raise NoEV3("multiple EV3 found, set the host: "
                    + ", ".join(sorted(entry_id(e) for e in entries)))
 
    chosen = None
    for entry in entries:
        if self._host is None or entry_id(entry).upper() == self._host.upper():
            chosen = entry
            break
    if chosen is None:
        found = ", ".join(sorted(entry_id(e) for e in entries))
        raise NoEV3(f"found EV3 devices: {found} but not {self._host}")
 
    self._device = HidEV3Device(chosen["path"])
    if self._host is None:
        self._host = entry_id(chosen)
 
 
def hid_install():
    _ev3._PhysicalEV3.connect_usb = _connect_hid
 
 
def hid_uninstall():
    _ev3._PhysicalEV3.connect_usb = _original_connect_usb
 
 
def hid_release(host):
    """allow reconnecting to the same brick later in this process"""
    try:
        _ev3._PhysicalEV3._devices.discard(host)
    except Exception:
        pass
 
 
# ======================================================================
# ONE EV3 BRICK (background thread: auto-reconnect + drive commands for one side)
# ======================================================================
PORT_BY_LETTER = {"A": ev3.PORT_A, "B": ev3.PORT_B, "C": ev3.PORT_C, "D": ev3.PORT_D}
PORT_LABEL = {v: k for k, v in PORT_BY_LETTER.items()}
TYPE_NAMES = {7: "EV3 large motor", 8: "EV3 medium motor"}
SIDES = ("right", "left")
SIDE_TAG = {"right": "R", "left": "L"}
SIDE_TITLE = {"right": "Right", "left": "Left"}
TEST_CHOICES = ("RA", "RB", "RC", "RD", "R", "LA", "LB", "L", "PATTERNS", "ALL")
 
 
def release_command_lock(brick):
    """ev3_dc keeps its command lock when a reply times out; free it"""
    lock = getattr(getattr(brick, "_physical_ev3", None), "_lock", None)
    try:
        while lock is not None and lock.locked():
            lock.release()
    except RuntimeError:
        pass
 
 
class EV3Link(threading.Thread):
    """One physical EV3 that drives one side of the tank."""
 
    def __init__(self, home, ports="AB", invert=False, brake=True, min_speed=8, step=5):
        super().__init__(daemon=True)
        self.home = home                    # which configured id this link opens
        self.side = home                    # which side it drives now (can be swapped)
        self.letters = ports.upper()
        self.ports = tuple(PORT_BY_LETTER[c] for c in self.letters)
        self.invert = invert
        self.brake = brake
        self.min_speed, self.step = min_speed, step
        self.status = {"ok": False, "id": None, "name": None, "battery": None,
                       "ports": {}, "motors": "", "missing": "",
                       "error": "not connected yet"}
        self.hold = False                   # True while the motor test drives the motors
        self._v = 0.0
        self._cmd_lock = threading.Lock()
        self._io_lock = threading.RLock()   # serialises everything that touches the motors
        self._brick = None
        self._motors = {}
        self._current = {}
        self._beep_req = False
        self._quit = threading.Event()
 
    # ---------- called from the web server ----------
    def set_drive(self, value):
        with self._cmd_lock:
            self._v = value
 
    def request_beep(self):
        self._beep_req = True
 
    def shutdown(self):
        self.set_drive(0.0)
        self._quit.set()
        if self.is_alive():
            self.join(timeout=3)
        self._close()
 
    # ---------- connection ----------
    def _resolve_host(self):
        right, left = pick_hosts(RIGHT_EV3_HOST, LEFT_EV3_HOST)
        host = right if self.home == "right" else left
        if host is None:
            raise RuntimeError(
                f"waiting for the {self.home} EV3 "
                f"({len(list_brick_ids())} EV3 found on USB)")
        return host
 
    def connect(self):
        self._close()
        with _CONNECT_LOCK:
            host = self._resolve_host()
            hid_install()
            try:
                brick = ev3.EV3(protocol=ev3.USB, host=host)
            finally:
                hid_uninstall()
        self._brick = brick
 
        # what does the brick itself report on each motor port?
        ports = {}
        for letter in self.letters:
            port = PORT_BY_LETTER[letter]
            ptype = None
            try:
                if port_motor_input is not None:
                    ptype = brick.sensors_as_dict.get(port_motor_input(port))
            except Exception:
                pass
            if ptype is None:
                type_name = "nothing connected"
            else:
                type_name = TYPE_NAMES.get(ptype, f"type {ptype} (not an EV3 motor)")
            ports[letter] = {"type": ptype, "type_name": type_name,
                             "motor": False, "error": ""}
 
        for letter in self.letters:
            try:
                self._motors[PORT_BY_LETTER[letter]] = ev3.Motor(
                    PORT_BY_LETTER[letter], ev3_obj=brick)
                ports[letter]["motor"] = True
            except Exception as exc:
                ports[letter]["error"] = str(exc) or exc.__class__.__name__
 
        self._current = {p: None for p in self._motors}
        if not self._motors:
            reasons = "; ".join(f"{k}: {v['error']}" for k, v in ports.items())
            self._close()
            raise RuntimeError(f"EV3 {host} found, but no usable motor ({reasons})")
        name = None
        try:
            name = brick.name
        except Exception:
            release_command_lock(brick)
        missing = [c for c in self.letters if not ports[c]["motor"]]
        self.status.update(ok=True, id=brick.host, name=name, error="", ports=ports,
                           motors=",".join(c for c in self.letters if ports[c]["motor"]),
                           missing=",".join(missing))
        self._read_battery()
 
    def _read_battery(self):
        try:
            self.status["battery"] = round(self._brick.battery.voltage, 2)
        except Exception:
            release_command_lock(self._brick)
 
    def _close(self):
        with self._io_lock:
            brick, self._brick = self._brick, None
            if self._motors:
                for port in list(self._motors):
                    if self._current.get(port) is not None:
                        try:
                            self._motors[port].stop(brake=self.brake)
                        except Exception:
                            pass
            self._motors.clear()
            self._current.clear()
            self.status["ok"] = False
            if brick is not None:
                host = None
                try:
                    host = brick.host
                except Exception:
                    pass
                device = getattr(getattr(brick, "_physical_ev3", None), "_device", None)
                if device is not None and hasattr(device, "close"):
                    try:
                        device.close()
                    except Exception:
                        pass
                try:
                    brick.__del__()
                except Exception:
                    pass
                hid_release(host)
 
    # ---------- identify ----------
    def beep(self):
        """right brick: 1 beep, left brick: 2 beeps"""
        if not BEEP_OK or self._brick is None:
            return
        times = 1 if self.side == "right" else 2
        for _ in range(times):
            with self._io_lock:
                if self._brick is None:
                    return
                self._brick.send_direct_cmd(
                    b"".join((opSound, TONE, LCX(60), LCX(1000), LCX(300))))
            self._quit.wait(0.55)
 
    # ---------- motor commands ----------
    def _quant(self, v):
        pct = abs(v) * 100
        if pct < self.min_speed:
            return None
        speed = min(100, int(round(pct / self.step) * self.step))
        direction = 1 if v > 0 else -1
        return (speed, -direction if self.invert else direction)
 
    def targets_for(self, v):
        """-1..1  ->  {port: (speed, direction) or None} for this brick's motors"""
        want = self._quant(v)
        return {port: want for port in self.ports}
 
    def _apply(self, targets):
        for port, motor in self._motors.items():
            want = targets.get(port)
            if want == self._current.get(port):
                continue
            if want is None:
                motor.stop(brake=self.brake)
            else:
                motor.start_move(speed=want[0], direction=want[1])
            self._current[port] = want
 
    # used by the motor test (another thread)
    def apply_raw(self, targets):
        with self._io_lock:
            if self._brick is not None:
                self._apply(targets)
 
    def position(self, port):
        with self._io_lock:
            motor = self._motors.get(port)
            return None if motor is None else motor.position
 
    def has_motor(self, port):
        return port in self._motors
 
    def set_hold(self, value):
        with self._io_lock:
            self.hold = value
 
    def run(self):
        last_batt = time.time()
        while not self._quit.is_set():
            if self._brick is None:
                try:
                    self.connect()
                    st = self.status
                    print(f"EV3 connected ({self.side}): id {st['id']} name {st['name']} "
                          f"battery {st['battery']} V  motors {st['motors']}")
                    for letter, info in st["ports"].items():
                        if not info["motor"]:
                            print(f"   {self.side} EV3 port {letter}: "
                                  f"{info['type_name']} -> {info['error']}")
                except Exception as exc:
                    self.status.update(ok=False, error=str(exc))
                    self._close()
                    self._quit.wait(3.0)
                    continue
            try:
                if self._beep_req:
                    self._beep_req = False
                    self.beep()
                with self._io_lock:
                    if not self.hold:
                        with self._cmd_lock:
                            v = self._v
                        self._apply(self.targets_for(v))
                if time.time() - last_batt > 10:
                    last_batt = time.time()
                    self._read_battery()
            except Exception as exc:
                print(f"EV3 USB error ({self.side}):", exc)
                self.status.update(ok=False, error=str(exc))
                self._close()
                self._quit.wait(1.0)
                continue
            self._quit.wait(0.05)
 
 
# ======================================================================
# THE TANK: two bricks, the drive mix and the motor test
# ======================================================================
class Tank:
    def __init__(self):
        self.invert = {"right": INVERT_RIGHT, "left": INVERT_LEFT}
        self.links = [EV3Link("right", RIGHT_BRICK_MOTORS, INVERT_RIGHT),
                      EV3Link("left", LEFT_BRICK_MOTORS, INVERT_LEFT)]
        self.test = {"running": False, "name": "", "rows": [], "done": False, "error": ""}
        self._quit = threading.Event()
 
    def link_for(self, side):
        return next(l for l in self.links if l.side == side)
 
    def start(self):
        for link in self.links:
            link.start()
 
    def shutdown(self):
        self._quit.set()
        for link in self.links:
            link.set_drive(0.0)
        for link in self.links:
            link.shutdown()
 
    # ---------- driving ----------
    def set_drive(self, left, right):
        if self.test["running"]:          # nobody drives during a motor test
            return
        self.link_for("right").set_drive(right)
        self.link_for("left").set_drive(left)
 
    def set_invert(self, left=None, right=None):
        if left is not None:
            self.invert["left"] = bool(left)
        if right is not None:
            self.invert["right"] = bool(right)
        for link in self.links:
            link.invert = self.invert[link.side]
 
    def swap_sides(self):
        if self.test["running"]:
            return False, "a motor test is running"
        self.set_drive(0.0, 0.0)
        a, b = self.links
        a.side, b.side = b.side, a.side
        for link in self.links:
            link.invert = self.invert[link.side]
        return True, "swapped"
 
    def request_beep(self, side):
        if side not in SIDES:
            return False, "unknown side"
        link = self.link_for(side)
        if not link.status["ok"]:
            return False, f"the {side} EV3 is offline"
        link.request_beep()
        return True, "beeping"
 
    def snapshot(self):
        out = {}
        for link in self.links:
            st = dict(link.status)
            st["side"] = link.side
            out[link.side] = st
        return out
 
    # ---------- motor test ----------
    def request_test(self, what):
        what = (what or "").upper()
        if what not in TEST_CHOICES:
            return False, "unknown test"
        if self.test["running"]:
            return False, "a test is already running"
        if not any(link.status["ok"] for link in self.links):
            return False, "no EV3 is connected"
        self.test.update(running=True, name=what, rows=[], done=False, error="")
        self.set_drive_zero()
        threading.Thread(target=self._test_thread, args=(what,), daemon=True).start()
        return True, "started"
 
    def set_drive_zero(self):
        for link in self.links:
            link.set_drive(0.0)
 
    def _test_thread(self, what):
        try:
            self._run_test(what)
        except Exception as exc:
            print("motor test aborted:", exc)
 
    def _plan(self, rv, lv, only=None):
        """rv / lv: speed fraction for the right / left brick (None = idle)
        -> {link: {port: (speed, direction) or None}}"""
        plan = {}
        for link in self.links:
            v = rv if link.side == "right" else lv
            targets = link.targets_for(v) if v is not None else {}
            if only is not None:
                targets = {p: w for p, w in targets.items()
                           if (link.side, PORT_LABEL[p]) in only}
            plan[link] = targets
        return plan
 
    def _test_steps(self, what):
        s = TEST_SPEED
 
        def single(side, letter):
            return (f"{SIDE_TITLE[side]} EV3, motor {letter} alone, forward",
                    self._plan(s, s, only={(side, letter)}))
 
        def brick(side):
            rv, lv = (s, None) if side == "right" else (None, s)
            return (f"{SIDE_TITLE[side]} EV3, all its motors, forward", self._plan(rv, lv))
 
        patterns = [
            ("FORWARD     (all configured motors forward)", self._plan(s, s)),
            ("REVERSE     (all configured motors reverse)", self._plan(-s, -s)),
            ("TURN LEFT   (right EV3 fwd, left EV3 rev)", self._plan(s, -s)),
            ("TURN RIGHT  (left EV3 fwd, right EV3 rev)", self._plan(-s, s)),
        ]
        if what in ("RA", "RB", "RC", "RD", "LA", "LB"):
            return [single("right" if what[0] == "R" else "left", what[1])]
        if what in ("R", "L"):
            return [brick("right" if what == "R" else "left")]
        if what == "PATTERNS":
            return patterns
        return ([single(side, c) for side in SIDES
                 for c in self.link_for(side).letters]
                + [brick("right"), brick("left")]
                + patterns)
 
    def _note(self, link, letter):
        if not link.status["ok"]:
            return "EV3 offline" + (f" ({link.status['error']})" if link.status["error"] else "")
        info = link.status["ports"].get(letter, {})
        return info.get("error") or info.get("type_name") or ""
 
    def _run_step(self, label, plan):
        active = sorted(((link, port) for link, targets in plan.items()
                         for port, want in targets.items() if want is not None),
                        key=lambda lp: (SIDES.index(lp[0].side), PORT_LABEL[lp[1]]))
        before = {}
        for link, port in active:
            if link.has_motor(port):
                try:
                    before[(link, port)] = link.position(port)
                except Exception:
                    before[(link, port)] = None
        if any(link.has_motor(port) for link, port in active):
            for link, targets in plan.items():
                link.apply_raw(targets)
            self._quit.wait(TEST_SECONDS)
            for link in self.links:
                link.apply_raw({})                     # stop everything
            self._quit.wait(0.25)                      # let the brake settle
        rows = []
        for link, port in active:
            letter = PORT_LABEL[port]
            tag = f"{SIDE_TAG[link.side]}-{letter}"
            if not link.has_motor(port):
                rows.append(dict(step=label, port=tag, detected=False, delta=None,
                                 moved=False, note=self._note(link, letter)))
                continue
            try:
                after = link.position(port)
            except Exception:
                after = None
            start = before.get((link, port))
            delta = None if start is None or after is None else after - start
            rows.append(dict(step=label, port=tag, detected=True, delta=delta,
                             moved=delta is not None and abs(delta) >= MOVED_DEG,
                             note=""))
        return rows
 
    def _run_test(self, what, echo=False):
        self.test.update(running=True, name=what, rows=[], done=False, error="")
        for link in self.links:
            link.set_hold(True)
        try:
            for link in self.links:
                link.apply_raw({})
            for label, plan in self._test_steps(what):
                if self._quit.is_set():
                    break
                rows = self._run_step(label, plan)
                self.test["rows"].extend(rows)
                if echo:
                    for row in rows:
                        print("   " + format_row(row))
        except Exception as exc:
            self.test["error"] = str(exc)
            raise
        finally:
            for link in self.links:
                try:
                    link.apply_raw({})
                except Exception:
                    pass
                link.set_drive(0.0)
                link.set_hold(False)
            self.test.update(running=False, done=True)
 
 
def format_row(row):
    if not row["detected"]:
        result = "NOT DETECTED" + (f" - {row['note']}" if row["note"] else "")
    elif row["moved"]:
        result = f"moved {row['delta']:+d} deg"
    else:
        result = "NO MOVEMENT" + ("" if row["delta"] is None else f" ({row['delta']} deg)")
    return f"{row['step']:<46} {row['port']}: {result}"
 
 
# ======================================================================
# COMMAND LINE: --list / --identify / --check [--spin]
# ======================================================================
def run_list():
    entries = hid.enumerate(VID, PID)
    if not entries:
        raise SystemExit("No EV3 found on USB. Cable in the EV3's PC port? EV3 on? "
                         "udev rule installed? (see top of this file)")
    print(f"{len(entries)} EV3 found on USB:")
    for entry in sorted(entries, key=entry_id):
        print(f"   id {entry_id(entry)}   (serial '{entry.get('serial_number') or ''}', "
              f"path {_path_str(entry['path'])})")
    right, left = pick_hosts(RIGHT_EV3_HOST, LEFT_EV3_HOST)
    print(f"\nRIGHT brick = {right}\nLEFT  brick = {left}")
    if not (RIGHT_EV3_HOST and LEFT_EV3_HOST):
        print("(automatic assignment: the id that sorts first is RIGHT. Fix it by setting "
              "RIGHT_EV3_HOST / LEFT_EV3_HOST at the top of the file.)")
    if any(not _mac(e) for e in entries):
        print("\nWARNING: an EV3 serial number could not be read, so its USB path is used as "
              "its id. Install the udev rule (see top of this file) and replug the EV3s.")
 
 
def connect_all(tank):
    """connect the bricks one after the other (no threads), print what happened"""
    for link in tank.links:
        try:
            link.connect()
        except Exception as exc:
            link.status.update(ok=False, error=str(exc))
 
 
def run_identify():
    if not BEEP_OK:
        raise SystemExit("This ev3_dc version has no sound constants; use --list and the dashboard.")
    tank = Tank()
    try:
        connect_all(tank)
        for side in SIDES:
            link = tank.link_for(side)
            if not link.status["ok"]:
                print(f"{SIDE_TITLE[side]} EV3: not connected ({link.status['error']})")
                continue
            print(f"{SIDE_TITLE[side]} EV3 ({link.status['id']}) should beep "
                  f"{'ONCE' if side == 'right' else 'TWICE'} now ...")
            link.beep()
            time.sleep(0.8)
        print("\nIf the beeps came from the wrong bricks, press 'Swap right/left EV3' on the "
              "dashboard, or swap the two ids in RIGHT_EV3_HOST / LEFT_EV3_HOST.")
    finally:
        for link in tank.links:
            link._close()
 
 
def run_check(spin=False):
    entries = hid.enumerate(VID, PID)
    if not entries:
        raise SystemExit("FAIL no EV3 on USB HID. Cable in the PC port? EV3 on? "
                         "udev rule installed? (see top of this file)")
    print(f"OK   {len(entries)} EV3 visible:", sorted(entry_id(e) for e in entries))
    if len(entries) < 2:
        print("WARNING: only one EV3 found. The tank needs two (right + left).")
 
    tank = Tank()
    connect_all(tank)
    problems = []
    for side in SIDES:
        link = tank.link_for(side)
        st = link.status
        print(f"\n{SIDE_TITLE[side].upper()} EV3")
        if not st["ok"]:
            print(f"   NOT CONNECTED: {st['error']}")
            problems.append(f"{side} EV3 not connected")
            continue
        print(f"   id {st['id']}   name '{st['name']}'   battery {st['battery']} V")
        for letter in link.letters:
            info = st["ports"][letter]
            verdict = "usable" if info["motor"] else "NOT USABLE: " + info["error"]
            print(f"   port {letter}: {info['type_name']:<26} {verdict}")
            if not info["motor"]:
                problems.append(f"{SIDE_TAG[side]}-{letter} not usable")
    if problems:
        print("\nWARNING: " + "; ".join(problems) + ". Re-seat those cables until they click and "
              "check the Port View on that EV3's screen.")
 
    failures = []
    try:
        if spin:
            if not any(link.status["ok"] for link in tank.links):
                raise SystemExit("FAIL nothing connected, cannot run the motor test")
            print("\nMOTOR TEST in 3 s - tracks off the ground! (Ctrl+C to abort)")
            time.sleep(3)
            tank._run_test("ALL", echo=True)
            for row in tank.test["rows"]:
                if " alone" in row["step"] and not row["moved"]:
                    failures.append(row["port"])
            print()
            if failures:
                print("RESULT: PROBLEM with motor(s): " + ", ".join(sorted(set(failures))))
            else:
                print("RESULT: all motors detected and moving. Watch the tracks: if a side ran "
                      "the wrong way in FORWARD, flip INVERT_LEFT / INVERT_RIGHT.")
        else:
            print("\n(no movement done - add --spin to run the motor test)")
    finally:
        for link in tank.links:
            link._close()
    print("Done")
    if failures or problems:
        sys.exit(1)
 
 
# ======================================================================
# SERVO
# ======================================================================
def init_servo():
    try:
        from gpiozero import AngularServo
        try:
            from gpiozero.pins.pigpio import PiGPIOFactory
            factory = PiGPIOFactory()
        except Exception:
            factory = None
            print("pigpio not running, using default pin factory (servo may jitter)")
        servo = AngularServo(SERVO_PIN, min_angle=0, max_angle=180, pin_factory=factory)
        servo.angle = SERVO_START
        return servo
    except Exception as exc:
        print("Servo unavailable:", exc)
        return None
 
 
# ======================================================================
# CAMERA (auto-detect + MJPEG)
# ======================================================================
cam = {"ok": False, "fps": 0.0, "index": None, "live_ts": 0.0}
frame_jpg = None
 
 
def open_camera():
    indexes = [CAMERA_INDEX] if CAMERA_INDEX is not None else range(6)
    for idx in indexes:
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            ok, _ = cap.read()
            if ok:
                cam["index"] = idx
                return cap
        cap.release()
    return None
 
 
def camera_thread():
    global frame_jpg
    cap, n, t0, last_try = None, 0, time.time(), 0.0
    while True:
        if cap is None and time.time() - last_try > 3.0:
            last_try = time.time()
            cap = open_camera()
            if cap is not None:
                print("Camera opened on /dev/video%d" % cam["index"])
        ok, frame = (cap.read() if cap is not None else (False, None))
        if cap is not None and not ok:
            cap.release()
            cap = None
        if ok:
            cam["live_ts"] = time.time()
            n += 1
        else:
            frame = np.zeros((480, 640, 3), np.uint8)
            cv2.putText(frame, "NO CAMERA FEED", (150, 240),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            time.sleep(0.5)
        cv2.putText(frame, time.strftime("%H:%M:%S"), (8, 470),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        good, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if good:
            frame_jpg = buf.tobytes()
        cam["ok"] = time.time() - cam["live_ts"] < 2.0
        if time.time() - t0 >= 2:
            cam["fps"] = round(n / (time.time() - t0), 1)
            n, t0 = 0, time.time()
        time.sleep(0.03)
 
 
def mjpeg():
    while True:
        if frame_jpg:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame_jpg + b"\r\n"
        time.sleep(0.06)
 
 
# ======================================================================
# WIFI HOTSPOT (NetworkManager) + CAPTIVE PORTAL
# ======================================================================
DNS_CONF = "/etc/NetworkManager/dnsmasq-shared.d/shellturtank.conf"


def _run(*cmd):
    """-> (ok, error text); never raises"""
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=45)
        return p.returncode == 0, (p.stderr or p.stdout).strip()
    except Exception as exc:
        return False, str(exc)


def _setup_captive_dns():
    """make every web address on the hotspot point to the Pi"""
    try:
        if CAPTIVE_PORTAL:
            os.makedirs(os.path.dirname(DNS_CONF), exist_ok=True)
            with open(DNS_CONF, "w") as f:
                f.write(f"address=/#/{HOTSPOT_IP}\n")
        elif os.path.exists(DNS_CONF):
            os.remove(DNS_CONF)
    except OSError as exc:
        print("Auto-popup not set up (run with sudo):", exc)


def start_hotspot():
    """create and switch on the visible WiFi network; True if it is up"""
    if len(WIFI_PASSWORD) < 8:
        print("WiFi NOT started: WIFI_PASSWORD needs at least 8 characters")
        return False

    _run("rfkill", "unblock", "wifi")
    _run("iw", "reg", "set", WIFI_COUNTRY)
    ok, err = _run("nmcli", "radio", "wifi", "on")
    if not ok:
        print("WiFi NOT started, NetworkManager (nmcli) is not usable:", err)
        return False

    _setup_captive_dns()               # must exist before the hotspot comes up

    # rebuild the profile each time so edits to the settings above take effect
    _run("nmcli", "connection", "delete", WIFI_SSID)
    ok, err = _run(
        "nmcli", "connection", "add", "type", "wifi",
        "ifname", WIFI_IFACE, "con-name", WIFI_SSID, "ssid", WIFI_SSID,
        "connection.autoconnect", "no",
        "802-11-wireless.mode", "ap",
        "802-11-wireless.band", "bg",
        "802-11-wireless.channel", str(WIFI_CHANNEL),
        "802-11-wireless.hidden", "no",              # visible in the WiFi list
        "802-11-wireless-security.key-mgmt", "wpa-psk",
        "802-11-wireless-security.proto", "rsn",
        "802-11-wireless-security.pairwise", "ccmp",
        "802-11-wireless-security.group", "ccmp",
        "802-11-wireless-security.pmf", "disable",
        "802-11-wireless-security.psk", WIFI_PASSWORD,
        "ipv4.method", "shared",
        "ipv4.addresses", f"{HOTSPOT_IP}/24",
        "ipv6.method", "disabled",
    )
    if not ok:
        print("WiFi NOT started, could not create the network:", err)
        return False

    for attempt in range(5):           # wlan0 can be slow right after boot
        ok, err = _run("nmcli", "connection", "up", WIFI_SSID)
        if ok:
            print(f"WiFi is ON:  name '{WIFI_SSID}'   password '{WIFI_PASSWORD}'")
            return True
        time.sleep(3)
    print("WiFi NOT started:", err)
    return False


def stop_hotspot():
    ok, err = _run("nmcli", "connection", "down", WIFI_SSID)
    print("WiFi hotspot is OFF" if ok else f"Could not turn the hotspot off: {err}")


# ======================================================================
# SEA TURTLE EGG DETECTOR (MLX90614 + MH-Z19C)
# ======================================================================
class EggDetector:
    def __init__(self):
        self.lock = threading.Lock()
        self.started = time.monotonic()
        self.temps, self.co2s = [], []        # (time, value)
        self.baseline = None                  # {"temp":..,"co2":..}
        self.collect = None                   # while a baseline is being taken
        self.co2_since = None
        self.stopped_since = time.monotonic()
        self.silenced = False
        self.errors = {"temp": "", "co2": ""}
        self.status = "WARMING UP"
        self.message = ""
        self._bus = self._serial = None

    # ---------- sensor reading ----------
    def read_temp(self):
        """sand surface temperature in C from the MLX90614"""
        if SMBus is None:
            raise RuntimeError("pip install smbus2")
        if self._bus is None:
            self._bus = SMBus(MLX_BUS)
        raw = self._bus.read_word_data(MLX_ADDR, 0x07)
        if raw & 0x8000:
            raise RuntimeError("MLX90614 reported an error")
        return raw * 0.02 - 273.15

    def _co2_port(self):
        if serial is None:
            raise RuntimeError("pip install pyserial")
        if self._serial is None:
            port = serial.Serial(CO2_PORT, 9600, timeout=1)
            # switch OFF auto calibration, it would slowly shift the readings
            port.write(bytes([0xFF, 0x01, 0x79, 0x00, 0, 0, 0, 0, 0x86]))
            port.flush()
            time.sleep(0.2)
            self._serial = port
        return self._serial

    def read_co2(self):
        """CO2 in ppm from the MH-Z19C"""
        port = self._co2_port()
        port.reset_input_buffer()
        port.write(bytes([0xFF, 0x01, 0x86, 0, 0, 0, 0, 0, 0x79]))
        r = port.read(9)
        if len(r) != 9 or r[0] != 0xFF or r[1] != 0x86:
            raise RuntimeError("no reply from MH-Z19C (check TX/RX and 5V)")
        if (0xFF - (sum(r[1:8]) & 0xFF) + 1) & 0xFF != r[8]:
            raise RuntimeError("MH-Z19C checksum error")
        return r[2] * 256 + r[3]

    # ---------- commands from the dashboard ----------
    def set_baseline(self):
        with self.lock:
            now = time.monotonic()
            if now - self.started < WARMUP_S:
                return False, "sensors are still warming up"
            if self.value(self.temps) is None or self.value(self.co2s) is None:
                return False, "both sensors must be reading first"
            self.baseline = None
            self.collect = {"start": now, "temp": [], "co2": []}
            self.message = ""
        return True, "started"

    # ---------- decision ----------
    @staticmethod
    def value(samples):
        """median of the last 5 s; None if the sensor stopped answering"""
        now = time.monotonic()
        recent = [v for t, v in samples if now - t <= 5]
        return statistics.median(recent) if recent else None

    def update(self, temp, co2, moving):
        """add one reading and decide (temp / co2 are None when a read failed)"""
        now = time.monotonic()
        with self.lock:
            for store, v in ((self.temps, temp), (self.co2s, co2)):
                if v is not None:
                    store.append((now, v))
                del store[:-20]
            t, c = self.value(self.temps), self.value(self.co2s)
            if moving:
                self.stopped_since = now
                self.co2_since = None
                if self.collect:
                    self.collect = None
                    self.message = "Baseline cancelled: the tank moved."

            if t is None or c is None:
                self.status, self.co2_since = "SENSOR ERROR", None
            elif now - self.started < WARMUP_S:
                self.status = "WARMING UP"
            elif self.collect:
                self.status = "TAKING BASELINE"
                if temp is not None:
                    self.collect["temp"].append(temp)
                if co2 is not None:
                    self.collect["co2"].append(co2)
                if now - self.collect["start"] >= BASELINE_S:
                    self.baseline = {k: round(statistics.median(self.collect[k]), 2)
                                     for k in ("temp", "co2")}
                    self.collect = None
                    self.stopped_since, self.co2_since = now, None
            elif self.baseline is None:
                self.status = "SET BASELINE"
            elif moving:
                self.status = "MOVING"
            else:
                warm = t - self.baseline["temp"] >= TEMP_DELTA_C
                if c - self.baseline["co2"] >= CO2_DELTA_PPM:
                    if self.co2_since is None:
                        self.co2_since = now
                else:
                    self.co2_since = None
                gas = self.co2_since is not None and now - self.co2_since >= CO2_HOLD_S
                if warm and gas:
                    self.status = "EGG LIKELY"
                elif now - self.stopped_since < CO2_HOLD_S or (self.co2_since and not gas):
                    self.status = "CHECKING"
                elif warm or gas:
                    self.status = "POSSIBLE"
                else:
                    self.status = "NO EGG"
            if self.status != "EGG LIKELY":
                self.silenced = False

    def alarm(self):
        return self.status == "EGG LIKELY" and not self.silenced

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            t, c = self.value(self.temps), self.value(self.co2s)
            b = self.baseline
            left = 0
            if self.collect:
                left = BASELINE_S - (now - self.collect["start"])
            elif now - self.started < WARMUP_S:
                left = WARMUP_S - (now - self.started)
            return dict(
                status=self.status, alarm=self.alarm(), message=self.message,
                left=max(0, round(left)),
                temp=None if t is None else round(t, 2),
                co2=None if c is None else round(c),
                base=b,
                dtemp=None if b is None or t is None else round(t - b["temp"], 2),
                dco2=None if b is None or c is None else round(c - b["co2"]),
                held=0 if self.co2_since is None else round(now - self.co2_since),
                errors=dict(self.errors))


egg = EggDetector()


def egg_thread():
    buzzer = None
    if BUZZER_PIN is not None:
        try:
            from gpiozero import Buzzer
            buzzer = Buzzer(BUZZER_PIN)
        except Exception as exc:
            print("Buzzer unavailable:", exc)
    beep_on = False
    while True:
        values = {}
        for name, read in (("temp", egg.read_temp), ("co2", egg.read_co2)):
            try:
                values[name] = read()
                egg.errors[name] = ""
            except Exception as exc:
                values[name] = None
                if str(exc) != egg.errors[name]:
                    print(f"{name} sensor:", exc)
                egg.errors[name] = str(exc)
        moving = bool(state["l"] or state["r"]) or bool(tank and tank.test["running"])
        egg.update(values["temp"], values["co2"], moving)
        beep_on = egg.alarm() and not beep_on        # on / off each cycle
        if buzzer is not None:
            buzzer.on() if beep_on else buzzer.off()
        time.sleep(1.0)


# ======================================================================
# WEB DASHBOARD
# ======================================================================
DASHBOARD = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Tank Control</title>
<style>
  :root { --bg:#0f1318; --panel:#171d25; --line:#26303c; --text:#e6edf5; --muted:#8c9aab;
          --accent:#3ea6ff; --good:#3ecf8e; --bad:#ff5d5d; --warn:#ffb020; }
  * { box-sizing:border-box; -webkit-tap-highlight-color:transparent; }
  html,body { margin:0; background:var(--bg); color:var(--text);
              font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif; }
  header { display:flex; flex-wrap:wrap; gap:8px; align-items:center; padding:12px 16px;
           border-bottom:1px solid var(--line); }
  h1 { font-size:17px; margin:0 12px 0 0; letter-spacing:.3px; }
  .pill { padding:4px 10px; border-radius:999px; background:var(--panel);
          border:1px solid var(--line); color:var(--muted); font-size:13px; }
  .pill b { color:var(--text); font-weight:600; }
  .pill.ok { border-color:var(--good); } .pill.ok::before { content:"\25CF  "; color:var(--good); }
  .pill.bad { border-color:var(--bad); } .pill.bad::before { content:"\25CF  "; color:var(--bad); }
  main { display:grid; grid-template-columns:minmax(0,1.5fr) minmax(280px,1fr); gap:16px;
         padding:16px; max-width:1200px; margin:0 auto; }
  @media (max-width:820px) { main { grid-template-columns:1fr; } }
  .card { background:var(--panel); border:1px solid var(--line); border-radius:14px; padding:14px; }
  .card.wide { grid-column:1 / -1; }
  .card h2 { margin:0 0 10px; font-size:13px; font-weight:600; color:var(--muted);
             text-transform:uppercase; letter-spacing:.8px; }
  #cam { width:100%; display:block; border-radius:10px; background:#000; aspect-ratio:4/3;
         object-fit:contain; }
  .dpad { display:grid; grid-template-columns:repeat(3,1fr); grid-template-rows:repeat(3,1fr);
          gap:10px; width:min(100%,320px); aspect-ratio:1; margin:6px auto 14px; }
  .btn { border:1px solid var(--line); background:#1f2833; color:var(--text); border-radius:16px;
         font-size:34px; cursor:pointer; touch-action:none; user-select:none;
         -webkit-user-select:none; display:flex; align-items:center; justify-content:center; }
  .btn:hover { border-color:var(--accent); }
  .btn.on { background:var(--accent); color:#04121f; border-color:var(--accent); }
  .btn.stop { background:#3a1d22; border-color:var(--bad); color:var(--bad); font-size:26px; }
  .up { grid-area:1/2; } .left { grid-area:2/1; } .stop { grid-area:2/2; }
  .right { grid-area:2/3; } .down { grid-area:3/2; }
  body.testing .dpad { opacity:.35; pointer-events:none; }
  .row { display:flex; align-items:center; gap:10px; margin:10px 0; }
  .row label { width:74px; color:var(--muted); font-size:13px; }
  .row .val { width:46px; text-align:right; font-variant-numeric:tabular-nums; }
  input[type=range] { flex:1; accent-color:var(--accent); height:28px; }
  .small { border:1px solid var(--line); background:#1f2833; color:var(--text);
           border-radius:10px; padding:7px 12px; font-size:14px; cursor:pointer; }
  .small:hover { border-color:var(--accent); }
  .small:disabled { opacity:.4; cursor:not-allowed; }
  .hint { color:var(--muted); font-size:12px; margin-top:10px; }
  .err { color:var(--warn); font-size:12px; margin-top:6px; min-height:16px; }
  .bricks { display:grid; grid-template-columns:1fr 1fr; gap:12px; }
  @media (max-width:700px) { .bricks { grid-template-columns:1fr; } }
  .brick { border:1px solid var(--line); border-radius:12px; padding:12px; background:#1b232d; }
  .brick h3 { margin:0 0 4px; font-size:14px; letter-spacing:.5px; }
  .meta { font-size:12px; margin-bottom:8px; word-break:break-word; }
  .meta.good { color:var(--good); } .meta.bad { color:var(--bad); }
  .chips { display:flex; flex-wrap:wrap; gap:8px; margin-bottom:8px; }
  .chip { flex:1 1 120px; border:1px solid var(--line); border-radius:10px; padding:6px 9px;
          background:#161d26; }
  .chip.ok { border-color:var(--good); } .chip.bad { border-color:var(--bad); }
  .chip b { font-size:17px; margin-right:6px; }
  .chip small { display:block; color:var(--muted); font-size:12px; word-break:break-word; }
  .btns { display:flex; flex-wrap:wrap; gap:8px; margin:8px 0; }
  .sep { color:var(--muted); font-size:12px; margin:12px 0 2px; }
  table { width:100%; border-collapse:collapse; margin-top:10px; font-size:13px; }
  th, td { text-align:left; padding:5px 8px; border-bottom:1px solid var(--line); }
  td.good { color:var(--good); } td.bad { color:var(--bad); }
  #eggStatus { font-size:30px; font-weight:700; padding:14px; border-radius:12px; text-align:center;
               border:2px solid var(--line); }
  #eggStatus.egg { background:var(--bad); border-color:var(--bad); color:#1a0505; }
  #eggStatus.maybe { border-color:var(--warn); color:var(--warn); }
  #eggStatus.none { border-color:var(--good); color:var(--good); }
  .check { display:inline-flex; gap:6px; align-items:center; margin-right:16px; color:var(--muted);
           font-size:13px; }
</style>
</head>
<body>
<header>
  <h1>TANK CONTROL</h1>
  <span class="pill" id="pLink">Pi link</span>
  <span class="pill" id="pEvR">EV3 right</span>
  <span class="pill" id="pEvL">EV3 left</span>
  <span class="pill" id="pCam">Camera</span>
  <span class="pill" id="pServo">Servo</span>
  <span class="pill">L <b id="vL">0</b> &nbsp; R <b id="vR">0</b></span>
</header>
<main>
  <section class="card wide">
    <h2>Turtle egg detector</h2>
    <div id="eggStatus">Waiting for sensors</div>
    <table>
      <thead><tr><th>Sensor</th><th>Now</th><th>Baseline</th><th>Rise</th><th>Needed</th></tr></thead>
      <tbody>
        <tr><td>Sand temperature</td><td id="tNow">-</td><td id="tBase">-</td><td id="tRise">-</td><td>+0.6 &deg;C</td></tr>
        <tr><td>CO2</td><td id="cNow">-</td><td id="cBase">-</td><td id="cRise">-</td><td>+40 ppm for 20 s</td></tr>
      </tbody>
    </table>
    <div class="btns">
      <button class="small" id="eggBase">Set baseline (on normal sand)</button>
      <button class="small" id="eggSound">Enable alert sound</button>
      <button class="small" id="eggQuiet">Silence alarm</button>
    </div>
    <div class="err" id="eggErr"></div>
  </section>
  <section class="card">
    <h2>Live camera</h2>
    <img id="cam" alt="camera feed">
  </section>
  <section class="card">
    <h2>Drive</h2>
    <div class="dpad">
      <div class="btn up"    data-k="up">&#9650;</div>
      <div class="btn left"  data-k="left">&#9664;</div>
      <div class="btn stop"  id="bStop">&#9632;</div>
      <div class="btn right" data-k="right">&#9654;</div>
      <div class="btn down"  data-k="down">&#9660;</div>
    </div>
    <div class="row"><label>Speed</label>
      <input type="range" id="speed" min="10" max="100" value="60">
      <span class="val" id="speedV">60%</span></div>
    <h2 style="margin-top:18px">Servo</h2>
    <div class="row"><label>Angle</label>
      <input type="range" id="servo" min="0" max="180" value="90">
      <span class="val" id="servoV">90&deg;</span></div>
    <div class="row">
      <button class="small" id="sMinus">&minus; 15</button>
      <button class="small" id="sCenter">Center</button>
      <button class="small" id="sPlus">+ 15</button>
    </div>
    <div class="err" id="err"></div>
    <div class="hint">Hold a button or use arrow keys / WASD. Space = stop. Q / E = servo.
      Forward: all configured motors forward. Reverse: all reverse. Left: right EV3 forward, left EV3
      reverse. Right: left EV3 forward, right EV3 reverse. Tracks stop when you release or lose WiFi.</div>
  </section>
  <section class="card wide">
    <h2>EV3 bricks and motor check</h2>
    <div class="bricks">
      <div class="brick">
        <h3>RIGHT EV3 (motors A, B, C, D)</h3>
        <div class="meta" id="meta-right"></div>
        <div class="chips" id="chips-right"></div>
        <div class="btns">
          <button class="small" data-beep="right">Beep (1x)</button>
          <button class="small" data-test="RA">Test A</button>
          <button class="small" data-test="RB">Test B</button>
          <button class="small" data-test="RC">Test C</button>
          <button class="small" data-test="RD">Test D</button>
          <button class="small" data-test="R">Test A+B+C+D</button>
        </div>
      </div>
      <div class="brick">
        <h3>LEFT EV3 (motors A, B)</h3>
        <div class="meta" id="meta-left"></div>
        <div class="chips" id="chips-left"></div>
        <div class="btns">
          <button class="small" data-beep="left">Beep (2x)</button>
          <button class="small" data-test="LA">Test A</button>
          <button class="small" data-test="LB">Test B</button>
          <button class="small" data-test="L">Test A+B</button>
        </div>
      </div>
    </div>
    <div class="sep">Test the arrows (all configured motors together)</div>
    <div class="btns">
      <button class="small" data-test="PATTERNS">Forward / Reverse / Left / Right</button>
      <button class="small" data-test="ALL">Full test (everything)</button>
    </div>
    <div class="sep">Wrong brick on the wrong side, or a side runs backwards?</div>
    <div class="btns"><button class="small" id="swap">Swap right/left EV3</button></div>
    <label class="check"><input type="checkbox" id="invR"> invert right side</label>
    <label class="check"><input type="checkbox" id="invL"> invert left side</label>
    <div class="hint" id="testState">Lift the tank so the tracks spin freely before testing.
      A motor passes if it turns more than 30&deg;. Test names: R-A = right EV3 motor A, L-B = left EV3 motor B.</div>
    <table id="testTable" style="display:none">
      <thead><tr><th>Step</th><th>Motor</th><th>Result</th></tr></thead>
      <tbody id="testRows"></tbody>
    </table>
  </section>
</main>
<script>
const $ = id => document.getElementById(id);
const SIDES = ['right', 'left'];
const keys = new Set();
let speed = 0.6, sentActive = false, testing = false;
 
function compute() {
  const y = (keys.has('up') ? 1 : 0) - (keys.has('down') ? 1 : 0);
  const x = (keys.has('right') ? 1 : 0) - (keys.has('left') ? 1 : 0);
  let l = y + x, r = y - x;        // x>0 (turn right): left EV3 forward, right EV3 reverse
  const m = Math.max(1, Math.abs(l), Math.abs(r));
  return [l / m * speed, r / m * speed];
}
 
function post(url, body) {
  return fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' },
                      body: JSON.stringify(body || {}), keepalive: true });
}
 
function sendDrive(l, r) {
  post('/api/drive', { l: l, r: r }).then(() => { $('err').textContent = ''; })
    .catch(() => { $('err').textContent = 'Cannot reach the Pi - are you on the same WiFi network?'; });
}
 
function refreshButtons() {
  document.querySelectorAll('.btn[data-k]').forEach(b =>
    b.classList.toggle('on', keys.has(b.dataset.k)));
}
 
setInterval(() => {                               // drive heartbeat, 10 Hz
  if (testing) return;
  const [l, r] = compute();
  if (keys.size) { sendDrive(l, r); sentActive = true; }
  else if (sentActive) { sendDrive(0, 0); sentActive = false; }
}, 100);
 
function stopAll() { keys.clear(); refreshButtons(); sendDrive(0, 0); sentActive = false; }
 
document.querySelectorAll('.btn[data-k]').forEach(b => {
  const k = b.dataset.k;
  b.addEventListener('pointerdown', e => { e.preventDefault(); b.setPointerCapture(e.pointerId);
                                           keys.add(k); refreshButtons(); });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(ev =>
    b.addEventListener(ev, () => { keys.delete(k); refreshButtons(); }));
  b.addEventListener('contextmenu', e => e.preventDefault());
});
$('bStop').addEventListener('pointerdown', e => { e.preventDefault(); stopAll(); });
window.addEventListener('blur', stopAll);
document.addEventListener('visibilitychange', () => { if (document.hidden) stopAll(); });
 
const KEYMAP = { ArrowUp:'up', w:'up', W:'up', ArrowDown:'down', s:'down', S:'down',
                 ArrowLeft:'left', a:'left', A:'left', ArrowRight:'right', d:'right', D:'right' };
window.addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT' && e.target.type !== 'range') return;
  if (KEYMAP[e.key]) { e.preventDefault(); keys.add(KEYMAP[e.key]); refreshButtons(); }
  else if (e.key === ' ') { e.preventDefault(); stopAll(); }
  else if (e.key === 'q' || e.key === 'Q') setServo(+$('servo').value - 15);
  else if (e.key === 'e' || e.key === 'E') setServo(+$('servo').value + 15);
});
window.addEventListener('keyup', e => {
  if (KEYMAP[e.key]) { keys.delete(KEYMAP[e.key]); refreshButtons(); }
});
 
$('speed').addEventListener('input', e => {
  speed = e.target.value / 100; $('speedV').textContent = e.target.value + '%';
});
 
let servoTimer = null;
function setServo(a) {
  a = Math.max(0, Math.min(180, Math.round(a)));
  $('servo').value = a; $('servoV').innerHTML = a + '&deg;';
  clearTimeout(servoTimer);
  servoTimer = setTimeout(() => post('/api/servo', { angle: a }).catch(() => {}), 40);
}
$('servo').addEventListener('input', e => setServo(+e.target.value));
$('sMinus').onclick = () => setServo(+$('servo').value - 15);
$('sPlus').onclick = () => setServo(+$('servo').value + 15);
$('sCenter').onclick = () => setServo(90);
 
// ---------- bricks and motor check ----------
function report(j) { $('err').textContent = j.ok ? '' : (j.error || 'refused'); }
 
document.querySelectorAll('[data-test]').forEach(b => b.addEventListener('click', () => {
  if (!confirm('The motors will run for about a second per step.\n' +
               'Is the tank lifted or in a clear area?')) return;
  stopAll();
  post('/api/test', { what: b.dataset.test }).then(r => r.json()).then(j => {
    report(j); poll();
  }).catch(() => { $('err').textContent = 'Cannot reach the Pi.'; });
}));
document.querySelectorAll('[data-beep]').forEach(b => b.addEventListener('click', () =>
  post('/api/beep', { side: b.dataset.beep }).then(r => r.json()).then(report)));
$('swap').addEventListener('click', () => {
  if (!confirm('Swap which EV3 drives the right and which the left side?')) return;
  stopAll();
  post('/api/swap').then(r => r.json()).then(j => { report(j); poll(); });
});
['invL', 'invR'].forEach(id => $(id).addEventListener('change', () =>
  post('/api/invert', { left: $('invL').checked, right: $('invR').checked })));
 
function el(tag, cls, text) {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (text !== undefined) n.textContent = text;
  return n;
}
 
function renderBricks(ev3) {
  SIDES.forEach(side => {
    const st = (ev3 || {})[side] || {};
    const meta = $('meta-' + side);
    meta.className = 'meta ' + (st.ok ? 'good' : 'bad');
    meta.textContent = st.ok
      ? (st.name || 'EV3') + ' · id ' + (st.id || '?') + (st.battery != null ? ' · ' + st.battery + ' V' : '')
      : 'OFFLINE - ' + (st.error || 'not connected');
    const box = $('chips-' + side); box.textContent = '';
    Object.keys(st.ports || {}).sort().forEach(letter => {
      const p = st.ports[letter];
      const chip = el('div', 'chip ' + (p.motor ? 'ok' : 'bad'));
      chip.appendChild(el('b', '', letter));
      chip.appendChild(document.createTextNode(p.motor ? 'motor OK' : 'NOT USABLE'));
      chip.appendChild(el('small', '', p.type_name + (p.motor || !p.error ? '' : ' - ' + p.error)));
      box.appendChild(chip);
    });
  });
}
 
function renderTest(t) {
  testing = !!t.running;
  document.body.classList.toggle('testing', testing);
  document.querySelectorAll('[data-test],#swap').forEach(b => { b.disabled = testing; });
  const rows = t.rows || [];
  $('testTable').style.display = rows.length ? '' : 'none';
  const body = $('testRows'); body.textContent = '';
  let bad = 0;
  rows.forEach(r => {
    const tr = el('tr');
    let res, cls;
    if (!r.detected) { res = 'NOT DETECTED' + (r.note ? ' - ' + r.note : ''); cls = 'bad'; }
    else if (r.moved) { res = 'moved ' + (r.delta > 0 ? '+' : '') + r.delta + '°'; cls = 'good'; }
    else { res = 'NO MOVEMENT' + (r.delta === null ? '' : ' (' + r.delta + '°)'); cls = 'bad'; }
    if (cls === 'bad') bad++;
    tr.appendChild(el('td', '', r.step));
    tr.appendChild(el('td', '', r.port));
    tr.appendChild(el('td', cls, res));
    body.appendChild(tr);
  });
  const st = $('testState');
  if (t.running) st.textContent = 'Test running: ' + t.name + ' ... keep clear of the tracks.';
  else if (t.error) st.textContent = 'Test aborted: ' + t.error;
  else if (t.done) st.textContent = bad ? 'Test finished: ' + bad + ' problem(s) found (see red rows).'
                                         : 'Test finished: everything moved.';
}
 
let audio = null;
$('eggSound').onclick = () => {
  audio = audio || new (window.AudioContext || window.webkitAudioContext)();
  audio.resume(); tone(); $('eggSound').textContent = 'Alert sound is on';
};
function tone() {
  if (!audio) return;
  [0, 0.25].forEach(at => {
    const o = audio.createOscillator(), g = audio.createGain();
    o.type = 'square'; o.frequency.value = 1100; g.gain.value = 0.25;
    o.connect(g); g.connect(audio.destination);
    o.start(audio.currentTime + at); o.stop(audio.currentTime + at + 0.18);
  });
}
let alarming = false;
setInterval(() => {
  if (!alarming) return;
  tone(); if (navigator.vibrate) navigator.vibrate(300);
}, 900);
$('eggBase').onclick = () => post('/api/egg/baseline').then(r => r.json())
  .then(j => { if (!j.ok) alert(j.error); });
$('eggQuiet').onclick = () => post('/api/egg/silence');

function renderEgg(g) {
  const box = $('eggStatus');
  box.textContent = g.status + (g.left ? ' (' + g.left + ' s)' : '');
  box.className = g.status === 'EGG LIKELY' ? 'egg'
    : g.status === 'POSSIBLE' ? 'maybe' : g.status === 'NO EGG' ? 'none' : '';
  const show = (v, unit) => v === null || v === undefined ? '-' : v + unit;
  const b = g.base || {};
  $('tNow').textContent = show(g.temp, ' °C'); $('tBase').textContent = show(b.temp, ' °C');
  $('tRise').textContent = show(g.dtemp, ' °C');
  $('cNow').textContent = show(g.co2, ' ppm'); $('cBase').textContent = show(b.co2, ' ppm');
  $('cRise').textContent = show(g.dco2, ' ppm') + (g.held ? ' (' + g.held + ' s)' : '');
  $('eggErr').textContent = [g.message, g.errors.temp, g.errors.co2].filter(Boolean).join(' | ');
  alarming = g.alarm;
}

function pill(id, ok, text) {
  const n = $(id); n.className = 'pill ' + (ok ? 'ok' : 'bad'); n.innerHTML = text;
}
let firstStatus = true;
function poll() {
  fetch('/api/status', { cache: 'no-store' }).then(r => r.json()).then(s => {
    pill('pLink', true, 'Pi link <b>online</b>');
    SIDES.forEach(side => {
      const st = s.ev3[side] || {};
      pill(side === 'right' ? 'pEvR' : 'pEvL', st.ok,
           'EV3 ' + side + (st.ok ? ' <b>' + (st.battery != null ? st.battery + ' V' : 'ok') + '</b>'
                                    + (st.missing ? ' (no motor ' + st.missing + ')' : '')
                                  : ' <b>offline</b>'));
    });
    pill('pCam', s.cam_ok, s.cam_ok ? 'Camera <b>' + s.cam_fps + ' fps</b>' : 'Camera <b>no feed</b>');
    pill('pServo', s.servo_ok, s.servo_ok ? 'Servo <b>' + s.servo + '&deg;</b>' : 'Servo <b>unavailable</b>');
    $('vL').textContent = s.l.toFixed(2); $('vR').textContent = s.r.toFixed(2);
    renderBricks(s.ev3);
    renderTest(s.test);
    renderEgg(s.egg);
    if (firstStatus) {
      if (s.servo_ok) { $('servo').value = s.servo; $('servoV').innerHTML = s.servo + '&deg;'; }
      $('invL').checked = s.invert.left; $('invR').checked = s.invert.right;
    }
    firstStatus = false;
  }).catch(() => {
    pill('pLink', false, 'Pi link <b>lost</b>');
  });
}
setInterval(poll, 800); poll();
 
const cam = $('cam');
function loadCam() { cam.src = '/video?t=' + Date.now(); }
cam.addEventListener('error', () => setTimeout(loadCam, 2000));
loadCam();
</script>
</body>
</html>
"""
 
state = {"l": 0.0, "r": 0.0, "servo": SERVO_START, "last_cmd": 0.0}
tank = None
servo = None
 
 
def _clamp(v, lo, hi):
    return max(lo, min(hi, v))
 
 
def _num(value):
    v = float(value)
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError("not finite")
    return v
 
 
def make_app():
    app = Flask(__name__)

    @app.before_request
    def captive_portal():
        # a phone on our WiFi asking for any other site gets sent to the dashboard
        subnet = HOTSPOT_IP.rsplit(".", 1)[0] + "."
        host = request.host.split(":")[0]
        if (CAPTIVE_PORTAL and (request.remote_addr or "").startswith(subnet)
                and host != HOTSPOT_IP and not host.endswith(".local")):
            port = request.environ.get("SERVER_PORT", "80")
            suffix = "" if port == "80" else f":{port}"
            return Response(status=302, headers={"Location": f"http://{HOTSPOT_IP}{suffix}/"})

    @app.route("/")
    def index():
        return Response(DASHBOARD, mimetype="text/html")
 
    @app.route("/video")
    def video():
        if not CV_OK:
            return Response("OpenCV not installed", status=503)
        return Response(mjpeg(), mimetype="multipart/x-mixed-replace; boundary=frame")
 
    @app.route("/api/drive", methods=["POST"])
    def api_drive():
        data = request.get_json(silent=True) or {}
        try:
            left = _clamp(_num(data.get("l", 0)), -1.0, 1.0)
            right = _clamp(_num(data.get("r", 0)), -1.0, 1.0)
        except (TypeError, ValueError):
            return jsonify(ok=False, error="l and r must be numbers"), 400
        if tank.test["running"]:
            return jsonify(ok=False, error="motor test running"), 409
        state.update(l=left, r=right, last_cmd=time.time())
        tank.set_drive(left, right)
        return jsonify(ok=True)
 
    @app.route("/api/servo", methods=["POST"])
    def api_servo():
        data = request.get_json(silent=True) or {}
        try:
            angle = _clamp(_num(data.get("angle", 90)), 0, 180)
        except (TypeError, ValueError):
            return jsonify(ok=False, error="angle must be a number"), 400
        state["servo"] = round(angle)
        if servo is not None:
            try:
                servo.angle = angle
            except Exception as exc:
                return jsonify(ok=False, error=str(exc)), 500
        return jsonify(ok=True, angle=state["servo"])
 
    @app.route("/api/test", methods=["POST"])
    def api_test():
        data = request.get_json(silent=True) or {}
        state.update(l=0.0, r=0.0)
        ok, message = tank.request_test(str(data.get("what", "")))
        if not ok:
            return jsonify(ok=False, error=message), 409
        return jsonify(ok=True)
 
    @app.route("/api/beep", methods=["POST"])
    def api_beep():
        data = request.get_json(silent=True) or {}
        ok, message = tank.request_beep(str(data.get("side", "")))
        if not ok:
            return jsonify(ok=False, error=message), 409
        return jsonify(ok=True)
 
    @app.route("/api/swap", methods=["POST"])
    def api_swap():
        state.update(l=0.0, r=0.0)
        ok, message = tank.swap_sides()
        if not ok:
            return jsonify(ok=False, error=message), 409
        return jsonify(ok=True)
 
    @app.route("/api/invert", methods=["POST"])
    def api_invert():
        data = request.get_json(silent=True) or {}
        tank.set_invert(left=data.get("left"), right=data.get("right"))
        return jsonify(ok=True, **tank.invert)
 
    @app.route("/api/egg/baseline", methods=["POST"])
    def api_egg_baseline():
        ok, message = egg.set_baseline()
        return jsonify(ok=ok, error="" if ok else message)

    @app.route("/api/egg/silence", methods=["POST"])
    def api_egg_silence():
        egg.silenced = True
        return jsonify(ok=True)

    @app.route("/api/status")
    def api_status():
        test = dict(tank.test)
        test["rows"] = list(test["rows"])
        return jsonify(egg=egg.snapshot(), ev3=tank.snapshot(), test=test, cam_ok=bool(cam["ok"]),
                       cam_fps=cam["fps"], l=state["l"], r=state["r"], servo=state["servo"],
                       servo_ok=servo is not None, invert=dict(tank.invert))
 
    return app
 
 
def watchdog():
    """stop the tracks if the dashboard stops sending (WiFi drop, closed tab)"""
    while True:
        if time.time() - state["last_cmd"] > FAILSAFE_S and (state["l"] or state["r"]):
            state.update(l=0.0, r=0.0)
            tank.set_drive(0.0, 0.0)
        time.sleep(0.1)
 
 
def pick_port():
    for candidate in (PORT, 8000):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("0.0.0.0", candidate))
            return candidate
        except OSError:
            if candidate == PORT:
                print(f"Port {PORT} not available (needs root or setcap), trying 8000")
        finally:
            s.close()
    return 8000
 
 
def local_addresses():
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True,
                             timeout=3).stdout.split()
        return [a for a in out if "." in a]
    except Exception:
        return []
 
 
def run_server():
    global tank, servo
 
    if FLASK_ERROR is not None:
        raise SystemExit(f"FAIL missing dependency: {FLASK_ERROR}  (pip install flask)")
 
    if "--hotspot" in sys.argv and "--no-wifi" not in sys.argv:
        start_hotspot()

    servo = init_servo()
    tank = Tank()
    tank.start()
    if CV_OK:
        threading.Thread(target=camera_thread, daemon=True).start()
    else:
        print("OpenCV/numpy missing: no camera feed (pip install opencv-python numpy)")
    threading.Thread(target=watchdog, daemon=True).start()
    threading.Thread(target=egg_thread, daemon=True).start()
 
    app = make_app()
    port = pick_port()
    suffix = "" if port == 80 else f":{port}"
    print("Dashboard ready. Open one of:")
    for addr in local_addresses() or ["<pi-ip>"]:
        print(f"   http://{addr}{suffix}/")
    try:
        app.run(host="0.0.0.0", port=port, threaded=True)
    except KeyboardInterrupt:
        pass
    finally:
        tank.shutdown()
        if servo is not None:
            try:
                servo.detach()
            except Exception:
                pass
 
 
def main():
    if "--wifi-off" in sys.argv:
        stop_hotspot()
    elif "--list" in sys.argv:
        run_list()
    elif "--identify" in sys.argv:
        run_identify()
    elif "--check" in sys.argv:
        run_check(spin="--spin" in sys.argv)
    else:
        run_server()
 
 
if __name__ == "__main__":
    main()