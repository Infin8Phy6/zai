#!/usr/bin/env python3
"""
Multi-EV3 Web Port Diagnostic on port 8000 (no motor movement).
Detects all EV3 bricks connected to the Raspberry Pi 4 over USB HID
and checks motor ports A, B, C, D on every connected brick.
Open http://<PI_IP>:8000 from another device on the same Wi-Fi.
"""
import argparse
import struct
import threading
import time

from flask import Flask, jsonify, render_template_string, request
import hid
import ev3_dc as ev3
import ev3_dc.ev3 as _ev3
from ev3_dc.exceptions import NoEV3

try:
    from ev3_dc.functions import port_motor_input
except Exception:
    port_motor_input = None

VID = 0x0694
PID = 0x0005
REPORT_SIZE = 1024
READ_TIMEOUT_MS = 400

PORT_MAP = {
    "A": ev3.PORT_A,
    "B": ev3.PORT_B,
    "C": ev3.PORT_C,
    "D": ev3.PORT_D,
}

MOTOR_TYPES = {
    7: "EV3 Large Motor",
    8: "EV3 Medium Motor",
}

_original_connect_usb = _ev3._PhysicalEV3.connect_usb
_SCAN_LOCK = threading.Lock()

HTML_TEMPLATE = """<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Multi-EV3 Port Diagnostic</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #12151a; color: #eef2f6; margin: 0; padding: 20px; }
    .wrap { max-width: 880px; margin: auto; }
    .bar { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; margin-bottom: 16px; }
    input, button { background: #1e2530; color: #fff; border: 1px solid #3c485c; border-radius: 8px; padding: 9px 12px; font-size: 0.95rem; }
    button { background: #2563eb; border-color: #3b82f6; cursor: pointer; font-weight: 600; }
    button:disabled { opacity: 0.6; cursor: wait; }
    .card { background: #1b2028; border: 1px solid #2b3340; border-radius: 10px; padding: 16px; margin-bottom: 14px; }
    .badge { display: inline-block; background: #263244; border: 1px solid #3f516d; border-radius: 999px; padding: 3px 10px; font-size: 0.85rem; margin-bottom: 8px; }
    table { width: 100%; border-collapse: collapse; margin-top: 10px; }
    th, td { text-align: left; padding: 8px 10px; border-bottom: 1px solid #2b3340; font-size: 0.92rem; }
    .ok { color: #4ade80; font-weight: 700; }
    .bad { color: #f87171; font-weight: 700; }
    .muted { color: #9aa7b8; font-size: 0.9rem; }
    code { color: #cbd5e1; font-size: 0.85rem; }
  </style>
</head>
<body>
  <div class="wrap">
    <h1>Multi-EV3 USB Motor Port Diagnostic</h1>
    <p class="muted">Scans every EV3 connected to the Pi 4 over USB and checks ports A–D without spinning motors.</p>

    <div class="bar">
      <label>Ports: <input id="portsInput" value="ABCD" size="6"></label>
      <button id="scanBtn" onclick="runScan()">Check All Connected EV3s</button>
      <span id="countBadge" class="muted"></span>
      <span id="statusText" class="muted">Ready</span>
    </div>

    <div id="results">No scan run yet. Click <b>Check All Connected EV3s</b>.</div>
  </div>

<script>
async function runScan() {
  const btn = document.getElementById('scanBtn');
  const status = document.getElementById('statusText');
  const ports = document.getElementById('portsInput').value || 'ABCD';
  btn.disabled = true;
  status.textContent = 'Scanning USB EV3 ports...';
  try {
    const res = await fetch('/api/diag?ports=' + encodeURIComponent(ports));
    const data = await res.json();
    renderResults(data);
    status.textContent = 'Updated at ' + new Date().toLocaleTimeString();
  } catch (err) {
    status.textContent = 'Request failed: ' + err;
  } finally {
    btn.disabled = false;
  }
}

function renderResults(data) {
  const container = document.getElementById('results');
  const countBadge = document.getElementById('countBadge');
  const bricks = data.bricks || [];
  countBadge.textContent = `Detected EV3s: ${bricks.length}`;

  if (bricks.length === 0) {
    container.innerHTML = `<div class="card"><span class="bad">No EV3 detected on USB.</span><p class="muted">${data.hint || ''}</p></div>`;
    return;
  }

  container.innerHTML = bricks.map((b, idx) => {
    const rows = (b.ports || []).map(p => `
      <tr>
        <td><b>Port ${p.port}</b></td>
        <td class="${p.ok ? 'ok' : 'bad'}">${p.ok ? 'OK' : 'NOT OK'}</td>
        <td>${p.type_name}</td>
        <td>${p.detail}</td>
      </tr>
    `).join('');
    return `
      <div class="card">
        <div class="badge">Brick #${idx + 1}</div>
        <div><b>ID:</b> ${b.id} &nbsp;|&nbsp; <b>Name:</b> ${b.name} &nbsp;|&nbsp; <b>Battery:</b> ${b.battery}</div>
        <div class="muted">USB Path: <code>${b.usb_path}</code></div>
        ${b.error ? `<p class="bad">${b.error}</p>` : `
          <table>
            <thead><tr><th>Port</th><th>Status</th><th>Detected Type</th><th>Details</th></tr></thead>
            <tbody>${rows}</tbody>
          </table>
        `}
      </div>
    `;
  }).join('');
}

runScan();
</script>
</body>
</html>
"""


def _mac(entry):
    serial_no = (entry.get("serial_number") or "").strip().upper()
    if len(serial_no) != 12:
        return None
    return ":".join(serial_no[i:i + 2] for i in range(0, 12, 2))


def _path_str(path):
    return path.decode(errors="replace") if isinstance(path, bytes) else str(path)


def brick_id(entry):
    return _mac(entry) or _path_str(entry["path"])


class HidEV3Device:
    def __init__(self, path):
        self._closed = True
        self._device = None
        dev = hid.device()
        try:
            dev.open_path(path)
        except Exception as exc:
            raise NoEV3(f"Failed to open EV3 HID path ({exc}). Check 99-ev3.rules udev permissions.") from exc
        self._device = dev
        self._closed = False

    def write(self, endpoint, data, timeout_ms=None):
        for _ in range(16):
            if not self._device.read(REPORT_SIZE + 1, 1):
                break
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
        if self._closed:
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


def _connect_hid_factory(target_path):
    def _connect_hid(self):
        entries = hid.enumerate(VID, PID)
        if not entries:
            raise NoEV3("No EV3 found on USB HID.")
        chosen = next((e for e in entries if _path_str(e["path"]) == target_path), None)
        if chosen is None:
            raise NoEV3(f"EV3 at USB path '{target_path}' not present during connect.")
        self._device = HidEV3Device(chosen["path"])
        if self._host is None:
            self._host = brick_id(chosen)
    return _connect_hid


def scan_ports(ports_str="ABCD"):
    ports_to_check = [ch.upper() for ch in (ports_str or "ABCD") if ch.upper() in PORT_MAP]
    if not ports_to_check:
        ports_to_check = ["A", "B", "C", "D"]

    with _SCAN_LOCK:
        entries = sorted(hid.enumerate(VID, PID), key=lambda e: (brick_id(e), _path_str(e["path"])))
        if not entries:
            return {
                "bricks": [],
                "hint": "Check that each EV3 is powered on, connected via USB PC port, and 99-ev3.rules is installed.",
            }

        bricks_out = []
        for entry in entries:
            bid = brick_id(entry)
            usb_path = _path_str(entry["path"])
            info = {
                "id": bid,
                "usb_path": usb_path,
                "name": "(unknown)",
                "battery": "n/a",
                "ports": [],
                "error": "",
            }
            _ev3._PhysicalEV3.connect_usb = _connect_hid_factory(usb_path)
            brick = None
            try:
                brick = ev3.EV3(protocol=ev3.USB, host=bid)
                try:
                    info["name"] = brick.name or "(unnamed)"
                except Exception:
                    pass
                try:
                    info["battery"] = f"{round(brick.battery.voltage, 2)} V"
                except Exception:
                    pass

                sensors_dict = {}
                try:
                    sensors_dict = brick.sensors_as_dict or {}
                except Exception:
                    pass

                for letter in ports_to_check:
                    port_const = PORT_MAP[letter]
                    ptype = None
                    if port_motor_input is not None:
                        try:
                            ptype = sensors_dict.get(port_motor_input(port_const))
                        except Exception:
                            ptype = None

                    type_name = MOTOR_TYPES.get(
                        ptype,
                        "Nothing detected" if ptype is None else f"Device type {ptype} (not EV3 motor)",
                    )
                    try:
                        motor = ev3.Motor(port_const, ev3_obj=brick)
                        try:
                            pos = motor.position
                            detail = f"position={pos}"
                        except Exception:
                            detail = "initialized"
                        info["ports"].append({
                            "port": letter,
                            "ok": True,
                            "type_name": type_name,
                            "detail": detail,
                        })
                    except Exception as exc:
                        info["ports"].append({
                            "port": letter,
                            "ok": False,
                            "type_name": type_name,
                            "detail": str(exc) or exc.__class__.__name__,
                        })
            except Exception as exc:
                info["error"] = str(exc) or exc.__class__.__name__
            finally:
                _ev3._PhysicalEV3.connect_usb = _original_connect_usb
                if brick is not None:
                    dev = getattr(getattr(brick, "_physical_ev3", None), "_device", None)
                    if dev is not None and hasattr(dev, "close"):
                        try:
                            dev.close()
                        except Exception:
                            pass
                    try:
                        brick.__del__()
                    except Exception:
                        pass
                    try:
                        _ev3._PhysicalEV3._devices.discard(bid)
                    except Exception:
                        pass

            bricks_out.append(info)

        return {"bricks": bricks_out, "hint": ""}


app = Flask(__name__)


@app.get("/")
def index():
    return render_template_string(HTML_TEMPLATE)


@app.get("/api/diag")
def api_diag():
    ports = request.args.get("ports", "ABCD")
    return jsonify(scan_ports(ports))


def main():
    parser = argparse.ArgumentParser(description="Multi-EV3 web port diagnostic on port 8000.")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8000, help="TCP port (default: 8000)")
    args = parser.parse_args()
    app.run(host=args.host, port=args.port, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()