#!/usr/bin/env python3
"""
Multi-EV3 Web Port Diagnostic & Motor Spinner on port 8000 (USB HID).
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
_HW_LOCK = threading.Lock()

HTML_TEMPLATE = """<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Multi-EV3 Port Diagnostic &amp; Motor Spinner</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #12151a; color: #eef2f6; margin: 0; padding: 20px; }
    .wrap { max-width: 920px; margin: auto; }
    .bar, .row { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; margin: 10px 0 14px; }
    select, input, button { background: #1e2530; color: #fff; border: 1px solid #3c485c; border-radius: 8px; padding: 9px 12px; font-size: 0.95rem; }
    button { background: #2563eb; border-color: #3b82f6; cursor: pointer; font-weight: 600; }
    button.secondary { background: #263244; border-color: #3f516d; }
    button.fwd { background: #15803d; border-color: #22c55e; }
    button.rev { background: #1d4ed8; border-color: #3b82f6; }
    button.stop { background: #991b1b; border-color: #ef4444; }
    button:disabled { opacity: 0.6; cursor: wait; }
    .card { background: #1b2028; border: 1px solid #2b3340; border-radius: 10px; padding: 16px; margin-bottom: 14px; }
    .badge { display: inline-block; background: #263244; border: 1px solid #3f516d; border-radius: 999px; padding: 3px 10px; font-size: 0.85rem; margin-bottom: 8px; }
    table { width: 100%; border-collapse: collapse; margin-top: 10px; }
    th, td { text-align: left; padding: 8px 10px; border-bottom: 1px solid #2b3340; font-size: 0.92rem; }
    .ok { color: #4ade80; font-weight: 700; }
    .bad { color: #f87171; font-weight: 700; }
    .muted { color: #9aa7b8; font-size: 0.9rem; }
    code { color: #cbd5e1; font-size: 0.85rem; }
    pre { background: #0e1116; padding: 10px; border-radius: 8px; font-size: 0.86rem; overflow-x: auto; margin: 10px 0 0; }
  </style>
</head>
<body>
  <div class="wrap">
    <h1>Multi-EV3 USB Motor Port Diagnostic &amp; Spinner</h1>
    <p class="muted">Scan connected EV3 bricks and ports A–D first, then spin a selected port (lift wheels/tracks off the ground first).</p>

    <div class="card">
      <h2 style="margin:0 0 8px;font-size:1.05rem;">1. Port Diagnostic</h2>
      <div class="bar">
        <label>Ports: <input id="portsInput" value="ABCD" size="6"></label>
        <button id="scanBtn" onclick="runScan()">Check All Connected EV3s</button>
        <span id="countBadge" class="muted"></span>
        <span id="statusText" class="muted">Ready</span>
      </div>
      <div id="results">No scan run yet. Click <b>Check All Connected EV3s</b>.</div>
    </div>

    <div class="card">
      <h2 style="margin:0 0 8px;font-size:1.05rem;">2. Motor Spinner</h2>
      <div class="row">
        <label>EV3 Brick: <select id="brickSelect"></select></label>
        <button class="secondary" onclick="runScan()">Refresh Brick List</button>
        <label>Port:
          <select id="portSelect">
            <option value="A">Port A</option>
            <option value="B">Port B</option>
            <option value="C">Port C</option>
            <option value="D">Port D</option>
          </select>
        </label>
      </div>
      <div class="row">
        <label>Speed (%): <span id="spdLabel">35</span></label>
        <input id="speedInput" type="range" min="10" max="100" step="5" value="35" oninput="spdLabel.textContent=this.value">
        <label>Duration (s, 0 = continuous): <input id="durInput" type="number" min="0" max="30" step="0.5" value="1.0" style="width:84px"></label>
      </div>
      <div class="row">
        <button id="fwdBtn" class="fwd" onclick="spinMotor(1)">Spin Forward</button>
        <button id="revBtn" class="rev" onclick="spinMotor(-1)">Spin Reverse</button>
        <button id="stopBtn" class="stop" onclick="stopMotor()">Stop Motor</button>
      </div>
      <pre id="spinLog">Motor spinner ready.</pre>
    </div>
  </div>

<script>
let lastBricks = [];

function setSpinLog(msg) {
  document.getElementById('spinLog').textContent = msg;
}

function syncBrickSelect(bricks) {
  const sel = document.getElementById('brickSelect');
  const prev = sel.value;
  sel.innerHTML = '';
  bricks.forEach((b, idx) => {
    const opt = document.createElement('option');
    opt.value = b.usb_path;
    opt.textContent = `#${idx + 1} - ${b.id} (${b.name})`;
    sel.appendChild(opt);
  });
  if (prev && [...sel.options].some(o => o.value === prev)) {
    sel.value = prev;
  }
}

async function runScan() {
  const btn = document.getElementById('scanBtn');
  const status = document.getElementById('statusText');
  const ports = document.getElementById('portsInput').value || 'ABCD';
  btn.disabled = true;
  status.textContent = 'Scanning USB EV3 ports...';
  try {
    const res = await fetch('/api/diag?ports=' + encodeURIComponent(ports));
    const data = await res.json();
    lastBricks = data.bricks || [];
    syncBrickSelect(lastBricks);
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
    container.innerHTML = `<div class="card" style="margin:0"><span class="bad">No EV3 detected on USB.</span><p class="muted">${data.hint || ''}</p></div>`;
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
      <div class="card" style="margin:0 0 12px">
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

async function spinMotor(direction) {
  const usb_path = document.getElementById('brickSelect').value;
  const port = document.getElementById('portSelect').value;
  const speed = Number(document.getElementById('speedInput').value);
  const duration = Number(document.getElementById('durInput').value);
  if (!usb_path) {
    setSpinLog('No EV3 brick selected. Click Check All Connected EV3s first.');
    return;
  }
  setSpinLog(`Spinning port ${port} (${direction > 0 ? 'forward' : 'reverse'}) at ${speed}%...`);
  try {
    const res = await fetch('/api/spin', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({usb_path, port, speed, direction, duration})
    });
    const data = await res.json();
    setSpinLog(JSON.stringify(data, null, 2));
  } catch (err) {
    setSpinLog('Spin error: ' + err);
  }
}

async function stopMotor() {
  const usb_path = document.getElementById('brickSelect').value;
  const port = document.getElementById('portSelect').value;
  if (!usb_path) {
    setSpinLog('No EV3 brick selected.');
    return;
  }
  try {
    const res = await fetch('/api/stop', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({usb_path, port})
    });
    const data = await res.json();
    setSpinLog(JSON.stringify(data, null, 2));
  } catch (err) {
    setSpinLog('Stop error: ' + err);
  }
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
            if remaining <= 0:
                return []
            report = self._device.read(REPORT_SIZE + 1, max(1, int(remaining * 1000)))
            if report and len(report) >= 2 and any(report):
                raw = bytes(report)
                total = struct.unpack("<H", raw[:2])[0] + 2
                if total <= len(raw):
                    return list(raw[:total])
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


def _with_brick(usb_path, fn):
    entries = hid.enumerate(VID, PID)
    entry = next((e for e in entries if _path_str(e["path"]) == usb_path), None)
    if entry is None:
        raise RuntimeError(f"EV3 at USB path '{usb_path}' not found.")
    bid = brick_id(entry)
    _ev3._PhysicalEV3.connect_usb = _connect_hid_factory(usb_path)
    brick = None
    try:
        brick = ev3.EV3(protocol=ev3.USB, host=bid)
        return fn(brick, bid, entry)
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


def scan_ports(ports_str="ABCD"):
    ports_to_check = [ch.upper() for ch in (ports_str or "ABCD") if ch.upper() in PORT_MAP]
    if not ports_to_check:
        ports_to_check = ["A", "B", "C", "D"]

    with _HW_LOCK:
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

            def inspect(brick, _bid, _entry):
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

            try:
                _with_brick(usb_path, inspect)
            except Exception as exc:
                info["error"] = str(exc) or exc.__class__.__name__

            bricks_out.append(info)

        return {"bricks": bricks_out, "hint": ""}


def run_spin(usb_path, port_letter, speed_pct, direction, duration_s):
    letter = (port_letter or "A").upper()
    if letter not in PORT_MAP:
        raise ValueError(f"Invalid port '{port_letter}'. Use A, B, C, or D.")
    speed = max(5, min(100, int(speed_pct)))
    dir_val = 1 if int(direction) >= 0 else -1
    dur = max(0.0, min(30.0, float(duration_s)))
    port_const = PORT_MAP[letter]

    with _HW_LOCK:
        def action(brick, bid, _entry):
            motor = ev3.Motor(port_const, ev3_obj=brick)
            pos_before = None
            try:
                pos_before = motor.position
            except Exception:
                pass
            motor.start_move(speed=speed, direction=dir_val)
            if dur > 0:
                time.sleep(dur)
                motor.stop(brake=True)
            pos_after = None
            try:
                pos_after = motor.position
            except Exception:
                pass
            delta = (pos_after - pos_before) if (pos_before is not None and pos_after is not None) else None
            return {
                "ok": True,
                "brick_id": bid,
                "port": letter,
                "speed": speed,
                "direction": "forward" if dir_val > 0 else "reverse",
                "duration_s": dur,
                "delta_deg": delta,
            }

        return _with_brick(usb_path, action)


def run_stop(usb_path, port_letter):
    letter = (port_letter or "A").upper()
    if letter not in PORT_MAP:
        raise ValueError(f"Invalid port '{port_letter}'. Use A, B, C, or D.")
    port_const = PORT_MAP[letter]

    with _HW_LOCK:
        def action(brick, bid, _entry):
            motor = ev3.Motor(port_const, ev3_obj=brick)
            motor.stop(brake=True)
            return {"ok": True, "brick_id": bid, "port": letter, "stopped": True}

        return _with_brick(usb_path, action)


app = Flask(__name__)


@app.get("/")
def index():
    return render_template_string(HTML_TEMPLATE)


@app.get("/api/diag")
def api_diag():
    ports = request.args.get("ports", "ABCD")
    return jsonify(scan_ports(ports))


@app.post("/api/spin")
def api_spin():
    data = request.get_json(silent=True) or {}
    try:
        res = run_spin(
            usb_path=data.get("usb_path", ""),
            port_letter=data.get("port", "A"),
            speed_pct=data.get("speed", 35),
            direction=data.get("direction", 1),
            duration_s=data.get("duration", 1.0),
        )
        return jsonify(res)
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.post("/api/stop")
def api_stop():
    data = request.get_json(silent=True) or {}
    try:
        res = run_stop(usb_path=data.get("usb_path", ""), port_letter=data.get("port", "A"))
        return jsonify(res)
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


def main():
    parser = argparse.ArgumentParser(description="Multi-EV3 web port diagnostic & motor spinner on port 8000.")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8000, help="TCP port (default: 8000)")
    args = parser.parse_args()
    app.run(host=args.host, port=args.port, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()