#!/usr/bin/env python3
"""Local Bambu Lab P2S sidecar for Uriel. Binds to localhost only.

Talks to the printer over LAN MQTT/TLS (port 8883). Never logs the access
code or the full serial. Dangerous commands require confirm=true and are
not auto-tested.
"""
from __future__ import annotations

import argparse
import json
import os
import ssl
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

import paho.mqtt.client as mqtt

HOST_DEFAULT = "localhost"
PORT_DEFAULT = 8771
SECRETS_DEFAULT = os.path.join(os.environ.get('URIEL_SECRETS_DIR') or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'jarvis-secrets'), "bambu-p2s.json")
PRINTER_CA_DEFAULT = r"C:\Program Files\Bambu Studio\resources\cert\printer.cer"

SAFE_ACTIONS = {"light_on", "light_off", "refresh"}
DANGEROUS_ACTIONS = {
    "pause",
    "resume",
    "stop",
    "start",
    "speed",
    "nozzle_temp",
    "bed_temp",
    "chamber_temp",
    "fan",
    "home",
    "calibrate",
    "extrude",
    "move",
}

SPEED_LABELS = {1: "silent", 2: "standard", 3: "sport", 4: "ludicrous"}


def mask_serial(serial: str) -> str:
    s = str(serial or "")
    if len(s) >= 4:
        return "…" + s[-4:]
    return "…"


def deep_merge(dst: dict, src: dict) -> dict:
    for k, v in (src or {}).items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            deep_merge(dst[k], v)
        else:
            dst[k] = v
    return dst


def load_secrets(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    for key in ("host", "serial", "access_code"):
        if not data.get(key):
            raise RuntimeError("secrets file missing " + key)
    data["mqtt_port"] = int(data.get("mqtt_port") or 8883)
    data["mqtt_user"] = data.get("mqtt_user") or "bblp"
    data["rtsps_port"] = int(data.get("rtsps_port") or 322)
    data["ftps_port"] = int(data.get("ftps_port") or 990)
    return data


def _num(v, default=None):
    if v is None or v == "":
        return default
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _int(v, default=None):
    n = _num(v, default)
    if n is None:
        return default
    try:
        return int(n)
    except (TypeError, ValueError):
        return default


def extract_ams(print_state: dict) -> list:
    slots = []
    ams = print_state.get("ams") or {}
    units = ams.get("ams") or []
    if isinstance(units, dict):
        units = [units]
    for ui, unit in enumerate(units):
        trays = unit.get("tray") or []
        if isinstance(trays, dict):
            trays = [trays]
        for ti, tray in enumerate(trays):
            if not isinstance(tray, dict):
                continue
            typ = tray.get("tray_type") or tray.get("type") or ""
            color = tray.get("tray_color") or tray.get("color") or ""
            remain = tray.get("remain")
            slots.append({
                "ams": unit.get("id", ui),
                "slot": tray.get("id", ti),
                "type": typ,
                "color": color,
                "remain_percent": remain,
                "name": tray.get("tray_info_idx") or tray.get("name") or "",
                "in_use": typ != "" and str(tray.get("state", "")) in {"27", "in_use"},
            })
    return slots


def extract_hms(print_state: dict) -> list:
    out = []
    for item in print_state.get("hms") or []:
        if not isinstance(item, dict):
            continue
        attr = item.get("attr")
        code = item.get("code")
        out.append({
            "attr": attr,
            "code": code,
            "code_hex": format(int(code), "08X") if isinstance(code, int) else str(code or ""),
        })
    return out


def extract_lights(print_state: dict) -> dict:
    lights = {"chamber": None}
    for item in print_state.get("lights_report") or []:
        if not isinstance(item, dict):
            continue
        node = str(item.get("node") or item.get("led_node") or "").lower()
        mode = str(item.get("mode") or item.get("led_mode") or "").lower()
        if "chamber" in node or node == "chamber_light":
            lights["chamber"] = mode
    return lights


def chamber_temp(state: dict):
    p = state.get("print") or {}
    if p.get("chamber_temper") is not None:
        return _num(p.get("chamber_temper"))
    try:
        return _num((((state.get("device") or {}).get("ctc") or {}).get("info") or {}).get("temp"))
    except Exception:
        return None


def firmware_from(state: dict):
    info = state.get("info") or {}
    modules = info.get("module") or info.get("modules") or []
    versions = []
    if isinstance(modules, list):
        for m in modules:
            if not isinstance(m, dict):
                continue
            name = m.get("name") or m.get("module") or ""
            sw = m.get("sw_ver") or m.get("ver") or ""
            if name or sw:
                versions.append({"name": name, "sw_ver": sw})
    print_state = state.get("print") or {}
    return {
        "modules": versions,
        "ota": print_state.get("upgrade_state") or info.get("ota") or None,
        "hw": print_state.get("model") or None,
    }


def summarize(state: dict, meta: dict) -> dict:
    p = state.get("print") or {}
    lights = extract_lights(p)
    remaining = _int(p.get("mc_remaining_time"))
    return {
        "ok": True,
        "connected": meta.get("connected", False),
        "last_update": meta.get("last_update"),
        "age_s": (time.time() - meta["last_update"]) if meta.get("last_update") else None,
        "serial_masked": meta.get("serial_masked"),
        "host": meta.get("host_shown"),
        "model": "Bambu Lab P2S",
        "gcode_state": p.get("gcode_state") or p.get("mc_print_stage") or p.get("state") or "UNKNOWN",
        "subtask_name": p.get("subtask_name") or p.get("gcode_file") or p.get("task_name") or "",
        "gcode_file": p.get("gcode_file") or "",
        "progress_percent": _num(p.get("mc_percent")),
        "layer": _int(p.get("layer_num")),
        "layers_total": _int(p.get("total_layer_num")),
        "time_left_min": remaining,
        "nozzle_temp": _num(p.get("nozzle_temper")),
        "nozzle_target": _num(p.get("nozzle_target_temper")),
        "bed_temp": _num(p.get("bed_temper")),
        "bed_target": _num(p.get("bed_target_temper")),
        "chamber_temp": chamber_temp(state),
        "speed_level": _int(p.get("spd_lvl")),
        "speed_label": SPEED_LABELS.get(_int(p.get("spd_lvl") or 0), None),
        "speed_magnitude": _num(p.get("spd_mag")),
        "fans": {
            "part": _num(p.get("cooling_fan_speed")),
            "aux": _num(p.get("big_fan1_speed") if p.get("big_fan1_speed") is not None else p.get("big_fan1")),
            "chamber": _num(p.get("big_fan2_speed") if p.get("big_fan2_speed") is not None else p.get("big_fan2")),
            "heatbreak": _num(p.get("heatbreak_fan_speed")),
        },
        "lights": lights,
        "ams": extract_ams(p),
        "hms": extract_hms(p),
        "print_error": p.get("print_error"),
        "wifi_signal": p.get("wifi_signal"),
        "firmware": firmware_from(state),
        "control": {
            "dangerous_commands_need_confirm": True,
            "third_party_print_commands": "usually require LAN Only + Developer Mode on current firmware; status and light work in cloud mode",
            "locked_hint": meta.get("locked_hint"),
        },
        "error": meta.get("error"),
        "tls_verified": meta.get("tls_verified"),
    }


class BambuClient:
    def __init__(self, secrets: dict, ca_path: Path | None):
        self.secrets = secrets
        self.ca_path = ca_path
        self.serial = secrets["serial"]
        self.serial_masked = mask_serial(self.serial)
        self.host = secrets["host"]
        self.state: dict = {}
        self.connected = False
        self.last_update = None
        self.error = None
        self.tls_verified = False
        self.locked_hint = None
        self._seq = 1
        self._lock = threading.Lock()
        self._client: mqtt.Client | None = None

    def _next_seq(self) -> str:
        with self._lock:
            n = self._seq
            self._seq += 1
            return str(n)

    def meta(self) -> dict:
        return {
            "connected": self.connected,
            "last_update": self.last_update,
            "serial_masked": self.serial_masked,
            "host_shown": "office LAN" if False else "home LAN",  # filled by summarize via network_label later
            "error": self.error,
            "tls_verified": self.tls_verified,
            "locked_hint": self.locked_hint,
        }

    def start(self):
        client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id="jarvis-p2s-" + self.serial_masked.replace("…", ""),
            protocol=mqtt.MQTTv311,
            clean_session=True,
        )
        client.username_pw_set(self.secrets["mqtt_user"], self.secrets["access_code"])
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        ctx.check_hostname = False
        if self.ca_path and self.ca_path.is_file():
            try:
                ctx.load_verify_locations(str(self.ca_path))
                ctx.verify_mode = ssl.CERT_REQUIRED
                self.tls_verified = True
            except Exception as e:
                self.error = "printer CA load failed; using unverified TLS on LAN: " + type(e).__name__
                ctx.verify_mode = ssl.CERT_NONE
                self.tls_verified = False
        else:
            ctx.verify_mode = ssl.CERT_NONE
            self.tls_verified = False
            self.error = "printer CA not found; using unverified TLS on the LAN"
        client.tls_set_context(ctx)
        # paho still wants this when check_hostname is false
        try:
            client.tls_insecure_set(True)
        except Exception:
            pass
        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        self._client = client
        client.connect_async(self.host, int(self.secrets["mqtt_port"]), keepalive=30)
        client.loop_start()

    def stop(self):
        if self._client:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception:
                pass

    def _on_connect(self, client, _u, _f, reason_code, _p=None):
        rc = int(getattr(reason_code, "value", reason_code) or 0)
        if rc == 0:
            self.connected = True
            if self.error and "CA" not in (self.error or ""):
                self.error = None
            topic = f"device/{self.serial}/report"
            client.subscribe(topic, qos=0)
            self.request("pushall")
            self.request("get_version")
        else:
            self.connected = False
            self.error = f"mqtt connect rc={rc}"

    def _on_disconnect(self, _c, _u, _f, reason_code, _p=None):
        self.connected = False
        rc = getattr(reason_code, "value", reason_code)
        if rc not in (0, None):
            self.error = f"mqtt disconnect rc={rc}"

    def _on_message(self, _c, _u, msg):
        try:
            payload = json.loads(msg.payload.decode("utf-8", errors="replace"))
        except Exception:
            return
        if not isinstance(payload, dict):
            return
        with self._lock:
            deep_merge(self.state, payload)
            self.last_update = time.time()
        # Detect refusal / auth-control hints without storing raw secrets
        print_state = payload.get("print") if isinstance(payload.get("print"), dict) else {}
        reason = str(print_state.get("command") or "")
        if reason in {"failed", "denied"} or print_state.get("reason") in {"denied", "no permission", "permission denied"}:
            self.locked_hint = "printer refused a command (often needs LAN Only + Developer Mode for third-party apps)"

    def request(self, action: str, extra: dict | None = None) -> dict:
        if not self._client or not self.connected:
            return {"ok": False, "error": "not connected"}
        seq = self._next_seq()
        payload = self._payload(action, seq, extra or {})
        if payload is None:
            return {"ok": False, "error": "unknown or incomplete action"}
        topic = f"device/{self.serial}/request"
        info = self._client.publish(topic, json.dumps(payload, separators=(",", ":")), qos=0)
        return {"ok": True, "action": action, "sequence_id": seq, "rc": int(getattr(info, "rc", 0))}

    def _payload(self, action: str, seq: str, extra: dict) -> dict | None:
        if action == "pushall" or action == "refresh":
            return {"pushing": {"sequence_id": seq, "command": "pushall", "version": 1, "push_target": 1}}
        if action == "get_version":
            return {"info": {"sequence_id": seq, "command": "get_version"}}
        if action == "light_on":
            return {"system": {"sequence_id": seq, "command": "ledctrl", "led_node": "chamber_light", "led_mode": "on", "led_on_time": 500, "led_off_time": 500, "loop_times": 0, "interval_time": 0}}
        if action == "light_off":
            return {"system": {"sequence_id": seq, "command": "ledctrl", "led_node": "chamber_light", "led_mode": "off", "led_on_time": 500, "led_off_time": 500, "loop_times": 0, "interval_time": 0}}
        if action in {"pause", "resume", "stop"}:
            return {"print": {"sequence_id": seq, "command": action}}
        if action == "speed":
            level = _int(extra.get("level") or extra.get("param"))
            if level not in (1, 2, 3, 4):
                return None
            return {"print": {"sequence_id": seq, "command": "print_speed", "param": str(level)}}
        if action == "nozzle_temp":
            c = _int(extra.get("celsius") or extra.get("temp"))
            if c is None or c < 0 or c > 300:
                return None
            return {"print": {"sequence_id": seq, "command": "gcode_line", "param": f"M104 S{c}\n"}}
        if action == "bed_temp":
            c = _int(extra.get("celsius") or extra.get("temp"))
            if c is None or c < 0 or c > 110:
                return None
            return {"print": {"sequence_id": seq, "command": "gcode_line", "param": f"M140 S{c}\n"}}
        if action == "chamber_temp":
            c = _int(extra.get("celsius") or extra.get("temp"))
            if c is None or c < 0 or c > 65:
                return None
            return {"print": {"sequence_id": seq, "command": "gcode_line", "param": f"M141 S{c}\n"}}
        if action == "fan":
            which = str(extra.get("which") or "part").lower()
            percent = _int(extra.get("percent") or extra.get("speed"))
            if percent is None or percent < 0 or percent > 100:
                return None
            pwm = int(round(percent * 255 / 100))
            # P=part (P0 or default), may vary by firmware; untested
            idx = {"part": "P1", "aux": "P2", "chamber": "P3", "exhaust": "P3"}.get(which, "P1")
            return {"print": {"sequence_id": seq, "command": "gcode_line", "param": f"M106 {idx} S{pwm}\n"}}
        if action == "home":
            return {"print": {"sequence_id": seq, "command": "gcode_line", "param": "G28\n"}}
        if action == "calibrate":
            return {"print": {"sequence_id": seq, "command": "calibration"}}
        if action == "extrude":
            mm = _num(extra.get("mm") or extra.get("distance"))
            if mm is None or abs(mm) > 50:
                return None
            return {"print": {"sequence_id": seq, "command": "gcode_line", "param": f"M83\nG1 E{mm} F300\n"}}
        if action == "move":
            # Relative jog; axis + mm, untested, confirm required
            axis = str(extra.get("axis") or "").upper()
            mm = _num(extra.get("mm") or extra.get("distance"))
            if axis not in {"X", "Y", "Z"} or mm is None or abs(mm) > 50:
                return None
            return {"print": {"sequence_id": seq, "command": "gcode_line", "param": f"G91\nG0 {axis}{mm} F1500\nG90\n"}}
        if action == "start":
            fname = str(extra.get("file") or extra.get("param") or "").strip()
            if not fname or "\n" in fname:
                return None
            return {"print": {"sequence_id": seq, "command": "gcode_file", "param": fname}}
        return None

    def list_files(self) -> dict:
        """Read-only FTPS listing. No uploads, no print start."""
        import ftplib

        port = int(self.secrets.get("ftps_port") or 990)
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        files: list[str] = []

        class ImplicitFTP_TLS(ftplib.FTP_TLS):
            def connect(self, host="", port=0, timeout=-999, source_address=None):
                if host:
                    self.host = host
                if port:
                    self.port = port
                if timeout != -999:
                    self.timeout = timeout
                self.sock = socket_create_connection((self.host, self.port), self.timeout)
                self.af = self.sock.family
                self.sock = ctx.wrap_socket(self.sock, server_hostname=self.host)
                self.file = self.sock.makefile("r", encoding=self.encoding)
                self.welcome = self.getresp()
                return self.welcome

        def socket_create_connection(addr, timeout):
            import socket
            return socket.create_connection(addr, timeout)

        try:
            ftp = ImplicitFTP_TLS()
            ftp.connect(self.host, port, timeout=8)
            ftp.login(self.secrets["mqtt_user"], self.secrets["access_code"])
            try:
                ftp.prot_p()
            except Exception:
                pass
            try:
                ftp.cwd("/")
            except Exception:
                pass
            ftp.retrlines("NLST", files.append)
            try:
                ftp.quit()
            except Exception:
                ftp.close()
            return {"ok": True, "files": files[:200], "count": len(files)}
        except Exception as e:
            return {"ok": False, "error": type(e).__name__ + ": " + str(e)[:160], "unsupported": True}


class Handler(BaseHTTPRequestHandler):
    client: BambuClient
    network_label: str

    def log_message(self, fmt, *args):
        # Do not write request lines that might ever include secrets.
        msg = fmt % args
        if "access" in msg.lower() or "password" in msg.lower():
            return
        sys_stderr_write = __import__("sys").stderr.write
        sys_stderr_write("%s - %s\n" % (self.address_string(), msg))

    def _send(self, code: int, obj, ctype="application/json"):
        if isinstance(obj, (dict, list)):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        elif isinstance(obj, bytes):
            body = obj
        else:
            body = str(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/health":
            m = self.client.meta()
            return self._send(200, {
                "ok": True,
                "connected": m["connected"],
                "serial_masked": m["serial_masked"],
                "last_update": m["last_update"],
                "tls_verified": m["tls_verified"],
                "error": m["error"],
            })
        if u.path == "/status":
            with self.client._lock:
                summary = summarize(self.client.state, self.client.meta())
            summary["network_label"] = self.network_label
            summary["host"] = self.network_label
            return self._send(200, summary)
        if u.path == "/files":
            return self._send(200, self.client.list_files())
        return self._send(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        u = urlparse(self.path)
        if u.path != "/command":
            return self._send(404, {"ok": False, "error": "not found"})
        length = int(self.headers.get("Content-Length") or 0)
        if length > 10000:
            return self._send(413, {"ok": False, "error": "too large"})
        raw = self.rfile.read(length) if length else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            return self._send(400, {"ok": False, "error": "invalid json"})
        action = str(body.get("action") or "").strip().lower().replace("-", "_")
        if action not in SAFE_ACTIONS and action not in DANGEROUS_ACTIONS:
            return self._send(400, {"ok": False, "error": "unsupported action"})
        if action in DANGEROUS_ACTIONS and body.get("confirm") is not True:
            return self._send(400, {
                "ok": False,
                "error": "this action can move, heat or change a print; confirm=true is required",
                "needs_confirm": True,
                "action": action,
            })
        result = self.client.request(action, body)
        result["needs_confirm"] = action in DANGEROUS_ACTIONS
        result["tested"] = False if action in DANGEROUS_ACTIONS else True
        return self._send(200 if result.get("ok") else 502, result)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=HOST_DEFAULT)
    ap.add_argument("--port", type=int, default=PORT_DEFAULT)
    ap.add_argument("--secrets", default=os.environ.get("JARVIS_BAMBU_SECRETS", SECRETS_DEFAULT))
    ap.add_argument("--ca", default=PRINTER_CA_DEFAULT)
    ap.add_argument("--network-label", default="home LAN")
    args = ap.parse_args()
    if args.host not in {"localhost", "localhost", "::1"}:
        raise SystemExit("refusing to bind off localhost")
    secrets = load_secrets(Path(args.secrets))
    client = BambuClient(secrets, Path(args.ca) if args.ca else None)
    Handler.client = client
    Handler.network_label = args.network_label
    client.start()
    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    print("bambu sidecar listening on %s:%s serial=%s" % (args.host, args.port, mask_serial(secrets["serial"])), flush=True)
    try:
        httpd.serve_forever()
    finally:
        client.stop()
        httpd.server_close()


if __name__ == "__main__":
    main()
