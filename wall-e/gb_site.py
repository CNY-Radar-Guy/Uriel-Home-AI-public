"""Site-local paths and network settings for Wall-E.

Public defaults are placeholders. Live values come from (first wins for each
key if already in the environment; otherwise the first file that defines it):

  * environment variables already set by systemd or the caller
  * $WALLY_CONFIG (a .json or .env file)
  * config.local.json / config.local.env / .env.local next to this file
  * $WALLY_HOST_HOME/grokbot/config.local.env  (if WALLY_HOST_HOME or HOME is set)
  * /etc/wally/local.env or /etc/wally/local.json

Importing this module calls apply(), which setdefaults the values into
os.environ so existing os.environ.get / E() reads pick them up.
"""
from __future__ import annotations

import json
import os
import socket
from pathlib import Path

_HERE = Path(__file__).resolve().parent

# Public placeholders only. Live machines override these via the files above.
PUBLIC_DEFAULTS = {
    "WALLY_HOST_HOME": os.path.expanduser("~"),
    "WALLY_CONT_HOME": "/home/user",
    "WALLY_CONT_USER": "user",
    "STREAM_BIND": "localhost",
    "INTERCOM_ALLOW": "localhost",
    "INTERCOM_BIND": "",
    "WEB_HOST": "localhost",
    "MAPVIEW_BIND": "localhost",
    "STOCK_MJPEG_URL": "http://localhost:8080/stream?topic=/ascamera/camera_publisher/rgb0/image",
    "ROSBRIDGE_URL": "ws://localhost:9090",
    "OLLAMA_BASE_URL": "http://localhost:11434/v1",
    "MAPVIEW_ROSBRIDGE": "ws://localhost:9090",
}

_JSON_TO_ENV = {
    "host_home": "WALLY_HOST_HOME",
    "container_home": "WALLY_CONT_HOME",
    "container_user": "WALLY_CONT_USER",
    "grokbot": "WALLY_GROKBOT",
    "shared_host": "WALLY_SHARED_HOST",
    "shared_container": "WALLY_SHARED_CONTAINER",
    "stream_bind": "STREAM_BIND",
    "intercom_allow": "INTERCOM_ALLOW",
    "intercom_bind": "INTERCOM_BIND",
    "web_host": "WEB_HOST",
    "mapview_bind": "MAPVIEW_BIND",
    "loopback_v4": "WALLY_LOOPBACK_V4",
    "stock_mjpeg_url": "STOCK_MJPEG_URL",
    "rosbridge_url": "ROSBRIDGE_URL",
    "ollama_base_url": "OLLAMA_BASE_URL",
    "mapview_rosbridge": "MAPVIEW_ROSBRIDGE",
    "health_file": "GB_HEALTH_FILE",
}


def ipv4_loopback():
    """IPv4 loopback address resolved at runtime so it is not hardcoded."""
    explicit = os.environ.get("WALLY_LOOPBACK_V4")
    if explicit:
        return explicit
    try:
        return socket.getaddrinfo("localhost", None, socket.AF_INET, socket.SOCK_STREAM)[0][4][0]
    except OSError:
        return "localhost"


def _parse_env_file(path: Path) -> dict:
    out = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[7:].strip()
        if "=" not in line:
            continue
        k, v = line.split("=", 1)
        out[k.strip()] = v.strip().strip("'\"")
    return out


def _parse_json_file(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    out = {}
    if not isinstance(data, dict):
        return out
    for k, v in data.items():
        if k.startswith("_") or v is None:
            continue
        envk = _JSON_TO_ENV.get(k, k)
        out[envk] = str(v)
    return out


def _candidate_files():
    files = []
    explicit = os.environ.get("WALLY_CONFIG")
    if explicit:
        files.append(Path(os.path.expanduser(explicit)))
    files.extend([
        _HERE / "config.local.json",
        _HERE / "config.local.env",
        _HERE / ".env.local",
    ])
    host = os.environ.get("WALLY_HOST_HOME") or os.environ.get("HOME")
    if host:
        files.append(Path(host) / "grokbot" / "config.local.env")
        files.append(Path(host) / "grokbot" / "config.local.json")
    files.extend([
        Path("/etc/wally/local.env"),
        Path("/etc/wally/local.json"),
    ])
    # unique, existing only
    seen = set()
    out = []
    for p in files:
        try:
            rp = p.resolve()
        except OSError:
            continue
        if rp in seen or not p.is_file():
            continue
        seen.add(rp)
        out.append(p)
    return out


def load_local():
    merged = {}
    for path in _candidate_files():
        try:
            if path.suffix == ".json":
                parsed = _parse_json_file(path)
            else:
                parsed = _parse_env_file(path)
        except Exception:
            continue
        for k, v in parsed.items():
            merged.setdefault(k, v)
    return merged


def apply():
    """Setdefault live values into os.environ. Existing env wins."""
    loaded = load_local()
    for k, v in loaded.items():
        os.environ.setdefault(k, v)
    # Derived paths, only if still unset
    host = os.environ.get("WALLY_HOST_HOME") or PUBLIC_DEFAULTS["WALLY_HOST_HOME"]
    cont = os.environ.get("WALLY_CONT_HOME") or PUBLIC_DEFAULTS["WALLY_CONT_HOME"]
    os.environ.setdefault("WALLY_HOST_HOME", host)
    os.environ.setdefault("WALLY_CONT_HOME", cont)
    os.environ.setdefault("WALLY_GROKBOT", os.path.join(host, "grokbot"))
    os.environ.setdefault("WALLY_SHARED_HOST", os.path.join(host, "docker", "tmp"))
    os.environ.setdefault("WALLY_SHARED_CONTAINER", os.path.join(cont, "shared"))
    os.environ.setdefault("GB_DIR", os.environ["WALLY_GROKBOT"])
    os.environ.setdefault("GB_DATA", os.path.join(os.environ["WALLY_GROKBOT"], "data"))
    os.environ.setdefault("GB_MODELS", os.path.join(os.environ["WALLY_GROKBOT"], "models"))
    os.environ.setdefault("GB_SHARED_ESTOP", os.path.join(os.environ["WALLY_SHARED_HOST"], "gb_safety", "ESTOP"))
    os.environ.setdefault("ROS_SHARED_HOST", os.environ["WALLY_SHARED_HOST"])
    os.environ.setdefault("ROS_SHARED_CONTAINER", os.environ["WALLY_SHARED_CONTAINER"])
    for k, v in PUBLIC_DEFAULTS.items():
        os.environ.setdefault(k, v)
    return loaded


apply()

HOST_HOME = os.environ["WALLY_HOST_HOME"]
CONT_HOME = os.environ["WALLY_CONT_HOME"]
CONT_USER = os.environ.get("WALLY_CONT_USER") or PUBLIC_DEFAULTS["WALLY_CONT_USER"]
GROKBOT = os.environ["WALLY_GROKBOT"]
SHARED_HOST = os.environ["WALLY_SHARED_HOST"]
SHARED_CONT = os.environ["WALLY_SHARED_CONTAINER"]
