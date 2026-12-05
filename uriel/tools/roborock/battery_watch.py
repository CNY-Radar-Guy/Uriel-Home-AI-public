"""One-shot 75% dock mop watcher for the Roborock Qrevo L.

The Windows Scheduled Task runs `watch-poll` every two minutes. After a
successful start, the poller stays armed only long enough to confirm the
robot finished and returned to the dock (sending app_charge once if needed),
then fully disarms so it cannot fire again.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

TOOL_DIR = Path(__file__).resolve().parent
STATE_PATH = TOOL_DIR / "state" / "battery_watch.json"
LOCK_PATH = TOOL_DIR / "state" / "battery_watch.lock"
LOG_PATH = TOOL_DIR / "logs" / "battery_watch.log"
TASK_NAME = "Uriel-Roborock-BatteryWatch"
TASK_SCRIPT = TOOL_DIR / "register-watch-task.ps1"
DEFAULT_THRESHOLD = 75
RETURN_GRACE_S = 10 * 60  # wait this long after the job ends before sending dock
DOCK_FOLLOW_S = 3 * 60  # then one more window after app_charge before disarm
LOCK_STALE_S = 180

DOCKED_STATES = {"charging", "full", "off_peak_waiting", "dusting"}
BUSY_STATES = {
    "cleaning",
    "segment_cleaning",
    "zoned_cleaning",
    "mopping",
    "mapping",
    "returning_home",
    "docking",
    "going_to_target",
    "going_to_wash_the_mop",
    "washing_the_mop",
    "emptying_the_bin",
}


def now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def log(message: str, **extra: Any) -> None:
    LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
    stamp = now_iso()
    suffix = ""
    if extra:
        suffix = " " + json.dumps(extra, default=str)
    line = f"{stamp} {message}{suffix}\n"
    with LOG_PATH.open("a", encoding="utf-8") as fh:
        fh.write(line)


def default_state() -> dict[str, Any]:
    return {
        "version": 1,
        "status": "disarmed",
        "threshold": DEFAULT_THRESHOLD,
        "armed_at": None,
        "segments": [],
        "segments_source": None,
        "rooms": [],
        "fired_at": None,
        "job_ended_at": None,
        "dock_command_sent_at": None,
        "completed_at": None,
        "last_poll_at": None,
        "last_error": None,
        "notes": [],
        "last_result": None,
    }


def load_state() -> dict[str, Any]:
    if not STATE_PATH.is_file():
        return default_state()
    try:
        data = json.loads(STATE_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return default_state()
    out = default_state()
    out.update(data if isinstance(data, dict) else {})
    return out


def save_state(state: dict[str, Any]) -> None:
    STATE_PATH.parent.mkdir(parents=True, exist_ok=True)
    tmp = STATE_PATH.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(state, indent=2, default=str) + "\n", encoding="utf-8")
    tmp.replace(STATE_PATH)


def parse_iso(value: str | None) -> datetime | None:
    if not value:
        return None
    try:
        return datetime.fromisoformat(value)
    except ValueError:
        return None


def age_seconds(iso_value: str | None) -> float | None:
    ts = parse_iso(iso_value)
    if ts is None:
        return None
    now = datetime.now().astimezone()
    if ts.tzinfo is None:
        ts = ts.replace(tzinfo=now.tzinfo)
    return (now - ts).total_seconds()


class FileLock:
    """Best-effort exclusive lock so two polls cannot overlap."""

    def __init__(self, path: Path = LOCK_PATH):
        self.path = path
        self.fh = None

    def acquire(self) -> bool:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.is_file():
            try:
                age = datetime.now().timestamp() - self.path.stat().st_mtime
                if age > LOCK_STALE_S:
                    try:
                        self.path.unlink()
                    except OSError:
                        pass
            except OSError:
                pass
        try:
            self.fh = open(self.path, "a+", encoding="utf-8")
            if sys.platform == "win32":
                import msvcrt

                self.fh.seek(0)
                try:
                    msvcrt.locking(self.fh.fileno(), msvcrt.LK_NBLCK, 1)
                except OSError:
                    self.fh.close()
                    self.fh = None
                    return False
            else:
                import fcntl

                try:
                    fcntl.flock(self.fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                except OSError:
                    self.fh.close()
                    self.fh = None
                    return False
            self.fh.seek(0)
            self.fh.truncate()
            self.fh.write(str(os.getpid()))
            self.fh.flush()
            return True
        except OSError:
            if self.fh:
                try:
                    self.fh.close()
                except OSError:
                    pass
                self.fh = None
            return False

    def release(self) -> None:
        if not self.fh:
            return
        try:
            if sys.platform == "win32":
                import msvcrt

                self.fh.seek(0)
                try:
                    msvcrt.locking(self.fh.fileno(), msvcrt.LK_UNLCK, 1)
                except OSError:
                    pass
            else:
                import fcntl

                try:
                    fcntl.flock(self.fh.fileno(), fcntl.LOCK_UN)
                except OSError:
                    pass
        finally:
            try:
                self.fh.close()
            except OSError:
                pass
            self.fh = None


def enum_code(value: Any) -> Any:
    if value is None:
        return None
    if isinstance(value, dict):
        return value.get("code", value.get("name"))
    raw = getattr(value, "value", value)
    if hasattr(raw, "value") and not isinstance(raw, (int, str, bool)):
        raw = raw.value
    return raw


def enum_name(value: Any) -> str | None:
    if value is None:
        return None
    if isinstance(value, dict):
        name = value.get("name")
        return str(name).lower() if name is not None else None
    name = getattr(value, "name", None)
    if name is not None and not isinstance(value, (int, str)):
        return str(name).lower()
    if isinstance(value, str):
        return value.lower()
    return None


def is_docked(status: dict[str, Any]) -> bool:
    charge = enum_code(status.get("charge_status"))
    if charge in (1, "1"):
        return True
    dock = enum_name(status.get("dock_state")) or ""
    return dock in DOCKED_STATES


def is_exploring_or_mapping(status: dict[str, Any]) -> bool:
    if status.get("is_exploring") in (1, True, "1"):
        return True
    state = enum_name(status.get("state")) or ""
    return state in {"mapping", "is_exploring"}


def start_conditions_met(status: dict[str, Any], *, threshold: int = DEFAULT_THRESHOLD) -> tuple[bool, str]:
    """Pure trigger check used by the poller and unit tests."""
    battery = status.get("battery")
    try:
        battery_n = float(battery)
    except (TypeError, ValueError):
        return False, "battery reading is unavailable"
    if battery_n < threshold:
        return False, f"battery is {battery_n:g}% (need {threshold}% and docked)"
    if not is_docked(status):
        return False, "vacuum is not docked/charging"
    in_cleaning = enum_code(status.get("in_cleaning"))
    if in_cleaning not in (0, "0", None):
        return False, f"vacuum is already cleaning (in_cleaning={in_cleaning})"
    if is_exploring_or_mapping(status):
        return False, "vacuum is exploring or mapping"
    state = enum_name(status.get("state")) or ""
    if state in BUSY_STATES:
        return False, f"vacuum is busy ({state})"
    error = enum_code(status.get("error"))
    if error in (None, 0, "0"):
        pass
    else:
        return False, f"vacuum has an error ({error})"
    return True, f"battery {battery_n:g}% on dock, idle, no error"


def segments_from_clean_record(record: Any) -> list[int] | None:
    """Return segment ids from a last-clean record, or None if not a room job."""
    if record is None:
        return None
    data = {}
    if hasattr(record, "as_dict"):
        try:
            data = record.as_dict() or {}
        except Exception:
            data = {}
    elif isinstance(record, dict):
        data = record
    for key in (
        "segments",
        "segment_ids",
        "rooms",
        "room_ids",
        "cleaned_segments",
        "clean_segments",
        "segmentid",
    ):
        val = data.get(key) if data else getattr(record, key, None)
        if not val:
            continue
        if isinstance(val, (int, str)) and str(val).isdigit():
            return [int(val)]
        ids: list[int] = []
        for item in val if isinstance(val, list) else []:
            if isinstance(item, dict):
                n = item.get("id", item.get("segment_id", item.get("segment")))
            else:
                n = item
            try:
                ids.append(int(n))
            except (TypeError, ValueError):
                continue
        if ids:
            return ids
    return None


def task_command(action: str) -> dict[str, Any]:
    if not TASK_SCRIPT.is_file():
        return {"ok": False, "reason": f"Missing {TASK_SCRIPT}"}
    try:
        proc = subprocess.run(
            [
                "powershell",
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-File",
                str(TASK_SCRIPT),
                action,
            ],
            capture_output=True,
            text=True,
            timeout=60,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "reason": str(exc)}
    out = (proc.stdout or "").strip()
    parsed: Any = None
    if out:
        try:
            parsed = json.loads(out.splitlines()[-1])
        except json.JSONDecodeError:
            parsed = {"raw": out}
    return {
        "ok": proc.returncode == 0,
        "exit_code": proc.returncode,
        "result": parsed,
        "stderr": (proc.stderr or "").strip() or None,
    }


def task_status() -> dict[str, Any]:
    return task_command("status")


def ensure_task_installed() -> dict[str, Any]:
    current = task_command("status")
    result = current.get("result") or {}
    if current.get("ok") and result.get("exists"):
        return current
    return task_command("install")


def enable_task() -> dict[str, Any]:
    installed = ensure_task_installed()
    if not installed.get("ok"):
        return installed
    return task_command("enable")


def disable_task() -> dict[str, Any]:
    return task_command("disable")
