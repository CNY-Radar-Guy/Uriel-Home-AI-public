"""One-shot follow-on vacuum after the current segment clean ends.

When armed, a scheduled task polls every 30-60 seconds. As soon as the current
job leaves segment cleaning (and is not merely paused), it starts a vacuum-only
clean of the queued live-matched rooms, then disarms itself.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

TOOL_DIR = Path(__file__).resolve().parent
STATE_PATH = TOOL_DIR / "state" / "follow_on.json"
LOCK_PATH = TOOL_DIR / "state" / "follow_on.lock"
LOCAL_LOG = TOOL_DIR / "logs" / "follow_on.log"
JARVIS_LOG = Path(__file__).resolve().parents[2] / "logs" / "roborock-follow-on.log"
TASK_NAME = "Uriel-Roborock-FollowOn"
TASK_SCRIPT = TOOL_DIR / "register-followon-task.ps1"
LOCK_STALE_S = 180

STILL_CLEANING_STATES = {
    "cleaning",
    "segment_cleaning",
    "zoned_cleaning",
    "spot_cleaning",
    "mopping",
    "segment_mopping",
}
PAUSED_STATES = {"paused"}
IN_CLEANING_ACTIVE = {1, "1", 2, "2", 3, "3"}


def now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def log(message: str, **extra: Any) -> None:
    suffix = ""
    if extra:
        suffix = " " + json.dumps(extra, default=str)
    line = f"{now_iso()} {message}{suffix}\n"
    for path in (LOCAL_LOG, JARVIS_LOG):
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a", encoding="utf-8") as fh:
                fh.write(line)
        except OSError:
            pass


def default_state() -> dict[str, Any]:
    return {
        "version": 1,
        "status": "disarmed",
        "mode": "vacuum",
        "trigger": "after_current_segment_clean",
        "requested": [],
        "rooms": [],
        "segments": [],
        "armed_at": None,
        "fired_at": None,
        "completed_at": None,
        "last_poll_at": None,
        "last_error": None,
        "last_result": None,
        "notes": [],
        "wait_for": "current Master bedroom segment clean to end",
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


class FileLock:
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
    # Numeric Roborock state codes we care about
    code = enum_code(value)
    mapping = {
        5: "cleaning",
        6: "returning_home",
        8: "charging",
        10: "paused",
        11: "spot_cleaning",
        15: "docking",
        17: "zoned_cleaning",
        18: "segment_cleaning",
        100: "charging_complete",
    }
    try:
        return mapping.get(int(code))
    except (TypeError, ValueError):
        return None


def normalize_room_name(value: str) -> str:
    s = re.sub(r"[.!?]+$", "", str(value or "").strip())
    s = re.sub(r"\s+", " ", s).strip().casefold()
    s = re.sub(r"^(the|a|an)\s+", "", s)
    return s


def exact_live_matches(queries: list[str], rooms: list[Any]) -> tuple[list[Any], list[str]]:
    """Map only when a live room name is a clear literal match. No fuzzy guessing."""
    by_name: dict[str, Any] = {}
    for room in rooms:
        name = getattr(room, "name", None)
        if isinstance(room, dict):
            name = room.get("name")
        key = normalize_room_name(str(name or ""))
        if key:
            by_name[key] = room
    matched: list[Any] = []
    unmatched: list[str] = []
    seen: set[int] = set()
    for query in queries:
        key = normalize_room_name(query)
        room = by_name.get(key)
        if room is None:
            unmatched.append(query)
            continue
        seg = getattr(room, "segment_id", None)
        if isinstance(room, dict):
            seg = room.get("segment_id")
        if seg in seen:
            continue
        seen.add(int(seg))
        matched.append(room)
    return matched, unmatched


def current_job_active(status: dict[str, Any]) -> tuple[bool, str]:
    state = enum_name(status.get("state")) or ""
    if state in PAUSED_STATES or enum_code(status.get("state")) in (10, "10"):
        return True, "current job is paused; waiting for it to finish (will not interrupt)"
    if state in STILL_CLEANING_STATES:
        return True, f"current job still running ({state})"
    in_cleaning = enum_code(status.get("in_cleaning"))
    if in_cleaning in IN_CLEANING_ACTIVE:
        return True, f"current job still running (in_cleaning={in_cleaning})"
    return False, "current segment clean has ended"


def follow_on_ready(status: dict[str, Any]) -> tuple[bool, str]:
    active, reason = current_job_active(status)
    if active:
        return False, reason
    return True, "current segment clean has ended; ready to start the follow-on vacuum"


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
