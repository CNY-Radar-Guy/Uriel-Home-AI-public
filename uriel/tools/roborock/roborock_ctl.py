#!/usr/bin/env python3
"""Standalone Roborock CLI for later Uriel wiring.

Talks to a Roborock vacuum with the official python-roborock library
(pip package name: python-roborock). After a one-time cloud login that
fetches the device list, local key, and room names, commands are sent
preferentially over local TCP port 58867.

All command output is a single JSON object on stdout so a voice
assistant can parse it later. Prompts and progress go to stderr.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import re
import socket
import subprocess
import sys
from dataclasses import dataclass
from difflib import SequenceMatcher
from pathlib import Path
from typing import Any, Iterable

SCRIPT_DIR = Path(__file__).resolve().parent
CREDENTIALS_PATH = SCRIPT_DIR / "credentials.json"
CACHE_PATH = SCRIPT_DIR / "cache" / "roborock-cache-data.pkl"

# Hostname prefix observed on this LAN: roborock-vacuum-a168
# John's account reports device name "Roborock QX Revo Plus" and product "Roborock Qrevo L".
KNOWN_MODELS = {
    "a168": "Roborock Qrevo L",
}

FILLER_WORDS = {"the", "a", "an", "room", "floor", "area"}
EXIT_OK = 0
EXIT_USAGE = 2
EXIT_ERROR = 1


# ---------------------------------------------------------------------------
# JSON output
# ---------------------------------------------------------------------------

def emit(payload: dict[str, Any], *, ok: bool = True, exit_code: int | None = None) -> int:
    body = {"ok": ok, **payload}
    sys.stdout.write(json.dumps(body, indent=2, default=_json_default) + "\n")
    sys.stdout.flush()
    return EXIT_OK if ok else (EXIT_ERROR if exit_code is None else exit_code)


def emit_error(message: str, **extra: Any) -> int:
    return emit({"error": message, **extra}, ok=False)


def _json_default(value: Any) -> Any:
    if isinstance(value, Path):
        return str(value)
    return str(value)


def eprint(*args: Any) -> None:
    print(*args, file=sys.stderr)


# ---------------------------------------------------------------------------
# Room name matching
# ---------------------------------------------------------------------------

def normalize_room_name(name: str) -> str:
    """Lowercase, strip punctuation, and drop filler words like 'the'/'room'."""
    text = name.casefold().strip()
    text = re.sub(r"[^a-z0-9\s]+", " ", text)
    text = re.sub(r"\s+", " ", text).strip()
    parts = [p for p in text.split() if p not in FILLER_WORDS]
    return " ".join(parts) if parts else text


def split_room_queries(raw: str) -> list[str]:
    """Split a user phrase into one or more room queries.

    Accepts commas or the word 'and' as separators, but keeps names like
    'living room' intact.
    """
    chunks = re.split(r"\s*,\s*|\s+and\s+", raw.strip(), flags=re.IGNORECASE)
    return [c.strip() for c in chunks if c.strip()]


@dataclass(frozen=True)
class RoomInfo:
    segment_id: int
    name: str
    iot_id: str | None = None

    def as_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {"name": self.name, "segment_id": self.segment_id}
        if self.iot_id:
            data["iot_id"] = self.iot_id
        return data


@dataclass
class RoomMatchResult:
    matched: list[RoomInfo]
    unknown: list[str]
    ambiguous: dict[str, list[RoomInfo]]

    @property
    def ok(self) -> bool:
        return not self.unknown and not self.ambiguous and bool(self.matched)


def match_rooms(queries: Iterable[str], rooms: list[RoomInfo], cutoff: float = 0.72) -> RoomMatchResult:
    """Map user room names to vacuum segment IDs with fuzzy matching."""
    matched: list[RoomInfo] = []
    seen_ids: set[int] = set()
    unknown: list[str] = []
    ambiguous: dict[str, list[RoomInfo]] = {}

    by_id = {r.segment_id: r for r in rooms}

    for query in queries:
        raw = query.strip()
        if not raw:
            continue
        if raw.isdigit() and int(raw) in by_id:
            room = by_id[int(raw)]
            if room.segment_id not in seen_ids:
                matched.append(room)
                seen_ids.add(room.segment_id)
            continue

        found = _match_one_room(raw, rooms, cutoff)
        if len(found) == 1:
            room = found[0]
            if room.segment_id not in seen_ids:
                matched.append(room)
                seen_ids.add(room.segment_id)
        elif len(found) > 1:
            ambiguous[raw] = found
        else:
            unknown.append(raw)

    return RoomMatchResult(matched=matched, unknown=unknown, ambiguous=ambiguous)


def _match_one_room(query: str, rooms: list[RoomInfo], cutoff: float) -> list[RoomInfo]:
    norm = normalize_room_name(query)
    if not norm:
        return []

    exact = [r for r in rooms if normalize_room_name(r.name) == norm]
    if exact:
        return exact

    # Unique prefix or containment, preferring the shortest name.
    contained = [
        r
        for r in rooms
        if norm in normalize_room_name(r.name) or normalize_room_name(r.name) in norm
    ]
    if len(contained) == 1:
        return contained
    if len({normalize_room_name(r.name) for r in contained}) == 1 and contained:
        return [contained[0]]

    scored: list[tuple[float, RoomInfo]] = []
    for room in rooms:
        room_norm = normalize_room_name(room.name)
        score = SequenceMatcher(None, norm, room_norm).ratio()
        # Reward token overlap (living ~ living room)
        q_tokens = set(norm.split())
        r_tokens = set(room_norm.split())
        if q_tokens and q_tokens <= r_tokens:
            score = max(score, 0.92)
        elif q_tokens and r_tokens and q_tokens & r_tokens:
            overlap = len(q_tokens & r_tokens) / len(q_tokens | r_tokens)
            score = max(score, overlap)
        scored.append((score, room))

    scored.sort(key=lambda item: item[0], reverse=True)
    if not scored:
        return []
    best_score = scored[0][0]
    if best_score < cutoff:
        return []
    top = [room for score, room in scored if score >= max(cutoff, best_score - 0.05)]
    if len(top) > 1 and best_score < 0.92:
        return top
    if len(top) == 1:
        return top
    # Several equally close names: treat as ambiguous unless one is clearly better
    if scored[0][0] - scored[1][0] >= 0.08:
        return [scored[0][1]]
    return top


# ---------------------------------------------------------------------------
# Credentials
# ---------------------------------------------------------------------------

def _restrict_file_acl(path: Path) -> None:
    """Limit credentials.json to the current user."""
    try:
        if os.name == "nt":
            user = os.environ.get("USERNAME") or os.getlogin()
            subprocess.run(
                ["icacls", str(path), "/inheritance:r", "/grant:r", f"{user}:(R,W)"],
                check=False,
                capture_output=True,
                text=True,
            )
        else:
            os.chmod(path, 0o600)
    except OSError:
        pass


def load_credentials(path: Path = CREDENTIALS_PATH) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def save_credentials(username: str, user_data: Any, base_url: str | None, path: Path = CREDENTIALS_PATH) -> None:
    payload = {
        "username": username,
        "base_url": base_url,
        "user_data": user_data.as_dict() if hasattr(user_data, "as_dict") else user_data,
    }
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    _restrict_file_acl(path)


def user_params_from_credentials(data: dict[str, Any]):
    from roborock.data import UserData
    from roborock.devices.device_manager import UserParams

    return UserParams(
        username=data["username"],
        user_data=UserData.from_dict(data["user_data"]),
        base_url=data.get("base_url"),
    )


NETWORK_HINT_PATH = CACHE_PATH.parent / "network_hint.json"
# Last known LAN address for the household Qrevo L; no secrets.
_DEFAULT_NETWORK_HINT = {
    "duid": os.environ.get("ROBOROCK_DUID", ""),
    "ip": os.environ.get("ROBOROCK_IP", ""),
    "ssid": os.environ.get("ROBOROCK_SSID", ""),
    "mac": os.environ.get("ROBOROCK_MAC", ""),
}


def load_network_hint() -> dict[str, str]:
    hint = dict(_DEFAULT_NETWORK_HINT)
    if NETWORK_HINT_PATH.is_file():
        try:
            data = json.loads(NETWORK_HINT_PATH.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                for key in ("duid", "ip", "ssid", "mac"):
                    if data.get(key):
                        hint[key] = str(data[key])
        except (OSError, json.JSONDecodeError):
            pass
    return hint


def save_network_hint(*, duid: str | None, ip: str | None, ssid: str | None = None, mac: str | None = None) -> None:
    if not ip:
        return
    hint = load_network_hint()
    if duid:
        hint["duid"] = duid
    hint["ip"] = ip
    if ssid:
        hint["ssid"] = ssid
    if mac:
        hint["mac"] = mac
    NETWORK_HINT_PATH.parent.mkdir(parents=True, exist_ok=True)
    NETWORK_HINT_PATH.write_text(json.dumps(hint, indent=2) + chr(10), encoding="utf-8")


async def seed_cached_network_info(cache: Any) -> dict[str, str] | None:
    """Seed the device cache with a known LAN IP so local TCP 58867 can be used
    without asking the cloud MQTT broker for GET_NETWORK_INFO first.
    """
    from roborock.data import NetworkInfo
    from roborock.devices.cache import DeviceCacheData

    hint = load_network_hint()
    ip = hint.get("ip")
    duid = hint.get("duid")
    if not ip or not duid:
        return None
    data = await cache.get()
    info = data.device_info.get(duid) or DeviceCacheData()
    existing = getattr(info, "network_info", None)
    if existing is not None and getattr(existing, "ip", None) == ip:
        return hint
    net = NetworkInfo(ip=ip, ssid=hint.get("ssid") or None, mac=hint.get("mac") or None)
    info.network_info = net
    data.device_info[duid] = info
    data.network_info[duid] = net
    await cache.set(data)
    return hint


# ---------------------------------------------------------------------------
# Device helpers
# ---------------------------------------------------------------------------

def product_label(model: str | None, product_name: str | None = None) -> str | None:
    if product_name:
        return product_name
    if not model:
        return None
    short = model.split(".")[-1]
    if short in KNOWN_MODELS:
        return KNOWN_MODELS[short]
    # roborock-vacuum-a168 style hostnames
    if short.startswith("vacuum-"):
        code = short.split("-", 1)[1]
        return KNOWN_MODELS.get(code)
    return None


def format_enum(value: Any) -> Any:
    if value is None:
        return None
    name = getattr(value, "name", None)
    raw = getattr(value, "value", value)
    if name and not isinstance(value, (str, int)):
        return {"name": str(name).lower(), "code": raw if isinstance(raw, (int, str)) else str(raw)}
    if hasattr(value, "name") and hasattr(value, "code"):
        return {"name": str(value.name).lower() if not isinstance(value.name, str) else value.name, "code": value.code}
    return raw if isinstance(raw, (int, str, float, bool)) else str(value)


def pick_device(devices: list[Any], want: str | None) -> Any:
    vacuums = [
        d
        for d in devices
        if getattr(d, "v1_properties", None) or getattr(d, "b01_q10_properties", None) or getattr(d, "b01_q7_properties", None)
    ]
    pool = vacuums or list(devices)
    if not pool:
        return None
    if want:
        key = want.casefold()
        matches = [
            d
            for d in pool
            if key in (d.name or "").casefold()
            or key == (d.duid or "").casefold()
            or key in (getattr(d.product, "model", "") or "").casefold()
        ]
        if len(matches) == 1:
            return matches[0]
        if not matches:
            raise ValueError(f"No device matched {want!r}")
        raise ValueError("Device name is ambiguous: " + ", ".join(d.name for d in matches))
    if len(pool) == 1:
        return pool[0]
    raise ValueError(
        "Multiple devices found; pass --device with one of: "
        + ", ".join(f"{d.name} ({d.duid})" for d in pool)
    )


async def open_manager(prefer_cache: bool = True):
    creds = load_credentials()
    if not creds:
        return None, None

    from roborock.devices.device_manager import create_device_manager
    from roborock.devices.file_cache import FileCache
    CACHE_PATH.parent.mkdir(parents=True, exist_ok=True)
    cache = FileCache(CACHE_PATH)
    params = user_params_from_credentials(creds)
    try:
        await seed_cached_network_info(cache)
        manager = await create_device_manager(params, cache=cache, prefer_cache=prefer_cache)
    except Exception:
        # A truncated pickle from a failed Windows flush should not block the CLI.
        try:
            if CACHE_PATH.is_file():
                CACHE_PATH.unlink()
        except OSError:
            pass
        cache = FileCache(CACHE_PATH)
        await seed_cached_network_info(cache)
        manager = await create_device_manager(params, cache=cache, prefer_cache=False)
    return manager, cache


async def refresh_v1_status(device: Any) -> None:
    props = device.v1_properties
    if not props:
        return
    if hasattr(props, "discover_features"):
        try:
            await props.discover_features()
        except Exception:  # noqa: BLE001
            pass
    await props.status.refresh()



def room_display_name(room: Any) -> tuple[int | None, str, str | None]:
    """Normalize a room object from RoomsTrait, HomeTrait, or the multi-map list."""
    segment = getattr(room, "segment_id", None)
    if segment is None:
        segment = getattr(room, "id", None)
    iot = getattr(room, "iot_id", None) or getattr(room, "iot_name_id", None)
    iot_s = str(iot) if iot not in (None, "", "-1", -1) else None
    # Unnamed segments sometimes carry a leftover raw_name (e.g. "Bedroom") with iot_id -1.
    # Only trust a name when it is linked to a real account/map room id.
    if iot_s is None:
        name = f"Room {segment}" if segment is not None else "Room"
        return (int(segment) if segment is not None else None, name, None)
    name = getattr(room, "name", None) or getattr(room, "iot_name", None) or getattr(room, "raw_name", None)
    name = str(name).strip() if name else ""
    if not name or name.casefold() in {"room", "unknown", "none"}:
        name = f"Room {segment}" if segment is not None else "Room"
    return (int(segment) if segment is not None else None, name, iot_s)


class LiveRoomFetchError(RuntimeError):
    """Raised when a live vacuum/account room fetch fails. Do not use stale names."""


async def fetch_live_account_names(manager: Any) -> dict[str, str]:
    """Fetch room names from the Roborock account right now. Empty is OK; errors are not."""
    web = getattr(manager, "_web_api", None)
    if web is None or not hasattr(web, "get_rooms"):
        raise LiveRoomFetchError("No Roborock account API client is available to fetch live room names.")
    try:
        rooms = await web.get_rooms()
    except Exception as exc:  # noqa: BLE001
        raise LiveRoomFetchError(f"Could not fetch live room names from the Roborock account: {exc}") from exc
    names: dict[str, str] = {}
    for room in rooms or []:
        iot = getattr(room, "iot_id", None)
        if iot in (None, "", "-1", -1):
            iot = getattr(room, "id", None)
        name = getattr(room, "name", None)
        if iot not in (None, "", "-1", -1) and name:
            names[str(iot)] = str(name).strip()
    return names


# load_rooms is replaced in place by the patcher


async def load_rooms(device: Any, manager: Any = None, *, live: bool = True) -> tuple[list[RoomInfo], dict[str, Any]]:
    """Return rooms from a LIVE vacuum map plus account names.

    Never uses a local/cached name list. Credentials and network info may still
    be cached. If the live fetch fails, raises LiveRoomFetchError.
    """
    meta: dict[str, Any] = {"live": live}
    rooms: list[RoomInfo] = []

    if device.v1_properties:
        if live and manager is None:
            raise LiveRoomFetchError("Live room fetch requires an active device session.")
        props = device.v1_properties
        await refresh_v1_status(device)

        account_names: dict[str, str] = {}
        if live:
            account_names = await fetch_live_account_names(manager)
            meta["account_names_live"] = True
            meta["account_named_count"] = len(account_names)

        try:
            await props.maps.refresh()
        except Exception as exc:  # noqa: BLE001
            # MapsTrait is cloud-MQTT only. If the rriot session is unauthorized
            # (MQTT 135), fall through to local GET_ROOM_MAPPING / home traits.
            meta["maps_refresh_error"] = str(exc)
            err_l = str(exc).lower()
            mqtt_unauth = "135" in str(exc) or "not authorized" in err_l or "unauthorized" in err_l
            if live and not mqtt_unauth:
                raise LiveRoomFetchError(f"Could not fetch the live room map from the vacuum: {exc}") from exc

        try:
            await props.rooms.refresh()
        except Exception as exc:  # noqa: BLE001
            meta["rooms_refresh_error"] = str(exc)

        map_info = getattr(props.maps, "current_map_info", None)
        meta["map"] = {
            "map_flag": getattr(props.maps, "current_map", None),
            "name": getattr(map_info, "name", None) if map_info is not None else None,
        }

        # Union every live source so unnamed map segments are not dropped.
        # Room mapping usually has names; the current map list can include extra segments.
        try:
            await props.home.refresh()
        except Exception as exc:  # noqa: BLE001
            meta["home_refresh_error"] = str(exc)

        mapping_rooms = list(getattr(props.rooms, "rooms", None) or [])
        map_rooms = list(getattr(map_info, "rooms", None) or []) if map_info is not None else []
        home_rooms = list(getattr(props.home, "current_rooms", None) or [])
        sources_used = []
        if mapping_rooms:
            sources_used.append("room_mapping_live")
        if map_rooms:
            sources_used.append("multi_maps_list_live")
        if home_rooms:
            sources_used.append("home_live")
        meta["rooms_source"] = "+".join(sources_used) or "none"

        combined = mapping_rooms + map_rooms + home_rooms
        if live and not combined:
            raise LiveRoomFetchError("Live room fetch returned no rooms from the vacuum or the Roborock account.")

        by_seg: dict[int, RoomInfo] = {}
        for room in combined:
            segment, name, iot = room_display_name(room)
            if segment is None:
                continue
            if iot and iot in account_names:
                name = account_names[iot]
            incoming = RoomInfo(segment_id=segment, name=name, iot_id=iot)
            existing = by_seg.get(segment)
            if existing is None or (incoming.iot_id and not existing.iot_id):
                by_seg[segment] = incoming
        rooms = [by_seg[k] for k in sorted(by_seg)]
        used_iot = {r.iot_id for r in rooms if r.iot_id}
        leftover = {iot: n for iot, n in account_names.items() if iot not in used_iot}
        if leftover:
            meta["account_names_not_on_map"] = leftover
        if rooms and all(r.name.lower().startswith("room ") and r.name[5:].isdigit() for r in rooms):
            meta["unnamed_rooms"] = (
                "Live data from the vacuum and the Roborock account has no custom room names yet. "
                "Segments are listed as Room 1, Room 2, and so on. Name them in the Roborock app "
                "(for example Living Room) so spoken phrases can be routed."
            )
        return rooms, meta

    q10 = getattr(device, "b01_q10_properties", None)
    if q10 is not None:
        meta["protocol"] = "b01_q10"
        # Room list lives on the parsed map when available.
        vacuum = getattr(q10, "vacuum", None)
        map_trait = getattr(q10, "map", None) or getattr(vacuum, "map", None)
        if map_trait is not None and hasattr(map_trait, "refresh"):
            try:
                await map_trait.refresh()
            except Exception as exc:  # noqa: BLE001
                if live:
                    raise LiveRoomFetchError(f"Could not fetch the live room map from the vacuum: {exc}") from exc
                meta["map_refresh_error"] = str(exc)
        raw_rooms = getattr(map_trait, "rooms", None) or []
        if live and not raw_rooms:
            raise LiveRoomFetchError("Live room fetch returned no rooms from the vacuum.")
        for room in raw_rooms:
            segment = getattr(room, "id", None)
            if segment is None:
                segment = getattr(room, "segment_id", None)
            name = getattr(room, "name", None) or f"Room {segment}"
            if segment is not None:
                rooms.append(RoomInfo(segment_id=int(segment), name=str(name)))
        return rooms, meta

    return rooms, meta


def device_summary(device: Any, extra: dict[str, Any] | None = None) -> dict[str, Any]:
    product = getattr(device, "product", None)
    model = getattr(product, "model", None)
    name = getattr(product, "name", None)
    info: dict[str, Any] = {
        "name": device.name,
        "duid": device.duid,
        "model": model,
        "product": product_label(model, name),
        "online": getattr(getattr(device, "device_info", None), "online", None),
        "is_connected": getattr(device, "is_connected", None),
        "is_local_connected": getattr(device, "is_local_connected", None),
    }
    if device.v1_properties:
        info["protocol"] = "v1"
    elif getattr(device, "b01_q10_properties", None):
        info["protocol"] = "b01_q10"
    elif getattr(device, "b01_q7_properties", None):
        info["protocol"] = "b01_q7"
    if extra:
        info.update(extra)
    return info


def status_payload(device: Any) -> dict[str, Any]:
    data: dict[str, Any] = {}
    props = device.v1_properties
    if not props:
        return data
    status = props.status
    state = getattr(status, "state", None)
    data["state"] = format_enum(state)
    data["battery"] = status.battery
    data["error"] = format_enum(getattr(status, "error_code", None))
    data["cleaning_mode"] = getattr(status, "current_cleaning_mode_name", None)
    data["fan"] = getattr(status, "fan_speed_name", None) or format_enum(getattr(status, "fan_power", None))
    data["water"] = getattr(status, "water_mode_name", None) or format_enum(getattr(status, "water_box_mode", None))
    data["mop_route"] = getattr(status, "mop_route_name", None) or format_enum(getattr(status, "mop_mode", None))
    data["in_cleaning"] = format_enum(getattr(status, "in_cleaning", None))
    data["is_exploring"] = getattr(status, "is_exploring", None)
    data["charge_status"] = format_enum(getattr(status, "charge_status", None))
    dock = getattr(status, "dock_state", None)
    if dock is not None:
        data["dock_state"] = dock.value if hasattr(dock, "value") else str(dock)
    net = props.network_info
    ip = getattr(net, "ip", None) or None
    if ip:
        data["ip"] = ip
        data["wifi"] = {
            "ssid": getattr(net, "ssid", None) or None,
            "rssi": getattr(net, "rssi", None),
            "mac": getattr(net, "mac", None) or None,
        }
    return data


async def apply_cleaning_mode(device: Any, mode: str) -> dict[str, Any]:
    """Set vacuum / mop / vac_and_mop via the library's high-level API."""
    from roborock.devices.traits.v1.status import CleaningMode

    result: dict[str, Any] = {"requested": mode}
    props = device.v1_properties
    if not props:
        result["applied"] = False
        result["reason"] = "Cleaning-mode API is only implemented for V1 vacuums"
        return result

    await refresh_v1_status(device)
    try:
        requested = CleaningMode(mode)
    except ValueError:
        result["applied"] = False
        result["reason"] = f"Unknown cleaning mode {mode!r}"
        return result

    options = []
    try:
        raw_opts = props.status.cleaning_mode_options
        options = list(raw_opts() if callable(raw_opts) else raw_opts)
    except Exception as exc:  # noqa: BLE001
        result["options_error"] = str(exc)

    result["supported"] = [opt.value for opt in options]
    if options and requested not in options:
        # 'wash the floor' should still mop if mop-only is unavailable.
        if requested is CleaningMode.MOP and CleaningMode.VAC_AND_MOP in options:
            requested = CleaningMode.VAC_AND_MOP
            result["fallback"] = requested.value
        else:
            result["applied"] = False
            result["reason"] = f"This model does not support cleaning mode {mode!r}"
            return result

    await props.status.set_cleaning_mode(requested)
    result["applied"] = True
    result["mode"] = requested.value
    return result


async def start_segment_clean(device: Any, segment_ids: list[int], repeat: int) -> Any:
    if device.v1_properties:
        rooms = device.v1_properties.rooms
        if repeat <= 1:
            return await rooms.clean_segments(segment_ids)
        from roborock.roborock_typing import RoborockCommand

        return await device.v1_properties.command.send(
            RoborockCommand.APP_SEGMENT_CLEAN,
            params=[{"segments": segment_ids, "repeat": repeat}],
        )

    q10 = getattr(device, "b01_q10_properties", None)
    if q10 is not None and getattr(q10, "vacuum", None) is not None:
        return await q10.vacuum.clean_segments(segment_ids)

    raise RuntimeError("This device does not expose a room/segment-clean command")


async def start_remap(device: Any) -> Any:
    if device.v1_properties:
        from roborock.roborock_typing import RoborockCommand

        return await device.v1_properties.command.send(RoborockCommand.APP_START_BUILD_MAP)
    raise RuntimeError("Remap (app_start_build_map) is only implemented for V1 vacuums")


async def send_simple(device: Any, command_name: str) -> Any:
    from roborock.roborock_typing import RoborockCommand

    if not device.v1_properties:
        raise RuntimeError(f"{command_name} is only implemented for V1 vacuums")
    command = RoborockCommand[command_name]
    return await device.v1_properties.command.send(command)


# begin jarvis-roborock-20261128
def _jsonish(obj: Any) -> Any:
    if obj is None or isinstance(obj, (str, int, float, bool)):
        return obj
    if isinstance(obj, dict):
        return {str(k): _jsonish(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [_jsonish(v) for v in obj]
    if hasattr(obj, "as_dict"):
        try:
            return _jsonish(obj.as_dict())
        except Exception:  # noqa: BLE001
            pass
    if hasattr(obj, "value") and not isinstance(obj, (str, bytes)):
        try:
            return obj.value
        except Exception:  # noqa: BLE001
            pass
    if hasattr(obj, "__dict__"):
        return {k: _jsonish(v) for k, v in vars(obj).items() if not k.startswith("_")}
    return str(obj)


def _option_mapping(mapping_or_fn: Any) -> dict[str, Any]:
    raw = mapping_or_fn() if callable(mapping_or_fn) else mapping_or_fn
    if not raw:
        return {}
    return {str(k): (v.value if hasattr(v, "value") else v) for k, v in dict(raw).items()}


def _option_values(options_or_fn: Any) -> list[str]:
    raw = options_or_fn() if callable(options_or_fn) else options_or_fn
    out: list[str] = []
    for item in raw or []:
        val = getattr(item, "value", None) or getattr(item, "name", None) or getattr(item, "display_name", None)
        if val is None:
            val = item
        out.append(str(val))
    return out


def resolve_mode_code(mapping: dict[str, Any], value: str) -> int | None:
    text = str(value or "").strip()
    if not text:
        return None
    if text.isdigit():
        key = str(int(text))
        if key in mapping:
            return int(key)
        return int(text)
    needle = text.lower().replace("-", "_").replace(" ", "_")
    for code, name in mapping.items():
        if str(name).lower().replace("-", "_").replace(" ", "_") == needle:
            return int(code)
    return None


async def send_command(device: Any, command_name: str, params: Any = None) -> Any:
    from roborock.roborock_typing import RoborockCommand

    if not device.v1_properties:
        raise RuntimeError(f"{command_name} is only implemented for V1 vacuums")
    command = RoborockCommand[command_name]
    if params is None:
        return await device.v1_properties.command.send(command)
    return await device.v1_properties.command.send(command, params=params)


async def _safe_read(label: str, coro) -> dict[str, Any]:
    try:
        return {"ok": True, "data": _jsonish(await coro)}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": str(exc), "label": label}


async def collect_app_features(device: Any, manager: Any = None) -> dict[str, Any]:
    """Read-only snapshot of app-like settings, routines, rooms, and dock extras."""
    props = device.v1_properties
    out: dict[str, Any] = {
        "routines": [],
        "rooms": [],
        "options": {},
        "dnd": None,
        "child_lock": None,
        "carpet": None,
        "mop_dryer": None,
        "dust": None,
        "wash_towel": None,
        "smart_wash": None,
        "off_peak": None,
        "led": None,
        "timers": [],
        "consumables": None,
        "unsupported": [
            {"feature": "Create, edit, or delete routines", "reason": "unsupported (app only)"},
            {"feature": "Draw zones, no-go lines, or hidden areas", "reason": "unsupported (app only)"},
            {"feature": "Temp Cleaning / Temp Skip", "reason": "unsupported (app only)"},
            {"feature": "SmartPlan auto-plan", "reason": "unsupported (app only)"},
            {"feature": "Create or edit scheduled cleans", "reason": "unsupported (app only)"},
            {"feature": "Per-room customize clean modes", "reason": "unsupported (app only)"},
            {"feature": "30-level custom water-flow slider", "reason": "unsupported (app only)"},
            {"feature": "Change off-peak charging hours", "reason": "unsupported (app only)"},
            {"feature": "Change dock LED / volume / wash interval defaults", "reason": "unsupported (app only)"},
        ],
        "warnings": [],
    }
    if not props:
        out["warnings"].append("Not a V1 vacuum; app-feature reads are unavailable.")
        return out

    status = props.status
    out["options"] = {
        "cleaning_mode": _option_values(getattr(status, "cleaning_mode_options", [])),
        "fan": _option_mapping(getattr(status, "fan_speed_mapping", {})),
        "water": _option_mapping(getattr(status, "water_mode_mapping", {})),
        "mop_route": _option_mapping(getattr(status, "mop_route_mapping", {})),
    }

    if getattr(props, "routines", None):
        got = await _safe_read("routines", props.routines.get_routines())
        if got.get("ok"):
            routines = []
            for item in got.get("data") or []:
                if isinstance(item, dict):
                    rid = item.get("id")
                    name = str(item.get("name") or f"Routine {rid}").replace("\xa0", " ")
                    routines.append({"id": rid, "name": name})
                else:
                    routines.append(_jsonish(item))
            out["routines"] = routines
        else:
            out["warnings"].append(f"routines: {got.get('error')}")

    try:
        rooms, meta = await load_rooms(device, manager, live=True)
        out["rooms"] = [r.as_dict() for r in rooms]
        out["rooms_meta"] = _jsonish(meta)
    except Exception as exc:  # noqa: BLE001
        out["warnings"].append(f"rooms: {exc}")

    async def refresh_trait(attr_names: tuple[str, ...]) -> Any:
        trait = None
        for name in attr_names:
            trait = getattr(props, name, None)
            if trait is not None:
                break
        if trait is None:
            return None
        if hasattr(trait, "refresh"):
            await trait.refresh()
        return trait

    try:
        dnd = await refresh_trait(("dnd", "do_not_disturb"))
        if dnd is not None:
            start_h = getattr(dnd, "start_hour", None)
            start_m = getattr(dnd, "start_minute", None)
            end_h = getattr(dnd, "end_hour", None)
            end_m = getattr(dnd, "end_minute", None)
            enabled = getattr(dnd, "enabled", None)
            out["dnd"] = {
                "enabled": bool(enabled == 1 or enabled is True),
                "start": None if start_h is None else f"{int(start_h):02d}:{int(start_m or 0):02d}",
                "end": None if end_h is None else f"{int(end_h):02d}:{int(end_m or 0):02d}",
                "raw": _jsonish(dnd),
            }
        else:
            got = await _safe_read("GET_DND_TIMER", send_command(device, "GET_DND_TIMER"))
            data = got.get("data")
            row = data[0] if isinstance(data, list) and data else data
            if isinstance(row, dict):
                out["dnd"] = {
                    "enabled": bool(row.get("enabled") == 1 or row.get("enabled") is True),
                    "start": f"{int(row.get('start_hour', 0)):02d}:{int(row.get('start_minute', 0)):02d}",
                    "end": f"{int(row.get('end_hour', 0)):02d}:{int(row.get('end_minute', 0)):02d}",
                    "raw": row,
                }
            elif not got.get("ok"):
                out["warnings"].append(f"dnd: {got.get('error')}")
    except Exception as exc:  # noqa: BLE001
        out["warnings"].append(f"dnd: {exc}")

    try:
        lock = await refresh_trait(("child_lock",))
        if lock is not None:
            status_val = getattr(lock, "lock_status", None)
            out["child_lock"] = {
                "enabled": bool(status_val == 1 or getattr(lock, "is_on", False)),
                "raw": _jsonish(lock),
            }
        else:
            got = await _safe_read("GET_CHILD_LOCK_STATUS", send_command(device, "GET_CHILD_LOCK_STATUS"))
            data = got.get("data") or {}
            if isinstance(data, dict):
                val = data.get("lock_status", data.get("lockStatus", 0))
                out["child_lock"] = {"enabled": bool(val == 1), "raw": data}
    except Exception as exc:  # noqa: BLE001
        out["warnings"].append(f"child_lock: {exc}")

    for label, command_name, key in (
        ("GET_CARPET_MODE", "GET_CARPET_MODE", "carpet_mode"),
        ("GET_CARPET_CLEAN_MODE", "GET_CARPET_CLEAN_MODE", "carpet_clean_mode"),
        ("APP_GET_CARPET_DEEP_CLEAN_STATUS", "APP_GET_CARPET_DEEP_CLEAN_STATUS", "carpet_deep"),
    ):
        got = await _safe_read(label, send_command(device, command_name))
        if out["carpet"] is None:
            out["carpet"] = {}
        if got.get("ok"):
            data = got.get("data")
            if isinstance(data, list) and data:
                data = data[0]
            out["carpet"][key] = data
        else:
            out["warnings"].append(f"{label}: {got.get('error')}")
    if out.get("carpet"):
        mode = out["carpet"].get("carpet_mode") or {}
        if isinstance(mode, dict) and "enable" in mode:
            out["carpet"]["boost"] = bool(mode.get("enable") == 1)

    try:
        dryer = await refresh_trait(("mop_dryer",))
        if dryer is not None:
            out["mop_dryer"] = {
                "auto_dry": bool(getattr(dryer, "status", 0) == 1 or getattr(dryer, "is_on", False)),
                "raw": _jsonish(dryer),
            }
        else:
            got = await _safe_read("APP_GET_DRYER_SETTING", send_command(device, "APP_GET_DRYER_SETTING"))
            data = got.get("data") or {}
            if isinstance(data, dict):
                out["mop_dryer"] = {"auto_dry": bool(data.get("status") == 1), "raw": data}
    except Exception as exc:  # noqa: BLE001
        out["warnings"].append(f"mop_dryer: {exc}")

    try:
        dust = await refresh_trait(("dust_collection_mode",))
        got_sw = await _safe_read(
            "GET_DUST_COLLECTION_SWITCH_STATUS",
            send_command(device, "GET_DUST_COLLECTION_SWITCH_STATUS"),
        )
        switch = None
        if got_sw.get("ok") and isinstance(got_sw.get("data"), dict):
            switch = got_sw["data"].get("status")
        out["dust"] = {
            "mode": getattr(dust, "mode", None) if dust is not None else None,
            "auto_empty": None if switch is None else bool(switch == 1),
            "raw": _jsonish(dust) if dust is not None else got_sw.get("data"),
        }
    except Exception as exc:  # noqa: BLE001
        out["warnings"].append(f"dust: {exc}")

    try:
        towel = await refresh_trait(("wash_towel_mode",))
        if towel is not None:
            out["wash_towel"] = _jsonish(towel)
        smart = await refresh_trait(("smart_wash_params",))
        if smart is not None:
            out["smart_wash"] = _jsonish(smart)
        valley = await refresh_trait(("valley_electricity_timer",))
        if valley is not None:
            enabled = getattr(valley, "enabled", 0)
            out["off_peak"] = {
                "enabled": bool(enabled == 1),
                "start": f"{int(getattr(valley, 'start_hour', 0) or 0):02d}:{int(getattr(valley, 'start_minute', 0) or 0):02d}",
                "end": f"{int(getattr(valley, 'end_hour', 0) or 0):02d}:{int(getattr(valley, 'end_minute', 0) or 0):02d}",
                "raw": _jsonish(valley),
            }
        led = await refresh_trait(("led_status",))
        if led is not None:
            out["led"] = {"on": bool(getattr(led, "status", 0) == 1), "raw": _jsonish(led)}
    except Exception as exc:  # noqa: BLE001
        out["warnings"].append(f"dock extras: {exc}")

    got_timer = await _safe_read("GET_TIMER", send_command(device, "GET_TIMER"))
    got_server = await _safe_read("GET_SERVER_TIMER", send_command(device, "GET_SERVER_TIMER"))
    timers = []
    for pack in (got_timer, got_server):
        data = pack.get("data") if pack.get("ok") else None
        if data:
            timers.extend(data if isinstance(data, list) else [data])
    out["timers"] = _jsonish(timers)

    got_c = await _safe_read("GET_CONSUMABLE", send_command(device, "GET_CONSUMABLE"))
    if got_c.get("ok"):
        data = got_c.get("data")
        if isinstance(data, list) and data:
            data = data[0]
        if isinstance(data, dict):
            hours = {}
            for k, v in data.items():
                if isinstance(v, (int, float)) and "time" in k:
                    hours[k] = round(float(v) / 3600.0, 1)
                else:
                    hours[k] = v
            out["consumables"] = hours
        else:
            out["consumables"] = data
    return out


async def cmd_features(args: argparse.Namespace) -> int:
    async def handler(device, manager=None):
        if device.v1_properties:
            await refresh_v1_status(device)
        features = await collect_app_features(device, manager)
        extra = {"status": status_payload(device), "features": features}
        return emit({"command": "features", "device": device_summary(device, extra), "features": features})

    return await with_device(args, handler)


async def cmd_routines(args: argparse.Namespace) -> int:
    async def handler(device, manager=None):
        props = device.v1_properties
        if not props or not getattr(props, "routines", None):
            return emit_error("Routines API is not available on this device", command="routines")
        routines = await props.routines.get_routines()
        rows = []
        for item in routines or []:
            rows.append(
                {
                    "id": getattr(item, "id", None) if not isinstance(item, dict) else item.get("id"),
                    "name": str(
                        (getattr(item, "name", None) if not isinstance(item, dict) else item.get("name")) or ""
                    ).replace("\xa0", " "),
                }
            )
        return emit({"command": "routines", "device": device_summary(device), "routines": rows, "count": len(rows)})

    return await with_device(args, handler)


async def cmd_run_routine(args: argparse.Namespace) -> int:
    routine_id = getattr(args, "id", None)
    if routine_id is None:
        return emit_error("run-routine requires --id", command="run-routine")

    async def handler(device, manager=None):
        payload: dict[str, Any] = {
            "command": "run-routine",
            "id": int(routine_id),
            "device": device_summary(device),
            "dry_run": bool(getattr(args, "dry_run", False)),
        }
        if getattr(args, "dry_run", False):
            payload["message"] = "Dry run only; no routine was started."
            return emit(payload)
        props = device.v1_properties
        if not props or not getattr(props, "routines", None):
            return emit_error("Routines API is not available on this device", command="run-routine")
        response = await props.routines.execute_routine(int(routine_id))
        payload["result"] = _jsonish(response)
        payload["message"] = f"Routine {int(routine_id)} started."
        return emit(payload)

    return await with_device(args, handler)


async def cmd_dock_extra(args: argparse.Namespace) -> int:
    action = args.command
    mapping = {
        "locate": ("FIND_ME", None),
        "spot": ("APP_SPOT", None),
        "empty": ("APP_START_COLLECT_DUST", None),
        "wash-mop": ("APP_START_WASH", None),
        "stop-wash": ("APP_STOP_WASH", None),
        "dry-mop": ("APP_SET_DRYER_STATUS", {"status": 1}),
        "stop-dry": ("APP_SET_DRYER_STATUS", {"status": 0}),
    }
    command_name, params = mapping[action]

    async def handler(device, manager=None):
        payload: dict[str, Any] = {
            "command": action,
            "device": device_summary(device),
            "dry_run": bool(getattr(args, "dry_run", False)),
        }
        if getattr(args, "dry_run", False):
            payload["message"] = "Dry run only; no command was sent to the vacuum."
            payload["would_send"] = command_name.lower()
            return emit(payload)
        # Prefer trait helpers for dryer start/stop when present
        if action in {"dry-mop", "stop-dry"}:
            dryer = getattr(getattr(device, "v1_properties", None), "mop_dryer", None)
            if dryer is not None:
                if action == "dry-mop":
                    await dryer.start_dry()
                else:
                    await dryer.stop_dry()
                payload["message"] = "Mop dry started." if action == "dry-mop" else "Mop dry stopped."
                return emit(payload)
        response = await send_command(device, command_name, params)
        payload["result"] = _jsonish(response)
        payload["message"] = f"{action} command sent."
        return emit(payload)

    return await with_device(args, handler)


async def cmd_set_mode(args: argparse.Namespace) -> int:
    action = args.command
    value = str(getattr(args, "value", None) or "").strip()
    if not value:
        return emit_error(f"{action} requires --value", command=action)

    async def handler(device, manager=None):
        if not device.v1_properties:
            return emit_error("Mode APIs are only implemented for V1 vacuums", command=action)
        await refresh_v1_status(device)
        status = device.v1_properties.status
        payload: dict[str, Any] = {
            "command": action,
            "requested": value,
            "device": device_summary(device),
            "dry_run": bool(getattr(args, "dry_run", False)),
        }
        if action == "set-cleaning-mode":
            if getattr(args, "dry_run", False):
                payload["message"] = "Dry run only; cleaning mode was not changed."
                return emit(payload)
            result = await apply_cleaning_mode(device, value)
            payload["result"] = result
            if not result.get("applied"):
                return emit({**payload, "error": result.get("reason") or "Could not set cleaning mode"}, ok=False)
            payload["message"] = f"Cleaning mode set to {result.get('mode') or value}."
            return emit(payload)

        mapping_attr = {
            "set-fan": "fan_speed_mapping",
            "set-water": "water_mode_mapping",
            "set-mop-route": "mop_route_mapping",
        }[action]
        mapping = _option_mapping(getattr(status, mapping_attr, {}))
        payload["supported"] = mapping
        code = resolve_mode_code(mapping, value)
        if code is None:
            return emit({**payload, "error": f"Unknown value {value!r}. Use one of: {', '.join(str(v) for v in mapping.values())}"}, ok=False)
        command_name = {
            "set-fan": "SET_CUSTOM_MODE",
            "set-water": "SET_WATER_BOX_CUSTOM_MODE",
            "set-mop-route": "SET_MOP_MODE",
        }[action]
        if getattr(args, "dry_run", False):
            payload["would_send"] = {command_name.lower(): [code]}
            payload["message"] = "Dry run only; setting was not changed."
            return emit(payload)
        response = await send_command(device, command_name, params=[code])
        payload["result"] = _jsonish(response)
        payload["code"] = code
        payload["message"] = f"{action} set to {value} ({code})."
        return emit(payload)

    return await with_device(args, handler)


async def cmd_set_switch(args: argparse.Namespace) -> int:
    action = args.command
    enabled_arg = getattr(args, "enabled", None)
    if enabled_arg is None:
        return emit_error(f"{action} requires --enabled 0 or 1", command=action)
    enabled = str(enabled_arg).strip().lower() in {"1", "true", "yes", "on"}

    async def handler(device, manager=None):
        payload: dict[str, Any] = {
            "command": action,
            "enabled": enabled,
            "device": device_summary(device),
            "dry_run": bool(getattr(args, "dry_run", False)),
        }
        if getattr(args, "dry_run", False):
            payload["message"] = "Dry run only; setting was not changed."
            return emit(payload)
        props = device.v1_properties
        if not props:
            return emit_error("This setting is only implemented for V1 vacuums", command=action)
        if action == "set-child-lock":
            trait = getattr(props, "child_lock", None)
            if trait is None:
                return emit_error("Child lock is not available on this device", command=action)
            if not hasattr(trait, "lock_status"):
                await trait.refresh()
            if enabled:
                await trait.enable()
            else:
                await trait.disable()
            payload["message"] = "Child lock enabled." if enabled else "Child lock disabled."
            return emit(payload)
        if action == "set-dnd":
            trait = getattr(props, "dnd", None) or getattr(props, "do_not_disturb", None)
            if trait is None:
                return emit_error("DND is not available as a trait on this device", command=action)
            await trait.refresh()
            if enabled:
                await trait.enable()
            else:
                await trait.disable()
            payload["message"] = "Do Not Disturb enabled." if enabled else "Do Not Disturb disabled."
            return emit(payload)
        return emit_error(f"Unknown switch {action}", command=action)

    return await with_device(args, handler)


# end jarvis-roborock-20261128

# ---------------------------------------------------------------------------
# LAN scan (read-only)
# ---------------------------------------------------------------------------

ROBOROCK_PORT = 58867


def _windows_arp_rows() -> list[dict[str, str]]:
    rows: list[dict[str, str]] = []
    try:
        raw = subprocess.check_output(["arp", "-a"], text=True, errors="replace")
    except (OSError, subprocess.CalledProcessError):
        return rows
    current_iface = ""
    for line in raw.splitlines():
        iface = re.search(r"Interface:\s+(\S+)", line)
        if iface:
            current_iface = iface.group(1)
            continue
        m = re.search(r"(\d+\.\d+\.\d+\.\d+)\s+([0-9a-fA-F:-]{11,17})\s+(\w+)", line)
        if not m:
            continue
        mac = m.group(2).replace("-", ":").upper()
        rows.append({"ip": m.group(1), "mac": mac, "type": m.group(3), "interface_ip": current_iface})
    return rows


def _tcp_open(ip: str, port: int, timeout: float = 0.6) -> bool:
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def _reverse_name(ip: str) -> str | None:
    try:
        name = socket.gethostbyaddr(ip)[0]
        return name.rstrip(".")
    except OSError:
        return None


def scan_lan() -> dict[str, Any]:
    """Read ARP and look for Roborock hostnames / TCP 58867. No vacuum commands."""
    entries = _windows_arp_rows() if os.name == "nt" else []
    if not entries:
        # Best-effort POSIX fallback
        try:
            raw = subprocess.check_output(["ip", "neigh"], text=True, errors="replace")
            for line in raw.splitlines():
                m = re.search(r"(\d+\.\d+\.\d+\.\d+)\s+.*lladdr\s+([0-9a-fA-F:]+)", line)
                if m:
                    entries.append({"ip": m.group(1), "mac": m.group(2).upper(), "type": "", "interface_ip": ""})
        except (OSError, subprocess.CalledProcessError):
            pass

    vacuums = []
    others = []
    for row in entries:
        ip = row["ip"]
        # Skip broadcast / multicast
        if ip.endswith(".255") or ip.startswith(("224.", "239.")):
            continue
        hostname = _reverse_name(ip)
        row = dict(row)
        row["hostname"] = hostname
        is_roborock = bool(hostname and "roborock" in hostname.lower())
        # Only probe TCP 58867 when the hostname already looks like a vacuum,
        # or when the MAC is the known Roborock OUI 24:9E:7D (Beijing Roborock).
        mac = row.get("mac") or ""
        looks_like_vacuum = is_roborock or mac.startswith("24:9E:7D")
        if looks_like_vacuum:
            row["port_58867"] = "open" if _tcp_open(ip, ROBOROCK_PORT) else "closed_or_filtered"
            model_hint = None
            if hostname:
                m = re.search(r"vacuum-([a-z0-9]+)", hostname, re.I)
                if m:
                    model_hint = product_label("roborock.vacuum." + m.group(1).lower()) or (
                        "roborock.vacuum." + m.group(1).lower()
                    )
            row["model_hint"] = model_hint
            vacuums.append(row)
        else:
            others.append(row)

    return {
        "vacuums": vacuums,
        "other_hosts": others,
        "notes": [
            "This scan is read-only (ARP + reverse DNS + a TCP connect to port 58867).",
            "No clean or remap command was sent.",
        ],
    }


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------

async def close_session(manager, cache) -> None:
    """Close the device manager. Cache flush is best-effort (FileCache may
    fail to pickle Windows/aiomqtt callbacks; that must not fail the command)."""
    if manager is not None:
        try:
            await manager.close()
        except Exception:
            pass
    if cache is not None:
        try:
            await cache.flush()
        except Exception:
            pass


async def cmd_login(args: argparse.Namespace) -> int:
    from roborock.web_api import RoborockApiClient

    email = (args.email or "").strip()
    if not email:
        email = input("Roborock account email: ").strip()
    if not email or "@" not in email:
        return emit_error("A Roborock account email is required")

    web_api = RoborockApiClient(username=email)
    code = (args.code or "").strip() or None
    if not code:
        eprint(f"Requesting a one-time login code from Roborock for {email}...")
        eprint("Check that inbox (this tool will not read your mail).")
        await web_api.request_code()
        code = input("Enter the login code: ").strip()
    if not code:
        return emit_error("No login code entered")

    user_data = await web_api.code_login(code)
    base_url = await web_api.base_url
    save_credentials(email, user_data, base_url)
    result: dict[str, Any] = {
        "command": "login",
        "credentials": str(CREDENTIALS_PATH),
        "username": email,
        "message": "Login cached. Room names and the local key will be fetched on the next status/rooms/clean call.",
    }

    # Read-only device list so the user can confirm the model after login.
    try:
        manager, cache = await open_manager(prefer_cache=False)
        if manager:
            try:
                devices = await manager.get_devices()
                result["devices"] = [device_summary(d) for d in devices]
            finally:
                await close_session(manager, cache)
    except Exception as exc:  # noqa: BLE001
        result["device_list_warning"] = str(exc)

    return emit(result)


async def cmd_logout(_args: argparse.Namespace) -> int:
    removed = []
    for path in (CREDENTIALS_PATH, CACHE_PATH):
        if path.is_file():
            path.unlink()
            removed.append(str(path))
    return emit({"command": "logout", "removed": removed})


async def with_device(args: argparse.Namespace, handler, *, prefer_cache: bool = True):
    manager, cache = await open_manager(prefer_cache=prefer_cache)
    if manager is None:
        return emit_error(
            "Not logged in. Run: roborock.ps1 login --email <your-account-email>",
            command=getattr(args, "command", None),
        )
    try:
        devices = await manager.get_devices()
        try:
            device = pick_device(devices, getattr(args, "device", None))
        except ValueError as exc:
            return emit_error(str(exc), devices=[device_summary(d) for d in devices])
        if device is None:
            return emit_error("No Roborock devices were found on this account")
        return await handler(device, manager)
    finally:
        await close_session(manager, cache)


async def cmd_status(args: argparse.Namespace) -> int:
    async def handler(device, manager=None):
        extra: dict[str, Any] = {}
        if device.v1_properties:
            await refresh_v1_status(device)
            try:
                if not getattr(device.v1_properties.network_info, "ip", ""):
                    await device.v1_properties.network_info.refresh()
            except Exception as exc:  # noqa: BLE001
                extra["network_warning"] = str(exc)
            extra["status"] = status_payload(device)
            st = extra["status"] or {}
            wifi = st.get("wifi") or {}
            save_network_hint(
                duid=getattr(device, "duid", None),
                ip=st.get("ip") or wifi.get("ip"),
                ssid=wifi.get("ssid") or st.get("ssid"),
                mac=wifi.get("mac") or st.get("mac"),
            )
        return emit({"command": "status", "device": device_summary(device, extra)})

    return await with_device(args, handler)


# ---------------------------------------------------------------------------
# Read-only live map snapshot (added for the Uriel Robots page map panel)
# ---------------------------------------------------------------------------

MAP_CACHE_DIR = SCRIPT_DIR / "cache"


def _map_px(dims: Any, x: float, y: float) -> list[float]:
    from vacuum_map_parser_base.map_data import Point
    p = dims.to_img(Point(x, y))
    return [round(float(p.x), 1), round(float(p.y), 1)]


def _thin_path(points: list[Any], dims: Any, limit: int = 1500) -> list[list[float]]:
    out = [_map_px(dims, p.x, p.y) for p in points]
    if len(out) > limit:
        step = len(out) / float(limit)
        out = [out[int(i * step)] for i in range(limit - 1)] + [out[-1]]
    return out


async def cmd_map(args: argparse.Namespace) -> int:
    """Fetch the saved/live map (GET_MAP_V1, read only) and write map.png + map.json.

    Sends no cleaning or movement command. The PNG has no robot/path overlay so the
    UI can draw the live markers itself in both the 2D and 3D views.
    """
    import io
    import time as _time

    async def handler(device, manager=None):
        props = device.v1_properties
        if not props:
            return emit_error("This device has no V1 properties; map not available", command="map")
        await refresh_v1_status(device)
        st = props.status
        status = status_payload(device)
        status.pop("wifi", None)
        status.pop("ip", None)
        status["state_name"] = getattr(st, "state_name", None)
        status["clean_area_m2"] = getattr(st, "square_meter_clean_area", None)
        status["clean_time_s"] = getattr(st, "clean_time", None)
        mc = props.map_content
        await mc.refresh()
        raw = getattr(mc, "raw_api_response", None)
        if not raw:
            return emit_error("The vacuum returned no map data", command="map")
        from roborock.map.map_parser import MapParser, MapParserConfig
        parsed = MapParser(MapParserConfig(drawables=[])).parse(raw)
        md = mc.map_data or parsed.map_data
        base = parsed.map_data
        dims = base.image.dimensions
        img = base.image.data
        buf = io.BytesIO()
        img.save(buf, format="PNG")
        out_dir = Path(args.out_dir) if getattr(args, "out_dir", None) else MAP_CACHE_DIR
        out_dir.mkdir(parents=True, exist_ok=True)
        from vacuum_map_parser_base.config.color import ColorsPalette, SupportedColor
        pal = ColorsPalette()
        meta: dict[str, Any] = {
            "ok": True,
            "fetched_at": _time.time(),
            "image": {"width": img.size[0], "height": img.size[1]},
            "colors": {
                "wall": list(pal.get_color(SupportedColor.MAP_WALL_V2))[:3],
                "outside": list(pal.get_color(SupportedColor.MAP_OUTSIDE))[:3],
            },
            "status": status,
            "robot": None,
            "dock": None,
            "path": [],
            "mop_path": [],
            "rooms": [],
            "room_now": getattr(md, "vacuum_room", None),
        }
        if md.vacuum_position is not None:
            meta["robot"] = {"xy": _map_px(dims, md.vacuum_position.x, md.vacuum_position.y), "angle": md.vacuum_position.a}
        if md.charger is not None:
            meta["dock"] = {"xy": _map_px(dims, md.charger.x, md.charger.y), "angle": md.charger.a}
        if md.path is not None and md.path.path:
            meta["path"] = _thin_path([p for seg in md.path.path for p in seg], dims)
        if md.mop_path is not None and md.mop_path.path:
            meta["mop_path"] = _thin_path([p for seg in md.mop_path.path for p in seg], dims)
        try:
            live_rooms, _m = await load_rooms(device, manager, live=False)
            meta["rooms"] = [{"id": r.segment_id, "name": r.name} for r in live_rooms]
        except Exception as exc:  # noqa: BLE001
            meta["rooms_error"] = str(exc)[:160]
        tmp_png = out_dir / "map.png.tmp"
        tmp_json = out_dir / "map.json.tmp"
        tmp_png.write_bytes(buf.getvalue())
        tmp_json.write_text(json.dumps(meta, default=_json_default), encoding="utf-8")
        os.replace(tmp_png, out_dir / "map.png")
        os.replace(tmp_json, out_dir / "map.json")
        return emit({"command": "map", "image": meta["image"], "state": status.get("state_name"), "robot": meta["robot"], "path_points": len(meta["path"]), "written": str(out_dir)})

    return await with_device(args, handler)



async def cmd_rooms(args: argparse.Namespace) -> int:
    async def handler(device, manager=None):
        try:
            rooms, meta = await load_rooms(device, manager, live=True)
        except LiveRoomFetchError as exc:
            return emit_error(str(exc), command="rooms")
        return emit(
            {
                "command": "rooms",
                "device": device_summary(device),
                **meta,
                "rooms": [r.as_dict() for r in rooms],
                "count": len(rooms),
            }
        )

    return await with_device(args, handler, prefer_cache=False)


def _room_error(query: str, rooms: list[RoomInfo], result: RoomMatchResult, command: str = "clean") -> int:
    payload: dict[str, Any] = {
        "command": command,
        "query": query,
        "rooms": [r.as_dict() for r in rooms],
    }
    if result.unknown:
        payload["error"] = "No room matched: " + ", ".join(result.unknown)
        payload["unknown"] = result.unknown
    if result.ambiguous:
        payload["error"] = "Ambiguous room name; be more specific."
        payload["ambiguous"] = {
            name: [r.as_dict() for r in matches] for name, matches in result.ambiguous.items()
        }
    if not result.unknown and not result.ambiguous and not result.matched:
        payload["error"] = "No room name was provided"
    return emit(payload, ok=False)


async def cmd_clean(args: argparse.Namespace) -> int:
    mode = getattr(args, "mode", None)

    async def handler(device, manager=None):
        try:
            rooms, meta = await load_rooms(device, manager, live=True)
        except LiveRoomFetchError as exc:
            return emit_error(str(exc), command="mop" if mode == "mop" else "clean")
        use_all = bool(getattr(args, "all", False))
        if use_all:
            if not rooms:
                return emit_error("Live room fetch returned no segments.", command="mop" if mode == "mop" else "clean")
            matched = list(rooms)
        else:
            if not (getattr(args, "room", None) or "").strip():
                return emit_error("A room name is required, or pass --all for every live map segment.", command="mop" if mode == "mop" else "clean")
            queries = split_room_queries(args.room)
            result = match_rooms(queries, rooms)
            if not result.ok:
                return _room_error(args.room, rooms, result, command="mop" if mode == "mop" else "clean")
            matched = result.matched

        segment_ids = [r.segment_id for r in matched]
        action = {
            "command": "mop" if mode == "mop" else "clean",
            "device": device_summary(device),
            **meta,
            "rooms": [r.as_dict() for r in matched],
            "segment_ids": segment_ids,
            "repeat": args.repeat,
            "dry_run": bool(args.dry_run),
            "whole_house": use_all,
        }
        if mode:
            action["cleaning_mode"] = mode

        if args.dry_run:
            action["message"] = "Dry run only; no command was sent to the vacuum."
            if mode:
                action["would_set_mode"] = mode
            action["would_send"] = "app_segment_clean"
            return emit(action)

        if mode and device.v1_properties:
            action["mode_result"] = await apply_cleaning_mode(device, mode)

        response = await start_segment_clean(device, segment_ids, args.repeat)
        action["result"] = response
        action["message"] = "Segment clean started."
        return emit(action)

    return await with_device(args, handler, prefer_cache=False)


async def cmd_remap(args: argparse.Namespace) -> int:
    async def handler(device, manager=None):
        action = {
            "command": "remap",
            "device": device_summary(device),
            "dry_run": bool(args.dry_run),
            "warning": (
                "A full remap starts a new mapping run from the dock. On a "
                "single-floor setup this can replace the current saved map. "
                "Map saving after the run is not automated by this CLI yet."
            ),
        }
        if args.dry_run:
            action["message"] = "Dry run only; no command was sent to the vacuum."
            action["would_send"] = "app_start_build_map"
            return emit(action)
        if not args.confirm:
            action["error"] = (
                "Refusing to start a remap without --confirm (it can replace the saved map). "
                "Example: roborock.ps1 remap --confirm"
            )
            return emit(action, ok=False)
        response = await start_remap(device)
        action["result"] = response
        action["message"] = "Remap started. Keep doors open and let the robot return to the dock on its own."
        return emit(action)

    return await with_device(args, handler)


async def cmd_simple(args: argparse.Namespace, command_name: str, label: str) -> int:
    async def handler(device, manager=None):
        action = {
            "command": label,
            "device": device_summary(device),
            "dry_run": bool(getattr(args, "dry_run", False)),
        }
        if getattr(args, "dry_run", False):
            action["message"] = "Dry run only; no command was sent to the vacuum."
            action["would_send"] = command_name.lower()
            return emit(action)
        response = await send_simple(device, command_name)
        action["result"] = response
        return emit(action)

    return await with_device(args, handler)


async def cmd_scan(_args: argparse.Namespace) -> int:
    return emit({"command": "scan", **scan_lan()})


async def last_job_segments(device: Any, live_rooms: list[RoomInfo]) -> tuple[list[int], str, dict[str, Any]]:
    """Prefer segment ids from the last clean record; else all live map segments."""
    from battery_watch import segments_from_clean_record

    fallback = [r.segment_id for r in live_rooms]
    info: dict[str, Any] = {}
    props = getattr(device, "v1_properties", None)
    if not props or not hasattr(props, "clean_summary"):
        return fallback, "all_map_fallback", {"reason": "Clean history is not available on this device."}
    try:
        await props.clean_summary.refresh()
        record = getattr(props.clean_summary, "last_clean_record", None)
        if record is not None and hasattr(record, "as_dict"):
            try:
                info["record"] = record.as_dict()
            except Exception:  # noqa: BLE001
                info["record"] = str(record)
        ids = segments_from_clean_record(record)
        if ids:
            known = {r.segment_id for r in live_rooms}
            use = [i for i in ids if i in known] if known else ids
            if use:
                return use, "last_clean_record", info
            info["reason"] = (
                f"Last clean segments {ids} are not on the live map; using all live map segments {fallback}."
            )
            return fallback, "all_map_fallback", info
        info["reason"] = (
            "Last clean record has no room segment list (it looks like a whole-home clean). "
            f"Using all live map segments {fallback}."
        )
        return fallback, "all_map_fallback", info
    except Exception as exc:  # noqa: BLE001
        info["reason"] = f"Could not read the last clean record ({exc}). Using all live map segments {fallback}."
        return fallback, "all_map_fallback", info


async def cmd_watch_arm(args: argparse.Namespace) -> int:
    from battery_watch import (
        DEFAULT_THRESHOLD,
        enable_task,
        load_state,
        log,
        now_iso,
        save_state,
    )

    async def handler(device, manager=None):
        try:
            rooms, meta = await load_rooms(device, manager, live=True)
        except LiveRoomFetchError as exc:
            return emit_error(str(exc), command="watch-arm")
        segments, source, history = await last_job_segments(device, rooms)
        if not segments:
            return emit_error("Live room fetch returned no segments to mop.", command="watch-arm")
        state = load_state()
        state.update(
            {
                "status": "armed",
                "threshold": getattr(args, "threshold", None) or DEFAULT_THRESHOLD,
                "armed_at": now_iso(),
                "segments": segments,
                "segments_source": source,
                "rooms": [r.as_dict() for r in rooms if r.segment_id in segments] or [r.as_dict() for r in rooms],
                "fired_at": None,
                "job_ended_at": None,
                "dock_command_sent_at": None,
                "completed_at": None,
                "last_error": None,
                "last_result": None,
                "notes": [history.get("reason") or f"Segments taken from {source}."],
            }
        )
        save_state(state)
        task = enable_task()
        log("armed", segments=segments, source=source, task=task)
        return emit(
            {
                "command": "watch-arm",
                "state": state,
                "rooms_meta": meta,
                "history": history,
                "task": task,
                "message": (
                    f"Watcher armed. When the Qrevo L reaches {state['threshold']}% on the dock, "
                    f"it will mop segments {segments} ({source}), then return to the dock and disarm."
                ),
            }
        )

    return await with_device(args, handler, prefer_cache=False)


async def cmd_watch_disarm(args: argparse.Namespace) -> int:
    from battery_watch import disable_task, load_state, log, now_iso, save_state

    state = load_state()
    state["status"] = "disarmed"
    state["last_result"] = "manually_disarmed"
    state["completed_at"] = now_iso()
    save_state(state)
    task = disable_task()
    log("disarmed manually", task=task)
    return emit({"command": "watch-disarm", "state": state, "task": task, "message": "Watcher disarmed. It will not start a clean."})


async def cmd_watch_status(args: argparse.Namespace) -> int:
    from battery_watch import load_state, task_status as watch_task_status

    payload: dict[str, Any] = {"command": "watch-status", "state": load_state(), "task": watch_task_status()}

    async def handler(device, manager=None):
        await refresh_v1_status(device)
        payload["device"] = device_summary(device, {"status": status_payload(device)})
        try:
            rooms, meta = await load_rooms(device, manager, live=True)
            payload["live_rooms"] = [r.as_dict() for r in rooms]
            payload["rooms_meta"] = meta
        except LiveRoomFetchError as exc:
            payload["rooms_error"] = str(exc)
        return emit(payload)

    # Status should still work if the vacuum is briefly unreachable.
    try:
        return await with_device(args, handler, prefer_cache=False)
    except Exception as exc:  # noqa: BLE001
        payload["connection_error"] = str(exc)
        return emit(payload)


def _apply_status_overrides(status: dict[str, Any], args: argparse.Namespace) -> dict[str, Any]:
    if getattr(args, "simulate_battery", None) is not None:
        status = dict(status)
        status["battery"] = args.simulate_battery
        status["_simulated_battery"] = True
    if getattr(args, "simulate_docked", None) is not None:
        status = dict(status)
        if args.simulate_docked:
            status["charge_status"] = 1
            status["dock_state"] = "charging"
        else:
            status["charge_status"] = 0
            status["dock_state"] = "idle"
        status["_simulated_dock"] = True
    if getattr(args, "simulate_in_cleaning", None) is not None:
        status = dict(status)
        status["in_cleaning"] = args.simulate_in_cleaning
        status["_simulated_in_cleaning"] = True
    return status


async def _maybe_set_mop_mode(device: Any, dry_run: bool) -> dict[str, Any]:
    """Set mop-only if needed, but do not change water when already in mop mode."""
    props = getattr(device, "v1_properties", None)
    if not props:
        return {"applied": False, "reason": "not a V1 vacuum"}
    await refresh_v1_status(device)
    current = getattr(props.status, "current_cleaning_mode_name", None)
    if str(current or "").lower() == "mop":
        return {"applied": False, "already": "mop", "water_unchanged": True}
    if dry_run:
        return {"applied": False, "dry_run": True, "would_set": "mop"}
    return await apply_cleaning_mode(device, "mop")


async def _finish_watch(state: dict[str, Any], last_result: str, message: str, dry_run: bool) -> dict[str, Any]:
    from battery_watch import disable_task, log, now_iso, save_state

    state["status"] = "completed"
    state["last_result"] = last_result
    state["completed_at"] = now_iso()
    if not dry_run:
        save_state(state)
        task = disable_task()
        log("fully disarmed after completion", result=last_result, task=task)
        return {"state": state, "task": task, "message": message}
    return {"state": state, "dry_run": True, "message": "Dry run: " + message + " The watcher was not disarmed."}


async def _watch_followup(device: Any, state: dict[str, Any], status: dict[str, Any], dry_run: bool) -> int:
    from battery_watch import (
        DOCK_FOLLOW_S,
        RETURN_GRACE_S,
        age_seconds,
        is_docked,
        log,
        now_iso,
        save_state,
    )
    from roborock.roborock_typing import RoborockCommand

    in_cleaning = status.get("in_cleaning")
    still_busy = in_cleaning not in (0, "0", None, 0.0)
    payload: dict[str, Any] = {
        "command": "watch-poll",
        "phase": state.get("status"),
        "status": status,
        "dry_run": dry_run,
    }

    if still_busy:
        payload["message"] = "Mop job is still running; waiting for it to finish."
        if not dry_run:
            save_state(state)
        log("poll: job still running", in_cleaning=in_cleaning)
        return emit(payload)

    if is_docked(status):
        result = await _finish_watch(
            state,
            "completed_on_dock",
            "The mop job has finished and the vacuum is on the dock charging. Watcher is fully disarmed; no further cleans.",
            dry_run,
        )
        payload.update(result)
        return emit(payload)

    # Job ended, not yet docked.
    if not state.get("job_ended_at"):
        state["job_ended_at"] = now_iso()
        state["status"] = "returning"
        if not dry_run:
            save_state(state)
        log("poll: job ended, waiting for dock return", job_ended_at=state["job_ended_at"])

    elapsed = age_seconds(state.get("job_ended_at")) or 0
    if elapsed < RETURN_GRACE_S and not state.get("dock_command_sent_at"):
        payload["message"] = (
            f"Job has ended; vacuum is not on the dock yet. Waiting up to {int(RETURN_GRACE_S / 60)} minutes for auto-return."
        )
        payload["elapsed_s"] = elapsed
        if not dry_run:
            save_state(state)
        return emit(payload)

    if not state.get("dock_command_sent_at"):
        if dry_run:
            payload["would_send"] = "app_charge"
            payload["message"] = "Dry run: would send one dock command (app_charge), then disarm."
            result = await _finish_watch(state, "dry_run_would_dock", payload["message"], True)
            payload.update(result)
            return emit(payload)
        try:
            await device.v1_properties.command.send(RoborockCommand.APP_CHARGE)
            state["dock_command_sent_at"] = now_iso()
            state["status"] = "dock_sent"
            save_state(state)
            log("sent app_charge once after job ended off-dock")
            payload["message"] = "Sent one dock command. Will confirm charging on the next polls, then disarm."
            return emit(payload)
        except Exception as exc:  # noqa: BLE001
            log("app_charge failed", error=str(exc))
            result = await _finish_watch(
                state,
                "dock_command_failed",
                f"Job ended off-dock and the dock command failed ({exc}). Watcher is fully disarmed; no further cleans.",
                False,
            )
            payload.update(result)
            payload["error"] = str(exc)
            return emit(payload)

    dock_age = age_seconds(state.get("dock_command_sent_at")) or 0
    if dock_age < DOCK_FOLLOW_S:
        payload["message"] = "Dock command already sent; waiting briefly to see if the vacuum starts charging."
        if not dry_run:
            save_state(state)
        return emit(payload)

    result = await _finish_watch(
        state,
        "disarmed_after_dock_command",
        "Dock command was sent once. The vacuum was not yet confirmed charging; watcher is fully disarmed and will not clean again.",
        dry_run,
    )
    payload.update(result)
    return emit(payload)


async def cmd_watch_poll(args: argparse.Namespace) -> int:
    from battery_watch import (
        DEFAULT_THRESHOLD,
        FileLock,
        load_state,
        log,
        now_iso,
        save_state,
        start_conditions_met,
    )

    dry = bool(getattr(args, "dry_run", False))
    lock = FileLock()
    if not lock.acquire():
        log("skipped overlapping poll")
        return emit({"command": "watch-poll", "ok": True, "status": "skipped_lock", "message": "Another poll is still running."})

    try:
        state = load_state()
        state["last_poll_at"] = now_iso()
        phase = str(state.get("status") or "disarmed")
        simulating = getattr(args, "simulate_battery", None) is not None or getattr(args, "simulate_phase", None)

        if phase in ("disarmed", "completed") and not (dry and simulating):
            if not dry:
                save_state(state)
            return emit(
                {
                    "command": "watch-poll",
                    "ok": True,
                    "state": state,
                    "message": f"Watcher is {phase}; nothing to do.",
                }
            )

        manager = None
        cache = None
        try:
            manager, cache = await open_manager(prefer_cache=False)
            if manager is None:
                raise RuntimeError("Not logged in.")
            devices = await manager.get_devices()
            device = pick_device(devices, getattr(args, "device", None))
            await refresh_v1_status(device)
            status = _apply_status_overrides(status_payload(device), args)
        except Exception as exc:  # noqa: BLE001
            log("poll connection failed; will retry later", error=str(exc))
            state["last_error"] = str(exc)
            if not dry:
                save_state(state)
            return emit(
                {
                    "command": "watch-poll",
                    "ok": True,
                    "status": "connection_retry",
                    "error": str(exc),
                    "message": "Could not reach the vacuum; will retry next poll.",
                }
            )

        try:
            sim_phase = getattr(args, "simulate_phase", None)
            if sim_phase:
                state["status"] = sim_phase
                if sim_phase in ("returning", "dock_sent") and not state.get("job_ended_at"):
                    # Pretend the job ended long enough ago to test the dock-command path when asked.
                    ago = getattr(args, "job_ended_ago", None)
                    if ago:
                        from datetime import datetime, timedelta

                        ended = datetime.now().astimezone() - timedelta(seconds=int(ago))
                        state["job_ended_at"] = ended.isoformat(timespec="seconds")

            if state.get("status") in ("running", "returning", "dock_sent"):
                return await _watch_followup(device, state, status, dry)

            ok, reason = start_conditions_met(status, threshold=state.get("threshold") or DEFAULT_THRESHOLD)
            payload: dict[str, Any] = {
                "command": "watch-poll",
                "dry_run": dry,
                "conditions_met": ok,
                "reason": reason,
                "status": status,
                "state": state,
            }
            if not ok:
                if not dry and phase == "armed":
                    save_state(state)
                payload["message"] = reason
                return emit(payload)

            try:
                rooms, meta = await load_rooms(device, manager, live=True)
            except LiveRoomFetchError as exc:
                log("live room fetch failed on trigger; will retry", error=str(exc))
                state["last_error"] = str(exc)
                if not dry:
                    save_state(state)
                payload["error"] = str(exc)
                payload["message"] = "Conditions were met but live room names could not be fetched. Will retry next poll."
                return emit(payload)

            segments, source, history = await last_job_segments(device, rooms)
            # Always use the live last-job / live map set. Never reuse the arm-time snapshot.
            if not segments:
                payload["error"] = "No live map segments available."
                state["last_error"] = payload["error"]
                if not dry:
                    save_state(state)
                return emit(payload, ok=False)

            payload["segments"] = segments
            payload["segments_source"] = source
            payload["rooms"] = [r.as_dict() for r in rooms]
            payload["rooms_meta"] = meta
            payload["history"] = history

            if dry:
                payload["message"] = (
                    f"Dry run: would set mop mode if needed (without changing water if already mopping) "
                    f"and start a segment clean of {segments} ({source}). No command was sent."
                )
                payload["would_send"] = "app_segment_clean"
                payload["would_set_mode"] = "mop_if_needed"
                log("dry-run trigger would fire", segments=segments, source=source, reason=reason)
                return emit(payload)

            mode_result = await _maybe_set_mop_mode(device, False)
            clean_result = await start_segment_clean(device, segments, 1)
            state["status"] = "running"
            state["fired_at"] = now_iso()
            state["segments"] = segments
            state["segments_source"] = source
            state["last_error"] = None
            state["notes"] = list(state.get("notes") or []) + [history.get("reason") or source]
            save_state(state)
            log("started mop segment clean", segments=segments, source=source, mode=mode_result)
            payload["mode_result"] = mode_result
            payload["result"] = clean_result
            payload["state"] = state
            payload["message"] = f"Started a mop-mode clean of segments {segments}. Will wait for the job to finish and the vacuum to dock, then disarm."
            return emit(payload)
        finally:
            await close_session(manager, cache)
    finally:
        lock.release()




async def cmd_follow_on_arm(args: argparse.Namespace) -> int:
    from follow_on import (
        current_job_active,
        enable_task,
        exact_live_matches,
        log,
        now_iso,
        save_state,
        load_state,
    )

    requested = []
    raw = getattr(args, "rooms", None) or getattr(args, "room", None)
    if raw:
        requested = split_room_queries(str(raw))
    if not requested:
        requested = ["closet", "master bathroom"]

    async def handler(device, manager=None):
        try:
            rooms, meta = await load_rooms(device, manager, live=True)
        except LiveRoomFetchError as exc:
            return emit_error(str(exc), command="follow-on-arm")
        matched, unmatched = exact_live_matches(requested, rooms)
        available = [r.as_dict() for r in rooms]
        if unmatched:
            return emit(
                {
                    "command": "follow-on-arm",
                    "ok": False,
                    "error": "No exact live match for: " + ", ".join(unmatched),
                    "unmatched": unmatched,
                    "requested": requested,
                    "available_rooms": available,
                    "message": "Follow-on was not armed. Only rooms with a clear live name match can be queued.",
                },
                ok=False,
            )
        segments = [int(r.segment_id) for r in matched]
        await refresh_v1_status(device)
        status = status_payload(device)
        still_going, why = current_job_active(status)
        state = load_state()
        state.update(
            {
                "status": "armed",
                "mode": "vacuum",
                "trigger": "after_current_segment_clean",
                "requested": requested,
                "rooms": [r.as_dict() for r in matched],
                "segments": segments,
                "armed_at": now_iso(),
                "fired_at": None,
                "completed_at": None,
                "last_error": None,
                "last_result": None,
                "notes": [why],
                "wait_for": "current segment clean to end (do not restart Master bedroom)",
                "current_job_active": still_going,
            }
        )
        save_state(state)
        payload = {
            "command": "follow-on-arm",
            "state": state,
            "rooms_meta": meta,
            "available_rooms": available,
            "vacuum_status": status,
            "current_job_active": still_going,
            "start_now": not still_going,
        }
        if still_going:
            task = enable_task()
            payload["task"] = task
            payload["message"] = (
                "Follow-on armed in vacuum mode for "
                + ", ".join(f"{r.name} ({r.segment_id})" for r in matched)
                + ". It will start when the current segment clean ends, without restarting that job."
            )
            log("armed", segments=segments, rooms=[r.name for r in matched], waiting=why)
            return emit(payload)
        payload["message"] = (
            "Current job has already ended. Follow-on rooms are matched and ready to start now: "
            + ", ".join(f"{r.name} ({r.segment_id})" for r in matched)
        )
        log("armed but current job already ended; start now", segments=segments)
        return emit(payload)

    return await with_device(args, handler, prefer_cache=False)


async def cmd_follow_on_disarm(args: argparse.Namespace) -> int:
    from follow_on import disable_task, load_state, log, now_iso, save_state

    state = load_state()
    state["status"] = "disarmed"
    state["last_result"] = "manually_disarmed"
    state["completed_at"] = now_iso()
    save_state(state)
    task = disable_task()
    log("disarmed manually", task=task)
    return emit(
        {
            "command": "follow-on-disarm",
            "state": state,
            "task": task,
            "message": "Follow-on disarmed. Queued rooms will not start.",
        }
    )


async def cmd_follow_on_status(args: argparse.Namespace) -> int:
    from follow_on import load_state, task_status as follow_task_status

    payload: dict[str, Any] = {
        "command": "follow-on-status",
        "state": load_state(),
        "task": follow_task_status(),
    }

    async def handler(device, manager=None):
        await refresh_v1_status(device)
        payload["device"] = device_summary(device, {"status": status_payload(device)})
        try:
            rooms, meta = await load_rooms(device, manager, live=True)
            payload["live_rooms"] = [r.as_dict() for r in rooms]
            payload["rooms_meta"] = meta
        except LiveRoomFetchError as exc:
            payload["rooms_error"] = str(exc)
        return emit(payload)

    try:
        return await with_device(args, handler, prefer_cache=False)
    except Exception as exc:  # noqa: BLE001
        payload["connection_error"] = str(exc)
        return emit(payload)


async def cmd_follow_on_poll(args: argparse.Namespace) -> int:
    from follow_on import (
        FileLock,
        current_job_active,
        disable_task,
        exact_live_matches,
        follow_on_ready,
        load_state,
        log,
        now_iso,
        save_state,
    )

    lock = FileLock()
    if not lock.acquire():
        log("skipped overlapping follow-on poll")
        return emit({"command": "follow-on-poll", "ok": True, "status": "skipped_lock", "message": "Another poll is still running."})

    try:
        state = load_state()
        state["last_poll_at"] = now_iso()
        phase = str(state.get("status") or "disarmed")
        if phase in ("disarmed", "completed", "fired"):
            if phase != "fired":
                save_state(state)
            return emit({"command": "follow-on-poll", "ok": True, "state": state, "message": f"Follow-on is {phase}; nothing to do."})

        manager = None
        cache = None
        try:
            manager, cache = await open_manager(prefer_cache=False)
            if manager is None:
                raise RuntimeError("Not logged in.")
            devices = await manager.get_devices()
            device = pick_device(devices, getattr(args, "device", None))
            await refresh_v1_status(device)
            status = status_payload(device)
        except Exception as exc:  # noqa: BLE001
            log("follow-on poll connection failed; will retry", error=str(exc))
            state["last_error"] = str(exc)
            save_state(state)
            return emit(
                {
                    "command": "follow-on-poll",
                    "ok": True,
                    "status": "connection_retry",
                    "error": str(exc),
                    "message": "Could not reach the vacuum; will retry next poll.",
                }
            )

        try:
            ready, reason = follow_on_ready(status)
            if not ready:
                state["notes"] = [reason]
                save_state(state)
                return emit(
                    {
                        "command": "follow-on-poll",
                        "ok": True,
                        "conditions_met": False,
                        "reason": reason,
                        "status": status,
                        "state": state,
                        "message": reason,
                    }
                )

            try:
                rooms, meta = await load_rooms(device, manager, live=True)
            except LiveRoomFetchError as exc:
                log("live room fetch failed on follow-on trigger; will retry", error=str(exc))
                state["last_error"] = str(exc)
                save_state(state)
                return emit(
                    {
                        "command": "follow-on-poll",
                        "ok": True,
                        "error": str(exc),
                        "message": "Current job ended but live room names could not be fetched. Will retry next poll.",
                    }
                )

            requested = list(state.get("requested") or ["closet", "master bathroom"])
            matched, unmatched = exact_live_matches(requested, rooms)
            if not matched:
                state["status"] = "disarmed"
                state["last_result"] = "no_live_match"
                state["last_error"] = "Queued rooms no longer have an exact live name match."
                state["completed_at"] = now_iso()
                save_state(state)
                disable_task()
                log("disarmed; no live match at fire time", unmatched=unmatched)
                return emit(
                    {
                        "command": "follow-on-poll",
                        "ok": False,
                        "error": "Queued rooms no longer have an exact live name match.",
                        "unmatched": unmatched,
                        "available_rooms": [r.as_dict() for r in rooms],
                        "state": state,
                    },
                    ok=False,
                )

            segments = [int(r.segment_id) for r in matched]
            mode_result = await apply_cleaning_mode(device, "vacuum")
            clean_result = await start_segment_clean(device, segments, 1)
            state["status"] = "completed"
            state["fired_at"] = now_iso()
            state["completed_at"] = now_iso()
            state["segments"] = segments
            state["rooms"] = [r.as_dict() for r in matched]
            state["last_error"] = None
            state["last_result"] = "started_follow_on"
            state["notes"] = list(state.get("notes") or []) + [reason]
            save_state(state)
            task = disable_task()
            log("started follow-on vacuum", segments=segments, rooms=[r.name for r in matched], mode=mode_result, result=clean_result)
            return emit(
                {
                    "command": "follow-on-poll",
                    "ok": True,
                    "conditions_met": True,
                    "reason": reason,
                    "status": status,
                    "rooms_meta": meta,
                    "rooms": [r.as_dict() for r in matched],
                    "unmatched": unmatched,
                    "segment_ids": segments,
                    "mode_result": mode_result,
                    "result": clean_result,
                    "state": state,
                    "task": task,
                    "message": f"Started a vacuum-only clean of segments {segments}, then disarmed the follow-on.",
                }
            )
        finally:
            await close_session(manager, cache)
    finally:
        lock.release()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="roborock_ctl",
        description="Local-first Roborock CLI for named-room cleaning and remap. JSON on stdout.",
    )
    parser.add_argument("--device", help="Device name or duid if more than one vacuum is on the account")
    sub = parser.add_subparsers(dest="command", required=True)

    login = sub.add_parser("login", help="One-time Roborock cloud login (email + emailed code)")
    login.add_argument("--email", help="Roborock account email")
    login.add_argument("--code", help="Login code already received by email (skips the request step)")

    sub.add_parser("logout", help="Delete cached credentials and device cache")
    sub.add_parser("status", help="Show vacuum state, battery, modes, and connection")
    sub.add_parser("rooms", help="List named rooms on the current saved map")
    sub.add_parser("scan", help="Read-only LAN discovery (ARP / hostname / port 58867)")
    mp = sub.add_parser("map", help="Read-only map snapshot: writes cache/map.png and cache/map.json")
    mp.add_argument("--out-dir", default=None, help="Directory for map.png and map.json (default: ./cache)")

    def add_room_cmd(name: str, help_text: str):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("room", nargs="?", default=None, help='Room name, e.g. "living room" or "kitchen and hallway"')
        p.add_argument("--all", action="store_true", help="Clean every live map segment (whole house)")
        p.add_argument("--repeat", type=int, default=1, help="Times to clean the room (default 1)")
        p.add_argument("--mode", default=argparse.SUPPRESS, help="Optional cleaning mode: vacuum, mop, or vac_and_mop")
        p.add_argument("--dry-run", action="store_true", help="Resolve the room but do not start the robot")
        return p

    add_room_cmd("clean", "Vacuum (or current mode) a named room via segment clean")
    mop = add_room_cmd("mop", "Set mop-only mode if supported, then clean a named room")
    mop.set_defaults(mode="mop")
    # Alias used in speech: "wash the living room floor"
    wash = add_room_cmd("wash", "Alias for mop")
    wash.set_defaults(mode="mop")

    remap = sub.add_parser("remap", help="Start a full mapping run (app_start_build_map)")
    remap.add_argument("--dry-run", action="store_true", help="Show what would be sent, do not start a remap")
    remap.add_argument("--confirm", action="store_true", help="Required to actually start a remap")

    arm = sub.add_parser("watch-arm", help="Arm the one-shot 75%% dock mop watcher")
    arm.add_argument("--threshold", type=int, default=75, help="Battery percent that starts the mop job (default 75)")
    sub.add_parser("watch-disarm", help="Disarm the battery watcher and disable its scheduled task")
    sub.add_parser("watch-status", help="Show watcher state, task, and live vacuum status")
    poll = sub.add_parser("watch-poll", help="One poll of the battery watcher (used by the scheduled task)")
    fo_arm = sub.add_parser("follow-on-arm", help="Queue a vacuum-only follow-on of named rooms after the current segment clean")
    fo_arm.add_argument("rooms", nargs="?", default="closet and master bathroom", help="Room names that must match live map names exactly")
    sub.add_parser("follow-on-disarm", help="Cancel the queued follow-on vacuum")
    sub.add_parser("follow-on-status", help="Show follow-on state, task, and live vacuum status")
    sub.add_parser("follow-on-poll", help="One poll of the follow-on vacuum (used by the scheduled task)")

    poll.add_argument("--dry-run", action="store_true", help="Evaluate the trigger but do not start a clean or send dock")
    poll.add_argument("--simulate-battery", type=float, default=None, help="Pretend the battery is this percent (testing)")
    poll.add_argument("--simulate-docked", type=lambda s: s.lower() in {"1", "true", "yes"}, default=None)
    poll.add_argument("--simulate-in-cleaning", type=int, default=None)
    poll.add_argument("--simulate-phase", choices=["running", "returning", "dock_sent"])
    poll.add_argument("--job-ended-ago", type=int, default=None, help="Seconds ago the job ended (follow-up tests)")

    for name, help_text in (
        ("stop", "Stop the current job"),
        ("pause", "Pause the current job"),
        ("dock", "Send the vacuum back to the dock"),
    ):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("--dry-run", action="store_true")

    # begin jarvis-roborock-20261128 argparse
    sub.add_parser("features", help="Read-only app-like snapshot: routines, rooms, DND, child lock, modes")
    sub.add_parser("routines", help="List account routines (read-only)")
    rr = sub.add_parser("run-routine", help="Start a routine by its account id")
    rr.add_argument("--id", required=True, help="Routine id from the routines command")
    rr.add_argument("--dry-run", action="store_true")
    for name, help_text in (
        ("locate", "Play a locate sound (FIND_ME)"),
        ("spot", "Start a spot clean where the robot is now"),
        ("empty", "Empty the dustbin at the dock"),
        ("wash-mop", "Wash the mops at the dock"),
        ("stop-wash", "Stop a dock mop wash"),
        ("dry-mop", "Start mop drying at the dock"),
        ("stop-dry", "Stop mop drying"),
    ):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("--dry-run", action="store_true")
    for name, help_text in (
        ("set-fan", "Set suction / vacuum mode"),
        ("set-water", "Set mop water flow"),
        ("set-mop-route", "Set mop route"),
        ("set-cleaning-mode", "Set vacuum, mop, or vac_and_mop"),
    ):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("--value", required=True, help="Mode name or numeric code")
        p.add_argument("--dry-run", action="store_true")
    for name, help_text in (
        ("set-child-lock", "Enable or disable the child lock"),
        ("set-dnd", "Enable or disable Do Not Disturb (keeps the existing window)"),
    ):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("--enabled", required=True, help="1/0, true/false, on/off")
        p.add_argument("--dry-run", action="store_true")
    # end jarvis-roborock-20261128 argparse

    return parser


async def async_main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    command = args.command

    try:
        if command == "login":
            return await cmd_login(args)
        if command == "logout":
            return await cmd_logout(args)
        if command == "status":
            return await cmd_status(args)
        if command == "rooms":
            return await cmd_rooms(args)
        if command == "scan":
            return await cmd_scan(args)
        if command == "map":
            return await cmd_map(args)
        if command in {"clean", "mop", "wash"}:
            if command == "clean":
                args.mode = None
            return await cmd_clean(args)
        if command == "remap":
            return await cmd_remap(args)
        if command == "stop":
            return await cmd_simple(args, "APP_STOP", "stop")
        if command == "pause":
            return await cmd_simple(args, "APP_PAUSE", "pause")
        if command == "dock":
            return await cmd_simple(args, "APP_CHARGE", "dock")
        if command == "watch-arm":
            return await cmd_watch_arm(args)
        if command == "watch-disarm":
            return await cmd_watch_disarm(args)
        if command == "watch-status":
            return await cmd_watch_status(args)
        if command == "watch-poll":
            return await cmd_watch_poll(args)
        if command == "follow-on-arm":
            return await cmd_follow_on_arm(args)
        if command == "follow-on-disarm":
            return await cmd_follow_on_disarm(args)
        if command == "follow-on-status":
            return await cmd_follow_on_status(args)
        if command == "follow-on-poll":
            return await cmd_follow_on_poll(args)
        # begin jarvis-roborock-20261128 dispatch
        if command == "features":
            return await cmd_features(args)
        if command == "routines":
            return await cmd_routines(args)
        if command == "run-routine":
            return await cmd_run_routine(args)
        if command in {"locate", "spot", "empty", "wash-mop", "stop-wash", "dry-mop", "stop-dry"}:
            return await cmd_dock_extra(args)
        if command in {"set-fan", "set-water", "set-mop-route", "set-cleaning-mode"}:
            return await cmd_set_mode(args)
        if command in {"set-child-lock", "set-dnd"}:
            return await cmd_set_switch(args)
        # end jarvis-roborock-20261128 dispatch
        return emit_error(f"Unknown command {command}")
    except KeyboardInterrupt:
        return emit_error("Interrupted")
    except Exception as exc:  # noqa: BLE001
        return emit_error(str(exc), command=command, type=type(exc).__name__)


def main() -> int:
    # aiomqtt/paho needs SelectorEventLoop on Windows. The default ProactorEventLoop
    # raises NotImplementedError from add_reader/add_writer/remove_writer.
    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    return asyncio.run(async_main())


if __name__ == "__main__":
    sys.exit(main())
