"""Read-only probe of Qrevo L capabilities. Never starts a clean, routine, dock action, locate, or setting change."""
from __future__ import annotations

import asyncio
import json
import sys
from pathlib import Path
from types import SimpleNamespace

# Ensure we import the local CLI helpers
sys.path.insert(0, str(Path(__file__).resolve().parent))
from roborock_ctl import with_device, refresh_v1_status, status_payload  # type: ignore


def ser(obj):
    if obj is None or isinstance(obj, (str, int, float, bool)):
        return obj
    if isinstance(obj, dict):
        return {str(k): ser(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [ser(v) for v in obj]
    if hasattr(obj, "as_dict"):
        try:
            return ser(obj.as_dict())
        except Exception as exc:
            return {"_as_dict_error": str(exc), "_type": type(obj).__name__}
    if hasattr(obj, "__dict__"):
        return {k: ser(v) for k, v in vars(obj).items() if not k.startswith("_")}
    return str(obj)


async def safe(label, coro):
    try:
        return {"ok": True, "data": ser(await coro)}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": str(exc), "type": type(exc).__name__}


async def send_get(device, command_name):
    from roborock.roborock_typing import RoborockCommand
    cmd = RoborockCommand[command_name]
    return await device.v1_properties.command.send(cmd)


async def handler(device, manager=None):
    out: dict = {"protocol": None, "traits": [], "status": None, "options": {}, "reads": {}}
    props = device.v1_properties
    out["protocol"] = "v1" if props else ("other")
    out["device"] = {
        "name": getattr(device, "name", None),
        "duid": getattr(device, "duid", None),
        "model": getattr(getattr(device, "product", None), "model", None),
        "product": getattr(getattr(device, "product", None), "name", None),
    }
    if not props:
        return out
    await refresh_v1_status(device)
    out["status"] = status_payload(device)
    # trait names present
    names = [n for n in dir(props) if not n.startswith("_")]
    out["traits"] = sorted(n for n in names if not callable(getattr(props, n, None)))
    st = props.status
    def opts(fn):
        try:
            items = fn()
            return [getattr(i, "value", None) or getattr(i, "name", None) or getattr(i, "display_name", None) or str(i) for i in items]
        except Exception as exc:
            return {"error": str(exc)}
    out["options"] = {
        "cleaning_mode": opts(st.cleaning_mode_options),
        "fan": opts(st.fan_speed_options),
        "water": opts(st.water_mode_options),
        "mop_route": opts(st.mop_route_options),
        "fan_mapping": ser(getattr(st, "fan_speed_mapping", None)),
        "water_mapping": ser(getattr(st, "water_mode_mapping", None)),
        "mop_route_mapping": ser(getattr(st, "mop_route_mapping", None)),
    }
    # Routines (cloud GET)
    if getattr(props, "routines", None):
        out["reads"]["routines"] = await safe("routines", props.routines.get_routines())
    for trait_name in ("child_lock", "do_not_disturb", "mop_dryer", "dust_collection_mode", "wash_towel_mode", "smart_wash_params", "valley_electricity_timer", "led_status", "flow_led_status"):
        trait = getattr(props, trait_name, None)
        if trait is None:
            out["reads"][trait_name] = {"ok": False, "error": "trait not present on this device", "unsupported": True}
            continue
        if hasattr(trait, "refresh"):
            out["reads"][trait_name] = await safe(trait_name, trait.refresh())
            # refresh often returns None and mutates trait
            if out["reads"][trait_name].get("ok") and out["reads"][trait_name].get("data") is None:
                out["reads"][trait_name]["data"] = ser(trait)
        else:
            out["reads"][trait_name] = {"ok": True, "data": ser(trait)}
    # Read-only GET commands (no SET)
    for cmd in (
        "GET_CARPET_MODE",
        "GET_CARPET_CLEAN_MODE",
        "GET_CHILD_LOCK_STATUS",
        "GET_DND_TIMER",
        "GET_TIMER",
        "GET_SERVER_TIMER",
        "GET_CLEAN_SEQUENCE",
        "GET_CUSTOM_MODE",
        "GET_WATER_BOX_CUSTOM_MODE",
        "GET_DUST_COLLECTION_MODE",
        "GET_DUST_COLLECTION_SWITCH_STATUS",
        "APP_GET_DRYER_SETTING",
        "APP_GET_CARPET_DEEP_CLEAN_STATUS",
        "GET_CONSUMABLE",
    ):
        out["reads"][cmd] = await safe(cmd, send_get(device, cmd))
    # rooms if helper exists
    try:
        from roborock_ctl import fetch_live_rooms as flr
        rooms, meta = await flr(device, manager, live=True)
        out["reads"]["rooms"] = {"ok": True, "data": ser(rooms), "meta": ser(meta)}
    except Exception:
        try:
            from roborock_ctl import cmd_rooms  # noqa: F401
        except Exception:
            pass
        try:
            rooms_trait = props.rooms
            if hasattr(rooms_trait, "refresh"):
                await rooms_trait.refresh()
            out["reads"]["rooms"] = {"ok": True, "data": ser(getattr(rooms_trait, "rooms", None) or getattr(rooms_trait, "items", None) or rooms_trait)}
        except Exception as exc:
            out["reads"]["rooms"] = {"ok": False, "error": str(exc)}
    return out


async def main():
    args = SimpleNamespace(device=None, command="inspect-readonly")
    result_box = {}

    async def inner(device, manager=None):
        result_box["payload"] = await handler(device, manager)
        return 0

    code = await with_device(args, inner)
    payload = result_box.get("payload") or {"error": "no payload", "with_device_code": code}
    print(json.dumps(payload, indent=2, default=str))
    return 0


if __name__ == "__main__":
    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    raise SystemExit(asyncio.run(main()))
