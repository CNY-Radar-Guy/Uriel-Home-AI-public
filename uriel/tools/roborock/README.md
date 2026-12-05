# Roborock CLI for Uriel

Standalone command-line tool that lets a local assistant (Uriel) clean a
named room or start a full remap on the household Roborock vacuum. Wake-word
detection, speech-to-text, map saving, and multi-floor map management are
intentionally deferred. This folder is new and does not modify existing Uriel
files (`bots.json`, `server.js`, and so on).

Location on the Uriel PC:

```
%URIEL_ROOT%\tools\roborock
```

A copy of the project also lives on the agent box at `/workspace/roborock-jarvis`.

## What was discovered on the LAN

A read-only scan from the Uriel PC (`<pc-address>`) on 24 Nov 2026 found:

| Item | Value |
| --- | --- |
| Vacuum IP | `<vacuum-address>` |
| MAC | `<vacuum-mac>` (Beijing Roborock Technology) |
| Hostname | `roborock-vacuum-a168` |
| Consumer name | **Roborock Qrevo L** / device name **Roborock QX Revo Plus** (`roborock.vacuum.a168`) |
| Local API port | TCP **58867** is open |
| Protocol | V1 (standard robot vacuum), mop + multifunctional dock |

Give this address a DHCP reservation in the ASUS router (`RT-AX82U-1740`,
`<router-address>`) so the IP does not drift.

The same LAN also has an iRobot Roomba at `<address>`
(`Roomba-<device-id>.local`). This tool does not control it.

No clean or remap command was sent during setup. The Roborock account login confirmed the product as Roborock Qrevo L (device name Roborock QX Revo Plus). Early LAN discovery had mislabeled a168 as a QV 35A; the account product name is the one to use.

## How this actually talks to the vacuum (please read)

The `python-roborock` library (install with `pip install python-roborock`,
import name `roborock`) does **not** use a documented public "local HTTP API",
and the official Roborock app does **not** have a "Settings → Advanced → Local
Network Access" switch that turns third-party control on.

What the official app *does* have is an iOS **Local Network** permission, used
during Wi-Fi setup. That is unrelated to this CLI.

The real flow is:

1. **One-time cloud login** with your Roborock account email. Roborock emails
   a short code. The library uses that to fetch the device list, the **local
   key**, and the **room names** (room names live in cloud home data; the
   vacuum itself only stores numeric segment IDs).
2. After that, commands are sent **locally over TCP port 58867** when the
   vacuum is reachable on the LAN. MQTT/cloud is used as a fallback and for
   some metadata.
3. The vacuum still needs outbound internet access. If you fully isolate it
   from Roborock's servers, the robot itself disables the local interface.

So: keep the robot on the home Wi-Fi with internet access, allow the Uriel PC to
reach `<vacuum-address>:58867`, and complete the one-time login below. You do
not need to hunt for a local-API toggle in the app.

The package name on PyPI is `python-roborock`, not `roborock`.

## Prerequisites you still need to do

1. The vacuum should already be set up in the official **Roborock app** (not
   only Mi Home) on the same account you will log in with here.
2. Rooms should already be named on the saved map in the app (Living Room, and
   so on). This CLI maps those names to segment IDs.
3. Optionally reserve `<vacuum-address>` in the router.
4. Run the one-time login (next section). This tool will **not** read Gmail or
   Outlook for the code; you type it in.

## One-time login

In PowerShell:

```powershell
cd %URIEL_ROOT%\tools\roborock
.\roborock.ps1 login --email <your-account-email>
```

The command requests a code from Roborock, then prompts for it. Credentials
are stored locally at `credentials.json` (restricted to the Windows user
account) plus a device cache under `cache\`. Neither file is for sharing.

To confirm the vacuum afterwards (read-only):

```powershell
.\roborock.ps1 status
.\roborock.ps1 rooms
```

## Commands

All commands print a single JSON object on stdout (`ok: true/false`) so Uriel
can call this later. Prompts go to stderr.

```powershell
.\roborock.ps1 scan
.\roborock.ps1 status
.\roborock.ps1 rooms
.\roborock.ps1 clean "living room"
.\roborock.ps1 clean "kitchen and hallway" --repeat 2
.\roborock.ps1 mop "living room"          # also: wash "living room"
.\roborock.ps1 clean "living room" --dry-run
.\roborock.ps1 remap --dry-run
.\roborock.ps1 remap --confirm            # actually starts a full mapping run
.\roborock.ps1 stop
.\roborock.ps1 pause
.\roborock.ps1 dock
.\roborock.ps1 logout                     # deletes cached credentials
```

`clean` starts a segment clean of the named room(s) in whatever mode the robot
is already in. `mop` / `wash` first switches to mop-only (or vac-and-mop if
the model has no mop-only mode), then starts the same segment clean. Room
matching is case-insensitive and treats "the living room floor" as "Living
Room".

`remap` sends `app_start_build_map`. The robot should start from the dock,
explore with doors open, and return to the dock on its own. **This can replace
the current saved map** on a single-floor setup, which is why `--confirm` is
required. This CLI does not yet auto-save or manage multiple floors.

## Project layout

| Path | Purpose |
| --- | --- |
| `roborock_ctl.py` | The CLI |
| `roborock.ps1` | Convenience wrapper that uses the project venv |
| `requirements.txt` | `python-roborock>=7.32.0` |
| `venv\` | Project virtualenv |
| `python-runtime\` | Private Python 3.12.10 install (not added to PATH) |
| `credentials.json` | Created by `login` (gitignored) |
| `cache\` | Library connection cache (gitignored) |
| `tests\` | Offline room-matching tests |

## Recreating the environment

Python was not on PATH on the Uriel PC, so a private copy of Python 3.12.10 was
installed under `python-runtime\` (no system PATH change, no file
associations). To rebuild the venv:

```powershell
cd %URIEL_ROOT%\tools\roborock
.\python-runtime\python.exe -m venv venv
.\venv\Scripts\python.exe -m pip install --upgrade pip
.\venv\Scripts\pip.exe install -r requirements.txt
.\venv\Scripts\python.exe -m unittest discover -s tests -v
```

## Wiring this into Uriel later

Do not edit `bots.json` or `server.js` until that is explicitly requested.
When you are ready, have Uriel run this CLI and parse the JSON, for example:

- "wash the living room floor" → `roborock.ps1 mop "living room"`
- "clean the kitchen" → `roborock.ps1 clean "kitchen"`
- "remap the house" → `roborock.ps1 remap --confirm` (only after a clear ask)

After the account login, status and rooms confirmed a Roborock Qrevo L (device name Roborock QX Revo Plus) on the dock. Room names are always fetched live from the robot's current room mapping plus the Roborock account; the CLI never reuses a cached or local name list. Login credentials and network/connection info may still be cached. If a live room fetch fails, the command returns a clear error instead of falling back to old names. As of the live fetch when the watcher was armed (12:25 PM Pacific Time), the named rooms were Bedroom (1), Study1 (2), Bathroom (3), Living room (4), Master bedroom (6), and Corridor (7). There is still no segment 5 on the current map. "wash the living room floor" resolves live to a mop of Living room (segment 4).

## Uriel integration

Uriel on the Uriel PC can run this CLI through a dedicated `control_roborock` tool
(`%URIEL_ROOT%\roborock-tool.js`). Talk to Uriel in ordinary language:

- "clean the living room"
- "wash the living room floor" or "mop the kitchen"
- "dock the vacuum"
- "vacuum status" / "list the rooms"
- "remap" — Uriel will explain the risk and wait for you to confirm before it passes `--confirm`

There are also Vacuum status and Vacuum rooms buttons in the quick-command list.

Signing into the Roborock phone app is not enough. Until you run the one-time
CLI login below, Uriel will remind you to do that and will not start the robot.

## What was not done during setup

- No Roborock account login was performed.
- No clean, mop, wash, stop, dock, or remap command was sent to the robot.
- Map saving and multi-floor support were left for later.
- Wake word and microphone / STT were left for later.

## Live room names

Every `rooms`, `clean`, `mop`/`wash`, and watcher poll resolves rooms by fetching the robot's current map segments and the account's room names in that moment. There is no on-disk room-name cache. Connection/login caches are unchanged. A failed live fetch is an error.

## One-shot 75% mop watcher

When armed, a Windows Scheduled Task (`Uriel-Roborock-BatteryWatch`, every 2 minutes plus at logon, running as the logged-in user, independent of Uriel) polls the vacuum. If it is on the dock, charging, idle, error-free, and battery is at least 75%, it starts a mop-only clean of the rooms from the last job. If that last record has no segment list (for example a whole-home clean), it uses every live map segment and logs that fallback. If the vacuum is already in mop mode, it does not change the water setting.

This is one-shot: after a successful start it watches until `in_cleaning` is 0, then gives the robot a short window to return to the dock. If it is not docked or charging in time, it sends a single `app_charge` and disarms. It does not re-arm and does not start another clean. State is in `state/battery_watch.json`, the log is `logs/battery_watch.log`, and a lock file prevents overlapping polls.

Commands:

```
.\roborock.ps1 watch-arm
.\roborock.ps1 watch-arm --threshold 75
.\roborock.ps1 watch-status
.\roborock.ps1 watch-disarm
.\roborock.ps1 watch-poll --dry-run --simulate-battery 80
```

Or tell Uriel: "arm the mop at 75", "cancel the vacuum watcher", "watcher status".

To install or inspect the task directly:

```
.\register-watch-task.ps1 -Action install
.\register-watch-task.ps1 -Action status
.\register-watch-task.ps1 -Action disable
```
