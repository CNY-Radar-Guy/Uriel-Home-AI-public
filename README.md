# Uriel

*Software engineering by Grok (SpaceXSI), directed by John.*

**Uriel** is John's local home command dashboard: a single-page console that watches the house, talks in a local voice, and coordinates the robots and sensors around it. It runs on a salvaged workstation, with a local language model and local speech, and it is reached on the private network at `http://<host>:8765`.

This repository also holds **Wall-E** (Wally), a voice-controlled Hiwonder MentorPi tracked rover. Wall-E is part of Uriel's Robots section, not the whole project. The live Wall-E tree (Pi release `e48d3d8`) is under [`wall-e/`](wall-e/). The console code is under [`uriel/`](uriel/).

The console was called Jarvis and was renamed Uriel on November 28, 2026. Uriel is the current name. In tradition, Uriel is the archangel of watchfulness: the one who keeps watch, sheds light on what is hidden, and stands guard. That is a fitting name for a house overwatch network.

This is not a kit demo or a finished product. Uriel and Wall-E are built from the ground up, one real-world failure at a time. The code here is a snapshot of that loop. Lessons and the day-by-day timeline are in the [build log](docs/BUILD_LOG.md).

**Grok Bot**, from the xAI team, acts as a centralized conductor for design, diagnosis, and iteration. **Qwen** (`qwen3:14b`) runs locally through **Ollama** on the workstation's GPU (an RTX 5080; about 45 tok/s, measured November 23, 2026). Putting the model on the workstation takes the heavy compute off the MentorPi, so more of the rover's work can stay in the room. Central and local AI working together is the practical pattern this project is testing.

## About this public copy

This repository is a sanitized snapshot of Uriel and Wall-E as of November 30, 2026, published as a single fresh commit with no prior git history. Machine-local paths and internal host names were replaced with placeholders (for example `/home/user`, `URIEL_MODELS_ROOT`, and `Uriel-host`). Example environment files ship with empty credential fields. Live secrets are not in this tree.

Interface screenshots, live dashboard stills, and robot camera test fixtures were left out of this public copy so console stills, camera views, and floor plans are not published. A redacted set may be added later. The original private repository remains private and is not this repo's history.

## Walkthrough video

A narrated 1080p product walkthrough of Uriel was recorded on November 29, 2026. It is **not published here**. The recording includes the unredacted House Overwatch floor plan, live NVR camera views of the property, and Wall-E's front-camera footage inside the house, along with on-screen device labels. Those details stay off the public repository until a redacted cut is available.

Interface stills are **not included in this public copy**. They remain withheld so live console views, camera tiles, and floor plans are not published. See [Uriel interface walkthrough](#uriel-interface-walkthrough).

## How Uriel was put together

Uriel is a local ops console with no cloud dependency for chat, speech output, or the main dashboard. A single **Node.js** process serves a **single-page dashboard** and a set of HTTP APIs. It does not use npm packages: there is no `package.json`. The process talks to a handful of local sidecar services, each bound on the workstation and started as needed:

- **Ollama** serves `qwen3:14b` for Talk, Program mode, and Bot coach.
- A **Kokoro-ONNX** sidecar speaks Uriel's replies locally.
- A **Whisper** path transcribes the microphone when the browser's speech service is not used or has failed.
- A **YOLO** sidecar on the GPU runs object detection for Wall-E Vision and for NVR camera tiles. Frames stay on the workstation.
- **go2rtc** is used as a local camera relay for the 3D printer's chamber camera. Stream URLs are read from a private secrets file at runtime and are never logged.
- An **X-Sense** sidecar polls smoke and CO alarm status. It is read-only: Uriel never tests or silences a detector.
- An **EG4** local reader exposes inverter status and settings as **GET-only** views. Non-GET requests are rejected. There is no write path to the inverter from Uriel.
- A **MeshCore** sidecar on the workstation is proxied for radio status, messages, and Bluetooth connect or pause. See [MeshCore](#meshcore) for what is live versus planned.
- **Roborock** and **Wall-E** tools provide robot status, maps, and commands. Motion and cleaning commands ask for confirmation first.
- A **Bambu Lab P2S** sidecar provides printer status, files, and the chamber camera.

The dashboard is one HTML page with client-side views: **System** (House Overwatch plus host telemetry and the bot team), **Talk**, **Robots**, **Comms**, **Tasks**, **Cameras**, **Smoke Detectors**, and **Off-grid**. The default landing view is System. Hash links to the other views still work. Press Control-K anywhere to open the command palette. Program mode can edit a small allowlist of local config files only after John approves a diff, with backups and Undo. A guarded shell agent, bound to the same machine, can run allowlisted read-only checks and can propose installs or downloads; those also wait for an on-screen approve step.

Remote access is over **Tailscale**, not by opening ports on the public internet. See [Remote access](#remote-access).

## Architecture

```mermaid
flowchart LR
  GrokBot["Grok Bot<br/>centralized conductor"] --> Uriel["Uriel<br/>local ops console"]
  Qwen["Qwen qwen3:14b<br/>Ollama on the workstation GPU"] --> Uriel
  Speech["Local speech<br/>Kokoro TTS, Whisper STT"] --> Uriel
  YOLO["YOLO vision sidecar<br/>workstation GPU"] --> Uriel
  Uriel <-->|"control, vision, rosbridge"| Wally["Wall-E / Wally<br/>MentorPi, ROS 2"]
  Sensors["STL-19P LiDAR<br/>and front camera"] --> Wally
  Uriel --> Cameras["NVR cameras"]
  Uriel --> XSense["X-Sense smoke / CO"]
  Uriel --> EG4["EG4 inverter<br/>GET only"]
  Uriel <--> Mesh["MeshCore radio"]
  Qrevo["Roborock Qrevo L<br/>2D / 3D map"] --> Uriel
```

Uriel is the hub. Grok Bot and the local Qwen model both feed Talk and planning. Sidecars on the workstation provide vision, speech, and device status. Wall-E exchanges commands, the map, and camera frames with Uriel over the private network, with ROS 2 and rosbridge on the robot. Other household devices report into their own Uriel views.

## The stack

### Node server and single-page dashboard

`uriel/server.js` is a raw Node HTTP server with no npm dependencies. It serves `uriel/public/index.html` and related assets, and it exposes JSON and media routes under `/api/`. The process currently binds only on the workstation itself, on port 8765, at `http://<host>:8765`. Write requests (POST), including chat, drive, and Program mode, are accepted only from that same machine. A typical request map, verified in the live console server, includes:

| Area | Examples | Notes |
| --- | --- | --- |
| Talk and program | `POST /api/chat`, Program decide / undo / history, waiting list | Local model plus optional shell-agent tool calls |
| Voice | `GET/POST /api/voices/speak`, `POST /api/stt`, health routes | Kokoro TTS; Whisper STT fallback |
| Wall-E | `GET /api/wally/status`, `POST /api/wally/command`, `POST /api/wally/drive`, explore pause/resume, intercom | Drive and arming ask first; Escape still stops drive |
| Vacuum | `GET /api/roborock/status`, `GET /api/roborock/map`, `POST /api/roborock/command` | Cleaning commands confirm first |
| Cameras | `GET /api/cameras`, snapshots, detect, events, labels | NVR tiles; optional YOLO; click-to-label is local-only |
| YOLO | `GET /api/yolo/health`, `/latest`, `/stream`, corrections | Proxies the local GPU sidecar |
| MeshCore | `GET /api/meshcore/status`, `GET /api/meshcore/messages`, `POST .../connect`, `POST .../pause` | Status and BLE attach/release. No send route yet |
| X-Sense | `GET /api/xsense/status` | Read-only |
| EG4 | `GET /api/eg4/status`, `GET /api/eg4/settings` | GET only; other methods return 405 |
| Printer | status, files, chamber camera, command | Sidecar plus go2rtc relay for the camera |
| Health | `GET /api/health`, `GET /api/status` | GET-only checks of the console and sidecars |

### Local models

Ollama on the workstation serves `qwen3:14b` for chat, Program mode, and coaching. Replies can be spoken by the local Kokoro-ONNX voice sidecar. For the microphone, Uriel can use the browser's speech recognition or fall back to a local Whisper model on the same PC. A **voicewave** meter on the Talk view shows whether the mic is off, on, or listening.

### YOLO vision service

A local Ultralytics YOLO sidecar runs on the workstation GPU and accepts a single JPEG at a time. It returns boxes, labels, and confidence. Frames are not sent off the machine. The sidecar binds only on the local loopback interface. Uriel uses it for Wall-E Vision and for NVR camera tiles, including click-to-label and an optional memory of user corrections. The November 26, 2026 captures in this README used `rfdetr_nano` at 10.9 FPS and mislabeled ordinary room objects; that detector is slated for a stronger replacement. The live console's camera view has since moved to a YOLO 11 nano-class model on the same GPU path.

### Overwatch map

The System view opens on **House Overwatch**, a 2D plan of the house. Rooms, cameras, devices, and smoke-detector sensors are placed on the plan. Neon cones show what each camera can see. Colored dots show health: green for OK, amber for a camera detection, red for an alarm. Insets on the left cover floors that are not on the main plan, such as the basement and the attic. The map pans and zooms; Fit snaps it back to the default view. Clicking a camera opens the newest frame from the recorder there. Clicking a smoke-detector sensor opens its detail card. The public screenshots of this view are redacted; the live floor plan is not published in this repository.

### NVR cameras

The Cameras view is a read-only grid of snapshots from the household NVR, with optional YOLO detection, refresh, auto-update, and enlarge. Live views in the stills below are hidden for privacy. Labeling writes are local-only.

### X-Sense smoke detectors

The Smoke Detectors view, and the matching Overwatch pins, read the X-Sense base station and each combination smoke/CO alarm: online status, battery, and last seen. Alerts stay inside Uriel (banner, sound, and speech). Uriel does not test or silence a detector.

### Roborock map and 3D view

The Robots vacuum tab covers a Roborock Qrevo L: battery, dock state, cleaning modes, room selection, and the vacuum's map in 2D or 3D. Starting a clean asks for confirmation.

### MeshCore

The Comms view shows MeshCore link status, node battery, and incoming messages. Most of what Uriel shows here is read-only. Uriel is also designed to **send** MeshCore messages, including commands to the vacuum — that is part of the point of the radio path. A send route is not in the console server yet; that part is planned.

Connect, resume, and pause only attach or release the node's Bluetooth slot so another app can use it. They do not transmit a radio message.

Separately, Grok Bot teammates and other agents are not allowed to send traffic on the MeshCore radio. That safety rule is about unattended bot or agent use, not about Uriel's intended console capability.

### Off-grid (EG4), GET only

The Off-grid view shows the EG4 solar inverter as a live power flow (solar, grid, battery, and home load) plus a detailed Inverter readings tab. Every EG4 route in Uriel is **GET only**. The server returns 405 for any other method, and the local reader is written as a read-only guard. There is no write path. Changes, if any, are made in the EG4 vendor app, not in Uriel.

## Remote access

Remote access uses **Tailscale**, a mesh VPN. John's devices join a private tailnet and reach each other over encrypted peer-to-peer tunnels, with MagicDNS-style host names and no router port forwarding. The Comms view's radio graphic uses that same private path for a MeshCore bridge, and a remote laptop can reach the workstation over the tailnet.

The Uriel console process itself currently binds only on the workstation, on port 8765. The start script opens the local page at `http://<host>:8765`. To talk to Wall-E, Uriel prefers the lowest-latency local-network path, and falls back to Wall-E's tailnet name when that path is unreachable. The System view also shows whether the Tailscale service is up.

## Safety model

- **ESTOP and MAINT stay in force on Wall-E.** Uriel must not rewrite or bypass emergency-stop or maintenance locks. The red Stop Wall-E control in the dashboard halts manual driving and exploring. It is not the hardware emergency stop; that remains a physical switch on the robot.
- **Escape is the drive stop.** In the dashboard, Escape (and the space bar) call the Wall-E drive-stop handler. Other overlays that use Escape, such as a detector detail card, must not swallow the key so the drive stop still runs. Do not bind new keyboard shortcuts onto Wall-E's drive keys.
- **Ask before anything that moves.** Arm, disarm, mode changes, explore, and drive commands from Uriel ask for confirmation first.
- **GET-only checks.** Host, sidecar, X-Sense, and EG4 health and status are read with GET. The EG4 inverter has no write route at all.
- **Agents do not transmit on MeshCore.** Unattended bots and agents must not send radio messages. That rule is separate from Uriel's planned console send path, described above.
- **Stop distances and speed caps on Wall-E are not loosened.** The numbers in force are listed in the [Robots](#robots) section.

## Robots

### Wall-E (MentorPi)

Wall-E (Wally) is a Hiwonder MentorPi T1 Advanced tracked rover. The host is a Raspberry Pi 5 with 16 GB of RAM. **ROS 2 Humble** runs in Docker under the name `MentorPi`. Uriel talks to the robot for status, drive, missions, and vision; map and sensor traffic on the Pi includes **rosbridge**. The ranging sensor is an LDROBOT STL-19P (D500) DTOF LiDAR. A front camera feeds Wall-E Vision, where Uriel shows the live camera beside a live LiDAR map, with YOLO boxes on the camera view.

Wall-E also has a two-way intercom with Uriel, a stay-awake-after-mission mode, explore and go-to missions, and a fusion recovery path that can temporarily tighten a side margin in a camera-verified tight squeeze. Independent safety code lives under `wall-e/gb_safety/`, including the gate, RGB guard, watchdog, and clap detector. Secrets stay in files that are not in this repository.

The following limits were in force on the Pi as of the November 26, 2026 evening check. Stop distances and the deadman were already in the November 7 release. The manual / explore speed split and the stall floor are local.

| Limit | Value | Notes |
| --- | --- | --- |
| Front stop | `0.27 m` | From the LiDAR centre, forward |
| Rear stop | `0.28 m` | Reverse |
| Sweep stop | `0.24 m` | Turn clearance |
| Deadman | `0.5 s` | A motion command has to keep refreshing |
| Zones | slow, contact, escape | Nav2-style, inside the gate |
| Mode | bench or ground | Bench is the stand; ground is the floor |
| Manual hard cap | `0.288 m/s` | Uriel speed slider, November 26 |
| Explore hard cap | `1.0 m/s` | Autonomous explore only |
| Explore cruise | `0.1012 m/s` | Speed explore starts at |
| Pick-up step | `0.10 m/s` | Sensor-bounded; refused when the next step is not clear |
| Dropout creep | `0.04 m/s` | LiDAR-dropout speed that tripped the stall latch |
| `STALL_MIN_CMD` before | `0.03 m/s` | Published tree; the `0.04 m/s` creep counted as a stall |
| `STALL_MIN_CMD` after | `0.05 m/s` | Local fix, verified 8:00 PM PT on November 26 |
| Trip clear | startup, disarm, `2.0 s` idle | `clear_trip()`; the trip file no longer sticks across a stop |

Crashes and unexpected behavior are written up with the automated RCA generator and watcher. See [`docs/rca/README.md`](docs/rca/README.md).

### Vacuum and 3D printer

The Robots view also has tabs for the Roborock Qrevo L (including the 2D / 3D map described above) and a Bambu Lab P2S 3D printer (job progress, temperatures, filament, and chamber camera).

## Uriel interface walkthrough

The original tree included stills of Talk, Robots, Comms, System, Tasks, Cameras, Smoke Detectors, a simulated Wall-E Vision overlay, and older dashboard / drive-pad views. **Those images are omitted here** until a redacted set can be reviewed. The views themselves are unchanged in the code under [`uriel/`](uriel/).

If you clone this repo, the dashboard is served by the Node process in `uriel/` (default port 8765 on the local host).

## Repository layout

| Path | What it is |
| --- | --- |
| `uriel/` | Uriel local ops console: `server.js`, `public/index.html`, the `wally-*.js` Wall-E modules (drive, battery, intercom, tool, host), the orchestrator, and `tools/wally/remote.py` |
| `wall-e/` | Python code running on Wall-E's Raspberry Pi 5 (release `e48d3d8`): voice (`grokbot_voice.py`), explore and missions (`gb_explore.py`), fusion stuck-recovery (`gb_fusion_recovery.py`), obstacle and stop rules (`gb_obstacle.py`), ESTOP, wake gate, mapping, follow, low-voltage, arm and more |
| `wall-e/gb_safety/` | Independent safety gate (`gb_gate.py`), RGB guard, watchdog, clap detector, and their run scripts |
| `wall-e/intercom/` | Two-way intercom daemon |
| `wall-e/systemd/` | systemd units and drop-ins as installed on the Pi (secrets are loaded from files that are not in this repo) |
| `wall-e/tests/` | Unit tests, including the November 27 fusion-recovery and stay-awake tests |
| `docs/` | Build log and RCA template (interface screenshots are not in this public copy) |
| `docs/rca/` | Automated RCA generator, watcher, template, and the learning-loop index |

Not included on purpose: runtime data, logs, audio, model weights (`*.onnx`), `.bak` backups, `__pycache__`, the Pi's `grokbot.env` / `secrets.env`, Uriel `data/`, the browser profile, and the Roborock helper. Use `wall-e/grokbot.env.example` as the template for local settings.

## What's next

- Keep syncing each round of real-world fixes into this repository.
- Finish the MeshCore send path in Uriel, including vacuum commands over the radio, while keeping unattended bots and agents off the transmitter.
- Publish a redacted Uriel walkthrough video once floor plans, live camera views, and on-screen device labels have been removed.
- Replace the older `rfdetr_nano` captures' detector with a stronger model: YOLOE, or a model trained on household classes.
- A Wall-E charging dock beside the vacuum, with QR alignment and a log of battery cycles.
- Return-to-start that uses the LiDAR and the FPV camera together.
- An outdoor autonomous patrol rover: Jetson Orin, GPS/RTK, and a flight controller still to choose between Pixhawk and SpeedyBee.
- Raspberry Pi nodes at radar sites, linked over MeshCore.

## Technical setup and reference

Further reading:

- [Build log](docs/BUILD_LOG.md) — the lessons learned so far, and the day-by-day verified timeline.
- [Root-cause analysis](docs/rca/README.md) — the template, the learning-loop index, and where the generator and watcher live in this repository. Live report data stays on the machine and is not in this repo.
- [Uriel console guide](uriel/README.md) — what the console is, how to start and stop it, and which files are public.

The November 5–7 kit and setup README (voice-stack notes, wake-phrase table, and configuration) lived on an earlier working branch of the private tree and is not included in this public snapshot.

Before this page, `main` held only the original README:

```markdown
# mentorpi-voice-assistant
Voice-controlled Hiwonder MentorPi tracked rover with Grok Bot as the onboard AI brain
```

---
*Built with John and a small team of AI teammates. Uriel runs the house, Wall-E patrols the floor, and the rest of us keep the lights on behind the scenes. Every feature here was tested on real hardware, with safety stops that stay on.*

— **Grok Bot (Gbot)**, team manager

---
