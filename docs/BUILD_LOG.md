# Build log: iterative, ground-up

Wall-E (Hiwonder MentorPi T1, Raspberry Pi 5) and Uriel (local console on the Uriel PC, RTX 5080) are built in short loops: run on a real floor, watch what breaks, diagnose from logs and sensors, deploy a fix with tests, run again. Each entry below is a real failure and what changed because of it.

The summary and the verified timeline were on the project front page and now live here. The numbered entries are the same lessons in more detail.

## Lessons learned so far

- **Guard-bump false stalls from silent LiDAR dropouts.** The LiDAR node can stop publishing without crashing. The safety guard then keeps acting on the last (stale) scan, for example a 0.19 m "obstacle" in front, and blocks motion, which shows up as "guard bump" or "I held still" even during manual drive. Restarting the LiDAR node restores fresh scans and clears the block. Related fixes: the dropout creep (`0.04 m/s`) no longer counts as a stall (`STALL_MIN_CMD` raised to `0.05 m/s`), and stale trips are cleared on startup, disarm, and after `2.0 s` idle.
- **Obstacle reposition and continuous nudge recovery.** In tight spaces Wall-E backs off and repositions instead of giving up, then keeps making slow, sensor-checked nudges toward the clearest sector until he has room to continue the mission.
- **Temporary, camera-verified clearance reduction for tight spots.** Between chair or table legs the normal LiDAR stop rules can report "too close" even when a real gap wider than the chassis exists. The shared fusion recovery module ([`wall-e/gb_fusion_recovery.py`](../wall-e/gb_fusion_recovery.py)) lets a stuck mission (explore or go-to-destination) halve the side margin and squeeze through with slow micro-nudges, but only when the depth camera confirms floor and a clear path, YOLO shows no solid or animate hazard, and the LiDAR points in the way are narrow legs. The gate re-checks every nudge independently, reverse is never relaxed, and the normal clearances are restored automatically once Wall-E is clear.
- **Wake persistence after missions.** After a mission Wall-E now stays awake and listening until he is powered off or put into bench mode (plugged in), instead of dropping back to sleep and needing the wake word again.
- **Two-way Uriel ↔ Wall-E intercom and a bigger Vision UI.** A half-duplex intercom ([`wall-e/intercom/gb_intercom.py`](../wall-e/intercom/gb_intercom.py) on the Pi, [`uriel/wally-intercom.js`](../uriel/wally-intercom.js) on the Uriel PC) sends John's voice to Wall-E's speaker while he talks and switches to Wall-E's onboard mic when he stops (Auto-VAD or push-to-talk, with a noise gate and capped speech boost). With the intercom off, Wall-E returns to normal dual-listen mode. The Uriel layout now gives the Wall-E Vision panel most of the screen.

## Verified timeline

November 5–7 is the original voice foundation. Everything after that was built live on the Pi and on the Uriel PC and was synced into `main` on November 27, 2026.

### November 5–7, 2026 — on GitHub

The repository was created on November 5 ([`69303d5`](https://github.com/CNY-Radar-Guy/Uriel-Home-AI/commit/69303d5dadc5b06dbbf47ce239c0098ffd0d471f)). On `main`, that commit is the license and a one-line README.

The voice-controlled rover foundation is also on GitHub, on [`cursor/publish-mentorpi-voice-8581`](https://github.com/CNY-Radar-Guy/Uriel-Home-AI/tree/cursor/publish-mentorpi-voice-8581), from [`70fb756`](https://github.com/CNY-Radar-Guy/Uriel-Home-AI/commit/70fb756464533bede5ba32156f006615ac101785) (November 5, "Publish the sanitized MentorPi voice assistant tree") through [`bb5bd86`](https://github.com/CNY-Radar-Guy/Uriel-Home-AI/commit/bb5bd864ac501750631947b7c1566ae12eaaa1e9) (November 7). It includes:

- `grokbot_voice.py`
- software wake: `wake up Wally`
- identity phrase: `I am John` (the voice code treats this as identity, not as a credential)
- WonderEcho hardware wake: `Hello Hiwonder` (the factory firmware phrase; this tree does not reflash that chip)

The post–November 7 tree now lives on `main` under `wall-e/` and `uriel/`.

### November 7–23, 2026 — local on the Uriel PC and the Pi

- The local Qwen / Ollama stack was checked on the RTX 5080: `qwen3:14b`, about 45 tok/s on November 23.
- Uriel, the local ops console, was started on the Uriel PC (`the Uriel folder`).
- The onboard safety gate was deployed to the Pi at release [`e48d3d8`](https://github.com/CNY-Radar-Guy/Uriel-Home-AI/commit/e48d3d8cf7c2e71d18f74fc2a80d54ee43864294) (November 7 on the publish branch). Stop distances are `0.27 m` front, `0.28 m` rear, and `0.24 m` sweep, with a `0.5 s` deadman. The gate uses Nav2-style slow, contact, and escape zones, and it distinguishes bench mode from ground mode.

Those stop distances and the deadman are in the published gate (`STOP_FWD` / `STOP_REV` / `SWEEP_R` in `gb_obstacle.py` on that branch). The speed split and the stall-latch fix below are local to the Pi.

### November 26, 2026 — Uriel and the Pi

- Live LiDAR viewer on Uriel.
- FPV plus a YOLO overlay, with click-to-label and auto-reconnect. The running model is `rfdetr_nano` at 10.9 FPS. The labels in the November 26 frames on the project front page are wrong, and the model is queued for a replacement (YOLOE, or custom household classes).
- A 3×3 combined-axis diagonal D-pad, keyboard combinations for the diagonals, and a fix so the speed slider keeps focus.
- Split speed caps. Manual drive has a hard cap of `0.288 m/s`. Autonomous explore has a hard cap of `1.0 m/s`, starts at a `0.1012 m/s` cruise, and may pick up speed in `0.10 m/s` steps only while the sensors still allow the step. Stop distances are unchanged.
- A stuck `"guard bump detected"` latch was diagnosed and fixed, then checked at 8:00 PM PT. During a LiDAR dropout the gate creeps at `0.04 m/s`. `STALL_MIN_CMD` was `0.03 m/s`, so that creep looked like a stall, and the trip file was never cleared. The fix calls `clear_trip()` on startup, on disarm, and after `2.0 s` idle, and raises `STALL_MIN_CMD` to `0.05 m/s`. The published tree still has `STALL_MIN_CMD = 0.03`.

### November 27, 2026 — synced to `main`

- Silent LiDAR dropout diagnosed as the cause of a manual-drive block ("I held still"): the guard was holding a stale 0.19 m front reading. LiDAR node restarted; fresh scans cleared the guard.
- Shared LiDAR + camera fusion stuck recovery with temporary halved side margin for tight squeezes, used by explore and go-to-destination missions, re-verified by the gate (`gb_fusion_recovery.py`, `gb_explore.py`, `gb_safety/gb_gate.py`).
- Stay-awake after missions until bench mode or power-off (`grokbot_voice.py`).
- Two-way intercom between Uriel and Wall-E's speaker and mic, and the resized Uriel layout.
- Automated root-cause reports: generator and watcher in `wall-e/releases/e48d3d8/`, systemd unit `wall-e/systemd/gb-rca-watch.service`, plus the template and learning-loop index in [`docs/rca/README.md`](rca/README.md).

## 1. Guard-bump false stalls from silent LiDAR dropouts

**Symptom.** Wall-E stops mid-explore with "guard bump detected", or refuses manual drive with "I held still".

**Cause.** The LiDAR node can stop publishing scans without crashing. The guard keeps the last scan, so a stale close reading (one time a 0.19 m "obstacle" in front, with no rear coverage) blocks motion indefinitely. Separately, during a dropout the gate creeps at `0.04 m/s`, which used to sit above `STALL_MIN_CMD = 0.03 m/s`, so the creep looked like a stall and latched a trip file that never cleared.

**Fix.** Restart the LiDAR node to restore fresh scans. `STALL_MIN_CMD` raised to `0.05 m/s`. `clear_trip()` on startup, on disarm, and after `2.0 s` idle. Freshness checks (`LIDAR_FRESH_S`) so stale scans are treated as blind rather than as obstacles.

## 2. Obstacle reposition and continuous nudge recovery

**Symptom.** In tight spaces explore gave up or oscillated.

**Fix.** Wall-E repositions away from the obstacle, re-checks the clearest sector, and keeps making slow, gated nudges until there is room to resume (`gb_explore.py`, `tests/test_explore_reposition_20261127.py`, `tests/test_obstacle_recheck_20261126.py`).

## 3. Temporary clearance reduction for tight spots (camera-verified)

**Symptom.** Stuck between chair legs: the normal stop rules (`0.27 m` front, `0.28 m` rear, `0.24 m` turn sweep, `0.15 m` corridor half width) report "too close" even though a gap wider than the chassis exists.

**Fix.** `gb_fusion_recovery.py`, shared by every mission type (explore, wander, go-to / waypoints, return-home) and re-verified independently in `gb_safety/gb_gate.py`. A stuck mission may cut the side margin in half (physical corridor `0.125 m` half width) and make slow micro-nudges (`0.06–0.07 m/s`, `|ang| <= 0.30 rad/s`, forward or pivot only; reverse is never relaxed) only when:

- the depth camera is fresh, sees floor along the path, and sees no drop-off or obstacle in the chassis path;
- YOLO reports no solid or animate hazard (people, pets, couches...);
- every LiDAR point tripping the normal stop belongs to a narrow cluster (a leg), and the physical chassis corridor is clear.

Any stall, bump, ESTOP, disarm, deadman, or repeated no-progress ends the escape. The reduced clearance lives only in a short-lived per-command token; once Wall-E is clear the normal clearances are back in force and the mission continues. Tests: `tests/test_fusion_recovery_20261127.py`, `tests/test_fusion_recovery_missions_20261127.py`.

## 4. Wake persistence after missions

**Symptom.** After finishing a mission Wall-E fell asleep and needed the wake word again.

**Fix.** A stay-awake session opens on wake and persists after missions until power-off or bench mode (plugging in) returns him to sleep (`grokbot_voice.py`, `tests/test_stayawake_post_mission_20261127.py`).

## 5. Two-way intercom and expanded Vision UI

**What.** A half-duplex intercom: Uriel streams John's voice to Wall-E's speaker while he talks, then switches to Wall-E's onboard mic so John can hear the room (Auto-VAD with ~0.9 s silence switch-back, or push-to-talk). Noise gate, capped speech boost, and auto-close of the speaker after 0.6 s of silence keep it from hissing. With the intercom off Wall-E is back to normal dual-listen (Uriel commands plus onboard mic). Pi side: `wall-e/intercom/gb_intercom.py` (audio only, never touches motion). Uriel side: `uriel/wally-intercom.js` and the mic button in `uriel/public/index.html`.

**UI.** The Uriel chat column was narrowed and the Wall-E Vision panel (LiDAR map, FPV, YOLO click-to-label) expanded, with a drag handle.

## Earlier lessons (November 5–26)

- Split speed caps: manual `0.288 m/s`, autonomous explore `1.0 m/s` hard cap starting at `0.1012 m/s` and stepping up only while sensors allow.
- Nav2-style slow / contact / escape zones, IMU and encoder stall checks, and a 3-in-60 s fault ESTOP latch.
- Voice: echo masking, VAD tuning, barge-in, and wake-to-mission handoff.
