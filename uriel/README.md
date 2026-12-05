# Uriel

Uriel is the local ops console for Wall-E. It runs on the Uriel PC, a salvaged workstation, and talks to a local Ollama model (`qwen3:14b`). The console was called Jarvis and was renamed Uriel on November 28, 2026. Uriel is the current name. The rename is the name only: the same console and the same features.

The server binds to localhost only. It is not reachable from the rest of the network. Chat, status, and Program mode run on this PC.

## Start and stop

- The **Uriel** desktop shortcut runs `start-uriel.ps1` and opens an app window.
- `start-uriel.ps1` starts the server if it is not already running, warms up `qwen3:14b`, and opens the local page. Add `-NoBrowser` to start the server only.
- `stop-uriel.ps1` stops the Uriel server only. Ollama and any loaded model are left running.
- `start-jarvis.ps1` and `stop-jarvis.ps1` are compatibility shims kept from the Jarvis name. They call `start-uriel.ps1` and `stop-uriel.ps1`. They are not a second console.

## Public files and local-only files

These console files are in this repository:

- `server.js`, `public/index.html`, and the `wally-*.js` Wall-E modules
- `start-uriel.ps1`, `stop-uriel.ps1`, and `warmup-model.ps1`
- `start-jarvis.ps1` and `stop-jarvis.ps1` (the compatibility shims above)
- `config.json`, `custom-commands.json`, `shell-policy.json`, and `shell-agent.js`
- `orchestrator/` and `jarvis.ico` (the icon is kept under the earlier name; `make-icon.ps1` generated it)

These stay on the machine and are not in this repository: secrets and credentials, `data/`, logs, backups, downloads, the browser profile, model weights, `bots.json`, and `waiting.json`.
