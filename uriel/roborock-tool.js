'use strict';
// First-class Uriel tool for the household Roborock Qrevo L.
// Spawns the project CLI with execFile (no shell). Node built-ins only.

const fs = require('fs');
const path = require('path');
const { execFile } = require('child_process');

const TOOL_NAME = 'control_roborock';
const MOTION_ACTIONS = new Set(['clean', 'mop', 'wash', 'remap', 'stop', 'pause', 'dock']);
const READ_ACTIONS = new Set(['status', 'rooms', 'scan', 'features', 'routines']);
/* begin jarvis-roborock-20261128 */
const APP_ACTIONS = new Set(['run-routine','run_routine','locate','spot','empty','wash-mop','wash_mop','stop-wash','stop_wash','dry-mop','dry_mop','stop-dry','stop_dry','set-fan','set_fan','set-water','set_water','set-mop-route','set_mop_route','set-cleaning-mode','set_cleaning_mode','set-child-lock','set_child_lock','set-dnd','set_dnd']);
/* end jarvis-roborock-20261128 */
const WATCH_ACTIONS = new Set(['watch_arm', 'watch-arm', 'watch_disarm', 'watch-disarm', 'watch_status', 'watch-status', 'follow_on_arm', 'follow-on-arm', 'follow_on_disarm', 'follow-on-disarm', 'follow_on_status', 'follow-on-status']);
const ALL_ACTIONS = new Set([...MOTION_ACTIONS, ...READ_ACTIONS, ...WATCH_ACTIONS, ...APP_ACTIONS, 'login_help']);

const OLLAMA_TOOLS = [
  {
    type: 'function',
    function: {
      name: TOOL_NAME,
      description:
        "Control John's Roborock Qrevo L vacuum on the home LAN via the local CLI. Use this for vacuum status, listing rooms, cleaning or mopping a named room, docking, stopping, pausing, or starting a full remap. " +
        'Do not guess vacuum state. For mopping or "wash the floor" use action mop and the room name. ' +
        'For remap, first call without confirm (or just tell John the risk); only set confirm=true after John has clearly agreed in this conversation that a full remap may replace the saved map. ' +
        'For the one-shot 75% mop watcher use watch_arm ("arm the mop at 75"), watch_disarm ("cancel the vacuum watcher"), or watch_status ("watcher status"). ' +
        'If the tool returns login_required, tell John to run the one-time CLI login himself; do not invent a login or read his email.',
      parameters: {
        type: 'object',
        properties: {
          action: {
            type: 'string',
            description: 'One of: status, rooms, scan, features, routines, clean, mop, wash, dock, stop, pause, remap, login_help, watch_arm, watch_disarm, watch_status, follow_on_arm, follow_on_disarm, follow_on_status, run-routine, locate, spot, empty, wash-mop, dry-mop, set-fan, set-water, set-mop-route, set-cleaning-mode, set-child-lock, set-dnd. Use features or routines for read-only lists. Do not run routines or change settings unless John clearly asked.',
            enum: ['status', 'rooms', 'scan', 'features', 'routines', 'clean', 'mop', 'wash', 'dock', 'stop', 'pause', 'remap', 'login_help', 'watch_arm', 'watch_disarm', 'watch_status', 'follow_on_arm', 'follow_on_disarm', 'follow_on_status', 'run-routine', 'locate', 'spot', 'empty', 'wash-mop', 'dry-mop', 'set-fan', 'set-water', 'set-mop-route', 'set-cleaning-mode', 'set-child-lock', 'set-dnd']
          },
          room: {
            type: 'string',
            description: 'Room name for clean, mop, or wash, e.g. "living room" or "kitchen and hallway". Omit and set all=true for every live map segment (whole house).'
          },
          all: {
            type: 'boolean',
            description: 'If true, clean or mop every live map segment. Used when no room is given (whole house).'
          },
          repeat: {
            type: 'integer',
            description: 'Optional times to clean the room (default 1).'
          },
          confirm: {
            type: 'boolean',
            description: 'Required true for remap, and only after John has confirmed in this conversation.'
          },
          dry_run: {
            type: 'boolean',
            description: 'If true, resolve the request but do not start the robot. Leave false for real jobs.'
          },
          reason: {
            type: 'string',
            description: 'Short reason for the log.'
          }
        },
        required: ['action']
      }
    }
  }
];

function truthy(v) {
  return v === true || v === 'true' || v === 1 || v === '1';
}

function normalizeRoomPhrase(s) {
  return String(s || '')
    .replace(/[.!?]+$/g, '')
    .replace(/\b(please|now|thanks|thank you)\b/gi, ' ')
    .replace(/\s+/g, ' ')
    .trim()
    .replace(/^(the|a|an)\s+/i, '')
    .replace(/\s+floor$/i, '')
    .trim()
    .toLowerCase();
}

function stripLeadIn(text) {
  return String(text || '')
    .replace(/[.!?]+$/g, '')
    .trim()
    .replace(/^(hey|ok|okay|hi)?\s*(jarvis)[,:\s]+/i, '')
    .replace(/^(please|could you|can you|would you|will you|i want you to|i need you to)\s+/i, '')
    .replace(/^(go ahead and|just|now)\s+/i, '')
    .trim();
}

function lastAssistant(history) {
  if (!Array.isArray(history)) return '';
  for (let i = history.length - 1; i >= 0; i--) {
    if (history[i] && history[i].role === 'assistant' && history[i].content) return String(history[i].content);
  }
  return '';
}

function isAffirmation(text) {
  return /^(yes|yeah|yep|yup|sure|confirm(?:ed)?|i confirm|do it|go ahead|proceed|please do|yes please|approved?|ok(?:ay)?(?: then)?)\b/i.test(String(text || '').trim());
}

function assistantAskedRemapConfirm(text) {
  return /\b(re-?map|mapping run|rebuild(?:ing)? the map)\b/i.test(text || '') &&
    /\b(confirm|replace|saved map|are you sure|shall i|want me to|can replace)\b/i.test(text || '');
}

function parseUserRequest(message, history) {
  const raw = String(message || '').trim();
  if (!raw) return null;

  // Follow-up confirmation after Uriel warned about remap.
  if (isAffirmation(raw) && assistantAskedRemapConfirm(lastAssistant(history))) {
    return { action: 'remap', confirm: true, reason: 'John confirmed the remap in conversation' };
  }

  const s = stripLeadIn(raw);
  if (!s) return null;

  if (/^(arm(?: the)?(?: mop| vacuum| roborock)?(?: watcher)?(?: at(?: 75| seventy[- ]five)?)?|start(?: the)?(?: mop| battery| vacuum)? watcher)\b/i.test(s)) {
    return { action: 'watch_arm' };
  }
  if (/^(cancel|disarm|disable)(?: the)?(?: vacuum| mop| roborock| battery)? watcher\b/i.test(s)) {
    return { action: 'watch_disarm' };
  }
  if (/^(cancel|disarm|stop|disable)(?: the)?(?: queued| follow[- ]?on)(?: vacuum| clean| job)?\b/i.test(s) || /^(cancel|stop)(?: the)? follow[- ]?on\b/i.test(s)) {
    return { action: 'follow_on_disarm' };
  }
  if (/^(?:follow[- ]?on|queued vacuum) status\b/i.test(s) || /^what(?: is|'s) the(?: current)?(?: vacuum)?(?: follow[- ]?on| queued)? job\b/i.test(s)) {
    return { action: 'follow_on_status' };
  }
  if (/^(?:(?:vacuum|mop|roborock|battery) )?watcher status\b/i.test(s)) {
    return { action: 'watch_status' };
  }

  if (/^(re-?map(?:\s+(?:the\s+)?(?:house|home|map|floor|vacuum))?|rebuild(?:\s+the)?\s+map|start(?:\s+a)?(?:\s+full)?\s+re-?map|create(?:\s+a)?\s+new map|make(?:\s+a)?\s+new map)\b/i.test(s)) {
    // A first-turn "go ahead and remap" is the request, not confirmation of the warning.
    return { action: 'remap', confirm: false };
  }

  if (/^(dock(?:\s+the\s+(?:vacuum|robot|roborock))?|send(?:\s+the)?\s+(?:vacuum|robot|roborock|it)\s+(?:home|back|to(?:\s+the)?\s+dock)|(?:go|return)(?:\s+back)?\s+to(?:\s+the)?\s+dock|come home|go home)\b/i.test(s)) {
    return { action: 'dock' };
  }

  if (/^stop(?:\s+the)?(?:\s+(?:vacuum|robot|roborock|cleaning|mopping|job))?$/i.test(s) ||
      /^stop(?:\s+the)?\s+(?:vacuum|robot|roborock|cleaning|mopping)\b/i.test(s)) {
    return { action: 'stop' };
  }

  if (/^pause(?:\s+the)?(?:\s+(?:vacuum|robot|roborock|cleaning|mopping|job))?$/i.test(s) ||
      /^pause(?:\s+the)?\s+(?:vacuum|robot|roborock|cleaning|mopping)\b/i.test(s)) {
    return { action: 'pause' };
  }

  if (/^(?:(?:vacuum|roborock|robot)\s+status|status(?:\s+of)?(?:\s+the)?\s+(?:vacuum|roborock|robot)|how(?:'s| is) the(?: vacuum| roborock)|where is the(?: vacuum| roborock))\b/i.test(s)) {
    return { action: 'status' };
  }

  if (/^(?:(?:list|show|what|which)(?:\s+are)?(?:\s+the)?\s+rooms(?:\s+(?:on|for)(?:\s+the)?\s+(?:vacuum|map|roborock))?|vacuum rooms|room(?:\s+list)?)\b/i.test(s)) {
    return { action: 'rooms' };
  }

  if (/^(?:scan(?:\s+for)?(?:\s+the)?\s+(?:vacuum|roborock)|find(?:\s+the)?\s+(?:vacuum|roborock)|where is(?:\s+the)?\s+roborock)\b/i.test(s)) {
    return { action: 'scan' };
  }

  const mop = s.match(/^(?:mop|wash|wipe)(?:\s+(?:the|a|an))?\s+(.+)$/i);
  if (mop) {
    const room = normalizeRoomPhrase(mop[1]);
    if (room) return { action: 'mop', room };
  }

  const clean = s.match(/^(?:clean|vacuum|sweep)(?:\s+(?:the|a|an))?\s+(.+)$/i);
  if (clean) {
    const room = normalizeRoomPhrase(clean[1]);
    if (room && !/^(vacuum|roborock|robot)$/i.test(room)) return { action: 'clean', room };
  }

  return null;
}

function loginHelpText() {
  return [
    'Signing into the Roborock phone app is not enough for Uriel.',
    'John needs a one-time CLI login on Uriel-host, then he types the emailed code himself. Uriel cannot read his email.',
    'In PowerShell:',
    'cd tools\\roborock',
    '.\\roborock.ps1 login --email YOUR_ROBOROCK_EMAIL'
  ].join(' ');
}

function createRoborockTool({ root, logsDir, log = () => {} } = {}) {
  const jarvisRoot = root || process.env.URIEL_ROOT || __dirname;
  const toolDir = path.join(jarvisRoot, 'tools', 'roborock');
  const python = path.join(toolDir, 'venv', 'Scripts', 'python.exe');
  const script = path.join(toolDir, 'roborock_ctl.py');
  const creds = path.join(toolDir, 'credentials.json');

  function loggedIn() {
    try { return fs.existsSync(creds) && fs.statSync(creds).size > 20; } catch { return false; }
  }

  function handles(name) { return name === TOOL_NAME; }

  function systemHint() {
    const login = loggedIn()
      ? 'The Roborock CLI login cache is present.'
      : 'The Roborock CLI is not logged in yet. If asked to run the vacuum, call control_roborock (status or login_help) and tell John he must run .\\roborock.ps1 login --email ... in tools\\roborock in the Uriel folder and type the emailed code; the phone app sign-in is not enough.';
    return `Roborock vacuum: you control John's Roborock Qrevo L with the control_roborock tool. Room names always come from a live fetch of the vacuum map and the Roborock account; never invent or reuse old names. ` +
      `Examples: "clean the living room" → action clean, room "living room". "wash the living room floor" or "mop the kitchen" → action mop and the room name. "dock the vacuum" → action dock. "what rooms are there" → action rooms. ` +
      `Never invent room names or vacuum state; use the tool. ` +
      `Remap can replace the saved map. On a first remap request, call control_roborock with action remap and confirm false, tell John the risk in spoken sentences, and wait. Only set confirm true after he clearly agrees in this conversation. ` +
      `One-shot mop watcher: "arm the mop at 75" → watch_arm, "cancel the vacuum watcher" → watch_disarm, "watcher status" → watch_status. Follow-on vacuum after the current job: "cancel the follow-on" → follow_on_disarm, "follow-on status" or "what is the current vacuum job" → follow_on_status. ` +
      login;
  }

  function buildArgv(args) {
    const action = String(args.action || '').toLowerCase().replace(/_/g, '-');
    const argv = [script, action];
    if (action === 'follow-on-arm') {
      const rooms = String(args.rooms || args.room || 'closet and master bathroom').trim();
      if (rooms) argv.push(rooms);
    }
    if (action === 'clean' || action === 'mop' || action === 'wash') {
      if (truthy(args.all) || !String(args.room || '').trim()) argv.push('--all');
      else argv.push(String(args.room || '').trim());
      const repeat = Number(args.repeat);
      if (Number.isFinite(repeat) && repeat >= 2) argv.push('--repeat', String(Math.floor(repeat)));
    }
    if (action === 'remap' && truthy(args.confirm)) argv.push('--confirm');
    // begin jarvis-roborock-20261128 argv
    if (action === 'run-routine') {
      const id = args.id || args.routine_id;
      if (id != null && String(id).trim() !== '') argv.push('--id', String(id).trim());
    }
    if (['set-fan', 'set-water', 'set-mop-route', 'set-cleaning-mode'].includes(action) && args.value != null) {
      argv.push('--value', String(args.value));
    }
    if ((action === 'clean' || action === 'mop' || action === 'wash') && args.mode) {
      argv.push('--mode', String(args.mode));
    }
    if (['set-child-lock', 'set-dnd'].includes(action) && args.enabled != null) {
      argv.push('--enabled', String(args.enabled));
    }
    if (['run-routine','locate','spot','empty','wash-mop','stop-wash','dry-mop','stop-dry','set-fan','set-water','set-mop-route','set-cleaning-mode','set-child-lock','set-dnd'].includes(action) && truthy(args.dry_run)) {
      argv.push('--dry-run');
    }
    // end jarvis-roborock-20261128 argv
    if (['clean', 'mop', 'wash', 'remap', 'stop', 'pause', 'dock'].includes(action) && truthy(args.dry_run)) {
      argv.push('--dry-run');
    }
    return argv;
  }

  function runCli(argv, timeoutMs) {
    return new Promise((resolve) => {
      execFile(python, argv, {
        cwd: toolDir,
        windowsHide: true,
        timeout: timeoutMs || 30000,
        maxBuffer: 1024 * 1024
      }, (err, stdout, stderr) => {
        const out = String(stdout || '').trim();
        let parsed = null;
        try { parsed = JSON.parse(out); } catch { /* raw */ }
        const exitCode = err && typeof err.code === 'number' ? err.code : (err ? 1 : 0);
        resolve({ err, stdout: out, stderr: String(stderr || '').trim(), parsed, exitCode, timedOut: !!(err && err.killed) });
      });
    });
  }

  async function invoke(name, args = {}, meta = {}) {
    if (!handles(name)) {
      return { ok: false, status: 'error', reason: 'Unknown tool ' + name };
    }
    const action = String(args.action || '').toLowerCase().trim();
    const commandPreview = `${TOOL_NAME} ${action}` + (args.room ? ` ${args.room}` : '') + (truthy(args.confirm) ? ' confirm' : '') + (truthy(args.dry_run) ? ' dry-run' : '');

    if (!action || !ALL_ACTIONS.has(action)) {
      return { ok: false, status: 'error', tool: TOOL_NAME, command: commandPreview, reason: 'Unknown or missing action. Use status, rooms, scan, clean, mop, wash, dock, stop, pause, remap, or login_help.' };
    }

    if (action === 'login_help') {
      const text = loginHelpText();
      return { ok: true, status: 'login_required', tool: TOOL_NAME, command: commandPreview, logged_in: loggedIn(), reason: text, stdout: text };
    }

    if ((action === 'clean' || action === 'mop' || action === 'wash') && !truthy(args.all) && !String(args.room || '').trim()) {
      return { ok: false, status: 'error', tool: TOOL_NAME, command: commandPreview, reason: 'A room name is required for ' + action + ', or set all=true for every live map segment.' };
    }

    if (action === 'remap' && !truthy(args.confirm)) {
      const reason = 'A full remap can replace the current saved map. Ask John to confirm in this conversation, then call control_roborock again with action remap and confirm true. Do not start the remap yet.';
      return { ok: false, status: 'needs_confirmation', tool: TOOL_NAME, command: commandPreview, reason, stdout: reason, confirm_required: true };
    }

    if (!loggedIn() && action !== 'scan' && action !== 'watch-disarm' && action !== 'follow-on-disarm') {
      const reason = loginHelpText();
      return {
        ok: false,
        status: 'login_required',
        tool: TOOL_NAME,
        command: commandPreview,
        logged_in: false,
        reason,
        stdout: reason
      };
    }

    if (!fs.existsSync(python) || !fs.existsSync(script)) {
      return { ok: false, status: 'error', tool: TOOL_NAME, command: commandPreview, reason: 'Roborock CLI is missing under tools\\roborock in the Uriel folder.' };
    }

    // Safety: never pass --confirm unless invoke already required args.confirm (checked above).
    const argv = buildArgv(args);
    if (action === 'remap' && !argv.includes('--confirm')) {
      return { ok: false, status: 'needs_confirmation', tool: TOOL_NAME, command: commandPreview, reason: 'Internal remap guard refused to start without --confirm.' };
    }

    const ran = await runCli(argv, meta.timeoutMs || (action === 'scan' ? 20000 : 45000));
    const payload = ran.parsed || { raw: ran.stdout, stderr: ran.stderr };
    const ok = !!(ran.parsed && ran.parsed.ok) && !ran.timedOut;
    const status = ran.timedOut ? 'timeout' : (ok ? 'ok' : 'error');
    if (typeof log === 'function') {
      try { log('roborock-tool', status, commandPreview, meta.source || '', (ran.stdout || '').slice(0, 180)); } catch { /* ignore */ }
    }
    return {
      ok,
      status,
      tool: TOOL_NAME,
      command: commandPreview,
      argv: [path.basename(python), ...argv.slice(1).map(a => (a === script ? path.basename(script) : a))],
      exitCode: ran.exitCode,
      stdout: ran.stdout,
      stderr: ran.stderr,
      result: ran.parsed || null,
      reason: ok ? '' : (ran.parsed && (ran.parsed.error || ran.parsed.message)) || ran.stderr || (ran.timedOut ? 'The Roborock CLI timed out.' : (ran.err && ran.err.message) || 'The Roborock CLI failed.'),
      logged_in: loggedIn()
    };
  }

  return {
    tools: OLLAMA_TOOLS,
    handles,
    invoke,
    systemHint,
    loggedIn,
    parseUserRequest,
    loginHelpText,
    toolDir
  };
}

module.exports = { createRoborockTool, parseUserRequest, normalizeRoomPhrase, loginHelpText, TOOL_NAME, OLLAMA_TOOLS };
