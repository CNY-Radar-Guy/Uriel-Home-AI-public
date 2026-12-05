"""gb_estop.py - Grok Bot kill switch, timed-motion parser and gate client (host side, imported by grokbot_voice).

ESTOP latch: ~/grokbot/data/ESTOP (SSH: `touch ~/grokbot/data/ESTOP`). While it exists the gate refuses all
motion and publishes zero at 10 Hz, the watchdog zeroes the motors, gb-guard does no manoeuvres, missions are killed.
A normal stop (voice, chat, manual file) stays until resume/unlock or a new qualifying move.
A safety-fault latch (tilt, battery, watchdog, joystick button) is not cleared by a move or by resume.
The timer ESTOP_AUTOCLEAR_S defaults to 0. A positive value is not the product unlock. AutoClear never
resumes a goal. The maintenance file is a different latch and is not cleared here.
Timed motion: parse_motion() -> {"op":"timed"|"turn",...}; gate_request() sends it ONCE; the gate owns the clock.
"""
import json, os, re, threading, time, uuid
import difflib
import gb_paths
try:
    import gb_site  # loads gitignored local config into the environment
except ImportError:
    gb_site = None
HOST_HOME = os.environ.get("WALLY_HOST_HOME") or os.path.expanduser("~")
CONT_HOME = os.environ.get("WALLY_CONT_HOME") or "/home/user"
CONT_USER = os.environ.get("WALLY_CONT_USER") or "user"

E = os.environ.get
GB = os.environ.get("GB_DIR") or (HOST_HOME + "/grokbot")
ESTOP = gb_paths.host_estop()
SHARED_ESTOP = gb_paths.shared_estop()
LOG = os.path.join(gb_paths.data_dir(), "estop.log")
CLAP_CFG = os.path.join(gb_paths.data_dir(), "clap.json")
REQ_TOPIC = "/gb/motion_req"
TIMED_DEFAULT = 3.0
TIMED_CAP = 10.0
BASE_LIN = float(E("TIMED_LIN", "0.08")); MAX_LIN = 0.12
BASE_ANG = float(E("TIMED_ANG", "0.48"))
_MOTION = {"until": 0.0}

def log(*a):
    line = time.strftime("%Y-%m-%d %H:%M:%S") + " " + " ".join(str(x) for x in a)
    print(line, flush=True)
    try:
        with open(LOG, "a") as f: f.write(line + "\n")
    except Exception: pass

# ------------------------------------------------------------------ latch
def is_set():
    return os.path.exists(ESTOP)

def info():
    try: return json.load(open(ESTOP))
    except Exception: return {"src": "file", "why": "touched"} if is_set() else None

def _write(path, d):
    """Write one latch. An existing hard fault is not replaced by a normal stop."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    payload = json.dumps(d).encode()
    fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        import fcntl
        fcntl.flock(fd, fcntl.LOCK_EX)
        if _kind_bytes(os.read(fd, 65536)) == "safety" and d.get("kind") != "safety":
            log("left safety latch", path)
            return False
        os.ftruncate(fd, 0)
        os.lseek(fd, 0, os.SEEK_SET)
        os.write(fd, payload)
        return True
    finally:
        os.close(fd)

_SAFETY_SRC = {"gate-tilt", "tilt", "battery", "watchdog", "physical", "joystick", "hardware"}


def floor_mode():
    """2026-11-25 noestop: True on the floor (mode.json != bench). Errors count as floor."""
    try:
        import gb_floor
        return gb_floor.no_latch()
    except Exception:
        return True


def floor_stop(src="voice", why="", actions=None):
    """2026-11-25 noestop (John 14:02 ET): the floor version of estop(): a NORMAL stop. Zero now (gate stop + direct
    zero Twists; the gate then holds 10 Hz zero for 2 s), end missions/features, disarm, log. Writes NO latch file."""
    log("FLOOR STOP (normal, no latch) src=%s why=%r" % (src, why))
    _MOTION["until"] = 0.0
    try:
        import gb_arm; gb_arm.disarm("floor normal stop (%s): %s" % (src, str(why)[:60]), actor="safety")
    except Exception as ex:
        log("floor stop disarm failed:", ex)
    try:
        import gb_floor; gb_floor.request_stop(src, why, was="estop")
    except Exception as ex:
        log("floor stop event failed:", ex)
    threading.Thread(target=zero_now, args=("floorstop " + str(src),), daemon=True).start()
    for name, fn in (actions or {}).items():
        def run(name=name, fn=fn):
            try: fn()
            except Exception as ex: log("floor stop action %s failed: %s" % (name, ex))
        threading.Thread(target=run, daemon=True).start()
    return True


def estop(src="voice", why="", actions=None, kind=None):
    """Latch the e-stop NOW (files first, then zero, then kill everything). Safe to call repeatedly.
    2026-11-25 noestop: on the floor (mode != bench) this is floor_stop(): a normal stop, no latch."""
    if floor_mode():
        return floor_stop(src, why, actions)
    if kind is None:
        kind = "safety" if src in _SAFETY_SRC else "normal"
    d = {"t": time.time(), "ts": time.strftime("%Y-%m-%d %H:%M:%S"), "src": src, "why": why[:200], "kind": kind}
    wrote = False
    for p in (ESTOP, SHARED_ESTOP):
        try:
            if _write(p, d):
                wrote = True
        except Exception as ex:
            log("estop write failed", p, ex)
    # A barge-in stop has to land on the host file and the container file.
    # If one write did not create its file, copy the latch across once.
    for src_path, dst_path in ((ESTOP, SHARED_ESTOP), (SHARED_ESTOP, ESTOP)):
        if os.path.lexists(src_path) and not os.path.lexists(dst_path):
            try:
                if _write(dst_path, d):
                    wrote = True
                    log("mirrored stop", src_path, "->", dst_path)
            except Exception as ex:
                log("estop mirror failed", dst_path, ex)
    if not wrote:
        log("ESTOP safety latch kept")
        return False
    log("ESTOP LATCHED src=%s why=%r" % (src, why))
    _MOTION["until"] = 0.0
    threading.Thread(target=zero_now, args=("estop " + src,), daemon=True).start()
    for name, fn in (actions or {}).items():
        def run(name=name, fn=fn):
            try: fn()
            except Exception as ex: log("estop action %s failed: %s" % (name, ex))
        threading.Thread(target=run, daemon=True).start()
    return True

def _kind_bytes(raw):
    if not raw or not raw.strip():
        return "normal"
    try:
        body = json.loads(raw)
    except (ValueError, TypeError):
        return "normal"
    if not isinstance(body, dict):
        return "normal"
    import gb_unlock
    return "safety" if gb_unlock.latch_kind(body) == "safety" else "normal"


def clear(src="voice", only_normal=True):
    """Remove a normal stop. A hard fault is never removed, and neither is MAINT.

    only_normal remains for callers. False does not grant deletion of a safety
    file. Both stop files are locked together; if either is a hard fault, neither
    is removed.
    """
    del only_normal
    paths = sorted(p for p in (ESTOP, SHARED_ESTOP) if p and os.path.lexists(p) and os.path.basename(p) != "MAINT")
    if not paths:
        return False
    fds = []
    try:
        import fcntl
        for path in paths:
            fd = os.open(path, os.O_RDWR)
            fcntl.flock(fd, fcntl.LOCK_EX)
            fds.append((path, fd))
        for path, fd in fds:
            os.lseek(fd, 0, os.SEEK_SET)
            if _kind_bytes(os.read(fd, 65536)) == "safety":
                log("left safety latch", path)
                return False
        for path, _fd in fds:
            os.remove(path)
        log("ESTOP CLEARED by", src)
        return True
    except FileNotFoundError:
        return False
    finally:
        for _path, fd in fds:
            os.close(fd)

# ------------------------------------------------------------------ gate client
_WS = {"ws": None, "adv": set()}; _WSL = threading.Lock()

def _pub(topic, typ, msg, repeat=1, hz=20):
    """Persistent rosbridge publisher (advertise once, so requests are not lost to per-call discovery)."""
    import gb_robot
    for attempt in range(2):
        try:
            with _WSL:
                if _WS["ws"] is None:
                    _WS["ws"] = gb_robot._ws(3); _WS["adv"] = set()
                ws = _WS["ws"]
                if topic not in _WS["adv"]:
                    ws.send(json.dumps({"op": "advertise", "topic": topic, "type": typ})); _WS["adv"].add(topic); time.sleep(0.3)
                for i in range(repeat):
                    ws.send(json.dumps({"op": "publish", "topic": topic, "msg": msg}))
                    if i < repeat - 1: time.sleep(1.0 / hz)
            return True
        except Exception as ex:
            log("rosbridge publish failed (attempt %d): %s" % (attempt + 1, ex))
            with _WSL:
                try: _WS["ws"].close()
                except Exception: pass
                _WS["ws"] = None
    return False

def warm_up():
    _pub(REQ_TOPIC, "std_msgs/String", {"data": json.dumps({"op": "noop", "src": "warmup"})})
    _pub("/controller/cmd_vel", "geometry_msgs/Twist", {"linear": {"x": 0.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}})

def gate_request(d):
    d = dict(d); d.setdefault("id", uuid.uuid4().hex[:8]); d.setdefault("src", "voice")
    if d.get("op") != "stop":                         # 2026-11-25 arm: no motion request until "wake up Wally"
        import gb_arm
        if not gb_arm.is_armed():
            gb_arm.refuse("gate_request", d); return None
    if not _pub(REQ_TOPIC, "std_msgs/String", {"data": json.dumps(d)}, repeat=5, hz=20):   # same id: gate runs it once
        raise RuntimeError("could not reach the motion gate (rosbridge)")
    if d.get("op") == "timed": _MOTION["until"] = time.time() + min(TIMED_CAP, float(d.get("dur") or TIMED_DEFAULT)) + 1.0
    elif d.get("op") == "turn": _MOTION["until"] = time.time() + TIMED_CAP + 1.0
    elif d.get("op") == "stop": _MOTION["until"] = 0.0
    return d["id"]

def zero_now(why="stop"):
    """Gate stop request + zero Twists straight to the controller input (zero is always allowed directly)."""
    import gb_robot
    try: gate_request({"op": "stop", "src": why[:30]})
    except Exception as ex: log("gate stop request failed:", ex)
    try: _pub("/controller/cmd_vel", "geometry_msgs/Twist", gb_robot.TWIST0, repeat=10, hz=20)
    except Exception as ex: log("direct zero failed:", ex)

def recently_moving():
    return time.time() < _MOTION["until"]

# ------------------------------------------------------------------ phrases
_WAKE = r"(?:(?:hey|hi|ok|okay|yo)[ ,]+)?(?:(?:g|gee|grok|groc|grog|ji)[ -]?bot|grokbot|robot)?[ ,]*"
_STOPW = r"(?:halt|freeze|whoa|woah|abort|cancel|disarm)"
_STRONG = re.compile(r"^" + _WAKE + r"(?:emergency (?:halt|abort|cancel)|halt|freeze|whoa|woah|abort|cancel|disarm)(?:[ ,]+(?:halt|freeze|now|it|please|"
                     r"moving|right now|robot|bot|g ?bot|gbot|the robot|the motors|motors|everything|all|immediately|that))*$")
_NEG_BEFORE = re.compile(r"\b(then|and|to|don'?t|dont|never|not|without|before|until|bus|non|after|when|will|"
                         r"you|i|we|can|could|should|would)\s+" + _STOPW + r"\b")

def _norm(t):
    t = (t or "").lower().replace("’", "'")
    t = re.sub(r"[^a-z0-9' -]+", " ", t)
    return re.sub(r"\s+", " ", t).strip()

# ------------------------------------------------------------------ natural phrasing (2026-11-05, .bak-natural)
# Conversational lead-ins / tails are stripped before intent + drive parsing: "I want you to drive forward for ten
# seconds please" -> "drive forward for ten seconds". It only ever REMOVES words, so it can never create a command,
# and stop words are never lead-ins (a kill can only get more likely, never less).
_LEAD_WORDS = sorted(["i want you to", "i'd like you to", "i would like you to", "i need you to", "i'd need you to",
                      "can you", "could you", "would you", "will you", "please", "go ahead and", "let's", "lets",
                      "let us", "try to", "i want to", "i'd like to", "hey", "hi", "okay", "ok", "alright", "all right",
                      "so", "and", "now", "just", "well", "um", "uh", "oh"], key=len, reverse=True)
_LEAD_SINGLE = {w for w in _LEAD_WORDS if " " not in w} | {"for", "me", "thanks", "thank", "you"}
_GBOT = r"(?:g|gee|grok|groc|grog|ji)[ -]?bot|grokbot|robot"
_LEADIN = re.compile(r"^(?:" + "|".join(_LEAD_WORDS) + "|" + _GBOT + r")\b[ ,]*")
_TAILOUT = re.compile(r"[ ,]+(?:please|for me|now|thanks|thank you)$")
_LEADIN_RAW = re.compile(r"^[\s,.!?]*(?:" + "|".join(w.replace(" ", r"[\s,]+").replace("'", "['\u2019]") for w in _LEAD_WORDS) +
                         r"|(?:g|gee|grok|groc|grog|ji)[\s-]?bot|grok\s?bot|robot)\b[\s,.!?]*", re.I)
_TAILOUT_RAW = re.compile(r"[\s,]+(?:please|for me|now|thanks|thank you)[\s.!?]*$", re.I)

def strip_leadins(text):
    """'Hey G-Bot, can you please go forward for ten seconds for me' -> 'go forward for ten seconds' (normalized)."""
    t = _norm(text); prev = None
    while t and t != prev:
        prev = t
        t = _LEADIN.sub("", t, count=1).strip(" ,-")
        t = _TAILOUT.sub("", t).strip(" ,-")
    return t

def strip_leadins_raw(text):
    """Same lead-ins / tails on the ORIGINAL text (case, digits and inner punctuation kept) for the other local intents."""
    s = (text or "").strip(); prev = None
    while s and s != prev:
        prev = s
        s = _LEADIN_RAW.sub("", s, count=1).strip()
        s = _TAILOUT_RAW.sub("", s).strip()
    return s

# drive command whose TRAILING stop/halt/pause only ends the drive -> not a kill (the gate's timed deadline stops it)
_DRIVE_VERB = re.compile(r"\b(?:forwards?|backwards?|back|reverse|turn|left|right|drive|go|move)\b")
_TRAIL_STOP = re.compile(r"^(?P<pre>.+?)[ ,]+(?:and then|then|and)[ ,]+(?:stop|halt|pause)(?:[ ,]+(?:after that|there|please))?$")
_PRE_BLOCK = re.compile(r"\b(?:stop|stopp?ed|stopping|halt|freeze|whoa|woah|abort|emergency|e ?stop|pause|don'?t|dont|never|not)\b")
_PRE_FILLER = re.compile(r"\b(?:all right|alright|that'?s right|you'?re right|right now|right there|right away)\b")

def drive_then_stop(text):
    """True only for '<drive verb> ... [for N seconds] then|and stop|halt|pause'. A bare stop/halt never matches."""
    t = _norm(text)
    m = _TRAIL_STOP.match(t)
    if not m: return False
    pre = re.sub(r"^" + _WAKE, "", m.group("pre").strip()).strip()
    pre = strip_leadins(pre)
    pre = _POLITE.sub("", pre).strip()
    if not pre or len(pre.split()) > 12 or _PRE_BLOCK.search(pre): return False
    return bool(_DRIVE_VERB.search(_PRE_FILLER.sub(" ", pre)))

def _quoted_emergency(text):
    return re.search(r'["“”][^"“”]{0,80}emergency\s+(?:stop|halt|abort|cancel)[^"“”]{0,80}["“”]', text or "", re.I) is not None


def persistent_emergency(text):
    """True only for a deliberate, unquoted, unnegated 'emergency stop'.

    Normalization is case, spacing, and punctuation. It is not a fuzzy alias.
    """
    raw = text or ""
    if _quoted_emergency(raw):
        return False
    t = _norm(raw)
    if not t or re.search(r"\b(not|never|don'?t|do not|no)\b.{0,30}\bemergency stop\b", t):
        return False
    return re.search(r"\bemergency stop\b", t) is not None


def plain_halt(text, moving=False):
    """Immediate cancel. Does not by itself justify a persistent ESTOP file."""
    if persistent_emergency(text) or _quoted_emergency(text):
        return False
    t = _norm(text)
    if not t:
        return False
    if re.search(r"\b(not|never|don'?t|do not|no)\b.{0,24}\b(stop|halt|sit|hold up|freeze)\b", t):
        return False
    if t in ("stop", "halt", "sit", "hold up", "holdup", "freeze", "whoa", "abort"):
        return True
    if re.fullmatch(r"(?:please |ok |okay )?(?:stop|halt|sit|hold up|freeze|whoa|abort)(?: now| please)?", t):
        return True
    return kill_phrase(text, moving=moving)


def standalone_stop(text):
    """A stop said by itself. A longer sentence that merely contains the word is not this."""
    if persistent_emergency(text):
        return True
    t = _norm(text)
    if not t:
        return False
    if t in ("stop", "halt", "sit", "hold up", "holdup", "freeze", "whoa", "woah", "abort",
             "emergency stop", "e stop", "estop"):
        return True
    if re.fullmatch(r"(?:please |ok |okay )?(?:emergency stop|e ?stop|stop|halt|freeze|whoa|woah|abort)(?: now| please)?", t):
        return True
    return bool(_STRONG.match(t) and len(t.split()) <= 6)


def future_stop(text):
    """The word stop names a later condition. It is not a command to stop now."""
    if standalone_stop(text) or persistent_emergency(text):
        return False
    t = _norm(text)
    if drive_then_stop(t):
        return False
    return bool(re.search(r"\b(?:stop|halt|freeze)\b.{0,48}\b(?:when|if|after|until|once)\b"
                          r"|\b(?:when|if|after|until|once)\b.{0,48}\b(?:stop|halt|freeze)\b", t))


def announcement_echo(text, spoken_texts):
    """A garbled hearing of our own halt or emergency sentence. A bare stop is never this."""
    if standalone_stop(text):
        return False
    if speaker_echo(text, spoken_texts):
        return True
    if own_line_echo(text, spoken_texts):
        return True
    spoken = " ".join(_norm(x if isinstance(x, str) else x[1]) for x in (spoken_texts or ()))
    if not any(w in spoken for w in ("motion", "lock", "trip", "emergency", "latch", "cancel")):
        return False
    heard = set(_stem_words(text))
    if not ({"stop", "halt", "emergency"} & heard):
        return False
    hit = heard & {"motion", "lock", "trip", "continuing", "continue", "latch", "cancel", "watch", "emergency"}
    return len(hit) >= 2


_STOP_SAID = {"t": 0.0}


def claim_stop_speech(now=None, gap=8.0):
    """One spoken halt acknowledgement. A repeat inside the gap still may stop; it does not speak again."""
    now = time.time() if now is None else float(now)
    if now - _STOP_SAID["t"] < float(gap):
        return False
    _STOP_SAID["t"] = now
    return True


def stop_action(text, moving=False, spoken_texts=()):
    """'latch', 'halt', or None. Does not write a file or publish motion."""
    if announcement_echo(text, spoken_texts) or future_stop(text) or speaker_echo(text, spoken_texts):
        return None
    if persistent_emergency(text):
        return "latch"
    if plain_halt(text, moving=moving):
        return "halt"
    return None


def kill_phrase(text, moving=False):
    """True if this transcript must trigger the e-stop. Checked FIRST on every transcript (wake word or not, mid-TTS)."""
    t = _norm(text)
    if not t: return False
    if drive_then_stop(t):
        return False                        # "forward for 10 seconds then stop/halt/pause": timed drive, ends normally
    s = strip_leadins(t)                    # natural: "I want you to stop" / "can you stop" / "please stop now" -> "stop"
    if s and s != t and _STRONG.match(s):
        return True
    if re.search(r"\bemergency stop\b|\b(?:g ?bot|gbot|grok ?bot|robot) (?:stop|halt|freeze)\b|\bstop stop\b|\bfreeze\b|\bhalt\b", t):
        return True
    if _STRONG.match(t):
        return True
    if not re.search(r"\b" + _STOPW + r"\b", t):
        return False
    if moving:
        return True                         # anything with a stop word while moving wins (false trigger is acceptable)
    if _NEG_BEFORE.search(t):
        return False                        # "go forward 4 seconds then stop" is a command, not a kill
    return len(t.split()) <= 4

_RESUME = re.compile(r"^" + _WAKE + r"(?:resume|resume motion|resume driving|okay go|ok go|unlock|unlock motion|"
                     r"all clear|release (?:the )?(?:e ?stop|stop|brake)|"
                     r"clear (?:the )?(?:e ?stop|emergency stop))(?: please| now)?$")

def _resume_core(t):
    return bool(_RESUME.match(t)) or t in ("resume", "okay go", "ok go", "okay, go", "unlock", "unlock motion")

def resume_phrase(text):
    t = re.sub(r"\bresume(?: resume)+\b", "resume", _norm(text))       # "resume resume" (log 08:13:04)
    if _resume_core(t): return True
    s = strip_leadins(t)                                              # "please resume" / "can you resume now"
    return bool(s) and s != t and _resume_core(s)

_RESUME_WORDS = {"resume"}

def strip_echo_counted(text, spoken_texts):
    """Echo filter by COUNT: each word cancels as many heard copies as the robot said in ONE line (max over lines),
    so the robot's single 'resume' is cancelled but John's 'resume resume' leaves one."""
    budget = {}
    for x in spoken_texts or ():
        c = {}
        for w in _norm(x if isinstance(x, str) else x[1]).split(): c[w] = c.get(w, 0) + 1
        for w, n in c.items(): budget[w] = max(budget.get(w, 0), n)
    out = []
    for w in _norm(text).split():
        if budget.get(w, 0) > 0: budget[w] -= 1
        else: out.append(w)
    return " ".join(out)

def resume_over_playback(text, spoken_texts):
    """A resume phrase heard over the robot's own speech (caller checks the latch). Our own 'Say resume when it's safe'
    / 'Say resume first' must never clear it: (1) any context word of a robot line that contains 'resume' ('say',
    'when', 'safe', 'first', ...) means we are hearing ourselves -> no; (2) count-based echo removal, then the
    remainder must be a resume phrase on its own."""
    heard = _norm(text).split()
    if not heard: return False
    ctx = set()
    for x in spoken_texts or ():
        ws = _norm(x if isinstance(x, str) else x[1]).split()
        if _RESUME_WORDS & set(ws): ctx |= set(ws)
    ctx -= _RESUME_WORDS | _LEAD_SINGLE
    if ctx & set(heard): return False
    left = strip_echo_counted(text, spoken_texts)
    return bool(left) and resume_phrase(left)

# ------------------------------------------------------------------ timed motion parser
_UNITS = {"zero": 0, "one": 1, "two": 2, "too": 2, "to": None, "three": 3, "four": 4, "for": None, "five": 5, "six": 6,
          "seven": 7, "eight": 8, "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "fifteen": 15, "twenty": 20,
          "thirty": 30, "forty": 40, "sixty": 60, "ninety": 90, "forty five": 45, "one hundred eighty": 180,
          "a hundred eighty": 180, "one eighty": 180, "three sixty": 360, "two seventy": 270,
          "thirteen": 13, "fourteen": 14, "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19,
          "twenty five": 25}

def _nums(t):
    t = re.sub(r"\b(\d+) and a half\b", lambda m: str(float(m.group(1)) + 0.5), t)
    t = re.sub(r"\bone and a half\b", "1.5", t); t = re.sub(r"\btwo and a half\b", "2.5", t)
    t = re.sub(r"\bhalf (?:a |an )?(?=(?:second|sec|minute)\b)", "0.5 ", t)
    t = re.sub(r"\ba couple(?: of)?\b", "2", t); t = re.sub(r"\ba few\b", "3", t)
    t = re.sub(r"\b(?:a|an|one) (?=(?:second|sec)\b)", "1 ", t)
    for w in sorted((k for k, v in _UNITS.items() if v is not None), key=len, reverse=True):
        t = re.sub(r"\b" + w + r"\b(?=\s*(?:-\s*)?(?:seconds?|secs?|s|minutes?|mins?|degrees?|deg)\b)", str(_UNITS[w]), t)
    t = re.sub(r"\b(?:for|four) (?=(?:seconds?|secs?)\b)", "4 ", t) if re.search(r"\bfor (?:seconds?|secs?)\b", t) and not re.search(r"\d", t) else t
    t = re.sub(r"(\d)\s*-\s*(second|sec|minute|degree)", r"\1 \2", t)
    t = re.sub(r"(\d)(s|sec|secs)\b", r"\1 \2", t)
    return t

_DIST = re.compile(r"\b\d+(?:\.\d+)?\s*(?:feet|foot|ft|meters?|metres?|m|yards?|yds?|inch(?:es)?|cm|centimet(?:er|re)s?)\b|"
                   r"\b(?:a|one|two|three|four|five|half a) (?:feet|foot|meters?|metres?|yards?)\b")
_DUR = re.compile(r"\b(\d+(?:\.\d+)?)\s*(seconds?|secs?|s|minutes?|mins?)\b")
_DEG = re.compile(r"\b(\d+(?:\.\d+)?)\s*(?:degrees?|deg)\b")
_FWD = re.compile(r"\b(forwards?|ahead|straight(?: ahead)?|fwd)\b")
_BWD = re.compile(r"\b(backwards?|backward|back ?up|reverse|in reverse|backing up)\b|\b(?:go|drive|move|run|roll|head) back\b(?! to\b)|^back\b(?! to\b)")
_TURN = re.compile(r"\b(turn|rotate|spin|pivot)\b")
_VERB = re.compile(r"^(?:go|drive|dr|try|move|run|roll|head|creep|inch|scoot|travel|back|backwards?|reverse|forward|forwards|turn|rotate|spin|pivot|"
                   r"keep going|start driving|start moving)\b")
_POLITE = re.compile(r"^(?:(?:can|could|would|will) you |please |i want you to |i'd like you to |go ahead and |now |just |and |so |ok |okay |alright )+")
_DEST = re.compile(r"\b(to (?:the|my|me|where|his|her|that|this)|home|charger|kitchen|room|toward|towards|over to|until|follow|me\b)")

def parse_motion(text, speed_mult=1.0):
    """'go forward for 4 seconds' -> {"op":"timed","lin":+v,"dur":4,...}; 'reverse 90 degrees' -> {"op":"turn","deg":-90}.
    Returns None if this is not a simple timed drive/turn. Duration: default 3 s if none parsed, hard cap 10 s."""
    t = strip_leadins(text)                 # natural lead-ins / tails ("I want you to", "can you", "please", "now")
    t = re.sub(r"^" + _WAKE, "", t).strip()
    t = _POLITE.sub("", t).strip()
    t = re.sub(r"[ ,]*(?:and then |and |then )?(?:stop|halt|pause)(?: after that| there| please)?$", "", t).strip()   # "... then stop/halt/pause"
    if not t or not _VERB.match(t): return None
    if len(t.split()) > 12 or _DEST.search(t) or _DIST.search(t): return None
    if re.search(r"\b(map|explore|wander|patrol|around the|follow|line|colou?r|track|find|look)\b", t): return None
    t = _nums(t)
    k = max(0.5, min(1.0, float(speed_mult or 1.0)))
    deg = _DEG.search(t)
    left = re.search(r"\b(left|counter ?clockwise|anti ?clockwise)\b", t); right = re.search(r"\b(right|clockwise)\b", t)
    if _TURN.search(t) or deg:
        if deg: d = float(deg.group(1))
        elif re.search(r"\b(around|180)\b", t): d = 180.0
        else: d = 90.0
        if right and not re.search(r"counter|anti", right.group(0) if right else ""): sign = -1
        elif left: sign = 1
        elif _BWD.search(t): sign = -1                       # "reverse 90 degrees" -> clockwise
        else: sign = 1
        d = max(5.0, min(360.0, d))
        return {"op": "turn", "deg": sign * d, "ang": round(BASE_ANG * k, 3), "requested": text, "dur_cap": TIMED_CAP}
    fwd = _FWD.search(t); bwd = _BWD.search(t)
    dm = _DUR.search(t)
    if not (fwd or bwd or dm): return None
    if fwd and bwd: return None
    sign = -1 if bwd else 1
    dur = None; clamped = False
    if dm:
        v = float(dm.group(1)); u = dm.group(2)
        dur = v * (60 if u.startswith("m") else 1)
    if dur is None or dur <= 0: dur = TIMED_DEFAULT; parsed = False
    else: parsed = True
    if dur > TIMED_CAP: dur, clamped = TIMED_CAP, True
    lin = round(min(MAX_LIN, BASE_LIN * k) * sign, 3)
    return {"op": "timed", "lin": lin, "ang": 0.0, "dur": round(dur, 2), "parsed_duration": parsed, "clamped": clamped,
            "requested": text}

def describe(p):
    if p["op"] == "turn":
        return "turn %d degrees %s" % (abs(p["deg"]), "left" if p["deg"] > 0 else "right")
    s = "%g second%s" % (p["dur"], "" if p["dur"] == 1 else "s")
    return "drive %s for %s%s" % ("forward" if p["lin"] > 0 else "backward", s,
                                  " (that's my 10 second limit)" if p.get("clamped") else "" if p.get("parsed_duration") else " (my default)")

# ------------------------------------------------------------------ barge-in drive + follow-up window
# Follow-up window (no wake word): measured from the END of the robot's playback. Was 5 s (FOLLOWUP_S default,
# counted from when speak() returned); now 20 s. Env: FOLLOWUP_S.
FOLLOWUP_WINDOW_S = float(E("FOLLOWUP_S", "20"))
# words a drive command needs for its shape/duration; kept even if the robot also said them (only with a drive verb
# John said himself, so a pure echo can never become a command)
_KEEP = {"for", "and", "then", "seconds", "second", "secs", "sec", "s", "degrees", "degree", "deg", "minutes", "minute",
         "half", "a", "an", "couple", "of", "few"}

def _spoken_words(spoken_texts):
    s = set()
    for x in spoken_texts or ():
        s |= set(_norm(x if isinstance(x, str) else x[1]).split())
    return s

def strip_echo(text, spoken_texts, keep_structure=False):
    """Self-speech filter: drop every word the robot itself was saying (the same rule barge_kill used).
    keep_structure=True also keeps numbers and duration/connective words so 'forward for 5 seconds' still parses."""
    sp = _spoken_words(spoken_texts); out = []
    for w in _norm(text).split():
        if w not in sp or (keep_structure and (w in _KEEP or re.match(r"^\d+(?:\.\d+)?$", w) or _UNITS.get(w))):
            out.append(w)
    return " ".join(out)

def followup_deadline(play_end, window=None):
    return float(play_end) + (FOLLOWUP_WINDOW_S if window is None else float(window))

def followup_open(t_listen, play_end, window=None):
    """True if listening started inside the no-wake-word follow-up window [end of playback, end + window)."""
    if not play_end: return False
    return -1.0 <= t_listen - play_end and t_listen < followup_deadline(play_end, window)


# ------------------------------------------------------------------ speaker-reference echo filter (2026-11-26 voicefix)
# Rolling TTS text + fuzzy/token overlap so the stop listener never treats the robot's own
# speaker as a command. "Hold still. 3, 2, 1." heard as "Go stop. 3-2-1." is echo; a clean
# "halt" during that countdown is not.
ECHO_HORIZON_S = float(E("ECHO_HORIZON_S", "8.0"))
PLAYBACK_ECHO_TAIL_S = float(E("PLAYBACK_ECHO_TAIL_S", "0.8"))
_CLEAN_HALT_RX = re.compile(
    r"^(?:(?:hey|ok|okay) )?(?:wally |wallie |walley )?"
    r"(?:halt|freeze|abort|cancel(?: that)?|disarm|whoa|woah|hold up|stand still|emergency (?:halt|abort|cancel))"
    r"(?: now| please| wally| wallie| walley)?$"
)
_WEAK_LEFT = {"go", "the", "a", "an", "to", "of", "and", "then", "ok", "okay", "hey", "hi", "please", "i", "you", "we", "it"}


def _echo_norm(t):
    """Normalize for echo compare: case/punct plus '3-2-1' -> '3 2 1'."""
    t = _norm(t)
    for _ in range(3):
        t = re.sub(r"(\d)\s*[-–—/]\s*(\d)", r"\1 \2", t)
    return re.sub(r"\s+", " ", t).strip()


def _edit_dist(a, b, cap=2):
    if a == b:
        return 0
    if abs(len(a) - len(b)) > cap:
        return cap + 1
    prev = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        cur = [i]
        for j, cb in enumerate(b, 1):
            cur.append(min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (ca != cb)))
        prev = cur
        if min(prev) > cap:
            return cap + 1
    return prev[-1]


def _fuzzy_tok_eq(a, b):
    if a == b:
        return True
    if len(a) >= 4 and len(b) >= 4:
        if _edit_dist(a, b, 1) <= 1:
            return True
        if difflib.SequenceMatcher(None, a, b).ratio() >= 0.80:
            return True
    return False


def is_clean_halt_phrase(text):
    t = _echo_norm(text)
    if not t:
        return False
    # "stop" is never a halt phrase (John, 2026-11-26)
    if re.search(r"\bstopp?ed?\b|\bstopping\b|\bstop\b", t) and not re.search(
            r"\b(halt|freeze|abort|cancel|disarm|whoa|woah)\b", t):
        return False
    return bool(_CLEAN_HALT_RX.match(t))


def _spoken_entries(spoken_texts, now=None, horizon_s=None):
    now = time.time() if now is None else float(now)
    horizon_s = ECHO_HORIZON_S if horizon_s is None else float(horizon_s)
    out = []
    for x in spoken_texts or ():
        if isinstance(x, (tuple, list)) and len(x) >= 2 and isinstance(x[0], (int, float)):
            ts, s = float(x[0]), x[1]
            if now - ts <= horizon_s:
                out.append(s if isinstance(s, str) else str(s))
        else:
            out.append(x if isinstance(x, str) else str(x))
    return out


def fuzzy_strip_echo(text, spoken_texts):
    """Drop heard tokens that fuzzy-match a recent TTS token (including hyphenated numbers)."""
    budget = []
    for x in spoken_texts or ():
        s = x[1] if isinstance(x, (tuple, list)) and len(x) >= 2 and not isinstance(x, str) else x
        budget.extend(_echo_norm(s).split())
    used = [False] * len(budget)
    left = []
    for w in _echo_norm(text).split():
        hit = False
        for i, sw in enumerate(budget):
            if not used[i] and _fuzzy_tok_eq(w, sw):
                used[i] = True
                hit = True
                break
        if not hit:
            left.append(w)
    return " ".join(left)


def speaker_echo(text, spoken_texts, now=None, horizon_s=None):
    """True when `text` is a hearing of our own recent TTS (fuzzy / token / countdown overlap).

    A clean halt/cancel phrase with no leftover TTS overlap is never treated as echo, so John
    can still say 'halt' while the speaker is finishing 'Hold still. 3, 2, 1.'
    """
    recent = _spoken_entries(spoken_texts, now=now, horizon_s=horizon_s)
    if not text or not recent:
        return False
    left = fuzzy_strip_echo(text, recent)
    spoken_join = " ".join(_echo_norm(s) for s in recent)
    # Resume/unlock phrases have their own echo filter (resume_over_playback). Do not
    # swallow "resume resume" just because TTS mentioned the word "resume".
    if resume_phrase(text) or resume_phrase(left):
        return False
    # "halt 3 2 1" against "Hold still. 3, 2, 1." -> leftover "halt" is a real command.
    if is_clean_halt_phrase(left):
        return False
    if is_clean_halt_phrase(text):
        # Bare "halt" is echo only if we ourselves just said a halt word.
        if re.search(r"\b(?:halt|freeze|abort|cancel|disarm|whoa|woah)\b", spoken_join):
            return True
        return False
    heard = _echo_norm(text)
    heard_toks = heard.split()
    if not heard_toks:
        return False
    lines = recent + [spoken_join]
    for spoken in lines:
        sp = _echo_norm(spoken)
        sp_toks = sp.split()
        if not sp_toks:
            continue
        matched = 0
        pool = list(sp_toks)
        for w in heard_toks:
            for i, sw in enumerate(pool):
                if sw is not None and _fuzzy_tok_eq(w, sw):
                    matched += 1
                    pool[i] = None
                    break
        coverage = matched / float(len(heard_toks))
        ratio = difflib.SequenceMatcher(None, heard, sp).ratio()
        if len(heard_toks) >= 2 and coverage >= 0.60:
            return True
        if len(heard_toks) >= 2 and ratio >= 0.55:
            return True
    if not left:
        return True
    if all(w in _WEAK_LEFT or re.fullmatch(r"\d+", w) for w in left.split()):
        if left != heard:
            return True
    return False



def bargein_decision(text, spoken_texts, speed_mult=1.0):
    """A transcript that overlapped the robot's own speech. Words the robot was saying are dropped first (echo).
    -> {"action": "kill"|"drive"|"latched"|"ignore", "left": John's words, "cmd": text to run, "motion": parse}
    kill   : same rule as before (kill_phrase(left, moving=True): stop/halt/freeze/emergency stop always win), except
             '<drive John said> ... then stop|halt|pause', the existing drive-then-stop exemption.
    drive  : John's own words contain a drive verb and parse as a timed drive/turn (3 s default, 10 s cap).
    latched: a drive, but the ESTOP latch is set -> the caller must not move (do_timed refuses as well)."""
    # 2026-11-05 natural: strip lead-ins BEFORE the echo mask. Root cause of log 08:21:13: the robot had just said
    # "What do you need?", so the mask removed John's "you" and "I want you to drive forward for 10 seconds" became
    # "i want to drive forward ..." which parse_motion could not read -> ignored.
    if announcement_echo(text, spoken_texts) or future_stop(text) or speaker_echo(text, spoken_texts):
        return {"action": "ignore", "left": "", "cmd": "", "motion": None}
    nat = strip_leadins(text) or _norm(text)
    left = strip_echo(nat, spoken_texts)
    keep = strip_echo(nat, spoken_texts, keep_structure=True)
    r = {"action": "ignore", "left": left, "cmd": keep, "motion": None}
    john_drive = bool(left) and bool(_DRIVE_VERB.search(_PRE_FILLER.sub(" ", left)))
    if left or strip_echo(text, spoken_texts):
        raw_left = strip_echo(text, spoken_texts)             # unchanged old rule as well: a kill never gets weaker
        if (kill_phrase(left, moving=True) or kill_phrase(raw_left, moving=True)) and not (john_drive and drive_then_stop(keep)):
            r["action"] = "kill"; return r
    if is_set() and resume_over_playback(text, spoken_texts):  # 'resume' over our speech while latched (echo-filtered)
        r["action"] = "resume"; return r
    if not left: return r
    if not john_drive: return r
    if re.search(r"\b" + _STOPW + r"\b", _norm(text)) and not drive_then_stop(keep):
        return r                            # a stop word inside a multi-step command (even if masked as echo): never drive
    pm = parse_motion(keep, speed_mult)
    if not pm: return r
    r["motion"] = pm; r["action"] = "latched" if is_set() else "drive"
    return r

# Overlap test for the main mic: speech counts as "over our playback" only if it STARTED while we were playing or
# within OVERLAP_TAIL_S (0.5 s self-echo guard) of the TRUE end of playback. Was: any playback end within 0.5 s of when
# the listen slice began (padded by the speaking.json 300 ms tail), which flagged replies John began after we stopped.
OVERLAP_TAIL_S = float(E("OVERLAP_TAIL_S", "0.5"))

def overlapped(t_onset, play_end, playing=False, tail=None):
    if playing: return True
    if not play_end: return False
    return t_onset < float(play_end) + (OVERLAP_TAIL_S if tail is None else float(tail))

# ------------------------------------------------------------------ re-latch self-voice filter (2026-11-05, .bak-relatch)
# ONLY for "stop phrase heard while ALREADY latched" (re-latch = restart the auto-clear timer). The first latch never
# comes through here: it stays instant and unfiltered. Log 08:28:20: the stop listener transcribed the robot's own
# "Emergency stop." from its pipe backlog after the 08:28:13 latch, stamped it with wall-clock read time (so it looked
# like it started after playback) and re-latched, restarting the 15 s timer.
_STEMS = {"stopped": "stop", "stopping": "stop", "stops": "stop", "halted": "halt", "halting": "halt", "woah": "whoa",
          "froze": "freeze", "freezing": "freeze", "estop": "stop", "e-stop": "stop"}
_ECHO_FILLER = {"the", "a", "an", "uh", "um", "oh", "ok", "okay", "so", "and", "it", "is"}

def _stem_words(text):
    return [_STEMS.get(w, w) for w in _norm(text).split()]

def own_line_echo(text, spoken_texts, cover=0.6):
    """True if the heard text is (a fragment of) a run of sentences the robot itself just said: every heard word
    (fillers aside) comes from that run of sentences, and it covers >= `cover` of it ('Emergency stop.' vs our 'Emergency stop.').
    A lone 'stop' against our 'Emergency stop.' covers 50 %, so John's own short stop is NOT treated as echo."""
    heard = [w for w in _stem_words(text) if w not in _ECHO_FILLER]
    if not heard: return False
    for x in spoken_texts or ():
        sents = [z for z in re.split(r"[.!?;]+", x if isinstance(x, str) else x[1]) if z.strip()]
        for sent in (" ".join(sents[i:j]) for i in range(len(sents)) for j in range(i + 1, len(sents) + 1)):   # contiguous spans
            ws = [w for w in _stem_words(sent) if w not in _ECHO_FILLER]
            if not ws: continue
            budget = {}
            for w in ws: budget[w] = budget.get(w, 0) + 1
            ok = True
            for w in heard:
                if budget.get(w, 0) > 0: budget[w] -= 1
                else: ok = False; break
            if ok and len(heard) >= cover * len(ws): return True
    return False

def relatch_decision(text, t_onset, play_end, playing=False, spoken_texts=(), tail=None):
    """Already latched + a stop phrase: re-latch (restart the auto-clear timer) only if it is NOT the robot's own voice.
    -> (ok, why). (1) speech that started during our playback or within the OVERLAP_TAIL_S echo tail -> no;
    (2) text matching a sentence of our own recent lines ('Emergency stop', ...) -> no; (3) must be a stop phrase.
    Never call this for the first latch (not latched): that one is instant and unfiltered."""
    if overlapped(t_onset, play_end, playing, tail): return False, "started during own playback/echo tail"
    if own_line_echo(text, spoken_texts): return False, "matches own recent line"
    if not kill_phrase(text, moving=True): return False, "no stop phrase"
    return True, "john"

# ------------------------------------------------------------------ auto-clear (ESTOP_AUTOCLEAR_S)
def autoclear_s(v=None):
    """Seconds before a timer clear. Product default is 0 (disabled). Junk also disables.

    A fresh move or resume/unlock clears a normal stop. The timer is not that unlock.
    """
    v = E("ESTOP_AUTOCLEAR_S", "0") if v is None else v
    try: return max(0.0, float(str(v).strip() or "0"))
    except ValueError: return 0.0

def latch_sig(path=None):
    """Identity of the current latch (mtime_ns, size, t) or None if not latched. Every estop() / clap / touch rewrites
    the file, so a new stop gives a new signature (that is what restarts the auto-clear timer)."""
    p = path or ESTOP
    try: st = os.stat(p)
    except OSError: return None
    t = None
    try:
        with open(p) as f: t = float(json.load(f).get("t"))
    except Exception: pass
    return (st.st_mtime_ns, st.st_size, t)

def latch_time(sig):
    return sig[2] if sig[2] is not None else sig[0] / 1e9      # JSON "t" from estop(), else file mtime (SSH touch)

class AutoClear:
    """Releases the ESTOP latch once it has been set for `timeout` s. Latch ONLY: calls clear('auto') and nothing else -
    no gate request, no Twist, no mission/feature/explore resume (those were cancelled by the stop and stay cancelled).
    A new stop rewrites the file -> new signature -> the timer restarts from that latch. Call step() from a poll thread."""
    def __init__(self, timeout=None, clock=time.time, on_clear=None):
        self.timeout = autoclear_s() if timeout is None else max(0.0, float(timeout))
        self.clock = clock; self.on_clear = on_clear; self.sig = None; self.since = None
        self.born = self.clock(); self.hold = False

    def step(self):
        if self.timeout <= 0: return False
        sig = latch_sig()
        if sig is None:
            self.sig = self.since = None; self.hold = False; return False
        now = self.clock()
        if sig != self.sig:                                  # first sight of this latch (or a re-latch): (re)start
            self.sig = sig; lt = latch_time(sig)
            # Already expired before this process existed: keep it. A voice restart
            # must not clear a normal stop. A latch written during this process still times out.
            if lt + self.timeout < self.born:
                self.hold = True; self.since = None
            else:
                self.hold = False
                self.since = lt if lt <= now else now            # future stamp / clock jump: count from now
        if self.hold: return False
        if now - self.since < self.timeout: return False
        if latch_sig() != sig: return False                  # re-latched this instant: next step restarts the timer
        if not clear("auto"):
            self.hold = True
            return False
        log("ESTOP AUTO-CLEARED after %gs" % self.timeout)
        self.sig = self.since = None
        if self.on_clear:
            try: self.on_clear()
            except Exception as ex: log("auto-clear on_clear failed: %s" % ex)
        return True

# ------------------------------------------------------------------ clap config
def clap_cfg():
    try: return json.load(open(CLAP_CFG))
    except Exception: return {"sensitivity": "high"}

def clap_set(**kw):
    d = clap_cfg(); d.update(kw); _write(CLAP_CFG, d); return d

_LEVELS = ["low", "med", "high", "max"]
def clap_step(direction):
    cur = str(clap_cfg().get("sensitivity", "high"))
    i = _LEVELS.index(cur) if cur in _LEVELS else 2
    i = max(0, min(len(_LEVELS) - 1, i + (1 if direction > 0 else -1)))
    clap_set(sensitivity=_LEVELS[i]); return _LEVELS[i]


# ------------------------------------------------------------------ 2026-11-26 voicefix: "stop" is not a command (John)
# "stop", "wally stop", "go stop", "we stop", and "emergency stop" are no longer recognised
# triggers (they were repeatedly false-fired by Whisper mishears of TTS). Remaining halt/cancel
# phrases: halt, freeze, abort, cancel, cancel that, disarm, whoa, woah, hold up, stand still,
# emergency halt, emergency abort, and the same with a Wally name prefix/suffix.
_W_NAME = r"(?:wally|wallie|walley)"
_HALT_CORE = r"(?:halt|freeze|abort|cancel|disarm|whoa|woah|hold up|stand still)"
_W_STOP = re.compile(r"^(?:(?:hey|ok|okay) )?" + _W_NAME + r" ?" + _HALT_CORE + r"(?: now| please)?$"
                     r"|^" + _HALT_CORE + r" " + _W_NAME + r"(?: now| please)?$"
                     r"|^(?:please |ok |okay )?" + _HALT_CORE + r"(?: now| please)?$")
_W_EMERG = re.compile(r"^(?:(?:hey|ok|okay) )?(?:" + _W_NAME + r" )?emergency (?:halt|abort|cancel)(?: now| please)?$")


def persistent_emergency(text):
    if _quoted_emergency(text or ""):
        return False
    t = _norm(text or "")
    if not t or re.search(r"\b(not|never|don'?t|do not|no)\b.{0,30}\bemergency (?:halt|abort|cancel)\b", t):
        return False
    # "emergency stop" is intentionally not a latch phrase anymore.
    return bool(_W_EMERG.match(t) or re.search(r"\bemergency (?:halt|abort|cancel)\b", t))


def _negated_stop(t):
    return bool(re.search(r"\b(don'?t|dont|never|not|without|do not)\s+" + _STOPW + r"\b", t or ""))


def _has_legacy_stop_word(t):
    """True if the only would-be trigger is a forbidden 'stop' word, not a remaining halt phrase."""
    return bool(re.search(r"\bstopp?ed?\b|\bstopping\b|\bstop\b", t or ""))


def kill_phrase(text, moving=False):
    """Halt / cancel detector. 'stop' / 'wally stop' / 'go stop' / 'we stop' never match."""
    t = _norm(text)
    if not t:
        return False
    if drive_then_stop(t):
        return False
    s = strip_leadins(t)
    if (is_clean_halt_phrase(t) or is_clean_halt_phrase(s)
            or _W_STOP.match(t) or _W_STOP.match(s) or _W_EMERG.match(t) or _W_EMERG.match(s)):
        return True
    if _has_legacy_stop_word(t) and not re.search(r"\b" + _STOPW + r"\b", t):
        return False
    if moving:
        if _negated_stop(t):
            return False
        if re.search(r"\b" + _STOPW + r"\b", t):
            return True
        if re.search(r"\b(?:we|wally|wallie|walley)\s+" + _STOPW + r"\b", t):
            return True
    return False


def plain_halt(text, moving=False):
    if persistent_emergency(text) or _quoted_emergency(text or ""):
        return False
    t = _norm(text)
    if not t:
        return False
    if _W_EMERG.match(t):
        return False
    if _negated_stop(t):
        return False
    s = strip_leadins(t)
    if is_clean_halt_phrase(t) or is_clean_halt_phrase(s) or _W_STOP.match(t) or _W_STOP.match(s):
        return True
    if _has_legacy_stop_word(t) and not re.search(r"\b" + _STOPW + r"\b", t):
        return False
    if moving and not drive_then_stop(t) and re.search(r"\b" + _STOPW + r"\b", t):
        return True
    return False


def standalone_stop(text):
    t = _norm(text)
    return bool(t) and bool(is_clean_halt_phrase(t) or _W_STOP.match(t) or _W_EMERG.match(t) or t in
                            ("halt", "freeze", "whoa", "woah", "abort", "cancel", "disarm",
                             "hold up", "holdup", "stand still",
                             "emergency halt", "emergency abort", "emergency cancel"))
