#!/usr/bin/env python3
"""Uriel (formerly Uriel) local TTS sidecar (Kokoro-ONNX). Bind localhost only. Marker: jarvis-voices-20261127.
Does not talk to Wally, MeshCore, or the network once the model files are on disk."""
from __future__ import annotations

import argparse, io, json, os, sys, traceback, wave
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

ROOT = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(ROOT, "models", "kokoro-v1.0.onnx")
VOICES = os.path.join(ROOT, "models", "voices-v1.0.bin")

# Six assistant voices. id is the Kokoro voice key.
CATALOG = [
    {
        "id": "am_michael",
        "label": "Gbot-like",
        "gender": "male",
        "accent": "American",
        "lang": "en-us",
        "default": True,
        "note": "Warm, conversational American male. Closest natural stand-in for Grok Bot's own voice, which cannot be exported.",
    },
    {
        "id": "bm_george",
        "label": "George (British, Jarvis-like)",
        "gender": "male",
        "accent": "British",
        "lang": "en-gb",
        "default": False,
        "note": "Measured British male, the formal 'Jarvis-like' option.",
    },
    {
        "id": "af_heart",
        "label": "Heart (American)",
        "gender": "female",
        "accent": "American",
        "lang": "en-us",
        "default": False,
        "note": "Natural, warm American female (Kokoro flagship).",
    },
    {
        "id": "af_bella",
        "label": "Bella (American)",
        "gender": "female",
        "accent": "American",
        "lang": "en-us",
        "default": False,
        "note": "Expressive American female, distinct from Heart.",
    },
    {
        "id": "am_fenrir",
        "label": "Fenrir (American)",
        "gender": "male",
        "accent": "American",
        "lang": "en-us",
        "default": False,
        "note": "Deeper American male, distinct from Gbot-like.",
    },
    {
        "id": "bf_emma",
        "label": "Emma (British)",
        "gender": "female",
        "accent": "British",
        "lang": "en-gb",
        "default": False,
        "note": "Clear British female.",
    },
]
IDS = {v["id"]: v for v in CATALOG}
DEFAULT_ID = "am_michael"
kokoro = None
ready_error = None


def load_model():
    global kokoro, ready_error
    try:
        from kokoro_onnx import Kokoro
        if not os.path.isfile(MODEL) or not os.path.isfile(VOICES):
            raise FileNotFoundError(f"Missing model files: {MODEL} / {VOICES}")
        kokoro = Kokoro(MODEL, VOICES)
        ready_error = None
        print("tts ready, voices available:", sorted(getattr(kokoro, "voices", {}) or []), flush=True)
    except Exception as e:
        ready_error = str(e)
        kokoro = None
        print("tts load failed:", e, flush=True)
        traceback.print_exc()


def synth(text: str, voice: str, speed: float):
    if kokoro is None:
        raise RuntimeError(ready_error or "TTS model not loaded")
    meta = IDS.get(voice) or IDS[DEFAULT_ID]
    voice = meta["id"]
    speed = max(0.5, min(2.0, float(speed or 1.0)))
    text = (text or "").strip()
    if not text:
        raise ValueError("empty text")
    if len(text) > 4000:
        text = text[:4000]
    lang = meta.get("lang") or "en-us"
    samples, sr = kokoro.create(text, voice=voice, speed=speed, lang=lang)
    import numpy as np
    pcm = np.asarray(samples)
    if pcm.dtype != np.int16:
        pcm = np.clip(pcm, -1.0, 1.0)
        pcm = (pcm * 32767.0).astype(np.int16)
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sr))
        w.writeframes(pcm.tobytes())
    return buf.getvalue(), int(sr), int(len(pcm))


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        sys.stdout.write("tts " + (fmt % args) + "\n")
        sys.stdout.flush()

    def _json(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _wav(self, data):
        self.send_response(200)
        self.send_header("Content-Type", "audio/wav")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0:
            return {}
        raw = self.rfile.read(min(n, 200_000))
        try:
            return json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            return {}

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/health", "/"):
            available = []
            try:
                available = list(getattr(kokoro, "voices", {}) or [])
            except Exception:
                pass
            return self._json(200 if kokoro else 503, {
                "ok": kokoro is not None,
                "engine": "kokoro-onnx",
                "error": ready_error,
                "catalog": CATALOG,
                "default": DEFAULT_ID,
                "available": available,
            })
        if u.path == "/voices":
            return self._json(200, {"ok": True, "engine": "kokoro-onnx", "voices": CATALOG, "default": DEFAULT_ID})
        if u.path == "/speak":
            q = parse_qs(u.query)
            text = (q.get("text") or [""])[0]
            voice = (q.get("voice") or [DEFAULT_ID])[0]
            speed = float((q.get("speed") or q.get("rate") or ["1"])[0] or 1)
            try:
                data, sr, n = synth(text, voice, speed)
                self.send_response(200)
                self.send_header("Content-Type", "audio/wav")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("X-Sample-Rate", str(sr))
                self.send_header("X-Samples", str(n))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
            except Exception as e:
                return self._json(400, {"ok": False, "error": str(e)})
            return
        return self._json(404, {"error": "not found"})

    def do_POST(self):
        u = urlparse(self.path)
        if u.path != "/speak":
            return self._json(404, {"error": "not found"})
        b = self._read_json()
        try:
            data, sr, n = synth(str(b.get("text") or ""), str(b.get("voice") or DEFAULT_ID), float(b.get("speed") or b.get("rate") or 1))
            self.send_response(200)
            self.send_header("Content-Type", "audio/wav")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("X-Sample-Rate", str(sr))
            self.send_header("X-Samples", str(n))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        except Exception as e:
            return self._json(400, {"ok": False, "error": str(e)})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=8770)
    args = ap.parse_args()
    if args.host not in ("localhost", "localhost", "::1"):
        print("refusing to bind a non-loopback address", file=sys.stderr)
        sys.exit(2)
    load_model()
    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"tts listening on http://{args.host}:{args.port}", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
