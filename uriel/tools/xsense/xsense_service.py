#!/usr/bin/env python
r"""Jarvis X-Sense sidecar (jarvis-xsense-20261128). READ-ONLY.

Polls the X-Sense cloud (the base station has no local interface: no open TCP ports, no mDNS/SSDP)
through the open-source python-xsense library and serves a tiny GET-only JSON API on localhost.

  GET /status  -> state: not_configured | ok | offline | alarm | error, station, detectors, alarm
  GET /health  -> {"ok": true}

Credentials come from xsense.json in the private secrets folder  {"username": "...", "password": "..."}
(ACL: SYSTEM + the local user, read-only). They are never printed, logged or served.
This service only calls the library's read paths (load_all, get_station_state, get_state). It never calls
action/set_state/do_thing, so it cannot test, mute or change any device. It sends nothing outbound except the
read-only cloud polls. Alarm transitions are appended to logs\xsense-alerts.log (local file only).
"""
import argparse, json, os, sys, threading, time, traceback
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SECRETS = os.environ.get('XSENSE_SECRETS') or os.path.join(os.environ.get('URIEL_SECRETS_DIR') or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'jarvis-secrets'), 'xsense.json')
HERE = os.path.dirname(os.path.abspath(__file__))
LOGDIR = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'logs')
POLL_SECS = 30
LOGIN_BACKOFF = 600  # after a failed login wait 10 minutes (avoid account lockout)
ALLOWED_ORIGINS = {'http://localhost:8765', 'http://localhost:8765'}

HINT = ("Not configured: X-Sense app email + password needed. Save them as JSON "
        '{"username":"...","password":"..."} in the private secrets folder (xsense.json)')

lock = threading.Lock()
STATE = {'state': 'not_configured', 'hint': HINT, 'updated': None, 'polled_at': None, 'error': None,
         'station': None, 'detectors': [], 'alarm': {'active': False, 'since': None, 'sources': []},
         'poll_secs': POLL_SECS}
_alarm_since = None


def now_iso():
    return datetime.now().astimezone().isoformat(timespec='seconds')


def log_alert(kind, payload):
    try:
        os.makedirs(LOGDIR, exist_ok=True)
        with open(os.path.join(LOGDIR, 'xsense-alerts.log'), 'a', encoding='utf-8') as f:
            f.write(json.dumps({'t': now_iso(), 'event': kind, **payload}) + '\n')
    except Exception:
        pass


def load_creds():
    try:
        with open(SECRETS, 'r', encoding='utf-8-sig') as f:
            d = json.load(f)
        u = (d.get('username') or d.get('email') or '').strip()
        p = d.get('password') or ''
        return (u, p) if u and p else None
    except FileNotFoundError:
        return None
    except Exception:
        return None


FAILMARK = os.path.join(LOGDIR, 'xsense-authfail.json')


def _creds_mtime():
    try:
        return os.path.getmtime(SECRETS)
    except Exception:
        return None


def mark_auth_failed(msg):
    # Remember that THESE saved credentials were rejected so a restart never retries them.
    try:
        os.makedirs(LOGDIR, exist_ok=True)
        with open(FAILMARK, 'w', encoding='utf-8') as f:
            json.dump({'t': now_iso(), 'creds_mtime': _creds_mtime()}, f)
    except Exception:
        pass


def auth_blocked():
    try:
        with open(FAILMARK, 'r', encoding='utf-8') as f:
            m = json.load(f)
        if m.get('creds_mtime') is not None and m.get('creds_mtime') == _creds_mtime():
            with lock:
                STATE.update(state='error', polled_at=now_iso(),
                             error='login failed: AuthFailed (saved credentials were rejected; waiting for new credentials, no login attempted)')
            return True
    except Exception:
        pass
    return False

def room_name(station, room_id):
    rooms = getattr(station.house, 'rooms', None) or []
    try:
        if isinstance(rooms, dict):
            r = rooms.get(room_id)
            return (r.get('roomName') if isinstance(r, dict) else r) or None
        for r in rooms:
            if str(r.get('roomId')) == str(room_id):
                return r.get('roomName')
    except Exception:
        pass
    return None


def kind_of(dtype):
    try:
        from xsense.entity_map import entities
        t = entities.get(dtype, {}).get('type')
        return t.value if t else None
    except Exception:
        return None


def snapshot(api, houses):
    stations, dets = [], []
    alarm_sources = []
    for h in houses.values():
        for st in (h.stations or {}).values():
            d = dict(st.data or {})
            stations.append({
                'name': st.name or 'X-Sense base station', 'type': st.type, 'sn': st.sn,
                'house': h.name, 'online': bool(st.online) if st.online is not None else None,
                'wifi_rssi': d.get('wifiRSSI'), 'has_alarm': bool(st.has_alarm),
                'sw': d.get('sw'), 'safe_mode': st.safe_mode,
            })
            if st.has_alarm:
                alarm_sources.append({'station': st.name, 'detector': None, 'reason': 'station reports an active alarm'})
            for dev in (st.devices or {}).values():
                dd = dict(dev.data or {})
                alarm = bool(dd.get('alarmStatus'))
                co_ppm = dd.get('coPpm')
                co_hi = isinstance(co_ppm, int) and co_ppm >= 50
                k = kind_of(dev.type)
                rec = {
                    'name': dev.name or dev.sn, 'type': dev.type, 'kind': k, 'sn': dev.sn,
                    'room': room_name(st, dev.room_id), 'station': st.name,
                    'online': dev.online,
                    'battery': dd.get('batInfo'),  # library scale 0..3
                    'rf_level': dd.get('rfLevel'),
                    'alarm': alarm, 'co_ppm': co_ppm, 'co_alert': co_hi,
                    'muted': dd.get('muteStatus'), 'life_end': dd.get('isLifeEnd'),
                    'last_report': dd.get('time') or dd.get('onlineTime'),
                    'last_test': dd.get('selfTestTime') or dd.get('testTime'),
                    'last_alarm': dd.get('alarmTime') or dd.get('lastAlarmTime'),
                    'temperature': dd.get('temperature'), 'humidity': dd.get('humidity'),
                }
                dets.append(rec)
                if alarm or co_hi:
                    alarm_sources.append({'station': st.name, 'detector': rec['name'], 'room': rec['room'],
                                          'reason': ('CO %s ppm' % co_ppm) if co_hi and not alarm else 'alarm active (%s)' % (k or dev.type)})
    return stations, dets, alarm_sources


def poller():
    global _alarm_since
    api = None; houses = None; polls = 0; next_login = 0; creds = None
    while True:
        try:
            creds = load_creds()
            if not creds:
                api = None
                with lock:
                    STATE.update(state='not_configured', hint=HINT, error=None, polled_at=now_iso(),
                                 station=None, detectors=[], alarm={'active': False, 'since': None, 'sources': []})
                time.sleep(POLL_SECS); continue
            if api is None:
                if time.time() < next_login:
                    time.sleep(5); continue
                if auth_blocked(): time.sleep(POLL_SECS); continue
                from xsense import XSense
                _a = XSense(); _a.init(); _a.login(*creds); api = _a; houses = None
            if houses is None or polls % 20 == 0:
                api.load_all(); houses = api.houses
            polls += 1
            for h in houses.values():
                for st in (h.stations or {}).values():
                    try: api.get_station_state(st)
                    except Exception as e: st._state_err = str(e)[:120]
                    api.get_state(st)
            stations, dets, srcs = snapshot(api, houses)
            if not stations:
                raise RuntimeError('logged in but no base station on this X-Sense account')
            active = bool(srcs)
            online = all(s['online'] is not False for s in stations)
            if active and _alarm_since is None:
                _alarm_since = now_iso(); log_alert('ALARM_START', {'sources': srcs})
            elif not active and _alarm_since is not None:
                log_alert('ALARM_CLEAR', {'since': _alarm_since}); _alarm_since = None
            with lock:
                STATE.update(state='alarm' if active else ('ok' if online else 'offline'), hint=None, error=None,
                             updated=now_iso(), polled_at=now_iso(), station=stations[0], stations=stations,
                             detectors=dets, alarm={'active': active, 'since': _alarm_since, 'sources': srcs})
        except Exception as e:
            msg = ('%s: %s' % (type(e).__name__, str(e)))[:200]
            msg = msg.replace(creds[1], '***') if creds else msg
            name = type(e).__name__
            if api is None or name in ('NotAuthorizedException', 'APIFailure', 'SessionExpired', 'ClientError', 'AuthFailed', 'UserNotFoundException'):
                api = None; houses = None; next_login = time.time() + LOGIN_BACKOFF
                if 'Auth' in name or 'UserNotFound' in name or 'Incorrect username' in msg:
                    mark_auth_failed(msg)
                    msg = 'login failed: ' + name + ' (saved credentials rejected; no more attempts until they are re-entered)'
                else:
                    msg += ' (login/session problem; retry in %d min)' % (LOGIN_BACKOFF // 60)
            with lock:
                STATE.update(state='error', error=msg, polled_at=now_iso())
            log_alert('POLL_ERROR', {'error': msg})
        time.sleep(POLL_SECS)


class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def _send(self, code, obj):
        b = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Cache-Control', 'no-store')
        o = self.headers.get('Origin')
        if o in ALLOWED_ORIGINS:
            self.send_header('Access-Control-Allow-Origin', o); self.send_header('Vary', 'Origin')
        self.send_header('Content-Length', str(len(b)))
        self.end_headers(); self.wfile.write(b)
    def do_GET(self):
        p = self.path.split('?')[0]
        if p == '/health': return self._send(200, {'ok': True, 'service': 'xsense', 'readonly': True})
        if p == '/status':
            with lock: return self._send(200, dict(STATE))
        self._send(404, {'error': 'not found'})
    def do_POST(self): self._send(405, {'error': 'read-only service'})
    do_PUT = do_DELETE = do_PATCH = do_POST


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--host', default='localhost'); ap.add_argument('--port', type=int, default=8774)
    a = ap.parse_args()
    threading.Thread(target=poller, daemon=True).start()
    ThreadingHTTPServer((a.host, a.port), H).serve_forever()
