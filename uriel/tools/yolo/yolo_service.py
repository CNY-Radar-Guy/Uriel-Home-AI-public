"""Uriel (formerly Uriel) local YOLO sidecar (jarvis-yolo-20261128, extended by jarvis-yololabel-20261128).

localhost only. POST /detect takes one JPEG and returns boxes, labels and confidence.
Frames are never sent anywhere. Reuses the wally-vision venv (torch cu128) read-only.
jarvis-yololabel-20261128 adds:
  * the active model comes from models\\yolo-custom\\registry.json (base fallback)
  * POST /reload?model=<path>  hot-swaps the model (only files under models\\yolo-custom)
  * label memory: POST /memory/add, POST /memory/remove; each detection is compared with
    remembered crops (frozen base-backbone embedding + colour histogram) so a user label
    "sticks" on the next frame before retraining ("remembered" vs "model").
Exits by itself after IDLE seconds without requests so GPU memory is released.
"""
import argparse, json, os, sys, threading, time, queue, uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
JROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
CUSTOM_DIR = os.path.join(JROOT, 'models', 'yolo-custom')
REGISTRY = os.path.join(CUSTOM_DIR, 'registry.json')
BASE_COPY = os.path.join(CUSTOM_DIR, 'base-yolo11n.pt')
MEMORY_FILE = os.path.join(JROOT, 'data', 'yolo-labels', 'memory.json')
os.environ.setdefault('YOLO_CONFIG_DIR', os.path.join(HERE, 'cfg'))
os.environ.setdefault('YOLO_VERBOSE', 'False')

ap = argparse.ArgumentParser()
ap.add_argument('--host', default='localhost')
ap.add_argument('--port', type=int, default=8773)
ap.add_argument('--model', default=os.environ.get('URIEL_YOLO_MODEL') or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'wally-vision', 'models', 'yolo11n.pt'))
ap.add_argument('--imgsz', type=int, default=640)
ap.add_argument('--idle', type=int, default=1800)
ap.add_argument('--device', default='auto')
ap.add_argument('--mem-thr', type=float, default=0.0)  # 0 = use memory.json / built-in default
args = ap.parse_args()
if args.host not in ('localhost', 'localhost'):
    print('refusing to bind to a non-loopback address', flush=True); sys.exit(2)

import numpy as np, cv2, torch
from ultralytics import YOLO, settings
try:
    settings.update({'sync': False})
except Exception:
    pass

BASE_PATH = BASE_COPY if os.path.exists(BASE_COPY) else args.model


def active_model_path():
    try:
        with open(REGISTRY, 'r', encoding='utf-8') as f:
            reg = json.load(f)
        act = reg.get('active') or 'base'
        if act != 'base':
            for v in reg.get('versions', []):
                if v.get('name') == act and os.path.exists(v.get('path', '')):
                    return v['path'], act
    except Exception:
        pass
    return BASE_PATH, 'base'


state = {'device': 'cpu', 'gpu': '', 'half': False, 'loaded': False, 'n': 0, 'total_ms': 0.0, 'last_ms': 0.0, 'last_req': time.time(), 'err': '', 'started': time.time(),
         'model_path': '', 'model_name': 'base'}
M = {'model': None, 'names': {}, 'name2id': {}, 'embed': None}
BASE_NAMES = set()
POS_THR_DEFAULT, NEG_THR_DEFAULT = 0.92, 0.92
mem_lock = threading.Lock()
memory = {'version': 1, 'pos_thr': POS_THR_DEFAULT, 'neg_thr': NEG_THR_DEFAULT, 'items': []}


def load_memory():
    global memory
    try:
        with open(MEMORY_FILE, 'r', encoding='utf-8') as f:
            m = json.load(f)
        if isinstance(m, dict) and isinstance(m.get('items'), list):
            memory = m
    except Exception:
        pass
    memory.setdefault('pos_thr', POS_THR_DEFAULT); memory.setdefault('neg_thr', NEG_THR_DEFAULT)
    for it in memory['items']:
        it['_v'] = np.asarray(it.get('vec') or [], dtype=np.float32)


def save_memory():
    os.makedirs(os.path.dirname(MEMORY_FILE), exist_ok=True)
    out = {'version': 1, 'pos_thr': memory['pos_thr'], 'neg_thr': memory['neg_thr'],
           'items': [{k: v for k, v in it.items() if k != '_v'} for it in memory['items']]}
    tmp = MEMORY_FILE + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(out, f)
    os.replace(tmp, MEMORY_FILE)


def pick_device():
    if args.device != 'auto':
        return args.device
    return 'cuda:0' if torch.cuda.is_available() else 'cpu'


def load_model(path, name):
    m = YOLO(path)
    M['model'] = m
    M['names'] = dict(m.names)
    M['name2id'] = {v: k for k, v in M['names'].items()}
    state['model_path'] = path; state['model_name'] = name


def run(img, conf, ids):
    return M['model'].predict(img, imgsz=args.imgsz, conf=conf, iou=0.5, classes=ids, device=state['device'], verbose=False, max_det=60)[0]


# ---- embedding: frozen BASE backbone (layers 0-9, all "from -1") pooled + HSV histogram ----
def build_embedder():
    base = YOLO(BASE_PATH)
    BASE_NAMES.update(base.names.values())
    layers = list(base.model.model)[:10]
    net = torch.nn.Sequential(*layers).eval()
    for p in net.parameters():
        p.requires_grad_(False)
    net.to(state['device'])
    M['embed'] = net


def crops_of(img, boxes):
    h, w = img.shape[:2]
    out = []
    for b in boxes:
        x1, y1, x2, y2 = b
        bw, bh = (x2 - x1) * w, (y2 - y1) * h
        px, py = bw * 0.0, bh * 0.0
        X1 = int(max(0, x1 * w - px)); Y1 = int(max(0, y1 * h - py)); X2 = int(min(w, x2 * w + px)); Y2 = int(min(h, y2 * h + py))
        if X2 - X1 < 4 or Y2 - Y1 < 4:
            X1, Y1, X2, Y2 = 0, 0, min(w, 4), min(h, 4)
        out.append(img[Y1:Y2, X1:X2])
    return out


def embed(img, boxes):
    # crop -> 128x256, frozen base backbone (layers 0-9) pooled into 3 horizontal bands + 3-band HSV histogram.
    # Tuned on a test photo: same object across frames >= 0.95, different people <= 0.87 (threshold 0.92).
    if not boxes:
        return []
    crops = crops_of(img, boxes)
    batch = []
    hists = []
    for c in crops:
        r = cv2.resize(c, (128, 256), interpolation=cv2.INTER_AREA)
        batch.append(cv2.cvtColor(r, cv2.COLOR_BGR2RGB))
        hsv = cv2.cvtColor(r, cv2.COLOR_BGR2HSV)
        parts = []
        for k in range(3):
            seg = hsv[k * 85:(k + 1) * 85]
            hh = cv2.calcHist([seg], [0, 1], None, [12, 4], [0, 180, 0, 256]).flatten().astype(np.float32)
            hh = np.sqrt(hh); hh /= (np.linalg.norm(hh) + 1e-6)
            parts.append(hh)
        hists.append(np.concatenate(parts) / np.sqrt(3.0))
    x = torch.from_numpy(np.stack(batch)).permute(0, 3, 1, 2).float().div(255.0).to(state['device'])
    with torch.no_grad():
        f = M['embed'](x)
        f = torch.nn.functional.adaptive_avg_pool2d(f, (3, 1)).flatten(1)
        f = torch.nn.functional.normalize(f, dim=1).cpu().numpy()
    vecs = []
    for i in range(len(crops)):
        v = np.concatenate([f[i], hists[i]]).astype(np.float32)
        v /= (np.linalg.norm(v) + 1e-6)
        vecs.append(v)
    return vecs


def warm():
    dev = pick_device()
    state['device'] = dev
    if dev.startswith('cuda'):
        state['gpu'] = torch.cuda.get_device_name(0)
    path, name = active_model_path()
    load_model(path, name)
    blank = np.zeros((360, 640, 3), dtype=np.uint8)
    try:
        run(blank, 0.5, None); build_embedder(); embed(blank, [[0.1, 0.1, 0.5, 0.5]])
    except Exception as e:  # GPU path failed -> fall back to CPU
        state['err'] = 'gpu failed, using cpu: ' + str(e)[:160]
        state['device'] = 'cpu'; state['gpu'] = ''
        run(blank, 0.5, None); build_embedder(); embed(blank, [[0.1, 0.1, 0.5, 0.5]])
    load_memory()
    state['loaded'] = True


jobs = queue.Queue()


def worker():
    # warm-up and every torch call run on this single long-lived thread (cuDNN handles are per-thread)
    try:
        warm()
        print('yolo ready model=%s (%s) device=%s gpu=%s memory=%d' % (os.path.basename(state['model_path']), state['model_name'], state['device'], state['gpu'], len(memory['items'])), flush=True)
    except Exception as e:
        state['err'] = 'warm-up failed: ' + str(e)[:200]
        print(state['err'], flush=True)
        os._exit(3)
    while True:
        fn, box, ev = jobs.get()
        try:
            t0 = time.perf_counter()
            try:
                box['res'] = fn()
            except Exception as e:
                if state['device'] != 'cpu' and 'cuda' in str(e).lower():
                    state['err'] = 'gpu error, using cpu: ' + str(e)[:160]
                    state['device'] = 'cpu'
                    M['embed'].to('cpu')
                    box['res'] = fn()
                else:
                    raise
            box['ms'] = (time.perf_counter() - t0) * 1000.0
        except Exception as e:
            box['err'] = e
        ev.set()


def submit(fn, timeout=60):
    box = {}
    ev = threading.Event()
    jobs.put((fn, box, ev))
    if not ev.wait(timeout):
        raise RuntimeError('detector timed out')
    if 'err' in box:
        raise box['err']
    return box['ms'], box['res']


def detect_job(img, conf, ids, use_mem):
    res = run(img, conf, ids)
    names = M['names']
    dets = []
    b = res.boxes
    if b is not None and len(b):
        xyxyn = b.xyxyn.cpu().numpy(); cf = b.conf.cpu().numpy(); cl = b.cls.cpu().numpy().astype(int)
        for i in range(len(cf)):
            x1, y1, x2, y2 = [float(max(0.0, min(1.0, v))) for v in xyxyn[i]]
            lab = names.get(int(cl[i]), str(int(cl[i])))
            dets.append({'label': lab, 'conf': round(float(cf[i]), 3), 'box': [round(x1, 4), round(y1, 4), round(x2, 4), round(y2, 4)],
                         'src': 'model', 'custom': lab not in BASE_NAMES})
    suppressed = 0
    if use_mem and dets:
        with mem_lock:
            items = [it for it in memory['items'] if len(it.get('_v', [])) > 0]
        if items:
            want = [i for i, d in enumerate(dets) if any(it['base'] == d['label'] or it['label'] == d['label'] for it in items)]
            if want:
                vecs = embed(img, [dets[i]['box'] for i in want])
                drop = set()
                for k, i in enumerate(want):
                    d = dets[i]
                    best = {'pos': (0.0, None), 'neg': (0.0, None)}
                    for it in items:
                        if it['base'] != d['label'] and it['label'] != d['label']:
                            continue
                        s = float(np.dot(vecs[k], it['_v']))
                        kind = 'neg' if it['kind'] == 'neg' else 'pos'
                        if s > best[kind][0]:
                            best[kind] = (s, it)
                    ps, pit = best['pos']; ns, nit = best['neg']
                    if nit is not None and ns >= memory['neg_thr'] and ns >= ps:
                        drop.add(i); suppressed += 1
                    elif pit is not None and ps >= memory['pos_thr']:
                        if pit['label'] != d['label']:
                            d['base'] = d['label']
                        d['label'] = pit['label']; d['src'] = 'remembered'; d['sim'] = round(ps, 3); d['custom'] = pit['label'] not in BASE_NAMES
                dets = [d for i, d in enumerate(dets) if i not in drop]
    return {'dets': dets, 'suppressed': suppressed}


def decode(body):
    img = cv2.imdecode(np.frombuffer(body, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError('not a decodable image')
    return img


def under(path, root):
    try:
        return os.path.commonpath([os.path.abspath(path).lower(), os.path.abspath(root).lower()]) == os.path.abspath(root).lower()
    except Exception:
        return False


class H(BaseHTTPRequestHandler):
    server_version = 'jarvis-yolo'
    def log_message(self, *a):
        pass
    def _send(self, code, obj):
        b = json.dumps(obj).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(b)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(b)
    def _body(self, allow_empty=False):
        n = int(self.headers.get('Content-Length') or 0)
        if (n <= 0 and not allow_empty) or n > 8 * 1024 * 1024:
            raise ValueError('bad body size')
        return self.rfile.read(n) if n > 0 else b''
    def do_GET(self):
        u = urlparse(self.path)
        if u.path == '/health':
            n = state['n']
            return self._send(200, {'ok': state['loaded'], 'model': os.path.basename(state['model_path'] or args.model), 'model_name': state['model_name'], 'device': state['device'], 'gpu': state['gpu'], 'half': state['half'], 'imgsz': args.imgsz,
                                    'requests': n, 'avg_ms': round(state['total_ms'] / n, 1) if n else None, 'last_ms': round(state['last_ms'], 1), 'err': state['err'], 'classes': len(M['names']),
                                    'memory': len(memory['items']), 'pos_thr': memory['pos_thr'], 'idle_exit_s': args.idle, 'uptime_s': int(time.time() - state['started'])})
        return self._send(404, {'ok': False, 'error': 'not found'})
    def do_POST(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        g = lambda k, d='': (q.get(k) or [d])[0]
        state['last_req'] = time.time()
        try:
            if u.path == '/detect':
                body = self._body()
                conf = max(0.05, min(0.95, float(g('conf', '0.30'))))
                raw = g('raw') == '1'
                names = [s for s in g('classes').split(',') if s]
                ids = None
                if names and not raw:
                    # the class filter applies to the standard (base) classes only; custom labels always pass
                    with mem_lock:
                        bases = set(it['base'] for it in memory['items'])
                    ids = sorted(set([M['name2id'][s] for s in names if s in M['name2id']] + [k for k, v in M['names'].items() if v not in BASE_NAMES or v in bases]))
                img = decode(body)
                h, w = img.shape[:2]
                ms, out = submit(lambda: detect_job(img, conf, ids, not raw))
                state['n'] += 1; state['total_ms'] += ms; state['last_ms'] = ms
                return self._send(200, {'ok': True, 'ms': round(ms, 1), 'device': state['device'], 'w': w, 'h': h, 'model': os.path.basename(state['model_path']), 'model_name': state['model_name'],
                                        'detections': out['dets'], 'suppressed': out['suppressed'], 'memory': len(memory['items'])})
            if u.path == '/embed-test':
                body = self._body(); img = decode(body)
                boxes = json.loads(g('boxes', '[]'))
                ms, vecs = submit(lambda: embed(img, boxes))
                sims = [[round(float(np.dot(a, b)), 3) for b in vecs] for a in vecs]
                return self._send(200, {'ok': True, 'sims': sims})
            if u.path == '/memory/add':
                body = self._body(); img = decode(body)
                box = [float(x) for x in g('box').split(',')]
                if len(box) != 4 or not (0 <= box[0] < box[2] <= 1 and 0 <= box[1] < box[3] <= 1):
                    return self._send(400, {'ok': False, 'error': 'bad box'})
                label = g('label').strip()[:60]; base = g('base').strip()[:60] or label; kind = 'neg' if g('kind') == 'neg' else 'pos'
                if not label:
                    return self._send(400, {'ok': False, 'error': 'label required'})
                ms, vecs = submit(lambda: embed(img, [box]))
                it = {'id': uuid.uuid4().hex[:12], 'label': label, 'base': base, 'kind': kind, 'box': box, 'at': int(time.time() * 1000), 'vec': [round(float(x), 5) for x in vecs[0]]}
                it['_v'] = vecs[0]
                with mem_lock:
                    memory['items'].append(it)
                    if len(memory['items']) > 2000:
                        memory['items'] = memory['items'][-2000:]
                    save_memory()
                return self._send(200, {'ok': True, 'id': it['id'], 'memory': len(memory['items'])})
            if u.path == '/memory/remove':
                mid = g('id')
                with mem_lock:
                    before = len(memory['items'])
                    memory['items'] = [it for it in memory['items'] if it['id'] != mid]
                    save_memory()
                return self._send(200, {'ok': True, 'removed': before - len(memory['items']), 'memory': len(memory['items'])})
            if u.path == '/reload':
                path = g('model'); name = g('name', 'base')
                if path in ('', 'base'):
                    path, name = BASE_PATH, 'base'
                if not (os.path.exists(path) and (under(path, CUSTOM_DIR) or os.path.abspath(path) == os.path.abspath(BASE_PATH))):
                    return self._send(400, {'ok': False, 'error': 'model must live in models\\yolo-custom'})
                def job():
                    old = (state['model_path'], state['model_name'])
                    try:
                        load_model(path, name)
                        run(np.zeros((360, 640, 3), dtype=np.uint8), 0.5, None)
                    except Exception:
                        load_model(*old)
                        raise
                    return True
                ms, _ = submit(job, 120)
                return self._send(200, {'ok': True, 'model': os.path.basename(path), 'model_name': name, 'classes': len(M['names']), 'ms': round(ms)})
            return self._send(404, {'ok': False, 'error': 'not found'})
        except Exception as e:
            return self._send(500, {'ok': False, 'error': str(e)[:200]})


def idle_watch():
    while True:
        time.sleep(30)
        if time.time() - state['last_req'] > args.idle:
            print('idle exit', flush=True)
            os._exit(0)


if __name__ == '__main__':
    threading.Thread(target=worker, daemon=True).start()
    threading.Thread(target=idle_watch, daemon=True).start()
    ThreadingHTTPServer((args.host, args.port), H).serve_forever()
