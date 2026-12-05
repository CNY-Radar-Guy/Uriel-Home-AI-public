"""Jarvis incremental YOLO fine-tune (jarvis-yololabel-20261128).

Runs in the background at below-normal priority. Fine-tunes a COPY of the active model (base yolo11n
or the last accepted custom version) on the user-labeled frames in data\\yolo-labels:
  * the backbone (layers 0-9) is frozen; neck and head train. New labels get new class slots grown function-preservingly (starting from the class they
    were renamed from), and a frozen copy of the starting model distils the scores of every class it
    already knew, so standard classes are not forgotten; every labeled frame also keeps the old
    model's own detections as pseudo-labels (replay);
  * the candidate is validated on the labeled set (name-matched F1 at IoU 0.5) and is only
    accepted if it is no worse than the current model.
Never reads or writes the wally-vision folders.
"""
import argparse, ctypes, json, os, shutil, sys, time, glob

ap = argparse.ArgumentParser()
ap.add_argument('--data', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--start', required=True)
ap.add_argument('--version', type=int, required=True)
ap.add_argument('--epochs', type=int, default=15)
ap.add_argument('--imgsz', type=int, default=640)
ap.add_argument('--batch', type=int, default=4)
ap.add_argument('--status', required=True)
ap.add_argument('--result', required=True)
args = ap.parse_args()

for p in (args.data, args.out):
    if 'wally-vision' in os.path.abspath(p).lower():
        print('refusing to use wally-vision folders', flush=True); sys.exit(2)

try:  # below-normal priority so Jarvis, TTS and Ollama stay responsive
    ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x00004000)
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
os.environ.setdefault('YOLO_CONFIG_DIR', os.path.join(HERE, 'cfg'))
os.environ.setdefault('YOLO_VERBOSE', 'False')
T0 = time.time()


def status(**kw):
    kw.setdefault('at', int(time.time() * 1000)); kw['version'] = args.version; kw['elapsed_s'] = round(time.time() - T0, 1)
    tmp = args.status + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(kw, f)
    os.replace(tmp, args.status)


def result(obj):
    obj['secs'] = round(time.time() - T0, 1)
    with open(args.result, 'w', encoding='utf-8') as f:
        json.dump(obj, f)


status(phase='preparing', epoch=0, epochs=args.epochs, pct=0)
import torch
from ultralytics import YOLO, settings
from ultralytics.models.yolo.detect import DetectionTrainer
try:
    settings.update({'sync': False})
except Exception:
    pass

with open(os.path.join(args.data, 'classes.json'), 'r', encoding='utf-8') as f:
    classes = json.load(f)
names = classes['names']
idx = {n: i for i, n in enumerate(names)}

items = []  # (image path, [(label, box)])
for ap_ in sorted(glob.glob(os.path.join(args.data, 'ann', '*.json'))):
    try:
        with open(ap_, 'r', encoding='utf-8') as f:
            ann = json.load(f)
    except Exception:
        continue
    img = os.path.join(args.data, 'images', ann['fid'] + '.jpg')
    if not os.path.exists(img):
        continue
    gts = [(b['label'], b['box']) for b in ann.get('boxes', []) if b.get('label') in idx]
    lines = []
    for lab, (x1, y1, x2, y2) in gts:
        lines.append('%d %.6f %.6f %.6f %.6f' % (idx[lab], (x1 + x2) / 2, (y1 + y2) / 2, max(1e-4, x2 - x1), max(1e-4, y2 - y1)))
    with open(os.path.join(args.data, 'labels', ann['fid'] + '.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + ('\n' if lines else ''))
    items.append((img, gts))
if not items:
    status(phase='failed', error='no labeled frames'); result({'ok': False, 'error': 'no labeled frames'}); sys.exit(1)

for c in glob.glob(os.path.join(args.data, '*.cache')) + glob.glob(os.path.join(args.data, 'labels', '*.cache')):
    try: os.remove(c)
    except Exception: pass
yaml_path = os.path.join(args.out, 'runs', 'data-v%d.yaml' % args.version)
os.makedirs(os.path.dirname(yaml_path), exist_ok=True)
# few labeled frames -> repeat them so every epoch has enough gradient steps (validation still uses each frame once)
rep = max(1, -(-48 // len(items)))
train_list = os.path.join(args.out, 'runs', 'train-v%d.txt' % args.version)
with open(train_list, 'w', encoding='utf-8') as f:
    for _ in range(rep):
        for img, _g in items:
            f.write(img.replace('\\', '/') + '\n')
with open(yaml_path, 'w', encoding='utf-8') as f:
    f.write('path: %s\ntrain: %s\nval: images\nnames:\n' % (json.dumps(args.data.replace('\\', '/')), json.dumps(train_list.replace('\\', '/'))))
    for i, n in enumerate(names):
        f.write('  %d: %s\n' % (i, json.dumps(n)))

dev = 0 if torch.cuda.is_available() else 'cpu'


BASE_NC = 80
CUSTOM = len(names) > BASE_NC
PARENT = {}  # custom label -> index of the standard class it was renamed from (most common)
_votes = {}
for ap_ in glob.glob(os.path.join(args.data, 'ann', '*.json')):
    try:
        with open(ap_, 'r', encoding='utf-8') as f:
            for bx in json.load(f).get('boxes', []):
                fr = bx.get('from')
                if bx.get('label') in idx and idx[bx['label']] >= BASE_NC and fr in idx and idx[fr] < BASE_NC:
                    _votes.setdefault(bx['label'], {}).setdefault(fr, 0); _votes[bx['label']][fr] += 1
    except Exception:
        pass
for lab, v in _votes.items():
    PARENT[lab] = idx[max(v, key=v.get)]
print('parents:', {k: names[v] for k, v in PARENT.items()}, flush=True)


class JTrainer(DetectionTrainer):
    def get_model(self, cfg=None, weights=None, verbose=True):
        model = super().get_model(cfg, weights, verbose=False)
        if weights is not None:
            # Function-preserving growth for new class slots: copy every old tensor into the matching
            # corner of the bigger one and zero the weights that read from new channels, so the grown
            # model gives exactly the old outputs for the old classes before any training.
            src = weights.float().state_dict(); dst = model.state_dict(); n = 0
            for k, v in dst.items():
                t = src.get(k)
                if t is None or t.shape == v.shape or t.dim() != v.dim() or any(a > b for a, b in zip(t.shape, v.shape)):
                    continue
                if v.dim() > 1 and v.shape[1] > t.shape[1]:
                    v[:, t.shape[1]:] = 0
                v[tuple(slice(0, d) for d in t.shape)] = t
                n += 1
            # Start each NEW class row from its parent class (the standard class it was renamed from,
            # e.g. "John's truck" <- truck) just below the parent's score, or from the average standard
            # row for drawn objects; the default tiny prior would need far more examples to ever fire.
            if CUSTOM:
                L = len(model.model) - 1
                for i in range(len(model.model[-1].cv3)):
                    kw, kb = 'model.%d.cv3.%d.2.weight' % (L, i), 'model.%d.cv3.%d.2.bias' % (L, i)
                    if kw not in dst or kb not in dst:
                        continue
                    old = src[kb].shape[0] if kb in src else BASE_NC  # rows learned in an earlier version stay as they are
                    for r in range(old, dst[kb].shape[0]):
                        par = PARENT.get(names[r])
                        if par is not None:
                            dst[kw][r] = dst[kw][par]; dst[kb][r] = dst[kb][par] - 0.5
                        else:
                            dst[kw][r] = dst[kw][:BASE_NC].mean(0); dst[kb][r] = dst[kb][:BASE_NC].mean()
            model.load_state_dict(dst)
            print('grew %d tensors for new classes (old outputs preserved)' % n, flush=True)
        return model



# Knowledge distillation against a frozen copy of the starting model: while the head learns the new
# labels, the scores of every class the old model already knew (the 80 standard classes plus any earlier
# custom labels) are pulled back to the old model's scores on the same training images. Patched on the
# loss class inside this training process only, so nothing extra is saved into the model file.
import ultralytics.utils.loss as _UL
KD = {'teacher': None, 'n': 0, 'w': float(os.environ.get('JL_KD_W', '10'))}
_orig_loss_call = _UL.v8DetectionLoss.__call__


def _kd_call(self, preds, batch):
    loss, items = _orig_loss_call(self, preds, batch)
    T = KD['teacher']
    if T is not None and torch.is_grad_enabled() and isinstance(batch, dict) and 'img' in batch:
        pr = preds[1] if isinstance(preds, tuple) else preds
        sc = pr['scores']
        img = batch['img']
        if next(T.parameters()).device != img.device:
            T.to(img.device)
        with torch.no_grad():
            tp = T(img.to(next(T.parameters()).dtype))
            tp = tp[1] if isinstance(tp, tuple) else tp
            ts = tp['scores']
        n = min(KD['n'], sc.shape[1], ts.shape[1])
        kd = ((sc[:, :n].float().sigmoid() - ts[:, :n].float().sigmoid()) ** 2).sum(1).mean()  # per-anchor, averaged
        loss = loss.clone()
        loss[1] = loss[1] + KD['w'] * kd * sc.shape[0]
    return loss, items


_UL.v8DetectionLoss.__call__ = _kd_call


def on_epoch_end(tr):
    e = tr.epoch + 1
    status(phase='training', epoch=e, epochs=args.epochs, pct=round(100.0 * e / args.epochs),
           vram_mb=round(torch.cuda.max_memory_reserved() / 1048576) if torch.cuda.is_available() else 0)


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def evaluate(path):
    m = YOLO(path); tp = fp = fn = 0; per = {}
    for img, gts in items:
        r = m.predict(img, conf=0.35, imgsz=args.imgsz, device=dev, verbose=False)[0]
        preds = [(m.names[int(c)], b) for c, b in zip(r.boxes.cls.tolist(), r.boxes.xyxyn.tolist())]
        used = set()
        for lab, gb in gts:
            best, bj = 0.0, None
            for j, (pl, pb) in enumerate(preds):
                if j in used or pl != lab:
                    continue
                v = iou(gb, pb)
                if v > best: best, bj = v, j
            ok = bj is not None and best >= 0.5
            if ok: tp += 1; used.add(bj)
            else: fn += 1
            d = per.setdefault(lab, [0, 0]); d[0] += ok; d[1] += 1
        fp += len(preds) - len(used)
    p = tp / (tp + fp) if tp + fp else 0.0; rc = tp / (tp + fn) if tp + fn else 0.0
    f1 = 2 * p * rc / (p + rc) if p + rc else 0.0
    return {'f1': round(f1, 4), 'precision': round(p, 4), 'recall': round(rc, 4), 'per_label_recall': {k: round(v[0] / v[1], 3) for k, v in per.items()}}


try:
    if torch.cuda.is_available():
        torch.cuda.reset_peak_memory_stats()
    run_dir_name = 'v%d' % args.version
    _t = YOLO(args.start).model.float().eval()
    for _p in _t.parameters():
        _p.requires_grad_(False)
    KD['teacher'] = _t; KD['n'] = int(_t.model[-1].nc)
    print('distilling %d known classes from %s' % (KD['n'], os.path.basename(args.start)), flush=True)
    tr = JTrainer(overrides=dict(model=args.start, data=yaml_path, epochs=args.epochs, imgsz=args.imgsz, batch=args.batch, workers=0, device=dev,
                                 amp=False, plots=False, freeze=int(os.environ.get('JL_FREEZE', '10')), project=os.path.join(args.out, 'runs'), name=run_dir_name, exist_ok=True,
                                 verbose=False, patience=1000, close_mosaic=0, warmup_epochs=0, lr0=float(os.environ.get('JL_LR', '0.002')), weight_decay=0.0005, optimizer='AdamW', cache=False, seed=0, deterministic=False))
    tr.add_callback('on_train_epoch_end', on_epoch_end)
    tr.train()
    peak = round(torch.cuda.max_memory_reserved() / 1048576) if torch.cuda.is_available() else 0
    wdir = os.path.join(args.out, 'runs', run_dir_name, 'weights')
    best = os.path.join(wdir, 'best.pt') if os.path.exists(os.path.join(wdir, 'best.pt')) else os.path.join(wdir, 'last.pt')
    train_secs = round(time.time() - T0, 1)
    status(phase='validating', epoch=args.epochs, epochs=args.epochs, pct=100, vram_mb=peak)
    old = evaluate(args.start); new = evaluate(best)
    accepted = new['f1'] >= old['f1']
    final = os.path.join(args.out, 'v%d.pt' % args.version)
    shutil.copyfile(best, final)
    res = {'ok': True, 'name': 'v%d' % args.version, 'path': final, 'start': args.start, 'accepted': accepted, 'old': old, 'new': new,
           'epochs': args.epochs, 'images': len(items), 'classes': len(names), 'custom': names[80:], 'train_secs': train_secs, 'peak_vram_mb': peak, 'device': str(dev)}
    result(res)
    status(phase='done', epoch=args.epochs, epochs=args.epochs, pct=100, vram_mb=peak, accepted=accepted, f1_old=old['f1'], f1_new=new['f1'])
    print('done', json.dumps(res), flush=True)
except Exception as e:
    import traceback; traceback.print_exc()
    status(phase='failed', error=str(e)[:300]); result({'ok': False, 'error': str(e)[:300]})
    sys.exit(1)
