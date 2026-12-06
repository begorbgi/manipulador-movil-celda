"""Benchmark offline del pipeline de vision con fotos reales guardadas (corre en la NUC)."""
import glob, os, sys, time, statistics as st, dataclasses, yaml, cv2
sys.path.insert(0, os.path.expanduser('~/hw03_ws/src/hw_triangulation'))
from hw_triangulation.detector import BackgroundSubtractionDetector, BackgroundSubtractionParams
from hw_triangulation.pipeline import AlignParams, detect_aligned
cfg = yaml.safe_load(open(os.path.expanduser('~/hw03_ws/src/hw_triangulation/config/triangulation.yaml')))['hw_triangulation']['ros__parameters']
campos = {f.name for f in dataclasses.fields(BackgroundSubtractionParams)}
dp = {k: v for k, v in cfg['detector'].items() if k in campos}
D = os.path.expanduser('~/triangulation_debug')
fondos = {1: cv2.imread(D + '/fondos/fondo1.png'), 2: cv2.imread(D + '/fondos/fondo2.png')}
a = cfg['align']
def correr(shot, sep, align):
    p = BackgroundSubtractionParams(**{**dp, 'separar_ksize': sep})
    det = BackgroundSubtractionDetector(p); det.set_background(fondos[shot])
    ap = AlignParams(enabled=align, required=True, max_shift_px=a['max_shift_px'], min_cc=a['min_cc'],
                     exclude_bottom_px=a['exclude_bottom_px'], piece_margin_px=a['piece_margin_px'],
                     exclude_top_frac=a['exclude_top_%d' % shot])
    fotos = sorted(f for f in glob.glob(D + '/20261203_1[3-5]*_shot%d_raw.png' % shot))
    ts, ok = [], 0
    for f in fotos:
        img = cv2.imread(f)
        t0 = time.perf_counter(); d, al, _ = detect_aligned(det, fondos[shot], img, ap); ts.append((time.perf_counter() - t0) * 1000)
        ok += bool(d.found)
    return len(fotos), ok, ts
print('shot sep align  n  found  mean_ms  p95_ms  max_ms')
for shot in (1, 2):
    for sep, align in ((15, True), (0, True), (15, False)):
        n, ok, ts = correr(shot, sep, align)
        if not ts: print(shot, 'sin fotos'); continue
        ts.sort(); p95 = ts[max(0, int(0.95 * len(ts)) - 1)]
        print(f'{shot:4d} {sep:3d} {str(align):5s} {n:3d} {ok:5d} {st.mean(ts):8.1f} {p95:7.1f} {max(ts):7.1f}')
