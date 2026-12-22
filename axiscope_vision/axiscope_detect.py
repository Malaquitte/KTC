#!/usr/bin/env python3
# KTC Axiscope — service de détection de buse (caméra du module de calibrage)
#
# Récupère des images sur le flux ustreamer de la caméra buse, cherche la face plate de la
# buse (disque clair) contenant l'orifice (trou sombre) sur toute la plage de luminosité (buse
# propre ou encrassée, restes de filament), et renvoie le centre du contour de la face (mesuré
# par 72 rayons, points aberrants rejetés) et son écart au centre de l'image (= centre de la mire).
#
# AUCUN mouvement de l'imprimante n'est fait ici : ce service ne fait que regarder.
# Il REFUSE toute détection si un moteur X/Y/Z est désengagé (ou si les axes ne sont pas
# référencés / Klipper pas prêt) : la position de la tête est alors inconnue et c'est à
# l'utilisateur de lancer le G28 lui-même.
#
#   GET /health                -> état du service
#   GET /detect?frames=5       -> détection médiane sur N images (JSON)
#   GET /debug.jpg             -> dernière image analysée, annotée
#
# Lancement : ~/axiscope-env/bin/python ~/KTC/axiscope_vision/axiscope_detect.py
# Copyright (C) 2026  Thomas Zeimet — GPLv3

import argparse
import json
import statistics
import threading
import time
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

DEFAULTS = {
    'snapshot_url': 'http://127.0.0.1:8081/?action=snapshot',
    'moonraker_url': 'http://127.0.0.1:7125',
    'host': '0.0.0.0',
    'port': 8091,
    'min_d': 30.0,          # diamètre mini de la face de buse (px natifs)
    'max_d': 220.0,         # diamètre maxi
    'min_circ': 0.75,       # circularité mini du contour (1 = cercle parfait)
    'max_spread': 1.5,      # px : écart max entre images pour une mesure valide
    'max_hole_off': 2.5,    # px : écart max face/orifice (au moins ; voir max_hole_off_rel)
    'max_hole_off_rel': 0.15,  # fraction du Ø de face : une buse usée/encrassée a un orifice un peu décentré
}
# Balayage de TOUTE la plage de luminosité : la face de buse peut être très claire (buse propre,
# saturée) ou sombre (buse encrassée, éclairage rasant), et des restes de filament blanc saturés
# ne doivent pas imposer le niveau de référence. La bonne forme est choisie par son score.
LEVELS = tuple(range(24, 251, 6))


def _hole_center(g, inner, cx, cy, d):
    """Orifice = tache sombre compacte, proche du centre de la face. Renvoie (hx, hy, hole_d, contraste) ou None."""
    face = g[inner > 0]
    if face.size < 50:
        return None
    face_med = float(np.median(face))
    # seuil local entre le plus sombre de la face et sa médiane
    lo = float(np.percentile(face, 2))
    if face_med - lo < 15:                       # pas de trou nettement plus sombre
        return None
    thr_h = (lo + face_med) / 2
    hole = ((g < thr_h) & (inner > 0)).astype(np.uint8)
    n, lab, stats, cents = cv2.connectedComponentsWithStats(hole, 8)
    best = None
    for k in range(1, n):
        a = stats[k, cv2.CC_STAT_AREA]
        hd = 2 * np.sqrt(a / np.pi)
        off = np.hypot(cents[k][0] - cx, cents[k][1] - cy)
        if a < 8 or not (0.08 * d <= hd <= 0.6 * d) or off > 0.3 * d:
            continue
        if best is None or a - 4 * off > best[0]:
            best = (a - 4 * off, k, hd)
    if best is None:
        return None
    _, k, hd = best
    comp = lab == k
    hole_mean = float(g[comp].mean())
    # centroïde sous-pixel pondéré par l'obscurité, dans un disque autour de la tache
    x0, y0 = cents[k]
    rr = max(3.0, hd * 0.8)
    yy, xx = np.mgrid[0:g.shape[0], 0:g.shape[1]]
    win = ((xx - x0) ** 2 + (yy - y0) ** 2 <= rr * rr) & (inner > 0)
    wgt = np.clip(thr_h - g.astype(np.float32), 0, None) * win
    if wgt.sum() <= 0:
        return None
    hx = float((wgt * xx).sum() / wgt.sum()); hy = float((wgt * yy).sum() / wgt.sum())
    contrast = (face_med - hole_mean) / max(face_med, 1.0)
    return hx, hy, hd, contrast


def _fit_circle(px, py):
    A = np.c_[2 * px, 2 * py, np.ones_like(px)]
    sol, *_ = np.linalg.lstsq(A, px * px + py * py, rcond=None)
    cx, cy = sol[0], sol[1]
    return cx, cy, float(np.sqrt(max(sol[2] + cx * cx + cy * cy, 0)))


def _face_edge(g, cx, cy, d):
    """Contour extérieur de la face de buse, mesuré par 72 rayons partant du centre.
    Seuil = mi-chemin entre la face (claire) et le fond (sombre) ; sur chaque rayon on garde la
    première chute sous ce seuil en allant vers l'extérieur (sous-pixel). Les points aberrants
    (filament collé au bord, reflet) sont rejetés avant l'ajustement final du cercle.
    Renvoie (x, y, r, rms, n) ou None."""
    na, step = 72, 0.25
    radii = np.arange(0.22 * d, 0.85 * d, step, dtype=np.float32)
    ang = np.linspace(0, 2 * np.pi, na, endpoint=False, dtype=np.float32)
    mx = (cx + np.outer(np.cos(ang), radii)).astype(np.float32)
    my = (cy + np.outer(np.sin(ang), radii)).astype(np.float32)
    prof = cv2.remap(g.astype(np.float32), mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    face_v = float(np.median(prof[:, (radii >= 0.3 * d) & (radii <= 0.42 * d)]))
    bg_v = float(np.median(prof[:, radii >= 0.65 * d]))
    if face_v - bg_v < 20:
        return None
    thr = (face_v + bg_v) / 2
    xs, ys = [], []
    start = int(np.searchsorted(radii, 0.3 * d))
    for i in range(na):
        p = prof[i]
        below = np.nonzero(p[start:] < thr)[0]
        if below.size == 0:
            continue
        j = start + below[0]
        if j == 0:
            continue
        p0, p1 = p[j - 1], p[j]
        t = (p0 - thr) / (p0 - p1) if p0 != p1 else 0.0
        r = radii[j - 1] + t * step
        xs.append(cx + np.cos(ang[i]) * r); ys.append(cy + np.sin(ang[i]) * r)
    if len(xs) < na // 2:
        return None
    xs, ys = np.array(xs, np.float64), np.array(ys, np.float64)
    keep = np.ones(len(xs), bool)
    for _ in range(5):
        fx, fy, fr = _fit_circle(xs[keep], ys[keep])
        res = np.abs(np.hypot(xs - fx, ys - fy) - fr)
        lim = max(0.8, 3.0 * float(np.median(res[keep])) * 1.4826)
        new = res <= lim
        if new.sum() < na // 2 or (new == keep).all():
            break
        keep = new
    fx, fy, fr = _fit_circle(xs[keep], ys[keep])
    rms = float(np.sqrt(np.mean((np.hypot(xs[keep] - fx, ys[keep] - fy) - fr) ** 2)))
    return fx, fy, fr, rms, int(keep.sum())


def detect(img, cfg):
    """Cherche la face de buse (disque clair) et son orifice (trou sombre). Renvoie un dict ou None."""
    gray = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    h, w = gray.shape
    diag = float(np.hypot(w, h))
    kernel = np.ones((5, 5), np.uint8)
    x_lo, x_hi, y_lo, y_hi = w // 5, w - w // 5, h // 5, h - h // 5
    roi = gray[y_lo:y_hi, x_lo:x_hi]
    ref = float(np.percentile(roi, 99.7))
    best = None
    for thr in LEVELS:
        _, bright = cv2.threshold(gray, thr, 255, cv2.THRESH_BINARY)
        bright = cv2.morphologyEx(bright, cv2.MORPH_CLOSE, kernel)
        cnts, _ = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for c in cnts:
            if len(c) < 20:
                continue
            area = cv2.contourArea(c)
            if area < np.pi * (cfg['min_d'] / 2) ** 2 * 0.6 or area > np.pi * (cfg['max_d'] / 2) ** 2 * 1.3:
                continue
            per = cv2.arcLength(c, True)
            circ = 4 * np.pi * area / (per * per) if per else 0
            if circ < cfg['min_circ']:
                continue
            (ex, ey), (ma1, ma2), _ = cv2.fitEllipse(c)
            d = (ma1 + ma2) / 2
            if not (cfg['min_d'] <= d <= cfg['max_d']):
                continue
            if not (x_lo <= ex <= x_hi and y_lo <= ey <= y_hi):
                continue
            ecc = min(ma1, ma2) / max(ma1, ma2)
            if ecc < 0.7:
                continue
            # travail local (fenêtre autour du contour)
            bx, by, bw, bh = cv2.boundingRect(c)
            m = 6
            x0, y0 = max(0, bx - m), max(0, by - m)
            x1, y1 = min(w, bx + bw + m), min(h, by + bh + m)
            g = gray[y0:y1, x0:x1]
            mask = np.zeros_like(g)
            cv2.drawContours(mask, [c - [x0, y0]], -1, 255, -1)
            inner = cv2.erode(mask, kernel)
            hc = _hole_center(g, inner, ex - x0, ey - y0, d)
            if hc is None:
                continue
            hx, hy, hole_d, contrast = hc
            if contrast < 0.25:
                continue
            hx += x0; hy += y0
            # Repère principal : contour extérieur de la face (net, insensible aux reflets et à
            # l'ombre dans le conduit). La pointe est usinée d'une pièce : il est centré sur l'orifice.
            fe = _face_edge(gray, ex, ey, d)
            if fe is None or fe[3] > 2.5:
                continue
            ex, ey, d = fe[0], fe[1], 2 * fe[2]
            if not (cfg['min_d'] <= d <= cfg['max_d']):
                continue
            edge_rms, edge_n = fe[3], fe[4]
            off = np.hypot(hx - ex, hy - ey)
            face = g[(mask > 0)]
            sat = float((face >= 254).mean()) if face.size else 0.0
            # forme ronde + trou franc et bien centré ; léger bonus près du centre de l'image
            off = np.hypot(hx - ex, hy - ey)
            if off > 0.2 * d:
                continue
            score = circ + ecc + contrast - 2 * off / d - edge_rms / 3 - 0.3 * np.hypot(ex - w / 2, ey - h / 2) / diag
            if best is None or score > best['score']:
                best = dict(x=ex, y=ey, d=d, ecc=ecc, circ=circ, hx=hx, hy=hy,
                            hole_d=hole_d, thr=thr, contrast=contrast, edge_rms=edge_rms, edge_n=edge_n,
                            saturation=sat, score=score, ref=ref)
    if best:
        best['width'], best['height'] = w, h
    return best


MSG_G28 = "Moteurs désactivés : faites un G28 vous-même avant toute détection."


def printer_ready(cfg):
    """(ok, code, message) : moteurs X/Y/Z engagés, axes référencés, Klipper prêt."""
    url = cfg['moonraker_url'] + '/printer/objects/query?webhooks=state&stepper_enable&toolhead=homed_axes'
    try:
        with urllib.request.urlopen(url, timeout=3) as r:
            st = json.loads(r.read())['result']['status']
    except Exception as e:      # sans information fiable : on refuse
        return False, 'printer_unknown', "État de l'imprimante inconnu (Moonraker : %s)." % e
    if st.get('webhooks', {}).get('state') != 'ready':
        return False, 'klipper_not_ready', "Klipper n'est pas prêt."
    steppers = st.get('stepper_enable', {}).get('steppers', {})
    off = sorted(n for n, on in steppers.items() if n.startswith('stepper_') and not on)
    if off or not steppers:
        return False, 'motors_off', MSG_G28 + " (désengagés : %s)" % ", ".join(off or ['?'])
    homed = st.get('toolhead', {}).get('homed_axes', '')
    if not all(a in homed for a in 'xyz'):
        return False, 'not_homed', "Axes non référencés (%s) : faites un G28 vous-même." % (homed or 'aucun')
    return True, 'ok', ''


class Detector:
    def __init__(self, cfg):
        self.cfg = cfg
        self.lock = threading.Lock()
        self.last_img = None
        self.last_res = None

    def grab(self):
        with urllib.request.urlopen(self.cfg['snapshot_url'], timeout=5) as r:
            buf = np.frombuffer(r.read(), np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is None:
            raise RuntimeError("image illisible depuis %s" % self.cfg['snapshot_url'])
        return img

    def run(self, frames=5):
        frames = max(1, min(int(frames), 30))
        ready, code, msg = printer_ready(self.cfg)
        if not ready:
            return {'ok': False, 'blocked': True, 'code': code, 'reason': msg, 'frames': frames,
                    'frames_ok': 0, 'time': time.time()}
        with self.lock:
            res, img = [], None
            for i in range(frames):
                img = self.grab()
                r = detect(img, self.cfg)
                if r:
                    res.append(r)
                if i + 1 < frames:
                    time.sleep(0.05)
            self.last_img = img
            out = {'ok': False, 'frames': frames, 'frames_ok': len(res),
                   'width': img.shape[1], 'height': img.shape[0], 'time': time.time()}
            if not res:
                out['reason'] = "buse non détectée"
                self.last_res = out
                return out
            med = lambda k: statistics.median(r[k] for r in res)
            # Repère principal : centre du contour extérieur de la face de buse (bord net, mesuré
            # sur 72 rayons). L'orifice (trou sombre) sert de contrôle : il doit être au centre.
            x, y, hxm, hym = med('x'), med('y'), med('hx'), med('hy')
            fx, fy = x, y
            spread = max(max(r['x'] for r in res) - min(r['x'] for r in res),
                         max(r['y'] for r in res) - min(r['y'] for r in res))
            hole_off = float(np.hypot(hxm - x, hym - y))
            cx, cy = img.shape[1] / 2, img.shape[0] / 2
            out.update({
                'x': round(x, 3), 'y': round(y, 3),
                'dx': round(x - cx, 3), 'dy': round(y - cy, 3),      # écart au centre de la mire
                'face_x': round(fx, 3), 'face_y': round(fy, 3),
                'hole_x': round(hxm, 3), 'hole_y': round(hym, 3),
                'edge_rms': round(med('edge_rms'), 3), 'edge_points': int(med('edge_n')),
                'brightness_ref': round(med('ref'), 1),
                'hole_offset': round(hole_off, 3),
                'd': round(med('d'), 2), 'hole_d': round(med('hole_d'), 2),
                'circularity': round(med('circ'), 3), 'ellipse_ratio': round(med('ecc'), 3),
                'threshold': int(med('thr')), 'saturation': round(med('saturation'), 3),
                'spread': round(spread, 3),
            })
            reasons = []
            if len(res) < max(1, (frames + 1) // 2):
                reasons.append("détectée sur %d/%d images seulement" % (len(res), frames))
            if spread > self.cfg['max_spread']:
                reasons.append("mesures instables (%.2f px)" % spread)
            if hole_off > max(self.cfg['max_hole_off'], self.cfg['max_hole_off_rel'] * med('d')):
                reasons.append("orifice décentré dans la face (%.2f px)" % hole_off)
            out['ok'] = not reasons
            if reasons:
                out['reason'] = " ; ".join(reasons)
            self.last_res = out
            return out

    def debug_jpg(self):
        with self.lock:
            img = None if self.last_img is None else self.last_img.copy()
            r = self.last_res
        if img is None:
            img = self.grab()
        h, w = img.shape[:2]
        cv2.line(img, (w // 2, 0), (w // 2, h), (255, 200, 0), 1)
        cv2.line(img, (0, h // 2), (w, h // 2), (255, 200, 0), 1)
        if r and 'x' in r:
            col = (0, 255, 0) if r['ok'] else (0, 0, 255)
            cv2.circle(img, (int(round(r['face_x'])), int(round(r['face_y']))), int(r['d'] / 2), col, 1)
            cv2.circle(img, (int(round(r['x'])), int(round(r['y']))), 2, (0, 0, 255), -1)
            if 'hole_x' in r:
                cv2.drawMarker(img, (int(round(r['hole_x'])), int(round(r['hole_y']))), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 8, 1)
            cv2.putText(img, "dx %.2f dy %.2f px" % (r['dx'], r['dy']), (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        return jpg.tobytes()


def make_handler(det):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype='application/json'):
            if isinstance(body, (dict, list)):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urllib.parse.urlparse(self.path)
            q = urllib.parse.parse_qs(u.query)
            try:
                if u.path == '/health':
                    return self._send(200, {'ok': True, 'opencv': cv2.__version__,
                                            'snapshot_url': det.cfg['snapshot_url']})
                if u.path == '/detect':
                    return self._send(200, det.run(q.get('frames', ['5'])[0]))
                if u.path == '/debug.jpg':
                    ready, code, msg = printer_ready(det.cfg)
                    if not ready:
                        return self._send(409, {'ok': False, 'blocked': True, 'code': code, 'reason': msg})
                    return self._send(200, det.debug_jpg(), 'image/jpeg')
                return self._send(404, {'ok': False, 'reason': 'inconnu'})
            except Exception as e:   # pas de traceback vers le client
                return self._send(500, {'ok': False, 'reason': str(e)})

        def log_message(self, *a):
            pass
    return Handler


def main():
    ap = argparse.ArgumentParser()
    for k, v in DEFAULTS.items():
        ap.add_argument('--' + k.replace('_', '-'), type=type(v), default=v)
    cfg = vars(ap.parse_args())
    det = Detector(cfg)
    srv = ThreadingHTTPServer((cfg['host'], cfg['port']), make_handler(det))
    print("axiscope_detect : http://%s:%d  (source %s)" % (cfg['host'], cfg['port'], cfg['snapshot_url']),
          flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
