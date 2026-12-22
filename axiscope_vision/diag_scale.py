#!/usr/bin/env python3
# Diagnostic du calibrage d'échelle Axiscope : jeu mécanique, linéarité, latence image.
# Petits déplacements RELATIFS en X/Y (<= 0.35 mm + 0.1 mm d'approche), Z et outil inchangés,
# retour au point de départ. Refuse de bouger si moteurs coupés / non référencé / hors caméra.
import json, time, urllib.request

MR = 'http://127.0.0.1:7125'
DET = 'http://127.0.0.1:8091'
LOG = '/home/pi/printer_data/logs/axiscope_diag.log'
D = 0.35
APPROACH = 0.10


def get(url, timeout=10):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


def gcode(script):
    req = urllib.request.Request(MR + '/printer/gcode/script', data=json.dumps({'script': script}).encode(),
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=60) as r:
        return json.loads(r.read())


def status():
    return get(MR + '/printer/objects/query?stepper_enable&toolhead=position,homed_axes&ktc_axiscope=camera,active_tool')['result']['status']


pos = [0.0, 0.0]
logf = open(LOG, 'w')


def log(**kw):
    kw['t'] = round(time.time(), 3)
    logf.write(json.dumps(kw) + '\n'); logf.flush()
    print(json.dumps(kw), flush=True)


def move_to(x, y):
    dx, dy = x - pos[0], y - pos[1]
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return
    gcode('SAVE_GCODE_STATE NAME=_axs_diag\nG91\nG0 X%.4f Y%.4f F600\nG90\nM400\nRESTORE_GCODE_STATE NAME=_axs_diag' % (dx, dy))
    pos[0], pos[1] = x, y


def measure(tag, frames=6, wait=0.5):
    time.sleep(wait)
    r = get(DET + '/detect?frames=%d' % frames)
    if r.get('blocked') or not r.get('ok'):
        raise RuntimeError('détection refusée/ratée (%s) : %s' % (tag, r.get('reason')))
    log(tag=tag, mx=round(pos[0], 4), my=round(pos[1], 4), px=r['x'], py=r['y'], spread=r['spread'])
    return r


def main():
    st = status()
    off = [n for n, on in st['stepper_enable']['steppers'].items() if n.startswith('stepper_') and not on]
    if off or st['toolhead']['homed_axes'] != 'xyz':
        raise SystemExit('ARRÊT : moteurs désactivés ou non référencé -> faites un G28 vous-même.')
    cam, p = st['ktc_axiscope']['camera'], st['toolhead']['position']
    if st['ktc_axiscope']['active_tool'] != 0 or cam is None or abs(p[0] - cam[0]) > 1 or abs(p[1] - cam[1]) > 1 or abs(p[2] - cam[2]) > 0.5:
        raise SystemExit('ARRÊT : T0 pas au-dessus de la caméra (%s vs %s).' % (p, cam))
    log(tag='start', machine=p[:3])
    try:
        measure('origine')
        # 1) Jeu : retour au même point depuis + et depuis -, 3 fois par axe
        for axis in ('X', 'Y'):
            for k in range(3):
                for side in (+1, -1):
                    if axis == 'X':
                        move_to(side * D, 0); move_to(0, 0)
                    else:
                        move_to(0, side * D); move_to(0, 0)
                    measure('jeu_%s_depuis_%s_%d' % (axis, '+' if side > 0 else '-', k))
        # 2) Grille 3x3, chaque point abordé depuis (-APPROACH, -APPROACH) : jeu neutralisé
        for gy in (-D, 0, D):
            for gx in (-D, 0, D):
                move_to(gx - APPROACH, gy - APPROACH); move_to(gx, gy)
                measure('grille')
        # 3) Latence : mesure immédiate puis après stabilisation
        move_to(-APPROACH, -APPROACH); move_to(D, 0)
        measure('latence_0.0s', frames=1, wait=0.0)
        measure('latence_0.3s', frames=1, wait=0.3)
        measure('latence_1.5s', frames=3, wait=1.2)
    finally:
        move_to(0, 0)
        log(tag='retour', machine=status()['toolhead']['position'][:3])


if __name__ == '__main__':
    main()
