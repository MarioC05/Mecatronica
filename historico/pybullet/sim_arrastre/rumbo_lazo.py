"""Lazo cerrado de rumbo con la IMU simulada: delante (caderas 120°, dirige con caderas) y
atrás (caderas 240°, dirige con la fase entre rodillas)."""
import json, sys
sys.path.insert(0, '.')
from rumbo_caderas import run

CASES = {
    'delante': dict(hip0=120, w0=-2.0, offset_deg=180, steer='caderas', gains=[(0, 0, 15), (1.0, .2, 15), (2.0, .4, 15)]),
    'atras': dict(hip0=240, w0=2.0, offset_deg=0, steer='fase', gains=[(0, 0, 90), (4.0, 1.0, 90), (8.0, 2.0, 90)]),
}
if __name__ == '__main__':
    out = []
    keys = ('direccion', 'kp', 'ki', 'vel_cm_s', 'desvio_lateral_max_cm', 'error_rumbo_rms', 'error_rumbo_final', 'alabeo_max')
    for name, c in CASES.items():
        for kp, ki, lim in c['gains']:
            for seed in (0, 1):
                res = run(c['hip0'], c['w0'], c['offset_deg'], seconds=30, kp=kp, ki=ki, limit=lim, seed=seed, steer=c['steer'])
                res['caso'] = name; out.append(res)
                print(name, seed, {k: res[k] for k in keys})
    json.dump(out, open('rumbo_lazo.json', 'w'))
