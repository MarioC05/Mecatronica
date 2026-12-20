"""Barrido estricto de neutros (20/12/2026). Para cada motor, con los demás en su neutro guardado, prueba
count a count de la PCA9685 (~4,9 µs) hacia abajo y hacia arriba desde el neutro guardado, mide la deriva del
ángulo del encoder (°/s de motor) durante MEASURE_S y para cada lado al ver movimiento claro. Óptimo = centro
de la banda muerta (|deriva| < STILL_DPS) que contiene o está más cerca del neutro guardado.
NO guarda nada: imprime resultados (JSON en la última línea)."""
import json
import math
import sys
import time

ONLY = [int(c) for c in sys.argv[1].split(',')] if len(sys.argv) > 1 else [0, 1, 2, 3]
SIDES = [int(x) for x in sys.argv[2].split(',')] if len(sys.argv) > 2 else [-1, 1]
sys.argv = ['neutros', '--channels', '0', '1', '2', '3']
from eltronico_common import servos_tui as app

MEASURE_S = 3.0
SETTLE_S = .6
STILL_DPS = 1.0          # °/s de motor (= 0,33 °/s de articulación)
MOVING_DPS = 15.0        # movimiento claro: este lado ya está fuera de la banda
MAX_COUNTS = 12          # ±~59 µs como mucho
MAX_TRAVEL = 60.0        # ° de motor por lado (20° de articulación)


def unwrap_delta(a, b):
    return (b - a + 180) % 360 - 180


def measure(hw, index):
    fb = hw.feedback[index]
    time.sleep(SETTLE_S)
    angle0, _, age = fb.read(time.monotonic())
    if angle0 is None or age > .2:
        return None, 0.0
    last, total, t0 = angle0, 0.0, time.monotonic()
    while time.monotonic() - t0 < MEASURE_S:
        time.sleep(.05)
        a, _, age = fb.read(time.monotonic())
        if a is None or age > .2:
            return None, total
        total += unwrap_delta(last, a)
        last = a
    return total / MEASURE_S, total


def main():
    args = app.parse_args()
    neutrals = app.load_neutrals(args)
    hw = app.Hardware(args, neutrals)
    per_count = 1e6 / (hw.frequency * 4096)
    us = lambda c: round(c * per_count, 1)
    results = {}
    try:
        print(f'frecuencia {hw.frequency:.3f} Hz, 1 count = {per_count:.2f} µs', flush=True)
        for index, channel in enumerate(args.channels):
            if channel not in ONLY:
                continue
            base = round(neutrals[index] / per_count)
            data, travel = {}, 0.0
            for side in SIDES:
                moving, travel = 0, 0.0
                for k in range(0 if side == SIDES[0] else 1, MAX_COUNTS + 1):
                    count = base + side * k
                    pulses = list(neutrals)
                    pulses[index] = count * per_count
                    hw.write(pulses)
                    dps, moved = measure(hw, index)
                    travel += abs(moved)
                    data[count] = dps
                    txt = 'sin feedback' if dps is None else f'{dps:+7.2f} °/s motor'
                    print(f'PCA{channel} {us(count):7.1f} µs (count {count}): {txt}', flush=True)
                    if dps is not None and abs(dps) > MOVING_DPS:
                        moving += 1
                        if moving >= 2:
                            break
                    if travel > MAX_TRAVEL:
                        print(f'PCA{channel}: recorrido {travel:.0f}° en este lado, paro este lado', flush=True)
                        break
                hw.write(neutrals)
                time.sleep(.3)
            still = sorted(c for c, v in data.items() if v is not None and abs(v) < STILL_DPS)
            best = None
            if still:
                # banda contigua que contiene el neutro guardado, o la más cercana a él
                bands, cur = [], [still[0]]
                for c in still[1:]:
                    if c == cur[-1] + 1:
                        cur.append(c)
                    else:
                        bands.append(cur)
                        cur = [c]
                bands.append(cur)
                band = min(bands, key=lambda b: (0 if b[0] <= base <= b[-1] else 1, min(abs(c - base) for c in b)))
                mid = (band[0] + band[-1]) / 2
                best = min(band, key=lambda c: (abs(c - mid), abs(data[c])))
                results[channel] = {'saved_us': neutrals[index], 'saved_count': base,
                                    'band_us': [us(band[0]), us(band[-1])], 'band_counts': len(band),
                                    'best_count': best, 'best_us': us(best), 'best_dps': data[best],
                                    'saved_dps': data.get(base)}
            else:
                results[channel] = {'saved_us': neutrals[index], 'saved_count': base, 'best_us': None,
                                    'saved_dps': data.get(base)}
            print(f'PCA{channel}: {results[channel]}', flush=True)
    finally:
        hw.close(neutrals)
    print('RESULT ' + json.dumps(results), flush=True)


if __name__ == '__main__':
    main()
