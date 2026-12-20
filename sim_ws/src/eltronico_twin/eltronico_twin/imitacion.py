"""Demostración grabada en una rosbag -> secuencia limpia para el modo LIFECYCLE 9 (imitar).

La demostración se hace en la pestaña CERO de la TUI, moviendo un motor cada vez (órdenes
leg_zero/jog en /robot/set) mientras /robot/state publica los ángulos de articulación
(angle_relative_deg, respecto al cero guardado). De cada tramo de un motor solo se conserva
su punto final asentado; así se descartan:

- pulsaciones en sentido contrario al del tramo (fallos al elegir la tecla),
- excursiones hacia el lado equivocado y excesos que luego se corrigieron,
- tramos que no mueven la articulación (menos de MIN_MOVE_DEG),
- picos del encoder (mediana de las muestras en reposo al final del tramo).

    ros2 run eltronico_twin imitar_bag ~/Desktop/Mecatronica_loca/bags/imitacion_20261216_135939 \\
        --salida src/eltronico_common/eltronico_common/data/imitacion.json
"""
import argparse
import json
from pathlib import Path
import statistics

MIN_MOVE_DEG = 3.0       # tramos más cortos: pulsación sin efecto
SETTLE_S = .3            # el motor sigue un poco tras la última orden
MISTAKE_MAX_S = .6       # pulsaciones en contra más cortas que esto: fallo de tecla


def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    reader = rosbag2_py.SequentialReader()
    storage = 'mcap' if any(Path(path).glob('*.mcap')) else 'sqlite3'
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    states, orders = [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in ('/robot/state', '/robot/set'):
            continue
        try:
            message = json.loads(deserialize_message(data, String).data)
        except ValueError:
            continue
        (states if topic == '/robot/state' else orders).append((stamp / 1e9, message))
    return states, orders


def angles_at(states):
    """[(t, {canal: ángulo})] con los cuatro ángulos de articulación válidos."""
    out = []
    for t, state in states:
        angles = {s['channel']: s.get('angle_relative_deg') for s in state.get('servos', [])}
        if len(angles) == 4 and all(v is not None for v in angles.values()):
            out.append((t, angles))
    return out


def settled(series, channel, t_from, t_to):
    values = [a[channel] for t, a in series if t_from <= t <= t_to]
    if not values:   # sin muestras en la ventana: la más cercana a t_from
        values = [min(series, key=lambda item: abs(item[0] - t_from))[1][channel]]
    return statistics.median(values)


def sessions(orders):
    """Tramos de un mismo motor: órdenes jog seguidas del mismo canal."""
    out = []
    for t, order in orders:
        if order.get('op') != 'leg_zero' or order.get('action') != 'jog':
            continue
        channel, sign = int(order['channel']), 1 if order['speed'] > 0 else -1
        if out and out[-1]['channel'] == channel and t - out[-1]['jogs'][-1][0] < 2.0:
            out[-1]['jogs'].append((t, sign))
        else:
            out.append({'channel': channel, 'jogs': [(t, sign)]})
    return out


ZERO_CHANGES = ('save', 'recover', 'return', 'sector_previous', 'sector_next')


def cut_at_zero_change(states, orders):
    """Corta la grabación en la primera orden que cambia el cero o mueve sola las patas (G, R, 0, [ ]):
    después los ángulos ya no son comparables con los de la demostración."""
    for t, order in orders:
        if order.get('op') == 'leg_zero' and order.get('action') in ZERO_CHANGES:
            return ([s for s in states if s[0] < t], [o for o in orders if o[0] < t],
                    {'t_abs': t, 'motivo': f"grabación cortada: orden leg_zero/{order['action']} "
                                           f"(cambia el cero o mueve sola las patas)"})
    return states, orders, None


def clean(states, orders):
    states, orders, cut = cut_at_zero_change(states, orders)
    series = angles_at(states)
    if not series:
        raise ValueError('La bag no tiene /robot/state con los cuatro ángulos (¿cero sin guardar?).')
    raw = sessions(orders)
    t0 = series[0][0]
    start = {c: settled(series, c, t0, t0 + .5) for c in range(4)}
    current = dict(start)
    steps, dropped = [], []
    for index, session in enumerate(raw):
        channel = session['channel']
        first, last = session['jogs'][0][0], session['jogs'][-1][0]
        following = raw[index + 1]['jogs'][0][0] if index + 1 < len(raw) else series[-1][0]
        end = settled(series, channel, last + SETTLE_S, max(last + SETTLE_S, following - .05))
        before = current[channel]
        window = [a[channel] for t, a in series if first <= t <= following]
        # Pulsaciones en contra del sentido neto del tramo.
        net = end - before
        runs = []
        for t, sign in session['jogs']:
            if runs and runs[-1][0] == sign and t - runs[-1][2] < .25:
                runs[-1][2] = t
            else:
                runs.append([sign, t, t])
        for sign, a, b in runs:
            if net and sign != (1 if net > 0 else -1):
                dropped.append({'canal': channel, 't': round(a - t0, 2),
                                'motivo': f'pulsación en contra ({b - a + .05:.1f} s)'
                                if b - a < MISTAKE_MAX_S else f'tramo en sentido contrario ({b - a:.1f} s)'})
        if window:
            low, high = min(window), max(window)
            lo, hi = min(before, end), max(before, end)
            if low < lo - 2 or high > hi + 2:
                dropped.append({'canal': channel, 't': round(first - t0, 2),
                                'motivo': f'excursión fuera del recorrido [{low:.1f}, {high:.1f}] '
                                          f'(se queda {before:.1f} -> {end:.1f})'})
        if abs(net) < MIN_MOVE_DEG:
            dropped.append({'canal': channel, 't': round(first - t0, 2), 'motivo': f'sin movimiento ({net:.1f}°)'})
            continue
        if steps and steps[-1]['canal'] == channel:
            dropped.append({'canal': channel, 't': round(first - t0, 2),
                            'motivo': f"parada intermedia en {steps[-1]['hasta']:.1f} (tramo fusionado)"})
            steps[-1]['hasta'] = round(end, 1)
        else:
            steps.append({'canal': channel, 'desde': round(before, 1), 'hasta': round(end, 1),
                          't': round(first - t0, 2)})
        current[channel] = end
    if not steps:
        raise ValueError('La bag no tiene tramos jog que muevan una articulación.')
    if cut:
        dropped.append({'canal': None, 't': round(cut['t_abs'] - t0, 2), 'motivo': cut['motivo']})
    return {'inicio_deg': {str(c): round(v, 1) for c, v in start.items()},
            'final_deg': {str(c): round(v, 1) for c, v in current.items()},
            'pasos': steps, 'descartado': dropped}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--salida', type=Path, required=True)
    args = parser.parse_args()
    states, orders = read_bag(args.bag)
    result = {'fuente': args.bag.name,
              'nota': 'Ángulos de articulación (°) respecto al cero guardado; canal = PCA. '
                      'Generado por eltronico_twin imitar_bag; el modo 9 recorre los pasos en orden.',
              **clean(states, orders)}
    args.salida.parent.mkdir(parents=True, exist_ok=True)
    args.salida.write_text(json.dumps(result, indent=1, ensure_ascii=False) + '\n')
    print(json.dumps(result, indent=1, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
