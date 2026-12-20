"""Verificador del cubo de 250 mm y gemelo de la subida con el controlador real."""
import json
from pathlib import Path
import sys

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
URDF = PACKAGE.parent / 'eltronico/urdf/eltronico.urdf'
# En la entrega, eltronico_common está en real_ws.
COMMON = PACKAGE.parents[2] / 'real_ws' / 'src' / 'eltronico_common'
CONFIG = COMMON / 'config/posicion.yaml'
sys.path.insert(0, str(COMMON))

from eltronico_twin.cubo import Registro, caja_mm, exportar, verificar  # noqa: E402
from eltronico_twin.geometry import Model  # noqa: E402

pytest.importorskip('eltronico_common.walk_cycle')
from eltronico_twin import subida  # noqa: E402


@pytest.fixture(scope='module')
def model():
    return Model(URDF)


def test_reposo_cabe_y_la_caja_es_la_del_cad(model):
    low, high, size = caja_mm(model, {})
    assert size == pytest.approx([230.0, 249.0, 243.8], abs=.2)
    assert all(size <= 250)


def test_registro_se_reconstruye_y_detecta_manipulacion(model, tmp_path):
    reg = Registro(tmp_path / 'r.jsonl', URDF, model=model)
    reg.postura(0, {})
    reg.postura(.1, {'hip_left': -45, 'hip_right': -45, 'knee_left': 67.5, 'knee_right': 67.5})
    reg.postura(.2, {'hip_left': -90, 'hip_right': -90, 'knee_left': 180, 'knee_right': 180})  # retráctil fuera
    summary = reg.cerrar()
    assert not summary['cabe_siempre'] and summary['posturas_fuera'] == 1
    report = verificar(tmp_path / 'r.jsonl')
    assert report['reproduce_registro'] and report['modelo_igual']
    assert report['posturas_fuera'] == [2] and report['tam_max_mm'][2] > 250
    # Si alguien edita la caja escrita, la reconstrucción no coincide.
    lines = (tmp_path / 'r.jsonl').read_text().splitlines()
    record = json.loads(lines[1])
    record['caja_mm']['tam'][2] -= 30
    lines[1] = json.dumps(record)
    (tmp_path / 'r.jsonl').write_text('\n'.join(lines) + '\n')
    assert not verificar(tmp_path / 'r.jsonl')['reproduce_registro']
    out = exportar(tmp_path / 'r.jsonl', 2, tmp_path / 'stl')
    assert (out / 'robot_2.stl').stat().st_size > 1000 and (out / 'cubo_2.stl').is_file()


def test_subida_en_el_gemelo_es_limpia_y_cabe_siempre(model, tmp_path):
    result = subida.simulate('climb', tmp_path, CONFIG, URDF, speed=.6, glitches=True, seed=4, model=model)
    assert result['limpia'] and result['completado']
    assert [phase for phase, _ in result['fases']] == ['APPROACH_STEP', 'RETRACT_FRONT', 'ADVANCE', 'LIFT_LEGS']
    assert result['mando_max']['LIFT_LEGS'] <= .40 + 1e-9
    assert result['postura_final_deg']['front_pitch'] == pytest.approx(90, abs=.5)
    report = verificar(tmp_path / 'registro.jsonl')
    assert report['cabe_siempre'] and report['reproduce_registro']


def test_plegado_limpio_recoge_antes_la_retractil_y_cabe(model, tmp_path):
    result = subida.simulate('lift_clean', tmp_path, CONFIG, URDF, speed=.6, model=model)
    assert [phase for phase, _ in result['fases']] == ['RETRACT_FRONT', 'LIFT_CLEAN']
    assert result['limpia'] and result['cubo']['cabe_siempre']


def test_pca0_desbocado_para_dentro_del_cubo(model, tmp_path):
    result = subida.simulate('climb', tmp_path, CONFIG, URDF, speed=.4, fault_pca0=True, model=model)
    assert not result['completado'] and 'PCA0: gira al revés' in result['mensaje_final']
    assert result['cubo']['cabe_siempre']


def test_gemelo_en_vivo_usa_los_angulos_del_servidor_y_no_pierde_referencia(model):
    import math as m
    from eltronico_twin.tracking import Calibration, Tracker
    calibration = Calibration(model, json.loads((PACKAGE / 'config/referencia.json').read_text()))
    tracker = Tracker(calibration)
    servos = [{'channel': c, 'angle_relative_deg': a, 'orientation_calibrated': True, 'feedback_age_s': .01,
               'angle_deg': 10.0, 'rpm': 0.0} for c, a in ((0, -30.0), (1, -30.0), (2, 45.0), (3, 45.0))]
    pose = tracker.update({'servos': servos, 'microservo': {'commanded_angle': 180.0}}, 1.0)
    assert m.degrees(pose['hip_left']) == pytest.approx(-30) and m.degrees(pose['knee_right']) == pytest.approx(45)
    assert m.degrees(pose['front_pitch']) == pytest.approx(90)
    servos[2]['angle_deg'] = 300.0          # un pico del encoder crudo no importa
    assert tracker.update({'servos': servos, 'microservo': {}}, 1.05) is not None and not tracker.lost


def test_cubo_en_rviz_verde_si_cabe_y_rojo_si_no():
    pytest.importorskip('visualization_msgs.msg')
    from builtin_interfaces.msg import Time
    from eltronico_twin.rviz_cubo import GREEN, RED, cube_markers
    import numpy as np
    low, high = np.array([-.1, -.12, 0]), np.array([.13, .12, .24])
    markers, now, always = cube_markers(low, high, low, high, Time())
    assert now and always and (markers[2].color.r, markers[2].color.g, markers[2].color.b) == pytest.approx(GREEN)
    assert len(markers[2].points) == 24 and 'CABE' in markers[3].text
    big = high + [0, 0, .05]
    markers, now, always = cube_markers(low, big, low, big, Time())
    assert not now and not always and (markers[2].color.r, markers[2].color.g) == pytest.approx(RED[:2])
    assert markers[3].text.startswith('NO CABE')


def test_modo_8_rodillas_al_otro_lado_cabe_siempre(model, tmp_path):
    result = subida.simulate('lift_clean_knee_rev', tmp_path, CONFIG, URDF, speed=.6, glitches=True, seed=4,
                             model=model)
    assert result['limpia'] and result['cubo']['cabe_siempre']
    assert result['postura_final_deg']['knee_left'] < -170          # llegó por el lado negativo


def test_imitation_keeps_only_settled_ends_and_drops_mistakes():
    from eltronico_twin.imitacion import clean

    def state(t, a):
        return t, {'servos': [{'channel': c, 'angle_relative_deg': a[c]} for c in range(4)]}
    states, orders, angle = [], [], [0.0, 10.0, 0.0, 0.0]
    t = 0.0
    for _ in range(25):                                   # reposo
        states.append(state(t, list(angle))); t += .05
    orders.append((t, {'op': 'leg_zero', 'action': 'jog', 'channel': 1, 'speed': .14}))   # fallo: +
    for _ in range(4):
        angle[1] += 2; states.append(state(t, list(angle))); t += .05
    for k in range(40):                                   # tramo bueno: - hasta -60 con exceso
        orders.append((t, {'op': 'leg_zero', 'action': 'jog', 'channel': 1, 'speed': -.14}))
        angle[1] -= 2; states.append(state(t, list(angle))); t += .05
    orders.append((t, {'op': 'leg_zero', 'action': 'jog', 'channel': 1, 'speed': .14}))   # corrige
    angle[1] += 2
    for _ in range(20):
        states.append(state(t, list(angle))); t += .05
    states.append(state(t - .5, [0.0, 500.0, 0.0, 0.0]))  # pico del encoder: lo quita la mediana
    states.sort(key=lambda s: s[0])
    result = clean(states, orders)
    assert result['pasos'] == [{'canal': 1, 'desde': 10.0, 'hasta': -60.0, 't': 1.25}]
    assert any('en contra' in d['motivo'] for d in result['descartado'])
    assert any('excursión' in d['motivo'] for d in result['descartado'])
