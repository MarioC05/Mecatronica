"""Ajuste y retorno a cero con feedback controlado, sin GPIO."""
import pytest
from types import SimpleNamespace

from eltronico_common.leg_zero import LegZero
from eltronico_common.servos_tui import Control, load_zero_phases, save_config


class Feedback:
    angle = 0.0
    rpm = 0.0
    age = 0.0

    def read(self, now):
        return self.angle, self.rpm, self.age


def setup():
    feedback = [Feedback() for _ in range(4)]
    args = SimpleNamespace(channels=[0, 1, 2, 3], limit=1.0, uncalibrated_channels=[])
    ctrl = Control(SimpleNamespace(feedback=feedback), [1500] * 4, args)
    return ctrl, LegZero(ctrl), feedback


def press(ir, button, now, repeat=False):
    ir.event({'reconocido': True, 'boton': 'BTN_' + button, 'repeticion': repeat}, now)


def test_calibra_aprende_sentido_retorna_y_para():
    ctrl, ir, feedback = setup()
    press(ir, 'CH', 0)
    press(ir, '3', .01)
    press(ir, 'SIGUIENTE', .02)
    ir.tick(.04)
    assert ctrl.speeds == [0, 0, .08, 0]
    press(ir, 'SIGUIENTE', .12, True)
    ir.tick(.13)
    assert ctrl.speeds == [0, 0, .08, 0]
    feedback[2].angle = 350
    ir.tick(.15)
    assert ir.directions[2] == -1
    press(ir, '5', .16)
    press(ir, 'EQ', .17)
    assert ir.reference[2] == -10
    feedback[2].angle = 10
    ir.tick(.20)
    press(ir, '0', .21)
    press(ir, '0', .31, True)
    ir.tick(.32)
    assert ctrl.speeds == [0, 0, .05, 0]
    feedback[2].angle = 350
    ir.tick(.34)
    assert not ctrl.armed
    assert ctrl.speeds == [0] * 4


def test_suelta_ir_y_no_reanuda_con_repeticion_tardia():
    ctrl, ir, feedback = setup()
    press(ir, 'CH', 0)
    press(ir, 'SIGUIENTE', .02)
    press(ir, 'SIGUIENTE', .12, True)
    ir.tick(.15)
    assert ctrl.speeds[0] > 0
    ir.tick(.43)
    assert not ctrl.armed
    press(ir, 'SIGUIENTE', .44, True)
    ir.tick(.45)
    assert not ctrl.armed
    assert ctrl.speeds == [0] * 4


def test_ambos_sentidos_un_toque_y_repeticion_sin_marca():
    ctrl, ir, feedback = setup()
    press(ir, 'CH', 0)
    press(ir, 'ANTERIOR', .01)
    ir.tick(.02)
    assert ctrl.speeds == [-.08, 0, 0, 0]
    ir.tick(.20)
    assert ctrl.speeds == [0] * 4
    feedback[0].rpm = -12
    press(ir, 'SIGUIENTE', .21)
    ir.tick(.22)
    assert ctrl.speeds == [0] * 4
    feedback[0].rpm = 0
    ir.tick(.24)
    assert ctrl.speeds == [.08, 0, 0, 0]
    press(ir, 'SIGUIENTE', .36, repeat=False)
    ir.tick(.48)
    assert ctrl.speeds == [.08, 0, 0, 0]
    ir.tick(.67)
    assert ctrl.speeds == [0] * 4


def test_feedback_invalido_no_sirve_para_guardar_ni_para_volver():
    ctrl, ir, feedback = setup()
    press(ir, 'CH', 0)
    feedback[2].rpm = None
    press(ir, 'EQ', .01)
    assert ir.reference is None
    feedback[2].rpm = 0
    press(ir, 'EQ', .02)
    assert ir.reference is not None
    feedback[2].age = 1
    press(ir, '0', .03)
    assert not ctrl.armed


def test_tui_guarda_y_vuelve_con_heartbeat():
    ctrl, zero, feedback = setup()
    zero.keyboard_command('jog', 0, channel=2, speed=-.13)
    zero.tick(.01, tui_alive=True)
    assert ctrl.speeds == [0, 0, -.13, 0]
    feedback[2].angle = 350
    zero.tick(.04, tui_alive=True)
    zero.tick(.12, tui_alive=True)
    zero.tick(.21, tui_alive=True)
    assert ctrl.speeds == [0] * 4
    zero.keyboard_command('save', .22)
    assert zero.reference[2] == -10
    feedback[2].angle = 10
    zero.keyboard_command('return', .27)
    zero.tick(.28, tui_alive=True)
    assert ctrl.speeds == [0, 0, -.05, 0]
    zero.tick(.29, tui_alive=False)
    assert not ctrl.armed
    assert ctrl.speeds == [0] * 4


def test_tui_permite_superar_15_por_ciento_y_respeta_limite_del_servidor():
    ctrl, zero, _ = setup()
    zero.keyboard_command('jog', 0, channel=2, speed=1)
    zero.tick(.02, tui_alive=True)
    assert ctrl.speeds == [0, 0, 1, 0]
    zero.stop('Parada')
    ctrl.args.limit = .55
    zero.keyboard_command('jog', .05, channel=2, speed=-.75)
    zero.tick(.06, tui_alive=True)
    assert ctrl.speeds == [0, 0, -.55, 0]


def test_orientacion_y_angulo_relativo_de_la_articulacion():
    ctrl, zero, feedback = setup()
    recorded = []
    zero.save_orientation = lambda *values: recorded.append(values)
    zero.keyboard_command('save', .01)
    zero.keyboard_command('orientation', .02, channel=2)
    zero.keyboard_command('jog', .03, channel=2, speed=.12)
    zero.tick(.04, tui_alive=True)
    feedback[2].angle = 330
    for now in (.08, .14, .20, .24):
        zero.tick(now, tui_alive=True)
    zero.keyboard_command('backward', .25, channel=2)
    assert recorded == [(2, -1, 1)]
    assert zero.servo_calibration(2, .25, 0)['angle_relative_deg'] == -10
    zero.keyboard_command('jog', .26, channel=2, speed=.12)
    zero.tick(.27, tui_alive=True)
    assert ctrl.speeds[2] < 0
    assert ctrl.rpm_control
    assert zero.servo_calibration(2, .27, 0)['target_rpm'] == .12 * 120


def test_realimentacion_compensa_dos_sentidos_de_distinta_velocidad():
    ctrl, zero, _ = setup()
    zero.orientations[0] = (1, 1)

    def motor(demand, gain):
        rpm = 0.0
        zero.regulator = None
        for sample in range(250):
            zero.drive(0, demand, sample * .02, rpm)
            rpm += .20 * (gain * ctrl.speeds[0] - rpm)
        return rpm

    assert 34 < motor(.30, 160) < 38
    assert -38 < motor(-.30, 80) < -34


def test_recupera_cero_persistente_despues_de_moverse_apagado(tmp_path):
    channels, pins = [0, 1, 2, 3], [27, 17, 5, 6]
    path = tmp_path / 'servos.ini'
    ctrl, zero, feedback = setup()

    def persist(phases):
        save_config(path, [f'{pin},{phases[channel]}' for pin, channel in zip(pins, channels)],
                    channels, section='leg_zero')

    zero.save_zero = persist
    feedback[0].angle = 350
    feedback[2].angle = 25
    zero.keyboard_command('save', .01)
    phases = load_zero_phases(path, channels, pins)
    assert phases == {0: 350, 1: 0, 2: 25, 3: 0}
    assert not load_zero_phases(path, channels, [27, 17, 6, 5])

    ctrl, _, feedback = setup()
    recovered = LegZero(ctrl, saved_zero=phases)
    feedback[0].angle = 20
    feedback[2].angle = 330
    feedback[3].angle = 90
    recovered.keyboard_command('recover', 5)
    assert recovered.state()['preview_zero']
    assert not recovered.state()['configured']
    recovered.keyboard_command('recover', 5.05)
    assert recovered.servo_calibration(0, 5.05, 0)['angle_relative_deg'] == 10
    assert recovered.servo_calibration(2, 5.05, 0)['angle_relative_deg'] == -55 / 3
    assert recovered.servo_calibration(3, 5.05, 0)['angle_relative_deg'] == 30
    assert not ctrl.armed
    assert ctrl.speeds == [0] * 4


def test_arranque_muestra_cero_guardado_y_espera_confirmacion_para_volver():
    ctrl, _, feedback = setup()
    zero = LegZero(ctrl, orientations={0: (1, 1)}, saved_zero=dict.fromkeys(range(4), 0))
    feedback[0].angle = 30
    for now in (0, .05, .10, .15, .20, .25, .30):
        zero.tick(now)
    assert zero.state()['preview_zero']
    assert not zero.state()['configured']
    assert zero.servo_calibration(0, .30, 0)['angle_relative_deg'] == 10
    zero.keyboard_command('return', .31)
    assert not ctrl.armed
    zero.keyboard_command('recover', .32)
    assert zero.state()['configured']
    assert not zero.state()['preview_zero']
    assert not ctrl.armed
    zero.keyboard_command('return', .33)
    zero.tick(.34, tui_alive=True)
    assert ctrl.speeds[0] < 0
    zero.tick(.39, tui_alive=False)
    assert ctrl.speeds == [0] * 4
    assert zero.state()['configured']
    zero.keyboard_command('return', .43)
    zero.tick(.44, tui_alive=True)
    assert ctrl.speeds[0] < 0


def test_arranque_permite_elegir_sector_fuera_del_antiguo_margen():
    ctrl, _, feedback = setup()
    zero = LegZero(ctrl, saved_zero=dict.fromkeys(range(4), 0))
    feedback[0].angle = 165
    for now in (0, .05, .10, .15, .20, .25, .30):
        zero.tick(now)
    assert zero.state()['saved_zero']
    assert zero.state()['preview_zero']
    assert zero.servo_calibration(0, .30, 0)['angle_relative_deg'] == 55
    zero.keyboard_command('sector_previous', .32, channel=0)
    assert zero.servo_calibration(0, .32, 0)['angle_relative_deg'] == -65
    zero.keyboard_command('return', .33)
    assert not zero.state()['configured']
    assert not ctrl.armed
    zero.keyboard_command('recover', .34)
    assert zero.state()['configured']
    assert zero.servo_calibration(0, .34, 0)['angle_relative_deg'] == -65
    assert not ctrl.armed


def test_orientacion_acumula_toques_del_mismo_sentido_en_cualquier_canal():
    for channel in range(4):
        ctrl, zero, feedback = setup()
        zero.keyboard_command('orientation', 0, channel=channel)
        for tap in range(3):
            now = .01 + .25 * tap
            zero.keyboard_command('jog', now, channel=channel, speed=.08)
            zero.tick(now + .01, tui_alive=True)
            feedback[channel].angle = (feedback[channel].angle + 3) % 360
            zero.tick(now + .08, tui_alive=True)
            zero.tick(now + .16, tui_alive=True)
            zero.tick(now + .21, tui_alive=True)
            assert zero.state()['orientation_ready'] == (tap == 2)
        zero.keyboard_command('forward', .75, channel=channel)
        assert zero.orientations == {channel: (1, 1)}


def test_orientacion_no_mezcla_toques_opuestos():
    ctrl, zero, feedback = setup()
    zero.keyboard_command('orientation', 0, channel=1)
    for now, delta in ((.01, 5), (.26, -5)):
        zero.keyboard_command('jog', now, channel=1, speed=.08 if delta > 0 else -.08)
        zero.tick(now + .01, tui_alive=True)
        feedback[1].angle = (feedback[1].angle + delta) % 360
        zero.tick(now + .08, tui_alive=True)
        zero.tick(now + .16, tui_alive=True)
        zero.tick(now + .21, tui_alive=True)
    assert not zero.state()['orientation_ready']


def test_one_keypress_returns_all_four_even_after_waiting_for_the_previous_jog():
    ctrl, zero, feedback = setup()
    zero.directions = dict.fromkeys(range(4), 1)
    zero.keyboard_command('save', 0)
    for sensor in feedback:
        sensor.angle = 45
        sensor.rpm = 8
    zero.keyboard_command('return', .08)
    zero.tick(.10, tui_alive=True)
    assert ctrl.speeds == [0] * 4
    for sensor in feedback:
        sensor.rpm = 0

    for tick in range(3, 100):
        now = tick * .05
        zero.tick(now, tui_alive=True)
        for channel, speed in enumerate(ctrl.speeds):
            feedback[channel].angle += speed * 80
        if not ctrl.armed:
            break

    assert not ctrl.armed
    assert ctrl.speeds == [0] * 4
    assert all(abs(sensor.angle) <= zero.TOLERANCE_DEG for sensor in feedback)


def test_emergency_stop_cancels_the_latched_return():
    ctrl, zero, feedback = setup()
    zero.directions = dict.fromkeys(range(4), 1)
    zero.keyboard_command('save', 0)
    feedback[0].angle = 45
    zero.keyboard_command('return', .08)
    zero.tick(.10, tui_alive=True)
    assert ctrl.speeds[0] < 0
    zero.stop('Parada de emergencia')
    zero.tick(.12, tui_alive=True)
    assert ctrl.speeds == [0] * 4
    assert zero.button is None


def test_regulated_moves_keep_the_start_margin_and_do_not_wind_up():
    """Con regulación de RPM el pulso sale de la zona muerta y el integrador no se dispara."""
    from eltronico_common.servos_tui import speed_pulse
    ctrl, zero, feedback = setup()
    ctrl.args.deadband_us = 25
    zero.orientations = {0: (1, 1)}
    for i in range(200):  # motor bloqueado 4 s
        zero.drive(0, .1, i * .02, 0.0)
    assert ctrl.rpm_control
    assert ctrl.speeds[0] <= .1 + .55 * .1 + .12 + 1e-9
    assert speed_pulse(.1, 1500, 25) - 1500 >= 44


def _zero_with_reference():
    ctrl, zero, feedback = setup()
    zero.orientations = {c: (1, 1) for c in range(4)}
    for c in range(4):
        feedback[c].angle = 100.0
    zero.keyboard_command('save', 0.0)
    assert zero.reference_confirmed
    return ctrl, zero, feedback


def test_a_long_feedback_cut_on_a_still_motor_keeps_the_zero():
    """18/12: PCA2 estuvo >1 min sin señal con el motor parado y se perdía el cero."""
    ctrl, zero, feedback = _zero_with_reference()
    now = 0.0
    for _ in range(5):
        now += .02
        zero.track(now)
    feedback[2].age = 99.0                       # sin señal 5 s
    for _ in range(250):
        now += .02
        zero.track(now)
    feedback[2].age, feedback[2].angle = 0.0, 102.0
    zero.track(now + .02)
    assert zero.reference_confirmed and 'perdido' not in (ctrl.message or '')
    assert zero.positions[2][1] == 2.0           # sigue por el camino corto


def test_a_short_cut_while_moving_keeps_the_zero_but_a_long_fast_one_loses_it():
    ctrl, zero, feedback = _zero_with_reference()
    now = 0.0
    zero.track(.02)
    ctrl.speeds[1] = .3                          # ~216 °/s de motor
    feedback[1].age = 99.0
    for _ in range(8):                           # 0,16 s sin señal
        now += .02
        zero.track(now)
    feedback[1].age, feedback[1].angle = 0.0, 100.0 + 30.0
    zero.track(now + .02)
    assert zero.reference_confirmed and zero.positions[1][1] == 30.0
    ctrl.speeds[1] = 1.0                         # a toda velocidad, 0,5 s sin señal: pudo dar vueltas
    feedback[1].age = 99.0
    now += .02
    for _ in range(25):
        now += .02
        zero.track(now)
    feedback[1].age = 0.0
    zero.track(now + .02)
    assert not zero.reference_confirmed and 'Cero perdido' in ctrl.message


def test_a_spike_when_the_signal_comes_back_is_ignored():
    ctrl, zero, feedback = _zero_with_reference()
    zero.track(.02)
    feedback[3].age = 99.0
    now = .02
    for _ in range(20):
        now += .02
        zero.track(now)
    feedback[3].age, feedback[3].angle = 0.0, 100.0 + 120.0      # imposible con el motor parado
    zero.track(now + .02)
    assert zero.reference_confirmed and zero.positions[3][1] == 0.0
    feedback[3].angle = 101.0
    zero.track(now + .04)
    assert zero.reference_confirmed and zero.positions[3][1] == 1.0


def test_a_spinning_knee_keeps_its_turn_count_through_a_cut():
    """Modo rueda: rodilla girando a 57 rpm (344 °/s) y 0,8 s sin señal; antes se perdía el cero."""
    ctrl, zero, feedback = _zero_with_reference()
    log = []
    zero.on_failure = log.append
    now, speed = 0.0, 344.0
    ctrl.speeds[2] = speed / 720                  # orientación (1, 1): + mando = + encoder
    for _ in range(20):                           # girando con señal
        now += .02
        feedback[2].angle = (feedback[2].angle + speed * .02) % 360
        feedback[2].rpm = speed / 6
        zero.track(now)
    before = zero.positions[2][1]
    feedback[2].age = 99.0
    for _ in range(40):                           # 0,8 s sin señal, sigue girando
        now += .02
        feedback[2].angle = (feedback[2].angle + speed * .02) % 360
        zero.track(now)
    now += .02
    feedback[2].angle = (feedback[2].angle + speed * .02) % 360
    feedback[2].age = 0.0
    zero.track(now)
    assert zero.reference_confirmed and not log
    assert zero.positions[2][1] - before == pytest.approx(speed * .82, abs=8)   # ~282°, no 282-360


def test_losing_the_zero_says_which_motor_and_logs_it():
    ctrl, zero, feedback = _zero_with_reference()
    log = []
    zero.on_failure = log.append
    zero.track(.02)
    ctrl.speeds[3] = 1.0
    feedback[3].age = 99.0
    now = .02
    for _ in range(30):
        now += .02
        zero.track(now)
    feedback[3].age = 0.0
    zero.track(now + .02)
    assert 'PCA3' in ctrl.message and log and log[0]['canal'] == 3 and log[0]['corte_s'] > .5


def test_a_reading_that_never_fits_after_a_cut_loses_the_zero_instead_of_freezing():
    """19/12: motores 2 y 4 se quedaron sin posición (rechazaba la lectura para siempre, sin avisar)."""
    ctrl, zero, feedback = _zero_with_reference()
    log = []
    zero.on_failure = log.append
    zero.track(.02)
    feedback[1].age = 99.0
    now = .02
    for _ in range(10):                          # corte de 0,2 s con el motor parado
        now += .02
        zero.track(now)
    feedback[1].age, feedback[1].angle = 0.0, 100.0 + 120.0     # se movió más de lo creíble (y se queda ahí)
    for _ in range(25):                          # 0,5 s de lecturas que no cuadran
        now += .02
        zero.track(now)
    assert not zero.reference_confirmed and 'Cero perdido en PCA1' in ctrl.message and 'no cuadra' in ctrl.message
    assert log and log[0]['canal'] == 1
    zero.track(now + .02)
    assert 1 in zero.positions and zero.positions[1][2] == now + .02     # sigue leyendo (no congelado)


def test_a_brownout_that_stops_a_spinning_knee_keeps_the_zero():
    """19/12 (tarde): con bajo voltaje el servo de PCA2 se apaga (sin señal y PARADO) en plena vuelta y se
    perdía el cero porque se suponía que seguía girando. Ahora vale «se paró» si es la única vuelta posible."""
    ctrl, zero, feedback = _zero_with_reference()
    log = []
    zero.on_failure = log.append
    now, speed = 0.0, 300.0
    ctrl.speeds[2] = speed / 720
    for _ in range(20):                           # girando con señal
        now += .02
        feedback[2].angle = (feedback[2].angle + speed * .02) % 360
        feedback[2].rpm = speed / 6
        zero.track(now)
    before = zero.positions[2][1]
    feedback[2].age = 99.0                        # se apaga: sin señal y parado 0,47 s
    for _ in range(24):
        now += .02
        zero.track(now)
    now += .02
    feedback[2].age, feedback[2].rpm = 0.0, 0.0
    zero.track(now)
    assert zero.reference_confirmed and not log
    assert abs(zero.positions[2][1] - before) < 15  # se quedó donde estaba (no +140° supuestos)


def test_a_stalled_loop_during_a_feedback_gap_keeps_the_zero():
    """19/12 (noche): el bucle del servidor no corrió ~0,5 s mientras PCA3 giraba; ese tiempo no contaba
    en el margen (0°) y se perdía el cero. Ahora se suma el tiempo no contado."""
    ctrl, zero, feedback = _zero_with_reference()
    log = []
    zero.on_failure = log.append
    now, speed = 0.0, 300.0
    ctrl.speeds[3] = speed / 720
    for _ in range(20):
        now += .02
        feedback[3].angle = (feedback[3].angle + speed * .02) % 360
        feedback[3].rpm = speed / 6
        zero.track(now)
    before = zero.positions[3][1]
    ctrl.speeds[3] = 0.0                          # se para en la espera
    now += .49                                    # bucle atascado: sin llamadas a track
    feedback[3].angle = (feedback[3].angle + speed * .2) % 360   # siguió 0,2 s por inercia
    zero.track(now)
    assert zero.reference_confirmed and not log
    assert zero.positions[3][1] - before == pytest.approx(60, abs=2)


PULSE_ORIENT = {0: (1, 1), 1: (-1, 1), 2: (1, -1), 3: (-1, -1)}


def pulse_setup():
    ctrl, zero, feedback = setup()
    zero.orientations = dict(PULSE_ORIENT)
    zero.keyboard_command('save', .01)
    return ctrl, zero, feedback


def pulse_run(zero, ctrl, feedback, now, seconds, rates=(600, 600, 900, 450), dt=.02, glitch=None):
    """Motores que giran (°/s de motor a mando 1) distinto cada uno: como en el robot real."""
    seen = []
    for _ in range(int(seconds / dt)):
        now += dt
        for c, f in enumerate(feedback):
            pwm, encoder = PULSE_ORIENT[c]
            f.angle = (f.angle + ctrl.speeds[c] * pwm * encoder * rates[c] * dt) % 360
            f.rpm = ctrl.speeds[c] * 50
            f.age = 1.0 if glitch and glitch[0] <= now < glitch[1] and c == 2 else 0.0
        zero.tick(now, tui_alive=True)
        seen.append((zero.button, tuple(round(v, 2) for v in ctrl.speeds)))
    return now, seen


def test_pulse_moves_each_joint_the_same_angle_even_if_motors_differ():
    """20/12: pulso por ángulo: caderas −15° y rodillas +20° cada una, aunque una rodilla sea el doble de
    rápida que la otra (antes, por tiempo, acababan a 50° y 20°). Sin retorno a cero."""
    ctrl, zero, feedback = pulse_setup()
    zero.keyboard_command('pulse', .02, pulse={'hip': [.6, 15, -1], 'knee': [.6, 20, 1]})
    assert zero.button == 'PULSE'
    now, seen = pulse_run(zero, ctrl, feedback, .02, 3.0)
    angles = {c: zero.joint_angle(c) for c in range(4)}
    assert all(-15 - 4 <= angles[c] <= -15 + 3.5 for c in (0, 1))
    assert all(20 - 3.5 <= angles[c] <= 20 + 5 for c in (2, 3))
    assert abs(angles[2] - angles[3]) < 6
    hips = [s for b, s in seen if b == 'PULSE' and (s[0] or s[1])]
    knees = [s for b, s in seen if b == 'PULSE' and (s[2] or s[3])]
    assert hips and knees and all(not (s[2] or s[3]) for s in hips)    # primero caderas, luego rodillas
    assert zero.button is None and not ctrl.armed and ctrl.message.startswith('Pulso hecho')
    assert not any(b == 'BTN_0' for b, _ in seen)


def test_a_short_feedback_glitch_does_not_cancel_the_pulse():
    ctrl, zero, feedback = pulse_setup()
    zero.keyboard_command('pulse', .02, pulse={'hip': [.6, 15, -1], 'knee': [.6, 20, 1]})
    now, seen = pulse_run(zero, ctrl, feedback, .02, 3.0, glitch=(.4, .6))
    assert ctrl.message.startswith('Pulso hecho') and 16.5 < zero.joint_angle(2) < 26


def test_pulse_until_distance_repeats_cycles_and_stops_when_close():
    """20/12: PULSO con until_cm: repite ciclos hasta 3 lecturas seguidas < until_cm; sin sensor no arranca."""
    ctrl, zero, feedback = pulse_setup()
    params = {'hip': [.6, 15, -1], 'knee': [.6, 20, 1], 'until_cm': 19.3}
    zero.distance_cm = lambda: None
    zero.keyboard_command('pulse', .02, pulse=params)
    assert zero.button is None and 'ultrasonido' in ctrl.message
    sensor = {'cm': 40.0}
    zero.distance_cm = lambda: sensor['cm']
    zero.keyboard_command('pulse', .04, pulse=params)
    assert zero.button == 'PULSE'
    now, _ = pulse_run(zero, ctrl, feedback, .04, 4.0)
    assert zero.button == 'PULSE' and zero.pulse_cycle >= 3
    sensor['cm'] = 18.0
    now, _ = pulse_run(zero, ctrl, feedback, now, .1)
    assert zero.button is None and not ctrl.armed and 'Distancia alcanzada' in ctrl.message


def test_pulse_repeat_keeps_pulsing_until_space():
    """20/12: INTRO en PULSO: pulsos seguidos (pausa 0,1 s) hasta Espacio, sin mirar la distancia."""
    ctrl, zero, feedback = pulse_setup()
    zero.keyboard_command('pulse', .02, pulse={'hip': [.6, 15, -1], 'knee': [.6, 20, 1], 'repeat': True})
    now, _ = pulse_run(zero, ctrl, feedback, .02, 5.0)
    assert zero.button == 'PULSE' and zero.pulse_cycle >= 4 and 'Espacio' in ctrl.message
    ctrl.stop('Parada de emergencia desde la TUI.')
    zero.tick(now + .02, tui_alive=True)
    assert zero.button is None and not any(ctrl.speeds)


def test_pulse_with_zero_hip_degrees_moves_only_the_knees():
    """20/12: tras el primer pulso, la TUI manda caderas a 0°: solo rodillas."""
    ctrl, zero, feedback = pulse_setup()
    zero.keyboard_command('pulse', .02, pulse={'hip': [.6, 0, -1], 'knee': [.6, 20, 1]})
    now, seen = pulse_run(zero, ctrl, feedback, .02, 2.0)
    assert not any(s[0] or s[1] for _, s in seen) and any(s[2] or s[3] for _, s in seen)
    assert abs(zero.joint_angle(0)) < 1 and zero.joint_angle(2) > 15
    assert ctrl.message.startswith('Pulso hecho')


def test_compensation_pulse_takes_knees_then_hips_to_fixed_angles():
    """20/12: pulso de compensación ('to'): rodillas a −5° y luego caderas a 0°, desde donde dejó el empuje."""
    ctrl, zero, feedback = pulse_setup()
    zero.keyboard_command('pulse', .02, pulse={'hip': [.6, 8, -1], 'knee': [.6, 20, 1]})
    now, _ = pulse_run(zero, ctrl, feedback, .02, 2.0)
    assert zero.joint_angle(0) < -4 and zero.joint_angle(2) > 15
    zero.keyboard_command('pulse', now, pulse={'hip': [.6, 8, -1], 'knee': [.6, 20, 1],
                                               'to': {'knee': -5, 'hip': 0}})
    now, seen = pulse_run(zero, ctrl, feedback, now, 2.5)
    moving = [s for b, s in seen if b == 'PULSE' and any(s)]
    first_hip = next(i for i, s in enumerate(moving) if s[0] or s[1])
    assert all(not (s[0] or s[1]) for s in moving[:first_hip]) and first_hip > 0   # primero rodillas
    assert all(-5 - 4 <= zero.joint_angle(c) <= -5 + 3.5 for c in (2, 3))
    assert all(-3.5 <= zero.joint_angle(c) <= 4 for c in (0, 1))
    assert ctrl.message.startswith('Pulso hecho')


def test_alternate_pulses_push_then_compensate_until_stop():
    """20/12: «Subir» de la tablet: empuje (caderas −8°, rodillas +20°), 0,5 s, compensación (rodillas a −5°,
    caderas a 0°), 0,5 s, y otra vez, hasta Parar."""
    ctrl, zero, feedback = pulse_setup()
    zero.keyboard_command('pulse', .02, pulse={'hip': [.6, 8, -1], 'knee': [.6, 20, 1],
                                               'to': {'knee': -5, 'hip': 0}, 'alternate': True})
    assert zero.button == 'PULSE'
    names = [step[3] for step in zero.pulse_plan]
    assert names == ['caderas', 'pausa', 'rodillas', 'pausa entre pulsos',
                     'rodillas a -5°', 'pausa', 'caderas a +0°', 'pausa entre pulsos']
    knees = []
    now = .02
    for _ in range(6):
        now, _ = pulse_run(zero, ctrl, feedback, now, 1.0)
        knees.append(round(zero.joint_angle(2)))
    assert zero.button == 'PULSE' and zero.pulse_cycle >= 2
    assert max(knees) > 15 and min(knees) < 0                         # empuja y compensa, una y otra vez
    ctrl.stop('Parada solicitada')
    zero.tick(now + .02, tui_alive=True)
    assert zero.button is None and not any(ctrl.speeds)
