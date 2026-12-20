"""Regresiones de sensores sin hardware."""
from types import SimpleNamespace
import time

import pytest

from eltronico_common.servos_tui import Control, DistanceKalman, IMUSensor


def test_kalman_sigue_cambio_y_rechaza_pico():
    kalman = DistanceKalman()
    for _ in range(100):
        kalman.update(20)
    distancia, aceptada = kalman.update(30)
    assert aceptada
    assert distancia == pytest.approx(23.9, abs=.05)
    assert kalman.update(105) == (distancia, False)


def test_imu_no_marca_ok_con_seis_ejes_a_cero():
    imu = IMUSensor(SimpleNamespace(imu_backend='i2c'))
    imu.record((0, 0, 9.81), (0, 0, 0), 30, time.monotonic())
    assert imu.snapshot()['valid']
    imu.record((0, 0, 0), (0, 0, 0), 30, time.monotonic())
    state = imu.snapshot()
    assert not state['valid']
    assert state['accel_m_s2'] is None
    assert 'SIN DATOS' in state['status']


@pytest.mark.parametrize('rpm,age,expected', [(None, .01, True), (5, .01, False), (None, .3, False)])
def test_armado_con_feedback_parcial(rpm, age, expected):
    feedback = SimpleNamespace(read=lambda now: (0, rpm, age))
    ctrl = Control(SimpleNamespace(feedback=[feedback]), [1720], SimpleNamespace(limit=1))
    ctrl.arm(time.monotonic())
    assert ctrl.armed is expected


def test_imu_dormida_se_reinicializa_sola(monkeypatch):
    """19/12: el MPU6050 se quedó dormido (PWR_MGMT_1 = 0x41) tras una bajada de tensión: todo a cero."""
    imu = IMUSensor(SimpleNamespace(imu_backend='i2c', simulate=False, imu_address=None), i2c=object())
    awake = {'opens': 0}

    class Sensor:
        def __init__(self, asleep):
            self.asleep = asleep

        @property
        def acceleration(self):
            return (0.0, 0.0, 0.0) if self.asleep else (0.0, 0.0, 9.81)

        @property
        def gyro(self):
            return (0.0, 0.0, 0.0) if self.asleep else (0.0, 0.0, .01)

        temperature = 30.0

    def fake_open():
        awake['opens'] += 1
        imu.sensor = Sensor(asleep=awake['opens'] == 1)      # la primera vez está dormido
    monkeypatch.setattr(imu, 'open', fake_open)
    imu.PERIOD = imu.RETRY = .001
    imu.start()
    deadline = time.monotonic() + 3
    while not imu.snapshot()['valid'] and time.monotonic() < deadline:
        time.sleep(.01)
    imu.close()
    assert awake['opens'] >= 2 and imu.wakeups >= 1
    assert imu.snapshot()['valid']


def test_imu_no_se_deja_dormir(monkeypatch):
    """19/12: si el bit SLEEP aparece (reinicio por tensión) se despierta en <= KEEP_AWAKE_EVERY lecturas."""
    import sys
    import types
    fake = types.SimpleNamespace(Range=types.SimpleNamespace(RANGE_2_G=0),
                                 GyroRange=types.SimpleNamespace(RANGE_250_DPS=0),
                                 Bandwidth=types.SimpleNamespace(BAND_21_HZ=0))
    monkeypatch.setitem(sys.modules, 'adafruit_mpu6050', fake)
    imu = IMUSensor(SimpleNamespace(imu_backend='i2c', simulate=False, imu_address=None), i2c=object())

    class Sensor:
        sleep = False
        temperature = 30.0
        accelerometer_range = gyro_range = filter_bandwidth = sample_rate_divisor = None

        @property
        def acceleration(self):
            return (0.0, 0.0, 0.0) if self.sleep else (0.0, 0.0, 9.81)

        @property
        def gyro(self):
            return (0.0, 0.0, 0.0) if self.sleep else (0.0, 0.0, .01)

    sensor = Sensor()
    monkeypatch.setattr(imu, 'open', lambda: setattr(imu, 'sensor', sensor))
    imu.PERIOD = .002
    imu.start()
    time.sleep(.05)
    sensor.sleep = True                                   # se reinicia dormido
    deadline = time.monotonic() + 2
    while imu.wakeups == 0 and time.monotonic() < deadline:
        time.sleep(.002)
    time.sleep(.02)
    imu.close()
    assert imu.wakeups >= 1 and sensor.sleep is False
    assert sensor.sample_rate_divisor == 19                # reconfigurada
    assert imu.snapshot()['valid']
