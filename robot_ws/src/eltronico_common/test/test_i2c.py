"""19/12/2026: el bus I2C daba Errno 5 y había que reiniciar el servidor. Ahora reintenta y se recupera solo."""
import threading
import time
from types import SimpleNamespace

from eltronico_common.servos_tui import Control, Hardware


class FlakyChannel:
    def __init__(self, failures):
        self.failures = failures
        self.values = []

    @property
    def duty_cycle(self):
        return self.values[-1] if self.values else 0

    @duty_cycle.setter
    def duty_cycle(self, value):
        if self.failures > 0:
            self.failures -= 1
            raise OSError(5, 'Input/output error')
        self.values.append(value)


def hardware(failures):
    hw = Hardware.__new__(Hardware)
    hw.simulate, hw.channels, hw.frequency, hw.pulses = False, [0], 50, [1500.0]
    hw.pca = SimpleNamespace(channels=[FlakyChannel(failures)], frequency=50, resets=0)
    hw.pca.reset = lambda: setattr(hw.pca, 'resets', hw.pca.resets + 1)
    hw.feedback = [SimpleNamespace(read=lambda now: (0.0, 0.0, 0.0))]
    return hw


def test_a_single_bus_glitch_is_retried():
    hw = hardware(failures=2)                         # 2 fallos y luego responde
    hw.write([1500.0])
    assert hw.pca.channels[0].values                  # escribió al tercer intento


def test_a_persistent_failure_reinitialises_the_pca_instead_of_killing_control():
    hw = hardware(failures=10)                        # el bus falla un rato (bajada de tensión)
    ctrl = Control(hw, [1500.0], SimpleNamespace(limit=1.0, deadman=0, deadband_us=25))
    ctrl.RECOVER_EVERY_S = .01
    ctrl.start()
    deadline = time.monotonic() + 3
    while getattr(ctrl, 'recoveries', 0) == 0 and time.monotonic() < deadline:
        time.sleep(.01)
    assert ctrl.recoveries == 1 and ctrl.fault is None
    assert hw.pca.resets >= 1 and 'recuperado' in ctrl.message
    assert ctrl.thread.is_alive()                     # el control sigue vivo, sin reiniciar el servidor
    ctrl.done.set()
    ctrl.thread.join(timeout=1)
