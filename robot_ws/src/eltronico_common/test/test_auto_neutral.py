import pytest

from eltronico_common.auto_neutral import NeutralSearch


class FakeHardware:
    def __init__(self):
        self.pulses = [1705, 1720, 1720]
        self.history = []
        self.feedback = [self, self, self]
        self.writes = 0

    def write(self, pulses):
        self.pulses = pulses.copy()
        self.history.append(self.pulses)
        self.writes += 1

    def read(self, now):
        return 12, (self.pulses[0] - 1715) * .8, 0


def test_confirma_neutro_y_no_mueve_otros_canales():
    hardware = FakeHardware()
    search = NeutralSearch(hardware, sleep=lambda _: None)
    values, verified = search.adjust(hardware.pulses, [0], 1200, 1800, lambda *_: None)
    assert (values, verified) == ([1715, 1720, 1720], [0])
    assert all(pulses[1:] == [1720, 1720] for pulses in hardware.history)


def test_si_falta_feedback_conserva_neutro_sin_explorar():
    hardware = FakeHardware()
    hardware.read = lambda now: (12, None, 0)
    search = NeutralSearch(hardware, sleep=lambda _: None)
    values, verified = search.adjust(hardware.pulses, [0], 1200, 1800, lambda *_: None)
    assert (values, verified) == ([1705, 1720, 1720], [])
    assert all(pulses == values for pulses in hardware.history)


def test_cancelar_restaura_los_pulsos_iniciales():
    hardware = FakeHardware()
    search = NeutralSearch(hardware, sleep=lambda _: None, cancelled=lambda: hardware.pulses[0] != 1705)
    with pytest.raises(KeyboardInterrupt):
        search.adjust(hardware.pulses, [0], 1200, 1800, lambda *_: None)
    assert hardware.pulses == [1705, 1720, 1720]
