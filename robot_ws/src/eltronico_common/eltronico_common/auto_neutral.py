"""Búsqueda acotada del neutro PWM con el robot sin carga."""
import math
from statistics import median
import time


class NeutralSearch:
    SAMPLE_PERIOD = .04
    SETTLE_SECONDS = .16
    SAMPLE_COUNT = 8
    STEP_US = 5
    RADIUS_US = 25
    MAX_RPM = 20
    MAX_TRAVEL_DEG = 35

    def __init__(self, hardware, now=time.monotonic, sleep=time.sleep, cancelled=lambda: False):
        self.hardware = hardware
        self.now = now
        self.sleep = sleep
        self.cancelled = cancelled

    def wait(self, duration):
        self.sleep(duration)
        if self.cancelled():
            raise KeyboardInterrupt

    def samples(self, index, anchor):
        rpm_samples = []
        for _ in range(self.SAMPLE_COUNT):
            self.wait(self.SAMPLE_PERIOD)
            angle, rpm, age = self.hardware.feedback[index].read(self.now())
            if angle is None or rpm is None or not all(math.isfinite(v) for v in (angle, rpm, age)) or age > .12:
                continue
            travel = abs((angle - anchor + 180) % 360 - 180)
            if travel > self.MAX_TRAVEL_DEG or abs(rpm) > self.MAX_RPM:
                return None
            rpm_samples.append(abs(rpm))
        if len(rpm_samples) < self.SAMPLE_COUNT - 1:
            return None
        return median(rpm_samples), sorted(rpm_samples)[-2]

    def score(self, pulses, index, anchor):
        self.hardware.write(pulses)
        self.wait(self.SETTLE_SECONDS)
        return self.samples(index, anchor)

    def candidates(self, center, lower, upper):
        yield center
        for offset in range(self.STEP_US, self.RADIUS_US + 1, self.STEP_US):
            for pulse in (center - offset, center + offset):
                if lower <= pulse <= upper:
                    yield pulse

    def adjust(self, pulses, eligible, lower, upper, report):
        """Conserva valores existentes si no hay una confirmación de reposo."""
        original = list(pulses)
        result = original.copy()
        verified = []
        try:
            self.wait(self.SETTLE_SECONDS + .10)
            for index in eligible:
                feedback = self.hardware.feedback[index]
                anchor, _, _ = feedback.read(self.now())
                if anchor is None or not math.isfinite(anchor):
                    report(index, 'sin ángulo válido; neutro conservado')
                    continue
                candidate = result.copy()
                for pulse in self.candidates(original[index], lower, upper):
                    candidate[index] = pulse
                    score = self.score(candidate, index, anchor)
                    if score is None:
                        report(index, 'feedback irregular o movimiento excesivo; neutro conservado')
                        break
                    if score[0] <= 1.5 and score[1] <= 4:
                        confirmation = self.samples(index, anchor)
                        if confirmation is not None and confirmation[0] <= 1.5 and confirmation[1] <= 4:
                            result[index] = pulse
                            verified.append(index)
                            report(index, f'neutro confirmado a {pulse:g} µs')
                            break
                        if confirmation is None:
                            report(index, 'feedback perdido durante la confirmación; neutro conservado')
                            break
                else:
                    report(index, 'sin reposo confirmado dentro de ±25 µs; neutro conservado')
                self.hardware.write(result)
            return result, verified
        except BaseException:
            self.hardware.write(original)
            raise
