"""Selector local de la fuente de movimiento del chasis en Gazebo."""
import json
import math
import subprocess
import sys
import time
from collections import deque

from geometry_msgs.msg import Pose
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from .calibrar_imu import config_path, corrected_imu, dot, imu_vectors, median_vector
from .gemelo_desplazamiento import ImuDisplacement, orientation_quaternion, translation_config_path


class TwinPhysics:
    def __init__(self, node, initial_mode):
        self.log = node.get_logger()
        self.calibration_path = config_path()
        self.calibration = None
        self.calibration_stamp = None
        self.displacement = ImuDisplacement()
        self.reload_calibration()
        self.calibration_timer = node.create_timer(1, self.reload_calibration)
        self.translation_stamp = None
        self.reload_translation()
        self.translation_timer = node.create_timer(1, self.reload_translation)
        self.use_imu = initial_mode == 'imu'
        # Los ejes horizontales del modelo apuntan en sentido contrario a los del chasis.
        self.tilt_sign = -1 if node.declare_parameter('invert_imu_tilt', True).value else 1
        self.attitude = (0.0, 0.0)
        self.imu_stamp = None
        self.imu_samples = deque(maxlen=5)
        self.heading = 0.0
        self.publisher = node.create_publisher(Pose, '/gemelo/soporte', 10)
        self.subscription = node.create_subscription(
            String, '/robot/state', self.on_state, qos_profile_sensor_data)
        self.timer = node.create_timer(1 / 30, self.update)

    def reload_calibration(self):
        try:
            stamp = self.calibration_path.stat().st_mtime_ns
            if stamp == self.calibration_stamp:
                return
            self.calibration_stamp = stamp
            with self.calibration_path.open() as handle:
                calibration = json.load(handle)
            axes = calibration['axes']
            bias = calibration['gyro_bias_deg_s']
            gain = calibration.get('yaw_gain', 1.0)
            if not 0.75 <= gain <= 1.25:
                raise ValueError('La escala de yaw debe estar entre 0,75 y 1,25')
            if (len(axes) != 3 or any(len(row) != 3 for row in axes) or len(bias) != 3
                    or not all(math.isfinite(value) for value in (*bias, *axes[0], *axes[1], *axes[2]))):
                raise ValueError('Se esperaba una matriz 3×3 y tres sesgos de giro')
            self.calibration = calibration
            self.heading = 0.0
            self.displacement.reset()
            self.log.info(f'Calibración IMU cargada de {self.calibration_path}')
        except FileNotFoundError:
            self.calibration = None
            self.calibration_stamp = None
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.log.warning(f'Calibración IMU inválida: {exc}')

    def reload_translation(self):
        path = translation_config_path()
        try:
            stamp = path.stat().st_mtime_ns
            if stamp == self.translation_stamp:
                return
            self.translation_stamp = stamp
            with path.open() as handle:
                settings = json.load(handle)
            gains = tuple(settings.get('axis_gains', (1.0, 1.0, 1.0)))
            axis_yaw = float(settings.get('axis_yaw_deg', 0.0))
            if not math.isfinite(axis_yaw):
                raise ValueError('El ángulo de los ejes debe ser finito')
            if len(gains) != 3 or not all(0.15 <= abs(gain) <= 6 for gain in gains):
                raise ValueError('Se esperaban tres escalas válidas para X, Y y Z')
            self.displacement.gains = gains
            self.displacement.axis_yaw = math.radians(axis_yaw)
            self.displacement.reset()
            self.log.info(f'Calibración del desplazamiento cargada de {path}')
        except FileNotFoundError:
            if self.translation_stamp is not None:
                self.translation_stamp = None
                self.displacement.gains = (1.0, 1.0, 1.0)
                self.displacement.axis_yaw = 0.0
        except (OSError, KeyError, ValueError, TypeError) as exc:
            self.log.warning(f'Calibración del desplazamiento inválida: {exc}')

    def on_state(self, msg):
        try:
            imu = json.loads(msg.data)['imu']
            if not imu['valid']:
                return
            accel, gyro = imu_vectors(imu)
            now = time.monotonic()
            if self.imu_stamp is None or now - self.imu_stamp > 0.5:
                self.imu_samples.clear()
            self.imu_samples.append((accel, gyro))
            accel_samples, gyro_samples = zip(*self.imu_samples)
            accel, gyro = median_vector(accel_samples), median_vector(gyro_samples)
            raw = {'accel_m_s2': dict(zip('xyz', accel)), 'gyro_deg_s': dict(zip('xyz', gyro))}
            if self.calibration:
                (roll, pitch), gyro = corrected_imu(raw, self.calibration)
                accel = tuple(dot(axis, accel) for axis in self.calibration['axes'])
            else:
                ax, ay, az = accel
                roll = math.degrees(math.atan2(ay, az))
                pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
            _, gy, gz = gyro
            elapsed = None if self.imu_stamp is None else now - self.imu_stamp
            self.attitude = roll, pitch
            self.imu_stamp = now
            if self.use_imu:
                self.displacement.update(accel, gyro, math.radians(self.heading), elapsed)
                self.attitude = tuple(map(math.degrees, self.displacement.tilt()))
            if not (elapsed is not None and 0 < elapsed < 0.25
                    and gy is not None and gz is not None and math.isfinite(gy) and math.isfinite(gz)):
                return
            roll_rad, pitch_rad = map(math.radians, self.attitude)
            cos_pitch = math.cos(pitch_rad)
            if abs(cos_pitch) > 0.2:
                rate = (math.sin(roll_rad) * gy + math.cos(roll_rad) * gz) / cos_pitch
                if abs(rate) >= 1.0:
                    gain = (self.calibration or {}).get('yaw_gain', 1.0)
                    self.heading = (self.heading + gain * rate * elapsed + 180) % 360 - 180
        except (KeyError, ValueError, TypeError):
            return

    def select_imu(self, enabled):
        if enabled != self.use_imu:
            self.displacement.stop_velocity()
            self.displacement.gravity = None
        self.use_imu = enabled

    def update(self):
        command = Pose()
        # El cuaternión nulo indica que Gazebo vuelve a controlar el chasis.
        if self.use_imu:
            roll, pitch = self.attitude
            q = command.orientation
            q.x, q.y, q.z, q.w = orientation_quaternion(
                *map(math.radians, (self.tilt_sign * roll, self.tilt_sign * pitch, self.heading)))
            x, y, z = self.displacement.position
            command.position.x, command.position.y = self.tilt_sign * x, self.tilt_sign * y
            command.position.z = max(0.0, z)
        self.publisher.publish(command)

    def status(self):
        if not self.use_imu:
            return 'Gravedad y contactos de Gazebo'
        if not self.publisher.get_subscription_count():
            return 'Esperando a Gazebo…'
        if self.imu_stamp is None:
            return 'Suspendido · esperando lecturas de la IMU'
        if time.monotonic() - self.imu_stamp > 0.5:
            return 'IMU sin datos recientes · mantiene la última inclinación'
        roll, pitch = self.attitude
        x, y, z = self.displacement.position
        return (f'Balanceo {roll:+.1f}°   Cabeceo {pitch:+.1f}°   Giro {self.heading:+.1f}°\n'
                f'Avance {x:+.2f} m   Lateral {y:+.2f} m   Altura {max(0.0, z):.2f} m')


def run_selector(node, physics):
    import rclpy
    import tkinter as tk
    from tkinter import ttk

    window = tk.Tk()
    window.title('Eltronico · Física del gemelo')
    window.attributes('-topmost', True)
    panel = ttk.Frame(window, padding=14)
    panel.grid(sticky='ew')
    ttk.Label(panel, text='Física de Gazebo').grid(row=0, column=0, sticky='w')
    ttk.Label(panel, text='IMU del robot').grid(row=0, column=1, sticky='e')
    mode = tk.IntVar(value=int(physics.use_imu))
    slider = tk.Scale(panel, variable=mode, from_=0, to=1, orient='horizontal',
                      showvalue=False, resolution=1, highlightthickness=0)
    slider.grid(row=1, column=0, columnspan=2, sticky='ew')
    status = ttk.Label(panel, width=49)
    status.grid(row=2, column=0, columnspan=2, sticky='w')

    def reset_heading():
        physics.heading = 0.0

    ttk.Button(panel, text='Recentrar posición', command=physics.displacement.reset).grid(row=3, column=0, sticky='w')
    ttk.Button(panel, text='Fijar yaw 0°', command=reset_heading).grid(row=3, column=1, sticky='e')

    def open_translation_calibrator():
        nonlocal calibrator
        if calibrator is None or calibrator.poll() is not None:
            calibrator = subprocess.Popen(
                [sys.executable, '-m', 'eltronico_gemelo.calibrar_desplazamiento'])

    calibrator = None
    ttk.Button(panel, text='Calibrar desplazamiento', command=open_translation_calibrator).grid(
        row=4, column=0, columnspan=2, sticky='w')

    def tick():
        if not rclpy.ok():
            window.destroy()
            return
        physics.select_imu(bool(mode.get()))
        rclpy.spin_once(node, timeout_sec=0)
        status.configure(text=physics.status())
        window.after(5, tick)

    window.after(0, tick)
    window.mainloop()
    if rclpy.ok():
        physics.select_imu(False)
        rclpy.spin(node)
