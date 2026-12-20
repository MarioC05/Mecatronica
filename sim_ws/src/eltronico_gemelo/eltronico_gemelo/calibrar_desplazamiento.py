"""Asistente de calibración del desplazamiento XYZ del gemelo."""
import json
import math
import os
import tempfile
import time
from collections import deque

from .calibrar_imu import config_path, corrected_imu, dot, imu_vectors, median_vector
from .gemelo_desplazamiento import ImuDisplacement, displacement_gain, translation_config_path

DIRECTIONS = (
    ('Adelante', 0, (0, -1)), ('Atrás', 0, (0, 1)),
    ('Izquierda', 1, (-1, 0)), ('Derecha', 1, (1, 0)),
    ('Arriba', 2, (0, -1)), ('Abajo', 2, (0, 1)),
)


def main():
    import tkinter as tk
    from tkinter import ttk

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    root = tk.Tk()
    root.title('Eltronico · Calibrar desplazamiento')
    panel = ttk.Frame(root, padding=18)
    panel.grid()
    title = ttk.Label(panel, font=('TkDefaultFont', 15, 'bold'))
    title.grid(row=0, columnspan=2, sticky='w')
    instructions = ttk.Label(panel, wraplength=500)
    instructions.grid(row=1, columnspan=2, sticky='w', pady=(6, 10))
    diagram = tk.Canvas(panel, width=500, height=160, background='white', highlightthickness=0)
    diagram.grid(row=2, columnspan=2)
    ttk.Label(panel, text='Distancia marcada (cm)').grid(row=3, column=0, sticky='w', pady=8)
    distance = tk.StringVar(value='30')
    entry = ttk.Entry(panel, textvariable=distance, width=8)
    entry.grid(row=3, column=1, sticky='e')
    status = ttk.Label(panel, wraplength=500)
    status.grid(row=5, columnspan=2, sticky='w')

    try:
        with config_path().open() as handle:
            calibration = json.load(handle)
    except (OSError, ValueError):
        title.configure(text='Calibra primero la orientación de la IMU')
        instructions.configure(text='Abre el asistente de roll, pitch y yaw con ros2 run eltronico_gemelo calibrar_imu.')
        root.mainloop()
        return

    rclpy.init()
    node = rclpy.create_node('calibrar_desplazamiento_gemelo')
    tracker = ImuDisplacement()
    raw_samples = deque(maxlen=5)
    resting_samples = deque(maxlen=12)
    last_stamp = None
    recording = False
    travel = 0.30
    measurements = []
    gains = []
    completed = False
    turn = 0.0

    def show_step():
        name, axis, (dx, dy) = DIRECTIONS[len(measurements)]
        title.configure(text=f'{len(measurements) + 1} de 6 · {name}')
        instructions.configure(text=(
            'Coloca el chasis quieto y nivelado al principio del tramo. Pulsa Iniciar, '
            'muévelo la distancia marcada sin girarlo, y espera medio segundo antes de Terminar.'
        ))
        diagram.delete('all')
        diagram.create_text(250, 22, text='Vista lateral' if axis == 2 else 'Vista desde arriba · morro hacia arriba')
        diagram.create_line(250 - dx * 43, 92 - dy * 38, 250 + dx * 64, 92 + dy * 47,
                            width=7, fill='#126e52', arrow=tk.LAST)
        action.configure(text='Iniciar')
        retry.state(['!disabled'] if len(measurements) % 2 else ['disabled'])

    def activate():
        nonlocal recording, travel, completed, turn
        if completed:
            root.destroy()
            return
        if not recording:
            try:
                travel = float(distance.get().replace(',', '.')) / 100
                if not 0.15 <= travel <= 0.75:
                    raise ValueError('Marca una distancia entre 15 y 75 cm.')
                if last_stamp is None or time.monotonic() - last_stamp > 0.5 or len(resting_samples) < 10:
                    raise ValueError('Espera a que lleguen lecturas recientes de la IMU.')
                baseline = median_vector(resting_samples)
                if math.dist(resting_samples[0], resting_samples[-1]) > 1.0:
                    raise ValueError('Deja el robot quieto antes de iniciar.')
            except ValueError as exc:
                status.configure(text=str(exc))
                return
            tracker.reset()
            tracker.gravity = baseline
            turn = 0.0
            retry.state(['disabled'])
            recording = True
            entry.state(['disabled'])
            status.configure(text='Capturando movimiento…')
            action.configure(text='Terminar')
            return

        recording = False
        axis = DIRECTIONS[len(measurements)][1]
        try:
            if last_stamp is None or time.monotonic() - last_stamp > 0.5:
                raise ValueError('Se perdió la señal de la IMU. Repite este movimiento.')
            if turn > 20:
                raise ValueError('El chasis giró durante la toma. Repite el desplazamiento sin inclinarlo.')
            measured = tracker.position
            if abs(measured[axis]) < 0.035:
                raise ValueError('Se detectó menos de 3,5 cm en ese eje. Repite la toma.')
            sample = tuple(v / travel for v in measured)
            gain = None
            if len(measurements) % 2:
                # Ambas tomas se expresan como fracción de la distancia marcada.
                gain = displacement_gain(measurements[-1], sample, axis, 1.0)
            if len(measurements) + 1 == len(DIRECTIONS):
                path = translation_config_path()
                path.parent.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as handle:
                    json.dump({'axis_gains': [*gains, gain]}, handle, indent=2)
                    handle.write('\n')
                os.replace(handle.name, path)
                title.configure(text='Desplazamiento calibrado')
                status.configure(text=f'Calibración guardada en {path}')
                action.configure(text='Cerrar')
                completed = True
                return
            measurements.append(sample)
            if gain is not None:
                gains.append(gain)
            show_step()
            status.configure(text='Movimiento registrado.')
        except (ValueError, OSError) as exc:
            status.configure(text=str(exc))
            show_step()
        finally:
            tracker.stop_velocity()
            if not completed:
                entry.state(['!disabled'])

    def restart_axis():
        measurements.pop()
        show_step()
        status.configure(text='Repite los dos sentidos del eje.')

    action = ttk.Button(panel, command=activate)
    action.grid(row=4, column=0, pady=(0, 8), sticky='w')
    retry = ttk.Button(panel, text='Repetir eje', command=restart_axis)
    retry.grid(row=4, column=1, pady=(0, 8), sticky='e')
    show_step()

    def on_state(msg):
        nonlocal last_stamp, recording, turn
        try:
            imu = json.loads(msg.data)['imu']
            if not imu['valid']:
                return
            accel, gyro = imu_vectors(imu)
            now = time.monotonic()
            elapsed = None if last_stamp is None else now - last_stamp
            last_stamp = now
            if elapsed is None or elapsed > 0.25:
                raw_samples.clear()
                resting_samples.clear()
                if recording:
                    recording = False
                    show_step()
                    entry.state(['!disabled'])
                    status.configure(text='Hubo un hueco en la señal. Repite este movimiento.')
            raw_samples.append((accel, gyro))
            accel_samples, gyro_samples = zip(*raw_samples)
            accel, gyro = median_vector(accel_samples), median_vector(gyro_samples)
            raw = {'accel_m_s2': dict(zip('xyz', accel)), 'gyro_deg_s': dict(zip('xyz', gyro))}
            _, gyro = corrected_imu(raw, calibration)
            accel = tuple(dot(axis, accel) for axis in calibration['axes'])
            if recording:
                if elapsed is not None:
                    turn += max(0, math.hypot(*gyro) - 5) * elapsed
                tracker.update(accel, gyro, 0, elapsed)
            else:
                resting_samples.append(accel)
        except (KeyError, ValueError, TypeError):
            return

    node.create_subscription(String, '/robot/state', on_state, qos_profile_sensor_data)

    def tick():
        if not rclpy.ok():
            root.destroy()
            return
        rclpy.spin_once(node, timeout_sec=0)
        root.after(10, tick)

    root.after(0, tick)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
