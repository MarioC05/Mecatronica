"""Calibración del montaje de la IMU para el gemelo de Eltronico."""
import json
import math
import os
import statistics
import tempfile
import time
from collections import deque
from pathlib import Path


def config_path():
    root = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config')
    return root / 'eltronico' / 'imu_gemelo.json'


def vector(data):
    values = tuple(float(data[axis]) for axis in 'xyz')
    if not all(map(math.isfinite, values)):
        raise ValueError('Vector de la IMU no válido')
    return values


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def unit(v):
    size = math.hypot(*v)
    if size < 1e-6:
        raise ValueError('La aceleración es insuficiente para obtener la referencia')
    return tuple(value / size for value in v)


def imu_vectors(imu):
    """Descarta tramas nulas o con aceleración incompatible con la gravedad."""
    accel = vector(imu['accel_m_s2'])
    gyro = vector(imu['gyro_deg_s'])
    if not 6.5 <= math.hypot(*accel) <= 13.0:
        raise ValueError('Aceleración de la IMU fuera del rango de la gravedad')
    return accel, gyro


def median_vector(values):
    return tuple(map(statistics.median, zip(*values)))


def stable_capture(samples):
    if len(samples) < 20:
        raise ValueError('Pocas lecturas válidas de la IMU. Mantén el chasis quieto y repite.')
    accels, gyros = zip(*samples)
    accel = median_vector(accels)
    gyro = median_vector(gyros)
    # Las medianas por tramo distinguen un cambio sostenido de un pico aislado.
    n = len(samples)
    for i in range(5):
        start, end = i * n // 5, (i + 1) * n // 5
        direction = unit(median_vector(accels[start:end]))
        cosine = max(-1.0, min(1.0, dot(unit(accel), direction)))
        angular_rate = math.dist(median_vector(gyros[start:end]), gyro)
        if math.degrees(math.acos(cosine)) > 5 or angular_rate > 10:
            raise ValueError('La postura cambió durante la captura. Mantén el chasis quieto 3,5 s.')
    if math.hypot(*gyro) > 10:
        raise ValueError('La IMU detecta un giro sostenido. Espera a que el chasis esté quieto.')
    return accel, gyro


def mounting_rotation(level, tilted, raised_side):
    z = unit(level)
    raised = unit(tilted)
    cosine = max(-1.0, min(1.0, dot(raised, z)))
    if not 15 <= math.degrees(math.acos(cosine)) <= 60:
        raise ValueError('Inclina el lado elegido entre 15° y 60° respecto al suelo')
    direction = 1 if raised_side == 'left' else -1
    y = unit(tuple(direction * (v - cosine * vertical) for v, vertical in zip(raised, z)))
    x = (y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0])
    return x, y, z


def align_pitch(axes, nose_up):
    x, _, z = axes
    raised = unit(nose_up)
    cosine = max(-1.0, min(1.0, dot(raised, z)))
    if not 15 <= math.degrees(math.acos(cosine)) <= 60:
        raise ValueError('Levanta el morro entre 15° y 60° respecto al suelo.')
    forward = unit(tuple(cosine * v - tilted for v, tilted in zip(z, raised)))
    # El morro levantado fija el signo hacia delante. La captura lateral sólo
    # refina el eje si coincide con la dirección medida, en cualquiera de sus sentidos.
    agreement = dot(x, forward)
    if abs(agreement) >= math.cos(math.radians(25)):
        x = unit(tuple(a + math.copysign(1, agreement) * b for a, b in zip(forward, x)))
    else:
        x = forward
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    return x, y, z


def yaw_gain(angle, side):
    signed = angle if side == 'left' else -angle
    if not 72 <= signed <= 120:
        raise ValueError('El giro medido no coincide con 90° en el sentido elegido. Repite el cuarto de vuelta.')
    return 90 / signed


def corrected_imu(imu, calibration):
    axes = calibration['axes']
    accel, gyro = imu_vectors(imu)
    gyro = tuple(value - bias for value, bias in zip(gyro, calibration['gyro_bias_deg_s']))
    ax, ay, az = (dot(axis, accel) for axis in axes)
    attitude = math.degrees(math.atan2(ay, az)), math.degrees(math.atan2(-ax, math.hypot(ay, az)))
    return attitude, tuple(dot(axis, gyro) for axis in axes)


def main():
    import tkinter as tk
    from tkinter import ttk

    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from PIL import Image, ImageTk
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    root = tk.Tk()
    root.title('Eltronico · Calibrar IMU')
    frame = ttk.Frame(root, padding=18)
    frame.grid()
    heading = ttk.Label(frame, font=('TkDefaultFont', 15, 'bold'))
    heading.grid(row=0, columnspan=2, sticky='w')
    instructions = ttk.Label(frame, wraplength=560)
    instructions.grid(row=1, columnspan=2, sticky='w', pady=(5, 10))
    media = Path(get_package_share_directory('eltronico_gemelo')) / 'media'
    images = []
    for filename in ('robot_nov.jpeg', 'montaje_interior_rpy.jpeg'):
        with Image.open(media / filename) as photo:
            photo.thumbnail((310, 225))
            images.append(ImageTk.PhotoImage(photo))
    picture = ttk.Label(frame)
    picture.grid(row=2, column=0)
    diagram = tk.Canvas(frame, width=260, height=225, background='white', highlightthickness=0)
    diagram.grid(row=2, column=1)
    side = tk.StringVar(value='left')
    sides = ttk.Frame(frame)
    sides.grid(row=3, columnspan=2, pady=5)
    status = ttk.Label(frame, wraplength=560)
    status.grid(row=5, columnspan=2, sticky='w', pady=(7, 0))

    rclpy.init()
    node = rclpy.create_node('calibrar_imu_gemelo')
    samples = []
    level = None
    axes = None
    step = 0
    yaw_angle = 0.0
    yaw_stamp = None
    yaw_gap = False
    yaw_rates = deque(maxlen=5)
    finished = False
    capturing = False

    def draw():
        diagram.delete('all')
        if step == 3:
            diagram.create_text(130, 23, text='Visto desde arriba')
            diagram.create_rectangle(106, 55, 154, 145, fill='#26394b', outline='')
            diagram.create_text(130, 67, text='MORRO', fill='white')
            direction = -1 if side.get() == 'left' else 1
            diagram.create_line(130, 46, 130 + direction * 53, 56, 130 + direction * 78, 105,
                                smooth=True, width=5, fill='#126e52', arrow=tk.LAST)
            diagram.create_text(130, 192, text='Cuarto de vuelta sobre el suelo')
            return
        diagram.create_text(130, 23, text='Vista lateral · morro a la izquierda' if step == 2
                            else 'Visto desde atrás, mirando hacia el morro')
        diagram.create_line(20, 173, 240, 173, fill='#787878', width=2)
        diagram.create_text(130, 191, text='SUELO')
        left_y, right_y = 120, 120
        if step in (1, 2):
            if step == 2 or side.get() == 'left':
                left_y = 65
                diagram.create_line(36, 152, 49, 83, fill='#126e52', width=5, arrow=tk.LAST)
            else:
                right_y = 65
                diagram.create_line(224, 152, 211, 83, fill='#126e52', width=5, arrow=tk.LAST)
        diagram.create_line(65, left_y, 195, right_y, fill='#26394b', width=20, capstyle=tk.ROUND)
        labels = ('Morro', 'Parte trasera') if step == 2 else ('Izquierda', 'Derecha')
        for x, y, label in ((65, left_y, labels[0]), (195, right_y, labels[1])):
            diagram.create_line(x, y, x, y + 50, fill='#26394b', width=7)
            diagram.create_text(x, y - 19, text=label)

    side_buttons = [
        ttk.Radiobutton(sides, text=label, variable=side, value=value, command=draw)
        for label, value in (('Levantar izquierda', 'left'), ('Levantar derecha', 'right'))
    ]
    for button in side_buttons:
        button.pack(side='left', padx=8)

    def show_step():
        titles = (
            '1. Deja el robot quieto en el suelo',
            '2. Balanceo (roll)',
            '3. Cabeceo (pitch)',
            '4. Giro horizontal (yaw)',
        )
        descriptions = (
            'Coloca el robot en un suelo plano, con el chasis nivelado. Déjalo quieto y pulsa Capturar nivel.',
            'Elige qué lado levantar. Inclina solo ese lado unos 30° según la flecha y mantén el chasis quieto.',
            'Devuelve el chasis al suelo. Levanta solo el morro unos 30° como indica la flecha y mantén el chasis quieto.',
            'Devuelve el robot al suelo y marca la dirección del morro. Pulsa Iniciar giro, gíralo 90° en el sentido elegido y pulsa Guardar. La orientación final será yaw 0°.',
        )
        heading.configure(text=titles[step])
        instructions.configure(text=descriptions[step])
        picture.configure(image=images[int(step in (1, 2))])
        if step in (1, 3):
            for button, label in zip(side_buttons, ('izquierda', 'derecha')):
                button.configure(text=f'{"Girar a la" if step == 3 else "Levantar"} {label}')
            sides.grid()
        else:
            sides.grid_remove()
        capture_button.configure(text=('Capturar nivel', 'Capturar balanceo', 'Capturar cabeceo', 'Iniciar giro')[step])
        draw()

    def finish_capture():
        nonlocal capturing, level, finished, axes, step
        capturing = False
        for button in (capture_button, *side_buttons):
            button.state(['!disabled'])
        try:
            if step < 3:
                accel, gyro = stable_capture(samples)
                if step == 0:
                    level = accel, gyro
                elif step == 1:
                    axes = mounting_rotation(level[0], accel, side.get())
                else:
                    axes = align_pitch(axes, accel)
                step += 1
                show_step()
                status.configure(text='Referencia registrada.')
                return
            capture_button.configure(text='Iniciar giro')
            if yaw_gap or yaw_stamp is None or time.monotonic() - yaw_stamp > 0.25:
                raise ValueError('La IMU dejó de enviar datos durante el giro. Repite el giro completo.')
            gain = yaw_gain(yaw_angle, side.get())
            path = config_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as handle:
                json.dump({'axes': axes, 'gyro_bias_deg_s': level[1],
                           'yaw_gain': gain}, handle, indent=2)
                handle.write('\n')
            os.replace(handle.name, path)
            status.configure(text=f'Calibración guardada en {path}')
            capture_button.configure(text='Cerrar')
            finished = True
        except (ValueError, OSError) as exc:
            status.configure(text=str(exc))

    def start_capture():
        nonlocal capturing, yaw_angle, yaw_stamp, yaw_gap
        if finished:
            root.destroy()
            return
        if step == 3 and capturing:
            finish_capture()
            return
        samples.clear()
        capturing = True
        if step == 3:
            yaw_angle, yaw_stamp, yaw_gap = 0.0, None, False
            yaw_rates.clear()
            for button in side_buttons:
                button.state(['disabled'])
            capture_button.configure(text='Guardar y fijar yaw 0°')
            status.configure(text='Gira 90° siguiendo la flecha y pulsa Guardar.')
            return
        for button in (capture_button, *side_buttons):
            button.state(['disabled'])
        status.configure(text='Mantén el robot quieto durante 3,5 segundos…')
        root.after(3500, finish_capture)

    capture_button = ttk.Button(frame, text='Capturar nivel', command=start_capture)
    capture_button.grid(row=4, columnspan=2, pady=(8, 0))

    def on_state(msg):
        nonlocal yaw_angle, yaw_stamp, yaw_gap
        if not capturing:
            return
        try:
            imu = json.loads(msg.data)['imu']
            if imu['valid']:
                accel, gyro = imu_vectors(imu)
                if step < 3:
                    samples.append((accel, gyro))
                    return
                now = time.monotonic()
                if dot(unit(accel), axes[2]) < math.cos(math.radians(15)):
                    yaw_gap = True
                    status.configure(text='Mantén el chasis en el suelo, nivelado durante el giro.')
                    return
                corrected = tuple(v - bias for v, bias in zip(gyro, level[1]))
                yaw_rates.append(dot(axes[2], corrected))
                rate = statistics.median(yaw_rates)
                if yaw_stamp is not None:
                    elapsed = now - yaw_stamp
                    if elapsed > 0.25:
                        yaw_gap = True
                    elif abs(rate) >= 1.0:
                        yaw_angle += rate * elapsed
                yaw_stamp = now
        except (KeyError, ValueError, TypeError):
            return

    node.create_subscription(String, '/robot/state', on_state, qos_profile_sensor_data)

    def tick():
        if not rclpy.ok():
            root.destroy()
            return
        rclpy.spin_once(node, timeout_sec=0)
        root.after(10, tick)

    show_step()
    root.after(0, tick)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
