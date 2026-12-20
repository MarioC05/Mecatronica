"""Exportación local y captura de telemetría ROS 2 de solo lectura."""
import argparse
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from .geometry import Model
from .tracking import Calibration, Tracker


def find_urdf():
    for parent in (Path.cwd(), *Path.cwd().parents):
        for relative in ('src/eltronico', 'control/eltronico_ws/src/eltronico'):
            candidate = parent / relative / 'urdf/eltronico.urdf'
            if candidate.is_file():
                return candidate
    try:
        return Path(get_package_share_directory('eltronico')) / 'urdf/eltronico.urdf'
    except PackageNotFoundError:
        return None


class Observation:
    def __init__(self, model):
        self.model = model
        self.pose = self.transforms = self.current = self.swept = None
        self.samples = 0

    def update(self, pose):
        self.pose = pose
        self.transforms = self.model.link_transforms(pose)
        self.current = self.model.bounds(self.transforms)
        self.swept = self.current if self.swept is None else self.swept.union(self.current)
        self.samples += 1

    def summary(self, status):
        return {
            'marco': 'base',
            'estado': status,
            'posturas_evaluadas': self.samples,
            'articulaciones_deg': {name: math.degrees(angle) for name, angle in (self.pose or {}).items()},
            'envolvente': self.current.as_dict() if self.current else None,
            'envolvente_observada': self.swept.as_dict() if self.swept else None,
        }

    def export(self, directory, status):
        directory.mkdir(parents=True, exist_ok=True)
        if self.samples:
            self.model.export(directory, self.transforms, self.current, self.swept)
        report = self.summary(status)
        (directory / 'estado.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
        return report


def capture(args, model, calibration, observation):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray

    from .rviz_cubo import cube_markers
    tracker = Tracker(calibration)
    registro = None
    if args.registro:
        from .cubo import Registro
        registro = Registro(args.registro, args.urdf_path, model=model, origen=f'gemelo --live {args.topic}')
    rclpy.init()
    node = rclpy.create_node('eltronico_gemelo')
    joints = node.create_publisher(JointState, '/digital_twin/joint_states', 10)
    envelope = node.create_publisher(String, '/digital_twin/envelope', 10)
    markers = node.create_publisher(MarkerArray, '/digital_twin/markers', 10)
    latest_pose = None
    published_sample = None

    def receive(message):
        nonlocal latest_pose
        try:
            latest_pose = tracker.update(json.loads(message.data), time.monotonic())
        except (ValueError, KeyError, TypeError) as exc:
            latest_pose = None
            node.get_logger().warn(f'Telemetría inválida: {exc}', throttle_duration_sec=2.0)

    def publish():
        nonlocal published_sample
        if tracker.last is not None and time.monotonic() - tracker.last > tracker.MAX_GAP:
            tracker.lose_reference()
        if latest_pose is not None and not tracker.lost and tracker.last != published_sample:
            observation.update(latest_pose)
            published_sample = tracker.last
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            positions = {**latest_pose, 'caster_left_roll': 0.0, 'caster_right_roll': 0.0}
            msg.name = list(positions)
            msg.position = list(positions.values())
            joints.publish(msg)
            cube, _, _ = cube_markers(observation.current.low, observation.current.high,
                                      observation.swept.low, observation.swept.high, msg.header.stamp)
            markers.publish(MarkerArray(markers=cube))
            if registro is not None:
                registro.postura(time.monotonic() - started,
                                 {name: math.degrees(value) for name, value in latest_pose.items()},
                                 estado=tracker.status)
        envelope.publish(String(data=json.dumps(observation.summary(tracker.status), ensure_ascii=False)))

    node.create_subscription(String, args.topic, receive, 10)
    node.create_timer(.1, publish)
    started = time.monotonic()
    try:
        while rclpy.ok() and (args.seconds == 0 or time.monotonic() - started < args.seconds):
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if registro is not None:
            registro.cerrar(estado=tracker.status)
        node.destroy_node()
        rclpy.try_shutdown()
    return tracker.status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, help='URDF con las mallas CAD del paquete eltronico')
    parser.add_argument('--calibracion', type=Path, help='JSON de referencia, signos y extremos PCA4')
    parser.add_argument('--output', type=Path, required=True, help='Directorio nuevo para STL y estado.json')
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--motor-angles', type=float, nargs=4, metavar=('PCA0', 'PCA1', 'PCA2', 'PCA3'),
                      help='Desplazamientos en grados del eje motor desde la referencia')
    mode.add_argument('--live', action='store_true', help='Captura ROS desde la postura de referencia')
    parser.add_argument('--front-servo', type=float, help='Ángulo ordenado a PCA4 para captura manual')
    parser.add_argument('--topic', default='/robot/state', help='Topic de telemetría JSON')
    parser.add_argument('--seconds', type=float, default=10, help='Duración de captura; 0 hasta Ctrl+C')
    parser.add_argument('--registro', type=Path,
                        help='En --live, registro JSONL verificable con verificar_cubo (cubo de 250 mm)')
    args = parser.parse_args()
    urdf = args.urdf or find_urdf()
    args.urdf_path = urdf
    if urdf is None or not urdf.is_file():
        parser.error('No se encuentra el URDF. Indícalo con --urdf.')
    if args.output.exists() and (not args.output.is_dir() or any(args.output.iterdir())):
        parser.error('Elige un directorio de salida vacío para evitar mezclar capturas.')
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('--seconds debe ser un número no negativo.')
    if args.front_servo is not None and (args.live or not 0 <= args.front_servo <= 180):
        parser.error('--front-servo solo es válido en modo manual y entre 0 y 180 grados.')
    if args.motor_angles and not all(math.isfinite(angle) for angle in args.motor_angles):
        parser.error('Los ángulos de motor deben ser finitos.')
    try:
        path = args.calibracion or Path(get_package_share_directory('eltronico_twin')) / 'config/referencia.json'
        model = Model(urdf)
        calibration = Calibration(model, json.loads(path.read_text()))
        observation = Observation(model)
        if args.live:
            status = capture(args, model, calibration, observation)
        else:
            observation.update(calibration.pose(dict(enumerate(args.motor_angles)), args.front_servo))
            status = 'Postura manual calculada a partir de la referencia configurada.'
        report = observation.export(args.output, status)
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(2, f'Error: {exc}\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if observation.samples else 1


if __name__ == '__main__':
    raise SystemExit(main())
