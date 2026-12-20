import configparser
"""Integración ROS 2 del servidor y la TUI, sin abrir hardware."""
import sys
import time

import rclpy
from std_msgs.msg import Empty, Float64

from eltronico_common import servos_ros2 as ros


def test_microservo_y_watchdog_por_topics(monkeypatch, tmp_path):
    monkeypatch.setattr(sys, 'argv', ['servidor', '--simulate', '--config', str(tmp_path/'servos.ini')])
    args = ros.app.parse_args()
    rclpy.init()
    servidor = ros.DeviceNode(args)
    cliente = rclpy.create_node('prueba_tui')
    remoto = ros.RemoteControl(cliente, args)
    micro = ros.RemoteMicroServo(cliente, remoto)
    ejecutor = rclpy.executors.SingleThreadedExecutor()
    ejecutor.add_node(servidor)
    ejecutor.add_node(cliente)

    def esperar(condicion, timeout=3):
        fin = time.monotonic() + timeout
        while time.monotonic() < fin:
            remoto.last_ui = time.monotonic()
            ejecutor.spin_once(timeout_sec=.02)
            if condicion():
                return
        assert condicion()

    try:
        esperar(lambda: remoto.received > 0 and micro.publisher.get_subscription_count() > 0)
        assert not servidor.microservo.active
        esperar(lambda: servidor.ctrl.last_ui > servidor.ctrl.last_command)
        micro.command(105)
        esperar(lambda: micro.active and micro.angle == 105)
        assert 90 < servidor.microservo.angle < 105
        micro.publisher.publish(Float64(data=float('nan')))
        micro.publisher.publish(Float64(data=181.0))
        for _ in range(10):
            ejecutor.spin_once(timeout_sec=.02)
        esperar(lambda: servidor.microservo.angle == 105)
        micro.stop()
        esperar(lambda: not servidor.microservo.active)
        assert servidor.microservo_target is None
        micro.command(90)
        esperar(lambda: servidor.microservo.active)
        assert servidor.microservo.angle > 90
        # Sin heartbeat, el watchdog desactiva PCA4.
        remoto.last_ui = time.monotonic() - 10
        fin = time.monotonic() + 1
        while time.monotonic() < fin:
            ejecutor.spin_once(timeout_sec=.02)
        assert not servidor.microservo.active
        assert servidor.microservo_target is None
        assert servidor.microservo.angle > 90
        assert not servidor.ctrl.armed
        # No se guardan neutros automáticamente; solo el último ángulo del microservo.
        guardado = configparser.ConfigParser()
        guardado.read(args.config)
        assert not guardado.has_section('neutral')
        assert guardado.getfloat('microservo', 'channel_4') > 90
    finally:
        servidor.close()
        ejecutor.shutdown()
        servidor.destroy_node()
        cliente.destroy_node()
        rclpy.shutdown()


def test_microservo_recuerda_el_ultimo_angulo_y_arranca_desde_el(tmp_path, monkeypatch):
    """Tras reiniciar el servidor, la rampa parte del último ángulo y no de 90°."""
    import configparser
    from types import SimpleNamespace
    from eltronico_common import servos_ros2 as ros
    path = tmp_path / 'servos.ini'
    nodo = SimpleNamespace(args=SimpleNamespace(config=path), microservo=SimpleNamespace(angle=37.5),
                           microservo_saved=None, get_logger=lambda: SimpleNamespace(warn=print))
    ros.DeviceNode.save_microservo_angle(nodo)
    cfg = configparser.ConfigParser()
    cfg.read(path)
    assert cfg.getfloat('microservo', 'channel_4') == 37.5
    assert ros.DeviceNode.load_microservo_angle(nodo) == 37.5
    path.write_text('[microservo]\nchannel_4 = 400\n')
    assert ros.DeviceNode.load_microservo_angle(nodo) is None


def test_ir_mode_7_requires_remote_zero_and_stops_on_play_or_lost_tab(monkeypatch, tmp_path):
    import json
    from pathlib import Path
    from std_msgs.msg import String

    config = tmp_path / 'servos.ini'
    config.write_text('[orientation]\n' + ''.join(f'channel_{i} = 1,1\n' for i in range(4)))
    position = Path(__file__).resolve().parents[1] / 'config' / 'posicion.yaml'
    monkeypatch.setattr(sys, 'argv', ['servidor', '--simulate', '--ir-zero', '--config', str(config),
                                    '--walk-real-config', str(position), '--walk-real',
                                    '--neutral', '1500', '1500', '1500', '1500'])
    args = ros.app.parse_args()
    rclpy.init()
    servidor = ros.DeviceNode(args)
    cliente = rclpy.create_node('prueba_ir')
    remoto = ros.RemoteControl(cliente, args)
    ir = cliente.create_publisher(String, '/ir/evento', 10)
    ejecutor = rclpy.executors.SingleThreadedExecutor()
    for node in (servidor, cliente):
        ejecutor.add_node(node)

    def esperar(condicion, timeout=3):
        fin = time.monotonic() + timeout
        while not condicion() and time.monotonic() < fin:
            remoto.last_ui = time.monotonic()
            ejecutor.spin_once(timeout_sec=.02)
        assert condicion(), (servidor.ctrl.message, list(servidor.ir_trace))

    def pulsar(boton, accion, repeticion=False):
        ir.publish(String(data=json.dumps(dict(boton=boton, reconocido=True, repeticion=repeticion))))
        esperar(lambda: servidor.ir_trace and servidor.ir_trace[-1] == f'{boton} | {accion}')

    try:
        remoto.ir_visible = remoto.walk_visible = True
        esperar(lambda: servidor.last_ir_heartbeat > 0 and servidor.last_walk_heartbeat > 0
                and ir.get_subscription_count() > 0)
        remoto.send('leg_zero', action='save')
        esperar(lambda: servidor.leg_zero.reference_confirmed)
        remoto.send('ir_toggle')
        esperar(lambda: servidor.ir_enabled)
        pulsar('BTN_PLAY', 'falta 0 o 1')
        assert not servidor.ctrl.armed
        remoto.send('ir_confirm')
        esperar(lambda: servidor.ir_trace[-1].startswith('INTRO'))
        assert not servidor.ctrl.armed
        pulsar('BTN_0', 'repetición ignorada', repeticion=True)
        assert not servidor.ir_ready
        pulsar('BTN_0', '0 recibido: modo 7 LIFECYCLE (subida)')
        esperar(lambda: servidor.ir_ready)
        assert not servidor.ctrl.armed             # --ir-zero no inicia el retorno a cero
        pulsar('BTN_PLAY', 'modo 7 LIFECYCLE (subida) iniciado')
        assert servidor.ctrl.armed
        assert servidor.walk.mode == 'climb_n'
        pulsar('BTN_PLAY', 'parada')
        assert not servidor.ctrl.armed
        assert not servidor.ir_ready
        # 19/12: 1 + PLAY lanza el modo 8 de ANDAR (recto hasta 30 cm + giro 90); PLAY en marcha lo para.
        pulsar('BTN_1', '1 recibido: modo 8 ANDAR (recto hasta 30 cm + giro 90)')
        pulsar('BTN_PLAY', 'modo 8 ANDAR (recto hasta 30 cm + giro 90) iniciado')
        assert servidor.ctrl.armed and servidor.leg_zero.button == 'WHEEL'
        assert servidor.leg_zero.wheel.mode == 'aprox_giro90'
        pulsar('BTN_PLAY', 'parada')
        assert not servidor.ctrl.armed and servidor.leg_zero.wheel.phase is None
        pulsar('BTN_0', '0 recibido: modo 7 LIFECYCLE (subida)')
        remoto.send('ir_confirm')
        esperar(lambda: servidor.ctrl.armed)
        remoto.ir_visible = remoto.walk_visible = False
        esperar(lambda: not servidor.ir_enabled and not servidor.ctrl.armed)
    finally:
        servidor.close()
        ejecutor.shutdown()
        servidor.destroy_node()
        cliente.destroy_node()
        rclpy.shutdown()


def test_a_second_server_refuses_to_start():
    """19/12: lanzar examen.launch.py con otro servidor en marcha reinicializaba la PCA (tirón en los motores)."""
    import pytest
    import threading
    from std_msgs.msg import String
    rclpy.init()
    first = rclpy.create_node('eltronico_devices')
    try:
        ros.refuse_second_server(wait_s=1.0)          # nombre visto pero sin publicar (recién cerrado): arranca
        publisher = first.create_publisher(String, '/robot/state', 10)
        stop = threading.Event()

        def publish():
            while not stop.is_set():
                publisher.publish(String(data='{}'))
                time.sleep(.05)
        thread = threading.Thread(target=publish, daemon=True)
        thread.start()
        try:
            with pytest.raises(SystemExit, match='Ya hay un servidor'):
                ros.refuse_second_server(wait_s=3.0)  # vivo de verdad: no arranca
        finally:
            stop.set()
            thread.join()
    finally:
        first.destroy_node()
        rclpy.shutdown()


def test_disk_writes_do_not_block_the_server_loop():
    """20/12: guardar el ángulo de la retráctil (fsync en la SD) atascaba el servidor y paraba la subida."""
    import time as _time
    from eltronico_common.servos_ros2 import DiskWriter, write_later
    from types import SimpleNamespace
    done = []
    owner = SimpleNamespace(disk=DiskWriter())
    start = _time.monotonic()
    write_later(owner, lambda: (_time.sleep(.5), done.append(1)))
    assert _time.monotonic() - start < .05 and not done
    owner.disk.flush()
    assert done == [1]


def test_a_timer_error_stops_the_motors_and_keeps_the_server_alive():
    """20/12: un Errno 5 en un temporizador mataba el servidor y la PCA seguía con el último pulso."""
    from types import SimpleNamespace
    from eltronico_common.servos_ros2 import DeviceNode
    stops, logged = [], []
    node = SimpleNamespace(
        stop=lambda message: stops.append(message), log_failure=logged.append,
        get_logger=lambda: SimpleNamespace(error=lambda *_: None),
        ctrl=SimpleNamespace(lock=__import__('threading').RLock(), speeds=[.5] * 4, armed=True))

    def broken():
        raise OSError(5, 'Input/output error')
    DeviceNode.guarded(node, broken)()                               # no propaga el error
    assert stops and 'error interno' in stops[0] and logged and 'traza' in logged[0]


def test_microservo_retries_an_i2c_error():
    from types import SimpleNamespace
    from eltronico_common.servos_tui import MicroServoControl
    calls = []

    class Flaky:
        @property
        def angle(self):
            return None

        @angle.setter
        def angle(self, value):
            calls.append(value)
            if len(calls) < 3:
                raise OSError(5, 'Input/output error')
    micro = MicroServoControl(SimpleNamespace(simulate=True, args=None))
    micro.servo = Flaky()
    micro.command(120)
    assert micro.angle == 120 and micro.active and calls == [120, 120, 120]
