"""Modo examen: el robot funciona solo con el mando IR, sin TUI (19/12/2026).

Hace lo que haría la TUI abierta en la pestaña IR:
  - publica los latidos (/robot/heartbeat/set, /robot/walk_heartbeat, /robot/ir_heartbeat) para que el
    servidor no pare los motores ni desactive el IR;
  - activa el modo IR en cuanto el servidor responde;
  - si el servidor arranca con el cero guardado sin confirmar, lo recupera (R) con el robot quieto;
  - apunta en ~/.config/eltronico/examen.log los mensajes del servidor y los botones del mando.

Botones (siempre botón + PLAY; PLAY con algo en marcha para), definidos en servos_ros2.IR_PROGRAMS:
  0 subir (LIFECYCLE 7) · 1 esquivar (ANDAR 8) · 2 andar (ANDAR 4) · 3 solo pose inicial (140° / -5°).

    ros2 run eltronico_common examen
"""
from datetime import datetime
from pathlib import Path
import re
import time
from types import SimpleNamespace

IR_RETRY_S = 2.0
RECOVER_RETRY_S = 5.0
STATE_STALE_S = .5


def decide(state, now, memory):
    """Órdenes [(op, datos)] a mandar al servidor según su estado. `memory` guarda los últimos intentos."""
    orders = []
    if not state:
        return orders
    zero = state.get('cero_ir') or {}
    if (not zero.get('configured') and zero.get('saved_zero') and zero.get('preview_zero')
            and not state.get('armed') and now - memory.get('recover_at', -1e9) >= RECOVER_RETRY_S):
        memory['recover_at'] = now
        orders.append(('leg_zero', {'action': 'recover'}))
    ir = state.get('ir') or {}
    if not ir.get('enabled') and now - memory.get('ir_at', -1e9) >= IR_RETRY_S:
        memory['ir_at'] = now
        orders.append(('ir_toggle', {}))
    return orders


def news(state, memory):
    """Líneas nuevas para el log: cambios de mensaje y botones del mando."""
    lines = []
    message = state.get('message')
    shape = re.sub(r'[-+]?\d+(?:[.,]\d+)?', '#', message or '')   # sin números: «faltan 47°» = «faltan 33°»
    if message and shape != memory.get('message'):
        memory['message'] = shape
        lines.append(f'servidor: {message}')
    trace = list((state.get('ir') or {}).get('trace') or [])
    seen = memory.get('trace', [])
    if trace != seen:
        start = 0
        for k in range(min(len(seen), len(trace)), 0, -1):    # solape entre la traza vieja y la nueva
            if seen[-k:] == trace[:k]:
                start = k
                break
        lines += [f'mando: {event}' for event in trace[start:]]
        memory['trace'] = trace
    return lines


def main(argv=None):
    import rclpy
    from rclpy.node import Node
    from .servos_ros2 import RemoteControl

    rclpy.init(args=argv)
    node = Node('eltronico_examen')
    args = SimpleNamespace(channels=[0, 1, 2, 3], walk_real=True, uncalibrated_channels=[])
    remote = RemoteControl(node, args)
    remote.walk_visible = remote.ir_visible = True      # como la pestaña IR abierta
    log_path = Path.home() / '.config/eltronico/examen.log'
    log_path.parent.mkdir(parents=True, exist_ok=True)
    memory = {}

    def log(line):
        stamp = datetime.now().isoformat(timespec='seconds')
        node.get_logger().info(line)
        with log_path.open('a') as handle:
            handle.write(f'{stamp} {line}\n')

    def tick():
        now = time.monotonic()
        remote.last_ui = now                              # latidos de la «TUI»
        if now - remote.received > STATE_STALE_S:
            return
        for line in news(remote.state, memory):
            log(line)
        for op, data in decide(remote.state, now, memory):
            log(f'examen: {op} {data or ""}'.rstrip())
            remote.send(op, **data)

    log('examen: arrancado (0 subir, 1 esquivar, 2 andar, 3 pose inicial; botón + PLAY)')
    node.create_timer(.1, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        remote.stop('Modo examen cerrado.')
        time.sleep(.1)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
