"""Telemetría y selección de rutinas existentes de Eltronico por ROS 2."""
import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import os
import re
from pathlib import Path
import secrets
import threading
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64, String


class Telemetria(HTTPServer):
    def __init__(self, address, token, publisher, microservo):
        self.token = f"Bearer {token}".encode("ascii")
        self.last = (0.0, {})
        self.publisher = publisher
        self.microservo = microservo
        super().__init__(address, Estado)

    def get_request(self):
        client, address = super().get_request()
        client.settimeout(2)
        return client, address

    def recibir(self, message):
        try:
            state = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if isinstance(state, dict) and isinstance(state.get("servos"), list):
            if len(message.data.encode("utf-8")) <= 65000:
                self.last = (time.monotonic(), state)

    def publish(self, **data):
        self.publisher.publish(String(data=json.dumps(data, ensure_ascii=False)))


class Estado(BaseHTTPRequestHandler):
    CALIBRATION = {"cal_guardar": "save", "cal_volver": "return",
                   "cal_recuperar": "recover"}
    JOG = re.compile(r"cal_jog_([0-3])([+-])(05|08|15)")
    SECTOR = re.compile(r"cal_sector_([0-3])([+-])")
    AVOID = re.compile(r"avoid_([0-9]|1[0-9]|20)")
    FRONT = re.compile(r"pca4_([0-9]|[1-9][0-9]|1[0-7][0-9]|180)")
    WHEEL_MODES = {"andar": "pasos_adelante", "obstaculo": "aprox_giro90"}

    def autorizado(self):
        auth = self.headers.get("Authorization", "").encode("latin-1")
        if secrets.compare_digest(auth, self.server.token):
            return True
        self.send_error(401)
        return False

    def responder(self, status, data):
        payload = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path != "/estado":
            self.send_error(404)
            return
        if not self.autorizado():
            return
        stamp, state = self.server.last
        if not state or time.monotonic() - stamp > 1:
            self.send_error(503)
            return
        self.responder(200, {
            **state,
            "controls_ready": self.server.publisher.get_subscription_count() > 0,
            "retract_ready": self.server.microservo.get_subscription_count() > 0,
        })

    def do_POST(self):
        if self.path != "/modo":
            self.send_error(404)
            return
        if not self.autorizado():
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if not 1 <= length <= 16:
            self.send_error(400)
            return
        command = self.rfile.read(length).decode("ascii", "replace")
        jog = self.JOG.fullmatch(command)
        sector = self.SECTOR.fullmatch(command)
        avoid = self.AVOID.fullmatch(command)
        front = self.FRONT.fullmatch(command)
        if command not in (*self.WHEEL_MODES, *self.CALIBRATION, "subir", "siguiente", "parar", "pose") and not (jog or sector or avoid or front):
            self.send_error(400)
            return
        if not self.server.publisher.get_subscription_count():
            self.responder(503, {"message": "El servidor ROS 2 no está disponible."})
            return
        if command == "parar":
            self.server.publish(op="stop", message="Parada solicitada desde la tablet.")
            self.responder(202, {"message": "Orden de parada enviada."})
            return
        stamp, state = self.server.last
        if not state or time.monotonic() - stamp > 1:
            self.responder(503, {"message": "Sin telemetría reciente de Eltronico."})
            return
        if front:
            if not self.can_adjust(state):
                self.responder(409, {"message": "Deja el robot en reposo antes de mover la retráctil."})
                return
            if not self.server.microservo.get_subscription_count() or not isinstance(state.get("microservo"), dict):
                self.responder(503, {"message": "El control de PCA4 no está disponible."})
                return
            angle = int(front[1])
            self.server.microservo.publish(Float64(data=float(angle)))
            self.responder(202, {"message": f"Objetivo PCA4 enviado: {angle}°."})
            return
        if avoid:
            self.set_avoid_cycles(int(avoid[1]), state)
            return
        if jog or sector or command in self.CALIBRATION:
            self.calibrate(command, jog, sector, state)
            return
        if command == "siguiente":
            if not (state.get("walk_real") or {}).get("waiting_next"):
                self.responder(409, {"message": "La rutina aún no está esperando el inicio de la subida."})
                return
            self.server.publish(op="walk_next")
        elif not self.can_start(state):
            self.responder(409, {"message": "Comprueba el cero y deja Eltronico en reposo antes de arrancar."})
            return
        elif command == "subir":
            # 20/12/2026 (noche, usuario): subida completa climb_n: aproximación andando, retráctil, avance a
            # pulsos (empuje / compensación) hasta <= 20 cm del ultrasonido y subida grabada.
            self.server.publish(op="walk_real", mode="climb_n")
        elif command == "pose":
            self.server.publish(op="wheel", action="pose_inicial")
        else:
            if command == "obstaculo" and not (state.get("distance") or {}).get("valid"):
                self.responder(409, {"message": "Obstáculo requiere una lectura válida del ultrasónico."})
                return
            if not self.select_wheel(self.WHEEL_MODES[command], state):
                self.responder(409, {"message": "ROS 2 no confirmó la selección del modo de andar."})
                return
            self.server.publish(op="wheel", action="walk")
        self.responder(202, {"message": "Orden enviada a ROS 2. Comprueba el estado operativo."})

    def set_avoid_cycles(self, value, state):
        if not self.can_adjust(state):
            self.responder(409, {"message": "Deja Eltronico en reposo para cambiar los ciclos."})
            return
        wheel = state.get("rueda") or {}
        if type(wheel.get("routine_advance")) is not int:
            self.responder(409, {"message": "El servidor no publica el ajuste de ciclos."})
            return
        if wheel["routine_advance"] != value:
            if wheel.get("mode") not in ("giro90", "aprox_giro90"):
                if not self.select_wheel("aprox_giro90", state, require_zero=False):
                    self.responder(409, {"message": "No se pudo seleccionar la configuración de Obstáculo."})
                    return
            _, current = self.server.last
            wheel = current.get("rueda") or {}
            if not self.can_adjust(current) or wheel.get("mode") not in ("giro90", "aprox_giro90"):
                self.responder(409, {"message": "El estado cambió antes de aplicar el ajuste."})
                return
            after = time.monotonic()
            self.server.publish(op="wheel", action="pass", delta=value - wheel["routine_advance"])
            while time.monotonic() - after < .60:
                time.sleep(.025)
                stamp, current = self.server.last
                if stamp > after and (current.get("rueda") or {}).get("routine_advance") == value:
                    break
            else:
                self.responder(409, {"message": "ROS 2 no confirmó el número de ciclos."})
                return
        self.responder(202, {"message": f"N ciclos avoid aplicado: {value}."})

    def calibrate(self, command, jog, sector, state):
        zero = state.get("cero_ir")
        if not isinstance(zero, dict):
            self.responder(409, {"message": "El servidor no tiene calibración de cuatro ejes."})
            return
        if (state.get("armed") or zero.get("moving") or state.get("fault")
                or (state.get("fallo") or {}).get("auto_pending")):
            self.responder(409, {"message": "Espera a que se paren las patas o pulsa Parar."})
            return
        if jog:
            channel, direction, percent = jog.groups()
            self.server.publish(op="leg_zero", action="jog", channel=int(channel),
                                speed=int(direction + percent) / 100)
        elif sector:
            if not zero.get("preview_zero"):
                self.responder(409, {"message": "Recupera primero la referencia guardada para ver los sectores."})
                return
            channel, direction = sector.groups()
            self.server.publish(op="leg_zero", action="sector_next" if direction == "+" else "sector_previous",
                                channel=int(channel))
        else:
            action = self.CALIBRATION[command]
            if ((action == "return" and not zero.get("configured"))
                    or (action == "recover" and not zero.get("saved_zero"))):
                self.responder(409, {"message": "No hay una referencia de cero disponible para esa acción."})
                return
            self.server.publish(op="leg_zero", action=action)
        self.responder(202, {"message": "Orden de calibración enviada. Revisa el estado del servidor."})

    @staticmethod
    def can_adjust(state):
        return (not state.get("armed") and not state.get("fault")
                and not (state.get("fallo") or {}).get("auto_pending")
                and not (state.get("cero_ir") or {}).get("moving"))

    @classmethod
    def can_start(cls, state):
        return cls.can_adjust(state) and (state.get("cero_ir") or {}).get("configured") is True

    def select_wheel(self, mode, state, require_zero=True):
        wheel = state.get("rueda")
        if not isinstance(wheel, dict):
            return False
        if wheel.get("mode") == mode:
            return True
        after = time.monotonic()
        self.server.publish(op="wheel", action="mode", mode=mode)
        while time.monotonic() - after < .60:
            time.sleep(.025)
            stamp, current = self.server.last
            if stamp > after and (current.get("rueda") or {}).get("mode") == mode:
                return (self.can_start if require_zero else self.can_adjust)(current)
        return False

    def log_request(self, code="-", size="-"):
        # Evita llenar el log con las consultas periódicas de la tablet.
        if code not in (200, 503):
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--codigo", type=Path,
                        default=Path.home() / ".config/eltronico/codigo_panel_wifi")
    args = parser.parse_args()
    args.codigo.parent.mkdir(parents=True, exist_ok=True)
    try:
        fd = os.open(args.codigo, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        with os.fdopen(fd, "w", encoding="ascii") as output:
            output.write(secrets.token_urlsafe(12) + "\n")
    except FileExistsError:
        pass
    token = args.codigo.read_text(encoding="ascii").strip()
    if not 6 <= len(token) <= 128 or not all(c.isalnum() or c in "-_" for c in token):
        parser.error(f"Código inválido en {args.codigo}")

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("panel_eltronico_telemetria")
    try:
        publisher = node.create_publisher(String, "/robot/set", 10)
        microservo = node.create_publisher(Float64, "/microservo/set", 10)
        with Telemetria((args.bind, args.port), token, publisher, microservo) as server:
            node.create_subscription(String, "/robot/state", server.recibir, 10)
            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(node)
            worker = threading.Thread(target=executor.spin, daemon=True)
            worker.start()
            print(f"Panel en {args.bind}:{server.server_port} · código en {args.codigo}", flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                executor.shutdown()
                worker.join()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
