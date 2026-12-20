"""Recibe pulsaciones del mando Android y pasa scancodes al lector IR de ROS 2."""
import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
import secrets

import rclpy
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

from eltronico_ir.configuracion import cargar_mapeo


class Puente(HTTPServer):
    def __init__(self, address, publisher, scancodes, token):
        self.publisher = publisher
        self.scancodes = scancodes
        self.authorization = f"Bearer {token}".encode("ascii")
        super().__init__(address, Pulsacion)

    def get_request(self):
        client, address = super().get_request()
        client.settimeout(2)
        return client, address


class Pulsacion(BaseHTTPRequestHandler):
    def autorizado(self):
        authorization = self.headers.get("Authorization", "").encode("latin-1")
        if secrets.compare_digest(authorization, self.server.authorization):
            return True
        self.send_error(401)
        return False

    def responder(self, status):
        self.send_response(status)
        self.end_headers()

    def do_GET(self):
        if self.path != "/estado":
            self.send_error(404)
        elif self.autorizado():
            self.responder(204 if self.server.publisher.get_subscription_count() else 503)

    def do_POST(self):
        if self.path != "/pulsar":
            self.send_error(404)
            return
        if not self.autorizado():
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if not 1 <= length <= 32:
            self.send_error(400)
            return
        scancode = self.server.scancodes.get(self.rfile.read(length))
        if scancode is None:
            self.send_error(400)
            return
        if self.server.publisher.get_subscription_count() == 0:
            self.send_error(503)
            return
        self.server.publisher.publish(String(data=scancode))
        self.responder(204)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--mapeo", type=Path)
    parser.add_argument("--codigo", type=Path,
                        default=Path.home() / ".config/eltronico/codigo_mando_wifi")
    args = parser.parse_args()
    mapeo = args.mapeo or Path(get_package_share_directory("eltronico_ir")) / "config/mapeo_mando.txt"
    direccion, botones = cargar_mapeo(mapeo)
    scancodes = {boton.id.encode("ascii"): f"0x{((direccion or 0) << 8) | comando:04x}"
                 for comando, boton in botones.items()}
    args.codigo.parent.mkdir(parents=True, exist_ok=True)
    try:
        # El umask del proceso restringe el fichero desde su creación.
        with args.codigo.open("x", encoding="ascii") as output:
            output.write(secrets.token_urlsafe(12) + "\n")
    except FileExistsError:
        pass
    token = args.codigo.read_text(encoding="ascii").strip()
    if not 6 <= len(token) <= 128 or not all(c.isalnum() or c in "-_" for c in token):
        parser.error(f"Código inválido en {args.codigo}")
    rclpy.init(args=[])
    node = rclpy.create_node("puente_mando_wifi")
    try:
        publisher = node.create_publisher(String, "/ir/simular", 10)
        with Puente((args.bind, args.port), publisher, scancodes, token) as server:
            print(f"Puente en {args.bind}:{server.server_port} · código en {args.codigo}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    import os
    os.umask(0o077)
    main()
