"""Panel /eltronico_panel (ventana Tk): cambia entre gemelo digital y simulación, y arma o
para el robot real a través de /eltronico_posicion. Al pasar a simulación para el robot real."""
import json
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from eltronico_gemelo.modo_gemelo import MODE_QOS, MODE_TOPIC, SIMULATION, TWIN

COLORS = {TWIN: '#2e7d32', SIMULATION: '#1565c0'}
TITLES = {TWIN: 'GEMELO DIGITAL\nGazebo copia el robot real',
          SIMULATION: 'SIMULACIÓN\nGazebo sigue los deslizadores; el robot real no recibe nada'}


class PanelNode(Node):
    def __init__(self):
        super().__init__('eltronico_panel')
        prefix = self.declare_parameter('posicion_node', '/eltronico_posicion').value
        self.mode = TWIN
        self.armed = None
        self.message = ''
        self.mode_pub = self.create_publisher(String, MODE_TOPIC, MODE_QOS)
        self.arm_client = self.create_client(Trigger, prefix + '/arm')
        self.stop_client = self.create_client(Trigger, prefix + '/stop')
        self.create_subscription(String, '/robot/state', self.on_robot_state, 10)
        self.publish_mode()

    def publish_mode(self):
        self.mode_pub.publish(String(data=self.mode))
        self.get_logger().info(f'Modo: {self.mode}')

    def on_robot_state(self, msg):
        try:
            state = json.loads(msg.data)
            self.armed = bool(state['armed'])
            self.message = str(state.get('message') or '')
        except (ValueError, KeyError, TypeError):
            pass

    def call(self, client, done):
        """Llamada sin bloquear la ventana; done(texto) con el resultado."""
        if not client.service_is_ready():
            done(f'{client.srv_name} no disponible (¿posicion lanzado y mismo ROS_DOMAIN_ID?)')
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f: done(f.result().message if f.result() is not None else 'Sin respuesta'))


class Panel:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title('Eltronico: gemelo / simulación')
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.mode_label = tk.Label(self.root, font=('Sans', 13, 'bold'), fg='white',
                                   width=44, height=3)
        self.mode_label.pack(fill='x', padx=8, pady=(8, 4))
        self.toggle = tk.Button(self.root, font=('Sans', 12), command=self.on_toggle)
        self.toggle.pack(fill='x', padx=8, pady=4)
        row = tk.Frame(self.root)
        row.pack(fill='x', padx=8, pady=4)
        self.arm_button = tk.Button(row, text='Armar robot real', font=('Sans', 11),
                                    command=self.on_arm)
        self.arm_button.pack(side='left', expand=True, fill='x', padx=(0, 4))
        tk.Button(row, text='PARAR robot real', font=('Sans', 11, 'bold'), bg='#c62828',
                  fg='white', activebackground='#b71c1c', command=self.on_stop).pack(
            side='left', expand=True, fill='x', padx=(4, 0))
        self.armed_label = tk.Label(self.root, font=('Sans', 11), anchor='w')
        self.armed_label.pack(fill='x', padx=8)
        self.info = tk.Label(self.root, font=('Sans', 9), anchor='w', justify='left',
                             wraplength=420)
        self.info.pack(fill='x', padx=8, pady=(2, 8))
        self.root.bind('<space>', lambda _e: self.on_stop())
        self.refresh()
        self.root.after(50, self.spin)

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.refresh()
        self.root.after(50, self.spin)

    def refresh(self):
        mode = self.node.mode
        self.mode_label.config(text=TITLES[mode], bg=COLORS[mode])
        other = SIMULATION if mode == TWIN else TWIN
        self.toggle.config(text='Pasar a ' + ('SIMULACIÓN' if other == SIMULATION
                                              else 'GEMELO DIGITAL'))
        self.arm_button.config(state='normal' if mode == TWIN else 'disabled')
        armed = self.node.armed
        if armed is None:
            self.armed_label.config(text='Robot real: sin datos de /robot/state', fg='gray')
        else:
            self.armed_label.config(text='Robot real: ' + ('ARMADO' if armed else 'desarmado'),
                                    fg='#c62828' if armed else '#2e7d32')

    def show(self, text):
        # Las respuestas llegan desde rclpy: se pintan en el hilo de Tk.
        self.root.after(0, lambda: self.info.config(text=text))

    def on_toggle(self):
        if self.node.mode == TWIN:
            # El robot real no debe quedarse armado sin nadie que le mande.
            self.node.call(self.node.stop_client, lambda t: self.show('Parar: ' + t))
            self.node.mode = SIMULATION
        else:
            self.node.mode = TWIN
            self.show('Gemelo digital: los deslizadores vuelven a mandar al robot real '
                      'cuando lo armes (desde su posición actual).')
        self.node.publish_mode()
        self.refresh()

    def on_arm(self):
        self.node.call(self.node.arm_client, lambda t: self.show('Armar: ' + t))

    def on_stop(self):
        self.node.call(self.node.stop_client, lambda t: self.show('Parar: ' + t))

    def close(self):
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = PanelNode()
    try:
        Panel(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
