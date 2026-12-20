"""Registra /robot/state (solo cambios relevantes, con fecha) para diagnosticar paradas de LIFECYCLE."""
import json, sys, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

OUT = sys.argv[1] if len(sys.argv) > 1 else '/home/ros/ros2_ws/diag_estado.log'


class Rec(Node):
    def __init__(self):
        super().__init__('diag_registro')
        self.last = None
        self.f = open(OUT, 'a', buffering=1)
        self.create_subscription(String, '/robot/state', self.cb, 50)

    def cb(self, msg):
        d = json.loads(msg.data)
        w = d.get('walk_real') or {}
        m = d.get('microservo') or {}
        servos = d.get('servos') or []
        fb = ' '.join(f"{s['channel']}:{'%.0f' % s['angle_deg'] if s.get('angle_deg') is not None else 'NA'}"
                      f"/{'%.3f' % s['feedback_age_s'] if s.get('feedback_age_s') is not None else 'NA'}"
                      f"/{'%+.2f' % s['command'] if s.get('command') is not None else 'NA'}" for s in servos)
        key = (d.get('message'), d.get('fault'), d.get('armed'), w.get('phase'), w.get('detail'),
               m.get('active'), round(m.get('angle') or 0), (d.get('led') or {}).get('rgb') and tuple(d['led']['rgb']))
        stale = any((s.get('feedback_age_s') or 9) > .1 for s in servos)
        if key != self.last or stale or w.get('active'):
            self.f.write(f"{time.strftime('%H:%M:%S')}.{int(time.time() * 1000) % 1000:03d} armed={d.get('armed')} "
                         f"fase={w.get('phase')} det={w.get('detail')!r} micro={m} msg={d.get('message')!r} "
                         f"fault={d.get('fault')!r} fb={fb}\n")
            self.last = key


rclpy.init()
rclpy.spin(Rec())
