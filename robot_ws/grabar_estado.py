"""Graba /robot/state (ángulos, mando, rpm de PCA0-3 y mensaje) en /tmp/estado_motores.csv durante N s."""
import json, sys, time
import rclpy
from std_msgs.msg import String
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 900
rclpy.init()
node = rclpy.create_node('grabador_estado')
out = open('/tmp/estado_motores.csv', 'w', buffering=1)
out.write('t;armed;' + ';'.join(f'ang{c};cmd{c};rpm{c}' for c in range(4)) + ';msg\n')
t0 = time.time()
def cb(m):
    try:
        d = json.loads(m.data)
    except Exception:
        return
    s = {x['channel']: x for x in d.get('servos', [])}
    cols = []
    for c in range(4):
        x = s.get(c, {})
        a = x.get('angle_relative_deg')
        cols += [f'{a:.1f}' if a is not None else '', f"{x.get('command', 0):+.2f}", f"{x.get('rpm') or 0:.1f}"]
    msg = (d.get('message') or '').replace(';', ',')
    msg = msg.split(' | ', 1)[-1][:110]
    out.write(f'{time.time() - t0:.2f};{int(bool(d.get("armed")))};' + ';'.join(cols) + ';' + msg + '\n')
node.create_subscription(String, '/robot/state', cb, 50)
end = time.time() + DUR
while rclpy.ok() and time.time() < end:
    rclpy.spin_once(node, timeout_sec=.2)
