import json, subprocess
for k in range(3):
    out = subprocess.run(['timeout', '6', 'ros2', 'topic', 'echo', '--once', '--full-length', '--field', 'data', '/robot/state'], capture_output=True, text=True).stdout
    s = out[out.find('{'):out.rfind('}') + 1]
    try:
        d = json.loads(s)
    except Exception as e:
        print('no json', e); continue
    lz = d.get('leg_zero') or {}
    w = d.get('walk_real') or d.get('walk') or {}
    print('armado', d.get('armed'), '|', d.get('message', '')[:200])
    for x in d.get('servos', []):
        print(f"  PCA{x['channel']}: cmd {x.get('command'):+.2f} pwm {x.get('pwm_calculated_us'):.0f} ang {x.get('angle_relative_deg')} rpm {x.get('rpm')}")
    t = w.get('targets') if isinstance(w, dict) else None
    print('  consignas', t, '| keys', list(d.keys())[:30])
