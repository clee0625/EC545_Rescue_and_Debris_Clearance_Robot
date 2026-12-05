#!/usr/bin/env python3
"""stream_test.py (CJ 2026-11-25) - does STREAMING servo commands freeze the Pi? (Live r6 runs froze the whole Pi three times at the
moment the 33-per-second command stream started; shadow runs, which only read, did not.)
It holds the arm WHERE IT IS: reads servos 1-5 + 10 in one request (as r6_run.py does) and re-sends the pose MEASURED at the start to
servos 1-5 at --rate (33) per second for --secs (15). Nothing should move (the elbow may settle a few pulses). The gripper is not commanded.
  python3 -u stream_test.py              # read + send (what a live run does, without motion)
  python3 -u stream_test.py --no-read    # send only
  python3 -u stream_test.py --no-send    # read only (what a shadow run does)
Run it at the boot pose, arm clear. Ctrl+C stops it; the arm keeps holding.
"""
import argparse, os, sys, time
import rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition

sys.path.insert(0, os.path.expanduser("~/ec545/real_demo/robot_home"))
from servo_check import Reader  # noqa: E402

IDS = [1, 2, 3, 4, 5, 10]


def read_all(node, R):
    """one request for all 6 servos, position only (never voltage / torque). -> 6 pulses or None"""
    cmds = []
    for i in IDS:
        c = R.cmd_cls(); c.id, c.get_position, c.get_temperature = int(i), 1, 0
        cmds.append(c)
    req = R.srv.Request(); req.cmd = cmds
    f = R.cli.call_async(req)
    rclpy.spin_until_future_complete(node, f, timeout_sec=0.5)
    r = f.result() if f.done() else None
    if r is None or not getattr(r, "state", None):
        return None
    out = []
    for st in r.state[:6]:
        try:
            out.append(float(st.position[0]) if len(st.position) else None)
        except TypeError:
            out.append(None)
    return out if len(out) == 6 and all(v is not None for v in out) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=33.0)
    ap.add_argument("--secs", type=float, default=15.0)
    ap.add_argument("--no-read", action="store_true")
    ap.add_argument("--no-send", action="store_true")
    a = ap.parse_args()
    if not 1.0 <= a.rate <= 50.0 or not 1.0 <= a.secs <= 60.0:
        sys.exit("--rate 1..50 per second, --secs 1..60")
    rclpy.init()
    node = rclpy.create_node("stream_test")
    R = Reader(node, False)
    pub = node.create_publisher(ServosPosition, "/servo_controller", 1)
    time.sleep(1.0)
    p = None
    for _ in range(10):
        p = read_all(node, R)
        if p is not None:
            break
        time.sleep(0.1)
    if p is None:
        sys.exit("servo read failed (nothing was sent)")
    hold = [float(v) for v in p[:5]]
    print(f"holding the measured pose {[round(v) for v in hold]} | read {'off' if a.no_read else 'on'} | send {'off' if a.no_send else 'on'} "
          f"| {a.rate:.0f} per second for {a.secs:.0f} s", flush=True)
    t0, n, miss = time.time(), 0, 0
    try:
        while time.time() - t0 < a.secs:
            ts = time.time()
            q = None
            if not a.no_read:
                q = read_all(node, R)
                miss += q is None
            if not a.no_send:
                m = ServosPosition(); m.duration, m.position_unit = 0.08, "pulse"
                m.position = [ServoPosition(id=i + 1, position=v) for i, v in enumerate(hold)]
                pub.publish(m)
            n += 1
            if n % int(a.rate) == 0:
                print(f"t={time.time() - t0:5.1f} s  steps {n}  rate {n / (time.time() - t0):.1f}/s  missed reads {miss}"
                      + (f"  measured {[round(v) for v in q]}" if q else ""), flush=True)
            dt = time.time() - ts
            if dt < 1.0 / a.rate:
                time.sleep(1.0 / a.rate - dt)
    except KeyboardInterrupt:
        print("Ctrl+C")
    print(f"done: {n} steps in {time.time() - t0:.1f} s, missed reads {miss}", flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
