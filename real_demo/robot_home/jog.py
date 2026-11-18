#!/usr/bin/env python3
"""
jog.py - LanderPi: jog the ARM in small steps, save poses, replay them. It NEVER publishes to the wheels.

Put it next to servo_check.py (it reuses that file's read-back).   python3 ~/jog.py

Commands (type at the prompt):
  r                 read every servo: commanded vs real position, temperature
  <id> <delta>      jog one servo by delta pulses, e.g.  3 10   or   2 -15     (|delta| <= 30)
  grip <value>      gripper to an absolute value, 200..700 (asks first)
  save <name>       save the arm's current COMMANDED pose (servos 1-5) under a name
  go <name>         move the arm (servos 1-5, not the gripper) to a saved pose, slowly (asks first). 'home' is built in
  poses             list saved poses
  ok                continue after a stop-rule warning
  q                 quit (the arm keeps holding where it is)

Directions measured on this robot (2026-11-16), HIGHER pulse = :
  1 base turns left | 2 shoulder up | 3 elbow up | 4 wrist up | 5 wrist rotates clockwise | 10 gripper closes

How it works: the script keeps its own list of commanded positions, starting from where the servos really are, so
nothing jumps at start. Jogs add to the commanded value. The elbow (servo 3) sits below its command under load; the
saved pose is the COMMAND that put the gripper where you wanted it, so that sag is already included.
Stop rules: a servo hotter than 40 C, or more than 20 pulses from its command, locks further moves until you type ok.
NOT previewed in sim (the sim arm is not matched to the real arm yet) - that is why steps are small and slow.
"""
import json
import os
import sys
import time

import rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from servo_check import Reader  # noqa: E402

ARM, GRIP = [1, 2, 3, 4, 5], 10
LIMITS = {1: (21, 979), 2: (125, 875), 3: (0, 1000), 4: (42, 958), 5: (0, 1000), 10: (200, 700)}
HOME = {1: 500, 2: 730, 3: 130, 4: 100, 5: 500}        # the pose init_pose sends at boot
MAX_JOG = 30          # pulses per jog
SPEED = 40.0          # pulses per second for 'go' and 'grip' (about 10 deg/s)
TEMP_STOP = 40.0      # deg C
SHORT_STOP = 20.0     # pulses between command and real position
POSE_FILE = os.path.join(HERE, "poses.json")


def send(pub, targets, dur):
    m = ServosPosition()
    m.duration, m.position_unit = float(dur), "pulse"
    m.position = [ServoPosition(id=int(i), position=float(p)) for i, p in targets.items()]
    pub.publish(m)


def report(rd, cmd, ids):
    """Print commanded vs real for ids; return True if a stop rule is broken."""
    bad = False
    for i in ids:
        pos, temp = rd.read(i)
        if pos is None:
            print(f"   servo {i:2d}: command {cmd[i]:4.0f}  real  ---  (no reply)")
            bad = True
            continue
        gap = pos - cmd[i]
        flag = ""
        if abs(gap) > SHORT_STOP:
            flag += "  !! far from command"
        if temp is not None and temp > TEMP_STOP:
            flag += "  !! hot"
        print(f"   servo {i:2d}: command {cmd[i]:4.0f}  real {pos:4.0f}  ({gap:+.0f})  {temp} C{flag}")
        bad = bad or bool(flag)
    return bad


def main():
    rclpy.init()
    n = rclpy.create_node("jog")
    rd = Reader(n, False)
    pub = n.create_publisher(ServosPosition, "/servo_controller", 1)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 10.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        sys.exit("no subscriber on /servo_controller - nothing sent")

    cmd = {}
    for i in ARM + [GRIP]:
        pos, _ = rd.read(i)
        if pos is None:
            sys.exit(f"servo {i} gave no position - nothing sent")
        cmd[i] = float(round(pos))
    poses = {}
    if os.path.exists(POSE_FILE):
        with open(POSE_FILE) as f:
            poses = json.load(f)
    print("jog ready. Commanded positions start at the real ones. Type r to read, q to quit.")
    report(rd, cmd, ARM + [GRIP])
    locked = False

    try:
        while True:
            w = input("jog> ").strip().lower().split()
            if not w:
                continue
            if w[0] == "q":
                break
            if w[0] == "r":
                report(rd, cmd, ARM + [GRIP])
                continue
            if w[0] == "ok":
                locked = False
                print("   unlocked")
                continue
            if w[0] == "poses":
                print("   home", HOME)
                for k, v in poses.items():
                    print("  ", k, v)
                continue
            if w[0] == "save" and len(w) == 2:
                if w[1] == "home":
                    print("   'home' is built in - pick another name")
                    continue
                poses[w[1]] = {str(i): cmd[i] for i in ARM}
                with open(POSE_FILE, "w") as f:
                    json.dump(poses, f, indent=1)
                print(f"   saved {w[1]}: {poses[w[1]]}")
                continue
            if locked:
                print("   locked by a stop rule: check the arm, then type ok (or r to read, q to quit)")
                continue

            if w[0] == "go" and len(w) == 2:
                if w[1] != "home" and w[1] not in poses:
                    print("   no such pose - type poses")
                    continue
                tgt = dict(HOME) if w[1] == "home" else {int(k): float(v) for k, v in poses[w[1]].items()}
                far = max(abs(tgt[i] - cmd[i]) for i in ARM)
                dur = max(2.0, far / SPEED)
                print("   changes: " + ", ".join(f"{i}: {cmd[i]:.0f}->{tgt[i]:.0f}" for i in ARM if tgt[i] != cmd[i]))
                if input(f"   move the arm to '{w[1]}' over {dur:.1f} s? [y = yes] ").strip().lower() != "y":
                    continue
                send(pub, tgt, dur)
                time.sleep(dur + 0.7)
                cmd.update(tgt)
                locked = report(rd, cmd, ARM)
            elif w[0] == "grip" and len(w) == 2:
                try:
                    v = float(w[1])
                except ValueError:
                    print("   grip <value>")
                    continue
                lo, hi = LIMITS[GRIP]
                if not lo <= v <= hi:
                    print(f"   gripper value must be {lo}..{hi}")
                    continue
                dur = max(1.0, abs(v - cmd[GRIP]) / SPEED)
                if input(f"   gripper {cmd[GRIP]:.0f} -> {v:.0f} over {dur:.1f} s? [y = yes] ").strip().lower() != "y":
                    continue
                send(pub, {GRIP: v}, dur)
                time.sleep(dur + 0.7)
                cmd[GRIP] = v
                locked = report(rd, cmd, [GRIP])
            elif len(w) == 2:
                try:
                    i, d = int(w[0]), int(w[1])
                except ValueError:
                    print("   not understood - see the list at the top of the file")
                    continue
                if i not in LIMITS or d == 0 or abs(d) > MAX_JOG:
                    print(f"   id must be one of {ARM + [GRIP]}, delta between -{MAX_JOG} and {MAX_JOG}")
                    continue
                lo, hi = LIMITS[i]
                v = cmd[i] + d
                if not lo <= v <= hi:
                    print(f"   {v:.0f} is outside {lo}..{hi} for servo {i}")
                    continue
                send(pub, {i: v}, 1.0)
                time.sleep(1.7)
                cmd[i] = v
                locked = report(rd, cmd, [i])
            else:
                print("   not understood - see the list at the top of the file")
            if locked:
                print("   !! STOP RULE: look at the arm before going on. Type ok to continue.")
    except (KeyboardInterrupt, EOFError):
        print("\nstopped - no further moves")
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
