#!/usr/bin/env python3
"""
arm_pose.py - send a LanderPi arm pose through Hiwonder's servo_controller topic (works on sim and real robot).

  python3 arm_pose.py 500 600 300 300 500            # servos 1-5 in pulses (0-1000, 500 = centre)
  python3 arm_pose.py 500 600 300 300 500 --grip 500 # also servo 10 (gripper: 150 open ... 600 closed in sim)
  python3 arm_pose.py home                           # all 500 (arm straight up), gripper open (150)
  python3 arm_pose.py boot                           # the real robot's home/boot pose 500 730 130 100 500, gripper open
  python3 arm_pose.py ... --t 2.0                    # move duration in seconds (default 1.5)
Needs: source ~/hiwonder_msgs_ws/install/setup.bash
"""
import sys, time
import rclpy
from servo_controller_msgs.msg import ServosPosition, ServoPosition

args = sys.argv[1:]
dur, grip = 1.5, None
if "--t" in args:
    i = args.index("--t"); dur = float(args[i + 1]); del args[i:i + 2]
if "--grip" in args:
    i = args.index("--grip"); grip = float(args[i + 1]); del args[i:i + 2]
if args == ["home"]:
    pulses, grip = [500] * 5, 150.0 if grip is None else grip
elif args == ["boot"]:
    pulses, grip = [500, 730, 130, 100, 500], 150.0 if grip is None else grip
elif len(args) == 5:
    pulses = [float(a) for a in args]
else:
    sys.exit(__doc__)

rclpy.init()
n = rclpy.create_node("arm_pose")
pub = n.create_publisher(ServosPosition, "/servo_controller", 1)
t0 = time.time()                                 # wait until the servo driver is connected (on the real robot
while pub.get_subscription_count() == 0 and time.time() - t0 < 10.0:   # discovery can take > 1 s; a message sent
    rclpy.spin_once(n, timeout_sec=0.1)                                 # before that is silently lost)
if pub.get_subscription_count() == 0:
    sys.exit("no subscriber on /servo_controller after 10 s - nothing sent")
time.sleep(0.5)
m = ServosPosition(); m.duration = dur; m.position_unit = "pulse"
m.position = [ServoPosition(id=i + 1, position=float(p)) for i, p in enumerate(pulses)]
if grip is not None:
    m.position.append(ServoPosition(id=10, position=float(grip)))
pub.publish(m); time.sleep(0.3)
print("sent", [int(p) for p in pulses], "grip", grip, "over %.1f s" % dur)
n.destroy_node(); rclpy.shutdown()
