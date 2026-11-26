# r6_test - r6 lift policy runner for the LanderPi
- `r6_run.py`: runs the r6 lift policy on the LanderPi arm. SHADOW mode by default (computes and logs, sends nothing); `--live` moves the arm (arm only, never wheels).
- `r6_run.py` imports `policy_node` (included), `j1rule_real` (`StabilityGuard`, included), `servo_check` (robot-side, NOT included) and `rclpy` / `tf2_ros`.
- `policy_node.py`: obs layout, TCP offset, object features, and the ROS 2 policy node. `j1rule_real.py`: the same stability guard used in training (pure python).
- Model weights `r6_actor.npz` / `r6_policy.onnx` are NOT included.
