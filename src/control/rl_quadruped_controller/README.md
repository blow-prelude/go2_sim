# rl_quadruped_controller

ROS 2 `ros2_control` controller for quadruped RL locomotion, migrated from
`legbot_3D_Nav` and adapted to ROS 2 Humble.

- Policy backends: TorchScript (`torch::jit`) and ONNX Runtime.
- Policy contract for the default `moe_cts_77k`: 45 observations × 10 history
  frames (term-major) → `[1,450]` input, `[1,12]` action output; 200 Hz control
  with `decimation: 4` gives 50 Hz inference.
- FSM: passive, fixed down, fixed stand, RL.
- Inputs: `control_input_msgs/msg/Inputs` on `/control_input`
  (`1` passive, `2` down/stand, `3` RL).
- Outputs (via `ros2_control`): joint `position/velocity/effort/kp/kd` commands
  and `position/velocity/effort` states, plus IMU and optional foot-force
  sensor states.

The Go2 simulation integration (Gazebo Classic) is in `bringup` and
`go2_gazebo_hardware`; see `docs/devel/2026-12-11-强化学习运动控制迁移.md`.

## Policy contract checks

```bash
ros2 run rl_quadruped_controller onnx_policy_contract_check \
  "$(ros2 pkg prefix --share go2_description)/config/moe_cts_77k"

ros2 run rl_quadruped_controller policy_contract_check \
  "$(ros2 pkg prefix --share go2_description)/config/<torchscript_model>"
```

The ONNX check expects `PASS: ONNX Runtime float32 [1,450] -> [1,12],
200/4=50 Hz contract`.

## Configuration

The active Go2 controller configuration is
`go2_description/config/ros_control/rl_controller.yaml`. Keep the `joints`
order aligned with the policy (`FL, FR, RL, RR`) and keep the controller
`update_rate` equal to `controller_manager.update_rate`.
