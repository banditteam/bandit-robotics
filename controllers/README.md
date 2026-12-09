# Bandit Control Modes

Bandit supports multiple control approaches for expressive movement, physics simulation, and locomotion.

- **Expressive Control (Available):** Scripted joint targets, inverse kinematics, and PD motor control for gestures and coordinated movements. Uses temporary base support and MuJoCo joint dynamics. See `bandit_tools/bandit_final_mujoco_wave.py`.
- **ONNX Wave Policy (Available):** Pretrained 24-DOF motion policy using reference trajectories, robot-state observations, and PD control to perform coordinated waving. The floating base is temporarily supported; autonomous balance is not required. See `bandit_motion/scripts/test_bandit_wave_stable.py`.
- **ONNX Locomotion (Experimental):** Pretrained velocity-conditioned walking policy running in MuJoCo with a free-floating base. Supports forward, lateral, and turning commands. Autonomous balance and robust locomotion remain under development. See `bandit_motion/scripts/test_bandit_walk_v2.py`.
- **Custom Controllers (Open for Contributions):** Develop new joint controllers, expressive behaviors, motion policies, balancing strategies, and physics-based experiments.

## Getting Started

For installation instructions, dependencies, and validated simulation commands, see the [Bandit Robotics README](../README.md).
