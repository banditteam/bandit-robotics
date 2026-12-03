# Contributing

Start by running `python tests/check_package.py` and `python examples/run_bandit.py`.

Expressive contributions: new scripted poses/behaviors, clearly marked as supported-base demos rather than balance controllers.

Physics contributions: contact tests and free-body simulations, with assumptions documented.

Locomotion contributions: observation/action mapping, actuator compatibility, and validated standing/walking policies. No locomotion support is claimed in v0.1.

Design contributions: use `blender/README.md`; retain original editable project and provide optimized exports separately.

Do not commit personal computer paths, secrets, generated caches, or unlicensed third-party assets.

### Potential Policy Contributions

- New expressive actions and reference motion trajectories.
- Improved wave, dance, and gesture policies.
- More stable velocity-conditioned walking.
- Turning, lateral locomotion, and gait transitions.
- Autonomous balancing and fall recovery.
- Policy observation and action-space improvements.
- Alternative feedback controllers and actuator models.
- Reinforcement learning and imitation learning experiments.
- Policy evaluation and simulation-to-hardware research.

Contributors are encouraged to document policy inputs, outputs, joint ordering, runtime requirements, training assumptions, and simulation results.

## Contribute New Behaviors

Want to give Bandit a new personality?

Create a gesture, animation, reaction, motion policy, or movement sequence using the existing simulation tools.

Possible contributions include:

- Greeting and waving variations.
- Celebrations, dancing, and expressive reactions.
- New ONNX-based expressive policies.
- Head and tail movements for robot variants with suitable joints and actuators.
- Improved joint control and motion timing.
- New physics experiments.
- Interactive or sensor-driven behaviors.

Test your contribution locally, document how it works, and submit a pull request.

As the platform evolves, we aim to introduce reusable control interfaces, portable motion formats, and community motion-authoring tools to make new capabilities easier to create, validate, and share.

## Build Your Own Controllers

Developers can use the standalone robot description, MuJoCo simulation, and existing controller implementations to explore different approaches to motion control.

The repository currently includes two complementary approaches.

**Reference motion controller**

The standalone Python example demonstrates:

- Inverse kinematics to calculate arm poses from wrist-position targets.
- Joint-space feedback control to track target positions.
- Actuator-driven simulation with joint dynamics, gravity, and contacts.
- Smooth pose transitions for coordinated expressive motion.

**Policy-driven controllers**

The physical wave and walking implementations demonstrate:

- ONNX policy inference using robot observations.
- Policy outputs converted into joint-position targets.
- PD control for tracking those targets through MuJoCo actuators.
- Joint and actuator mapping validation.
- Different observation structures for expressive motion and locomotion.
- Simulation diagnostics for assessing policy behavior.

These controllers are reference implementations, not restrictions on what contributors can build.

Our longer-term goal is to support reusable controller interfaces across different robot configurations, physics environments, and eventually physical hardware.
