<img width="1918" height="951" alt="image" src="https://github.com/user-attachments/assets/74a26ab8-01dd-4f4a-8991-9d1501146cb7" />


# Bandit × Ontos Sense

Capability-state evaluation and Sense-informed motion control
for Bandit's MuJoCo simulation.

## Overview

This experiment integrates the Ontos Sense Python SDK with
Bandit's existing 24-actuator ONNX wave controller.

Sense evaluates simulated telemetry against configured
capability requirements. In a separate controller experiment,
the resulting capability state influences motion execution.

The existing ONNX policy is unchanged.

## Implemented Tests

### 1. Initial-state evaluation

Script: `bandit_sense.py`

The standalone Bandit MJCF was loaded into MuJoCo.
Sense evaluated numerical state validity and configured
joint limits.

Recorded result:
- Total MuJoCo joints: 25
- Limited joints checked: 24
- Initial capability: AVAILABLE
- Injected observation: UNAVAILABLE

### 2. Live wave monitoring

Script: `scripts/test_bandit_wave_sense.py`

Bandit's pretrained ONNX wave ran with a read-only
Sense observer.

Recorded result:
- 248 Sense evaluations
- 248 AVAILABLE
- 0 joint-limit violations

The controller did not react to capability status in this test.

### 3. Synthetic fault and recovery

Script: `scripts/test_bandit_wave_sense_fault.py`

A synthetic 0.05 rad joint-limit violation was injected
into Sense observations from 1.5 to 2.0 seconds.

Recorded result:
- 248 evaluations
- 223 AVAILABLE
- 25 UNAVAILABLE
- AVAILABLE -> UNAVAILABLE -> AVAILABLE

The robot controller remained unchanged.

### 4. Sense-informed wave hold

Script: `scripts/test_bandit_wave_sense_hold.py`

The synthetic fault interval was extended to
1.5–2.5 seconds.

The experimental controller holds arm and waist targets
when Sense reports UNAVAILABLE and blends back to the
running ONNX policy over 0.6 seconds after restoration.

Recorded result:
- 248 evaluations
- 198 AVAILABLE
- 50 UNAVAILABLE
- HOLD at approximately 1.5 seconds
- RESUMING at approximately 2.5 seconds
- WAVE at approximately 3.1 seconds

The pose hold was also observed in the MuJoCo viewer.
<img width="1044" height="596" alt="image" src="https://github.com/user-attachments/assets/7cfd9767-1833-43f1-9363-e7ce82ae9854" />

## Requirements

Python 3.12 was used for this integration.

Install:
- MuJoCo
- NumPy
- ONNX Runtime
- Ontos Sense SDK

Ontos Sense source:
https://github.com/OntosRobotics/Sense

Install Sense from a local checkout:

    python -m pip install -e path/to/Sense

Install the remaining dependencies:

    python -m pip install mujoco numpy onnxruntime

## Running the Experiments

Run commands from the repository root.

Initial-state evaluation:

    python examples/ontos_sense/bandit_sense.py

Live wave monitoring:

    python examples/ontos_sense/scripts/test_bandit_wave_sense.py

Synthetic fault and recovery:

    python examples/ontos_sense/scripts/test_bandit_wave_sense_fault.py

Sense-informed hold:

    python examples/ontos_sense/scripts/test_bandit_wave_sense_hold.py

Use a Python environment with the dependencies installed.

Each wave test opens the MuJoCo viewer.

## Results

Recorded JSON outputs are available in `results/`:

- `baseline.json`
- `live-wave.json`
- `fault-recovery.json`
- `sense-informed-hold.json`

These are recorded experimental results, not synthesized
or expected outputs.

## Technical Scope and Limitations

The motion is a supported-base gesture experiment.
The floating base is kinematically pinned.

The fault is a synthetic telemetry override supplied
to Sense. No simulated mechanical failure occurs.

Sense evaluates the configured `simulation.joints_valid`
capability. This is not a general measure of skill
correctness, dynamic balance, or physical robot safety.

In the final experiment, an experimental controller
responds to Sense's capability state using a joint-space
pose hold and smooth target blending.

This is not a certified safe-stop or autonomous
mechanical fault-recovery system.

## Credits

BANDIT:
https://github.com/banditteam

Ontos Sense:
https://github.com/OntosRobotics/Sense

The ONNX wave policy remains the existing RoboParty/RP1
pretrained policy used by Bandit's reference controller.

See the main repository for policy provenance and
broader robot simulation documentation.


## Repository organization

Core Bandit motion controllers remain in
`bandit_motion/scripts/`.

Ontos Sense-specific experiments are maintained separately
in `examples/ontos_sense/scripts/`.

These experiments reuse Bandit's existing robot model and
pretrained ONNX wave assets without modifying the original
wave or walking controllers.
