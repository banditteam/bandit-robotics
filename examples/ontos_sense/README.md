<img width="1908" height="825" alt="image" src="https://github.com/user-attachments/assets/2ff9a21f-8ede-487e-b2dd-cfda258494cd" />

# Bandit × Ontos Sense

**Capability-state monitoring and Sense-informed motion control for Bandit's MuJoCo simulation.**

## Overview

Bandit is an open-source, community-built humanoid designed to develop a growing library of community-contributed robotic skills.

As that library expands, executing a skill requires more than having a trained motion policy. The robot also needs a way to evaluate whether the capabilities required for execution are currently available.

This experiment explores that direction using [Ontos Sense](https://github.com/OntosRobotics/Sense).

We integrated the Ontos Sense Python SDK with Bandit's existing MuJoCo simulation and pretrained ONNX wave controller to:

- Evaluate capability availability from simulated telemetry.
- Monitor capability states during motion execution.
- Detect deliberately injected telemetry faults.
- Trigger a controller-level motion hold when a monitored capability becomes unavailable.
- Smoothly resume motion when valid telemetry returns.

The original ONNX wave policy and Bandit's core motion controllers remain unchanged.

## Experiments

### 1. Initial-State Capability Evaluation

**Script:** `bandit_sense.py`

Loads Bandit's MJCF model into MuJoCo and evaluates state validity and configured joint limits using Ontos Sense.

**Recorded results:**

| Measurement | Result |
|---|---|
| Total MuJoCo joints | 25 |
| Limited joints checked | 24 |
| Initial capability state | AVAILABLE |
| Injected fault capability state | UNAVAILABLE |

This establishes the basic capability-evaluation integration without executing a motion policy.

### 2. Live Wave Monitoring

**Script:** `scripts/test_bandit_wave_sense.py`

Runs Bandit's pretrained ONNX wave controller while a read-only Sense observer evaluates simulated joint-state telemetry.

**Recorded results:**

| Measurement | Result |
|---|---|
| Sense evaluations | 248 |
| AVAILABLE | 248 |
| UNAVAILABLE | 0 |
| Maximum joint-limit violation | 0.0 rad |

The wave controller is not influenced by Sense in this experiment.

### 3. Synthetic Fault Detection and Recovery

**Script:** `scripts/test_bandit_wave_sense_fault.py`

Introduces a synthetic 0.05 rad joint-limit violation into the telemetry supplied to Sense between 1.5 and 2.0 seconds.

**Recorded results:**

| Measurement | Result |
|---|---|
| Sense evaluations | 248 |
| AVAILABLE | 223 |
| UNAVAILABLE | 25 |
| Fault interval | 0.5 seconds |

Capability-state transitions:

```text
AVAILABLE → UNAVAILABLE → AVAILABLE
```

The injected fault affects only the telemetry observed by Sense. The MuJoCo model and wave controller are not physically disturbed or modified.

### 4. Sense-Informed Motion Hold

**Script:** `scripts/test_bandit_wave_sense_hold.py`

Extends the synthetic telemetry fault interval to 1.5–2.5 seconds and connects Sense's evaluated capability state to an experimental motion-control response.

When the capability becomes `UNAVAILABLE`, the controller holds Bandit's upper-body joint targets. When Sense reports `AVAILABLE` again, the controller smoothly blends back into the running ONNX policy over 0.6 seconds.

**Recorded results:**

| Measurement | Result |
|---|---|
| Sense evaluations | 248 |
| AVAILABLE | 198 |
| UNAVAILABLE | 50 |
| Motion hold | ~1.5s |
| Motion resumption begins | ~2.5s |
| Return to wave control | ~3.1s |

The pose hold and resumption were observed in the MuJoCo viewer.
<img width="1047" height="607" alt="image" src="https://github.com/user-attachments/assets/f612b5de-6108-4497-bc20-5f087bddf0da" />


### 5. Live MuJoCo Status Overlay

**Scripts:**

- `scripts/test_bandit_wave_sense_overlay.py`
- `scripts/sense_hud.py`

Extends the Sense-informed hold experiment with a live visual status panel inside MuJoCo.

The overlay displays both the evaluated Sense capability state and the motion controller's current behavior.

| Sense state | Controller mode | Behavior |
|---|---|---|
| AVAILABLE | WAVE | Execute pretrained ONNX wave |
| UNAVAILABLE | HOLD | Hold upper-body joint targets |
| AVAILABLE | RESUMING | Blend back into the wave policy |
| AVAILABLE | WAVE | Continue normal motion |

The overlay makes the relationship between capability availability and controller behavior directly visible during simulation.

The overlay was verified locally. Its operation uses the same synthetic fault-injection experiment as the hold controller; it is not an additional hardware or physical fault test.

## Requirements

The integration was developed and tested using Python 3.12.

Python dependencies:

- MuJoCo
- NumPy
- ONNX Runtime
- Ontos Sense SDK
- Pillow (for the live visualization overlay)

**Ontos Sense:** https://github.com/OntosRobotics/Sense

Install Ontos Sense from a local checkout:

```bash
python -m pip install -e path/to/Sense
```

Install the additional Python packages:

```bash
python -m pip install mujoco numpy onnxruntime Pillow
```

The experiment also requires Bandit's MJCF model and the existing pretrained ONNX wave assets included in the robotics repository.

## Running the Experiments

Run the following commands from the root of `bandit-robotics/` using a Python environment with the required dependencies installed.

**Initial-state capability evaluation**

```bash
python examples/ontos_sense/bandit_sense.py
```

**Live wave monitoring**

```bash
python examples/ontos_sense/scripts/test_bandit_wave_sense.py
```

**Synthetic fault detection**

```bash
python examples/ontos_sense/scripts/test_bandit_wave_sense_fault.py
```

**Sense-informed motion hold**

```bash
python examples/ontos_sense/scripts/test_bandit_wave_sense_hold.py
```

**Sense-informed motion hold with live overlay (recommended)**

```bash
python examples/ontos_sense/scripts/test_bandit_wave_sense_overlay.py
```

The wave experiments launch the MuJoCo viewer.

## Recorded Results

The `results/` directory contains JSON reports from the initial verified experiments.

| File | Description |
|---|---|
| `baseline.json` | Initial-state capability evaluation |
| `live-wave.json` | Read-only monitoring during the wave |
| `fault-recovery.json` | Synthetic telemetry fault detection |
| `sense-informed-hold.json` | Capability-driven motion hold experiment |

These files contain recorded experimental outputs, not synthetic example reports. Synthetic fault values are explicitly identified within the relevant experiments.
<img width="1908" height="825" alt="image" src="https://github.com/user-attachments/assets/1f23e785-4c45-4e47-a3a1-c992ad07abf7" />

## Technical Scope and Limitations

This integration demonstrates capability-state monitoring and controller responses within a controlled MuJoCo simulation.

Important limitations:

- **Pinned base:** The robot's floating base is kinematically fixed. The experiment does not demonstrate autonomous balance or unsupported standing.
- **Synthetic telemetry fault:** The injected violation changes the observation supplied to Sense, not the robot's physical state or joint configuration.
- **Limited capability scope:** Sense evaluates the configured `simulation.joints_valid` capability. It does not independently verify wave accuracy, dynamic stability, or general skill readiness.
- **Controller-level hold:** The experimental controller responds to `UNAVAILABLE` by holding selected joint-position targets through its existing PD control loop. This is not a verified safe-stop mechanism.
- **Restoration:** Resuming motion demonstrates a response to restored valid telemetry, not autonomous diagnosis or repair of a mechanical failure.
- **Simulation only:** No physical robot safety or hardware fault-recovery claims are established.

## Future Work

This integration provides a foundation for extending capability-state monitoring across Bandit's expanding skill library.

Potential directions include:

- Capability checks before skill execution.
- Monitoring additional requirements beyond joint-limit validity.
- Associating community-contributed skills with explicit execution requirements.
- Connecting capability states to higher-level task scheduling and recovery logic.
- Testing the approach on physical hardware with appropriate safety validation.

## Credits

**Bandit** — Open-source community-built humanoid project  
https://github.com/banditteam

**Ontos Sense** — Capability evaluation framework  
https://github.com/OntosRobotics/Sense

The ONNX wave controller uses the existing RoboParty/RP1 pretrained policy integrated into Bandit's robotics stack.

See the main repository for robot description files, motion policies, and additional simulation experiments.
