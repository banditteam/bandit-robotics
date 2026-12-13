import json
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import mujoco
import numpy as np
from sense_ai import SenseConfig


class SenseWaveObserver:
    """
    Read-only Ontos Sense observer for Bandit's wave.

    Does not modify actuator commands, policies,
    joint positions, or the robot controller.
    """

    def __init__(self, model, output_path):
        self.output_path = Path(output_path)
        self.samples = []
        self.transitions = []
        self.previous_status = None

        self.joints = []

        for jid in range(model.njnt):
            if not model.jnt_limited[jid]:
                continue

            if model.jnt_type[jid] not in (
                mujoco.mjtJoint.mjJNT_HINGE,
                mujoco.mjtJoint.mjJNT_SLIDE,
            ):
                continue

            self.joints.append({
                "id": jid,
                "name": mujoco.mj_id2name(
                    model, mujoco.mjtObj.mjOBJ_JOINT, jid
                ) or f"joint_{jid}",
                "qpos_address": int(model.jnt_qposadr[jid]),
                "lower": float(model.jnt_range[jid, 0]),
                "upper": float(model.jnt_range[jid, 1]),
            })

        self.config = SenseConfig.from_dict({
            "telemetry": {
                "schema": {
                    "strict": True,
                    "fields": [
                        {
                            "path": "simulation.state_finite",
                            "kind": "boolean",
                            "ttl_ms": 5000,
                        },
                        {
                            "path": "joints.max_limit_violation",
                            "kind": "number",
                            "minimum": 0,
                            "ttl_ms": 5000,
                        },
                    ],
                },
            },
            "capabilities": [
                {
                    "name": "simulation.joints_valid",
                    "version": "1.0.0",
                    "requires": [
                        {
                            "op": "equals",
                            "path": "simulation.state_finite",
                            "value": True,
                        },
                        {
                            "op": "lte",
                            "path": "joints.max_limit_violation",
                            "value": 0.001,
                        },
                    ],
                }
            ],
        })

        self.machine = self.config.build_machine(
            machine_ref="bandit-mujoco-wave"
        )

    def sample(self, model, data):
        finite = bool(
            np.isfinite(data.qpos).all()
            and np.isfinite(data.qvel).all()
        )

        violations = []
        max_violation = 0.0

        if finite:
            for joint in self.joints:
                position = float(
                    data.qpos[joint["qpos_address"]]
                )
                excess = max(
                    joint["lower"] - position,
                    position - joint["upper"],
                    0.0,
                )

                max_violation = max(max_violation, excess)

                if excess > 0:
                    violations.append({
                        "joint": joint["name"],
                        "excess": round(excess, 8),
                    })

        self.machine.observe(
            "simulation.state_finite",
            finite,
        )

        if finite:
            self.machine.observe(
                "joints.max_limit_violation",
                float(max_violation),
            )

        result = self.machine.evaluate(
            "simulation.joints_valid"
        )

        status = result.status.value
        timestamp = round(float(data.time), 4)

        sample = {
            "simulation_time": timestamp,
            "status": status,
            "state_finite": finite,
            "max_limit_violation": (
                round(max_violation, 8) if finite else None
            ),
            "violations": violations,
        }

        self.samples.append(sample)

        if status != self.previous_status:
            transition = {
                "simulation_time": timestamp,
                "from": self.previous_status,
                "to": status,
            }

            self.transitions.append(transition)

            print(
                f"[SENSE] t={timestamp:.2f}s "
                f"{self.previous_status or 'INITIAL'} -> {status}"
            )

            self.previous_status = status

    def write_report(self):
        if not self.samples:
            return

        counts = dict(
            Counter(s["status"] for s in self.samples)
        )

        maximum = max(
            (
                s["max_limit_violation"]
                for s in self.samples
                if s["max_limit_violation"] is not None
            ),
            default=None,
        )

        report = {
            "robot": "BANDIT",
            "experiment": "Ontos Sense live wave monitoring",
            "timestamp": datetime.now(
                timezone.utc
            ).isoformat(),
            "mode": "read_only",
            "controller": "test_bandit_wave_stable.py",
            "base": "kinematically_pinned",
            "capability": "simulation.joints_valid",
            "joints_checked": len(self.joints),
            "sample_count": len(self.samples),
            "status_counts": counts,
            "maximum_limit_violation": maximum,
            "transitions": self.transitions,
            "samples": self.samples,
            "limitations": (
                "Supported-base ONNX wave only. "
                "This checks numerical state and configured "
                "joint limits, not physical safety, balance "
                "or gesture completion."
            ),
        }

        self.output_path.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        self.output_path.write_text(
            json.dumps(report, indent=2),
            encoding="utf-8",
        )

        print()
        print("BANDIT x ONTOS SENSE - LIVE WAVE REPORT")
        print("Samples:", len(self.samples))
        print("Status counts:", counts)
        print("Max violation:", maximum)
        print("Transitions:", len(self.transitions))
        print("Report:", self.output_path)