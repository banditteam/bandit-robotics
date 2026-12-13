import json
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import mujoco
import numpy as np
from sense_ai import SenseConfig


class SenseWaveObserver:
    """Read-only Sense observer with synthetic fault injection."""

    def __init__(self, model, output_path):
        self.output_path = Path(output_path)
        self.samples = []
        self.transitions = []
        self.previous_status = None
        self.fault_start = 1.5
        self.fault_end = 2.0
        self.injected_value = 0.05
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
                "name": mujoco.mj_id2name(
                    model, mujoco.mjtObj.mjOBJ_JOINT, jid
                ) or f"joint_{jid}",
                "address": int(model.jnt_qposadr[jid]),
                "lower": float(model.jnt_range[jid, 0]),
                "upper": float(model.jnt_range[jid, 1]),
            })

        config = SenseConfig.from_dict({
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
                }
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
        self.machine = config.build_machine(
            machine_ref="bandit-mujoco-wave-fault-test"
        )

    def sample(self, model, data):
        t = float(data.time)
        finite = bool(
            np.isfinite(data.qpos).all()
            and np.isfinite(data.qvel).all()
        )

        actual_max = None
        if finite:
            actual_max = 0.0
            for joint in self.joints:
                q = float(data.qpos[joint["address"]])
                excess = max(
                    joint["lower"] - q,
                    q - joint["upper"],
                    0.0,
                )
                actual_max = max(actual_max, excess)

        fault_active = self.fault_start <= t < self.fault_end

        # Only the Sense observation is replaced.
        # No modification to MuJoCo data or motor commands.
        observed = (
            self.injected_value
            if fault_active
            else actual_max
        )

        self.machine.observe("simulation.state_finite", finite)

        if observed is not None:
            self.machine.observe(
                "joints.max_limit_violation",
                float(observed),
            )

        result = self.machine.evaluate(
            "simulation.joints_valid"
        )
        status = result.status.value

        self.samples.append({
            "simulation_time": round(t, 5),
            "status": status,
            "fault_injected": fault_active,
            "actual_limit_violation": actual_max,
            "observed_limit_violation": observed,
            "state_finite": finite,
        })

        if status != self.previous_status:
            transition = {
                "simulation_time": round(t, 5),
                "from": self.previous_status,
                "to": status,
                "synthetic_fault": fault_active,
            }
            self.transitions.append(transition)

            print(
                f"[SENSE] t={t:.2f}s "
                f"{self.previous_status or 'INITIAL'} -> {status}"
                f" | synthetic_fault={fault_active}"
            )
            self.previous_status = status

    def write_report(self):
        if not self.samples:
            return

        counts = dict(Counter(
            x["status"] for x in self.samples
        ))

        report = {
            "robot": "BANDIT",
            "experiment": "Ontos Sense live fault and recovery",
            "recorded_at": datetime.now(
                timezone.utc
            ).isoformat(),
            "controller": "ONNX supported-base wave",
            "model_joints_checked": len(self.joints),
            "capability": "simulation.joints_valid",
            "fault": {
                "type": "synthetic_telemetry_override",
                "start_seconds": self.fault_start,
                "end_seconds": self.fault_end,
                "injected_violation_rad": self.injected_value,
                "affects_robot_physics": False,
            },
            "sample_count": len(self.samples),
            "status_counts": counts,
            "transitions": self.transitions,
            "samples": self.samples,
            "limitations": (
                "Synthetic telemetry fault only. "
                "Sense detects capability unavailability "
                "and restoration; it does not stop, "
                "repair or balance the robot."
            ),
        }

        self.output_path.parent.mkdir(
            parents=True, exist_ok=True
        )
        self.output_path.write_text(
            json.dumps(report, indent=2),
            encoding="utf-8",
        )

        statuses = [s["status"] for s in self.samples]
        assert "UNAVAILABLE" in statuses, (
            "No UNAVAILABLE status detected"
        )
        assert any(
            s["status"] == "AVAILABLE"
            and s["simulation_time"] >= self.fault_end
            for s in self.samples
        ), "Recovery to AVAILABLE not detected"

        print("\nBANDIT x ONTOS SENSE - FAULT TEST")
        print("Samples:", len(self.samples))
        print("Statuses:", counts)
        print("Transitions:", self.transitions)
        print("Report:", self.output_path)