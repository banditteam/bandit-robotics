import json
from pathlib import Path
from datetime import datetime, timezone

import mujoco
import numpy as np
from sense_ai import SenseConfig

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / "bandit_description" / "mjcf" / "bandit.xml"
OUTPUT = Path(__file__).with_name("bandit-sense-report.json")

# Load the actual Bandit robot model.
model = mujoco.MjModel.from_xml_path(str(MODEL))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)

# Read the initial simulator state without commanding actuators.
finite = bool(
    np.isfinite(data.qpos).all()
    and np.isfinite(data.qvel).all()
)

violations = []
checked_joints = 0

for jid in range(model.njnt):
    if not model.jnt_limited[jid]:
        continue

    joint_type = model.jnt_type[jid]
    if joint_type not in (
        mujoco.mjtJoint.mjJNT_HINGE,
        mujoco.mjtJoint.mjJNT_SLIDE,
    ):
        continue

    checked_joints += 1
    idx = int(model.jnt_qposadr[jid])
    position = float(data.qpos[idx])
    lower, upper = map(float, model.jnt_range[jid])

    if not np.isfinite(position):
        continue

    excess = max(lower - position, position - upper, 0.0)

    if excess > 0:
        name = mujoco.mj_id2name(
            model, mujoco.mjtObj.mjOBJ_JOINT, jid
        )
        violations.append({
            "joint": name or str(jid),
            "position": position,
            "lower": lower,
            "upper": upper,
            "excess": excess,
        })

max_violation = max(
    (v["excess"] for v in violations),
    default=0.0,
)

# Configure the official Ontos Sense capability engine.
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

machine = config.build_machine(machine_ref="bandit-mujoco")

machine.observe("simulation.state_finite", finite)

if finite:
    machine.observe(
        "joints.max_limit_violation",
        float(max_violation),
    )

result = machine.evaluate("simulation.joints_valid")

# Diagnostic: prove Sense responds to a failing measurement.
# This changes Sense observations only, not MuJoCo's robot.
machine.observe("joints.max_limit_violation", 0.05)
fault_result = machine.evaluate("simulation.joints_valid")

report = {
    "robot": "BANDIT",
    "integration": "Ontos Sense + MuJoCo",
    "timestamp": datetime.now(timezone.utc).isoformat(),
    "model": str(MODEL),
    "measurements": {
        "joints_total": int(model.njnt),
        "limited_joints_checked": checked_joints,
        "state_finite": finite,
        "max_limit_violation": float(max_violation),
        "violations": violations,
    },
    "sense": {
        "capability": "simulation.joints_valid",
        "initial_status": result.status.value,
        "injected_fault_status": fault_result.status.value,
    },
    "notes": (
        "Read-only initial-state evaluation. "
        "Injected fault applies only to Sense telemetry. "
        "Not a validated robot safety or motion test."
    ),
}

OUTPUT.write_text(
    json.dumps(report, indent=2, ensure_ascii=False),
    encoding="utf-8",
)

print()
print("=" * 48)
print("BANDIT x ONTOS SENSE")
print("=" * 48)
print("Model:", MODEL.name)
print("Total joints:", model.njnt)
print("Limited joints checked:", checked_joints)
print("Finite state:", finite)
print("Maximum joint-limit violation:", max_violation)
print()
print("SENSE CAPABILITY: simulation.joints_valid")
print("Initial status:", result.status.value)
print("Injected fault status:", fault_result.status.value)
print()
print("JSON report:", OUTPUT)