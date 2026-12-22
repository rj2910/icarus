"""Shared helpers for the icarus tools: where the files are and what the spec says.

The spec (icarus_description/spec/humanoid_streamlined.robot.json) is the source of truth for
joint names and their order. Everything here reads it; nothing writes it.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DESC = ROOT / "icarus_description"
BRINGUP = ROOT / "icarus_bringup"

ROBOT = "humanoid_streamlined"
SPEC = DESC / "spec" / f"{ROBOT}.robot.json"
URDF = DESC / "urdf" / f"{ROBOT}.urdf"
URDF_XACRO = DESC / "urdf" / f"{ROBOT}.urdf.xacro"
ROS2_CONTROL_XACRO = DESC / "ros2_control" / f"{ROBOT}.ros2_control.xacro"
MJCF = DESC / "mujoco" / f"{ROBOT}.xml"
SCENE = DESC / "mujoco" / "scene.xml"
MJCF_ROS2 = DESC / "mujoco" / f"{ROBOT}_ros2_control.xml"
SCENE_ROS2 = DESC / "mujoco" / "scene_ros2_control.xml"
SCENE_GANTRY = DESC / "mujoco" / "scene_gantry.xml"
CHECKS = DESC / "mujoco" / "checks.json"
BUILD_REPORT = DESC / "mujoco" / "build_report.json"
MESHES = DESC / "meshes"
JOINTS_YAML = DESC / "config" / "joints.yaml"
CONTROLLERS_YAML = BRINGUP / "config" / f"{ROBOT}_controllers.yaml"          # mock, real (motor space)
SIM_CONTROLLERS_YAML = BRINGUP / "config" / f"{ROBOT}_sim_controllers.yaml"  # mujoco (joint space)
CRANKS_XACRO = DESC / "urdf" / f"{ROBOT}_cranks.xacro"
KOKALOS_BLOCK = DESC / "ros2_control" / "kokalos" / f"{ROBOT}.ros2_control.xml"
GAINS_YAML = BRINGUP / "config" / f"{ROBOT}_gains.yaml"
PROVENANCE = ROOT / "PROVENANCE.json"

# The gantry holds the pelvis this high (m). The robot stands with the pelvis at 0.6845 m, so the
# feet hang about 0.2 m clear of the floor. Same height for the sim gantry and the real hoist.
GANTRY_PELVIS_HEIGHT = 0.90

# Controller rate. kokalos: six MIT motors on one 1 Mbit/s CAN line need 1.33-1.62 ms a cycle,
# so 1 kHz does not fit; everything runs at 500 Hz.
UPDATE_RATE_HZ = 500

# MyActuator protocol V4.3 section 5: one set of MIT-mode ranges for every motor (from kokalos).
MIT_KP_MAX = 500.0
MIT_KD_MAX = 5.0

# Which bus drives each actuator model (kokalos owns the drivers; this is only a label).
BUS = {
    "myactuator": "can",           # MyActuator RMD X / RH series, CAN 1 Mbit/s, MIT mode
    "feetech-sts3250": "feetech_12v",
    "feetech-sts3032": "feetech_6v",
}


def load_spec() -> dict:
    return json.loads(SPEC.read_text())


def movable_joints(spec: dict) -> list[dict]:
    """Every non-fixed joint, in spec order (61 for humanoid_streamlined)."""
    return [j for j in spec["joints"] if j["type"] != "fixed"]


def transmission_of(spec: dict) -> dict[str, dict]:
    """Map joint name -> the RSU transmission that drives it (ankles, waist roll/pitch)."""
    out = {}
    for t in spec.get("transmissions", []):
        for role, jname in t["joints"].items():
            out[jname] = {"transmission": t["name"], "role": role, "type": t["type"],
                          "motors": [leg["motor_joint"] for leg in t["legs"]],
                          "actuator": t["legs"][0]["actuator"]}
    return out


def body_joints(spec: dict) -> list[dict]:
    """The motorised body joints, in spec order: a joint with its own actuator, or one driven by
    an RSU transmission. 31 for humanoid_streamlined."""
    tx = transmission_of(spec)
    return [j for j in movable_joints(spec) if j.get("actuator") or j["name"] in tx]


def hand_joints(spec: dict) -> list[dict]:
    """Independently driven finger joints (the rest follow them as mimic joints), in spec order."""
    body = {j["name"] for j in body_joints(spec)}
    return [j for j in movable_joints(spec) if j["name"] not in body and "mimic" not in j]


def mimic_joints(spec: dict) -> list[dict]:
    return [j for j in movable_joints(spec) if "mimic" in j]


def actuator_of(spec: dict, jname: str) -> str:
    j = next(j for j in spec["joints"] if j["name"] == jname)
    if j.get("actuator"):
        return j["actuator"]
    tx = transmission_of(spec)
    if jname in tx:
        return tx[jname]["actuator"]
    # Finger drives: the spec lists the part but not the model; the order list says STS3032.
    return "feetech-sts3032"


def bus_of(actuator: str) -> str:
    for prefix, bus in BUS.items():
        if actuator.startswith(prefix):
            return bus
    raise KeyError(actuator)


def limits_rad(j: dict) -> tuple[float, float]:
    lo, hi = j["limits_deg"]
    return math.radians(lo), math.radians(hi)


def motor_order(spec: dict) -> list[str]:
    """The 31 body actuators in spec order, in motor space: each RSU joint pair (ankle pitch and
    roll, waist roll and pitch) is replaced, where its first joint sits, by its two crank motors.
    This is what kokalos and theseus command; the MJCF and the policy stay in joint space."""
    tx = transmission_of(spec)
    out = []
    for j in body_joints(spec):
        t = tx.get(j["name"])
        if t is None:
            out.append(j["name"])
        elif t["motors"][0] not in out:
            out.extend(t["motors"])
    return out


def crank_motors(spec: dict) -> list[dict]:
    """Each RSU crank motor: name, transmission, the joints it helps drive, its mount joint."""
    out = []
    for t in spec.get("transmissions", []):
        for leg in t["legs"]:
            mount = next(j for j in spec["joints"] if j["child"] == leg["actuator_part"])
            out.append({"name": leg["motor_joint"], "transmission": t["name"], "leg": leg["name"],
                        "actuator": leg["actuator"], "joints": list(t["joints"].values()),
                        "part": leg["actuator_part"], "mount": mount})
    return out
