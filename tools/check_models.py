#!/usr/bin/env python3
"""icarus model checks: the URDF and MJCF load, and they match the spec's joint list.

Runs without ROS (MuJoCo, xacro and PyYAML from PyPI), so CI can run it on a plain runner:
    uv run tools/check_models.py

Checks, in order:
  spec         61 movable joints; 31 body joints (23 on the CAN bus, 8 Feetech); 12 hand joints
  urdf         parses; one tree; same movable joints, limits and mimics as the spec; meshes exist
  mjcf         robot and scene load in MuJoCo; same joints as the spec; one actuator per body joint
               with the spec's limits and the URDF's effort; matches checks.json's load counts, and
               checks.json's mass is this model's mass and the spec's estimate, all checks ok
  ros2 mjcf    the ros2_control model, its scene and the gantry scene load; <joint>_motor and IMU
  gantry       hung at 0.9 m with the sim gains, the pelvis stays put and the feet stay clear
  xacro        expands for mock, mujoco and real; crank joints are in the URDF; mock is motor space
               in spec order with kokalos's interfaces; real is kokalos's block; mujoco is joint space
  kokalos      the copied kokalos block drives exactly the spec's 31 body actuators + 12 fingers
  yaml         controller joint lists: motor space (mock/real) or joint space (sim), spec order,
               500 Hz; gains warn where they exceed the MyActuator MIT range
  generated    tools/generate.py --check: nothing is stale
  provenance   PROVENANCE.json names the Daedalus commit, and the mesh count matches
"""
from __future__ import annotations

import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from icarus_lib import (CHECKS, CONTROLLERS_YAML, GAINS_YAML, GANTRY_PELVIS_HEIGHT, KOKALOS_BLOCK,
                        MESHES, MIT_KD_MAX, MIT_KP_MAX, MJCF, MJCF_ROS2, PROVENANCE, ROBOT, ROOT,
                        SCENE, SCENE_GANTRY, SCENE_ROS2, SIM_CONTROLLERS_YAML, UPDATE_RATE_HZ, URDF,
                        URDF_XACRO, actuator_of, body_joints, bus_of, crank_motors, hand_joints,
                        limits_rad, load_spec, motor_order, movable_joints)

TOL = 1e-5
# xacro from PyPI or from ROS; both have xacro.main(), neither is guaranteed to have `python -m xacro`.
XACRO = [sys.executable, "-c", "import sys, xacro; sys.argv[0] = 'xacro'; xacro.main()"]
failures: list[str] = []


def check(cond: bool, msg: str) -> bool:
    if not cond:
        failures.append(msg)
    return cond


def same_list(name: str, got: list[str], want: list[str], ordered: bool = True) -> None:
    if ordered:
        if got != want:
            missing = [x for x in want if x not in got]
            extra = [x for x in got if x not in want]
            detail = f"missing {missing} extra {extra}" if (missing or extra) else "order differs"
            check(False, f"{name}: joint list differs from the spec ({detail})")
    else:
        check(set(got) == set(want) and len(got) == len(want),
              f"{name}: joints differ from the spec: missing {sorted(set(want) - set(got))}, "
              f"extra {sorted(set(got) - set(want))}")


def section(title: str):
    n = len(failures)
    print(f"-- {title}", flush=True)
    return lambda: print(f"   {'ok' if len(failures) == n else 'FAILED'}")


# ------------------------------------------------------------------------------------------ spec
def check_spec(spec: dict) -> None:
    done = section("spec")
    mov, body, hands = movable_joints(spec), body_joints(spec), hand_joints(spec)
    check(spec["id"] == ROBOT, f"spec id is {spec['id']}")
    check(len(mov) == 61, f"spec has {len(mov)} movable joints, expected 61")
    check(len(body) == 31, f"spec has {len(body)} body joints, expected 31")
    check(len(hands) == 12, f"spec has {len(hands)} hand joints, expected 12")
    buses = [bus_of(actuator_of(spec, j["name"])) for j in body]
    check(buses.count("can") == 23, f"{buses.count('can')} body joints on CAN, expected 23")
    check(len(buses) - buses.count("can") == 8, "expected 8 Feetech body joints (wrists, neck)")
    done()


# ------------------------------------------------------------------------------------------ urdf
def check_urdf(spec: dict) -> dict:
    done = section("urdf")
    root = ET.parse(URDF).getroot()
    check(root.get("name") == ROBOT, f"URDF robot name is {root.get('name')}")
    check(root.find("ros2_control") is None, "generated URDF should not carry ros2_control")
    links = {l.get("name") for l in root.findall("link")}
    joints = root.findall("joint")
    children = [j.find("child").get("link") for j in joints]
    parents = {j.find("parent").get("link") for j in joints}
    roots = links - set(children)
    check(len(roots) == 1, f"URDF should have one root link, has {sorted(roots)}")
    check(len(children) == len(set(children)), "a URDF link has two parent joints")
    check(parents | set(children) <= links, "a URDF joint names a missing link")

    moving = {j.get("name"): j for j in joints if j.get("type") != "fixed"}
    want = movable_joints(spec)
    body_names = {j["name"] for j in body_joints(spec)}
    same_list("URDF", list(moving), [j["name"] for j in want], ordered=False)
    for j in want:
        u = moving.get(j["name"])
        if u is None:
            continue
        check(u.get("type") == j["type"], f"URDF {j['name']} is {u.get('type')}, spec {j['type']}")
        lim = u.find("limit")
        lo, hi = limits_rad(j)
        check(lim is not None and abs(float(lim.get("lower")) - lo) < TOL
              and abs(float(lim.get("upper")) - hi) < TOL,
              f"URDF {j['name']} limits differ from the spec {j['limits_deg']} deg")
        if j["name"] in body_names:  # finger joints have effort 0 until the finger drive exists
            check(lim is not None and float(lim.get("effort", 0)) > 0, f"URDF {j['name']} has no effort")
        mm = u.find("mimic")
        if "mimic" in j:
            check(mm is not None and mm.get("joint") == j["mimic"]["joint"]
                  and abs(float(mm.get("multiplier", 1)) - j["mimic"]["ratio"]) < TOL,
                  f"URDF {j['name']} mimic differs from the spec")
        else:
            check(mm is None, f"URDF {j['name']} has a mimic the spec does not")

    prefix = "package://icarus_description/meshes/"
    meshes = [m.get("filename") for m in root.iter("mesh")]
    check(all(m.startswith(prefix) for m in meshes), "URDF mesh paths should be package:// URIs")
    missing = sorted({m for m in meshes if not (MESHES / m[len(prefix):]).is_file()})
    check(not missing, f"URDF names {len(missing)} missing meshes, e.g. {missing[:3]}")
    print(f"   {len(links)} links, {len(joints)} joints ({len(moving)} movable), {len(meshes)} meshes")
    done()
    return {n: {k: float(v) for k, v in u.find("limit").attrib.items()} for n, u in moving.items()}


# ------------------------------------------------------------------------------------------ mjcf
def check_mjcf(spec: dict, urdf_limits: dict):
    import mujoco
    done = section("mjcf")
    m = mujoco.MjModel.from_xml_path(str(MJCF))
    scene = mujoco.MjModel.from_xml_path(str(SCENE))
    names = [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE]
    check(m.njnt - len(names) == 1, "MJCF should have one free joint (floating base)")
    same_list("MJCF", names, [j["name"] for j in movable_joints(spec)], ordered=False)
    acts = [m.actuator(i).name for i in range(m.nu)]
    body = body_joints(spec)
    same_list("MJCF actuators", acts, [j["name"] for j in body], ordered=False)
    for j in body:
        a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, j["name"])
        if a < 0:
            continue
        check(m.joint(m.actuator_trnid[a, 0]).name == j["name"], f"MJCF actuator {j['name']} drives another joint")
        lo, hi = limits_rad(j)
        check(abs(m.actuator_ctrlrange[a, 0] - lo) < TOL and abs(m.actuator_ctrlrange[a, 1] - hi) < TOL,
              f"MJCF actuator {j['name']} ctrlrange differs from the spec")
        eff = urdf_limits.get(j["name"], {}).get("effort", float("nan"))
        check(abs(m.actuator_forcerange[a, 1] - eff) < 1e-6, f"MJCF {j['name']} forcerange != URDF effort {eff}")
    for j in movable_joints(spec):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j["name"])
        lo, hi = limits_rad(j)
        check(jid >= 0 and abs(m.jnt_range[jid, 0] - lo) < TOL and abs(m.jnt_range[jid, 1] - hi) < TOL,
              f"MJCF joint {j['name']} range differs from the spec")
    checks_json = json.loads(CHECKS.read_text())
    load = checks_json["load"]
    for key, val in (("nbody", m.nbody), ("njnt", m.njnt), ("nu", m.nu), ("nq", m.nq)):
        check(load[key] == val, f"checks.json says {key}={load[key]}, model has {val}")
    cmass = checks_json.get("mass", {})
    model_kg = float(sum(m.body_mass))
    check(abs(cmass.get("model_total_kg", float("nan")) - model_kg) < 0.005,
          f"checks.json says the model is {cmass.get('model_total_kg')} kg, MuJoCo sums {model_kg:.3f} kg "
          "(stale checks.json: re-run tools/sync_from_daedalus.py)")
    check(cmass.get("spec_estimate_total_kg") == spec["estimates"]["total_mass_kg"],
          f"checks.json's spec estimate {cmass.get('spec_estimate_total_kg')} != the spec's "
          f"{spec['estimates']['total_mass_kg']} kg")
    check(checks_json.get("ok") is True, "checks.json: Daedalus's checks did not all pass")
    d = mujoco.MjData(scene)
    mujoco.mj_resetDataKeyframe(scene, d, 0)
    mujoco.mj_step(scene, d, 10)
    check(bool(np.all(np.isfinite(d.qpos))), "scene.xml: state is not finite after 10 steps")
    print(f"   MuJoCo {mujoco.__version__}: {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators, "
          f"{sum(m.body_mass):.2f} kg modelled")
    done()


# ------------------------------------------------------------------------------------- ros2 mjcf
def check_ros2_mjcf(spec: dict):
    import mujoco
    done = section("ros2 mjcf")
    m = mujoco.MjModel.from_xml_path(str(MJCF_ROS2))
    mujoco.MjModel.from_xml_path(str(SCENE_ROS2))
    body = [j["name"] for j in body_joints(spec)]
    acts = [m.actuator(i).name for i in range(m.nu)]
    same_list("ros2_control MJCF motors", acts, [f"{n}_motor" for n in body], ordered=True)
    for n in body:
        a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{n}_motor")
        check(a >= 0 and m.actuator_gainprm[a, 0] == 1 and m.actuator_biastype[a] == 0,
              f"{n}_motor should be a plain torque motor")
    for s in ("imu_quat", "imu_gyro", "imu_acc"):
        check(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, s) >= 0, f"sensor {s} missing")
    done()


# ---------------------------------------------------------------------------------------- gantry
def check_gantry(spec: dict):
    import mujoco
    done = section("gantry")
    m = mujoco.MjModel.from_xml_path(str(SCENE_GANTRY))
    check(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "gantry") >= 0, "no mocap body 'gantry'")
    check(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "gantry_weld") >= 0, "no weld 'gantry_weld'")
    gains = yaml.safe_load(GAINS_YAML.read_text())
    names = gains["joints"]
    qadr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in names]
    vadr = [m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in names]
    kp, kd = np.array(gains["kp"]), np.array(gains["kd"])
    pelvis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
    feet = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"foot_{s}") for s in ("left", "right")]
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    for label, hold in (("limp", False), ("holding home with the sim gains", True)):
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "hang"))
        floor_hits = 0
        for _ in range(int(2.0 / m.opt.timestep)):
            if hold:
                d.ctrl[:] = -kp * d.qpos[qadr] - kd * d.qvel[vadr]
            mujoco.mj_step(m, d)
            floor_hits += sum(1 for c in d.contact[:d.ncon] if floor in (c.geom1, c.geom2))
        z = d.xpos[pelvis][2]
        foot_z = min(d.xpos[f][2] for f in feet)
        ok = check(bool(np.all(np.isfinite(d.qpos))), f"gantry ({label}): state is not finite")
        ok &= check(abs(z - GANTRY_PELVIS_HEIGHT) < 0.02, f"gantry ({label}): pelvis at {z:.3f} m, "
                    f"expected {GANTRY_PELVIS_HEIGHT}")
        ok &= check(floor_hits == 0, f"gantry ({label}): the robot touched the floor")
        if hold:
            err = np.max(np.abs(d.qpos[qadr]))
            ok &= check(err < math.radians(5), f"gantry ({label}): joints drift {math.degrees(err):.1f} deg")
        print(f"   {label}: pelvis {z:.3f} m, lowest foot frame {foot_z:.3f} m after 2 s")
    done()


# ----------------------------------------------------------------------------------------- xacro
def expand(*args: str) -> tuple[int, str, str]:
    r = subprocess.run([*XACRO, str(URDF_XACRO), *args], capture_output=True, text=True)
    return r.returncode, r.stdout, r.stderr


def interfaces(j: ET.Element) -> tuple[list[str], list[str]]:
    return ([c.get("name") for c in j.findall("command_interface")],
            [c.get("name") for c in j.findall("state_interface")])


def check_xacro(spec: dict):
    done = section("xacro")
    body = [j["name"] for j in body_joints(spec)]
    motors = motor_order(spec)
    hands = [j["name"] for j in hand_joints(spec)]
    kj = {j.get("name"): j for j in ET.fromstring(
        KOKALOS_BLOCK.read_text()[KOKALOS_BLOCK.read_text().index("<ros2_control"):]).findall("joint")}
    for hw in ("mock", "mujoco", "real"):
        for with_hands in ("false", "true"):
            tag = f"xacro hardware:={hw} with_hands:={with_hands}"
            rc, out, err = expand(f"hardware:={hw}", f"with_hands:={with_hands}", "scene_file:=/tmp/scene.xml")
            if not check(rc == 0, f"{tag} failed: {err.strip()[-300:]}"):
                continue
            root = ET.fromstring(out)
            urdf_joints = {j.get("name") for j in root.findall("joint")}
            check({c["name"] for c in crank_motors(spec)} <= urdf_joints, f"{tag}: crank joints missing")
            systems = root.findall("ros2_control")
            names = [[j.get("name") for j in s.findall("joint")] for s in systems]
            for s, ns in zip(systems, names):
                check(set(ns) <= urdf_joints, f"{tag}: {s.get('name')} names joints that are not URDF joints")
            if hw == "mujoco":
                check(len(systems) == 1, f"{tag}: expected one system")
                same_list(f"{tag} (joint space)", names[0], body)
                for j in systems[0].findall("joint"):
                    check(interfaces(j)[0] == ["position", "feedforward", "proportional", "derivative"],
                          f"{tag}: {j.get('name')} command interfaces {interfaces(j)[0]}")
                check(systems[0].find("sensor[@name='imu']") is not None, f"{tag}: no imu sensor")
            elif hw == "mock":
                want = 2 if with_hands == "true" else 1
                check(len(systems) == want, f"{tag}: {len(systems)} systems, expected {want}")
                same_list(f"{tag} (motor space)", names[0], motors)
                if len(systems) == 2:
                    same_list(f"{tag} hands", names[1], hands)
                for s in systems:
                    for j in s.findall("joint"):
                        k = kj.get(j.get("name"))
                        check(k is not None and interfaces(j) == interfaces(k),
                              f"{tag}: {j.get('name')} interfaces differ from kokalos's")
            else:
                check(len(systems) == 1, f"{tag}: expected kokalos's one system")
                same_list(f"{tag} (kokalos)", names[0], motors + hands, ordered=False)
                plugin = systems[0].find("hardware/plugin").text
                check(plugin == "kokalos_hardware/KokalosSystem", f"{tag}: plugin {plugin}")
    rc, out, _ = expand("hardware:=real", "kokalos_mock:=true")
    use_mock = [p.text for p in ET.fromstring(out).iter("param") if p.get("name") == "use_mock"]
    check(use_mock == ["true"], f"kokalos_mock:=true did not set use_mock ({use_mock})")
    check(expand("hardware:=typo")[0] != 0, "xacro accepted hardware:=typo")
    done()


def check_kokalos(spec: dict):
    done = section("kokalos")
    text = KOKALOS_BLOCK.read_text()
    block = ET.fromstring(text[text.index("<ros2_control"):])
    names = [j.get("name") for j in block.findall("joint")]
    motors = motor_order(spec)
    same_list("kokalos block", names, motors + [j["name"] for j in hand_joints(spec)], ordered=False)
    tx_motors = [c["name"] for c in crank_motors(spec)]
    rc, out, err = expand("hardware:=mock")
    urdf = {j.get("name"): j for j in ET.fromstring(out).findall("joint")} if rc == 0 else {}
    for j in block.findall("joint"):
        p = {e.get("name"): e.text for e in j.findall("param")}
        u = urdf.get(j.get("name"))
        if u is None or "position_min" not in p:
            continue
        lim = u.find("limit")
        check(lim is not None and lim.get("lower") is not None
              and abs(float(lim.get("lower")) - float(p["position_min"])) < 1e-6
              and abs(float(lim.get("upper")) - float(p["position_max"])) < 1e-6,
              f"URDF limits of {j.get('name')} differ from kokalos's position_min/max")
        check(float(p["position_min"]) <= 0.0 <= float(p["position_max"]),
              f"{j.get('name')}: mock starts at 0 rad, outside kokalos's range")
    check(all(m in names for m in tx_motors), "kokalos block lacks an RSU crank motor of the spec")
    prov = json.loads(PROVENANCE.read_text()).get("kokalos", {})
    check(len(prov.get("source_commit", "")) == 40, "PROVENANCE.json: no kokalos commit")
    can = [j.get("name") for j in block.findall("joint")
           if j.find("param[@name='type']").text == "myactuator"]
    check(len(can) == 23, f"kokalos block has {len(can)} MyActuator motors, expected 23")
    print(f"   kokalos {prov.get('source_commit', '?')[:10]}: {len(names)} actuators, {len(can)} on CAN")
    done()


# ------------------------------------------------------------------------------------------ yaml
def check_yaml(spec: dict):
    done = section("yaml")
    body = [j["name"] for j in body_joints(spec)]
    motors = motor_order(spec)
    hands = [j["name"] for j in hand_joints(spec)]
    for path in (CONTROLLERS_YAML, SIM_CONTROLLERS_YAML, GAINS_YAML):
        events = yaml.parse(path.read_text())
        check(not any(getattr(e, "anchor", None) for e in events),
              f"{path.name}: uses YAML anchors/aliases, which ROS params files refuse")
    for path, want in ((CONTROLLERS_YAML, motors), (SIM_CONTROLLERS_YAML, body)):
        c = yaml.safe_load(path.read_text())
        cm = c["controller_manager"]["ros__parameters"]
        check(cm["update_rate"] == UPDATE_RATE_HZ, f"{path.name}: update_rate {cm['update_rate']}")
        for name, params in c.items():
            if name == "controller_manager":
                continue
            check(name in cm, f"{path.name}: {name} has parameters but no type")
            joints = params["ros__parameters"].get("joints")
            if joints is not None:
                same_list(f"{path.name} {name}", joints, hands if name.startswith("hand") else want)
    g = yaml.safe_load(GAINS_YAML.read_text())
    same_list("gains yaml", g["joints"], body)
    check(len(g["kp"]) == len(g["kd"]) == len(body), "gains yaml: kp/kd length != 31")
    check(all(k > 0 for k in g["kp"] + g["kd"]), "gains yaml: a gain is not positive")
    over = g.get("exceed_mit_range", [])
    print(f"   warning: {len(over)} joints' sim gains exceed the MIT range "
          f"(kp <= {MIT_KP_MAX:g}, kd <= {MIT_KD_MAX:g}); see gains yaml")
    done()


def check_generated():
    done = section("generated")
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "generate.py"), "--check"],
                       capture_output=True, text=True)
    check(r.returncode == 0, "generated files are stale:\n" + r.stdout + r.stderr)
    done()


def check_provenance():
    done = section("provenance")
    p = json.loads(PROVENANCE.read_text())
    check(len(p.get("source_commit", "")) == 40, "PROVENANCE.json: no full source commit")
    n = sum(1 for f in MESHES.iterdir() if f.is_file())
    check(p.get("mesh_files") == n, f"PROVENANCE.json says {p.get('mesh_files')} meshes, folder has {n}")
    print(f"   from Daedalus {p['source_commit'][:10]} (models last changed {p['last_commit_touching_models']['date']})")
    done()


def run(fn, *args):
    """Run one section; an exception counts as a failure and the other sections still run."""
    try:
        return fn(*args)
    except Exception as e:  # noqa: BLE001
        failures.append(f"{fn.__name__} crashed: {type(e).__name__}: {e}")
        print(f"   CRASHED: {type(e).__name__}: {e}")
        return None


def main() -> int:
    spec = load_spec()
    run(check_spec, spec)
    limits = run(check_urdf, spec) or {}
    run(check_mjcf, spec, limits)
    run(check_ros2_mjcf, spec)
    run(check_gantry, spec)
    run(check_xacro, spec)
    run(check_kokalos, spec)
    run(check_yaml, spec)
    run(check_generated)
    run(check_provenance)
    if failures:
        print(f"\n{len(failures)} problem(s):", *failures, sep="\n  - ")
        return 1
    print("\nAll icarus checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
