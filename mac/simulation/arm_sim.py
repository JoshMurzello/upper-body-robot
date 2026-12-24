#!/usr/bin/env python3
"""Three-joint illustrative arm, synthetic or human_arm_pose.v1 replay. No hardware I/O."""
import argparse
import csv
import hashlib
import json
import math
import time
import xml.etree.ElementTree as ET
from contextlib import nullcontext
from pathlib import Path

JOINTS = ("shoulder_flexion", "shoulder_abduction", "elbow_flexion")
ROOT = Path(__file__).resolve().parent


def load_config(path):
    config = json.loads(Path(path).read_text())
    if config.get("schema") != "robot_arm_model.v1":
        raise ValueError("expected robot_arm_model.v1")
    for name in ("shoulder_height_m", "upper_length_m", "forearm_length_m",
                 "upper_mass_kg", "forearm_mass_kg", "link_radius_m",
                 "joint_damping_nm_s_rad", "joint_armature_kg_m2", "kp_nm_rad",
                 "kd_nm_s_rad", "torque_cap_nm", "timestep_s", "target_speed_rad_s",
                 "target_acceleration_rad_s2"):
        v = config.get(name)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
            raise ValueError(f"{name} must be positive and finite")
    if config["timestep_s"] > 0.01:
        raise ValueError("timestep_s must be <= 0.01")
    for name in JOINTS:
        bounds = config["joint_ranges_rad"][name]
        if len(bounds) != 2 or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in bounds):
            raise ValueError(f"invalid range for {name}")
        if not bounds[0] <= 0 < bounds[1]:
            raise ValueError(f"range for {name} must include neutral zero")
    return config


def clip_angles(angles, config):
    if len(angles) != 3 or not all(math.isfinite(float(v)) for v in angles):
        raise ValueError("three finite joint angles required")
    return [max(config["joint_ranges_rad"][n][0], min(config["joint_ranges_rad"][n][1], float(v)))
            for n, v in zip(JOINTS, angles)]


def forward_kinematics(angles, config):
    """Right arm: Ry(-flexion) Rx(-abduction), elbow Ry(-flexion), metres."""
    f, a, e = angles
    def rotate(v):
        x, y, z = v
        y, z = math.cos(a)*y + math.sin(a)*z, -math.sin(a)*y + math.cos(a)*z
        return (math.cos(f)*x - math.sin(f)*z, y, math.sin(f)*x + math.cos(f)*z)
    shoulder = (0.0, 0.0, config["shoulder_height_m"])
    u = rotate((0, 0, -config["upper_length_m"]))
    elbow = tuple(x+y for x, y in zip(shoulder, u))
    l = config["forearm_length_m"]
    v = rotate((l*math.sin(e), 0, -l*math.cos(e)))
    wrist = tuple(x+y for x, y in zip(elbow, v))
    return shoulder, elbow, wrist


def build_mjcf(config):
    """Primitive geometry and output-side torque motors; parameters are explicit guesses."""
    c = config
    model = ET.Element("mujoco", model="illustrative_three_joint_arm_not_rs02_calibration")
    ET.SubElement(model, "compiler", angle="radian", autolimits="true")
    ET.SubElement(model, "option", timestep=str(c["timestep_s"]), gravity="0 0 -9.81", integrator="implicitfast")
    defaults = ET.SubElement(model, "default")
    ET.SubElement(defaults, "joint", damping=str(c["joint_damping_nm_s_rad"]), armature=str(c["joint_armature_kg_m2"]))
    ET.SubElement(defaults, "geom", contype="0", conaffinity="0")
    world = ET.SubElement(model, "worldbody")
    ET.SubElement(world, "light", pos="1 -1 2")
    ET.SubElement(world, "geom", name="floor", type="plane", size="1 1 0.1", rgba="0.25 0.27 0.3 1")
    body = ET.SubElement(world, "body", name="shoulder", pos=f'0 0 {c["shoulder_height_m"]}')
    ET.SubElement(body, "inertial", pos="0 0 0", mass="0.05", diaginertia="0.0001 0.0001 0.0001")
    def joint(parent, name, axis):
        ET.SubElement(parent, "joint", name=name, type="hinge", axis=axis,
                      range=" ".join(str(v) for v in c["joint_ranges_rad"][name]))
    joint(body, JOINTS[0], "0 -1 0")
    upper = ET.SubElement(body, "body", name="upper_arm")
    joint(upper, JOINTS[1], "-1 0 0")
    def link(parent, name, length, mass, rgba):
        # Uniform cylinder inertials independent of the capsule visual geometry.
        r = c["link_radius_m"]
        transverse = mass*(3*r*r + length*length)/12
        axial = mass*r*r/2
        ET.SubElement(parent, "inertial", pos=f"0 0 {-length/2}", mass=str(mass),
                      diaginertia=f"{transverse} {transverse} {axial}")
        ET.SubElement(parent, "geom", name=name, type="capsule", fromto=f"0 0 0 0 0 {-length}", size=str(r), rgba=rgba)
    link(upper, "upper_visual", c["upper_length_m"], c["upper_mass_kg"], "0.2 0.55 0.95 1")
    lower = ET.SubElement(upper, "body", name="forearm", pos=f'0 0 {-c["upper_length_m"]}')
    joint(lower, JOINTS[2], "0 -1 0")
    link(lower, "forearm_visual", c["forearm_length_m"], c["forearm_mass_kg"], "0.25 0.8 0.65 1")
    ET.SubElement(lower, "site", name="wrist", pos=f'0 0 {-c["forearm_length_m"]}', size="0.015")
    actuators = ET.SubElement(model, "actuator")
    cap = c["torque_cap_nm"]
    for name in JOINTS:
        ET.SubElement(actuators, "motor", name=name+"_motor", joint=name, gear="1",
                      ctrllimited="true", ctrlrange=f"{-cap} {cap}", forcelimited="true", forcerange=f"{-cap} {cap}")
    return ET.tostring(model, encoding="unicode")


def load_replay(path, side="right"):
    """Read one source clock, preserving invalid frames as hold events, not fresh targets."""
    records = []
    domain = None
    previous_time = None
    with Path(path).open() as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            r = json.loads(line)
            if r.get("schema") != "human_arm_pose.v1":
                raise ValueError(f"line {line_number}: expected human_arm_pose.v1")
            if r.get("side") != side:
                continue
            stamp = r.get("captured_monotonic_ns")
            if isinstance(stamp, bool) or not isinstance(stamp, int) or stamp < 0:
                raise ValueError("capture timestamp must be a nonnegative integer")
            current_domain = r.get("clock_domain", "unspecified")
            if domain is None:
                domain = current_domain
            if current_domain != domain or (previous_time is not None and stamp <= previous_time):
                raise ValueError("replay must contain one clock domain and strictly increasing capture times")
            previous_time = stamp
            angles = r.get("angles_rad")
            if r.get("valid") is True:
                if not isinstance(angles, dict) or any(n not in angles for n in JOINTS):
                    raise ValueError("valid record requires all three angles")
                values = [angles[n] for n in JOINTS]
                if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
                    raise ValueError("nonfinite/invalid replay angle")
            else:
                values = None
            records.append((stamp, values))
    if not records:
        raise ValueError(f"no {side} arm records")
    start = records[0][0]
    return [((t-start)/1e9, q) for t, q in records]


class TargetStream:
    def __init__(self, records=None, max_age_s=0.25):
        self.records = records
        self.max_age_s = max_age_s
        self.index = 0
        self.last = [0.0]*3

    def sample(self, t):
        if self.records is None:
            return [0.35*(1-math.cos(t)), 0.2*(1-math.cos(t*0.7)), 0.6*(1-math.cos(t*0.8))], True
        while self.index+1 < len(self.records) and self.records[self.index+1][0] <= t:
            self.index += 1
        stamp, values = self.records[self.index]
        valid = stamp <= t and values is not None and t-stamp <= self.max_age_s
        if valid:
            self.last = list(values)
        return self.last[:], valid


class SlewLimiter:
    """Bound reference velocity and acceleration; stop reference on loss of tracking."""
    def __init__(self, config):
        self.config = config
        self.q = [0.0]*3
        self.v = [0.0]*3

    def step(self, goal, dt, valid=True):
        goal = clip_angles(goal, self.config)
        if not valid:
            # Simulation-only hold policy; an actual loaded arm needs a validated stop policy.
            goal = self.q[:]
        speed = self.config["target_speed_rad_s"]
        accel = self.config["target_acceleration_rad_s2"]
        for i in range(3):
            error = goal[i]-self.q[i]
            desired = math.copysign(min(speed, math.sqrt(2*accel*abs(error)), abs(error)/dt), error) if error else 0.0
            self.v[i] += max(-accel*dt, min(accel*dt, desired-self.v[i]))
            self.q[i] += self.v[i]*dt
        clamped = clip_angles(self.q, self.config)
        for i in range(3):
            if clamped[i] != self.q[i]:
                self.v[i] = 0.0
        self.q = clamped
        return self.q[:]


def run(args):
    config = load_config(args.config)
    xml = build_mjcf(config)
    if args.export_mjcf:
        Path(args.export_mjcf).write_text(xml+"\n")
    source = TargetStream(load_replay(args.replay, args.side) if args.replay else None)
    limiter = SlewLimiter(config)
    engine = None
    if args.engine == "mujoco":
        try:
            import mujoco
        except ImportError as exc:
            raise RuntimeError("install simulation/requirements.txt in Python >=3.10, or use --engine kinematic") from exc
        engine = mujoco
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        if (model.nq, model.nv, model.nu) != (3, 3, 3):
            raise RuntimeError("model must have three hinges and three actuators")
        mujoco.mj_forward(model, data)
    if args.viewer and engine is None:
        raise ValueError("--viewer requires --engine mujoco")
    viewer_context = nullcontext(None)
    if args.viewer:
        from mujoco import viewer
        viewer_context = viewer.launch_passive(model, data)
    fields = ["time_s", "source_valid"]
    for prefix in ("target", "q", "error", "torque"):
        fields += [f"{prefix}_{j}" for j in JOINTS]
    fields += ["wrist_x_m", "wrist_y_m", "wrist_z_m"]
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    samples, error_sum, max_torque, max_error = 0, 0.0, 0.0, 0.0
    valid_count = 0
    dt = config["timestep_s"]
    with output.open("w", newline="") as stream, viewer_context as handle:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for step in range(math.ceil(args.duration/dt)):
            if handle is not None and not handle.is_running():
                break
            wall = time.monotonic()
            t = step*dt
            goal, valid = source.sample(t)
            target = limiter.step(goal, dt, valid)
            torque = [0.0]*3
            if engine is not None:
                q = [float(v) for v in data.qpos]
                # Ideal gravity compensation is explicit; not an identified RS02 servo.
                engine.mj_forward(model, data)
                cap = config["torque_cap_nm"]
                for i in range(3):
                    demand = config["kp_nm_rad"]*(target[i]-q[i])-config["kd_nm_s_rad"]*float(data.qvel[i])+float(data.qfrc_bias[i])
                    torque[i] = max(-cap, min(cap, demand))
                    data.ctrl[i] = torque[i]
                engine.mj_step(model, data)
                engine.mj_forward(model, data)
                q = [float(v) for v in data.qpos]
                wrist = [float(v) for v in data.site("wrist").xpos]
            else:
                q = target[:]
                wrist = forward_kinematics(q, config)[2]
            values = [t, int(valid)] + target + q + [a-b for a,b in zip(target,q)] + torque + list(wrist)
            if not all(math.isfinite(v) for v in values):
                raise RuntimeError("nonfinite simulation state")
            writer.writerow(dict(zip(fields, values)))
            samples += 1
            valid_count += int(valid)
            errors = [abs(a-b) for a,b in zip(target,q)]
            error_sum += sum(e*e for e in errors)
            max_error = max(max_error, *errors)
            max_torque = max(max_torque, *map(abs, torque))
            if handle is not None:
                handle.sync()
                time.sleep(max(0, dt-(time.monotonic()-wall)))
    summary = {"engine": args.engine, "engine_version": getattr(engine, "__version__", None),
               "model_status": config["status"], "samples": samples, "source_valid_samples": valid_count,
               "tracking_rmse_rad": math.sqrt(error_sum/max(1, 3*samples)), "max_tracking_error_rad": max_error,
               "max_command_torque_nm": max_torque, "torque_cap_nm": config["torque_cap_nm"],
               "hardware_connected": False, "output": str(output.resolve()),
               "config_sha256": hashlib.sha256(Path(args.config).read_bytes()).hexdigest(),
               "parameters": config,
               "replay_sha256": hashlib.sha256(Path(args.replay).read_bytes()).hexdigest() if args.replay else None}
    output.with_suffix(".summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(summary, indent=2))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", default=str(ROOT/"arm.example.json"))
    p.add_argument("--engine", choices=["kinematic", "mujoco"], default="kinematic")
    p.add_argument("--duration", type=float, default=6.0)
    p.add_argument("--replay", help="human_arm_pose.v1 JSONL; capture timestamps drive replay")
    p.add_argument("--side", choices=["left", "right"], default="right")
    p.add_argument("--output", default=str(ROOT/"results"/"arm.csv"))
    p.add_argument("--export-mjcf")
    p.add_argument("--viewer", action="store_true")
    args = p.parse_args()
    if not math.isfinite(args.duration) or not 0 < args.duration <= 120:
        p.error("duration must be finite and in (0,120]")
    try:
        run(args)
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        p.exit(2, str(exc)+"\n")


if __name__ == "__main__":
    main()
