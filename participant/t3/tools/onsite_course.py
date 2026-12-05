"""Replay the three onsite gait maneuvers with the published Go1 MuJoCo model."""

import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path
from statistics import mean

import mujoco
import numpy as np

from go1_t3.control import JOINT_MAX, JOINT_MIN, POLICY_PERIOD, SAFETY_PERIOD, STAND
from go1_t3.onsite_policy import TURN_RAD_S, OnsiteWalkingPolicy
from go1_t3.policy import RESIDUAL_WEIGHTS, WalkingPolicy, yaw_from_quat
from go1_t3.safety import SafetyBlock, SelfCollision
from tools.onsite_conditions import Conditions, Perturbation
from tools.plant import Plant


TURN_DRIFT_M = 0.25
TURN_TOLERANCE_DEG = 10.0
ARC_RADIAL_ERROR_M = 0.45
CORRIDOR_HALF_WIDTH_M = 0.4
STRAIGHT_MPS = 0.6
ARC_MPS = 0.525
ARC_RAD_S = 0.15


class Course:
    def __init__(self, *, joint_limits=None):
        self.plant = Plant()
        self.safety = SafetyBlock(SelfCollision(), joint_limits=joint_limits)
        self.perturbation = Perturbation(self.plant)
        model = self.plant.model
        self.trunk = model.body("trunk").id
        self.geoms = np.flatnonzero(model.geom_group == 3)
        types = model.geom_type[self.geoms]
        self.box = types == mujoco.mjtGeom.mjGEOM_BOX
        self.cylinder = types == mujoco.mjtGeom.mjGEOM_CYLINDER
        self.capsule = types == mujoco.mjtGeom.mjGEOM_CAPSULE
        self.size = model.geom_size[self.geoms]
        self.friction = model.geom_friction.copy()
        self.damping = model.dof_damping.copy()

    def reset(self, policy, seed, conditions=None):
        self.policy = policy
        self.conditions = conditions or Conditions()
        self.plant.model.geom_friction[:] = self.friction
        self.plant.model.geom_friction[:, 0] *= self.conditions.friction
        self.plant.model.dof_damping[:] = self.damping * self.conditions.damping
        if conditions is not None:
            self.perturbation.prepare(self.plant, self.conditions)
        self.plant.reset(np.random.default_rng(seed))
        self.policy.reset()
        self.safety.reset()
        self.bad_steps = self.tick = 0
        self.disturbed = conditions is not None
        self.advance(np.zeros(3), 1.0)

    def pose(self):
        q = self.plant.data.qpos
        return q[:2].copy(), yaw_from_quat(q[3:7])

    def extent(self, origin, lateral):
        data = self.plant.data
        local_axes = lateral @ data.geom_xmat[self.geoms].reshape(-1, 3, 3)
        centers = (data.geom_xpos[self.geoms] - origin) @ lateral
        axial = np.abs(local_axes[:, 2])
        extent = self.size[:, 0].copy()
        extent[self.box] = np.sum(np.abs(local_axes[self.box]) * self.size[self.box], axis=1)
        extent[self.capsule] += axial[self.capsule] * self.size[self.capsule, 1]
        extent[self.cylinder] = (
            self.size[self.cylinder, 0] * np.sqrt(np.maximum(0, 1 - axial[self.cylinder] ** 2))
            + axial[self.cylinder] * self.size[self.cylinder, 1]
        )
        return float(np.max(np.abs(centers) + extent))

    def advance(self, command, seconds, *, finish=None, observe=None):
        data = self.plant.data
        started = data.time
        heading = None
        if self.disturbed and np.any(command):
            yaw = yaw_from_quat(data.qpos[3:7])
            heading = (math.cos(yaw), math.sin(yaw))
        ticks = round(POLICY_PERIOD / SAFETY_PERIOD)
        for _ in range(round(seconds / SAFETY_PERIOD)):
            if self.tick % ticks == 0:
                target = self.policy.step(*self.plant.state(), command)
                self.safety.receive(self.perturbation.target(target) if self.disturbed else target, data.time)
            if heading is not None:
                self.perturbation.push(self.plant, data.time - started, heading)
            self.plant.advance(self.safety.step(data.time), SAFETY_PERIOD)
            self.tick += 1
            self.bad_steps = self.bad_steps + 1 if self.plant.pose_limits().any() else 0
            if observe is not None:
                observe()
            if self.fallen or (finish is not None and finish()):
                break
        if heading is not None:
            data.xfrc_applied[self.trunk, :2] = 0

    @property
    def fallen(self):
        return self.bad_steps >= round(0.5 / SAFETY_PERIOD)

    def episode(self, policy, seed, direction, *, friction=1.0, damping=1.0,
                straight_mps=STRAIGHT_MPS, turn_rad_s=TURN_RAD_S, arc_mps=ARC_MPS, arc_rad_s=ARC_RAD_S,
                opposite_arc=False, conditions=None):
        material = conditions or Conditions(friction=friction, damping=damping)
        self.reset(policy, seed, conditions=material)
        origin, heading = self.pose()
        forward = np.array([math.cos(heading), math.sin(heading)])
        lateral = np.array([-forward[1], forward[0], 0])
        origin_xyz = np.r_[origin, 0.]
        zero = np.zeros(3)
        worst_extent = 0.0
        min_height = math.inf
        max_tilt = 0.0

        def body_metrics():
            nonlocal min_height, max_tilt
            data = self.plant.data
            min_height = min(min_height, float(data.qpos[2]))
            max_tilt = max(max_tilt, math.degrees(math.acos(np.clip(data.xmat[self.trunk, 8], -1, 1))))

        def straighten():
            nonlocal worst_extent
            body_metrics()
            worst_extent = max(worst_extent, self.extent(origin_xyz, lateral))

        def course_progress():
            return float((self.plant.data.qpos[:2] - origin) @ forward)

        straight_at = self.plant.data.time
        self.advance(np.array([straight_mps, 0.0, 0.0]), 12.0,
                     finish=lambda: course_progress() >= 3, observe=straighten)
        straight_s = self.plant.data.time - straight_at
        straight_m = course_progress()
        straight_ok = straight_m >= 3 and worst_extent <= CORRIDOR_HALF_WIDTH_M and not self.fallen

        turn = None
        arc = None
        if not self.fallen:
            self.advance(zero, 0.8, observe=body_metrics)
        straight_heading_error = abs(math.degrees(math.remainder(self.pose()[1] - heading, math.tau)))
        if not self.fallen:
            pivot, previous_heading = self.pose()
            rotation = drift = 0.0

            def measure_turn():
                nonlocal rotation, drift, previous_heading
                position, new_heading = self.pose()
                rotation += math.remainder(new_heading - previous_heading, math.tau)
                previous_heading = new_heading
                drift = max(drift, float(np.linalg.norm(position - pivot)))
                body_metrics()

            turn_at = self.plant.data.time
            self.advance(np.array([0.0, 0.0, direction * turn_rad_s]), 20.0,
                         finish=lambda: rotation * direction >= math.pi, observe=measure_turn)
            turn_s = self.plant.data.time - turn_at
            if not self.fallen:
                self.advance(zero, 0.8, observe=measure_turn)
            angle_error = abs(math.degrees(rotation * direction) - 180)
            turned = abs(angle_error) <= TURN_TOLERANCE_DEG
            turn = {"success": turned and drift <= TURN_DRIFT_M and not self.fallen,
                    "angle_deg": math.degrees(rotation), "angle_error_deg": angle_error,
                    "max_drift_m": drift, "seconds": turn_s}
        if not self.fallen and turn is not None:
            xy, hdg = self.pose()
            radius = arc_mps / arc_rad_s
            arc_direction = -direction if opposite_arc else direction
            center = xy + arc_direction * radius * np.array([-math.sin(hdg), math.cos(hdg)])
            radial_errors = []

            def measure_arc():
                position, _ = self.pose()
                radial_errors.append(abs(float(np.linalg.norm(position - center)) - radius))
                body_metrics()

            arc_at = self.plant.data.time
            self.advance(np.array([arc_mps, 0.0, arc_direction * arc_rad_s]), 24.0,
                         finish=lambda: course_progress() <= 0, observe=measure_arc)
            arc_s = self.plant.data.time - arc_at
            reached = course_progress() <= 0
            stopped_xy, _ = self.pose()
            if not self.fallen:
                self.advance(zero, 1.0, observe=body_metrics)
            stop_drift = float(np.linalg.norm(self.plant.data.qpos[:2] - stopped_xy))
            radial_error = mean(radial_errors)
            arc = {"success": reached and radial_error <= ARC_RADIAL_ERROR_M and stop_drift <= 0.12
                    and not self.fallen, "crossed_start_line": reached, "command_radius_m": radius,
                   "direction": arc_direction,
                   "seconds": arc_s, "mean_radial_error_m": radial_error,
                   "end_course_x_m": course_progress(), "stop_drift_m": stop_drift}
        return {
            "seed": seed, "direction": direction, "friction": material.friction, "damping": material.damping,
            "straight": {"success": straight_ok, "distance_m": straight_m, "seconds": straight_s,
                         "max_extent_from_center_m": worst_extent, "exit_heading_error_deg": straight_heading_error},
            "turn": turn, "arc": arc, "fallen": self.fallen,
            "min_height_m": min_height, "max_tilt_deg": max_tilt,
        }


def evaluate(weights, seeds, *, perturbed=False, turn_trim=False, joint_limits=None,
             stress=0.0, mixed_directions=False, turn_weights=None, **commands):
    course = Course(joint_limits=joint_limits)
    if turn_trim:
        policy = OnsiteWalkingPolicy(residual_weights=weights, turn_weights=turn_weights)
    else:
        if turn_weights is not None:
            raise ValueError("the turn residual requires the onsite controller")
        policy = WalkingPolicy(residual_weights=weights)
    rows = []
    for i, seed in enumerate(seeds):
        rng = np.random.default_rng(seed + 50000)
        friction = float(rng.uniform(0.85, 1.15)) if perturbed else 1.0
        damping = float(rng.uniform(0.87, 1.13)) if perturbed else 1.0
        conditions = Conditions.sample(rng, stress) if stress else None
        options = dict(commands)
        if mixed_directions:
            options["opposite_arc"] = i % 4 >= 2
        row = course.episode(policy, seed, (-1) ** i, friction=friction, damping=damping,
                             conditions=conditions, **options)
        if conditions is not None:
            row["conditions"] = asdict(conditions)
        rows.append(row)
    turns = [r["turn"] for r in rows if r["turn"] is not None]
    arcs = [r["arc"] for r in rows if r["arc"] is not None]
    return {
        "episodes": len(rows),
        "sdk_limits_applied": joint_limits is not None,
        "straight_successes": sum(r["straight"]["success"] for r in rows),
        "turn_successes": sum(r["success"] for r in turns),
        "arc_successes": sum(r["success"] for r in arcs),
        "arc_line_crossings": sum(r["crossed_start_line"] for r in arcs),
        "full_successes": sum(r["straight"]["success"] and bool(r["turn"] and r["turn"]["success"])
                              and bool(r["arc"] and r["arc"]["success"]) for r in rows),
        "falls": sum(r["fallen"] for r in rows),
        "mean_straight_extent_m": mean(r["straight"]["max_extent_from_center_m"] for r in rows),
        "mean_straight_heading_error_deg": mean(r["straight"]["exit_heading_error_deg"] for r in rows),
        "mean_straight_time_s": mean(r["straight"]["seconds"] for r in rows),
        "mean_max_tilt_deg": mean(r["max_tilt_deg"] for r in rows),
        "mean_turn_drift_m": mean(r["max_drift_m"] for r in turns) if turns else None,
        "mean_turn_error_deg": mean(r["angle_error_deg"] for r in turns) if turns else None,
        "mean_turn_time_s": mean(r["seconds"] for r in turns) if turns else None,
        "mean_radial_error_m": mean(r["mean_radial_error_m"] for r in arcs) if arcs else None,
        "trials": rows,
    }


def read_sdk_limits(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    lower = np.asarray(data["position_limit_min_rad"], dtype=float)
    upper = np.asarray(data["position_limit_max_rad"], dtype=float)
    if lower.shape != STAND.shape or upper.shape != STAND.shape:
        raise ValueError("the SDK report must contain 12 lower and 12 upper limits")
    if not np.isfinite(lower).all() or not np.isfinite(upper).all():
        raise ValueError("the SDK joint limits must be finite")
    lower = np.maximum(lower, JOINT_MIN)
    upper = np.minimum(upper, JOINT_MAX)
    if np.any(lower >= STAND) or np.any(upper <= STAND):
        raise ValueError("the SDK joint limits must include the standing pose")
    return lower, upper


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--residual", type=Path, default=RESIDUAL_WEIGHTS)
    parser.add_argument("--pretrained", action="store_true")
    parser.add_argument("--seeds", type=int, nargs="+", default=[487001, 487002, 487003, 487004])
    parser.add_argument("--perturbed", action="store_true")
    parser.add_argument("--turn-trim", action="store_true")
    parser.add_argument("--turn-residual", type=Path)
    parser.add_argument("--opposite-arc", action="store_true")
    parser.add_argument("--sdk-limits", type=Path)
    parser.add_argument("--stress", type=float, default=0.0)
    parser.add_argument("--mixed-directions", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 0 <= args.stress <= 1.5:
        parser.error("--stress must be between zero and 1.5")
    limits = read_sdk_limits(args.sdk_limits) if args.sdk_limits else None
    metrics = evaluate(None if args.pretrained else args.residual, args.seeds,
                       perturbed=args.perturbed, turn_trim=args.turn_trim, opposite_arc=args.opposite_arc,
                       joint_limits=limits, stress=args.stress, mixed_directions=args.mixed_directions,
                       turn_weights=args.turn_residual)
    if args.output:
        args.output.parent.mkdir(exist_ok=True, parents=True)
        args.output.write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in metrics.items() if key != "trials"}))


if __name__ == "__main__":
    main()
