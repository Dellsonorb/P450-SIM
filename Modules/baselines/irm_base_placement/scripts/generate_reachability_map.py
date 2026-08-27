#!/usr/bin/env python3
"""Generate the checked-in AUBO i5 RBP table from MoveIt /compute_ik."""

import argparse
import hashlib
import json
import math
import pathlib

import rospy
import rospkg
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import (
    GetPositionIK,
    GetPositionIKRequest,
    GetStateValidity,
    GetStateValidityRequest,
)
from sensor_msgs.msg import JointState
from tf.transformations import quaternion_from_euler

from irm_base_placement.map_generation import (
    SampleSpec,
    build_reachability_samples,
    clean_metadata_text,
)
from irm_base_placement.model import kinematic_identity


def _radical_inverse(index, base):
    value = 0.0
    denominator = 1.0
    while index:
        index, digit = divmod(index, base)
        denominator *= base
        value += digit / denominator
    return value


def _seed_positions(limits, count):
    primes = (2, 3, 5, 7, 11, 13)
    names = tuple(limits)
    result = []
    for seed in range(count):
        values = []
        for joint_index, name in enumerate(names):
            lower = float(limits[name]["lower"])
            upper = float(limits[name]["upper"])
            if seed == 0:
                ratio = 0.5
            else:
                ratio = 0.075 + 0.85 * _radical_inverse(
                    seed, primes[joint_index])
            values.append(lower + ratio * (upper - lower))
        result.append((names, tuple(values)))
    return tuple(result)


def _joint_margin(solution, limits):
    positions = dict(zip(solution.joint_state.name,
                         solution.joint_state.position))
    margins = []
    for name, bounds in limits.items():
        if name not in positions:
            return 0.0
        lower = float(bounds["lower"])
        upper = float(bounds["upper"])
        value = float(positions[name])
        margins.append(2.0 * min(value - lower, upper - value) /
                       (upper - lower))
    return max(0.0, min(1.0, min(margins)))


def _specifications(radii, yaw_step_degrees):
    count = int(round(360.0 / yaw_step_degrees))
    if count < 1 or abs(count * yaw_step_degrees - 360.0) > 1e-9:
        raise ValueError("yaw step must divide 360 degrees")
    result = []
    for radius in radii:
        for index in range(count):
            degrees = -180.0 + index * yaw_step_degrees
            token = "m{:03d}".format(abs(int(round(degrees)))) \
                if degrees < 0 else "p{:03d}".format(int(round(degrees)))
            result.append(SampleSpec(
                "r{:03d}_y{}".format(int(round(radius * 1000.0)), token),
                float(radius), 0.0, math.radians(degrees)))
    return tuple(result)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--base-frame", default="aubo_i5_base_link")
    parser.add_argument("--tip-frame", default="gripper_tcp_link")
    parser.add_argument("--group", default="manipulator")
    parser.add_argument("--radii", default="0.62,0.67,0.72")
    parser.add_argument("--yaw-step-degrees", type=float, default=30.0)
    parser.add_argument("--seed-count", type=int, default=8)
    parser.add_argument("--pregrasp-z", type=float, default=-0.2526)
    parser.add_argument("--grasp-z", type=float, default=-0.4026)
    parser.add_argument("--service-timeout", type=float, default=30.0)
    arguments = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("rbp_reachability_map_generator", anonymous=True)
    urdf = rospy.get_param("/robot_description")
    identity = kinematic_identity(
        urdf, arguments.base_frame, arguments.tip_frame)
    limits = identity["joint_limits"]
    seeds = _seed_positions(limits, arguments.seed_count)
    radii = tuple(float(item) for item in arguments.radii.split(","))
    specifications = _specifications(radii, arguments.yaw_step_degrees)
    rospy.wait_for_service(
        "/rbp/deterministic_compute_ik", timeout=arguments.service_timeout)
    rospy.wait_for_service(
        "/check_state_validity", timeout=arguments.service_timeout)
    compute_ik = rospy.ServiceProxy(
        "/rbp/deterministic_compute_ik", GetPositionIK)
    state_validity = rospy.ServiceProxy(
        "/check_state_validity", GetStateValidity)
    pregrasp_solutions = {}

    def evaluate(specification, seed_index, phase):
        request = GetPositionIKRequest()
        request.ik_request.group_name = arguments.group
        request.ik_request.ik_link_name = arguments.tip_frame
        # Collision-aware setFromIK may restart from random states after a
        # rejected solution.  Solve deterministically from the explicit seed,
        # then apply MoveIt's planning-scene validity service separately.
        request.ik_request.avoid_collisions = False
        request.ik_request.timeout = rospy.Duration(0.0)
        names, positions = seeds[seed_index]
        if phase == "grasp" and (specification.identifier, seed_index) in \
                pregrasp_solutions:
            state = pregrasp_solutions[(specification.identifier, seed_index)]
        else:
            state = JointState(name=list(names), position=list(positions))
        request.ik_request.robot_state.joint_state = state
        request.ik_request.robot_state.is_diff = True
        target = PoseStamped()
        target.header.frame_id = arguments.base_frame
        target.header.stamp = rospy.Time.now()
        target.pose.position.x = specification.target_x
        target.pose.position.y = specification.target_y
        target.pose.position.z = (arguments.pregrasp_z if phase == "pregrasp"
                                  else arguments.grasp_z)
        quaternion = quaternion_from_euler(
            0.0, math.pi / 2.0, specification.relative_tool_yaw)
        (target.pose.orientation.x, target.pose.orientation.y,
         target.pose.orientation.z, target.pose.orientation.w) = quaternion
        request.ik_request.pose_stamped = target
        response = compute_ik(request)
        success = response.error_code.val == MoveItErrorCodes.SUCCESS
        if not success:
            return False, None
        validity_request = GetStateValidityRequest()
        validity_request.robot_state = response.solution
        validity_request.group_name = arguments.group
        validity = state_validity(validity_request)
        if not validity.valid:
            return False, None
        if phase == "pregrasp":
            pregrasp_solutions[(specification.identifier, seed_index)] = \
                response.solution.joint_state
        return True, _joint_margin(response.solution, limits)

    samples = build_reachability_samples(
        specifications, arguments.seed_count, evaluate)
    if not samples:
        raise RuntimeError("MoveIt did not find any complete RBP sample")
    document = {
        "schema_version": 1,
        "robot": {
            "model": "AUBO i5",
            "base_frame": arguments.base_frame,
            "tip_frame": arguments.tip_frame,
            "kinematic_sha256": identity["sha256"],
            "joint_limits": identity["joint_limits"],
        },
        "generation": {
            "method": "moveit_compute_ik_then_state_validity",
            "ik_solver_call": "getPositionIK_no_random_reseed",
            "collision_checking": True,
            "seed_count": arguments.seed_count,
            "urdf_sha256": hashlib.sha256(urdf.encode("utf-8")).hexdigest(),
            "group": arguments.group,
            "radii": list(radii),
            "yaw_step_degrees": arguments.yaw_step_degrees,
            "requested_sample_count": len(specifications),
            "reachable_sample_count": len(samples),
            "ros_distro": clean_metadata_text(
                rospy.get_param("/rosdistro", "unknown")),
            "moveit_core_version": clean_metadata_text(
                rospkg.RosPack().get_manifest("moveit_core").version),
            "generator_sha256": hashlib.sha256(
                pathlib.Path(__file__).read_bytes()).hexdigest(),
            "seed_strategy": "midpoint_then_halton_85_percent_joint_range",
        },
        "target_contract": {
            "orientation_mode": "side_up",
            "dimensions": [0.240, 0.115, 0.053],
            "pregrasp_z": arguments.pregrasp_z,
            "grasp_z": arguments.grasp_z,
            "tool_rpy": [0.0, math.pi / 2.0, 0.0],
        },
        "samples": samples,
    }
    output = pathlib.Path(arguments.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(document, indent=2, sort_keys=True) + "\n",
                      encoding="utf-8")
    print(json.dumps({"output": str(output), "samples": len(samples),
                      "kinematic_sha256": identity["sha256"]},
                     sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
