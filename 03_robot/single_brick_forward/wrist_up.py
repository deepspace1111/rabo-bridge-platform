"""Raise the cleared hand while monitoring the brick on the table."""
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener

PLAN = {}
REST_Z = .7248922


class MotionStop(Exception):
    pass


def degrees_from_cosine(value):
    return math.degrees(math.acos(max(-1., min(1., value))))


def orientation_error(a, b):
    return 2 * degrees_from_cosine(abs(sum(x * y for x, y in zip(a, b))))


def up_projection(q):
    x, y, z, w = q
    return 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)


def run():
    ns = os.environ.get("ROS2_NAMESPACE", "").strip("/")
    remaps = ["--ros-args", "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static"] if ns else None
    rclpy.init()
    node = rclpy.create_node("verify_wrist_horizontal", namespace=ns, cli_args=remaps)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    arm = PLAN["arm"]
    names = arm + PLAN["hand"]
    publishers = {n: node.create_publisher(Float64, f"arm_left/{n}/cmd", 10) for n in arm}
    current, effort = {}, {}
    brick = None
    joint_time = brick_time = 0.
    maximum_brick_shift = 0.
    initial_palm = actual_palm = None
    moving = passed = False
    reason = None

    def on_joints(msg):
        nonlocal joint_time
        current.update(zip(msg.name, msg.position))
        effort.update(zip(msg.name, msg.effort))
        joint_time = time.monotonic()

    def on_brick(msg):
        nonlocal brick, brick_time
        p, q = msg.pose.position, msg.pose.orientation
        brick = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        brick_time = time.monotonic()

    node.create_subscription(JointState, "arm_left/joint_states", on_joints, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, "red/prop2/pose", on_brick, qos_profile_sensor_data)

    def read_palm():
        transform = buffer.lookup_transform("world", "r136d7b_link_2848c4d4a8", rclpy.time.Time()).transform
        p, q = transform.translation, transform.rotation
        return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)

    def command(values):
        for n, v in zip(arm, values):
            publishers[n].publish(Float64(data=float(v)))

    def guard(point, attitude):
        nonlocal actual_palm, maximum_brick_shift
        if time.monotonic() - min(joint_time, brick_time) > .22:
            raise MotionStop("stale_feedback")
        for n, (lo, hi) in zip(arm, PLAN["arm_limits"]):
            if min(current[n] - lo, hi - current[n]) < .028:
                raise MotionStop("arm_joint_limit:" + n)
        for n, cap in zip(names, PLAN["effort_caps"]):
            if abs(effort[n]) >= .98 * cap:
                raise MotionStop("joint_effort_limit:" + n)
        brick_shift = math.dist(brick[0], PLAN["start_brick"][0])
        maximum_brick_shift = max(maximum_brick_shift, brick_shift)
        if (brick_shift > .004 or abs(brick[0][2] - REST_Z) > .003
                or max(map(abs, up_projection(brick[1]))) < .996):
            raise MotionStop("brick_moved_on_table")
        actual_palm = read_palm()
        if math.dist(actual_palm[0], point) > .006 or orientation_error(actual_palm[1], attitude) > 4.:
            raise MotionStop("wrist_path_deviation")

    try:
        deadline = time.monotonic() + 5.
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.04)
            try:
                pose = read_palm()
            except TransformException:
                continue
            if (brick and all(n in current and n in effort for n in names)
                    and all(pub.get_subscription_count() for pub in publishers.values())):
                initial_palm = pose
                break
        if initial_palm is None:
            raise MotionStop("start_feedback_unavailable")
        if (math.dist(initial_palm[0], PLAN["start_palm"][0]) > .003
                or orientation_error(initial_palm[1], PLAN["start_palm"][1]) > 2.
                or max(abs(current[n] - q) for n, q in zip(arm, PLAN["start_arm"])) > .020):
            raise MotionStop("wrist_start_pose_changed")
        guard(*initial_palm)
        print(json.dumps({"stage": "wrist_start", "rotation_deg": PLAN["wrist_rotation_deg"],
                          "planned_rise_mm": PLAN["rise_mm"]}), flush=True)
        commands, positions, attitudes = PLAN["commands"], PLAN["positions"], PLAN["attitudes"]
        steps = len(commands) - 1
        duration = 7. + PLAN["rise_mm"] / 25.
        started = time.monotonic()
        moving = True
        while True:
            elapsed = time.monotonic() - started
            t = min(1., elapsed / duration)
            progress = steps * t ** 3 * (10. + t * (-15. + 6. * t))
            i = min(steps - 1, int(progress))
            fraction = progress - i
            command([a + fraction * (b - a) for a, b in zip(commands[i], commands[i + 1])])
            until = time.monotonic() + .025
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)
            nearest = min(steps, round(progress))
            guard(positions[nearest], attitudes[nearest])
            if elapsed > duration + 1.2:
                break
        if degrees_from_cosine(-up_projection(actual_palm[1])[0]) > 2.:
            raise MotionStop("palm_not_horizontal")
        passed = True
    except (MotionStop, TransformException) as error:
        reason = str(error)
        if moving:
            command([current[n] for n in arm])
    finally:
        print(json.dumps({
            "stage": "wrist_result", "passed": passed, "reason": reason,
            "start_palm_tilt_deg": degrees_from_cosine(-up_projection(initial_palm[1])[0]) if initial_palm else None,
            "final_palm_tilt_deg": degrees_from_cosine(-up_projection(actual_palm[1])[0]) if actual_palm else None,
            "final_brick_tilt_deg": degrees_from_cosine(max(map(abs, up_projection(brick[1])))) if brick else None,
            "maximum_brick_shift_mm": 1000. * maximum_brick_shift,
            "final_brick_m": brick[0] if brick else None,
        }), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if passed else 1
