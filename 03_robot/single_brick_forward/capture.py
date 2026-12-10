"""Read the simulator state needed to plan a carry. No commands are published."""
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

namespace = os.environ.get("ROS2_NAMESPACE", "").strip("/")
rclpy.init()
remaps = ["--ros-args", "-r", f"/tf:=/{namespace}/tf", "-r", f"/tf_static:=/{namespace}/tf_static"] if namespace else None
node = rclpy.create_node("capture_single_brick_carry_start", namespace=namespace, cli_args=remaps)
buffer = Buffer()
listener = TransformListener(buffer, node)
joints = {}
effort = {}
bricks = {}
target_samples = []
subscriptions = []
source = f"/{namespace}/" if namespace else "/"


def record_joints(message):
    joints.update(zip(message.name, message.position))
    effort.update(zip(message.name, message.effort))


def record_brick(name, message):
    p = message.pose.position
    q = message.pose.orientation
    bricks[name] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    if name == "prop2":
        target_samples.append(bricks[name][0])


subscriptions.append(node.create_subscription(JointState, "arm_left/joint_states", record_joints, qos_profile_sensor_data))
deadline = time.monotonic() + 4
found = set()
initial_deadline = deadline
maximum_deadline = initial_deadline + 6.
while time.monotonic() < maximum_deadline:
    if time.monotonic() >= initial_deadline:
        latest = target_samples[-35:]
        if len(latest) >= 25 and max(math.dist(p, latest[0]) for p in latest) < .002:
            break
    if len(found) < 10:
        for topic, kinds in node.get_topic_names_and_types():
            name = topic.removeprefix(source).split("/")
            if topic.startswith(source) and len(name) == 3 and name[1].startswith("prop2") and name[2] == "pose" and "geometry_msgs/msg/PoseStamped" in kinds and topic not in found:
                found.add(topic)
                subscriptions.append(node.create_subscription(PoseStamped, topic, lambda m, n=name[1]: record_brick(n, m), qos_profile_sensor_data))
    rclpy.spin_once(node, timeout_sec=.05)
pose = None
try:
    transform = buffer.lookup_transform("world", "r136d7b_link_2848c4d4a8", rclpy.time.Time()).transform
    p, q = transform.translation, transform.rotation
    pose = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
except TransformException:
    pass
current = target_samples[-35:]
drift = max((math.dist(p, current[0]) for p in current), default=0.0)
held = len(current) >= 25 and min(p[2] for p in current) > .755 and drift < .002
print(json.dumps({"palm": pose, "joints": joints, "joint_effort_nm": effort, "bricks": bricks,
                  "brick_drift_mm": 1000 * drift, "held": held}), flush=True)
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if pose and len(bricks) == 10 and joints and held else 1)
