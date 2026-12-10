"""Carry the already held red brick forward, stopping on a measured limit."""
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

PLAN = {'arm': ['arm_left_J1', 'arm_left_J2', 'arm_left_J3', 'arm_left_J4', 'arm_left_J5', 'arm_left_J6', 'arm_left_J7'], 'hand': ['lh_index_dip', 'lh_index_mcp_pitch', 'lh_middle_dip', 'lh_middle_mcp_pitch', 'lh_pinky_dip', 'lh_pinky_mcp_pitch', 'lh_ring_dip', 'lh_ring_mcp_pitch', 'lh_thumb_cmc_pitch', 'lh_thumb_cmc_yaw', 'lh_thumb_ip'], 'arm_limits': [[-2.28, 3.85], [-3.3, 0.17], [-2.79, 2.79], [-2.15, 2.15], [-2.79, 2.79], [-1.69, 1.69], [-1.69, 1.69]], 'effort_caps': [1000.0, 80.0, 36.0, 36.0, 36.0, 18.0, 18.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0], 'start_arm': [-0.46340748751777505, 0.060157146732656354, -0.8724442219367811, 0.9170014103841189, -0.9549937679622439, -0.7822509088935002, 0.5109154836284014], 'start_palm': [[0.23994422702141505, 0.07590124756902808, 0.8733661730689815], [-0.040544261696601504, 0.9391979679312505, 0.017298315589233684, 0.3405350321994235]], 'start_brick': [[0.2697691639693498, 0.0778369476234178, 0.7659347574767313], [0.0471510332913523, -0.05091763172461955, 0.08789505934843479, 0.9937095316948755]], 'world_delta_m': [0.05, 0.0, 0.0], 'requested_distance_mm': 50, 'arm_commands': [[-0.4640828, 0.0627368, -0.8707142, 0.9247059, -0.9559174, -0.7822459, 0.5099931], [-0.4664409, 0.0648803, -0.867299, 0.9190342, -0.9571743, -0.7784693, 0.5094134], [-0.4688191, 0.0670353, -0.8638639, 0.913322, -0.9584422, -0.7746837, 0.5088084], [-0.4712176, 0.0692021, -0.8604083, 0.9075685, -0.9597214, -0.770889, 0.5081779], [-0.4736371, 0.0713806, -0.8569319, 0.9017731, -0.9610121, -0.7670851, 0.5075214], [-0.476078, 0.0735709, -0.8534341, 0.8959349, -0.9623144, -0.7632718, 0.5068385], [-0.4785406, 0.0757732, -0.8499145, 0.8900533, -0.9636288, -0.759449, 0.506129], [-0.4810256, 0.0779875, -0.8463725, 0.8841272, -0.9649553, -0.7556166, 0.5053923], [-0.4835333, 0.080214, -0.8428078, 0.8781561, -0.9662943, -0.7517743, 0.504628], [-0.4860642, 0.0824528, -0.8392197, 0.8721388, -0.9676459, -0.7479222, 0.5038357], [-0.488619, 0.0847039, -0.8356078, 0.8660746, -0.9690105, -0.7440599, 0.503015], [-0.4911981, 0.0869675, -0.8319714, 0.8599625, -0.9703883, -0.7401872, 0.5021653], [-0.4938021, 0.0892438, -0.8283099, 0.8538015, -0.9717796, -0.7363042, 0.5012862], [-0.4964316, 0.0915328, -0.8246229, 0.8475906, -0.9731847, -0.7324104, 0.5003771], [-0.4990871, 0.0938347, -0.8209096, 0.8413288, -0.9746038, -0.7285059, 0.4994376], [-0.5017694, 0.0961497, -0.8171694, 0.835015, -0.9760373, -0.7245902, 0.4984671], [-0.504479, 0.0984777, -0.8134016, 0.828648, -0.9774855, -0.7206633, 0.4974649], [-0.5072165, 0.1008192, -0.8096055, 0.8222266, -0.9789487, -0.7167249, 0.4964306], [-0.5107059, 0.1024874, -0.8083397, 0.8159294, -0.9774313, -0.7138834, 0.4946624], [-0.5142134, 0.1041732, -0.8070592, 0.8095726, -0.9759209, -0.7110176, 0.4928714], [-0.5177388, 0.1058779, -0.8057602, 0.8031547, -0.9744214, -0.7081256, 0.491058], [-0.5212811, 0.1076031, -0.804437, 0.7966737, -0.9729392, -0.7052046, 0.489223], [-0.5248383, 0.1093519, -0.8030792, 0.7901277, -0.9714856, -0.7022503, 0.4873685], [-0.5279121, 0.1116042, -0.7998338, 0.7833906, -0.9722194, -0.6984968, 0.4859814], [-0.5310136, 0.1138741, -0.7965526, 0.776588, -0.9729761, -0.6947234, 0.4845629], [-0.5341437, 0.1161622, -0.7932344, 0.7697183, -0.9737563, -0.6909297, 0.4831121], [-0.5373031, 0.1184688, -0.7898776, 0.7627796, -0.9745613, -0.6871149, 0.4816283], [-0.5404927, 0.1207943, -0.7864807, 0.75577, -0.975392, -0.6832786, 0.4801106], [-0.5437135, 0.1231393, -0.783042, 0.7486878, -0.9762495, -0.67942, 0.4785583], [-0.5475561, 0.1249152, -0.7819256, 0.741678, -0.9744084, -0.676462, 0.4763952], [-0.5535918, 0.1245687, -0.7895203, 0.735131, -0.9625026, -0.6768319, 0.4720735], [-0.5591795, 0.1247334, -0.7952922, 0.7283855, -0.9526795, -0.6763945, 0.4681679], [-0.5653731, 0.1243849, -0.8034693, 0.7217022, -0.9400493, -0.6767545, 0.463634], [-0.5708883, 0.1247583, -0.8088954, 0.7147563, -0.9305877, -0.6759784, 0.4597566], [-0.5772605, 0.1244013, -0.8177446, 0.7079291, -0.9171283, -0.6763372, 0.4549881], [-0.5829503, 0.1247581, -0.823822, 0.7008318, -0.9068727, -0.675574, 0.4508911], [-0.5895215, 0.1243932, -0.8334342, 0.6938519, -0.8924751, -0.6759289, 0.4458628], [-0.5953756, 0.1247611, -0.8401313, 0.6865859, -0.8814602, -0.675134, 0.4415534], [-0.6021709, 0.124388, -0.850619, 0.6794431, -0.86599, -0.675483, 0.4362347], [-0.6082151, 0.1247638, -0.8580537, 0.6719981, -0.8540769, -0.6746592, 0.4316826], [-0.6152652, 0.1243825, -0.8695557, 0.6646812, -0.8373685, -0.6749999, 0.4260361], [-0.6215271, 0.1247668, -0.8778563, 0.6570445, -0.8244058, -0.674144, 0.4212088], [-0.6288704, 0.124377, -0.8905472, 0.6495408, -0.806251, -0.6744733, 0.4151877], [-0.6353849, 0.1247699, -0.8998788, 0.6416982, -0.7920438, -0.6735818, 0.4100432], [-0.6430702, 0.1243716, -0.9139824, 0.6339932, -0.7721764, -0.6738956, 0.4035882], [-0.6498826, 0.1247734, -0.9245598, 0.6259283, -0.7564716, -0.6729644, 0.3980724], [-0.657974, 0.1243662, -0.9403699, 0.6180052, -0.7345421, -0.6732574, 0.3911057], [-0.6651444, 0.1247772, -0.9524794, 0.6096993, -0.7170021, -0.6722806, 0.3851466], [-0.6737283, 0.1243611, -0.9703937, 0.6015385, -0.6925372, -0.6725453, 0.3775629], [-0.6813399, 0.1247815, -0.9844309, 0.5929697, -0.6726955, -0.6715153, 0.3710608], [-0.6905383, 0.1243562, -1.0050094, 0.5845482, -0.6450291, -0.6717412, 0.3627119]], 'duration_s': 5.0, 'planned_stop': None, 'minimum_joint_headroom_rad': 0.045084845468108425}


class MotionStop(Exception):
    pass


def rotate(q, v):
    x, y, z, w = q
    a, b, c = v
    u = (y*c-z*b, z*a-x*c, x*b-y*a)
    return (a+2*(w*u[0]+y*u[2]-z*u[1]),
            b+2*(w*u[1]+z*u[0]-x*u[2]),
            c+2*(w*u[2]+x*u[1]-y*u[0]))


def relative(palm, brick):
    p, (x, y, z, w) = palm
    return rotate((-x, -y, -z, w), [a-b for a, b in zip(brick, p)])


def angle_between(a, b):
    dot = abs(sum(x*y for x,y in zip(a,b)))
    return math.degrees(2*math.acos(min(1., dot)))


def main():
    ns = os.environ.get("ROS2_NAMESPACE", "").strip("/")
    rclpy.init()
    remaps = ["--ros-args", "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static"] if ns else None
    node = rclpy.create_node("verify_forward_single_brick_carry", namespace=ns, cli_args=remaps)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pubs = [node.create_publisher(Float64, "arm_left/"+joint+"/cmd", 10) for joint in PLAN["arm"]]
    joints = {}
    efforts = {}
    brick = None
    joint_at = brick_at = 0.
    joint_sequence = 0
    last_effort_sequence = 0
    limit_frames = 0
    trace = []
    max_effort = {}
    last_command = None
    status = "completed"
    moving = False

    def receive_joints(msg):
        nonlocal joint_at, joint_sequence
        joints.update(zip(msg.name, msg.position))
        efforts.update(zip(msg.name, msg.effort))
        joint_at = time.monotonic()
        joint_sequence += 1

    def receive_brick(msg):
        nonlocal brick, brick_at
        p, q = msg.pose.position, msg.pose.orientation
        brick = ((p.x,p.y,p.z),(q.x,q.y,q.z,q.w))
        brick_at = time.monotonic()

    node.create_subscription(JointState, "arm_left/joint_states", receive_joints, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, "red/prop2/pose", receive_brick, qos_profile_sensor_data)

    def palm():
        transform = buffer.lookup_transform("world", "r136d7b_link_2848c4d4a8", rclpy.time.Time()).transform
        p, q = transform.translation, transform.rotation
        return (p.x,p.y,p.z),(q.x,q.y,q.z,q.w)

    def send(q):
        for publisher, value in zip(pubs, q):
            publisher.publish(Float64(data=value))

    def arm_pose():
        return [joints[n] for n in PLAN["arm"]]

    def observe(stage):
        nonlocal limit_frames, last_effort_sequence
        now = time.monotonic()
        if min(joint_at, brick_at) < now-.22:
            raise MotionStop("feedback_timeout")
        p = palm()
        xyz, quat = brick
        q = arm_pose()
        drift = 1000*math.dist(relative(p, xyz), offset)
        yaw = angle_between(p[1], start_palm[1])
        brick_angle = angle_between(quat, start_brick[1])
        displacement = 1000*(xyz[0]-start_brick[0][0])
        rise = 1000*(xyz[2]-.7248922)
        trace.append([round(now-start_time, 4),stage,[round(v,6) for v in xyz],
                      [round(v,6) for v in p[0]],drift,rise,yaw,brick_angle])
        for name in required:
            max_effort[name] = max(max_effort.get(name,0.), abs(efforts[name]))
        joint_limit = next((name for name,v,(lo,hi) in zip(PLAN["arm"],q,PLAN["arm_limits"])
                            if min(v-lo,hi-v) < .028), None)
        if joint_limit:
            raise MotionStop("joint_limit:"+joint_limit)
        at_limit = [name for name,cap in zip(required,PLAN["effort_caps"])
                    if abs(efforts[name]) >= .98*cap]
        if joint_sequence != last_effort_sequence:
            limit_frames = limit_frames+1 if at_limit else 0
            last_effort_sequence = joint_sequence
        if limit_frames>=2:
            raise MotionStop("effort_limit:"+",".join(at_limit))
        max_travel = PLAN["requested_distance_mm"] + 5.
        if displacement>max_travel or 1000*(p[0][0]-start_palm[0][0])>max_travel:
            raise MotionStop("forward_travel_limit")
        if not 25 < rise:
            raise MotionStop("brick_height_limit")
        if drift>5.0:
            raise MotionStop("brick_relative_slip_limit")
        if yaw>2.0 or abs(p[0][2]-start_palm[0][2])>.004 or abs(p[0][1]-start_palm[0][1])>.005:
            raise MotionStop("palm_path_limit")
        if brick_angle>9.0:
            raise MotionStop("brick_rotation_limit")
        if last_command and max(abs(a-b) for a,b in zip(q,last_command))>.035:
            raise MotionStop("arm_tracking_limit")

    required = PLAN["arm"]+PLAN["hand"]
    try:
        deadline = time.monotonic()+5
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.035)
            try:
                start_palm = palm()
            except TransformException:
                continue
            if brick and all(n in joints and n in efforts for n in required) and all(p.get_subscription_count() for p in pubs):
                break
        else:
            raise MotionStop("pose_or_effort_unavailable")
        start_brick = brick
        if (start_brick[0][2] < .755 or math.dist(start_brick[0], PLAN["start_brick"][0])>.004
                or max(abs(a-b) for a,b in zip(arm_pose(),PLAN["start_arm"]))>.020
                or math.dist(start_palm[0],PLAN["start_palm"][0])>.003):
            raise MotionStop("grasp_or_start_pose_changed")
        offset = relative(start_palm, start_brick[0])
        start_time = time.monotonic()
        check_until = start_time+.45
        while time.monotonic()<check_until:
            rclpy.spin_once(node, timeout_sec=.02)
            observe("ready")
        points = PLAN["arm_commands"]
        duration = PLAN["duration_s"]
        print(json.dumps({"phase":"forward_carry_start","brick_world_m":start_brick[0],
                          "palm_world_m":start_palm[0],"target_forward_mm":1000*PLAN["world_delta_m"][0],
                          "planned_stop":PLAN["planned_stop"]}),flush=True)
        moving = True
        begin=time.monotonic()
        next_command=begin
        while True:
            rclpy.spin_once(node, timeout_sec=.012)
            observe("move")
            now=time.monotonic()
            if now<next_command:
                continue
            t=min(1.,(now-begin)/duration)
            fraction=t**3*(10.+t*(-15.+6.*t))
            index=(len(points)-1)*fraction
            base=int(index)
            if base+1<len(points):
                last_command=[a+(b-a)*(index-base) for a,b in zip(points[base],points[base+1])]
            else:
                last_command=points[-1]
            if not all(lo+.027 < u < hi-.027 for u,(lo,hi) in zip(last_command,PLAN["arm_limits"])):
                raise MotionStop("next_command_joint_limit")
            send(last_command)
            if t>=1.:
                break
            next_command=now+.032
        end=time.monotonic()+2.
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.02)
            observe("end_hold")
        if PLAN["planned_stop"]:
            status=PLAN["planned_stop"]["kind"]
    except (MotionStop, TransformException) as error:
        status=str(error)
        if moving and all(n in joints for n in PLAN["arm"]):
            # Hold the arm where it has reached. Leave the finger commands alone.
            stopped=arm_pose()
            end=time.monotonic()+.45
            while time.monotonic()<end:
                send(stopped)
                rclpy.spin_once(node,timeout_sec=.035)
            if trace and brick:
                try:
                    p=palm()
                    xyz=brick[0]
                    trace.append([round(time.monotonic()-start_time,4),"stop",list(xyz),list(p[0]),
                                  1000*math.dist(relative(p,xyz),offset),1000*(xyz[2]-.7248922),
                                  angle_between(p[1],start_palm[1]),angle_between(brick[1],start_brick[1])])
                except TransformException:
                    pass
    finally:
        if trace:
            start, finish = trace[0], trace[-1]
            drift=max(r[4] for r in trace)
            minimum=min(r[5] for r in trace)
            travel=1000*(finish[2][0]-start[2][0])
            palm_travel=1000*(finish[3][0]-start[3][0])
            at_distance = abs(travel - PLAN["requested_distance_mm"]) <= 3.
            passed=status=="completed" and at_distance and drift<=5. and minimum>25.
            print(json.dumps({"phase":"forward_carry","stop_reason":status,"brick_forward_mm":travel,
                              "palm_forward_mm":palm_travel,"min_brick_rise_mm":minimum,
                              "max_brick_relative_drift_mm":drift,"maximum_wrist_angle_change_deg":max(r[6] for r in trace),
                              "final_brick_world_m":finish[2],"final_palm_world_m":finish[3],
                              "max_brick_rotation_deg":max(r[7] for r in trace),"max_effort_nm":max_effort,"passed":passed}),flush=True)
            show=trace[::max(1,len(trace)//110)]
            if show[-1] is not finish:
                show.append(finish)
            print(json.dumps({"carry_trace":show},separators=(",",":")),flush=True)
        else:
            passed=False
            print(json.dumps({"phase":"forward_carry","stop_reason":status,"passed":False}),flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if passed else 1


if __name__=="__main__":
    raise SystemExit(main())
