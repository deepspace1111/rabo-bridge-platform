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

PLAN = {'arm': ['arm_left_J1', 'arm_left_J2', 'arm_left_J3', 'arm_left_J4', 'arm_left_J5', 'arm_left_J6', 'arm_left_J7'], 'hand': ['lh_index_dip', 'lh_index_mcp_pitch', 'lh_middle_dip', 'lh_middle_mcp_pitch', 'lh_pinky_dip', 'lh_pinky_mcp_pitch', 'lh_ring_dip', 'lh_ring_mcp_pitch', 'lh_thumb_cmc_pitch', 'lh_thumb_cmc_yaw', 'lh_thumb_ip'], 'arm_limits': [[-2.28, 3.85], [-3.3, 0.17], [-2.79, 2.79], [-2.15, 2.15], [-2.79, 2.79], [-1.69, 1.69], [-1.69, 1.69]], 'effort_caps': [1000.0, 80.0, 36.0, 36.0, 36.0, 18.0, 18.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0], 'start_arm': [-0.33118495406528997, -0.06526346053579242, -1.0795399104527554, 1.236755971117, -0.8837583715591467, -1.0287107256989805, 0.501922231092401], 'start_palm': [[0.16953884821805598, 0.07657449800299856, 0.8721498133080274], [-0.040096006223364795, 0.9397533573111687, 0.019001515441628362, 0.33896147291136836]], 'start_brick': [[0.19899271496005916, 0.07885408111284209, 0.7646256161886771], [0.04916213936011936, -0.049241855034445496, 0.08826241842524474, 0.9936639619408721]], 'world_delta_m': [0.07, 0.0, 0.0], 'arm_commands': [[-0.3317029, -0.0634027, -1.0771862, 1.2445062, -0.8849255, -1.0286974, 0.500991], [-0.3332859, -0.061945, -1.0745758, 1.2406757, -0.885783, -1.0253972, 0.5017232], [-0.3348744, -0.0604785, -1.0719583, 1.2368266, -0.8866426, -1.0220909, 0.5024397], [-0.3364685, -0.059003, -1.0693337, 1.232959, -0.8875042, -1.0187786, 0.5031403], [-0.3380683, -0.0575186, -1.0667019, 1.2290725, -0.8883681, -1.0154602, 0.5038252], [-0.3396739, -0.0560253, -1.0640629, 1.2251672, -0.8892342, -1.0121357, 0.5044942], [-0.3412855, -0.0545231, -1.0614167, 1.2212428, -0.8901028, -1.0088052, 0.5051473], [-0.3429031, -0.0530119, -1.058763, 1.2172992, -0.8909738, -1.0054687, 0.5057844], [-0.344527, -0.0514916, -1.056102, 1.2133363, -0.8918474, -1.0021261, 0.5064056], [-0.3461572, -0.0499624, -1.0534334, 1.2093539, -0.8927236, -0.9987774, 0.5070109], [-0.3477938, -0.0484242, -1.0507572, 1.2053518, -0.8936026, -0.9954227, 0.5076], [-0.349437, -0.0468769, -1.0480734, 1.2013299, -0.8944845, -0.9920619, 0.5081731], [-0.3510868, -0.0453205, -1.0453819, 1.1972881, -0.8953692, -0.9886951, 0.5087301], [-0.3527435, -0.043755, -1.0426826, 1.1932261, -0.8962571, -0.9853222, 0.5092708], [-0.3544072, -0.0421804, -1.0399753, 1.1891438, -0.897148, -0.9819432, 0.5097954], [-0.3560779, -0.0405967, -1.0372601, 1.1850411, -0.8980422, -0.9785582, 0.5103036], [-0.3577558, -0.0390039, -1.0345367, 1.1809177, -0.8989396, -0.975167, 0.5107955], [-0.3594411, -0.0374019, -1.0318052, 1.1767735, -0.8998405, -0.9717698, 0.511271], [-0.3611339, -0.0357906, -1.0290655, 1.1726084, -0.900745, -0.9683664, 0.5117301], [-0.3628343, -0.0341702, -1.0263173, 1.168422, -0.901653, -0.9649569, 0.5121727], [-0.3645424, -0.0325405, -1.0235607, 1.1642143, -0.9025648, -0.9615413, 0.5125986], [-0.3662585, -0.0309015, -1.0207955, 1.159985, -0.9034803, -0.9581195, 0.513008], [-0.3679826, -0.0292533, -1.0180217, 1.155734, -0.9043998, -0.9546916, 0.5134006], [-0.3697149, -0.0275957, -1.015239, 1.1514611, -0.9053233, -0.9512574, 0.5137764], [-0.3714555, -0.0259288, -1.0124474, 1.147166, -0.906251, -0.9478171, 0.5141354], [-0.3732047, -0.0242526, -1.0096468, 1.1428485, -0.9071828, -0.9443705, 0.5144775], [-0.3749625, -0.0225669, -1.0068371, 1.1385084, -0.908119, -0.9409177, 0.5148026], [-0.3767291, -0.0208718, -1.0040181, 1.1341456, -0.9090597, -0.9374586, 0.5151106], [-0.3785046, -0.0191673, -1.0011896, 1.1297598, -0.9100049, -0.9339933, 0.5154014], [-0.3802893, -0.0174532, -0.9983517, 1.1253507, -0.9109548, -0.9305216, 0.5156749], [-0.3820832, -0.0157297, -0.9955041, 1.1209181, -0.9119094, -0.9270436, 0.5159312], [-0.3838866, -0.0139967, -0.9926466, 1.1164619, -0.912869, -0.9235592, 0.5161699], [-0.3856996, -0.012254, -0.9897793, 1.1119816, -0.9138335, -0.9200684, 0.5163912], [-0.3875223, -0.0105018, -0.9869018, 1.1074772, -0.9148031, -0.9165712, 0.5165948], [-0.3893551, -0.00874, -0.9840141, 1.1029484, -0.915778, -0.9130676, 0.5167807], [-0.3911979, -0.0069685, -0.981116, 1.0983948, -0.9167582, -0.9095574, 0.5169487], [-0.3930511, -0.0051873, -0.9782074, 1.0938163, -0.9177439, -0.9060408, 0.5170988], [-0.3949147, -0.0033963, -0.975288, 1.0892126, -0.9187351, -0.9025176, 0.5172308], [-0.3967891, -0.0015956, -0.9723578, 1.0845833, -0.919732, -0.8989878, 0.5173447], [-0.3986743, 0.0002149, -0.9694166, 1.0799282, -0.9207348, -0.8954514, 0.5174402], [-0.4005705, 0.0020352, -0.9664641, 1.075247, -0.9217435, -0.8919083, 0.5175174], [-0.4024781, 0.0038654, -0.9635002, 1.0705394, -0.9227582, -0.8883586, 0.5175759], [-0.4043971, 0.0057055, -0.9605247, 1.0658052, -0.9237792, -0.884802, 0.5176158], [-0.4063277, 0.0075556, -0.9575375, 1.0610439, -0.9248064, -0.8812387, 0.5176369], [-0.4082702, 0.0094156, -0.9545383, 1.0562553, -0.9258401, -0.8776686, 0.517639], [-0.4102248, 0.0112857, -0.9515269, 1.0514391, -0.9268804, -0.8740915, 0.5176221], [-0.4121917, 0.0131658, -0.9485032, 1.0465948, -0.9279275, -0.8705075, 0.5175858], [-0.4141711, 0.0150561, -0.9454669, 1.0417222, -0.9289813, -0.8669166, 0.5175302], [-0.4161633, 0.0169565, -0.9424177, 1.036821, -0.9300422, -0.8633186, 0.517455], [-0.4181685, 0.0188672, -0.9393556, 1.0318907, -0.9311102, -0.8597134, 0.51736], [-0.4201868, 0.020788, -0.9362802, 1.0269309, -0.9321854, -0.8561012, 0.5172452], [-0.4222186, 0.0227192, -0.9331913, 1.0219414, -0.9332681, -0.8524817, 0.5171103], [-0.4242641, 0.0246608, -0.9300888, 1.0169216, -0.9343584, -0.8488549, 0.5169551], [-0.4263236, 0.0266127, -0.9269722, 1.0118713, -0.9354564, -0.8452208, 0.5167795], [-0.4283973, 0.0285751, -0.9238414, 1.00679, -0.9365622, -0.8415793, 0.5165832], [-0.4304854, 0.0305481, -0.9206962, 1.0016772, -0.937676, -0.8379303, 0.5163661], [-0.4325883, 0.0325315, -0.9175362, 0.9965325, -0.9387981, -0.8342738, 0.516128], [-0.4347063, 0.0345256, -0.9143611, 0.9913556, -0.9399285, -0.8306096, 0.5158686], [-0.4368395, 0.0365304, -0.9111708, 0.9861458, -0.9410673, -0.8269378, 0.5155878], [-0.4389883, 0.038546, -0.9079648, 0.9809028, -0.9422149, -0.8232582, 0.5152852], [-0.441153, 0.0405723, -0.904743, 0.9756261, -0.9433713, -0.8195707, 0.5149607], [-0.443334, 0.0426095, -0.901505, 0.9703151, -0.9445366, -0.8158752, 0.5146141], [-0.4455314, 0.0446576, -0.8982504, 0.9649694, -0.9457112, -0.8121718, 0.514245], [-0.4477457, 0.0467167, -0.894979, 0.9595884, -0.9468951, -0.8084602, 0.5138533], [-0.4499771, 0.0487869, -0.8916904, 0.9541715, -0.9480886, -0.8047404, 0.5134386], [-0.452226, 0.0508683, -0.8883843, 0.9487183, -0.9492918, -0.8010123, 0.5130007], [-0.4544928, 0.0529609, -0.8850603, 0.943228, -0.9505049, -0.7972758, 0.5125393], [-0.4567778, 0.0550647, -0.8817181, 0.9377002, -0.9517281, -0.7935307, 0.5120541], [-0.4590814, 0.0571799, -0.8783572, 0.9321342, -0.9529617, -0.789777, 0.5115448], [-0.4614039, 0.0593066, -0.8749773, 0.9265294, -0.9542057, -0.7860146, 0.5110111], [-0.4637457, 0.0614448, -0.871578, 0.920885, -0.9554605, -0.7822434, 0.5104527]], 'duration_s': 7.0, 'planned_stop': None, 'minimum_joint_headroom_rad': 0.10855515179285408}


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
        if displacement>80 or 1000*(p[0][0]-start_palm[0][0])>80:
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
            passed=status=="completed" and 60.<=travel<=80. and drift<=5. and minimum>25.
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
