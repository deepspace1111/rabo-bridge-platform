"""Lower and release the currently held red brick, with no commanded XY motion."""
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

PLAN = {'arm': ['arm_left_J1', 'arm_left_J2', 'arm_left_J3', 'arm_left_J4', 'arm_left_J5', 'arm_left_J6', 'arm_left_J7'], 'hand': ['lh_index_dip', 'lh_index_mcp_pitch', 'lh_middle_dip', 'lh_middle_mcp_pitch', 'lh_pinky_dip', 'lh_pinky_mcp_pitch', 'lh_ring_dip', 'lh_ring_mcp_pitch', 'lh_thumb_cmc_pitch', 'lh_thumb_cmc_yaw', 'lh_thumb_ip'], 'arm_limits': [[-2.28, 3.85], [-3.3, 0.17], [-2.79, 2.79], [-2.15, 2.15], [-2.79, 2.79], [-1.69, 1.69], [-1.69, 1.69]], 'effort_caps': [1000.0, 80.0, 36.0, 36.0, 36.0, 18.0, 18.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0], 'start_arm': [-0.6028508510207128, 0.12179324803363269, -0.8533548770547547, 0.6702386992647713, -0.8629197791530195, -0.6751130162908958, 0.4361918927683068], 'start_palm': [[0.27825563448517243, 0.0759883919438882, 0.8734418534765677], [-0.040643506784248426, 0.9391493333549642, 0.017269685748406843, 0.34065876323581706]], 'start_brick': [[0.3048765403222468, 0.09134449628991846, 0.7702250097052], [0.15271009821618423, -0.21101595262838166, 0.13092115534295806, 0.9565623579896946]], 'world_delta_m': [0.0, 0.0, -0.021], 'cube_corner_clearance_mm': 10.60275607148033, 'finger_clearance_mm': 6.233596386810998, 'thumb_names': ['lh_thumb_cmc_pitch', 'lh_thumb_ip'], 'thumb_start_rad': [0.19084687332385625, 0.6964350105367711], 'thumb_release_rad': [0.015973943984774974, 0.45283029820951937], 'arm_commands': [[-0.6036429, 0.1245722, -0.8519087, 0.6776587, -0.8636868, -0.6750927, 0.4354421], [-0.6066715, 0.1247061, -0.859512, 0.671025, -0.8516272, -0.6745331, 0.4283281], [-0.6101906, 0.1245123, -0.8690628, 0.6644081, -0.8372651, -0.67447, 0.4206865], [-0.6133419, 0.1247192, -0.8770832, 0.6575921, -0.8246878, -0.6737746, 0.4134341], [-0.6170967, 0.124527, -0.887519, 0.6508112, -0.8092511, -0.6736831, 0.4055252], [-0.6205007, 0.1247192, -0.8964997, 0.6438276, -0.7955177, -0.6729852, 0.3979927], [-0.6245226, 0.1245298, -0.9079674, 0.6368711, -0.7788327, -0.6728601, 0.3897782], [-0.6281958, 0.1247221, -0.9179974, 0.6297034, -0.763838, -0.6721334, 0.3819436], [-0.6325257, 0.1245361, -0.9306865, 0.6225582, -0.7456805, -0.6719695, 0.3733745], [-0.6370194, 0.1243639, -0.944037, 0.6153102, -0.7267246, -0.6717653, 0.3646133], [-0.6409105, 0.1247511, -0.954942, 0.6077769, -0.7106743, -0.6706901, 0.3565286], [-0.6458075, 0.1245707, -0.9699556, 0.6003199, -0.6897262, -0.6704568, 0.3473009], [-0.6509188, 0.1244072, -0.9858675, 0.592746, -0.6676999, -0.670173, 0.3378203], [-0.655494, 0.1247518, -0.9996448, 0.5848833, -0.6482303, -0.6690979, 0.3289537], [-0.661146, 0.1245826, -1.0178608, 0.5770708, -0.6234531, -0.6687673, 0.3188405], [-0.6670957, 0.1244356, -1.0373665, 0.5691228, -0.597135, -0.668369, 0.308374], [-0.673383, 0.1243135, -1.0583479, 0.5610312, -0.5690564, -0.6678944, 0.2975066], [-0.6790112, 0.1247744, -1.076805, 0.5525897, -0.5440474, -0.6665187, 0.2874179], [-0.6862361, 0.1246307, -1.1019072, 0.5442102, -0.5110647, -0.6659848, 0.2754422], [-0.6935015, 0.1247609, -1.1274014, 0.535571, -0.4776551, -0.6649927, 0.2634196], [-0.7017513, 0.1247601, -1.1571619, 0.5268058, -0.4391493, -0.6641187, 0.2502248], [-0.7107748, 0.1248202, -1.1904132, 0.5178314, -0.3964989, -0.6630668, 0.2361081]], 'duration_s': 3.3249999999999997, 'planned_stop': {'kind': 'joint_limit_or_unreachable', 'after_mm': 21}, 'minimum_joint_headroom_rad': 0.045179810413040436}
REST_Z = .7248922


class MotionStop(Exception):
    pass


def up_coordinates(q):
    x, y, z, w = q
    return 2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)


def corner_clearance(pose):
    return pose[0][2] - .025*sum(map(abs,up_coordinates(pose[1]))) - .700


def angular_distance(a,b):
    return math.degrees(2*math.acos(min(1.,abs(sum(x*y for x,y in zip(a,b))))))


def log(**record):
    print(json.dumps(record),flush=True)


def run():
    ns = os.environ.get("ROS2_NAMESPACE","").strip("/")
    rclpy.init()
    remaps = ["--ros-args","-r",f"/tf:=/{ns}/tf","-r",f"/tf_static:=/{ns}/tf_static"] if ns else None
    node = rclpy.create_node("place_current_red_brick", namespace=ns, cli_args=remaps)
    buffer = Buffer()
    listener = TransformListener(buffer,node)
    arm_names=PLAN["arm"]
    hand_names=PLAN["hand"]
    upper_names=["lh_ring_mcp_pitch","lh_ring_dip","lh_pinky_mcp_pitch","lh_pinky_dip"]
    release_names=PLAN["thumb_names"]+upper_names
    names=arm_names+hand_names
    publishers={n:node.create_publisher(Float64,"arm_left/"+n+"/cmd",10) for n in arm_names+release_names}
    current={}
    effort={}
    brick=None
    joint_t=brick_t=0.
    samples=[]
    phase="start"
    reason=None
    moving=False
    placed=False
    retreat_ok=False
    touched_down_at=None

    def on_joints(msg):
        nonlocal joint_t
        current.update(zip(msg.name,msg.position))
        effort.update(zip(msg.name,msg.effort))
        joint_t=time.monotonic()

    def on_pose(msg):
        nonlocal brick,brick_t
        p,q=msg.pose.position,msg.pose.orientation
        brick=((p.x,p.y,p.z),(q.x,q.y,q.z,q.w))
        brick_t=time.monotonic()
        samples.append((brick_t,brick))

    node.create_subscription(JointState,"arm_left/joint_states",on_joints,qos_profile_sensor_data)
    node.create_subscription(PoseStamped,"red/prop2/pose",on_pose,qos_profile_sensor_data)

    def palm():
        transform=buffer.lookup_transform("world","r136d7b_link_2848c4d4a8",rclpy.time.Time()).transform
        p,q=transform.translation,transform.rotation
        return (p.x,p.y,p.z),(q.x,q.y,q.z,q.w)

    def command(selected,values):
        for n,v in zip(selected,values):
            publishers[n].publish(Float64(data=float(v)))

    def guard():
        if time.monotonic()-min(joint_t,brick_t)>.22:
            raise MotionStop("stale_feedback")
        for n,value,(lo,hi) in zip(arm_names,(current[n] for n in arm_names),PLAN["arm_limits"]):
            if min(value-lo,hi-value)<.028:
                raise MotionStop("arm_joint_limit:"+n)
        for n,cap in zip(names,PLAN["effort_caps"]):
            if abs(effort[n])>=.98*cap:
                raise MotionStop("joint_effort_limit:"+n)
        p=palm()
        if math.dist(p[0][:2],initial_palm[0][:2])>.005 or angular_distance(p[1],initial_palm[1])>2.:
            raise MotionStop("palm_path_limit")
        if math.dist(brick[0][:2],initial_brick[0][:2])>.045:
            raise MotionStop("brick_xy_displacement_limit")
        if phase=="lower":
            dz=p[0][2]-initial_palm[0][2]
            goal=(initial_brick[0][0],initial_brick[0][1],initial_brick[0][2]+dz)
            if math.dist(brick[0],goal)>.006 or angular_distance(brick[1],initial_brick[1])>9.:
                raise MotionStop("brick_slip_during_lowering")
            if corner_clearance(brick)<.0025:
                raise MotionStop("brick_corner_clearance_limit")
        if phase=="withdraw" and (math.dist(brick[0][:2],settled[0][:2])>.004 or abs(brick[0][2]-settled[0][2])>.003):
            raise MotionStop("brick_moved_during_withdrawal")

    def spin_for(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=min(.018,max(0.,end-time.monotonic())))
            guard()

    def interpolate(selected,points,seconds):
        nonlocal moving
        moving=True
        total=len(points)-1
        started=time.monotonic()
        while True:
            t=min(1.,(time.monotonic()-started)/seconds)
            f=t**3*(10.+t*(-15.+6.*t))
            x=f*total
            i=min(total,int(x))
            if i==total:
                q=points[-1]
            else:
                q=[a+(b-a)*(x-i) for a,b in zip(points[i],points[i+1])]
            if selected==arm_names and any(min(v-lo,hi-v)<.026 for v,(lo,hi) in zip(q,PLAN["arm_limits"])):
                raise MotionStop("next_arm_command_limit")
            command(selected,q)
            spin_for(.030)
            if t>=1.:
                return

    def flat(pose):
        return abs(pose[0][2]-REST_Z)<.003 and max(map(abs,up_coordinates(pose[1])))>.996

    def stable_table_window(seconds=1.):
        recent=[p for t,p in samples if t>=time.monotonic()-seconds]
        if not recent or len(recent)<12 or not all(flat(p) for p in recent):
            return None
        if max(math.dist(p[0],recent[0][0]) for p in recent)>.002:
            return None
        return recent[-1]

    try:
        deadline=time.monotonic()+5.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.04)
            try:
                initial_palm=palm()
            except TransformException:
                continue
            if brick and all(n in current and n in effort for n in names) and all(p.get_subscription_count() for p in publishers.values()):
                break
        else:
            raise MotionStop("start_feedback_unavailable")
        initial_brick=brick
        if (initial_brick[0][2]<.755 or math.dist(initial_brick[0],PLAN["start_brick"][0])>.004
                or angular_distance(initial_brick[1],PLAN["start_brick"][1])>4.
                or math.dist(initial_palm[0],PLAN["start_palm"][0])>.003
                or max(abs(a-current[n]) for a,n in zip(PLAN["start_arm"],arm_names))>.020):
            raise MotionStop("grasp_pose_changed")
        phase="lower"
        log(stage="start",brick_m=brick[0],corner_gap_mm=1000*corner_clearance(brick),
            planned_lower_mm=-1000*PLAN["world_delta_m"][2],planned_stop=PLAN["planned_stop"])
        points=PLAN["arm_commands"]
        interpolate(arm_names,points,PLAN["duration_s"])
        spin_for(.30)
        release_gap=corner_clearance(brick)
        if not .002<release_gap<.016:
            raise MotionStop("release_clearance_outside_plan")
        phase="release_thumb"
        log(stage=phase,brick_m=brick[0],corner_gap_mm=1000*release_gap)
        interpolate(PLAN["thumb_names"],[PLAN["thumb_start_rad"],PLAN["thumb_release_rad"]],.95)
        spin_for(1.20)
        settled=stable_table_window(.85)
        if settled is None and brick[0][2]>REST_Z+.003:
            phase="release_outer_fingers"
            # Swept finger geometry was checked at the low release pose.
            begin=[current[n]+effort[n]/20 for n in upper_names]
            target=[current[n]-delta for n,delta in zip(upper_names,(.042,.063,.055,.075))]
            interpolate(upper_names,[begin,target],.8)
            spin_for(1.25)
            settled=stable_table_window(.85)
        if settled is None:
            phase="settle"
            spin_for(2.0)
            settled=stable_table_window()
        if settled is None:
            raise MotionStop("brick_did_not_settle_on_the_table")
        placed=True
        touched_down_at=settled
        log(stage="on_table",brick_m=settled[0],tilt_deg=math.degrees(math.acos(min(1.,max(map(abs,up_coordinates(settled[1])))))))
        phase="withdraw"
        interpolate(arm_names,list(reversed(points)),2.8)
        spin_for(1.6)
        if stable_table_window() is None:
            raise MotionStop("brick_unstable_after_hand_retracted")
        retreat_ok=True
    except (MotionStop,TransformException) as exc:
        reason=str(exc)
        if moving and all(n in current for n in arm_names):
            command(arm_names,[current[n] for n in arm_names])
        log(stage="stopped",during=phase,reason=reason)
    finally:
        recent=[p for t,p in samples if t>=time.monotonic()-1.]
        if recent:
            drift=1000*max(math.dist(p[0],recent[0][0]) for p in recent)
            final=recent[-1][0]
            planar=1000*math.dist(final[:2],initial_brick[0][:2]) if "initial_brick" in locals() else None
        else:
            final,drift,planar=None,None,None
        log(stage="result",placed=placed,retreat_ok=retreat_ok,stop_reason=reason,final_brick_m=final,
            settle_drift_mm=drift,xy_shift_mm=planar,supported_at_m=touched_down_at[0] if touched_down_at else None)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if placed and retreat_ok else 1


if __name__=="__main__":
    raise SystemExit(run())
