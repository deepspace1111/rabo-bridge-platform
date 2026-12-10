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

PLAN = {'arm': ['arm_left_J1', 'arm_left_J2', 'arm_left_J3', 'arm_left_J4', 'arm_left_J5', 'arm_left_J6', 'arm_left_J7'], 'hand': ['lh_index_dip', 'lh_index_mcp_pitch', 'lh_middle_dip', 'lh_middle_mcp_pitch', 'lh_pinky_dip', 'lh_pinky_mcp_pitch', 'lh_ring_dip', 'lh_ring_mcp_pitch', 'lh_thumb_cmc_pitch', 'lh_thumb_cmc_yaw', 'lh_thumb_ip'], 'arm_limits': [[-2.28, 3.85], [-3.3, 0.17], [-2.79, 2.79], [-2.15, 2.15], [-2.79, 2.79], [-1.69, 1.69], [-1.69, 1.69]], 'effort_caps': [1000.0, 80.0, 36.0, 36.0, 36.0, 18.0, 18.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0], 'start_arm': [-0.6684672102204996, 0.12182716216847152, -1.0460111496414595, 0.5605297091156862, -0.5872101256810367, -0.6682043757288153, 0.30558953234381747], 'start_palm': [[0.278301070867437, 0.07547482719857192, 0.8584554458872741], [-0.040269559979106404, 0.9390354996471251, 0.01655912547394985, 0.34105203166833836]], 'start_brick': [[0.2808925597730338, 0.10778665185836317, 0.7248921973939136], [-0.5078975416054634, -0.49197570664632206, 0.49197592067223683, 0.5078973171613377]], 'world_delta_m': [0.0, 0.0, -0.021], 'cube_corner_clearance_mm': 10.60275607148033, 'finger_clearance_mm': 6.233596386810998, 'thumb_names': ['lh_thumb_cmc_pitch', 'lh_thumb_ip'], 'thumb_start_rad': [0.19084687332385625, 0.6964350105367711], 'thumb_release_rad': [0.015973943984774974, 0.45283029820951937], 'arm_commands': [[-0.6692423, 0.1242673, -1.0443637, 0.5661062, -0.5877239, -0.6681743, 0.3050829], [-0.6663164, 0.1225638, -1.0370073, 0.5747144, -0.5994245, -0.6713505, 0.3120184], [-0.6642616, 0.1204456, -1.0331095, 0.5833293, -0.6069752, -0.675139, 0.3179579], [-0.6603782, 0.1195102, -1.0219835, 0.5913995, -0.6232713, -0.677143, 0.3260578], [-0.6557029, 0.1191877, -1.0078041, 0.5991336, -0.6432743, -0.6782025, 0.335091], [-0.65199, 0.1183931, -0.9974538, 0.6069128, -0.6586757, -0.6799563, 0.3430149], [-0.6497558, 0.1167483, -0.992882, 0.6148678, -0.6671236, -0.6829908, 0.3492455], [-0.6483618, 0.1146347, -0.9914899, 0.6228714, -0.6717367, -0.6867381, 0.3545273], [-0.6476676, 0.112135, -0.9926418, 0.6309005, -0.6732632, -0.6910795, 0.3590228], [-0.6469717, 0.109701, -0.9936267, 0.6388048, -0.6749761, -0.6953253, 0.3635407], [-0.6458796, 0.1075849, -0.9930027, 0.6465004, -0.6786352, -0.6990848, 0.368537], [-0.6452324, 0.1052413, -0.9938942, 0.6541797, -0.6804387, -0.7032, 0.3730396], [-0.6444565, 0.1030387, -0.9941877, 0.661718, -0.6829618, -0.7071007, 0.3777109], [-0.6438237, 0.1007998, -0.9948738, 0.6691804, -0.6849945, -0.7110622, 0.3822368], [-0.6433557, 0.0985092, -0.9960192, 0.6765754, -0.686452, -0.71511, 0.3865913], [-0.6429214, 0.0962497, -0.9971556, 0.6838768, -0.687908, -0.7191144, 0.3909262]], 'duration_s': 2.8, 'planned_stop': {'kind': 'joint_limit_or_unreachable', 'after_mm': 21}, 'minimum_joint_headroom_rad': 0.045179810413040436, 'mode': 'withdraw_only'}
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
        if PLAN.get("mode")=="withdraw_only":
            spin_for(1.1)
            settled=stable_table_window()
            if settled is None or math.dist(initial_brick[0],PLAN["start_brick"][0])>.003:
                raise MotionStop("brick_is_not_stably_supported")
            if max(abs(a-current[n]) for a,n in zip(PLAN["start_arm"],arm_names))>.020:
                raise MotionStop("withdrawal_start_pose_changed")
            placed=True
            touched_down_at=settled
            phase="withdraw"
            interpolate(arm_names,PLAN["arm_commands"],PLAN["duration_s"])
            spin_for(1.6)
            if stable_table_window() is None or palm()[0][2]-initial_palm[0][2]<.012:
                raise MotionStop("table_or_withdrawal_verification_failed")
            retreat_ok=True
            log(stage="arm_clear",retreat_mm=1000*(palm()[0][2]-initial_palm[0][2]))
            return 0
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
