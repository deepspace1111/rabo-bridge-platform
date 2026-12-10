"""Replay the recorded one-brick physical pickup in the official simulator."""
import argparse
import base64
import json
import math
import os
import struct
import time
import zlib

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from rabo_robolib import LbotDualArm
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

NAMES = ['arm_left_J1', 'arm_left_J2', 'arm_left_J3', 'arm_left_J4', 'arm_left_J5', 'arm_left_J6', 'arm_left_J7', 'lh_thumb_cmc_yaw', 'lh_thumb_cmc_pitch', 'lh_thumb_ip', 'lh_index_mcp_pitch', 'lh_index_dip', 'lh_middle_mcp_pitch', 'lh_middle_dip', 'lh_ring_mcp_pitch', 'lh_ring_dip', 'lh_pinky_mcp_pitch', 'lh_pinky_dip']
WAYPOINTS = [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.003152512135857294, -0.7436479159743316, -0.23941722571742569, 0.3423615570728677, -0.08328763399082367, -0.4440347653127238, 0.014140749770933693], [-0.368028618041711, -0.6662692217755627, -0.3402823286641367, 0.8344436606779448, -0.422182008046997, -0.843514203726693, 0.1499936125696209], [-0.258434, -0.36352, -0.770209, 1.483953, -0.974214, -0.754775, 0.721133]]
TRACK = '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'
ROWS = tuple(struct.iter_unpack("<H18h", zlib.decompress(base64.b64decode(TRACK))))


def norm_delta(a, b):
    return max(abs(x-y) for x,y in zip(a,b))


def log(**row):
    print(json.dumps(row), flush=True)


def run():
    opt=argparse.ArgumentParser()
    opt.add_argument("--rate",type=float,default=1.)
    opt.add_argument("--stop-before-grasp",action="store_true")
    opt.add_argument("--hold-at-mm",type=float)
    args=opt.parse_args()
    namespace=os.environ.get("ROS2_NAMESPACE","").strip("/")
    robot=LbotDualArm(mode='sim')
    if not rclpy.ok():
        rclpy.init()
    node=rclpy.create_node("single_brick_physical_replay",namespace=namespace)
    pubs=[node.create_publisher(Float64,"arm_left/"+name+"/cmd",10) for name in NAMES]
    reset=node.create_client(Trigger,"reset")
    latest={}
    brick=[]
    joint_samples=0
    brick_samples=0

    def update_joints(msg):
        nonlocal joint_samples
        latest.update(zip(msg.name,msg.position))
        joint_samples+=1

    def update_brick(msg):
        nonlocal brick_samples
        p=msg.pose.position
        brick[:]=p.x,p.y,p.z
        brick_samples+=1

    node.create_subscription(JointState,"arm_left/joint_states",update_joints,qos_profile_sensor_data)
    node.create_subscription(PoseStamped,"red/prop2/pose",update_brick,qos_profile_sensor_data)

    def send(q):
        for pub,value in zip(pubs,q):
            pub.publish(Float64(data=float(value)))

    def advance(until):
        while time.monotonic() < until:
            rclpy.spin_once(node,timeout_sec=min(.012,max(0.,until-time.monotonic())))

    def hold(q,duration,record=False):
        end=time.monotonic()+duration
        observations=[]
        while time.monotonic()<end:
            send(q)
            advance(min(end,time.monotonic()+.035))
            if record:
                observations.append((list(brick),[latest[n] for n in NAMES[:7]]))
        return observations

    try:
        end=time.monotonic()+6
        while time.monotonic()<end:
            if brick and all(n in latest for n in NAMES) and all(p.get_subscription_count() for p in pubs):
                break
            rclpy.spin_once(node,timeout_sec=.1)
        else:
            raise RuntimeError("Position feedback and joint command topics did not connect")
        if not reset.wait_for_service(timeout_sec=3.):
            raise RuntimeError("Scene reset service unavailable")
        future=reset.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node,future,timeout_sec=4.)
        if not future.done() or not future.result().success:
            raise RuntimeError("Scene reset failed")
        advance(time.monotonic()+1.0)
        origin=list(brick)
        initial_arm=[latest[n] for n in NAMES[:7]]
        if norm_delta(initial_arm,WAYPOINTS[0])>.05 or math.dist(origin,(.2,.08,.7249))>.008:
            raise RuntimeError(f"Unexpected starting state {initial_arm}, {origin}")
        opened=[v*.0001 for v in ROWS[0][8:]]
        command=initial_arm+opened
        robot.left_hand.move_joints([.2,0.,0.,0.,0.,0.],blocking=False)
        hold(initial_arm,1.4)
        log(stage="opened",xyz=origin,actual=[latest[n] for n in NAMES[7:]],target=opened)
        if norm_delta([latest[n] for n in NAMES[7:]],opened)>.12:
            robot.left_hand.move_joints([.2,0.,0.,0.,0.,0.],blocking=False)
            hold(initial_arm,1.4)
        for index,destination in enumerate(WAYPOINTS[1:],1):
            from_q=[latest[n] for n in NAMES[:7]]
            duration=max(.38,norm_delta(from_q,destination)/.44)
            count=math.ceil(duration/.040)
            for step in range(1,count+1):
                blend=.5-.5*math.cos(math.pi*step/count)
                command=[start+(finish-start)*blend for start,finish in zip(from_q,destination)]
                send(command)
                advance(time.monotonic()+duration/count)
            command=list(destination)
            hold(command,.35)
            error=norm_delta([latest[n] for n in NAMES[:7]],destination)
            log(stage="transit",waypoint=index,arm_error_rad=error,brick_xyz=list(brick))
            if error>.045 or math.dist(origin,brick)>.020:
                raise RuntimeError("Checked transit did not reach the requested pose")
        robot.left_hand.move_joints([.2,0.,0.,0.,0.,0.],blocking=False)
        hold(command,1.2)
        open_error=norm_delta([latest[n] for n in NAMES[7:]],opened)
        log(stage="ready",arm=[latest[n] for n in NAMES[:7]],hand=[latest[n] for n in NAMES[7:]],open_error_rad=open_error)
        if args.stop_before_grasp:
            return 0
        if open_error>.16:
            raise RuntimeError(f"Hand was still outside the reference open pose ({open_error:.3f} rad)")
        peak=0.
        final=None
        epoch=time.monotonic()
        previous=joint_samples
        for index,(elapsed,*controls) in enumerate(ROWS):
            hand_started=elapsed>=6830
            send([q*.0001 for q in (controls if hand_started else controls[:7])])
            if index+1<len(ROWS):
                advance(epoch+ROWS[index+1][0]*.001/args.rate)
            else:
                advance(time.monotonic()+.040)
            rise=1000*(brick[2]-origin[2])
            peak=max(peak,rise)
            if args.hold_at_mm is not None and elapsed>=11550 and rise>=args.hold_at_mm:
                final=[q*.0001 for q in controls]
                log(stage="low_hold_start",elapsed_ms=elapsed,brick_rise_mm=rise)
                break
            if index%30==0:
                log(stage="replay",elapsed_ms=elapsed,brick_xyz=list(brick),
                    arm_error_rad=norm_delta([latest[n] for n in NAMES[:7]],[q*.0001 for q in controls[:7]]),
                    hand_error_rad=norm_delta([latest[n] for n in NAMES[7:]],[q*.0001 for q in controls[7:]]))
                if elapsed>1000 and joint_samples==previous:
                    raise RuntimeError("Joint feedback stopped during pickup")
                previous=joint_samples
        if final is None:
            final=[q*.0001 for q in ROWS[-1][1:]]
        old=brick_samples
        held=hold(final,2.,record=True)
        poses=[p for p,_ in held]
        minimum=1000*(min(p[2] for p in poses)-origin[2])
        drift=1000*max(math.dist(p,poses[0]) for p in poses)
        wrist_variation=max(norm_delta(joints,held[0][1]) for _,joints in held)
        passed=minimum>=35. and drift<=3. and wrist_variation<=.025 and brick_samples>old+10
        log(stage="hold",peak_rise_mm=peak,min_hold_rise_mm=minimum,hold_drift_mm=drift,
            hold_arm_variation_rad=wrist_variation,brick_xyz=poses[-1],passed=passed)
        return 0 if passed else 1
    finally:
        node.destroy_node()
        robot.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(run())
