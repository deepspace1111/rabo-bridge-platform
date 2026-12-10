"""Plan straight down to a verified release clearance above the table."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

work = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--start", type=Path, default=work / "forward_continue_held_state.json")
parser.add_argument("--output", type=Path, default=work / "place_current_plan.json")
args = parser.parse_args()
state = json.loads(args.start.read_text())
if not state["held"]:
    raise SystemExit("No held brick")
model = mj.MjModel.from_xml_path("01_scene/scene_original.xml")
data = mj.MjData(model)
arm_names = [f"arm_left_J{i}" for i in range(1, 8)]
arm_joints = [model.joint(name) for name in arm_names]
indices = [joint.qposadr.item() for joint in arm_joints]
limits = np.array([joint.range for joint in arm_joints])
scene = ElementTree.parse("01_scene/scene_original.xml")
actuator_limits = [tuple(map(float, scene.find(f".//joint[@name='{name}']").get("actuatorfrcrange").split())) for name in arm_names]
effort_caps = [abs(r[1]) for r in actuator_limits]
hand_names = sorted(n for n in state["joints"] if n.startswith("lh_"))
effort_caps.extend(model.actuator(n).forcerange[1] for n in hand_names)
bias = np.array([2 * state["joint_effort_nm"][n] / model.actuator(n).gainprm[0] for n in arm_names])
pad = 0.045
lower, upper = limits.T
low, high = lower + pad - bias, upper - pad - bias
palm = model.body("r136d7b_link_2848c4d4a8").id
cube = model.body("prop2").id
start = np.array([state["joints"][name] for name in arm_names])
data.qpos[indices] = start
for name in hand_names:
    data.qpos[model.joint(name).qposadr.item()] = state["joints"][name]
for name, (p, q) in state["bricks"].items():
    address = model.joint(name).qposadr.item()
    data.qpos[address:address + 7] = (*p, q[3], *q[:3])
mj.mj_kinematics(model, data)
position = data.xpos[palm].copy()
rotation = data.xmat[palm].reshape(3, 3).copy()
if np.linalg.norm(position - state["palm"][0]) > .002:
    raise SystemExit("Local hand pose does not agree with platform TF")
left_body = np.array([model.body(i).name.startswith(("r136d7b", "r412d23"))
                      for i in range(model.nbody)])
cube_q = model.joint("prop2").qposadr.item()
cube_xyz = data.qpos[cube_q:cube_q + 3].copy()
hand_geoms = [g for g in range(model.ngeom) if model.geom_contype[g]
              and model.body(model.geom_bodyid[g]).name.startswith("r136d7b")]
table_height = .700
thumb_names = ("lh_thumb_cmc_pitch", "lh_thumb_ip")
thumb_open = np.array([state["joints"][n] for n in thumb_names])
thumb_indices = [model.joint(n).qposadr.item() for n in thumb_names]
thumb_unload = np.array([state["joint_effort_nm"][n] / model.actuator(n).gainprm[0] for n in thumb_names])
thumb_release = thumb_open - np.array([.155, .238])
cube_rot = Rotation.from_quat(state["bricks"]["prop2"][1]).as_matrix()
cube_clearance = cube_xyz[2] - .025*np.abs(cube_rot[2]).sum() - table_height


def lowest_finger():
    heights=[]
    for g in hand_geoms:
        mesh=model.geom_dataid[g]
        if mesh<0:
            continue
        index=model.mesh_vertadr[mesh]
        vertices=model.mesh_vert[index:index+model.mesh_vertnum[mesh]]
        rotation=data.geom_xmat[g].reshape(3,3)
        heights.append(float(np.min(vertices@rotation[2])+data.geom_xpos[g,2]))
    return min(heights)

mj.mj_fwdPosition(model,data)
initial_finger_clearance = lowest_finger() - table_height
drop_limit = max(0, int(1000 * min(initial_finger_clearance-.003, cube_clearance-.004)))
direction = np.array([0., 0., -drop_limit / 1000])


def pose_at(target, seed):
    def error(q):
        data.qpos[indices] = q
        mj.mj_kinematics(model, data)
        got = data.xmat[palm].reshape(3, 3)
        angular = .5 * sum(np.cross(got[:, k], rotation[:, k]) for k in range(3))
        return np.r_[5 * (data.xpos[palm] - target), angular, .00018 * (q - seed)]

    result = least_squares(error, np.clip(seed, low + .00001, high - .00001), bounds=(low, high), max_nfev=60)
    residual = error(result.x)
    if np.linalg.norm(residual[:3]) > .0005 or np.linalg.norm(residual[3:6]) > .002:
        return None
    return result.x


def obstruction():
    for contact in data.contact:
        a, b = (model.geom_bodyid[g] for g in contact.geom)
        if contact.dist >= -.0006:
            continue
        left_count = int(left_body[a]) + int(left_body[b])
        on_cube = cube in (a, b)
        if (left_count == 1 and not on_cube) or (on_cube and left_count == 0):
            return [model.body(a).name, model.body(b).name, 1000 * contact.dist]
    return None


mj.mj_fwdPosition(model, data)
if obstruction():
    print("Measured start geometry", obstruction(), flush=True)
    raise SystemExit("Cannot safely start the modeled carry")
commands = [(start + bias).tolist()]
goal = [0., 0., 0.]
reason = None
seed = start
for i in range(1, drop_limit + 1):
    delta = direction * (i / drop_limit)
    q = pose_at(position + delta, seed)
    if q is None or np.max(np.abs(q - seed)) > .045:
        reason = {"kind": "joint_limit_or_unreachable", "after_mm": i - 1}
        break
    data.qpos[cube_q:cube_q + 3] = cube_xyz + delta
    mj.mj_fwdPosition(model, data)
    contact = obstruction()
    if lowest_finger() - table_height < .0026:
        reason = {"kind": "finger_clearance", "after_mm": i - 1}
        break
    if contact:
        reason = {"kind": "model_contact", "after_mm": i - 1, "contact": contact}
        break
    commands.append((q + bias).tolist())
    seed = q
    goal = delta.tolist()
if len(commands) < 2 or cube_clearance + goal[2] > .016:
    raise SystemExit(f"No low release point at this pose: {reason}, plan ended {1000*(cube_clearance+goal[2]):.1f} mm above table")
# Check that the selected thumb opening itself stays clear of the table.
data.qpos[indices] = seed
for mix in np.linspace(0.,1.,11):
    data.qpos[thumb_indices] = thumb_open + mix*(thumb_release-thumb_open)
    mj.mj_fwdPosition(model,data)
    if lowest_finger() - table_height < .0026:
        raise SystemExit("Release thumb motion would touch the table")
headroom = float(np.min(np.minimum(np.array(commands) - lower, upper - np.array(commands))))
plan = {
    "arm": arm_names, "hand": hand_names, "arm_limits": limits.tolist(), "effort_caps": [float(x) for x in effort_caps],
    "start_arm": start.tolist(), "start_palm": state["palm"], "start_brick": state["bricks"]["prop2"],
    "world_delta_m": goal, "cube_corner_clearance_mm": float(1000*(cube_clearance+goal[2])),
    "finger_clearance_mm": float(1000*(initial_finger_clearance+goal[2])),
    "thumb_names": list(thumb_names), "thumb_start_rad": (thumb_open+thumb_unload).tolist(),
    "thumb_release_rad": thumb_release.tolist(), "arm_commands": [[round(x, 7) for x in q] for q in commands],
    "duration_s": max(2.0, 3.8 * abs(goal[2]) / .024), "planned_stop": reason,
    "minimum_joint_headroom_rad": headroom,
}
args.output.write_text(json.dumps(plan, indent=2) + "\n")
print(json.dumps({key:plan[key] for key in ("world_delta_m","cube_corner_clearance_mm","finger_clearance_mm","thumb_release_rad","planned_stop","minimum_joint_headroom_rad","duration_s")}))
