"""Plan an upward wrist rotation with the brick supported on the table."""
import json
from pathlib import Path

reference=Path(__file__).resolve().with_name("plan_forward_carry.py")
source=reference.read_text()
header=source.split("mj.mj_fwdPosition(model, data)\nif obstruction()")[0]
header=header.replace('if not state["held"]:\n    raise SystemExit("No held brick")\n','')
env={"__file__":str(Path(__file__).resolve())}
exec(compile(header,str(reference),"exec"),env)
globals().update({k:v for k,v in env.items() if not k.startswith("__")})
brick_rotation=Rotation.from_quat(state["bricks"]["prop2"][1]).as_matrix()
if (abs(cube_xyz[2]-.7248922)>.003 or max(abs(brick_rotation[2]))<.996
        or state["brick_drift_mm"]>2.):
    raise SystemExit("The brick must be flat and stationary on the table")
normal=rotation[:,0]
down=np.array([0.,0.,-1.])
axis=np.cross(normal,down)
theta=np.arccos(np.clip(normal@down,-1,1))
roll=axis/np.linalg.norm(axis)*theta if theta>1.e-7 else np.zeros(3)
base=position.copy()
grip_R=rotation.copy()


mj.mj_fwdPosition(model,data)
initial_cube_contacts={}
for contact in data.contact:
    geom_pair=tuple(contact.geom)
    if cube in (model.geom_bodyid[g] for g in geom_pair):
        initial_cube_contacts[geom_pair]=min(contact.dist,initial_cube_contacts.get(geom_pair,0.))


def wrist_obstruction(lifting):
    for contact in data.contact:
        a,b=(model.geom_bodyid[g] for g in contact.geom)
        depth_limit=-.0004
        if lifting and cube in (a,b):
            # An existing fingertip contact may slide upward as the hand clears the brick.
            depth_limit=min(depth_limit,initial_cube_contacts.get(tuple(contact.geom),0.)-.00005)
        if (left_body[a] != left_body[b]) and contact.dist<depth_limit:
            return [model.body(a).name,model.body(b).name,1000*contact.dist]
    return None


def solve(point,matrix,seed,*,lifting=False):
    def residual(q):
        data.qpos[indices]=q
        mj.mj_kinematics(model,data)
        got=data.xmat[palm].reshape(3,3)
        dr=.5*sum(np.cross(got[:,j],matrix[:,j]) for j in range(3))
        return np.r_[5*(data.xpos[palm]-point),dr,.00018*(q-seed)]
    answer=least_squares(residual,np.clip(seed,low+.00001,high-.00001),bounds=(low,high),max_nfev=50)
    error=residual(answer.x)
    if np.linalg.norm(error[:3])>.0006 or np.linalg.norm(error[3:6])>.002 or np.max(np.abs(answer.x-seed))>.09:
        return None
    mj.mj_fwdPosition(model,data)
    if wrist_obstruction(lifting):
        return None
    return answer.x


def find_path(rise):
    shadow=[(start,base,grip_R)]
    q=start
    p=base.copy()
    if rise:
        for ratio in np.linspace(.125,1.,8):
            p=base+[0.,0.,rise*ratio]
            q=solve(p,grip_R,q,lifting=True)
            if q is None:
                return None
            shadow.append((q,p,grip_R))
    for fraction in np.linspace(.025,1.,40):
        R=Rotation.from_rotvec(roll*fraction).as_matrix()@grip_R
        q=solve(p,R,q)
        if q is None:
            return None
        shadow.append((q,p,R))
    return shadow


samples=None
for rise in (0.,.012,.024,.042):
    samples=find_path(rise)
    if samples is not None:
        break
if samples is None:
    raise SystemExit("Horizontal wrist could not be checked within current bounds")
plan=dict(arm=arm_names,hand=hand_names,arm_limits=limits.tolist(),effort_caps=list(map(float,effort_caps)),
          start_arm=start.tolist(),start_palm=state["palm"],start_brick=state["bricks"]["prop2"],
          commands=[(q+bias).round(7).tolist() for q,_,_ in samples],
          positions=[p.round(7).tolist() for _,p,_ in samples],
          attitudes=[Rotation.from_matrix(R).as_quat().round(7).tolist() for _,_,R in samples],
          wrist_rotation_deg=float(np.rad2deg(theta)),rise_mm=rise*1000)
args.output.write_text(json.dumps(plan,indent=2)+"\n")
print("wrist",round(plan["wrist_rotation_deg"],2),"lift",plan["rise_mm"],"mm")
