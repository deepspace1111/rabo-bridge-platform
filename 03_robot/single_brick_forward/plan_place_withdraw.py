"""Check straight-up separation after a brick has reached the table."""
import json
from pathlib import Path

import numpy as np

work=Path(__file__).resolve().parent
source=(work/"plan_forward_carry.py").read_text()
source=source.replace('"carry_forward_start.json"','"place_stopped_state.json"')
source=source.replace('if not state["held"]:\n    raise SystemExit("No held brick")',
                      'if abs(state["bricks"]["prop2"][0][2]-.7248922)>.002:\n    raise SystemExit("Brick is not on the table")')
source=source.replace('args = parser.parse_args()', 'parser.add_argument("--place-plan", type=Path, default=work / "place_current_plan.json")\nargs = parser.parse_args()')
definitions=source.split("mj.mj_fwdPosition(model, data)\nif obstruction()")[0]
exec(compile(definitions,str(work/"plan_forward_carry.py"),"exec"))
box=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,"box")
hand=[g for g in range(model.ngeom) if left_body[model.geom_bodyid[g]] and model.geom_contype[g]]
commands=[(start+bias).tolist()]
seed=start
gaps=[]
for step in range(16):
    xyz=position+np.array([0.,0.,.001*step])
    q=start if step==0 else pose_at(xyz,seed)
    if q is None:
        raise SystemExit("No checked vertical withdrawal")
    data.qpos[indices]=q
    mj.mj_fwdPosition(model,data)
    contact=obstruction()
    if contact and not any(n=="prop2" for n in contact[:2]):
        raise SystemExit(f"Vertical withdrawal would collide: {contact}")
    gap=min(mj.mj_geomDistance(model,data,box,g,.08,None) for g in hand)
    gaps.append(1000*gap)
    if gap<-.00045:
        raise SystemExit("Vertical withdrawal would pull against the brick")
    if step:
        commands.append((q+bias).tolist())
    seed=q
plan=json.loads(args.place_plan.read_text())
plan.update(start_arm=start.tolist(),start_palm=state["palm"],start_brick=state["bricks"]["prop2"],
            arm_commands=[[round(float(v),7) for v in point] for point in commands],
            duration_s=2.8,mode="withdraw_only")
args.output.write_text(json.dumps(plan,indent=2)+"\n")
print(json.dumps({"minimum_gap_mm":min(gaps),"final_gap_mm":gaps[-1],"vertical_withdrawal_mm":15}))
