"""Measure BR ramp recovery and safe rejection in physical simulation."""
import argparse
import json
import math
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from physim.integrated_loop import load_route, run_integrated

RAMP = ROOT/"meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"


def run_case(direction, offset, yaw, seed=7, full=False, block=False):
    route=load_route(RAMP,direction,training=True)
    margins, offsets, gaps, states = [], [], [], []
    furthest = -math.inf
    contacts = 0
    peak_speed = 0.
    def save(f):
        nonlocal furthest, contacts, peak_speed
        peak_speed = max(peak_speed, float(f["speed"]))
        if block:
            geom=f["model"].geom("lane_block").id
            contacts += sum(geom in c.geom for c in f["data"].contact)
        pos = np.array([f["x"],f["y"]])
        s, y = route.axes @ (pos-route.origin[:2])
        furthest = max(furthest,float(s))
        if not states or states[-1] != f["phase"]:
            states.append(f["phase"])
        if f["clearance_m"] is not None:
            margins.append(f["clearance_m"])
        # Score independently using the actual 3D box projection, never fed back.
        rotation=f["data"].body("base").xmat.reshape(3,3)
        across = np.abs(route.axes[1] @ rotation[:2,:])
        half = across @ [route.length/2,route.breadth/2,route.height]
        gaps.append(float(route.width/2-abs(y)-half))
        if 0 <= s <= route.run:
            offsets.append(abs(float(y)))
    result=run_integrated(world="competition",direction=direction,route_config=RAMP,
        competition_visuals=full,seed=seed,spawn_lateral_m=offset,spawn_yaw_error_rad=yaw,
        record_callback=save,record_every=1,ramp_block=block)
    reject = abs(offset) >= .06
    ok = (result["outcome"]=="FAULT" and result["reason"]=="side_clearance"
          and furthest < -.4 and result["final_speed"] < .01) if reject else (
          result["outcome"]=="DONE" and bool(offsets) and max(offsets)<.03
          and bool(margins) and min(margins)>=.10 and min(gaps)>=.10)
    if block:
        ok=(result["outcome"]=="FAULT" and result["reason"]=="step_drop_obstacle"
            and contacts==0 and peak_speed>.1 and result["final_speed"]<.01)
    return dict(block=block,contact_samples=contacts,peak_speed=peak_speed,direction=direction,seed=seed,full=full,offset_m=offset,yaw_rad=yaw,
                outcome=result["outcome"],reason=result["reason"],phases=states,
                max_s_m=furthest,min_controller_margin_m=min(margins,default=None),
                min_box_edge_gap_m=min(gaps),max_on_grade_error_m=max(offsets,default=None),
                final_speed=result["final_speed"],passed=bool(ok))


CASES = [(y,a,False) for y,a in ((.045,.045),(-.045,-.045),(.045,-.045),(-.045,.045),
                                 (.06,.08),(-.06,-.08),(0.,0.))]+[(0.,0.,True)]

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--full",action="store_true")
    p.add_argument("--seed",type=int,default=7)
    args=p.parse_args()
    passed=True
    for direction in ("up","down"):
        for y,a,block in CASES:
            row=run_case(direction,y,a,args.seed,args.full,block)
            print(json.dumps(row,allow_nan=False),flush=True)
            passed &= row["passed"]
    sys.exit(0 if passed else 1)
