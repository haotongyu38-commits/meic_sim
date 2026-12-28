"""No pose injection after spawn. Keep failed trials visible."""
import json
import math
import numpy as np
import mujoco as mj
import yaml
from .flipper import OUT,BANKS
from .stair_trial import compile_model,STAIRS,wheel_support


def trial(section):
    cfg=yaml.safe_load(STAIRS.read_text())['sections'][section]
    x,y,z,yaw=cfg['first_edge']
    m=compile_model(source=OUT)
    d=mj.MjData(m)
    d.qpos[:7]=[x,y-(.76 if section=='entry' else .56),z+.12099,math.cos(yaw/2),0,0,math.sin(yaw/2)]
    d.joint('lift_joint').qpos[0]=d.actuator('lift_joint').ctrl[0]=.30
    wheels=[]
    ids=[]
    angle=.60 if section=='entry' else .94
    for i in range(m.nu):
        n=m.actuator(i).name
        if 'wheel_' in n:
            ids.append(int(m.body(n[:-6]+'_link').geomadr[0]))
            if '_wheel_' in n:
                wheels.append(i)
        if n.endswith('_front_joint'):
            d.joint(n).qpos[0]=d.ctrl[i]=angle
        if n.startswith('bank_') and 'wheel' not in n:
            m.actuator_forcerange[i]=[-500,500]
            m.actuator_forcelimited[i]=1
    collision=[]
    minimum=30
    peak=0.
    reason='timeout'
    for k in range(8000):
        t=d.time
        for s in BANKS:
            d.actuator('bank_'+s+'_joint').ctrl[0]=.067*min(1,t/.6)
        d.ctrl[wheels]=min(1,max(0,(t-.7)/.6))*4
        mj.mj_step(m,d)
        loads,h=wheel_support(m,d,ids)
        count=int(sum(loads>5))
        minimum=min(minimum,count)
        peak=max(peak,math.degrees(math.acos(np.clip(d.body('base_link').xmat[8],-1,1))))
        if count<4:
            reason='lost_support'
            break
        if any(a not in ids and b not in ids for a,b in d.contact.geom):
            collision=sorted({m.body(m.geom_bodyid[i]).name for a,b in d.contact.geom if a not in ids and b not in ids for i in (a,b)})
            reason='non_wheel_contact'
            break
        if peak>40 or abs(d.qpos[0]-x)>.03:
            reason='pose_limit'
            break
    return dict(collision=collision,section=section,reason=reason,time_s=round(d.time,3),min_loaded=minimum,
                peak_deg=peak,relative_y=float(d.qpos[1]-y),height=float(d.qpos[2]-z))


if __name__=='__main__':
    print(json.dumps([trial(n) for n in ('entry','upper')],indent=2))
