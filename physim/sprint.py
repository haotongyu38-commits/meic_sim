"""Closed-course red ramp timing bench. No real robot outputs."""
import json
import math
import mujoco as mj
import numpy as np
from .stair_trial import compile_model, wheel_support

CORNERS=('front_left','front_right','rear_left','rear_right')


def sprint(payload=0.,friction=.85,dt=.001,offset=0.,observer=None,*,suspension=True,multi=False):
    m=compile_model(payload,friction,suspension=suspension)
    # A single convex contact per pair avoids opposing horizontal normals
    # on the coincident upper edges of the ramp and transfer platform.
    if not multi:
        m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_MULTICCD)
    m.opt.timestep=dt
    m.geom_solref[:,0]=.009
    d=mj.MjData(m)
    d.qpos[:7]=[-3.5+offset,3.15,.121,math.sqrt(.5),0,0,-math.sqrt(.5)]
    wheels=[m.actuator('wheel_'+n+'_joint').id for n in CORNERS]
    ids=[int(m.body('wheel_'+n+'_link').geomadr[0]) for n in CORNERS]
    springs=[int(m.jnt_qposadr[m.joint('spring_steer_'+n+'_link').id]) for n in CORNERS] if suspension else []
    m.actuator_forcelimited[wheels]=1
    m.actuator_forcerange[wheels]=[-15,15]
    stable=0
    low=gap=math.inf
    peak=torque=spin=travel=0.
    reason='timeout'
    trace=[]
    for k in range(round(5/dt)):
        t=k*dt
        # Hold a lower speed across the crest, then taper braking to zero.
        cap=.33*(1+math.cos(math.pi*min(1.,(t-3.70)/.57))) if t>=3.70 else 2.
        cmd=max(0,min((t-.10)*2,1.60,cap,.66+max(0,3.02-t)*3.2))
        d.ctrl[wheels]=cmd/.054
        mj.mj_step(m,d)
        loads,z=wheel_support(m,d,ids)
        speed=float(np.linalg.norm(d.qvel[:3]))
        low=min(low,float(min(loads)))
        peak=max(peak,speed)
        torque=max(torque,float(max(abs(d.actuator_force[wheels]))))
        spin=max(spin,float(max(abs(d.actuator_velocity[wheels]))))
        stroke=d.qpos[springs]*1000
        travel=max(travel,float(max(abs(stroke),default=0)))
        rot=d.body('base_link').xmat.reshape(3,3)
        gap=min(gap,float(.5-abs(d.qpos[0]+3.5)-abs(rot[0])@[.33,.368,.96]))
        if observer and k%round(.05/dt)==0:
            observer(m,d,loads,speed,stroke,gap)
        if k%round(.1/dt)==0:
            trace.append([round(d.time,4),round(speed,4),round(float(d.qpos[1]),4),*loads.round(2).tolist()])
        if low<=5:
            reason='unloaded'
            break
        if gap<.130 or travel>18 or spin>40 or torque>15 or not np.isfinite(d.qpos).all():
            reason='limit'
            break
        if any(a not in ids and b not in ids for a,b in d.contact.geom):
            reason='non_wheel_contact'
            break
        landed=(d.qpos[1]<-1.13 and max(abs(z-.60))<.005 and
                np.linalg.norm(d.qvel[:6])<.01 and cmd==0 and rot[2,2]>.999)
        stable=stable+1 if landed else 0
        if stable*dt>=.25:
            reason='settled'
            break
    return dict(pass_5s=reason=='settled',reason=reason,time_s=round(d.time,5),payload_kg=payload,
                friction=friction,step_s=dt,offset_m=offset,suspension=suspension,multi=multi,
                min_N=low,min_gap_m=gap,peak_mps=peak,peak_Nm=torque,peak_rad_s=spin,
                max_spring_mm=travel,final_xyz=d.qpos[:3].tolist(),trace=trace)


if __name__=='__main__':
    cases=[sprint(p,f,h) for h in (.001,.0005) for p,f in [(0,.85),(2,.65),(4,.75),(0,.55)]]
    cases.extend([sprint(suspension=False),sprint(multi=True),sprint(offset=.015)])
    print(json.dumps(cases,indent=2,allow_nan=False))
    raise SystemExit(not all(c['pass_5s'] for c in cases[:8]) or cases[-1]['pass_5s'])
