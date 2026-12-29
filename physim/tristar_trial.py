"""Closed-course dynamics only. Position feedback uses simulator state."""
import math,json
import numpy as np
import mujoco as mj
import yaml
from .tristar import OUT,R,TIRE,CORNERS
from .stair_trial import compile_model,STAIRS,wheel_support


def trial(section,period=None,observer=None,delay2=2.,initial_s=None,gain=1.,bias=0.,split=None,dt=.001,payload=0.,friction=.85):
    if period is None:
        period=1.25 if section=='entry' else 1.09
    if split is None:
        split=.27 if section=='entry' else .30
    if not 0<split<1 or period<=0 or dt not in (.001,.0005):
        raise ValueError('invalid phase or physics step')
    cfg=yaml.safe_load(STAIRS.read_text())['sections'][section]
    x,y,z,yaw=cfg['first_edge']
    m=compile_model(payload,friction,source=OUT)
    m.opt.timestep=dt
    d=mj.MjData(m)
    origin=initial_s or (.475 if section=="entry" else .565)
    d.qpos[:7]=[x,y-origin,z+.12099,math.cos(yaw/2),0,0,math.sin(yaw/2)]
    d.joint('lift_joint').qpos[0]=d.actuator('lift_joint').ctrl[0]=.30
    # Travel mode: keep the tool joints under servo control, including gravity
    # feed-forward through their own actuators. No pose resets or welds.
    tools=['lift','reach','drop','wrist','jaw_left','jaw_right']
    held=[m.actuator(n+'_joint').id for n in tools]
    dofs=[m.joint(n+'_joint').dofadr[0] for n in tools]
    m.dof_frictionloss[dofs[:3]]=[220,85,95]
    m.dof_solref[dofs[:3],0]=.004
    refs=d.ctrl[held].copy()
    kp=np.array([70000,45000,40000,800,12000,12000])
    m.actuator_gainprm[held,0]=kp
    m.actuator_biasprm[held,1]=-kp
    m.actuator_biasprm[held,2]=[-1150,-700,-550,-10,-140,-140]
    mj.mj_forward(m,d)
    drift=np.zeros(len(tools))
    ids=[]
    for i in range(m.nu):
        n=m.actuator(i).name
        if 'wheel_' in n:
            ids.append(int(m.body(n[:-6]+'_link').geomadr[0]))
        if n.startswith('bank_'):
            m.actuator_gainprm[i,0]=8500
            m.actuator_biasprm[i,1:3]=[-8500,-240]
        if n.startswith('star_'):
            m.actuator_gainprm[i,0]=1700
            m.actuator_biasprm[i,1:3]=[-1700,-36]
    count=len(cfg['surfaces'])
    rise=cfg['surfaces'][0][1]
    start=-.19 if count==1 else 0.
    for c in CORNERS:
        d.joint('star_'+c+'_joint').qpos[0]=start
    minimum=16
    peak=0.
    reason='timeout'
    collision=[]
    stable=0
    groups=[[m.actuator(i).id for i in range(m.nu) if m.actuator(i).name.startswith(prefix)]
            for prefix in ('bank_', 'star_', 'tri_')]
    peaks=np.zeros((3,2))
    climbing=np.concatenate(groups)
    min_corner=1e9
    # Align on the four main wheels before deploying when offset from the high ledge.
    target=.565 if section=='upper' else origin
    align=.55 if abs(origin-target)>.001 else 0.
    main=[i for i in range(m.nu) if m.actuator(i).name.startswith('wheel_')]
    for k in range(int(1/dt*(align+3.1+(count+2)*period))):
        if d.time<align:
            error=y-target-d.qpos[1]
            d.ctrl[main]=max(-.08,min(.08,12*error))*min(1,d.time/.12,(align-d.time)/.06)/.054
        else:
            d.ctrl[main]=0.
        t=max(0.,d.time-align)
        f=(t-.62)/period
        # Split each 120 degree sweep where adjacent tires straddle the riser.
        # A cubic blend brings the carrier to zero rate at load exchange.
        stages=[]
        hand=math.pi/3-math.asin(rise/(R*math.sqrt(3)))
        for delay in (0,delay2):
            u=max(0.,min(count,f-delay))
            j=int(u)
            v=u-j
            initial=start if j==0 else 0.
            if v<split:
                part=v/split
                a0,a1=initial,hand
                span=split
            else:
                part=(v-split)/(1-split)
                a0,a1=hand,math.tau/3
                span=1-split
            a=a0+(a1-a0)*part**2*(3-2*part)
            spin=(a1-a0)*6*part*(1-part)/span/period
            h=j*rise+TIRE+max(R*math.cos(a),rise+R*math.cos(a-math.tau/3) if j<count else 0.)
            stages.append((j*math.tau/3+a,h,spin))
        for i,c in enumerate(CORNERS):
            q,h,spin=stages[i//2]
            slide=.313+gain*(sum(s[1] for s in stages)*.5-h)
            elapsed=t-.62-(count+2)*period
            slide*=.5+.5*math.cos(math.pi*min(1,max(0,(elapsed-.12)/.70)))
            d.actuator('bank_'+c+'_joint').ctrl[0]=min(.489,slide)*(.5-.5*math.cos(math.pi*min(1,t/.55)))
            d.actuator('star_'+c+'_joint').ctrl[0]=q+.021*spin+bias*d.body("base_link").xmat[6]
            v=.30/period*max(0,min(1,f*8,(count+2-f)*8))
            v+=max(-.13,min(.13,4*(y-target+.30*min(count+2,max(0,f))-d.qpos[1])))
            if elapsed>.10:
                v=0.
            for j in range(3):
                a=q-j*math.tau/3
                d.actuator(f'tri_{c}_wheel_{j}_joint').ctrl[0]=(v-R*math.cos(a)*spin)/TIRE-spin
        d.ctrl[held]=refs+d.qfrc_bias[dofs]/kp
        mj.mj_step(m,d)
        drift=np.maximum(drift,abs(d.actuator_length[held]-refs))
        loads,h=wheel_support(m,d,ids)
        n=int(sum(loads>5))
        corner=np.maximum(loads[:4],loads[4:].reshape(4,3).max(axis=1))
        min_corner=min(min_corner,float(corner.min()))
        minimum=min(minimum,n)
        peak=max(peak,math.degrees(math.acos(np.clip(d.body('base_link').xmat[8],-1,1))))
        for idx,group in enumerate(groups):
            peaks[idx,0]=max(peaks[idx,0],max(abs(d.actuator_velocity[group])))
            peaks[idx,1]=max(peaks[idx,1],max(abs(d.actuator_force[group])))
        if observer and k%round(.01/dt)==0:
            observer(m,d,loads)
        if n<4 or min(corner)<=5:
            reason='lost_support'
            break
        if any(a not in ids and b not in ids for a,b in d.contact.geom):
            collision=sorted({m.body(m.geom_bodyid[i]).name for a,b in d.contact.geom if a not in ids and b not in ids for i in (a,b)})
            reason='non_wheel_contact'
            break
        if peak>5 or abs(d.qpos[0]-x)>.03:
            reason='pose_limit'
            break
        top=z+cfg['surfaces'][-1][1]
        parked=(elapsed>.82 and np.all(loads[:4]>5) and np.all(loads[4:]<1)
                and max(abs(h[:4]-top))<.005 and np.linalg.norm(d.qvel[:6])<.01
                and max(abs(d.actuator_velocity[climbing]))<.05)
        stable=stable+1 if parked else 0
        if stable*dt>=.25:
            reason='settled' if np.all(peaks<=[[1.2,650],[8,85],[40,9]]) else 'limit'
            break
    return dict(tool_peak_error=dict(zip(tools,drift.tolist())),min_corner_N=min_corner,peaks=peaks.round(4).tolist(),dt=dt,payload=payload,friction=friction,split=split,section=section,period=period,reason=reason,time_s=round(d.time,3),min_loaded=minimum,
                peak_deg=peak,relative_y=float(d.qpos[1]-y),height=float(d.qpos[2]-z),collision=collision)


if __name__=='__main__':
    results=[trial(n,dt=h,payload=p,friction=mu) for n in ('entry','upper')
             for h,p,mu in [(.001,0,.85),(.0005,0,.85),(.001,2,.75),(.001,4,.65)]]
    print(json.dumps(results,indent=2,allow_nan=False))
    raise SystemExit(any(r['reason']!='settled' or r['min_corner_N']<=5 for r in results))
