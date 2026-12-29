"""Straight stair trials with depth alignment and inertial wheel feedback."""
import math,json
import numpy as np
import mujoco as mj
import yaml
from .stair_feedback import WheelFeedback, depth_range, simulate_depth
from .tristar import OUT,R,TIRE,CORNERS
from .stair_trial import compile_model,STAIRS,wheel_support


def paired_loads(loads, heights, top):
    """Main wheels must be clear. Require two independently loaded top tires per corner."""
    forces = np.asarray(loads[4:]).reshape(4, 3)
    valid = (forces > 5.) & (abs(np.asarray(heights[4:]).reshape(4, 3)-top) < .002)
    if not (np.all(valid.sum(axis=1)==2) and np.all(forces[~valid]<1.)
            and np.all(np.asarray(loads[:4])<1.)):
        return None
    return valid


def trial(section,period=None,observer=None,delay2=2.,initial_s=None,gain=1.,bias=0.,
          split=None,dt=.001,payload=0.,friction=.85,*,handover=False,hold_s=None,depth_sensor=simulate_depth,telemetry=None):
    """Default to parking on eight tires. Explicit handover enables retraction."""
    if hold_s is None:
        hold_s=.30 if handover else 1.
    if not .30 <= hold_s <= 30:
        raise ValueError('hold_s must be 0.30 to 30 seconds')
    front_extra, rear_extra, lead = .60, .40, .60
    if period is None:
        period=1.25 if section=='entry' else 1.09
    if split is None:
        split=.27 if section=='entry' else .30
    if not 0<split<1 or period<=0 or dt not in (.001,.0005):
        raise ValueError('invalid phase or physics step')
    cfg=yaml.safe_load(STAIRS.read_text())['sections'][section]
    x,y,z,yaw=cfg['first_edge']
    m=compile_model(payload,friction,source=OUT,imu=True)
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
    # Stable ordering even if the URDF declaration order changes.
    names=['wheel_'+n for n in ('front_left','front_right','rear_left','rear_right')]
    names+=[f'tri_{c}_wheel_{j}' for c in CORNERS for j in range(3)]
    ids=[int(m.body(n+'_link').geomadr[0]) for n in names]
    for i in range(m.nu):
        n=m.actuator(i).name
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
    mj.mj_forward(m,d)
    feedback=WheelFeedback(m)
    measured=depth_range(*depth_sensor(m,d),section)
    nominal=.565 if section=="upper" else .475
    if measured is None or abs(measured-nominal)>.035:
        return dict(section=section,reason='depth_rejected',time_s=0.,measured_m=measured)
    target=.565 if section=="upper" else measured
    max_error=0.
    scans=1
    end=(count+2)*period
    advance=cfg['surfaces'][-1][0]+.50+target-.30*(count+2)
    paired=0
    release=None
    landed=None
    min_pair=math.inf
    min_edge=math.inf
    pair_mask=None
    snapshot=None
    platform=m.geom('red_transfer_solid_collision_0' if section=='entry' else 'l2_solid_collision_0')
    near,far=d.geom_xpos[platform.id,1]+np.array([-1,1])*platform.size[1]
    top=z+cfg['surfaces'][-1][1]
    if abs(near-y-cfg['surfaces'][-1][0])>.003:
        raise ValueError('unexpected landing platform')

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
    align=.55 if abs(measured-target)>.001 else 0.
    main=[i for i in range(m.nu) if m.actuator(i).name.startswith('wheel_')]
    for k in range(int(1/dt*(align+hold_s+4.8+(count+2)*period))):
        if d.time<align:
            if k and k%round(1/30/dt)==0:
                reading=depth_range(*depth_sensor(m,d),section)
                scans+=1
                if reading is None or abs(reading-measured+feedback.x)>.012:
                    return dict(section=section,reason='depth_lost',time_s=d.time)
                feedback.x=measured-reading
            error=measured-target-feedback.x
            d.ctrl[main]=max(-.08,min(.08,12*error))*min(1,d.time/.12,(align-d.time)/.06)/.054
        else:
            d.ctrl[main]=0.
        if align and k==round(align/dt) and abs(measured-target-feedback.x)>.004:
            return dict(section=section,reason='alignment_failed',time_s=d.time)
        t=max(0.,d.time-align)
        f=(t-.62)/period
        # Split each 120 degree sweep where adjacent tires straddle the riser.
        # A cubic blend brings the carrier to zero rate at load exchange.
        elapsed=t-.62-end
        def blend(t0,duration):
            u=max(0.,min(1.,(elapsed-t0)/duration))
            return u*u*(3-2*u),6*u*(1-u)/duration
        # Move far enough that even the trailing tire clears the riser.
        extra,rate=blend(-lead,lead+rear_extra-.06)
        stages=[]
        hand=math.pi/3-math.asin(rise/(R*math.sqrt(3)))
        for delay in (0,delay2):
            u=max(0.,min(count,f-delay))
            j=int(u)
            v=u-j
            initial=start if j==0 else 0.
            final=f-delay-(count-1)
            # Continue the final 120-degree turn by another 60 degrees.
            # Front and rear finish independently, without stopping at one tire.
            if final>=split:
                duration=period*(1-split)+(front_extra if delay==0 else rear_extra)
                progress,rate_q=blend((delay+count-1+split-count-2)*period,duration)
                a=hand+progress*(math.pi-hand)
                spin=rate_q*(math.pi-hand)
                h=count*rise+TIRE+R*math.cos(a-math.tau/3)
                j=count-1
            else:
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
                h=j*rise+TIRE+max(R*math.cos(a),rise+R*math.cos(a-math.tau/3))
            stages.append((j*math.tau/3+a,h,spin))
        for i,c in enumerate(CORNERS):
            q,h,spin=stages[i//2]
            slide=.313-.085*extra+gain*(sum(s[1] for s in stages)*.5-h)
            retract=0. if release is None else d.time-release
            slide*=.5+.5*math.cos(math.pi*min(1,max(0,retract/.59)))
            d.actuator('bank_'+c+'_joint').ctrl[0]=min(.489,slide)*(.5-.5*math.cos(math.pi*min(1,t/.55)))
            pitch_mix=max(0,min(1,(q-count*math.tau/3)/.75))
            pitch=feedback.pitch
            d.actuator('star_'+c+'_joint').ctrl[0]=q+.021*spin+(bias+pitch_mix)*pitch
            v=.30/period*max(0,min(1,f*8,(count+2-f)*8))
            v+=max(-.13,min(.13,4*(measured-target+.30*min(count+2,max(0,f))+advance*extra-feedback.x)))
            v+=advance*rate
            if elapsed>rear_extra+.08:
                v=0.
            for j in range(3):
                a=q-j*math.tau/3
                d.actuator(f'tri_{c}_wheel_{j}_joint').ctrl[0]=(v-R*math.cos(a)*spin)/TIRE-spin
        d.ctrl[held]=refs+d.qfrc_bias[dofs]/kp
        mj.mj_step(m,d)
        drift=np.maximum(drift,abs(d.actuator_length[held]-refs))
        loads,h=wheel_support(m,d,ids)
        feedback.update(d.qpos[feedback.idx],float(d.sensor("gyro").data[1]),loads,dt,d.sensor("accelerometer").data)
        max_error=max(max_error,abs(float(d.qpos[1]-y+origin)-feedback.x))
        n=int(sum(loads>5))
        corner=np.maximum(loads[:4],loads[4:].reshape(4,3).max(axis=1))
        min_corner=min(min_corner,float(corner.min()))
        minimum=min(minimum,n)
        peak=max(peak,math.degrees(math.acos(np.clip(d.body('base_link').xmat[8],-1,1))))
        for idx,group in enumerate(groups):
            peaks[idx,0]=max(peaks[idx,0],max(abs(d.actuator_velocity[group])))
            peaks[idx,1]=max(peaks[idx,1],max(abs(d.actuator_force[group])))
        if telemetry and k%round(.01/dt)==0:
            telemetry(dict(stamp_s=d.time,travel_m=feedback.x,pitch_rad=feedback.pitch,
                           error_m=float(d.qpos[1]-y+origin)-feedback.x,initial_range_m=measured))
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
        if elapsed>=rear_extra and release is None:
            mask=paired_loads(loads,h,top)
            rest=np.linalg.norm(d.qvel[:6])<.02 and max(abs(d.actuator_velocity[climbing]))<.1
            if mask is not None and rest:
                wheel_y=d.geom_xpos[ids[4:],1][mask.ravel()]
                edge=float(min(min(wheel_y-near),min(far-wheel_y)))
                if edge<.025:
                    reason='short_landing'
                    break
                if pair_mask is not None and not np.array_equal(mask,pair_mask):
                    reason='changed_pair'
                    break
                pair_mask=mask
                paired+=1
                min_edge=min(min_edge,edge)
                min_pair=min(min_pair,float(min(loads[4:][mask.ravel()])))
                if paired*dt>=.30 and landed is None:
                    landed=round(d.time,4)
                if paired*dt>=hold_s:
                    snapshot=loads[4:].reshape(4,3).round(2).tolist()
                    if not handover:
                        reason='settled'
                        break
                    release=d.time
            elif landed is not None:
                reason='unstable_pairs'
                break
            else:
                paired=0
                pair_mask=None
                min_pair=min_edge=math.inf
        parked=(retract>.59 and np.all(loads[:4]>5) and np.all(loads[4:]<1)
                and max(abs(h[:4]-top))<.005 and np.linalg.norm(d.qvel[:6])<.01
                and max(abs(d.actuator_velocity[climbing]))<.05)
        stable=stable+1 if parked else 0
        if stable*dt>=.25:
            reason='settled'
            break
    if reason=='settled' and not np.all(peaks<=[[1.2,650],[8,85],[40,9]]):
        reason='limit'
    return dict(measured_m=measured,depth_frames=scans,odom_peak_error_m=max_error,
                odom_final_error_m=float(d.qpos[1]-y+origin)-feedback.x,handover=handover,paired_confirmed_s=landed,paired_hold_s=paired*dt,
                pair_min_N=min_pair if paired else None,edge_min_m=min_edge if paired else None,
                pair_loads_N=snapshot,tool_peak_error=dict(zip(tools,drift.tolist())),min_corner_N=min_corner,peaks=peaks.round(4).tolist(),dt=dt,payload=payload,friction=friction,split=split,section=section,period=period,reason=reason,time_s=round(d.time,3),min_loaded=minimum,
                peak_deg=peak,relative_y=float(d.qpos[1]-y),height=float(d.qpos[2]-z),collision=collision)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--handover',action='store_true')
    args=parser.parse_args()
    results=[trial(n,dt=h,payload=p,friction=mu,handover=args.handover) for n in ('entry','upper')
             for h,p,mu in [(.001,0,.85),(.0005,0,.85),(.001,2,.75),(.001,4,.65)]]
    print(json.dumps(results,indent=2,allow_nan=False))
    raise SystemExit(any(r['reason']!='settled' or r['min_corner_N']<=5 for r in results))
