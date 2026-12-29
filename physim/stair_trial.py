"""Physical ascent bench compiled from the actual URDF."""
import math
import tempfile
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
import yaml

from .stair_gear import URDF, NAMES, AXLES, HOME, R, STROKE
from .web_arena import collision_only_field_xml
from .contact_stairs import STAIRS, wheel_support


def compile_model(payload=0., friction=.85, *, suspension=False, source=URDF, imu=False):
    src=ET.parse(source).getroot()
    src.insert(0,ET.fromstring('<link name="world"/>'))
    src.append(ET.fromstring('<joint name="root" type="floating"><parent link="world"/><child link="base_link"/></joint>'))
    model=mj.MjModel.from_xml_string(ET.tostring(src,encoding='unicode'))
    with tempfile.TemporaryDirectory() as td:
        mj.mj_saveLastXML(td+'/robot.xml',model)
        root=ET.parse(td+'/robot.xml').getroot()
    world=root.find('worldbody')
    base=world.find('body')
    if imu:
        ET.SubElement(base,"site",name="br_imu",pos=src.find("joint[@name='imu_link_mount_joint']/origin").get("xyz"),size=".001")
        sensors=ET.SubElement(root,"sensor")
        for typ in ("gyro","accelerometer"):
            ET.SubElement(sensors,typ,name=typ,site="br_imu")
    if payload:
        ET.SubElement(base,'body',name='load',pos='.14 0 .25').append(
            ET.fromstring(f'<geom type="box" size=".08 .08 .08" mass="{payload}"/>'))
    for g in base.iter('geom'):
        g.attrib.update(contype='2',conaffinity='1',friction=f'{friction} .002 .0001',solref='.009 1',solimp='.55 .95 .004')
    field=ET.fromstring(collision_only_field_xml())
    for g in field.iter('geom'):
        g.set('friction',f'{friction} .005 .0001')
    world.append(field)
    ET.SubElement(ET.SubElement(root,'visual'),'global',offwidth='1000',offheight='600')
    ET.SubElement(root,'option',ccd_tolerance='1e-10',timestep='.001',integrator='implicitfast',cone='elliptic',iterations='50')
    acts=ET.SubElement(root,'actuator')
    for j in base.iter('joint'):
        n=j.get('name')
        if n=='root':
            continue
        wheel='wheel' in n
        jack=n.startswith(("jack","bank_")) and not wheel
        j.set('armature',('.003' if wheel else '1.5' if jack else '.02'))
        if wheel:
            ET.SubElement(acts,'velocity',joint=n,name=n,kv='3')
        else:
            ET.SubElement(acts,'position',joint=n,name=n,kp='55000' if jack else '500',
                          kv='680' if jack else '10')
    if suspension:
        for b in base.iter("body"):
            if b.get("name","").startswith("steer_"):
                ET.SubElement(b,"joint",type="slide",axis="0 0 1",name="spring_"+b.get("name"),
                              range="-.018 .018",limited="true",stiffness="10000",springref="-.0115",damping="325")
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))


def sequence(risers):
    current=np.zeros(4)
    # Centre travel at which each axle crosses a vertical face.
    events={}
    for edge,height in risers:
        for i,x in enumerate(AXLES):
            events.setdefault(round(edge-x,5),{})[i]=height
    level=0.
    s=-.37
    yield 'settle',s,current.copy()
    for event_index,(cross,group) in enumerate(sorted(events.items())):
        level=max(level,max(group.values()))
        down=HOME+.055+level-current
        if event_index==0:
            yield 'raise',s,down
        s=cross-.085
        yield 'approach',s,down
        up=down.copy()
        for i,z in group.items():
            current[i]=z
            up[i]=HOME+.055+level-z-.03
        yield 'unload',s,up
        s=cross+.043
        yield 'roll',s,up
        yield 'land',s,HOME+.055+level-current
    yield 'clear',s+.14,HOME+.055+level-current
    yield 'park',s+.14,np.zeros(4)


def run(section='entry',payload=0.,friction=.85,offset=0.,yaw=0.,observer=None):
    cfg=yaml.safe_load(STAIRS.read_text())['sections'][section]
    x,y,z0,heading=cfg['first_edge']
    m=compile_model(payload,friction)
    d=mj.MjData(m)
    d.qpos[:7]=[x+offset,y-.37,z0+.121,math.cos((heading+yaw)/2),0,0,math.sin((heading+yaw)/2)]
    ids=[m.geom_bodyid.tolist().index(m.body(n+'_wheel_link').id) for n in NAMES]
    ids += [m.geom_bodyid.tolist().index(m.body('wheel_'+n+'_link').id) for n in ('front_left','front_right','rear_left','rear_right')]
    slides=[m.actuator(n+'_joint').id for n in NAMES]
    wheels=[m.actuator(n+'_wheel_joint').id for n in NAMES]
    dt=m.opt.timestep
    prev=np.zeros(4)
    last=-.37
    peak=0.
    lowest=12
    max_force=max_speed=max_torque=max_offset=max_spin=0.
    trace=[]
    landings=0
    wheel_set=set(ids)
    zero_time=0.
    def result(reason):
        return dict(section=section,success=reason=="settled",reason=reason,
                    payload_kg=payload,friction=friction,offset_m=offset,yaw_rad=yaw,
                    total_kg=float(m.body_subtreemass[m.body('base_link').id]),time_s=round(d.time,4),
                    max_tilt_deg=float(peak),min_loaded_wheels=int(lowest),
                    peak_slide_N=float(max_force),peak_slide_mps=float(max_speed),
                    peak_wheel_Nm=float(max_torque),peak_wheel_rad_s=float(max_spin),max_lateral_m=float(max_offset),
                    handovers=landings,final_loads_N=loads.tolist(),
                    final_base_xyz=d.qpos[:3].tolist(),trace=trace)

    for phase,s,targets in sequence(cfg['surfaces']):
        distance=s-last
        if targets.max()>STROKE or targets.min()<0:
            return result('unreachable')
        stroke=max(abs(targets-prev))
        duration=max(.16,abs(distance)*1.5/.175,math.sqrt(6*abs(distance)/.65),
                     stroke/.198+.12 if stroke else 0.)
        if phase=='park':
            duration+=.18
        for k in range(math.ceil((duration+(.68 if phase=='park' else .085))/dt)):
            t=min(1.,k*dt/duration)
            ramp=min(.12,duration/2)
            u=min(t,1.-t)*duration
            progress=(u*u/(2*ramp) if u<ramp else u-ramp/2)/(duration-ramp)
            d.ctrl[slides]=np.repeat(prev+(targets-prev)*(progress if t<=.5 else 1.-progress),2)
            d.ctrl[wheels]=distance*6*t*(1-t)/duration/R
            mj.mj_step(m,d)
            loads,z=wheel_support(m,d,ids)
            count=int(np.count_nonzero(loads>5.))
            tilt=math.degrees(math.acos(np.clip(d.body('base_link').xmat[8],-1,1)))
            if phase!='settle':
                lowest=min(lowest,count)
                peak=max(peak,tilt)
                max_offset=max(max_offset,abs(d.qpos[0]-x))
                max_force=max(max_force,max(abs(d.actuator_force[slides])))
                max_speed=max(max_speed,max(abs(d.actuator_velocity[slides])))
                max_torque=max(max_torque,max(abs(d.actuator_force[wheels])))
                max_spin=max(max_spin,max(abs(d.actuator_velocity[wheels])))
                if count<4:
                    return result('lost_support')
                if tilt>4 or max_offset>.045 or abs(d.qpos[1]-y-last)>abs(distance)+.03:
                    return result('pose_limit')
                if max_force>500 or max_torque>6 or max_speed>.25 or max_spin>6:
                    return result('actuator_limit')
                if any(a not in wheel_set and b not in wheel_set for a,b in d.contact.geom):
                    return result('non_wheel_contact')
            if phase=='park':
                at_top=np.all(loads[8:]>5.) and np.all(abs(z[8:]-z0-cfg['surfaces'][-1][1])<.005)
                stopped=np.linalg.norm(d.qvel[:6])<.01 and np.all(loads[:8]<1.)
                zero_time=zero_time+dt if at_top and stopped else 0.
            if observer and k%15==0:
                observer(m,d,phase,loads,z)
        # Verify load transfer before the next translation. A compressed
        # or stuck carriage must not be dragged across the riser.
        if phase=='unload':
            lifted=np.repeat(targets<prev,2)
            if not (np.all(loads[:8][lifted]<1.) and np.all(loads[:8][~lifted]>5.)):
                return result('unload_failed')
        if phase in ('land','raise','approach','clear'):
            if not np.all(loads[:8]>5.):
                return result('incomplete_transfer')
            if phase=='land':
                landings+=1
        if phase=='settle' and not np.all(loads[8:]>5.):
            return result('initial_contact')
        trace.append(dict(phase=phase,time_s=round(d.time,3),s_m=float(d.qpos[1]-y),
                          base_z_m=float(d.qpos[2]),tilt_deg=tilt,loads_N=loads.round(2).tolist()))
        prev=targets
        last=s
    return result('settled' if zero_time>=.5 else 'unstable_finish')
