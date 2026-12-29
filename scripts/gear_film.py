"""Silent annotated URDF travel study and independent MuJoCo stair runs."""
import argparse
import math
from functools import lru_cache
import subprocess
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from physim.stair_gear import URDF,NAMES,AXLES,vec
from physim.stair_trial import run
FPS=20
INK='#0b1421'
ACCENT='#58eed2'
GOLD='#ffbf61'
SOFT='#adbed3'
WHITE='#eff6ff'


@lru_cache(None)
def font(size):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size,index=2)


def text(d,x,y,s,size=20,color=WHITE):
    d.text((x,y),s,fill=color,font=font(size))


def encoder(path):
    return subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','rgb24',
        '-s','1280x720','-r',str(FPS),'-i','-','-an','-c:v','libx264','-preset','veryfast',
        '-threads','3','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)


def finish(pipe):
    pipe.stdin.close()
    if pipe.wait():
        raise RuntimeError('ffmpeg')


def panel(title,section,footer):
    im=Image.new('RGB',(1280,720),INK)
    d=ImageDraw.Draw(im)
    d.rounded_rectangle((896,77,1260,658),14,fill='#142338')
    text(d,24,14,'MEIC   /   BR',29,ACCENT)
    text(d,265,14,title,29)
    text(d,979,20,section,20,GOLD)
    text(d,28,670,footer,19,SOFT)
    return im,d


def visual_model(source=URDF, *, arena=False):
    # Visual-only tree, without field or physics. Use the URDF local frames.
    robot=ET.parse(source)
    root=ET.fromstring('<mujoco><compiler angle="radian" eulerseq="XYZ" fusestatic="false"/>'
        '<visual><global offwidth="900" offheight="600"/><headlight ambient=".57 .57 .57" diffuse=".6 .6 .6"/></visual>'
        '<asset/><worldbody/></mujoco>')
    colors={m.get('name'):m.find('color').get('rgba') for m in robot.findall('material')}
    links={l.get('name'):l for l in robot.findall('link')}
    def append(parent,name,j=None):
        b=ET.SubElement(parent,'body',name=name)
        if j is not None:
            o=j.find('origin')
            b.set('pos',o.get('xyz'))
            b.set('euler',o.get('rpy','0 0 0'))
            if j.get('type')!='fixed':
                ET.SubElement(b,'joint',name=j.get('name'),type='slide' if j.get('type')=='prismatic' else 'hinge',
                              axis=j.find('axis').get('xyz'))
        for v in links[name].findall('visual'):
            o=v.find('origin')
            g=v.find('geometry')[0]
            mat=v.find('material')
            color=colors.get(mat.get('name'),'.22 .46 .63 1') if mat is not None else '.3 .5 .7 1'
            color=color if source!=URDF else {'jaw_left_link':'1 .52 .13 1','jaw_right_link':'.15 .94 .82 1',
                   'wrist_link':'.92 .9 .95 1','reach_link':'.42 .8 .93 .24',
                   'lift_link':'.25 .52 .70 .65'}.get(name,color)
            a=dict(type=g.tag,pos=o.get('xyz'),euler=o.get('rpy','0 0 0'),rgba=color)
            if g.tag=='mesh':
                f=(URDF.parent/g.get('filename')).resolve()
                ET.SubElement(root.find('asset'),'mesh',name=f.stem,file=str(f))
                a['mesh']=f.stem
            elif g.tag=='box':
                a['size']=vec(*(float(t)/2 for t in g.get('size').split()))
            else:
                a['size']=vec(float(g.get('radius')),float(g.get('length'))/2)
            ET.SubElement(b,'geom',**a)
        # Coordinate guides for the schematic upper assembly. No collisions.
        if source==URDF and name=='base_link':
            for y in [-.16,.16]:
                ET.SubElement(b,'geom',type='cylinder',size='.009 .47',pos=vec(-.034,y,.54),rgba='.69 .81 .92 .8')
        if source==URDF and name=='lift_link':
            ET.SubElement(b,'geom',name='reach_axis',type='cylinder',size='.009 .30',pos='.30 0 0',euler='0 1.570796 0',rgba='.74 .86 1 .7')
        if source==URDF and name=='wrist_link':
            ET.SubElement(b,'geom',type='box',size='.014 .178 .012',pos='0 0 0',rgba='.92 .92 .95 1')
            ET.SubElement(b,'geom',type='box',size='.022 .008 .005',pos='.014 0 .028',rgba='1 .57 .08 1')
        if not arena and 'wheel_' in name:
            # A painted radial witness mark makes a symmetric tire's spin visible.
            for sign in (-1,1):
                y=sign*(.012 if name.startswith('jack') else .034)
                ET.SubElement(b,'geom',type='box',pos=vec(.022,y,0),size='.018 .001 .003',rgba='1 .63 .07 1')
        for child in robot.findall('joint'):
            if child.find('parent').get('link')==name:
                append(b,child.find('child').get('link'),child)
    append(root.find('worldbody'),'base_link')
    if arena:
        from physim.web_arena import collision_only_field_xml
        world=root.find('worldbody')
        world.find('body').insert(0,ET.Element('freejoint',name='root'))
        world.append(ET.fromstring(collision_only_field_xml()))
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))


def render(renderer,d,look,dist,az,el):
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:]=look
    cam.distance=dist
    cam.azimuth=az
    cam.elevation=el
    opt=mj.MjvOption()
    opt.geomgroup[3]=1
    renderer.update_scene(d,camera=cam,scene_option=opt)
    renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=False
    return Image.fromarray(renderer.render())


def bar(d,y,name,value,unit,ratio):
    text(d,918,y,name,19,SOFT)
    text(d,1092,y,f'{value:6.1f} {unit}',19,WHITE)
    d.rounded_rectangle((918,y+39,1235,y+47),4,fill='#30455a')
    d.rounded_rectangle((918,y+39,918+int(317*max(0,min(1,ratio))),y+47),4,fill=ACCENT)


def motion(filename,previews=False):
    m=visual_model()
    d=mj.MjData(m)
    initial=m.geom_rgba.copy()
    pipe=None if previews else encoder(filename)
    corners=['front_left','front_right','rear_left','rear_right']
    titles=['左前','右前','左后','右后']
    seen=set()
    with mj.Renderer(m,height=576,width=860) as rr:
        for chapter,sec in enumerate([5,8,8,6,5,8,4,4]+[4]*8):
            for frame in ([int(sec*FPS*.42)] if previews else range(sec*FPS)):
                d.qpos[:]=0.
                f=frame/(sec*FPS)
                def setq(name,q):
                    d.joint(name+'_joint').qpos[0]=q
                    seen.add(name+'_joint')
                def pulse(t):
                    return .5-.5*math.cos(2*math.pi*t)
                def ease(t):
                    return t*t*(3-2*t)
                def turn(t):
                    return math.sin(2*math.pi*t)
                look=(0,0,.36)
                dist,az,el=2.,130.,-19.
                labels=[]
                rows=[]
                note='关节运动学演示   /   固定基座、无接触求解，时间已压缩。轮面橙线为转角标记。'
                if chapter==0:
                    title='四排独立升降轮  ·  V4 紧凑型'
                    az=128+160*f
                    labels=['29 个可动关节','四舵轮底盘      8','上装与夹爪      5','爬阶升降柱      8','辅助轮驱动      8','外宽   736 mm','空载估算   53.1 kg']
                elif chapter<3:
                    idx=int(f*4)
                    u=f*4-idx
                    steer=chapter==1
                    prefix='steer_' if steer else 'wheel_'
                    title='四舵轮  /  '+('独立转向' if steer else '轮毂驱动')
                    for i,corner in enumerate(corners):
                        value=(65*turn(u) if steer else 360*ease(u)) if i==idx else 0
                        setq(prefix+corner,math.radians(value))
                        rows.append((titles[i],value,'°',abs(value)/(65 if steer else 360)))
                    look=(0,0,-.02)
                    dist,az,el=1.5,110 if idx%2 else -110,50
                    labels=[titles[idx]+'轮',prefix+corners[idx]+'_joint','绕局部 Z 轴' if steer else '绕局部 Y 轴']
                elif chapter<8:
                    part=['lift','reach','wrist','jaw_left','jaw_right'][chapter-3]
                    title=['主升降','水平伸缩','翻转塔顶','左夹爪','右夹爪'][chapter-3]
                    v=pulse(f)
                    lift=.815*v if chapter==3 else .31
                    reach=0 if chapter==3 else .521*v if chapter==4 else .40
                    wrist=math.pi*turn(f) if chapter==5 else 0
                    left=.075*v if chapter==6 else 0
                    right=.075*v if chapter==7 else 0
                    for key,val in zip(['lift','reach','wrist','jaw_left','jaw_right'],[lift,reach,wrist,left,right]):
                        setq(key,val)
                    rows=[('升降',lift*1000,'mm',lift/.815),('伸缩',reach*1000,'mm',reach/.521),
                          ('翻腕',math.degrees(wrist),'°',abs(wrist)/math.pi),('左爪',left*1000,'mm',left/.075),
                          ('右爪',right*1000,'mm',right/.075)]
                    labels=[title,part+'_joint',['沿 Z 轴  0–815 mm','沿 X 轴  0–521 mm','绕 X 轴  ±180°','向左张开  75 mm','向右张开  75 mm'][chapter-3]]
                    if chapter==3:
                        look,dist,az=(0,0,.81),2.72,115
                    elif chapter==4:
                        look,dist,az=(.29,0,.435),1.58,117
                    else:
                        look,dist,az,el=(.465,0,.435),.88,167,-12
                    note='浅色导向线为示意，半透明显示上装。橙色为左爪，绿色为右爪。本段不验证碰撞或受力。'
                else:
                    idx=chapter-8
                    n=NAMES[idx]
                    title='爬阶机构   /   '+['前排','中前排','中后排','后排'][idx//2]+('左侧' if idx%2==0 else '右侧')
                    q=.45*pulse(f)
                    angle=2*math.pi*ease(f)
                    setq(n,q)
                    setq(n+'_wheel',angle)
                    labels=[title.split()[-1],n+'_joint',n+'_wheel_joint']
                    rows=[('升降柱伸长',q*1000,'mm',q/.45),('轮轴旋转',math.degrees(angle),'°',angle/(2*math.pi))]
                    dist,az,el=1.78,90 if idx%2 else -90,-6
                    look=(0,0,.07)
                if chapter in (1,2):
                    for g in range(m.ngeom):
                        body=m.body(m.geom_bodyid[g]).name
                        if body.startswith(('wheel_','steer_')) and 'jack' not in body:
                            m.geom_rgba[g,3]=1 if corners[idx] in body else .32
                elif chapter==3:
                    m.geom_rgba[:]=initial
                # Shorten the display guide to the instantaneous joint span.
                span=d.joint('reach_joint').qpos[0]+.065
                m.geom('reach_axis').size[1]=span/2
                m.geom('reach_axis').pos[0]=span/2
                mj.mj_forward(m,d)
                im,dr=panel(title,f'{chapter+1:02}   /   16     关节演示',note)
                im.paste(render(rr,d,look,dist,az,el),(20,80))
                for i,label in enumerate(labels):
                    text(dr,919,101+i*51,label,23 if not i else 18,ACCENT if not i else WHITE)
                for i,row in enumerate(rows):
                    bar(dr,272+71*i,*row)
                if chapter>=8:
                    for j in range(4):
                        text(dr,1044,420+52*j,['前排','中前','中后','后排'][j],17,SOFT)
                        for side in range(2):
                            a=950+side*251
                            b=437+52*j
                            dr.ellipse((a-13,b-13,a+13,b+13),fill=GOLD if idx==j*2+side else '#4c6378')
                if previews:
                    im.save(str(filename)+str(chapter)+'.jpg')
                else:
                    pipe.stdin.write(im.tobytes())
    assert seen=={m.joint(i).name for i in range(m.njnt)} and len(seen)==29
    if pipe:
        finish(pipe)


def physics(filename):
    """Draw solver frames directly. All tracing is read-only."""
    import json
    import yaml
    from physim.contact_stairs import STAIRS
    pipe=encoder(filename)
    results=[]
    names={'settle':'静置检查','raise':'八轮接地，抬升底盘','approach':'靠近台阶边沿',
           'unload':'收起过沿轮排','roll':'承重轮前驱','land':'放轮，转交载荷',
           'clear':'全部轮排越沿','park':'收起辅轮，主轮接地'}
    for section in ['entry','upper']:
        cfg=yaml.safe_load(STAIRS.read_text())['sections'][section]
        _,edge,h,_=cfg['first_edge']
        title='入口连续阶梯   /   4 × 150 mm' if section=='entry' else '二层至三层   /   300 mm'
        rr=None
        next_time=0.
        count=0
        def capture(m,d,phase,loads,z):
            nonlocal rr,next_time,count
            if d.time<next_time:
                return
            count+=1
            next_time=count/FPS*1.5
            if rr is None:
                rr=mj.Renderer(m,height=576,width=860)
                m.vis.headlight.ambient[:]=[.68,.68,.68]
                m.vis.headlight.diffuse[:]=[.5,.5,.5]
                for i in range(m.ngeom):
                    name=m.geom(i).name
                    body=m.body(m.geom_bodyid[i]).name
                    if m.geom_group[i]==3:
                        m.geom_rgba[i]=[.49,.59,.68,1] if 'step' in name else [.29,.4,.5,1]
                        if any(tag in name for tag in ('wall','fence','divider','pedestal','ball','tower')):
                            m.geom_rgba[i,3]=0.
                    elif 'wheel_' in body:
                        m.geom_rgba[i]=[.075,.14,.19,1]
                    elif body=='base_link' and m.geom_size[i,0]>.2:
                        m.geom_rgba[i]=[.12,.45,.69,1]
            pos=d.body('base_link').xpos
            im,dr=panel(title,'动力学实测   /   1.5×','空载   ·   碰撞体视图      右侧单位 N，绿色为单轮载荷超过 5 N。底盘由轮地接触和执行器驱动。')
            im.paste(render(rr,d,pos+[0,.02,.15],2.47,-10,-12),(20,80))
            text(dr,919,95,names[phase],25,ACCENT)
            text(dr,919,143,f'仿真时间    {d.time:5.2f} s',20)
            tilt=math.degrees(math.acos(np.clip(d.body('base_link').xmat[8],-1,1)))
            text(dr,919,181,f'倾角   {tilt:.2f}°     承重   {sum(loads>5)} 轮',19,GOLD)
            text(dr,921,239,'轮排             左轮            右轮',19,SOFT)
            for i,label in enumerate(['前排','中前','中后','后排','主前','主后']):
                y=286+i*57
                text(dr,921,y,label,20)
                for j in [0,1]:
                    n=loads[i*2+j]
                    x=1024+110*j
                    text(dr,x,y,f'{n:5.1f}',20,ACCENT if n>5 else SOFT)
                    dr.rectangle((x,y+34,x+86,y+38),fill='#364860')
                    if n>5:
                        dr.rectangle((x,y+34,x+min(86,n*.32),y+38),fill=ACCENT)
            dr.rounded_rectangle((34,94,280,306),9,fill=INK)
            text(dr,48,103,'左轮侧投影  /  接触点',17)
            def xy(y,z):
                return (int(157-(y-pos[1])*244),int(174-(z-pos[2])*244))
            floor=[(edge-3,h)]+[(edge+s,h+z0) for s,z0 in cfg['surfaces']]+[(edge+4,0.)]
            for (y0,h0),(y1,_) in zip(floor,floor[1:]):
                a,b=xy(y1,h0)
                c,_=xy(y0,h0)
                if c>38 and a<277 and b<302:
                    dr.rectangle((max(a,38),max(b,134),min(c,277),302),fill='#47637b')
            for i,n in enumerate([n+'_wheel_link' for n in NAMES[::2]]+['wheel_front_left_link','wheel_rear_left_link']):
                _,y,zz=d.body(n).xpos
                u,v=xy(y,zz)
                r=11 if i<4 else 13
                if i<4:
                    dr.line((u,141,u,v),fill=GOLD,width=3)
                dr.ellipse((u-r,v-r,u+r,v+r),fill='#162333',outline=SOFT,width=2)
                if loads[2*i]>5:
                    _,contact=xy(y,z[2*i])
                    dr.ellipse((u-4,contact-4,u+4,contact+4),fill=ACCENT)
            pipe.stdin.write(im.tobytes())
        try:
            r=run(section,observer=capture)
        finally:
            if rr:
                rr.close()
        if not r['success']:
            raise RuntimeError(r['reason'])
        results.append(r)
    finish(pipe)
    Path(filename).with_suffix('.json').write_text(json.dumps(results,indent=2))


def ramp(filename):
    from physim.sprint import sprint
    pipe=encoder(filename)
    rr=None
    def capture(m,d,loads,speed,stroke,gap):
        nonlocal rr
        if rr is None:
            rr=mj.Renderer(m,height=576,width=860)
            m.vis.headlight.ambient[:]=[.68,.68,.68]
            m.vis.headlight.diffuse[:]=[.5,.5,.5]
            for i in range(m.ngeom):
                name=m.geom(i).name
                body=m.body(m.geom_bodyid[i]).name
                if m.geom_group[i]==3:
                    m.geom_rgba[i]=[.35,.58,.69,1] if 'ramp' in name else [.32,.40,.47,1]
                    if any(tag in name for tag in ('wall','fence','divider','pedestal','ball','tower')):
                        m.geom_rgba[i,3]=0.
                elif 'wheel_' in body:
                    m.geom_rgba[i]=[.075,.14,.19,1]
                elif body=='base_link' and m.geom_size[i,0]>.2:
                    m.geom_rgba[i]=[.12,.45,.69,1]
        im,dr=panel('红方坡道   /   水平 3.50 m   抬升 0.60 m','空载仿真   /   1×',
                    '预对中起步  ·  关节驱动  ·  四轮被动悬挂  ·  单点接触模型  ·  计时包含到顶后连续 0.25 s 停稳检查')
        im.paste(render(rr,d,d.body('base_link').xpos+[0,0,.06],2.65,14,-22),(20,80))
        text(dr,920,105,f'仿真时钟    {d.time:.2f} s',25,ACCENT)
        text(dr,920,166,f'车速    {speed:.2f} m/s',23)
        text(dr,920,214,f'底盘高度    {d.qpos[2]:.3f} m',20)
        text(dr,920,286,'轮位       载荷 N      行程 mm',19,GOLD)
        for i,n in enumerate(['左前','右前','左后','右后']):
            text(dr,920,340+i*55,n,20)
            text(dr,1010,340+i*55,f'{loads[i]:5.1f}',21,ACCENT)
            text(dr,1130,340+i*55,f'{stroke[i]:+5.1f}',21)
        text(dr,920,585,f'最小侧隙    {1000*gap:.1f} mm',20,SOFT)
        pipe.stdin.write(im.tobytes())
    try:
        result=sprint(observer=capture)
        if not result['pass_5s']:
            raise RuntimeError(result)
        print(result['time_s'])
    finally:
        if rr:
            rr.close()
        finish(pipe)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('part',choices=['motion','physics','ramp'])
    p.add_argument('output',type=Path)
    args=p.parse_args()
    dict(motion=motion,physics=physics,ramp=ramp)[args.part](args.output)
