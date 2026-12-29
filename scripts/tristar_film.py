"""Record nominal dynamics directly from the solver at 20 fps."""
import sys
import numpy as np

from PIL import Image
from gear_film import visual_model,mj,render,encoder,finish,panel,text,ACCENT,GOLD,SOFT,math
from physim.tristar_trial import trial,OUT,simulate_depth


def side_view(rr,frame,pos):
    # Eliminate parallax between the near edge and the two tire planes.
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:]=pos+[0,0,.14]
    cam.distance=.81
    cam.azimuth=0
    cam.elevation=0
    cam.orthographic=1
    opt=mj.MjvOption()
    opt.geomgroup[3]=1
    rr.update_scene(frame,camera=cam,scene_option=opt)
    for lens in rr.scene.camera:
        lens.orthographic=1
        lens.frustum_top=.54
        lens.frustum_bottom=-.54
        lens.frustum_near=.015
        lens.frustum_far=1.45
    rr.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=False
    return Image.fromarray(rr.render())


def record(section,pipe):
    rr=None
    state={}
    view=visual_model(OUT,arena=True)
    frame=mj.MjData(view)
    # Only replay the measured states in the mesh scene. Physics stays separate.
    for i in range(view.ngeom):
        if view.geom_group[i]==3:
            name=view.geom(i).name
            view.geom_rgba[i]=[.48,.57,.67,1] if 'step' in name else [.32,.41,.52,1]
            if any(a in name for a in ('wall','fence','divider','pedestal','tower')):
                view.geom_rgba[i,3]=0
    def capture(m,d,loads):
        nonlocal rr
        if round(d.time*1000)%50!=1:
            return
        if rr is None:
            rr=mj.Renderer(view,height=576,width=860)
        for i in range(m.njnt):
            name=m.joint(i).name
            frame.joint(name).qpos[:]=d.joint(name).qpos
        mj.mj_forward(view,frame)
        title='入口连续阶梯    4 × 150 mm' if section=='entry' else '二层至三层    300 mm'
        im,dr=panel(title,'空载仿真   /   1×','绿色数字为载荷超过 5 N 的小轮    ·    四舵轮另计    ·    使用仿真位姿反馈    ·    深度窗为 106×60 仿真采样，行程误差仅供评分')
        pos=d.body('base_link').xpos
        # Approach side view only after the leading carriers are up.
        u=min(1,max(0,(d.time-(7.3 if section=='entry' else 3.1))/1.5))
        u=u*u*(3-2*u)
        if u>=.60:
            im.paste(side_view(rr,frame,pos),(20,80))
            text(dr,39,96,'正交侧视',17,SOFT)
        else:
            im.paste(render(rr,frame,pos+[0,0,.15-.11*u],2.28-.36*u,-25+24*u,-16+12*u),(20,80))
        depth,_,_=simulate_depth(m,d)
        gray=np.clip(1-np.nan_to_num(depth,nan=3.)/2.,0,1)
        pixels=np.stack([gray**3,gray,gray**.5],axis=-1)
        im.paste(Image.fromarray((pixels*255).astype(np.uint8)).resize((212,120),Image.Resampling.NEAREST),(30,93))
        dr.rectangle((30,213,242,246),fill='#142338')
        text(dr,40,217,'前视深度  ·  亮近暗远',16,SOFT)
        dr.rectangle((30,588,868,650),fill='#142338')
        text(dr,43,604,f"起始测距  {state['initial_range_m']:.3f} m     估计行程  {state['travel_m']:.3f} m     行程误差  {state['error_m']*1000:+.1f} mm",20,ACCENT)
        text(dr,918,99,f'仿真时间     {d.time:5.2f} s',24,ACCENT)
        angle=math.degrees(math.acos(max(-1,min(1,d.body('base_link').xmat[8]))))
        text(dr,918,151,f'车身倾角  {angle:.2f}°',19)
        stars=loads[4:].reshape(4,3)
        counts=(stars>5).sum(axis=1)
        paired=int(sum(counts==2))
        text(dr,918,200,'双轮承重      %d / 4 组'%paired,23,ACCENT if paired==4 else GOLD)
        text(dr,918,259,'轮组        A          B          C',19,SOFT)
        for i,row in enumerate(stars):
            y=310+58*i
            text(dr,918,y,['左前','右前','左后','右后'][i],19)
            for j,n in enumerate(row):
                text(dr,978+85*j,y,f'{n:5.1f}',19,ACCENT if n>5 else SOFT)
        text(dr,918,549,'上表为单轮竖直载荷  /  N',18,SOFT)
        text(dr,918,598,f'主轮承重   {sum(loads[:4]>5)} 轮',19,GOLD)
        pipe.stdin.write(im.tobytes())
    try:
        r=trial(section,observer=capture,hold_s=2.,telemetry=state.update)
        print(r,flush=True)
        if r['reason']!='settled':
            raise RuntimeError(r)
    finally:
        if rr:
            rr.close()


if __name__=='__main__':
    out=encoder(sys.argv[1])
    try:
        for section in ('entry','upper'):
            record(section,out)
    finally:
        finish(out)
