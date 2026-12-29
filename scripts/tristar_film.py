"""Record nominal dynamics directly from the solver at 20 fps."""
import sys
from gear_film import visual_model,mj,render,encoder,finish,panel,text,ACCENT,GOLD,SOFT,math
from physim.tristar_trial import trial,OUT


def record(section,pipe):
    rr=None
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
        im,dr=panel(title,'空载仿真   /   1×','原车网格   ·   四角载荷为主轮和三个星轮小轮之和   ·   使用仿真位姿反馈，未接入自主导航')
        pos=d.body('base_link').xpos
        im.paste(render(rr,frame,pos+[0,0,.15],2.28,-25,-16),(20,80))
        text(dr,918,102,f'仿真时间     {d.time:5.2f} s',25,ACCENT)
        angle=math.degrees(math.acos(max(-1,min(1,d.body('base_link').xmat[8]))))
        text(dr,918,160,f'倾角  {angle:.2f}°    承重  {sum(loads>5)} 轮',20)
        text(dr,918,240,'位置       载荷 N       下放 mm',19,SOFT)
        for i,c in enumerate(('fl','fr','rl','rr')):
            y=296+70*i
            text(dr,918,y,['左前','右前','左后','右后'][i],20)
            text(dr,1010,y,f'{loads[i]+sum(loads[4+3*i:7+3*i]):5.1f}',21,ACCENT)
            text(dr,1136,y,f"{1000*d.joint('bank_'+c+'_joint').qpos[0]:5.1f}",21,GOLD)
        text(dr,918,592,f'升降偏差   {1000*(d.joint("lift_joint").qpos[0]-.30):+.3f} mm',19,GOLD)
        pipe.stdin.write(im.tobytes())
    try:
        r=trial(section,observer=capture)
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
