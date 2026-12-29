"""Record nominal dynamics directly from the solver at 20 fps."""
import sys
from gear_film import mj,render,encoder,finish,panel,text,ACCENT,GOLD,SOFT,math
from physim.tristar_trial import trial


def record(section,pipe):
    rr=None
    def capture(m,d,loads):
        nonlocal rr
        if round(d.time*1000)%50!=1:
            return
        if rr is None:
            rr=mj.Renderer(m,height=576,width=860)
            m.vis.headlight.ambient[:]=[.72,.72,.72]
            m.vis.headlight.diffuse[:]=[.5,.5,.5]
            for i in range(m.ngeom):
                b=m.body(m.geom_bodyid[i]).name
                name=m.geom(i).name
                if m.geom_group[i]==3:
                    m.geom_rgba[i]=[.47,.56,.68,1] if 'step' in name else [.29,.4,.5,1]
                    if any(a in name for a in ('wall','fence','divider','pedestal','tower')):
                        m.geom_rgba[i,3]=0
                elif 'wheel' in b:
                    m.geom_rgba[i]=[.06,.11,.16,1]
                elif b.startswith('star'):
                    m.geom_rgba[i]=[1,.58,.1,1]
                else:
                    m.geom_rgba[i]=[.15,.46,.69,1]
        title='入口连续阶梯    4 × 150 mm' if section=='entry' else '二层至三层    300 mm'
        im,dr=panel(title,'空载仿真   /   1×','碰撞体视图   ·   四角载荷为主轮和三个星轮小轮之和   ·   使用仿真位姿反馈，未接入自主导航')
        pos=d.body('base_link').xpos
        im.paste(render(rr,d,pos+[0,0,.06],2.32,-9,-9),(20,80))
        text(dr,918,102,f'仿真时间     {d.time:5.2f} s',25,ACCENT)
        angle=math.degrees(math.acos(max(-1,min(1,d.body('base_link').xmat[8]))))
        text(dr,918,160,f'倾角  {angle:.2f}°    承重  {sum(loads>5)} 轮',20)
        text(dr,918,240,'位置       载荷 N       下放 mm',19,SOFT)
        for i,c in enumerate(('fl','fr','rl','rr')):
            y=296+70*i
            text(dr,918,y,['左前','右前','左后','右后'][i],20)
            text(dr,1010,y,f'{loads[i]+sum(loads[4+3*i:7+3*i]):5.1f}',21,ACCENT)
            text(dr,1136,y,f"{1000*d.joint('bank_'+c+'_joint').qpos[0]:5.1f}",21,GOLD)
        text(dr,918,592,'橙色为主动翻转轮架',19,GOLD)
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
