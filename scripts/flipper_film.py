"""Kinematic inspection only."""
import sys
from gear_film import visual_model, mj, panel, render, encoder, finish, text, GOLD, ACCENT, FPS, math
from physim.flipper import OUT, BANKS

m=visual_model(OUT)
d=mj.MjData(m)
pipe=encoder(sys.argv[1])
with mj.Renderer(m,height=576,width=860) as rr:
    for k in range(20*FPS):
        t=k/FPS
        def ease(a,b):
            return .5-.5*math.cos(math.pi*min(1,max(0,(t-a)/(b-a))))
        lift=.18*(1-ease(2,5))+.31*ease(7,10)
        reach=.103+.418*ease(1,4)
        drop=.145*(ease(4,6)-ease(7,9))
        opening=.366+.022*ease(0,1)-.188*ease(5,7)+.15*ease(12,14)
        wrist=math.pi*ease(9,13)
        bank=.066*ease(14,16)
        front=.53*ease(15,18)
        rear=.24*ease(16,19)
        def setq(n,v):
            d.joint(n+'_joint').qpos[0]=v
        for n,v in [('lift',lift),('reach',reach),('drop',drop),('wrist',wrist)]:
            setq(n,v)
        for s in BANKS:
            setq('jaw_'+s,opening/2-.09)
            setq('bank_'+s,bank)
            setq(s+'_front',front)
            setq(s+'_rear',rear)
        for i in range(m.njnt):
            if '_wheel_' in m.joint(i).name:
                d.qpos[m.jnt_qposadr[i]]=max(0,t-16)*5
        mj.mj_forward(m,d)
        title='原版夹爪  /  前伸与下探' if t<7 else '夹持与翻腕  /  横向轴' if t<14 else '双侧驱动轮排  /  前后摆臂'
        im,dr=panel(title,'运动学检查','原始 BR 上装网格   ·   无负载关节演示   ·   未模拟抓取力、轮地接触或爬阶成功')
        p=d.body('wrist_link').xpos
        look,dist,az,el=(p,1.22,215,-19) if t<14 else ([0,0,.18],2.23,106,-15)
        im.paste(render(rr,d,look,dist,az,el),(20,80))
        for i,(label,value) in enumerate([('主升降',lift),('前伸行程',reach),('下探',drop),('夹爪净开口',opening),('翻腕',wrist),('轮排下放',bank),('前摆臂',front),('后摆臂',rear)]):
            text(dr,917,106+i*67,label,20)
            text(dr,1085,106+i*67,f'{math.degrees(value):6.1f}°' if i in (4,6,7) else f'{value*1000:5.1f} mm',20,GOLD if i<5 else ACCENT)
        pipe.stdin.write(im.tobytes())
finish(pipe)
