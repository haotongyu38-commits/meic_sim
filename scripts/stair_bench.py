"""Run the stair URDF against the existing arena collision geometry."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from physim.stair_trial import run

CASES=[(0,.85,0,0),(2,.65,.01,.008),(4,.75,-.01,-.008),(0,.55,.015,.012)]


class Movie:
    def __init__(self,path):
        import mujoco as mj
        from PIL import ImageFont
        self.font=ImageFont.truetype('DejaVuSans.ttf',18)
        self.mj=mj
        self.pipe=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','rgb24',
            '-s','1000x600','-r','12','-i','-','-an','-c:v','libx264','-threads','3','-crf','17',
            '-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)
        self.renderer=None
        self.last=-1.

    def __call__(self,m,d,phase,loads,z):
        from PIL import Image,ImageDraw
        mj=self.mj
        if self.renderer is None:
            self.renderer=mj.Renderer(m,height=600,width=1000)
            self.last=-1.
        if d.time-self.last<.239:
            return
        self.last=d.time
        cam=mj.MjvCamera()
        mj.mjv_defaultCamera(cam)
        pos=d.body('base_link').xpos
        cam.lookat[:]=[pos[0],pos[1]+.08,pos[2]+.12]
        cam.distance=2.85
        cam.azimuth=-14.
        cam.elevation=-15.
        opt=mj.MjvOption()
        opt.geomgroup[3]=1
        m.vis.headlight.ambient[:]=[.72,.72,.72]
        m.vis.headlight.diffuse[:]=[.48,.48,.48]
        self.renderer.update_scene(d,camera=cam,scene_option=opt)
        scene=self.renderer.scene
        scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=False
        for i in range(scene.ngeom):
            g=scene.geoms[i]
            if g.objtype!=mj.mjtObj.mjOBJ_GEOM or g.objid<0:
                continue
            name=m.geom(g.objid).name
            body=m.body(m.geom_bodyid[g.objid]).name
            if m.geom_group[g.objid]==3:
                g.rgba[:]=[.49,.59,.68,1] if 'step' in name else [.29,.4,.5,1]
                if any(tag in name for tag in ("wall","fence","divider","pedestal","ball","tower")):
                    g.rgba[3]=0
            elif "wheel_" in body:
                g.rgba[:]=[.08,.14,.17,1]
            elif body=='base_link' and g.size[0]>.2:
                g.rgba[:]=[.12,.45,.69,1]
        im=Image.fromarray(self.renderer.render())
        draw=ImageDraw.Draw(im)
        draw.rectangle((0,0,1000,46),fill='#101f2d')
        draw.text((18,10),f'BR  /  {self.section.upper()}    {d.time:05.2f} s     {phase.upper()}       loaded wheels   {sum(loads>5)} / 12      ~3x',font=self.font,fill='white')
        draw.rectangle((0,508,1000,600),fill='#101f2d')
        draw.text((16,516),'Wheel load (N)      front          inner F          inner R          rear             main F          main R',font=self.font,fill='#bed3e5')
        for i,v in enumerate(loads):
            draw.text((180+i//2*140,548+(i%2)*23),f'{"LR"[i%2]}   {v:5.1f}',font=self.font,fill='#6aefc4' if v>5 else '#8299ac')
        # Orthographic left-side section from simulated wheel centres and
        # terrain profile. Mark only measured supporting contacts.
        from physim.stair_gear import NAMES
        import yaml
        from physim.contact_stairs import STAIRS
        cfg=yaml.safe_load(STAIRS.read_text())['sections'][self.section]
        _,sy,z0,_=cfg['first_edge']
        draw.rounded_rectangle((10,65,309,321),8,fill='#101f2d')
        draw.text((22,75),'Side view  /  left wheels',font=self.font,fill='white')
        def xy(y,z):
            return (int(158-(y-pos[1])*315),int(153-(z-pos[2])*315))
        floor=[(sy-3,z0)]+[(sy+s,z0+h) for s,h in cfg['surfaces']]+[(sy+4,0.)]
        for (y0,h),(y1,_) in zip(floor,floor[1:]):
            a,b=xy(y1,h)
            c,_=xy(y0,h)
            if c>13 and a<306 and b<316:
                draw.rectangle((max(a,13),max(b,110),min(c,306),316),fill='#47637b')
        for i,n in enumerate([n+'_wheel_link' for n in NAMES[::2]]+
                             ['wheel_front_left_link','wheel_rear_left_link']):
            _,y,h=d.body(n).xpos
            u,v=xy(y,h)
            r=14 if i<4 else 17
            if i<4:
                draw.line((u,123,u,v),fill='#e7b644',width=4)
            draw.ellipse((u-r,v-r,u+r,v+r),fill='#162333',outline='#a3b3cc',width=2)
            if loads[2*i]>5:
                _,contact=xy(y,z[2*i])
                draw.ellipse((u-4,contact-4,u+4,contact+4),fill='#55ffbe')
        self.pipe.stdin.write(im.tobytes())

    def reset(self):
        if self.renderer:
            self.renderer.close()
            self.renderer=None

    def close(self):
        self.reset()
        self.pipe.stdin.close()
        if self.pipe.wait():
            raise RuntimeError('video encoder failed')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--section',choices=['entry','upper','both'],default='both')
    p.add_argument('--matrix',action='store_true')
    p.add_argument('--video',type=Path)
    p.add_argument('--output',type=Path)
    args=p.parse_args()
    movie=Movie(args.video) if args.video else None
    results=[]
    try:
        for section in (('entry','upper') if args.section=='both' else [args.section]):
            if movie:
                movie.section=section
            for i,case in enumerate(CASES if args.matrix else CASES[:1]):
                r=run(section,*case,observer=movie if not i else None)
                if movie:
                    movie.reset()
                results.append(r)
                print(json.dumps({k:v for k,v in r.items() if k!='trace'}),flush=True)
    finally:
        if movie:
            movie.close()
    if args.output:
        args.output.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    return 0 if all(r['success'] for r in results) else 2


if __name__=='__main__':
    sys.exit(main())
