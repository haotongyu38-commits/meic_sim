"""Independent BR variant. Only remove the flipper assemblies and their mounts."""
import math
from .flipper import OUT as SOURCE
from .stair_gear import ET,body,vec,solid

OUT=SOURCE.with_name('br_v4_tristar.urdf')
R=.185
TIRE=.058
CORNERS=('fl','fr','rl','rr')


def generate(path=OUT):
    root=ET.parse(SOURCE).getroot()
    root.set('name','br_v4_tristar')
    for e in list(root):
        if e.get('name','').startswith(('bank_','left_front_','right_front_','left_rear_','right_rear_')):
            root.remove(e)
    base=root.find("link[@name='base_link']")
    old=[g for g in base if g.find("geometry/box[@size='0.032 0.034 0.065']") is not None]
    assert len(old)==8
    for g in old:
        base.remove(g)
    def trim(link,pos,shape,material):
        solid(link,pos,shape,material)
        link.remove(link[-1])  # Cosmetic insert inside the collision envelope.

    for c in CORNERS:
        x=.30 if c[0]=='f' else -.30
        sign=1 if c[1]=='l' else -1
        guide=body(root,'rail_'+c,'base_link',(x,sign*.317,0),'fixed',.85,(0,0,.095),(.0099,.0099,.001))
        solid(guide,(-x*.10,-sign*.023,.044),(.086,.040,.055),'jack_mount')
        solid(guide,(0,0,.095),(.045,.012,.37),'c_111925')
        slide=body(root,'bank_'+c,'rail_'+c+'_link',(0,sign*.014,.15),'prismatic',1.2,(0,0,.155),(.0123,.0123,.001))
        root[-1].find('limit').attrib.update(upper='.49',velocity='1.2',effort='650')
        solid(slide,(0,0,.155),(.032,.012,.35),'c_8295a8')
        star=body(root,'star_'+c,'bank_'+c+'_link',(0,sign*.012,0),'continuous',1.1,(0,0,0),(.0073,.0146,.0073))
        root[-1].find('limit').attrib.update(velocity='8',effort='85')
        trim(star,(0,0,0),(.034,.010),'c_111925')
        trim(star,(0,sign*.005,0),(.020,.002),'c_f3f7fd')
        for i in range(3):
            a=-i*math.tau/3
            dx,dz=-R*math.sin(a),-R*math.cos(a)
            solid(star,(dx/2,0,dz/2),(.026,.010,R),'c_ea2539')
            for g in star[-2:]:
                g.find('origin').set('rpy',vec(0,a,0))
            w=body(root,f'tri_{c}_wheel_{i}','star_'+c+'_link',(dx,sign*.016,dz),'continuous',.30,(0,0,0),(.000262,.000505,.000262))
            root[-1].find('limit').attrib.update(velocity='40',effort='9')
            solid(w,(0,0,0),(TIRE,.020),'jack_tire')
            trim(w,(0,sign*.0101,0),(.031,.0002),'c_8295a8')
            trim(w,(0,sign*.0103,0),(.021,.0002),'c_ea2539')
            trim(w,(0,sign*.0105,0),(.009,.0002),'c_f3f7fd')
    ET.indent(root)
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)


if __name__=='__main__':
    generate()
