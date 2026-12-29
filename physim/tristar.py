"""Independent BR variant. Only remove the flipper assemblies and their mounts."""
import math
from .flipper import OUT as SOURCE
from .stair_gear import ET,body,vec,solid

OUT=SOURCE.with_name('br_v4_tristar.urdf')
R=math.sqrt(.0375)
TIRE=.047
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
    for c in CORNERS:
        x=.30 if c[0]=='f' else -.30
        sign=1 if c[1]=='l' else -1
        guide=body(root,'rail_'+c,'base_link',(x,sign*.318,0),'fixed',.85,(0,0,.12),(.017,.017,.001))
        solid(guide,(-x*.10,-sign*.019,.044),(.086,.045,.055),'jack_mount')
        solid(guide,(0,0,.15),(.045,.018,.48),'jack_rail')
        slide=body(root,'bank_'+c,'rail_'+c+'_link',(0,sign*.018,.15),'prismatic',1.2,(0,0,.12),(.015,.015,.001))
        root[-1].find('limit').attrib.update(upper='.54',velocity='1.2',effort='650')
        solid(slide,(0,0,.21),(.032,.016,.46),'jack_mount')
        star=body(root,'star_'+c,'bank_'+c+'_link',(0,sign*.019,0),'continuous',1.1,(0,0,0),(.008,.016,.008))
        root[-1].find('limit').attrib.update(velocity='8',effort='85')
        for i in range(3):
            a=-i*math.tau/3
            dx,dz=-R*math.sin(a),-R*math.cos(a)
            solid(star,(dx/2,0,dz/2),(.024,.018,R),'jack_rail')
            for g in star[-2:]:
                g.find('origin').set('rpy',vec(0,a,0))
            w=body(root,f'tri_{c}_wheel_{i}','star_'+c+'_link',(dx,sign*.026,dz),'continuous',.30,(0,0,0),(.00021,.00035,.00021))
            root[-1].find('limit').attrib.update(velocity='40',effort='9')
            solid(w,(0,0,0),(TIRE,.03),'jack_tire')
    ET.indent(root)
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)


if __name__=='__main__':
    generate()
