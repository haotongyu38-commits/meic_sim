"""Outboard powered screw carriages for the V4 URDF. Dimensions in metres."""
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/'robots/br_nuwa_v4.urdf'
URDF = ROOT/'robots/br_nuwa_v4_stair.urdf'
AXLES = (.225,.075,-.075,-.225)
NAMES = tuple(f'jack_{i}_{side}' for i in range(4) for side in ('l','r'))
R = .045
HOME = .121-.03-R
STROKE = .45
GUIDE_Y = .326
WHEEL_Y = .357
WIDTH = .022


def vec(*v):
    return ' '.join(f'{x:.9g}' for x in v)


def solid(link,xyz,shape,color):
    for tag in ('visual','collision'):
        part=ET.SubElement(link,tag)
        ET.SubElement(part,'origin',xyz=vec(*xyz),rpy='1.57079632679 0 0' if len(shape)==2 else '0 0 0')
        g=ET.SubElement(part,'geometry')
        if len(shape)==2:
            ET.SubElement(g,'cylinder',radius=str(shape[0]),length=str(shape[1]))
        else:
            ET.SubElement(g,'box',size=vec(*shape))
        if tag=='visual':
            ET.SubElement(part,'material',name=color)


def body(root,name,parent,xyz,kind,mass,com,inertia):
    link=ET.SubElement(root,'link',name=name+'_link')
    inertial=ET.SubElement(link,'inertial')
    ET.SubElement(inertial,'origin',xyz=vec(*com))
    ET.SubElement(inertial,'mass',value=str(mass))
    a,b,c=inertia
    ET.SubElement(inertial,'inertia',ixx=str(a),iyy=str(b),izz=str(c),ixy='0',ixz='0',iyz='0')
    j=ET.SubElement(root,'joint',name=name+'_joint',type=kind)
    ET.SubElement(j,'parent',link=parent)
    ET.SubElement(j,'child',link=name+'_link')
    ET.SubElement(j,'origin',xyz=vec(*xyz))
    if kind=='prismatic':
        ET.SubElement(j,'axis',xyz='0 0 -1')
        ET.SubElement(j,'limit',lower='0',upper=str(STROKE),effort='500',velocity='.25')
    elif kind=='continuous':
        ET.SubElement(j,'axis',xyz='0 1 0')
        ET.SubElement(j,'limit',effort='6',velocity='6')
    return link


def generate(path=URDF):
    root=ET.parse(SOURCE).getroot()
    root.set('name','br_nuwa_v4_stair')
    # Bound all four OBJ parts of each steering fork in its axle frame.
    for link in root.findall("link"):
        if link.get("name").startswith("steer_"):
            link.find("collision/origin").set("xyz","0 0 .028")
            link.find("collision/geometry/box").set("size",".078 .092 .080")
    for e in list(root):
        if e.get('name','').startswith('climb_'):
            root.remove(e)
    for name,color in [('jack_mount','.15 .28 .40 1'),('jack_rail','.88 .64 .18 1'),
                       ('jack_tire','.06 .08 .10 1'),('jack_screw','.72 .78 .86 1')]:
        ET.SubElement(ET.SubElement(root,'material',name=name),'color',rgba=color)
    for i,name in enumerate(NAMES):
        side=1 if i%2==0 else -1
        mount=body(root,name+'_guide','base_link',(AXLES[i//2],side*GUIDE_Y,0),'fixed',
                   .85,(0,0,.085),(.003,.003,.001))
        # Two cheeks surround a through-running screw/rail cassette.
        solid(mount,(0,-side*.046,.094),(.108,.024,.022),'jack_mount')
        solid(mount,(0,-side*.036,.115),(.108,.044,.020),'jack_mount')
        solid(mount,(0,-side*.015,.077),(.108,.002,.056),'jack_mount')
        for sign in (-1,1):
            solid(mount,(sign*.043,0,.085),(.016,.030,.15),'jack_mount')
        # Nut housing around the vertical screw. Clearance for the translating shaft.
        for sign in (-1,1):
            solid(mount,(.016+sign*.014,0,.08),(.008,.028,.042),'jack_mount')
        solid(mount,(.016,side*.017,.08),(.036,.006,.042),'jack_mount')
        ram=body(root,name,name+'_guide_link',(0,0,-.03),'prismatic',.75,
                 (0,0,.275),(.028,.028,.0004))
        solid(ram,(-.017,0,.328),(.028,.024,.632),'jack_rail')
        solid(ram,(0,0,0),(.066,.024,.024),'jack_rail')
        for tag in ('visual','collision'):
            part=ET.SubElement(ram,tag)
            ET.SubElement(part,'origin',xyz='.016 0 .328')
            ET.SubElement(ET.SubElement(part,'geometry'),'cylinder',radius='.008',length='.632')
            if tag=='visual':
                ET.SubElement(part,'material',name='jack_screw')
        solid(ram,(0,side*.0215,0),(.024,.019,.024),'jack_mount')
        wheel=body(root,name+'_wheel',name+'_link',(0,side*(WHEEL_Y-GUIDE_Y),0),'continuous',
                   .5,(0,0,0),(.0002733,.00050625,.0002733))
        solid(wheel,(0,0,0),(R,WIDTH),'jack_tire')
    ET.indent(root)
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)


if __name__=='__main__':
    generate()
