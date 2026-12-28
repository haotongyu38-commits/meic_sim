"""Experimental deployable driven roller banks and articulated ends."""
import json
from .stair_gear import ROOT, URDF, ET, vec, body, solid

OUT=URDF.with_name('br_v4_flipper.urdf')
BANKS=('left','right')


def generate(path=OUT):
    r=ET.parse(URDF).getroot()
    r.set('name','br_v4_flipper')
    for e in list(r):
        if e.get('name','').startswith('jack_') and e.tag!='material':
            r.remove(e)
    def joint(n):
        return r.find(f"joint[@name='{n}_joint']")
    manifest=json.loads((ROOT/'models/web_vehicles/red_BR/mesh_manifest.json').read_text())
    chassis=r.find("link[@name='base_link']")
    for v in chassis.findall("visual"):
        mesh=v.find("geometry/mesh")
        filename=mesh.get("filename").split("/")[-1]
        if filename=="base_link_1a202a.obj":
            chassis.remove(v)
        else:
            mesh.set("filename","../models/web_vehicles/red_BR/"+filename)
    for name,offset in [('lift',(0,0,-.295)),('reach',(-.168,0,-.295)),
                        ('jaw_left',(-.168,-.183,-.295)),('jaw_right',(-.168,.183,-.295))]:
        link=r.find(f"link[@name='{name}_link']")
        for e in link.findall('visual')+link.findall('collision'):
            link.remove(e)
        for g in manifest['links'][name+'_link']['groups']:
            v=ET.SubElement(link,'visual')
            ET.SubElement(v,'origin',xyz=vec(*offset))
            ET.SubElement(ET.SubElement(v,'geometry'),'mesh',filename='../models/web_vehicles/'+g['mesh'])
            c=g['color_hex']
            mat='br_'+c
            if r.find(f"material[@name='{mat}']") is None:
                rgba=vec(*[int(c[i:i+2],16)/255 for i in (0,2,4)],1)
                ET.SubElement(ET.SubElement(r,'material',name=mat),'color',rgba=rgba)
            ET.SubElement(v,'material',name=mat)
        def box(pos,size):
            col=ET.SubElement(link,'collision')
            ET.SubElement(col,'origin',xyz=vec(*pos))
            ET.SubElement(ET.SubElement(col,'geometry'),'box',size=vec(*size))
        if name.startswith('jaw'):
            sign=1 if name.endswith('left') else -1
            j=joint(name)
            j.find('origin').set('xyz',vec(0,sign*.09,0))
            j.find('limit').set('upper','.104')
            box((0,sign*.027,0),(.156,.02,.099))
            for x in (-.044,.044):
                box((x,sign*.006,0),(.05,.012,.05))
        else:
            for sign in (-1,1):
                if name=='lift':
                    box((.063,.234*sign,.063),(.40,.055,.076))
                else:
                    box((0,.240*sign,.023),(.105,.058,.146))
    lift=r.find("link[@name='lift_link']/inertial")
    lift.find('origin').set('xyz','.06 0 .063')
    drop=body(r,'drop','reach_link',(0,0,0),'prismatic',.45,(0,0,0),(.01,.001,.01))
    joint('drop').find('limit').attrib.update(upper='.155',effort='100')
    joint('wrist').find('parent').set('link','drop_link')
    joint('wrist').find('axis').set('xyz','0 1 0')
    # Both side housings follow the drop. Keep the centre clear for the object.
    reach=r.find("link[@name='reach_link']")
    for part in reach.findall('visual')+reach.findall('collision'):
        reach.remove(part)
        drop.append(part)
    for sign in (-1,1):
        solid(reach,(-.255,sign*.234,.063),(.536,.028,.026),'jack_mount')
        solid(drop,(0,sign*.234,.135),(.023,.023,.19),'jack_mount')
    wrist=r.find("link[@name='wrist_link']")
    wrist.remove(wrist.find('visual'))
    for sign in (-1,1):
        solid(wrist,(0,sign*.217,0),(.018,.024,.024),'jack_rail')
    for side,sign in zip(BANKS,(1,-1)):
        base='bank_'+side
        link=body(r,base,'base_link',(0,sign*.321,-.028),'prismatic',1.4,(0,0,0),(.001,.03,.03))
        joint(base).find('limit').set('upper','.070')
        solid(link,(0,0,0),(.44,.016,.052),'jack_mount')
        for x in (-.15,.15):
            solid(link,(x,0,.066),(.022,.016,.105),'jack_mount')
            solid(r.find("link[@name='base_link']"),(x,sign*.303,.048),(.032,.034,.065),'jack_rail')
        def roller(parent,i,x):
            w=body(r,parent+'_wheel_'+str(i),parent+'_link',(x,sign*.026,0),'continuous',
                   .18,(0,0,0),(.00014,.00022,.00014))
            joint(parent+'_wheel_'+str(i)).find('limit').attrib.update(velocity='32',effort='3')
            solid(w,(0,0,0),(.049,.032),'jack_tire')
        for i in range(5):
            roller(base,i,(i-2)*.102)
        for end,k in [('front',1),('rear',-1)]:
            arm=side+'_'+end
            a=body(r,arm,base+'_link',(k*.204,0,0),'revolute',.65,(k*.21,0,0),(.0002,.01,.01))
            j=joint(arm)
            ET.SubElement(j,'axis',xyz=vec(0,-k,0))
            ET.SubElement(j,'limit',lower='-.45',upper='1.55',effort='65',velocity='2')
            # Offset arm plate inboard of the tire; keep wheel centres in line.
            solid(a,(0,0,.022),(.024,.016,.060),'jack_rail')
            solid(a,(k*.204,0,.042),(.432,.016,.022),'jack_rail')
            for i in range(1,5):
                solid(a,(k*i*.102,0,.022),(.024,.016,.060),'jack_mount')
                roller(arm,i,k*i*.102)
    ET.indent(r)
    ET.ElementTree(r).write(path,encoding='utf-8',xml_declaration=True)


if __name__=='__main__':
    generate()
