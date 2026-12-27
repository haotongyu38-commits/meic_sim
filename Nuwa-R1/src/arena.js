import * as T from 'three'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'

function paint(w,h,draw) {
  const el=document.createElement('canvas')
  el.width=w;el.height=h
  const c=el.getContext('2d')
  draw(c,w,h)
  const t=new T.CanvasTexture(el)
  t.colorSpace=T.SRGBColorSpace
  t.anisotropy=8
  return t
}
function emblem(c,x,y,scale,clr){
  c.save();c.translate(x,y);c.scale(scale/48,scale/48);c.translate(-24,-24)
  c.fillStyle=clr
  c.fill(new Path2D('M24 2 L47 14 L36 20 L24 14 L12 20 L1 14 Z M1 20 L24 32 L47 20 L47 31 L24 44 L1 31 Z M24 19 L32 23 L24 27 L16 23 Z'))
  c.restore()
}
const grey='#adb9c7',dark='#1e2a3b', ivory='#fff2bb'
const red='#e3293d',blue='#1564ee'
function tile(c,x,z,w,h,color){c.fillStyle=color;c.fillRect(x-w/2,z-h/2,w,h)}
function out(c,x,z,w,h,stroke,width=.015){c.strokeStyle=stroke;c.lineWidth=width;c.strokeRect(x-w/2,z-h/2,w,h)}
function stenc(c,x,z,text,size,color,angle=0){
  c.save();c.translate(x,z);c.rotate(angle);c.fillStyle=color
  c.font='900 '+size*1000+'px Bahnschrift, Arial, "Microsoft YaHei"'
  c.textAlign='center';c.textBaseline='middle'
  c.scale(.001,.001);c.fillText(text,0,0);c.restore()
}
function grid(c,w,h,gap,col,thick=.006) {
  for(let x=-w/2+gap;x<w/2-.01;x+=gap)tile(c,x,0,thick,h,col)
  for(let z=-h/2+gap;z<h/2-.01;z+=gap)tile(c,0,z,w,thick,col)
}
function rim(c,x,z,w,h,size=.14,alpha=.24) {
  c.save()
  c.translate(x,z)
  for(let i=0;i<4;i++){
    const a=(i%2?h:w),b=(i%2?w:h)
    const grad=c.createLinearGradient(0,b/2,0,b/2+size)
    grad.addColorStop(0,'rgba(10,24,35,'+alpha+')');grad.addColorStop(.34,'rgba(10,24,35,'+alpha*.39+')');grad.addColorStop(1,'rgba(10,24,35,0)')
    tile(c,0,b/2+size/2,a,size,grad);c.rotate(Math.PI/2)
  }
  c.restore()
}
function target(c,x,z){
  tile(c,x,z,.50,.50,'#177144')
  tile(c,x,z,.435,.435,'#258657')
  out(c,x,z,.455,.455,'#c0ebcc',.012)
  tile(c,x,z,.12,.012,'#b6e4c1');tile(c,x,z,.012,.12,'#b6e4c1')
  for(const i of [-1,1]) for(const j of [-1,1]){
    tile(c,x+.19*i,z+.222*j,.08,.021,'white');tile(c,x+.222*i,z+.19*j,.021,.08,'white')
  }
}
function platform(w,res,draw){
  return paint(res,res,(c,n)=>{
    c.scale(n/w,n/w);c.translate(w/2,w/2);draw(c)
    const d=c.getImageData(0,0,n,n)
    let seed=153
    for(let i=0;i<d.data.length;i+=4){
      seed=seed*16807%2147483647
      const v=(seed/2147483647-.5)*6
      for(let k=0;k<3;k++)d.data[i+k]+=v
    }
    c.putImageData(d,0,0)
  })
}
function floorMap(){
  return platform(11,2048,c=>{
    tile(c,-2.75,0,5.5,11,'#f0c8c9');tile(c,2.75,0,5.5,11,'#a7d3f5')
    grid(c,11,11,.5,'#5a5c7030')
    for(const i of [-1,1]){
      const col=i<0?red:blue,accent=i<0?'#bc354c':'#1260ac'
      out(c,i*2.74,0,5.34,10.86,'#ffffffc4',.022)
      tile(c,i*4.5,-5,2,1,i<0?'#ffab32':'#319bf1')
      out(c,i*4.5,-5,1.93,.93,'#fff',.025)
      tile(c,i*5.15,5.15,.7,.7,col);tile(c,i*4.35,5.15,.7,.7,col)
      for(const x of [4.35,5.15])out(c,i*x,5.15,.64,.64,'#ffffffd9',.02)
      stenc(c,i*4.72,4.63,'S T A R T',.16,accent)
      for(let k=0;k<3;k++){
        const z=-3.64+k*.16
        c.fillStyle='#ffffffc9';c.beginPath()
        c.moveTo(i*3.5,z-.1);c.lineTo(i*3.76,z+.025);c.lineTo(i*3.76,z+.09)
        c.lineTo(i*3.5,z-.035);c.lineTo(i*3.24,z+.09);c.lineTo(i*3.24,z+.025);c.closePath();c.fill()
      }
      rim(c,i*3.5,.15,1,4.9,.17,.29)
      c.globalAlpha=.75
      emblem(c,i*4.74,-1.52,.57,accent)
      stenc(c,i*4.74,.18,i<0?'RED  TEAM':'BLUE  TEAM',.34,accent,-Math.PI/2*i)
      c.globalAlpha=1
      for(let k=0;k<3;k++)tile(c,i*4.74,1.8+k*.1,.64,.035,accent)
    }
    tile(c,0,-4.25,1,1,ivory)
    out(c,0,-4.25,.94,.94,'#ebaf34',.025)
    tile(c,0,4.25,1.2,1.2,'#aaadb3')
    out(c,0,4.25,1.18,1.18,'#fffdeb',.025)
    for(let i=-2;i<=2;i++)for(let j=-2;j<=2;j++)if((i+j)%2===0)tile(c,i*.2,4.25+j*.2,.2,.2,i||j?ivory:'#404354')
    rim(c,0,0,6,6,.26,.42)
  })
}
function l1Map(){
  return platform(6,1024,c=>{
    tile(c,-1.5,0,3,6,'#f3b19e');tile(c,1.5,0,3,6,'#8ad5df')
    grid(c,6,6,.5,'#333e5225')
    for(const i of [-1,1]){
      tile(c,0,i*2.575,1,.75,ivory)
      target(c,0,i*2.7)
      target(c,i*2.7,2.7);target(c,i*2.7,-2.7)
      tile(c,i*1.83,-2.6,.7,.7,i<0?red:blue)
      out(c,i*1.83,-2.6,.645,.645,'#ffffffe0',.015)
      stenc(c,i*1.83,-2.6,'BR',.21,'#fff')
      stenc(c,i*2.21,-.3,'L1',.43,'#fff9',-i*Math.PI/2)
      out(c,i*2.25,1.3,1.33,.9,'#ffffff8c',.02)
    }
    rim(c,0,0,3,3,.25,.45)
  })
}
function l2Map(){
  return platform(3,768,c=>{
    tile(c,0,0,3,3,'#c4cad1');grid(c,3,3,.5,'#263e5329')
    out(c,0,0,2.94,2.94,'#f6faff',.022)
    for(let r of [.35,.775,.83,1.16]){
      c.lineWidth=r===.83?.028:.012
      c.strokeStyle='#eef2f9';c.beginPath();c.arc(0,0,r,0,Math.PI*2);c.stroke()
    }
    for(let i=0;i<48;i++){
      c.rotate(Math.PI/24)
      tile(c,0,.91,i%4?.012:.024,i%4?.05:.10,'#fbfdff')
    }
    stenc(c,0,1.31,'L 2',.19,'#364655ac')
    for(const i of [-1,1])for(const j of [-1,1])target(c,i*1.25,j*1.25)
  })
}
function surroundings(){
  return platform(24,2048,c=>{
    tile(c,0,0,24,24,'#17202f')
    grid(c,24,24,1,'#2e3d50',.012);grid(c,24,24,3,'#405064',.018)
    for(let x=-12;x<13;x++)for(let z=-12;z<13;z++){
      tile(c,x,z,.072,.017,'#627186');tile(c,x,z,.017,.072,'#627186')
    }
    for(let j=0;j<4;j++){
      for(let k=-55;k<=55;k++) tile(c,k*.1,5.95,.011,k%5===0?.127:.052,'#b0d8fe8c')
      for(let k=-3;k<=3;k++){
        if(k===0)continue
        const x=k*1.75
        c.save();c.translate(x,6.42);c.transform(1,0,-.48,1,0,0)
        for(let l=-5;l<=5;l++)tile(c,l*.14,0,.078,.23,'#63768d66')
        c.restore()
      }
      tile(c,0,6.14,11.6,.022,'#a7c1df66')
      stenc(c,0,6.43,'R O B O C O N    /    2 0 2 7',.17,'#aabed499')
      c.rotate(Math.PI/2)
    }
    rim(c,0,0,11.24,11.24,.5,.75)
  })
}
function billboard(){
  return paint(2048,128,(c,w,h)=>{
    const grad=c.createLinearGradient(0,0,w,0)
    for(let [a,b] of [[0,'#db183e'],[.25,'#591128'],[.37,'#131d31'],[.63,'#131d31'],[.75,'#12326c'],[1,'#076efe']])grad.addColorStop(a,b)
    c.fillStyle=grad;c.fillRect(0,0,w,h)
    for(let x=0;x<2048;x+=4)for(let y=0;y<128;y+=4)tile(c,x,y,2,2,'#badaff1a')
    c.fillStyle='white';c.font='italic 900 78px Bahnschrift,Arial';c.textAlign='center';c.textBaseline='middle'
    c.fillText('ROBOCON  2027',1080,68);emblem(c,712,64,86,'#ffda45')
    for(const i of [-1,1]){
      for(let j=0;j<6;j++){
        const x=1024+i*(428+j*36)
        c.save();c.translate(x,45);c.transform(1,0,-.46*i,1,0,0)
        tile(c,0,18,19,60,'#ffffff91');c.restore()
      }
      c.font='italic 900 46px Bahnschrift,Arial';c.fillStyle='#ffffffde'
      c.fillText(i<0?'RED   TEAM':'BLUE   TEAM',1024+i*819,66)
    }
  })
}
function rampMap(i){
  return paint(256,896,(c,w,h)=>{
    c.fillStyle=i<0?'#cd8e80':'#72b7d2';c.fillRect(0,0,w,h)
    for(let k=0;k<35;k++)tile(c,w/2,k*25.6,238,2,'#1b1f3040')
    for(let x of [10,w-10])tile(c,x,h/2,4,h,'#ffffffbf')
    for(let z of [150,410,670])for(let j=0;j<2;j++){
      c.strokeStyle='#ffffffb8';c.lineWidth=11;c.beginPath()
      c.moveTo(61,z+j*43);c.lineTo(128,z+32+j*43);c.lineTo(195,z+j*43);c.stroke()
    }
  })
}
export function buildArena(scene){
  const materials=new Map(),batches=new Map()
  function paintMat(color,lit=true){
    const key=color+(lit?'a':'b')
    if(!materials.has(key))materials.set(key,lit?new T.MeshStandardMaterial({color,roughness:.72,metalness:.14}):new T.MeshBasicMaterial({color}))
    return materials.get(key)
  }
  function solid(x,y,z,w,h,d,mat,ry=0){
    const material=typeof mat==='string'?paintMat(mat):mat
    if(!batches.has(material))batches.set(material,[])
    batches.get(material).push(new T.BoxGeometry(w,h,d).rotateY(ry).translate(x,y,z))
  }
  function plane(map,w,d,x,y,z,ax=-Math.PI/2,lit=true){
    const material=lit?new T.MeshStandardMaterial({map,roughness:.77,metalness:.015}):new T.MeshBasicMaterial({map})
    const mesh=new T.Mesh(new T.PlaneGeometry(w,d),material)
    mesh.rotation.x=ax;mesh.position.set(x,y,z);mesh.receiveShadow=lit;scene.add(mesh)
    return mesh
  }
  function cylinder(x,z,r1,r2,h,y,color,hollow=false){
    const mesh=new T.Mesh(new T.CylinderGeometry(r1,r2,h,48,1,hollow),paintMat(color))
    mesh.position.set(x,y,z);mesh.receiveShadow=mesh.castShadow=true;scene.add(mesh);return mesh
  }
  plane(surroundings(),24,24,0,-.28,0,-Math.PI/2,false)
  solid(0,-.147,0,11.23,.25,11.23,dark)
  plane(floorMap(),11,11,0,0,0)
  solid(0,.29,0,6,.58,6,grey)
  solid(0,.565,0,6.01,.052,6.01,'#556277')
  solid(0,.596,0,6,.006,6,'#f9fafc')
  plane(l1Map(),6,6,0,.6,0)
  solid(0,.747,0,3,.292,3,'#8799aa')
  solid(0,.865,0,3.005,.042,3.005,'#53647a')
  plane(l2Map(),3,3,0,.9,0)
  for(const i of [-1,1]){
    const color=i<0?'#ff2446':'#1371ff'
    const lit=paintMat(i<0?'#ff364d':'#298aff',false)
    const white=paintMat(i<0?'#ffadb7':'#9acdff',false)
    const ledge='#623f2c'
    for(let j of [-1,1]){
      solid(i*2.78,-.075,j*5.622,5.51,.054,.022,lit)
      solid(i*2.78,-.066,j*5.637,5.48,.013,.012,white)
      for(let k=0;k<10;k++)solid(i*(.31+k*.535),-.176,j*5.625,.45,.016,.014,'#42526a')
      for(let k=0;k<3;k++){
        solid(i*(.5+k),.293,j*3.003,.019,.521,.009,'#7f8d9b')
        solid(i*(.25+k*.5),.748,j*1.502,.009,.238,.006,'#74899c')
      }
      solid(i*1.5,.435,j*3.004,2.92,.055,.01,color)
      solid(i*1.5,.393,j*3.004,2.92,.014,.01,'#edeff4')
      solid(i*1.5,.094,j*3.004,2.93,.046,.01,'#607086')
    }
    solid(i*5.622,-.075,0,.022,.054,11.2,lit)
    solid(i*5.637,-.066,0,.012,.013,11.2,white)
    solid(i*5.525,.04,0,.05,.08,11.1,ledge)
    solid(0,.04,i*5.525,11,.08,.05,ledge)
    solid(0,.025,i*(i<0?5.125:5.175),.03,.05,i<0?.75:.65,ledge)
    solid(0,.025,i*(i<0?3.375:3.325),.03,.05,i<0?.75:.65,ledge)
    solid(0,.625,i*1.85,.03,.05,.70,ledge)
    solid(0,.625,i*2.975,6,.05,.05,ledge)
    solid(i*2.975,.625,-1.075,.05,.05,3.75,ledge)
    solid(i*2.975,.625,2.375,.05,.05,1.15,ledge)
    const zone=i<0?'#ffad35':'#299ffe'
    solid(i*3.5,.297,1.3,1,.594,1,'#73859c')
    solid(i*3.5,.586,1.30,1,.028,1,zone)
    solid(i*4.004,.43,1.3,.012,.21,.98,zone)
    for(const side of [-1,1]){
      solid(i*3.5,.602,1.3+.45*side,.919,.003,.018,'#ffffff')
      solid(i*3.5+.45*side,.602,1.3,.018,.003,.90,'#ffffff')
    }
    const m=paintMat(i<0?'#d89080':'#69acca')
    for(let k=0;k<3;k++){
      const h=(3-k)*.15,z=1.95+k*.30
      solid(i*3.5,h/2,z,1,h,.30,m)
      solid(i*3.5,h+.001,z,1,.002,.298,i<0?'#efb9a7':'#93d2e1')
      solid(i*3.5,h+.003,z+.127,1,.003,.03,'#fff4ed')
    }
    // Vertical sides of the wedge, with the level end flush against the transfer square.
    const shape=new T.Shape()
    shape.moveTo(-.8,0);shape.lineTo(-.8,.596);shape.lineTo(2.7,0);shape.closePath()
    const wedge=new T.Mesh(new T.ExtrudeGeometry(shape,{depth:1,bevelEnabled:false}),m)
    wedge.rotation.y=Math.PI/2;wedge.position.x=i*3.5-.5;wedge.castShadow=true;scene.add(wedge)
    plane(rampMap(i),1,Math.hypot(3.5,.6),i*3.5,.3,-.95,-Math.PI/2-Math.atan2(.6,3.5))
    // outer competition surround
    solid(i*6.82,-.185,0,.074,.17,13.64,dark)
    solid(i*6.82,-.102,0,.029,.012,13.64,lit)
    solid(i*3.41,-.19,6.82,6.82,.17,.074,dark)
    solid(i*3.41,-.10,6.82,6.82,.01,.04,lit)
    solid(i*3.41,-.16,-6.68,6.82,.10,.08,lit)
    solid(i*3.41,.705,-6.84,6.8,.02,.05,lit)
  }
  for(const [z,y,h] of [[0,.9,.8],[-4.25,0,.5]]){
    cylinder(0,z,.18,.19,.025,y+.012,'#443a2a')
    cylinder(0,z,.135,.135,h-.06,y+(h-.06)/2,'#895006')
    for(let j=0;j<3;j++)cylinder(0,z,.137,.137,.013,y+.055+j*.033,'#df9d23')
    cylinder(0,z,.135,.135,.07,y+h-.035,'#daa125',true)
    const ring=new T.Mesh(new T.RingGeometry(.09,.135,48),paintMat('#fcd66d'))
    ring.position.set(0,y+h,z);ring.rotation.x=-Math.PI/2;scene.add(ring)
    cylinder(0,z,.09,.09,.067,y+h-.036,'#633912',true).material.side=T.DoubleSide
  }
  solid(0,.204,-6.97,13.74,1,.23,dark)
  plane(billboard(),13.64,.852,0,.267,-6.849,0,false)
  // Ribbed grandstands, luminous aisle edges and rows of arena seats.
  const stands=new T.Group()
  for(let j=0;j<4;j++){
    const row=new T.Group()
    row.rotation.y=j*Math.PI/2;stands.add(row)
    for(let k=0;k<6;k++){
      const geo=new T.BoxGeometry(25,.365,1)
      const m=new T.Mesh(geo,paintMat('#0d1522'))
      m.position.set(0,.05+.36*k,-8.2-k);row.add(m)
      const strip=new T.Mesh(new T.BoxGeometry(25,.024,.024),paintMat('#475a74',false))
      strip.position.set(0,.19+.36*k,-7.69-k);row.add(strip)
    }
    const seat=new T.InstancedMesh(new T.BoxGeometry(.406,.39,.115),paintMat('#ffffff'),6*44)
    const base=new T.InstancedMesh(new T.BoxGeometry(.40,.075,.38),paintMat('#ffffff'),6*44)
    let count=0
    for(let k=0;k<6;k++)for(let n=-22;n<22;n++){
      if(n%9===0)continue
      seat.setMatrixAt(count,new T.Matrix4().makeRotationX(-.14).setPosition(n*.51,.41+k*.36,-8.33-k))
      base.setMatrixAt(count,new T.Matrix4().makeTranslation(n*.51,.285+k*.36,-8.1-k))
      const col=new T.Color((n+k)%13===0?'#445872':'#27374d').multiplyScalar(.42+.48*Math.abs(Math.sin(n*32+k*1.3)))
      seat.setColorAt(count,col);base.setColorAt(count++,col)
    }
    seat.count=base.count=count;row.add(seat,base)
  }
  scene.add(stands)
  for(const [mat,geos] of batches){
    const obj=new T.Mesh(mergeGeometries(geos),mat)
    obj.castShadow=obj.receiveShadow=!mat.isMeshBasicMaterial
    scene.add(obj)
    geos.forEach(g=>g.dispose())
  }
  return lightingRig(scene)
}

// The high overview sits above the roof. Vehicle cameras see the overhead
// light banks and wall panels, kept in a separate group from the playing field.
function lightingRig(scene){
  const rig=new T.Group()
  scene.add(rig)
  const lights=paint(2048,512,(c,w,h)=>{
    const backdrop=c.createLinearGradient(0,0,0,h)
    backdrop.addColorStop(0,'#0c111b');backdrop.addColorStop(1,'#233248')
    c.fillStyle=backdrop;c.fillRect(0,0,w,h)
    for(let i=0;i<=32;i++){
      tile(c,i*64,248,5,495,'#0e1520')
      tile(c,i*64+4,248,2,495,'#344358')
    }
    for(let i=0;i<8;i++){
      c.save();c.translate(128+i*256,0)
      const glow=c.createRadialGradient(0,190,6,0,190,194)
      glow.addColorStop(0,'#edfbffdf');glow.addColorStop(.26,'#97c9fe92');glow.addColorStop(1,'#8ebaff00')
      tile(c,0,200,400,400,glow)
      for(let k=0;k<9;k++)for(let l=0;l<3;l++)tile(c,(k-4)*14,169+l*15,11,11,'#f3fbff')
      c.restore()
    }
    for(const y of [75,262,405,492])tile(c,w/2,y,w,8,'#0b1728')
    for(let x=0;x<w;x+=256){
      tile(c,x+128,414,247,3,'#68bdff')
      stenc(c,x+128,452,x%512?'ROBOCON  2027':'女 娲 补 天',23,'#d0e5ff')
    }
  })
  const panels=new T.MeshBasicMaterial({map:lights})
  const wall=new T.PlaneGeometry(28,7)
  for(let i=0;i<4;i++){
    const panel=new T.Mesh(wall,panels)
    panel.rotation.y=i*Math.PI/2
    panel.position.set(0,5.55,-14).applyQuaternion(panel.quaternion)
    rig.add(panel)
  }
  const roof=new T.Mesh(new T.PlaneGeometry(28,28),new T.MeshBasicMaterial({color:'#101a27'}))
  roof.rotation.x=Math.PI/2;roof.position.y=9;rig.add(roof)
  const frames=[],tubes=[]
  for(let i=-3;i<=3;i++){
    frames.push(new T.BoxGeometry(28,.24,.13).translate(0,8.18,i*4))
    frames.push(new T.BoxGeometry(.13,.24,28).translate(i*4,8.38,0))
    for(let k=-3;k<=3;k++)tubes.push(new T.BoxGeometry(2.8,.05,.08).translate(k*4,8.04,i*4))
  }
  rig.add(new T.Mesh(mergeGeometries(frames),new T.MeshBasicMaterial({color:'#283749'})),
    new T.Mesh(mergeGeometries(tubes),new T.MeshBasicMaterial({color:'#dcefff'})))
  return rig
}
