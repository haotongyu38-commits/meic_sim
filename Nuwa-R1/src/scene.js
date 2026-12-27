import * as T from 'three'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import {buildArena} from './arena.js'
import {createVehicle,createItem} from './vehicle.js'
import {heightAt} from './match.js'
const PI=Math.PI
const clamp=T.MathUtils.clamp
const vec=(x,y,z)=>new T.Vector3(x,y,z)
const up=vec(0,1,0)
const corners=[[-5.7,-5.7],[5.7,-5.7],[-5.7,5.7],[5.7,5.7]]
const home=-.37
function lighting(scene,renderer){
  const pmrem=new T.PMREMGenerator(renderer)
  const room=new RoomEnvironment()
  scene.environment=pmrem.fromScene(room,.03).texture
  scene.environmentIntensity=.27
  room.dispose();pmrem.dispose()
  scene.background=new T.Color('#101928')
  scene.fog=new T.Fog('#0a1526',15,34)
  const key=new T.DirectionalLight(0xfff4e7,1.87)
  key.position.set(-5,10,3)
  key.castShadow=true
  const s=key.shadow
  s.mapSize.set(2048,2048);s.normalBias=.005;s.bias=-.00016;s.radius=2
  Object.assign(s.camera,{left:-8.2,right:8.2,bottom:-8.2,top:8.2,near:.01,far:29})
  s.camera.updateProjectionMatrix()
  const rim=new T.DirectionalLight(0xc4deff,.77)
  rim.position.set(3,5,-5)
  scene.add(new T.HemisphereLight(0xe1efff,0xbbac9f,.81),key,rim)
}
function softShadow(){
  const el=document.createElement('canvas')
  el.width=el.height=128
  const c=el.getContext('2d'),g=c.createRadialGradient(64,64,5,64,64,64)
  g.addColorStop(0,'#000b');g.addColorStop(.45,'#0007');g.addColorStop(1,'#0000')
  c.fillStyle=g;c.fillRect(0,0,128,128)
  const mat=new T.MeshBasicMaterial({map:new T.CanvasTexture(el),transparent:true,depthWrite:false})
  const mesh=new T.Mesh(new T.PlaneGeometry(1.05,1.05),mat)
  mesh.rotation.x=-PI/2;mesh.position.y=.009
  return mesh
}
function marker(text,cls,container){
  const el=document.createElement('div')
  el.className='tag '+cls;el.textContent=text;container.append(el);return el
}
export class World{
  constructor(el,labels){
    this.el=el;this.tags=labels
    this.camera=new T.PerspectiveCamera(36,1,.018,95)
    const renderer=this.renderer=new T.WebGLRenderer({antialias:true,canvas:el,powerPreference:'high-performance'})
    renderer.shadowMap.enabled=true
    renderer.shadowMap.type=T.PCFSoftShadowMap
    const scene=this.scene=new T.Scene()
    lighting(scene,renderer)
    this.roof=buildArena(scene)
    this.showLabels=true;this.focus='tr';this.vehicles={};this.models={};this.zone=[]
    const shadow=softShadow()
    for(const side of ['red','blue'])for(const role of ['tr','br']){
      const v=createVehicle(side,role.toUpperCase())
      v.root.add(shadow.clone())
      v.tag=marker(role.toUpperCase(),side+' bot',labels)
      this.vehicles[side+role]=v
      scene.add(v.root)
    }
    for(const [text,x,y,z,cls] of [['储存区',-4.5,.82,-5,''],['传递区',-3.5,.69,1.3,''],['塔顶区',0,.28,4.25,''],['五色石',0,.77,-4.25,'gold'],['中央基座',0,1.83,0,'']]){
      this.zone.push({pos:vec(x,y,z),tag:marker(text,'place '+cls,labels)})
    }
    const arrow=new T.Shape()
    arrow.moveTo(0,.54);arrow.lineTo(.10,.43);arrow.lineTo(-.10,.43);arrow.closePath()
    const mat=new T.MeshBasicMaterial({color:'#ffdd33',side:T.DoubleSide})
    const ring=this.ring=new T.Mesh(new T.RingGeometry(.408,.435,56),mat)
    ring.geometry.rotateX(-PI/2)
    ring.add(new T.Mesh(new T.ShapeGeometry(arrow).rotateX(-PI/2),mat))
    scene.add(ring)
    this.items={};this.used={}
    this.path=new T.Line(new T.BufferGeometry(),new T.LineDashedMaterial({color:0xffe342, dashSize:.13,gapSize:.065,linewidth:2}))
    this.path.frustumCulled=false;scene.add(this.path)
    this.switchView(0)
    this.bindControls()
    this.resize()
  }
  switchView(n){
    this.view=n;this.az=n===0?home:0;this.zoom=1
    this.tilt=[.709,.49,.19,PI/2-.0001][n];this.pan=vec(0,0,0)
    this.dirty=true
  }
  bindControls(){
    const el=this.el
    const pointers=new Map()
    const pinch=()=>{const [a,b]=pointers.values();return Math.hypot(a.x-b.x,a.y-b.y)}
    el.onpointerdown=e=>{
      el.setPointerCapture(e.pointerId);pointers.set(e.pointerId,e);el.classList.add('dragging')
    }
    el.onlostpointercapture=el.onpointercancel=el.onpointerup=e=>{pointers.delete(e.pointerId);if(!pointers.size)el.classList.remove('dragging')}
    el.oncontextmenu=e=>e.preventDefault()
    el.onpointermove=e=>{
      const prev=pointers.get(e.pointerId)
      if(!prev)return
      const dx=e.x-prev.x,dy=e.y-prev.y
      const dist=pointers.size===2?pinch():0
      pointers.set(e.pointerId,e)
      if(dist){
        this.zoom=clamp(this.zoom*dist/Math.max(1,pinch()),.2,1.8)
      }else if((e.buttons===2||e.shiftKey||this.view===3)&&(this.view===0||this.view===3)){
        this.pan.add(vec(-dx,0,-dy).applyAxisAngle(up,this.az).multiplyScalar(this.zoom*12/this.h))
        this.pan.clampScalar(-6,6)
      }else{
        this.az-=dx*.0055
        this.tilt=clamp(this.tilt+dy*(this.view===2?-.004:.004),this.view===2?-.9:.12,this.view===2?.72:1.565)
      }
      this.dirty=true
    }
    el.onwheel=e=>{e.preventDefault();this.zoom=clamp(this.zoom*Math.exp(e.deltaY*.001),this.view===1?.42:.18,1.8);this.dirty=true}
    el.ondblclick=()=>this.switchView(this.view)
  }
  resize(){
    this.w=Math.max(1,this.el.clientWidth);this.h=Math.max(1,this.el.clientHeight)
    this.renderer.setPixelRatio(Math.min(devicePixelRatio,1.75))
    this.renderer.setSize(this.w,this.h,false)
    this.dirty=true
  }
  setModel(role,obj){
    const v=this.vehicles['red'+role]
    if(this.models[role])v.root.remove(this.models[role])
    this.models[role]=obj;v.body.visible=!obj
    if(obj)v.root.add(obj)
    this.dirty=true
  }
  // Rigid-body ground fit approximates the four swerve wheel contacts on the ramp.
  pose(r,v,dt){
    let x=r.x,z=r.z,y=heightAt(x,z),pitch=0,roll=0
    if(Math.abs(x)>=3.0&&Math.abs(x)<=4&&Math.abs(z)<2.82){
      const f=heightAt(3.5,z-.21),b=heightAt(3.5,z+.21)
      pitch=Math.atan2(f-b,.42);y=(b+f)*.5
    }else if(r.role==='BR'&&r.upper){
      const mx=Math.max(Math.abs(x),Math.abs(z))
      const d=clamp((1.73-mx)/.46,0,1)
      y=.6+.30*d
      if(d>0&&d<1){
        const a=Math.sin(d*PI)*.45
        if(Math.abs(z)>Math.abs(x))pitch=a*Math.sign(z)
        else roll=-a*Math.sign(x)
      }
    }
    v.root.position.set(x,y+.002,z)
    v.root.quaternion.setFromEuler(new T.Euler(pitch,0,roll)).multiply(new T.Quaternion().setFromAxisAngle(up,r.yaw))
    v.update(r,dt)
  }
  item(kind,side,o,x,y,z){
    const key=kind+side+o
    const pool=this.items[key]??=[]
    const i=this.used[key]??0
    if(!pool[i]){
      const m=i?pool[0].clone():createItem(kind,side,o)
      m.traverse(c=>{if(c.isMesh)c.castShadow=c.receiveShadow=true})
      pool.push(m);this.scene.add(m)
    }
    const m=pool[i];this.used[key]=i+1
    m.visible=true;m.position.set(x,y,z);m.rotation.x=0
    return m
  }
  syncItems(m){
    this.used={}
    for(const side of ['red','blue']){
      const t=m[side]
      for(const p of t.boxes)this.item('block',side,0,p.x,p.y+.175,p.z)
      const heights=[.6,.6]
      for(let i=0;i<t.buffer.length;i++){
        const kind=t.buffer[i],h=kind==='block'?.175:.1
        const k=i%2
        this.item(kind,side,kind==='cap'?1:0,t.sign*3.18,heights[k]+h,1.04+.52*k)
        heights[k]+=h*2
      }
    }
    for(const p of m.caps)this.item('cap','red',p.orientation,p.x,.1,p.z)
    for(const t of m.towers){
      for(let i=0;i<t.parts.length;i++){
        const side=t.parts[i]
        const y=(t.level===2?.9:.6)+[.175,.525,.8][i]
        if(i<2)this.item('block',side,0,t.x,y,t.z)
        else {
          const cap=this.item('cap',side,side==='red'?4:5,t.x,y,t.z)
          for(const {br} of [m.red,m.blue])if(br.task?.kind==='flip'&&br.focus===t){
            cap.position.y+=.125*Math.sin(PI*br.progress)
            cap.rotation.x=PI*br.progress
          }
        }
      }
    }
    if(m.ballReady)this.item('ball','red',0,0,.561,-4.25)
    if(m.ballOwner)this.item('ball','red',0,0,1.761,0)
    for(const key in this.items)for(let i=this.used[key]||0;i<this.items[key].length;i++)this.items[key][i].visible=false
  }
  aim(r,v){
    const cam=this.camera,w=this.w,h=this.h
    cam.clearViewOffset();cam.aspect=w/h
    const wide=w>=960&&h>=485
    const overview=this.view===0||this.view===3
    cam.near=overview?.45:.045
    this.scene.fog.near=overview?140:11
    this.scene.fog.far=overview?210:32
    this.roof.visible=!overview
    const a=this.az+(overview?0:r.yaw)
    let dist=1
    const c=Math.cos(this.tilt),s=Math.sin(this.tilt),eye=vec(c*Math.sin(a),s,c*Math.cos(a))
    let target=vec(0,.02,0).add(this.pan)
    if(overview){
      cam.fov=this.view===3?16:32
      const margin=wide?Math.min(234,w*.18):0, right=wide?100:0
      const freeWidth=w-margin-right
      const tan=Math.tan(cam.fov*PI/360)
      const hFit=wide?.875:.80
      dist=0
      for(let [x,z] of corners){
        const d=x*Math.sin(a)+z*Math.cos(a)
        const xRel=Math.abs(x*Math.cos(a)-z*Math.sin(a))
        dist=Math.max(dist,d*c+xRel/(tan*freeWidth/h*.968))
      }
      // The centre of the projected field lies below its physical centre.
      const depth=Math.max(...corners.map(([x,z])=>x*Math.sin(a)+z*Math.cos(a)))
      const f=depth*s/(tan*hFit)
      dist=Math.max(dist,(f+Math.sqrt(f*f+4*depth**2*c*c))*.5)
      const dy=depth**2*c*s/(dist**2-depth**2*c*c)*h/(2*tan)
      cam.setViewOffset(w,h,-(margin-right)*.5,dy-(wide?14:7),w,h)
      dist*=this.zoom
    }else{
      cam.fov=this.view===1?54:clamp(80*this.zoom,38,105)
      target=v.root.position.clone().add(vec(0,this.view===1?.35:.685,0))
      if(this.view===2){
        target.add(vec(0,0,-.255).applyAxisAngle(up,r.yaw))
        cam.position.copy(target);cam.lookAt(target.clone().sub(eye))
      }else{
        dist=2.26*this.zoom
        if(wide)cam.setViewOffset(w,h,-70,0,w,h)
      }
    }
    if(this.view!==2){cam.position.copy(target).addScaledVector(eye,dist);cam.lookAt(target)}
    this.heading=a
    cam.updateProjectionMatrix();cam.updateMatrixWorld()
  }
  placeTag(el,point,visible){
    const p=point.clone().project(this.camera)
    const x=(p.x+1)*this.w/2,y=(1-p.y)*this.h/2
    visible=visible&&p.z<1&&p.z>0&&x>18&&x<this.w-18&&y>26&&y<this.h
    el.hidden=!visible
    if(visible)el.style.transform='translate('+x.toFixed(1)+'px,'+y.toFixed(1)+'px) translate(-50%,calc(-100% - '+(this.view===3?17:5)+'px))'
  }
  render(m,dt){
    const active=this.vehicles['red'+this.focus]
    for(const side of ['red','blue'])for(const role of ['tr','br']){
      const v=this.vehicles[side+role]
      v.root.visible=(side==='red'||m.opponent!==false)&&!(v===active&&this.view===2)
      this.pose(m[side][role],v,dt)
    }
    const r=m.red[this.focus]
    this.aim(r,active)
    this.ring.visible=this.view!==2
    this.ring.position.copy(active.root.position);this.ring.position.y+=.015
    this.ring.quaternion.copy(active.root.quaternion)
    this.syncItems(m)
    const route=m.waypoints||[]
    this.path.visible=!!route.length&&!!m.target
    if(this.path.visible){
      const pts=[],list=[m.red.tr,...route]
      for(let i=1;i<list.length;i++){
        const a=list[i-1],b=list[i]
        const n=Math.max(1,Math.ceil(Math.hypot(a.x-b.x,a.z-b.z)*12))
        for(let j=0;j<=n;j++){
          const x=a.x+(b.x-a.x)*j/n,z=a.z+(b.z-a.z)*j/n
          pts.push(vec(x,heightAt(x,z)+.055,z))
        }
      }
      this.path.geometry.dispose();this.path.geometry=new T.BufferGeometry().setFromPoints(pts)
      this.path.computeLineDistances()
    }
    const overview=this.view===0||this.view===3
    for(const {tag,pos} of this.zone)this.placeTag(tag,pos,this.showLabels&&overview)
    for(const v of Object.values(this.vehicles)){
      const high=v===this.vehicles.redtr?m.red.tr.cargo.length:v===this.vehicles.bluetr?m.blue.tr.cargo.length:0
      this.placeTag(v.tag,v.root.position.clone().add(vec(0,high>=2?.29+high*.35:.79,0)),this.showLabels&&v.root.visible&&(overview||v!==active))
      v.tag.classList.toggle('current',v===active)
    }
    this.renderer.render(this.scene,this.camera)
    this.dirty=false
  }
}
