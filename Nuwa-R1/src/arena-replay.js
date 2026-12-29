import * as T from 'three'
import {World} from './scene.js'

function makeRobot(scene,{geoms,meshes}){
  // MuJoCo (x,y,z) -> original arena (x,z,-y).
  const group=new T.Group(),bodies=[],cache={}
  group.rotation.x=-Math.PI/2
  scene.add(group)
  for(const [b,type,id,s,p,q,c] of geoms){
    if(!bodies[b])group.add(bodies[b]=new T.Group())
    let geometry
    if(type==='BOX')geometry=new T.BoxGeometry(...s.map(x=>x*2))
    else if(type==='CYLINDER')geometry=new T.CylinderGeometry(s[0],s[0],2*s[1],32).rotateX(Math.PI/2)
    else {
      if(!cache[id]){
        const [vertices,indices]=meshes[id]
        const g=cache[id]=new T.BufferGeometry()
        g.setAttribute('position',new T.Float32BufferAttribute(vertices,3))
        g.setIndex(indices)
        g.computeVertexNormals()
      }
      geometry=cache[id]
    }
    const mesh=new T.Mesh(geometry,new T.MeshStandardMaterial({
      color:new T.Color(...c.slice(0,3)).convertSRGBToLinear(),roughness:.68
    }))
    mesh.position.fromArray(p)
    mesh.quaternion.set(q[1],q[2],q[3],q[0])
    mesh.castShadow=mesh.receiveShadow=true
    bodies[b].add(mesh)
  }
  return poses=>poses.forEach(([x,y,z,w,i,j,k],b)=>{
    bodies[b].position.set(x,y,z)
    bodies[b].quaternion.set(i,j,k,w).normalize()
  })
}

export function mountReplay(api){
  const data=document.getElementById('br-v5-data')
  if(!data)return
  const button=document.createElement('button')
  button.id='v5'
  button.textContent='爬阶回放'
  button.style.color='#67e8cf'
  document.getElementById('endgame').after(button)
  const modal=document.createElement('dialog')
  modal.style.cssText='width:96vw;max-width:none;max-height:98dvh;padding:12px'
  modal.innerHTML=`
    <div style="display:flex;gap:14px;align-items:center;flex-wrap:wrap">
      <strong>BR · MuJoCo 回放</strong>
      <select id="flight" style="background:#223650;color:white;padding:6px"><option value="entry">入口连续阶梯</option><option value="upper">二层至三层</option></select>
      <button id="cam6">全场 / 跟车</button><button id="back6" style="margin-left:auto">返回比赛 ×</button>
    </div>
    <canvas style="width:100%;height:68dvh;display:block;margin:10px 0;touch-action:none"></canvas>
    <div style="display:flex;gap:12px;align-items:center;flex-wrap:wrap">
      <button id="play6">播放</button><input id="seek6" style="flex:1;accent-color:#62e4ce" type="range" min="0" step="1">
      <output style="color:#71efd8;font-variant-numeric:tabular-nums"></output>
    </div>
    <div style="color:#adc1d6;font-size:13px;margin-top:9px">拖动旋转 · 滚轮缩放　|　仅红方 BR 为实验记录。残局仅作静态参照，不参与碰撞或计分。<span id="clear6"></span></div>`
  document.body.append(modal)
  const get=s=>modal.querySelector(s)
  const seek=get('input'),play=get('#play6')
  let world,pose,clips,clip,playing=false,start=0,raf
  function stop(){playing=false;play.textContent='播放'}
  function reset(){
    stop()
    clip=clips[get('select').value]
    seek.max=clip.frames.length-1
    seek.value=0
    world.switchView(1)
    // Only clear the replay copy. A later endgame may occupy the test lane.
    world.render(api.match,0)
    world.vehicles.redbr.root.visible=world.ring.visible=world.path.visible=false
    const [x,y]=clip.frames[0][1][0],endY=clip.frames.at(-1)[1][0][1]
    let hidden=0
    for(const o of [...Object.values(world.items).flat(), ...Object.values(world.vehicles).map(v=>v.root)]){
      if(!o.visible)continue
      const pad=Object.values(world.vehicles).some(v=>v.root===o) ? .48 : .19
      if(Math.abs(o.position.x-x)<.39+pad && -o.position.z>y-.58-pad && -o.position.z<endY+.65+pad){
        o.visible=false
        hidden++
      }
    }
    get('#clear6').textContent='试验通道内暂隐 '+hidden+' 个对象，返回后恢复。'
    world.az=get('select').value==='upper'?1.16:-1.02
    world.zoom=1.36
  }
  function draw(now){
    if(!modal.open)return
    if(playing){
      seek.value=Math.min(+seek.max,Math.floor((now-start)/40))
      if(seek.value===seek.max)stop()
    }
    if(world.dirty||world.lastFrame!==seek.value){
      const [t,poses,forces]=clip.frames[+seek.value]
      pose(poses)
      const [x,y,z]=poses[0]
      world.aim({yaw:0},{root:{position:new T.Vector3(x,z,-y)}})
      world.renderer.render(world.scene,world.camera)
      const n=[0,3,6,9].map(k=>forces.slice(k,k+3).filter(f=>f>5).length)
      get('output').textContent=t.toFixed(2)+' s　各组承重轮数 '+n.join(' / ')+(t>=clip.confirmed?'　已停稳':'')
      world.lastFrame=seek.value
      world.dirty=false
    }
    raf=requestAnimationFrame(draw)
  }
  button.onclick=()=>{
    api.pause()
    modal.showModal()
    if(!world){
      const parsed=JSON.parse(data.textContent)
      clips=parsed.clips
      world=new World(get('canvas'),document.createElement('div'))
      pose=makeRobot(world.scene,parsed)
      new ResizeObserver(()=>world.resize()).observe(world.el)
    }
    world.resize()
    reset()
    raf=requestAnimationFrame(draw)
  }
  play.onclick=()=>{
    if(playing)return stop()
    if(seek.value===seek.max)seek.value=0
    start=performance.now()-40*Number(seek.value)
    playing=true
    play.textContent='暂停'
  }
  seek.oninput=stop
  get('select').onchange=reset
  get('#cam6').onclick=()=>world.switchView(world.view===0?1:0)
  get('#back6').onclick=()=>modal.close()
  modal.onclose=()=>cancelAnimationFrame(raf)
  modal.onkeydown=e=>e.stopPropagation()
}
