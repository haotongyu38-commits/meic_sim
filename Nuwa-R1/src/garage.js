import * as T from 'three'
import {STLLoader} from 'three/addons/loaders/STLLoader.js'
import {OBJLoader} from 'three/addons/loaders/OBJLoader.js'
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js'
import {mergeGeometries} from 'three/addons/utils/BufferGeometryUtils.js'
const $=id=>document.getElementById(id)
const standalone=!!$('nuwa-cad-worker')
const half=Math.PI/2
const material=()=>new T.MeshStandardMaterial({color:0xbcc9d3,metalness:.33,roughness:.44,side:T.DoubleSide})
function dispose(root){
  root?.traverse(m=>{
    m.geometry?.dispose()
    if(m.material)for(const mat of [m.material].flat()){
      for(const t of Object.values(mat))if(t?.isTexture)t.dispose()
      mat.dispose()
    }
  })
}
function parseCAD(buffer,iges,signal){
  return new Promise((resolve,reject)=>{
    const url=standalone?URL.createObjectURL(new Blob([$('nuwa-cad-worker').textContent],{type:'text/javascript'})):'./step-worker.js'
    const worker=new Worker(url)
    if(standalone)URL.revokeObjectURL(url)
    signal.addEventListener('abort',()=>{worker.terminate();reject(Error('已取消'))},{once:true})
    worker.onerror=()=>{worker.terminate();reject(Error('CAD 组件加载失败，请用新版 Edge 或 Chrome 打开，或导入 STL。'))}
    worker.onmessage=({data})=>{
      worker.terminate()
      if(data.error){reject(Error(data.error));return}
      try{
        const geos=data.meshes.map(({pos,idx,norm,color})=>{
          const g=new T.BufferGeometry()
          g.setAttribute('position',new T.BufferAttribute(pos,3))
          g.setIndex(new T.BufferAttribute(idx,1))
          if(norm)g.setAttribute('normal',new T.BufferAttribute(norm,3))
          else g.computeVertexNormals()
          const rgb=color?new T.Color(...color):new T.Color(0xb8c9d7)
          const col=new Float32Array(pos.length)
          for(let i=0;i<pos.length;i+=3)rgb.toArray(col,i)
          g.setAttribute('color',new T.BufferAttribute(col,3))
          return g
        })
        const mat=material();mat.vertexColors=true;mat.color.set(0xffffff)
        const mesh=new T.Mesh(mergeGeometries(geos),mat)
        resolve(mesh)
      }catch(e){reject(e)}
    }
    const embedded=standalone?$('nuwa-cad-wasm').textContent:null
    worker.postMessage({buffer,iges,embedded},[buffer])
  })
}
async function model(buffer,ext,signal){
  if(ext==='stl'){
    const geo=new STLLoader().parse(buffer)
    geo.computeVertexNormals()
    return new T.Mesh(geo,material())
  }
  if(ext==='obj')return new OBJLoader().parse(new TextDecoder().decode(buffer))
  if(ext==='glb'){
    const manager=new T.LoadingManager()
    manager.setURLModifier(url=>{
      if(!/^(blob:|data:)/i.test(url))throw Error('请导出包含全部纹理的独立 GLB 文件。')
      return url
    })
    return (await new GLTFLoader(manager).parseAsync(buffer,'')).scene
  }
  if(['step','stp','igs','iges'].includes(ext))return parseCAD(buffer,ext[0]==='i',signal)
  throw Error('格式不支持，请选择 STEP、IGES、STL、GLB 或 OBJ。')
}
function preview(canvas){
  const renderer=new T.WebGLRenderer({canvas,alpha:true,antialias:true})
  const scene=new T.Scene(),cam=new T.PerspectiveCamera(34,1,.001,20)
  const key=new T.DirectionalLight(0xffffff,2.7);key.position.set(-1,2,1)
  scene.add(key,new T.HemisphereLight(0xf5faff,0xd3e0ee,1.65))
  const grid=new T.GridHelper(2,20,0x90a2b8,0x455267)
  scene.add(grid)
  const arrow=new T.ArrowHelper(new T.Vector3(0,0,-1),new T.Vector3(0,.01,-.39),.25,0xffd739,.11,.115)
  scene.add(arrow)
  let az=2.40,tilt=.54,obj
  function render(){
    const w=canvas.clientWidth,h=canvas.clientHeight
    renderer.setSize(w*1.6,h*1.6,false)
    cam.aspect=w/h;cam.updateProjectionMatrix()
    cam.position.set(Math.cos(tilt)*Math.sin(az)*1.85,.26+1.85*Math.sin(tilt),Math.cos(tilt)*Math.cos(az)*1.85)
    cam.lookAt(0,.27,0)
    renderer.render(scene,cam)
  }
  canvas.onpointerdown=e=>canvas.setPointerCapture(e.pointerId)
  canvas.onpointermove=e=>{
    if(!canvas.hasPointerCapture(e.pointerId))return
    az-=e.movementX*.01;tilt=T.MathUtils.clamp(tilt+.01*e.movementY,.03,1.45);render()
  }
  return {draw(node){if(node!==obj){if(obj)scene.remove(obj);scene.add(node);obj=node}render()},
    dispose(){if(obj)scene.remove(obj);dispose(scene);renderer.dispose();renderer.forceContextLoss()}}
}
export async function garage({open,close,cleanup,world,svg,selectVehicle,toast}){
  open('导入机器人模型',`
   <label class="setting"><span>替换红队车辆</span><select id="role"><option value="tr">TR · 搬运机器人</option><option value="br">BR · 建筑机器人</option></select></label>
   <label class="drop" id="drop"><b>选择文件或拖放到这里</b><span>STEP / STP · IGES · STL · GLB · OBJ</span>
   <input id="file" type="file" hidden accept=".step,.stp,.iges,.igs,.stl,.glb,.obj"></label>
   <button id="native" class="flat" disabled>从 SOLIDWORKS 打开 SLDASM / SLDPRT</button>
   <p id="local">正在检测本机 SOLIDWORKS…</p>
   <div id="editor" hidden>
     <canvas id="preview" aria-label="拖动查看模型"></canvas>
     <div class="actions"><button class="flat" data-axis="x">X 转 90°</button><button class="flat" data-axis="y">Y 转 90°</button><button class="flat" data-axis="z">Z 转 90°</button></div>
     <p>拖动预览可环视。使车头朝黄色箭头，车轮朝下。</p>
     <label class="setting">模型单位<select id="units"><option value="fit">适配 · 最大边 650 mm</option><option value="0.001">毫米</option><option value="0.01">厘米</option><option value="1">米</option><option value="0.0254">英寸</option></select></label>
     <label class="setting">缩放比例<input type="number" id="scale" value="100" min="1" max="1000" step="1">%</label>
   </div>
   <p id="cadStatus" role="status"></p>
   <p>模型只在本机处理。替换整车外观并随底盘运动，沿用模拟器的碰撞范围和取放逻辑。重开保留，刷新页面清除。</p>
   <div class="actions"><button class="flat" id="restore">恢复默认车辆</button><button class="primary" id="apply" disabled>应用模型</button></div>`,'Box')
  $('role').value=world.focus
  $('drop').prepend(svg('Upload'))
  let source,node,display,bridge,locked=false,fileName,dimension,dead=false
  const abort=new AbortController()
  const status=$('cadStatus')
  function note(msg){status.textContent=msg}
  function current(){
    const obj=world.models[$('role').value]
    $('restore').disabled=!obj
    if(!source)note('当前模型 · '+(obj?.name||'内置四舵轮原型车'))
  }
  current()
  $('role').onchange=current
  cleanup(()=>{dead=true;abort.abort();display?.dispose();if(source)dispose(source)})
  function align(){
    if(!source)return
    // Recompute in unscaled model space even after the preview scene has rendered.
    node.scale.setScalar(1);source.position.set(0,0,0)
    node.updateMatrixWorld(true)
    const box=new T.Box3().setFromObject(source,true),size=box.getSize(new T.Vector3())
    const max=Math.max(...size.toArray())
    if(!Number.isFinite(max)||max<=0)throw Error('模型中没有可显示的实体。')
    const unit=$('units').value
    const scale=(unit==='fit'?.65/max:Number(unit))*Number($('scale').value)/100
    const center=box.getCenter(new T.Vector3())
    source.position.set(-center.x,-box.min.y,-center.z)
    if(!Number.isFinite(scale)||scale<=0||!$('scale').checkValidity()){
      $('apply').disabled=true
      note('缩放比例可填 1 至 1000 的整数。');return
    }
    node.scale.setScalar(scale)
    dimension=max*scale
    const oversize=dimension>.700001
    $('apply').disabled=oversize
    note(fileName+' · 宽 × 长 × 高约 '+[size.x,size.z,size.y].map(n=>(n*scale*1000).toFixed(1)).join(' × ')+' mm'+(oversize?'。超出 700 mm 启动限制，请缩小或选择适配。':''))
    display.draw(node)
  }
  for(const el of document.querySelectorAll('[data-axis]'))el.onclick=()=>{
    const axis=new T.Vector3();axis[el.dataset.axis]=1
    source.rotateOnWorldAxis(axis,half);align()
  }
  $('units').onchange=$('scale').oninput=align
  async function load(file){
    if(dead||locked)return
    locked=true
    $('apply').disabled=true;$('native').disabled=true
    try{
      let ext,buffer
      if(file){
        if(file.size>125829120)throw Error('文件超过 120 MB，请先简化模型。')
        fileName=file.name;ext=fileName.split('.').pop().toLowerCase()
        if(ext==='sldprt'||ext==='sldasm')throw Error(standalone?'请先在 SOLIDWORKS 中另存为 STEP 或 STL，再拖入分享版。':'原生文件请用下方 SOLIDWORKS 按钮打开，以保留装配体引用。')
        buffer=await file.arrayBuffer()
      }else{
        note('请在本机文件选择框选取模型。首次启动 SOLIDWORKS 可能需要几分钟。')
        const res=await fetch('/api/solidworks',{method:'POST',headers:{'X-Import-Token':bridge.token},signal:abort.signal})
        if(res.status===204){note('已取消选择');return}
        if(!res.ok)throw Error((await res.json()).error||'本机导入失败')
        ext='stl';fileName=decodeURIComponent(res.headers.get('X-Model-Name')||'SOLIDWORKS')
        buffer=await res.arrayBuffer()
      }
      if(dead)return
      note('正在解析 '+fileName+'…')
      const loaded=await model(buffer,ext,abort.signal)
      if(dead){dispose(loaded);return}
      let triangles=0
      loaded.traverse(o=>{
        if(!o.isMesh)return
        o.castShadow=o.receiveShadow=true
        triangles+=(o.geometry.index||o.geometry.attributes.position).count/3
      })
      if(!triangles||triangles>2000000){dispose(loaded);throw Error('请检查是否包含实体，或将模型简化至 200 万三角面以内。')}
      dimension=undefined
      if(source)dispose(source)
      node=new T.Group();source=new T.Group();source.add(loaded);node.add(source);node.name=fileName
      $('editor').hidden=false
      display??=preview($('preview'))
      const s=new T.Box3().setFromObject(source,true).getSize(new T.Vector3())
      const unit=!file||ext==='glb'?'1':/^(stp|step|igs|iges)$/.test(ext)?'0.001':'fit'
      $('units').value=Math.max(...s.toArray())*Number(unit)>.7?'fit':unit
      $('scale').value=100
      align();$('editor').scrollIntoView({block:'start'})
    }catch(e){
      if(!dead)note('导入未完成 · '+e.message)
    }finally{
      locked=false
      if(!dead){$('native').disabled=!bridge?.available;$('apply').disabled=!node||!(dimension<=.700001)}
    }
  }
  $('file').onchange=e=>{const f=e.target.files[0];e.target.value='';if(f)load(f)}
  $('native').onclick=()=>load(null)
  const drop=$('drop')
  drop.ondragover=e=>{e.preventDefault();drop.classList.add('active')}
  drop.ondragleave=()=>drop.classList.remove('active')
  drop.ondrop=e=>{e.preventDefault();drop.classList.remove('active');if(e.dataTransfer.files[0])load(e.dataTransfer.files[0])}
  function apply(restore){
    if(locked)return
    const role=$('role').value
    dispose(world.models[role])
    if(!restore){display.dispose();display=null;source=null}
    world.setModel(role,restore?null:node)
    close();selectVehicle(role);toast(restore?'已恢复默认模型':'模型已应用至 '+role.toUpperCase())
  }
  $('restore').onclick=()=>apply(true)
  $('apply').onclick=()=>apply(false)
  if(standalone){
    $('native').hidden=true
    $('local').textContent='离线分享版可直接载入 STEP、STL 等文件。若使用 SOLIDWORKS，请先将零件或装配体另存为 STEP。'
    return
  }
  try{bridge=await (await fetch('/api/solidworks',{signal:abort.signal})).json()}catch{}
  if(dead)return
  $('native').disabled=!bridge?.available
  $('local').textContent=bridge?.available?'已检测到本机 SOLIDWORKS。保留装配体引用。若已打开其他文档，请先打开目标文件，再从这里选取。':bridge?.message||'使用「启动模拟器.cmd」并安装 SOLIDWORKS 后，可导入原生文件。'
}
