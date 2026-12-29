import {mountReplay} from './arena-replay.js'
import './main.css'
import {createElement,Box,CircleHelp,Maximize,Flag,ChevronRight,Package,Layers3,ShieldCheck,Orbit,Gauge,Navigation2,RotateCcw,Scan,Video,ScanEye,Map as MapIcon,Tags,Focus,ListFilter,Route,ChevronUp,Bot,Swords,ChevronsUpDown,Settings2,Keyboard,Play,X,Pause,Volume2,VolumeX,Upload,Timer,Minimize} from 'lucide'
import {Match} from './match.js'
import {World} from './scene.js'
import {drawRadar,showSettings,guide,showScores,records} from './panels.js'
import {mountEndgameToolbox} from './endgame-ui.js'
import {serializeMatch,restoreMatch} from './snapshot.js'
import {makeBRController} from './benchmark.js'

const icons={Box,CircleHelp,Maximize,Flag,ChevronRight,Package,Layers3,ShieldCheck,Orbit,Gauge,Navigation2,RotateCcw,Scan,Video,ScanEye,Map:MapIcon,Tags,Focus,ListFilter,Route,ChevronUp,Bot,Swords,ChevronsUpDown,Settings2,Keyboard,Play,X,Pause,Volume2,VolumeX,Upload,Timer,Minimize}
const $=id=>document.getElementById(id)
const all=s=>document.querySelectorAll(s)
const svg=name=>createElement(icons[name])
for(const i of all('[data-i]')){
  const e=svg(i.dataset.i)
  if(i.id)e.id=i.id
  i.replaceWith(e)
}
function put(id,text){
  if($(id).textContent!==String(text))$(id).textContent=text
}
function on(id,fn){$(id).onclick=fn}
let world
try{
  world=new World($('world'),$('tags'))
}catch(e){
  console.error(e)
  $('loader').querySelector('span').textContent='无法启动 3D 场景，请启用浏览器图形加速后刷新。'+e.message
  throw e
}
const dialog=$('modal'),nav=$('navlist'),keys=new Set()
let match=new Match(),running=false,audio=true,synth,toastTimer,wasPlaying=false,rate=1,trajectory=[],samples=[],lastEvent,setupClock=0,gamepadInput={},modalCleanup
let brStrategy=null,parentSnapshot=null,endgameKeys=null
let last=performance.now(),lastHud=0,touchX=0,touchY=0
const fmt=n=>String(Math.floor(n/60)).padStart(2,0)+':'+String(Math.floor(n%60)).padStart(2,0)
function toast(s,ms=1700){
  put('toast',s)
  $('toast').hidden=false
  clearTimeout(toastTimer)
  toastTimer=setTimeout(()=>$('toast').hidden=true,ms)
}
function tone(freq=620,duration=.12,delay=0){
  if(!audio||!window.AudioContext)return
  synth??=new AudioContext()
  if(synth.state==='suspended')synth.resume().catch(()=>{})
  const at=synth.currentTime+delay
  const osc=synth.createOscillator(),gain=synth.createGain()
  osc.frequency.value=freq;osc.type='sine'
  gain.gain.setValueAtTime(.0001,at)
  gain.gain.exponentialRampToValueAtTime(.076,at+.008)
  gain.gain.exponentialRampToValueAtTime(.0001,at+duration)
  osc.connect(gain).connect(synth.destination)
  osc.start(at);osc.stop(at+duration+.01)
}
function resetKeys(){keys.clear();touchX=touchY=0;$('pad').firstChild.style.transform=''}
function setView(v){
  world.switchView(v)
  if($('app').classList.contains('reviewing')){
    for(const b of all('[data-view]'))b.classList.toggle('on',+b.dataset.view===v)
    return
  }
  update()
}
function selectVehicle(id){
  world.focus=id;world.dirty=true
  if(world.view===0||world.view===3)setView(1)
  else setView(world.view)
  if(id==='br')toast('正在观察 BR · 建筑机器人全自动运行')
}
function update(){
  const r=match.red[world.focus],t=match.red
  const over=match.over,practice=match.options.practice
  const elapsed=practice?Math.floor(match.time):Math.ceil(180-match.time)
  put('time',fmt(Math.max(0,setupClock?Math.ceil(setupClock):elapsed)))
  put('phase',over?'已结束':setupClock?'设置倒计时':running?(rate===1?(practice?'自由练习':'比赛中'):rate+'× 运行'):match.time?'已暂停':'赛前准备')
  put('redScore',t.score);put('blueScore',match.opponent?match.blue.score:'–')
  put('moved',(t.blocksDelivered+t.capsDelivered)+' 件')
  put('built',t.full+' 座')
  put('shield',t.protected?'已达成':'未达成')
  put('stone',match.ballOwner?(match.ballOwner==='red'?'已安放':'蓝队安放'):t.protected?'可拿取':'未解锁')
  $('shield').classList.toggle('ok',t.protected)
  $('stone').classList.toggle('ok',match.ballOwner==='red')
  const speed=Math.hypot(r.vx,r.vz)
  put('speed',speed.toFixed(2));put('heading',((Math.round(-r.yaw*180/Math.PI)+360)%360)+'°')
  $('dir').style.transform='rotate('+(-r.yaw)+'rad)'
  $('bar').style.width=Math.min(100,speed/match.options.speed*100)+'%'
  const max=r.cargo.includes('ball')?1:r.role==='TR'?3:2
  put('capacity',r.cargo.length+' / '+max)
  const slotKey=max+':'+r.cargo.join()
  if($('slots').dataset.key!==slotKey){
    $('slots').dataset.key=slotKey
    $('slots').replaceChildren(...Array.from({length:max},(_,i)=>{
      const e=document.createElement('i')
      e.className=r.cargo[i]||''
      e.title=({block:'塔基 / 中段',cap:'塔顶',ball:'五色石'})[e.className]||'空位'
      return e
    }))
  }
  const job=r.penalty?'罚时 '+Math.ceil(r.penalty)+' 秒':over?'比赛结束':r.action
  put('activity',job);$('activity').title=job
  $('hint').hidden=!running||over
  $('hint').querySelector('kbd').hidden=!match.context(t).kind||!!match.target||!!t.tr.task
  const hint=match.target==='auto'?'自动驾驶 · '+t.tr.action:match.hint
  $('hint').querySelector('span').textContent=hint
  const dest=match.waypoints[0]||match.destination(t,match.hint.includes('传递区')?'transfer':match.hint.includes('第一公共区')?'caps':match.hint.includes('储存区')?'storage':match.hint.includes('五色石基座')?'ball':null)
  const bearing=$('bearing')
  bearing.hidden=!(dest&&running&&world.focus==='tr'&&(world.view===1||world.view===2)&&!t.tr.task)
  if(!bearing.hidden){
    const dx=dest.x-t.tr.x,dz=dest.z-t.tr.z
    const heading=Math.round((Math.atan2(dx,-dz)+world.heading)*4/Math.PI)
    bearing.textContent='↑↗→↘↓↙←↖'[(heading%8+8)%8]+' '+Math.hypot(dx,dz).toFixed(1)+' m'
  }
  $('retry').disabled=over||(!running&&!match.time)||r.penalty>0
  const auto=match.target==='auto'
  $('auto').setAttribute('aria-checked',String(auto));$('auto').classList.toggle('on',auto)
  $('navigate').classList.toggle('on',!!match.target&&!auto)
  $('navigate').querySelector('span').textContent=match.target&&!auto?'停止导航':'定点导航'
  $('auto').disabled=$('navigate').disabled=over
  $('tr').classList.toggle('on',world.focus==='tr')
  $('br').classList.toggle('on',world.focus==='br')
  $('label').classList.toggle('on',world.showLabels)
  for(const b of all('[data-view]'))b.classList.toggle('on',+b.dataset.view===world.view)
  $('radar').hidden=!(world.view===1||world.view===2)||!nav.hidden
  if(!$('radar').hidden)drawRadar($('radar'),match,world.focus)
  const action=over?'查看赛果':running?'暂停':setupClock?'提前开赛':match.time?'继续':practice?'开始练习':'开始比赛'
  if($('play').querySelector('span').textContent!==action){
    $('play').querySelector('span').textContent=action
    $('play').firstElementChild.replaceWith(svg(over?'ListFilter':running?'Pause':'Play'))
  }
  $('pause').hidden=running||!match.time||over||dialog.open
  $('restart').hidden=!running&&!match.time&&!setupClock
  $('mode').querySelector('span').textContent=practice?'自由练习':'竞技对抗'
  $('mode').disabled=!!match.time||running
  $('app').classList.toggle('running',running)
}
function run(on){
  running=on;last=performance.now();resetKeys()
  if(on){setupClock=0;if(!match.time)record();tone(850,.24)}
  update()
}
function play(){
  if(match.over){scores();return}
  run(!running)
}
function open(title,body,ico='Flag'){
  if(!dialog.open){
    wasPlaying=running;running=false;resetKeys()
    dialog.showModal()
  }
  modalCleanup?.();modalCleanup=null
  nav.hidden=true
  $('title').replaceChildren(svg(ico),title)
  $('content').innerHTML=body
  dialog.scrollTop=0
  update()
  return $('content')
}
function close(resume=true){
  if(!resume)wasPlaying=false
  dialog.close()
  finishDialog()
}
function finishDialog(){
  modalCleanup?.();modalCleanup=null
  if(wasPlaying&&!match.over)running=true
  wasPlaying=false;last=performance.now();world.dirty=true;update()
}
dialog.oncancel=e=>{e.preventDefault();close()}
dialog.onclick=e=>{if(e.target===dialog){const rect=dialog.getBoundingClientRect();if(e.clientX<rect.left||e.clientX>rect.right||e.clientY<rect.top||e.clientY>rect.bottom)close()}}
on('close',()=>close())
function reset(options=match.options,setup=0){
  if(dialog.open)close(false)
  match=new Match(options)
  if(brStrategy&&brStrategy!=='__native__')applyBRStrategy()
  setupClock=setup;lastEvent=null;trajectory=[];samples=[]
  nav.hidden=true;$('toast').hidden=true
  world.focus='tr';world.switchView(0)
  run(false)
}
function setBRStrategy(name){
  brStrategy=name
  applyBRStrategy()
  update()
}
function applyBRStrategy(){
  if(!brStrategy||brStrategy==='__native__'){match.setBRController('red',null);return}
  const ctrl=makeBRController(match,'red',brStrategy,{})
  match.setBRController('red',ctrl)
}
function snapshot(){return serializeMatch(match,{})}
function restoreSnapshot(snap){
  if(dialog.open)close(false)
  match=restoreMatch(snap)
  if(brStrategy&&brStrategy!=='__native__')applyBRStrategy()
  lastEvent=null;trajectory=[];samples=[]
  nav.hidden=true;$('toast').hidden=true
  world.focus='tr';world.switchView(0);world.dirty=true
  run(false)
  update()
}
function resetDialog(){
  if(match.over||!match.time){reset();return}
  open('重新开局','<p>当前进度将清空，保留模型与本场设置。</p><div class="actions"><button class="flat" id="back">返回赛场</button><button class="primary" id="again">确认重开</button></div>','RotateCcw')
  on('back',()=>close());on('again',()=>reset())
}
function ui(){return {open,close,match,reset,world,fmt,rate,svg,toast,selectVehicle,trajectory,samples,cleanup:cb=>modalCleanup=cb,setRate:n=>{rate=n},scores,log,update}}
function scores(){showScores(ui())}
function log(){records(ui())}
function help(){guide(ui())}
on('play',play);on('restart',resetDialog)
on('scoreboard',scores);on('log',log)
on('more',help);on('help',help);on('rule',help)
on('mode',()=>{
  const practice=!match.options.practice
  reset({...match.options,practice,opponent:!practice})
  toast(practice?'自由练习 · 不限时，蓝队默认关闭':'竞技对抗 · 180 秒')
})
on('settings',()=>showSettings(ui()))
on('garage',async()=>{
  try{
    const {garage}=await import('./garage.js')
    garage(ui())
  }catch(e){console.error(e);toast('模型模块加载失败，请刷新页面重试')}
})
function sound(){
  $('sound').replaceChildren(svg(audio?'Volume2':'VolumeX'))
  $('sound').title=audio?'关闭音效':'开启音效'
}
on('sound',()=>{audio=!audio;sound();tone()})
on('fullscreen',async()=>{
  try{if(document.fullscreenElement)await document.exitFullscreen();else await document.documentElement.requestFullscreen()}
  catch{toast('当前窗口不支持全屏，请在独立浏览器中按 F11')}
})
document.onfullscreenchange=()=>{
  $('fullscreen').replaceChildren(svg(document.fullscreenElement?'Minimize':'Maximize'))
  $('fullscreen').title=document.fullscreenElement?'退出全屏':'全屏'
}
on('tr',()=>selectVehicle('tr'));on('br',()=>selectVehicle('br'))
on('label',()=>{world.showLabels=!world.showLabels;world.dirty=true;update()})
on('home',()=>setView(world.view))
for(const el of all('[data-view]'))el.onclick=()=>setView(+el.dataset.view)
on('navigate',()=>{
  if(match.target&&match.target!=='auto'){match.drive(null);world.dirty=true}
  else nav.hidden=!nav.hidden
  update()
})
document.addEventListener('pointerdown',e=>{if(!nav.hidden&&!e.target.closest('.bottomTools')){nav.hidden=true;update()}})
for(const el of all('[data-nav]'))el.onclick=()=>{
  nav.hidden=true
  if(match.drive(el.dataset.nav)){
    if(!running)run(true)
    if(world.focus==='br')selectVehicle('tr')
    toast('正在前往'+el.textContent+' · 到位后按 F')
  }else toast(match.events.at(-1)?.text||'目标不可用')
  update()
}
function auto(){
  if(match.over)return
  const enable=match.target!=='auto'
  match.drive(enable?'auto':null)
  if(enable&&!running)run(true)
  toast(enable?'TR 自动驾驶 · 方向键或 WASD 接管':'已切换手动驾驶')
  world.dirty=true;update()
}
on('auto',auto)
function retry(){
  if($('retry').disabled)return
  const id=world.focus.toUpperCase(),ball=match.red[world.focus].cargo.includes('ball')
  open(id+' 申请重试','<p>获准后，'+id+' 将回到重试区。'+(ball?'所持五色石将移出场外。':'保留已持有的积木。')+'主动重试不加罚时。</p><div class="actions"><button class="flat" id="no">取消</button><button class="primary" id="yes">申请重试</button></div>','RotateCcw')
  on('no',()=>close());on('yes',()=>{match.retry(id);world.dirty=true;close()})
}
on('retry',retry)
function interact(){
  if(!running){toast('先按回车开始或继续比赛');return}
  if(!match.interact())toast(match.hint)
}
on('take',interact)
const driveKeys=['KeyW','KeyA','KeyS','KeyD','KeyQ','KeyE','ArrowUp','ArrowDown','ArrowLeft','ArrowRight','Space']
document.addEventListener('keydown',e=>{
  const k=e.code
  if(dialog.open||e.ctrlKey||e.metaKey||e.altKey)return
  if($('app').classList.contains('reviewing')){
    if(k==='Escape')$('exit').click()
    if(k==='Space'){e.preventDefault();$('toggle').click()}
    if(k==='KeyV'){world.focus=world.focus==='br'?'tr':'br';setView(1)}
    if(k==='KeyC')setView((world.view+1)%4)
    if(/^Digit[1234]$/.test(k))setView(+k.at(-1)-1)
    return
  }
  if(driveKeys.includes(k)){
    e.preventDefault();keys.add(k)
    if(!running&&!e.repeat)toast('按回车开始或继续比赛')
    return
  }
  if(e.repeat)return
  if(endgameKeys&&endgameKeys.handleKey(k,e.shiftKey)){e.preventDefault();return}
  const fn={Enter:play,KeyP:play,KeyC:()=>setView((world.view+1)%4),KeyV:()=>selectVehicle(world.focus==='tr'?'br':'tr'),KeyT:auto,KeyR:retry,KeyF:interact,KeyH:help,KeyM:()=>$('label').click(),Escape:()=>{if(running)run(false);nav.hidden=true}}[k]
  if(fn){e.preventDefault();fn()}
  if(/^Digit[1234]$/.test(k))setView(+k.at(-1)-1)
})
document.addEventListener('keyup',e=>keys.delete(e.code))
window.addEventListener('blur',resetKeys)
document.addEventListener('visibilitychange',()=>{
  if(document.hidden&&running)run(false)
  last=performance.now()
})
const pad=$('pad')
function stick(e){
  if(!pad.hasPointerCapture(e.pointerId))return
  const rect=pad.getBoundingClientRect(),x=e.clientX-rect.left-rect.width/2,y=e.clientY-rect.top-rect.height/2
  const f=Math.max(22,Math.hypot(x,y))
  touchX=x/f;touchY=-y/f;pad.firstChild.style.transform='translate('+touchX*22+'px,'+-touchY*22+'px)'
}
pad.onpointerdown=e=>{pad.setPointerCapture(e.pointerId);stick(e)}
pad.onpointermove=stick
pad.onlostpointercapture=()=>{touchX=touchY=0;pad.firstChild.style.transform=''}
document.querySelector('.touch').hidden=false
for(const btn of all('[data-hold]')){
  btn.onpointerdown=e=>{btn.setPointerCapture(e.pointerId);keys.add(btn.dataset.hold)}
  btn.onlostpointercapture=()=>keys.delete(btn.dataset.hold)
}
function input(){
  const k=(...codes)=>Number(codes.some(c=>keys.has(c)))
  let gp
  try{gp=Array.from(navigator.getGamepads?.()||[]).find(g=>g?.mapping==='standard')}catch{}
  const axis=i=>Math.abs(gp?.axes[i]||0)>.16?gp.axes[i]:0
  if(gp){
    for(const [i,fn] of [[0,interact],[1,auto],[3,()=>setView((world.view+1)%4)]]){
      const down=gp.buttons[i]?.pressed
      if(down&&!gamepadInput[i])fn()
      gamepadInput[i]=down
    }
  }
  return {
    forward:k('KeyW','ArrowUp')-k('KeyS','ArrowDown')+touchY-axis(1),
    right:k('KeyD','ArrowRight')-k('KeyA','ArrowLeft')+touchX+axis(0),
    turn:Math.max(-1,Math.min(1,k('KeyE')-k('KeyQ')+axis(2))),
    brake:k('Space')||gp?.buttons[5]?.pressed
  }
}
function record(){
  // Unlimited practice keeps the most recent fifteen minutes.
  if(trajectory.length>=9001)trajectory.shift()
  if(samples.length>=4501)samples.shift()
  const {tr,br}=match.red
  if(!trajectory.length||match.time-trajectory.at(-1)[0]>=.099){
    trajectory.push([match.time,tr.x,tr.z,tr.yaw,tr.vx,tr.vz,tr.cargo.length,br.x,br.z,br.yaw,match.red.score,match.blue.score])
    if(!samples.length||match.time-samples.at(-1).time>=.199||match.over){
      samples.push(structuredClone({time:match.time,red:match.red,blue:match.blue,towers:match.towers,caps:match.caps,ballReady:match.ballReady,ballOwner:match.ballOwner,opponent:match.opponent}))
    }
  }
}
function animate(now){
  const dt=Math.max(0,Math.min((now-last)*.001,.4))
  last=now
  if(setupClock&&!document.querySelector("dialog[open]")&&!document.hidden){
    setupClock=Math.max(0,setupClock-dt)
    if(!setupClock)run(true)
  }
  const step=running?dt*rate:0
  if(running){
    const old=Math.ceil(180-match.time)
    match.tick(step,input(),record)
    const evt=match.events.at(-1)
    if(evt&&evt!==lastEvent){
      lastEvent=evt
      if(evt.side==='red'||evt.text.includes('250')){
        toast((evt.side==='red'?'红队 · ':'蓝队 · ')+evt.text)
        tone(evt.text.includes('重试')?195:evt.text.includes('+')?880:570)
      }
    }
    if(!match.options.practice&&old<=10&&old!==Math.ceil(180-match.time))tone(430,.06)
    if(match.over){running=false;tone(300,.4);tone(220,.62,.23);world.dirty=true;scores()}
  }
  if((world.dirty||running)&&!$('app').classList.contains('reviewing'))world.render(match,step)
  if(now-lastHud>64&&(running||setupClock)){lastHud=now;update()}
  requestAnimationFrame(animate)
}
new ResizeObserver(()=>world.resize()).observe($('world'))
sound();update()
world.render(match,0)
$('loader').hidden=true
const endgameApi={
  get match(){return match},
  world,update,open,close,toast,fmt,
  setBRStrategy,getBRStrategy:()=>brStrategy,
  isRunning:()=>running,pause:()=>run(false),resume:()=>run(true),
  restoreSnapshot,
  get parentSnapshot(){return parentSnapshot},
  set parentSnapshot(v){parentSnapshot=v}
}
mountReplay(endgameApi)
endgameKeys=mountEndgameToolbox(endgameApi)
on('endgame',()=>endgameKeys.openToolbox())
requestAnimationFrame(animate)
