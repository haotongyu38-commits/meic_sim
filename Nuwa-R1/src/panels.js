const $=id=>document.getElementById(id)
export function drawRadar(el,m,focus){
  const c=el.getContext('2d')
  c.clearRect(0,0,300,300)
  c.save();c.translate(150,150);c.scale(25,25)
  function rect(x,z,w,d,color){c.fillStyle=color;c.fillRect(x-w/2,z-d/2,w,d)}
  for(const i of [-1,1]){
    rect(i*2.75,0,5.5,11,i<0?'#603943':'#234574')
    rect(i*1.5,0,3,6,i<0?'#966063':'#316582')
    rect(i*4.5,-5,2,1,i<0?'#dea247':'#419ad4')
    rect(i*3.5,0,1,5.4,'#85919e')
    rect(i*3.5,1.3,1,1,i<0?'#ffbc59':'#5daeff')
  }
  rect(0,0,3,3,'#878a93')
  rect(0,4.25,1.2,1.2,'#c7c4a4');rect(0,-4.25,1,1,'#bfbfa4')
  for(const t of m.towers)rect(t.x,t.z,.5,.5,({red:'#f63641',blue:'#2674fa'})[t.parts[2]]||'#3cbd78')
  rect(0,m.ballOwner?0:-4.25,.32,.32,'#ffce28')
  const tr=m.red.tr
  c.beginPath();c.moveTo(tr.x,tr.z)
  for(const p of m.waypoints)c.lineTo(p.x,p.z)
  c.strokeStyle='#ffe667';c.lineWidth=.068;c.stroke()
  for(const side of m.opponent?['red','blue']:['red'])for(const role of ['tr','br']){
    const r=m[side][role]
    c.save();c.translate(r.x,r.z);c.rotate(-r.yaw)
    rect(0,0,.65,.65,side==='red'?'#ff334f':'#348fff')
    c.lineWidth=.08;c.strokeStyle=side==='red'&&role===focus?'#ffee5a':'white'
    c.strokeRect(-.33,-.33,.66,.66)
    c.fillStyle=c.strokeStyle;c.beginPath();c.moveTo(0,-.65);c.lineTo(-.23,-.39);c.lineTo(.23,-.39);c.fill()
    c.restore()
  }
  c.restore()
}
export function showSettings({open,close,match,rate,setRate,reset}){
  const o=match.options,locked=match.time>0
  const area=open('赛场设置','', 'Settings2')
  const select=(title,key,list,chosen=o[key],disabled=locked)=>'<label class="setting"><span>'+title+'</span><select id="opt-'+key+'" '+(disabled?'disabled':'')+'>'+list.map(([v,text])=>'<option value="'+v+'" '+(String(v)===String(chosen)?'selected':'')+'>'+text+'</option>').join('')+'</select></label>'
  const slider=(title,key,min,max,step,unit)=>'<label class="setting"><span>'+title+'</span><input type="range" id="opt-'+key+'" min="'+min+'" max="'+max+'" value="'+o[key]+'" step="'+step+'" '+(locked&&key==='stock'?'disabled':'')+'><b data-unit="'+unit+'">'+o[key]+unit+'</b></label>'
  const toggle=(name,key)=>'<label class="setting">'+name+'<input type="checkbox" id="opt-'+key+'" '+(o[key]?'checked ':'')+(locked?'disabled':'')+'></label>'
  area.innerHTML=select('模式','practice',[[false,'竞技对抗 · 180 秒'],[true,'自由练习 · 不限时']])+
    select('模拟倍速','rate',[[.5,'0.5× 慢动作'],[1,'1× 实时'],[2,'2×'],[4,'4×'],[8,'8× 快速推演']],rate,false)+
    slider('TR 速度','speed',.8,5,.1,' m/s')+slider('TR 加速度','accel',1,9,.2,' m/s²')+
    slider('红队备料','stock',0,20,1,' 件')+
    select('BR 策略','strategy',[['balanced','均衡建塔'],['l1','优先 L1'],['l2','优先 L2']])+
    select('塔顶朝向','layout',[[0,'图 6 · 标准布局'],[1,'图 7 · 左'],[2,'图 7 · 中'],[3,'图 7 · 右']])+
    toggle('交换 TR 和 BR 启动区','swap')+toggle('启用蓝队对手','opponent')+toggle('TR 只走坡道 · 禁用阶梯','rampOnly')+toggle('严格判罚 · TR 越区强制重试 15 秒','strict')+
    '<p>'+(locked?'本局只能调整车速、加速度和模拟倍速。':'默认拦截越区。启用严格判罚后，手动越过受限区会触发强制重试。可选 60 秒设置倒计时，期间仍可调整赛前设置。')+'</p><div class="actions">'+
    (!locked?'<button id="wait" class="flat">60 秒设置</button>':'')+'<button id="save" class="primary">应用设置</button></div>'
  const get=k=>$('opt-'+k)
  for(const el of area.querySelectorAll('input[type=range]'))el.oninput=()=>el.nextSibling.textContent=el.value+el.nextSibling.dataset.unit
  get('practice').onchange=()=>get('opponent').checked=get('practice').value==='false'
  function apply(setup){
    setRate(+get('rate').value)
    o.speed=+get('speed').value;o.accel=+get('accel').value
    if(locked){close();return}
    reset({...o,practice:get('practice').value==='true',stock:+get('stock').value,layout:+get('layout').value,strategy:get('strategy').value,swap:get('swap').checked,opponent:get('opponent').checked,strict:get('strict').checked,rampOnly:get('rampOnly').checked},setup)
  }
  $('save').onclick=()=>apply(0)
  if(!locked)$('wait').onclick=()=>apply(60)
}
export function guide({open,close}){
  open('上手指南 · 竞技赛 V4',`
    <h3>第一次开车</h3><p>你操控红队搬运机器人 TR。按回车开赛，W/S 前进后退，A/D 横移，Q/E 左右旋转，空格刹车。方向以车头的黄色箭头为准。也可以用标准手柄左摇杆平移、右摇杆转向、A 抓取、RB 刹车。</p>
    <h3>第一趟从储存区到传递区</h3><p>沿红队外侧车道驶向北端储存区，靠近红箱后每按一次 F 取一件，最多带三件。对准坡道向南驶上橙色传递区，停稳后按 F 交付。也能经阶梯进入。先取四个红箱，再从南侧棋盘取两个塔顶，可供两座全塔使用。</p>
    <p>点击「定点导航」会开赛并自动行驶，到位后由你按 F 操作。按 T 托管 TR，按移动键接管。BR 自主接货、建塔、翻顶，最多携带两件。点击 TR 或 BR 切换观察对象。</p>
    <h3>计分和胜负</h3><p>每个成功交付的积木计 5 分。L1 塔基、中段、塔顶依次计 10、20、40 分，L2 翻倍。塔顶单色面决定全塔归属，公共塔可原位翻顶。两座全塔同时归你，且至少一座在公共区，永久解锁五色石。</p>
    <p>取石须空载，经传递区直接交给 BR。首球在中央基座放稳得 250 分，继续比赛至 180 秒。终场按积木状态核分，塔顶搬运按历史记录。平分按第 9 节正文依次比较五色石、同色塔顶数、L2 和 L1 得分件数。</p>
    <h3>镜头与训练</h3><p>按 1–4 或 C 切换视角，V 切换跟踪对象。拖动旋转，右键平移全场，滚轮缩放，双击复位。M 隐藏标注。点击比分看明细，按 R 申请重试，按 P 暂停。比赛记录可导出轨迹。</p>
    <p>赛前设置可选 60 秒布置时间。全局暂停、倍速、导航和镜头是训练工具。区域判定用简化车体包络，机构自动对位，未模拟所有掉落、碰撞及裁判裁量情形。</p>
    <a href="https://robocon.org.cn/sys-nd/142.html" target="_blank" rel="noopener noreferrer">组委会发布页 · 2026-12-23 ↗</a>
    <div class="actions"><button id="understood" class="primary">返回赛场</button></div>`,'CircleHelp')
  $('understood').onclick=()=>close()
}
export function showScores(ui){
  const {open,match:m,reset,log}=ui
  const a=m.red,b=m.blue
  const over=m.over
  const title=over?(!m.opponent?'练习结束':m.result.winner?({red:'红队胜利',blue:'蓝队胜利'})[m.result.winner]:'同分待裁定'):'实时比分'
  const rows=[['搬运分',a.points.transport,b.points.transport],['L1 建塔',a.points.l1,b.points.l1],['L2 建塔',a.points.l2,b.points.l2],['五色石',a.points.ball,b.points.ball],['全塔数量',a.full,b.full],['翻顶次数',a.flips,b.flips],['重试次数',a.retries,b.retries],['合计得分',a.score,b.score]]
  open(title,(over&&m.opponent?'<p>胜负判据 · '+m.result.reason+'</p>':'')+
    '<table><tr><th>项目</th><th>红队</th><th>蓝队</th></tr>'+rows.map(r=>'<tr><td>'+r.join('</td><td>')+'</td></tr>').join('')+'</table>'+
    '<p>终场核分会扣除 BR 仍持有的塔基或中段的搬运分。塔顶搬运采用历史记录。</p>'+
    '<div class="actions"><button id="toLog" class="flat">比赛记录</button>'+
    (over?'<button id="review" class="flat">回放</button><button id="again" class="primary">再来一局</button>':m.options.practice?'<button id="end" class="primary">结束练习</button>':'')+'</div>','Swords')
  $('toLog').onclick=log
  if(over){
    $('again').onclick=()=>reset()
    $('review').disabled=!ui.samples.length
    $('review').onclick=()=>replay(ui)
  }else if(m.options.practice)$('end').onclick=()=>{m.finish();ui.scores()}
}
export function records(ui){
  const {open,fmt,match:m,trajectory}=ui
  const list=m.events.slice().reverse().map(e=>'<p><b>'+fmt(e.time)+'</b> <span class="'+e.side+'text">'+(e.side==='red'?'红队':'蓝队')+'</span>　'+e.text+'</p>').join('')
  open('比赛记录','<div class="records">'+(list||'<p>开赛后，这里会记录抓取、交付、得分与重试。</p>')+'</div><div class="actions"><button class="flat" id="points">比分明细</button><button class="primary" id="csv">导出轨迹 CSV</button></div>','ListFilter')
  $('points').onclick=ui.scores
  $('csv').disabled=!trajectory.length
  $('csv').onclick=()=>{
    const a=document.createElement('a')
    const lines=trajectory.map(row=>row.map(v=>v.toFixed(4)).join(',')).join('\r\n')
    a.href=URL.createObjectURL(new Blob(['\ufeff秒,TR_X_m,TR_Z_m,TR偏航_rad,TR_VX_m_s,TR_VZ_m_s,TR件数,BR_X_m,BR_Z_m,BR偏航_rad,红分,蓝分\r\n',lines],{type:'text/csv'}))
    a.download='R1-trajectory.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),10000)
  }
}
function replay({close,world,samples,fmt,match,update,scores}){
  close(false)
  const panel=document.createElement('div')
  panel.className='glass playback'
  panel.innerHTML='<button id="toggle">暂停</button><span id="stamp"></span><input type="range" aria-label="回放进度" min="0" max="'+(samples.length-1)+'" value="0"><button id="exit">退出回放</button>'
  document.querySelector('main').append(panel)
  const slider=panel.querySelector('input')
  const app=$('app')
  app.classList.add('reviewing')
  const last=samples.length-1
  let i=0,active=true,prev=performance.now(),time=samples[0].time
  const draw=(dt=0)=>{
    const snap=samples[i],next=samples[Math.min(i+1,last)]
    const alpha=(time-snap.time)/(next.time-snap.time||1)
    const frame={...snap,waypoints:[]}
    for(const side of ['red','blue']){
      const team=frame[side]={...snap[side]}
      for(const role of ['tr','br']){
        const a=team[role],b=next[side][role],r=team[role]={...a}
        if(Math.hypot(b.x-a.x,b.z-a.z)>1.1)continue
        r.x+=alpha*(b.x-a.x);r.z+=alpha*(b.z-a.z)
        const delta=b.yaw-a.yaw
        r.yaw+=alpha*Math.atan2(Math.sin(delta),Math.cos(delta))
        if(a.task)r.progress+=alpha*((a.task.kind===b.task?.kind&&b.progress>=a.progress?b.progress:1)-a.progress)
      }
    }
    world.render(frame,dt)
    $('stamp').textContent=fmt(time)
    $('redScore').textContent=snap.red.score;$('blueScore').textContent=snap.blue.score
    $('phase').textContent='比赛回放';$('time').textContent=fmt(time)
    slider.value=i
    $('toggle').textContent=active?'暂停':i===last?'重播':'播放'
  }
  let id
  const frame=now=>{
    const dt=Math.max(0,Math.min(.25,(now-prev)/1000));prev=now
    if(active){
      time=Math.min(time+dt,samples[last].time)
      while(i<last&&time>=samples[i+1].time)i++
      if(i===last)active=false
      draw(dt)
    }else if(world.dirty)draw()
    id=requestAnimationFrame(frame)
  }
  slider.oninput=()=>{active=false;i=+slider.value;time=samples[i].time;draw(.3)}
  $('toggle').onclick=()=>{if(i===last){i=0;time=samples[0].time}active=!active;prev=performance.now();draw()}
  $('exit').onclick=()=>{
    cancelAnimationFrame(id);panel.remove();app.classList.remove('reviewing')
    world.render(match,0);update();scores()
  }
  draw();id=requestAnimationFrame(frame)
}
