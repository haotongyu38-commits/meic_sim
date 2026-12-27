import {test} from 'node:test'
import assert from 'node:assert/strict'
import {Match,heightAt} from '../src/match.js'
import {createVehicle} from '../src/vehicle.js'
import {Box3,Vector3} from 'three'
const timed=(fn,n=1200)=>{for(let i=0;i<n;i++)if(fn())return;assert.fail('Timed out')}
const runTo=(m,key)=>{
  assert.ok(m.drive(key))
  timed(()=>{m.tick(1/60);return !m.target})
}
test('11 m court, heights, both start arrangements, four cap patterns',()=>{
  for(const swap of [false,true])for(let layout=0;layout<4;layout++){
    const m=new Match({swap,layout})
    assert.equal(m.red.boxes.length,20)
    assert.equal(m.towers.length,10)
    assert.equal(m.caps.length,12)
    assert.equal(m.red.tr.x,swap?-4.35:-5.15)
    assert.equal(m.caps.filter(c=>c.x===0&&c.z===4.25).length,0)
    assert.ok(m.red.boxes.every(b=>b.y===.35||b.y===0))
  }
  assert.equal(heightAt(-5,4),0)
  assert.equal(heightAt(0,0),.9)
  assert.equal(heightAt(-1.8,-2.6),.6)
  assert.equal(heightAt(-3.5,1.3),.6)
  assert.ok(Math.abs(heightAt(-3.5,-.95)-.30)<1e-7)
  assert.deepEqual([1.95,2.25,2.55].map(z=>heightAt(-3.5,z)),[.45,.30,.15])
})
test('TR waypoints, capacity, transfer and autonomous BR',()=>{
  for(const rampOnly of [false,true]){
    const m=new Match({rampOnly})
    runTo(m,'storage')
    for(let i=0;i<3;i++){assert.ok(m.interact());m.tick(.62)}
    assert.equal(m.red.tr.cargo.length,3)
    assert.equal(m.interact(),false)
    assert.equal(m.drive('ball'),false)
    runTo(m,'transfer')
    assert.equal(m.red.score,0)
    assert.ok(m.interact())
    m.tick(1)
    assert.equal(m.red.points.transport,15)
    m.tick(10)
    assert.ok(m.red.points.l1>0)
  }
})
test('TR manual override cancels path, braking and foul lockout',()=>{
  const m=new Match({strict:true,opponent:false})
  m.drive('auto');m.tick(.4)
  m.tick(.1,{right:1})
  assert.equal(m.target,null)
  m.tick(.4,{brake:true})
  assert.equal(m.red.tr.vx,0)
  Object.assign(m.red.tr,{x:-3.33,z:1.3,yaw:0})
  m.tick(.2,{right:1})
  assert.ok(m.red.tr.penalty>14.7)
  assert.equal(m.red.tr.x,-5.15)
  assert.equal(m.retry(),false)
  m.tick(15)
  assert.equal(m.red.tr.penalty,0)
  assert.equal(m.time,16.1)
})
test('public tower, flip scoring, protection persists after losing towers',()=>{
  const m=new Match()
  const parts=['red','red','red']
  m.towers.filter(t=>t.level===1&&t.x<0).forEach(t=>t.parts=[...parts])
  m.score();assert.equal(m.red.protected,false);assert.equal(m.red.score,140)
  const top=m.towers.find(t=>t.level===2)
  top.parts=['blue','blue','red'];m.score()
  assert.equal(m.red.score,220);assert.equal(m.blue.score,60)
  assert.ok(m.red.protected)
  top.parts[2]='blue';m.score()
  assert.ok(m.red.protected);assert.equal(m.red.score,140);assert.equal(m.blue.score,140)
})
test('end audit excludes on-board blocks, historical cap transport survives',()=>{
  const m=new Match()
  m.red.blocksDelivered=4;m.red.capsDelivered=1
  m.red.br.cargo=['block','cap'];m.score()
  assert.equal(m.red.score,25)
  m.finish();assert.equal(m.red.score,20)
  assert.equal(m.result.winner,'red')
})
test('§9 tie and permanent stone with exclusive delivery',()=>{
  const m=new Match({opponent:false})
  m.red.protected=true
  m.tick(7)
  runTo(m,'ball')
  assert.equal(m.interact(),true)
  m.tick(1)
  assert.deepEqual(m.red.tr.cargo,['ball'])
  assert.equal(m.interact(),false)
  runTo(m,'transfer')
  assert.equal(m.interact(),true)
  m.tick(1)
  assert.deepEqual(m.red.br.cargo,['ball'])
  assert.equal(m.red.points.transport,0)
  m.tick(10);assert.equal(m.red.points.ball,250)
  assert.equal(m.over,false)
  assert.equal(m.drive('ball'),false)
  const tie=new Match()
  tie.finish();assert.equal(tie.result.winner,null)
})
test('models fit the 700 mm start box with ground contact',()=>{
  for(const role of ['TR','BR']){
    const v=createVehicle('red',role)
    const bounds=new Box3().setFromObject(v.body,true)
    const size=bounds.getSize(new Vector3())
    assert.ok(Math.max(...size.toArray())<=.70001)
    assert.ok(Math.abs(bounds.min.y)<.002)
  }
})
test('entire match stays within bounds across difficulty and routing options',()=>{
  for(const options of [{},{strategy:'l1'},{strategy:'l2'},{swap:true},{rampOnly:true},{opponent:false}]){
    const m=new Match(options);let ticks=0
    m.drive('auto')
    m.tick(181,{},()=>{
      ticks++
      for(const t of [m.red,m.blue]){
        for(const r of [t.tr,t.br]){
          assert.ok(Number.isFinite(r.x+r.z+r.yaw))
          assert.ok(Math.max(Math.abs(r.x),Math.abs(r.z))<=5.181)
          assert.ok(r.cargo.length<=(r.role==='TR'?3:2))
          if(r.cargo.includes('ball'))assert.equal(r.cargo.length,1)
        }
        if(options.rampOnly&&t===m.red)assert.ok(t.tr.x<=-4||t.tr.z<1.8||t.tr.z>2.7||t.tr.x>=-3)
        if(t.br.task?.kind==='place'&&t.goal?.level===2&&t.goal.parts.length===2)
          assert.ok(Math.abs(t.br.x)<1.18&&Math.abs(t.br.z)<1.18)
      }
      assert.ok(m.towers.every(t=>t.parts.length<=3))
    })
    assert.equal(ticks,1800);assert.equal(m.time,180)
    assert.ok(m.over);assert.ok(m.red.protected)
    assert.equal(m.red.points.ball+m.blue.points.ball,250)
    const pos=m.red.tr.x
    m.tick(3,{right:1});assert.equal(m.red.tr.x,pos)
  }
})
test('practice ignores time limit, match can be ended explicitly',()=>{
  const m=new Match({practice:true,opponent:false})
  m.tick(210);assert.equal(m.over,false)
  m.finish();assert.equal(m.over,true)
})
