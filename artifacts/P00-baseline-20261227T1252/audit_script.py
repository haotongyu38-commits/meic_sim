#!/usr/bin/env python3
"""meic_sim c8f760e 行为复核。仅在受信任的项目副本运行。无 ROS、无串口、无网络。
python3 meic_sim_audit.py /path/to/meic_sim [--seeds 100] [--no-physics]
退出码 1 表示发现反例，2 表示请求的检查有错误，0 只表示本组未命中反例。
仅调用逻辑、协议、轻量 MJCF 与坡道。修改接口后请同步修改测试，不能代替实车验收。
"""
from __future__ import annotations
import argparse
from pathlib import Path
import json
import os
import subprocess
import sys
import types
import xml.etree.ElementTree as ET
from unittest.mock import patch

JS = r"""
import {Match,heightAt} from './src/match.js'
import {createPerception} from './src/perception.js'
import {generateEndgame, forkVariants, TEMPLATES} from './src/endgame.js'
import {createBaseline} from './src/strategy.js'
import {serializeMatch,restoreMatch} from './src/snapshot.js'
import {compareAlgorithms} from './src/benchmark.js'
const log=(name,result)=>console.log(JSON.stringify({name,result}))
const m=new Match(), b=m.red.br
Object.assign(b,{x:0,z:-2,yaw:0,upper:true,cargo:[]})
for (let n of [0,1]){
  m.red.buffer=n?['block']:[]
  const o=createPerception(m).buildObservation()
  log('pad'+n,{...o.transfer_pad,action:createBaseline().decide(o).intent})
}
Object.assign(b,{x:-1,z:2.7,yaw:-Math.PI/2})
let o=createPerception(m).buildObservation()
log('east',o.towers.find(t=>t.id===1))
for(const [t,rem] of [['t05',8],['t12',25]]){
  let g=generateEndgame({seed:42,template:t,remaining:rem,difficulty:'hard'})
  log(t,{actual:180-g.match?.time,wanted:g.meta.remaining_s,reachable:g.meta.reachable,mutations:g.meta.mutations,implemented:TEMPLATES.find(x=>x.id===t).implemented})
}
let tracked={generated:0,over:0,noDecision:0,validForks:0,changed:0,oppChanged:0,padChanged:0,trials:0,locks:0,unique:0,skipped:0,retried:0,wrongTime:0}
let unique=new Set(), cases=[]
function getobs(m){return createPerception(m).buildObservation()}
for(let seed=0;seed<Number(process.env.PROBE_SEEDS);seed++) {
  let g=generateEndgame({seed,remaining:25,side:'red',difficulty:'hard',maxRetries:12})
  if(!g.match){tracked.skipped++;continue}
  let m=g.match, a=getobs(m)
  tracked.generated++;if(m.over) tracked.over++
  if(g.meta.retries)tracked.retried++
  if(Math.abs(180-m.time-25)>1/60)tracked.wrongTime++
  let snap=serializeMatch(m)
  unique.add(JSON.stringify(snap))
  cases.push({...snap, episode_id:'bench-'+seed})
  const vs=forkVariants(snap,{seed:1,count:8,side:'red'})
  for(const v of vs) {
    tracked.trials++
    if(!v.meta.valid) continue
    tracked.validForks++
    const c=getobs(restoreMatch(v.snapshot))
    if(JSON.stringify(c)!==JSON.stringify(a))tracked.changed++
    if(JSON.stringify(c.opponent)!==JSON.stringify(a.opponent))tracked.oppChanged++
    if(JSON.stringify(c.transfer_pad)!==JSON.stringify(a.transfer_pad))tracked.padChanged++
    if(JSON.stringify([a.ego,a.cargo,a.remaining_s])!==JSON.stringify([c.ego,c.cargo,c.remaining_s]))tracked.locks++
  }
}
if (cases.length) {
  const {stats,rows}=compareAlgorithms(cases,'baseline','greedy',{side:'red'})
  tracked.noDecision=rows.filter(({a})=>!a.decisions_count).length
  log('logic_comparison',{...stats, all_first_inputs_equal:rows.every(({a,b})=>
      a.decisions[0]?.obs_hash===b.decisions[0]?.obs_hash)})
}
tracked.unique=unique.size
log('generated',tracked)
const locations=[[-3.5,-2.55],[-3.5,-2.25],[-3.5,-1.65],[-3.5,1],[-1.65,0],[1.65,0],[3.5,-2.55],[3.5,1]]
log("field",locations.map(([x,y])=>[x,y,heightAt(x,-y)]))
"""
def logic(repo,seeds):
    proc=subprocess.run(["node","--input-type=module"],input=JS,cwd=repo/"Nuwa-R1",
                        capture_output=True,text=True,timeout=max(60,4*seeds),
                        env={**os.environ,"PROBE_SEEDS":str(seeds)})
    if proc.returncode:
        raise RuntimeError(proc.stderr[-650:])
    rows=[json.loads(line) for line in proc.stdout.splitlines() if line.startswith('{"name":')]
    return {row["name"]:row["result"] for row in rows}

def serial():
    from physim.mcu import VirtualMCU
    from meic_livo.protocol import Drive, Link, Decoder, Flag, LIFT_UP_OK, SUCCEEDED
    link=Link(.15)
    m=VirtualMCU()
    seqs=[]
    accepted=[]
    for i in range(3):
        t=2+i*.02
        frame=link.issue(Drive(),t)
        (_,seq,values),=Decoder().feed(m.feed(frame)[0])
        seqs.append(seq)
        accepted.append(link.accept(seq,values,t) is not None)
    u=VirtualMCU()
    u.feed(Drive().wire(1))
    u.feed(Drive(flag=Flag.STAIRS).wire(2,42))
    u.feed(Drive(.1,0,Flag.STAIRS).wire(3,42,True))
    return dict(status_seq=seqs,accepted=accepted,lift_capable=bool(u.bits & LIFT_UP_OK),
                success_after_one_execute=u.status==SUCCEEDED,output=u.last_cmd)

def field(repo,samples):
    # 独立加载场地碰撞体，排除 Go2、视觉装饰和第三方网格。保持原几何姿态。
    import mujoco as mj
    import numpy as np
    tree=ET.parse(repo/"nuwa_robotics/mujoco/nuwa_go2_field.xml")
    room=tree.find(".//body[@name='nuwa_rule_field']")
    if room is None:
        raise ValueError("未找到 nuwa_rule_field")
    for body in room.iter("body"):
        for geom in list(body.findall("geom")):
            if geom.get("contype")=="0" or "mesh" in geom.attrib:
                body.remove(geom)
    xml='<mujoco><compiler angle="radian"/><worldbody>'+ET.tostring(room,encoding="unicode")+'</worldbody></mujoco>'
    model=mj.MjModel.from_xml_string(xml)
    data=mj.MjData(model)
    mj.mj_forward(model,data)
    rows=[]
    for x,y,h in samples:
        gid=np.array([-1],np.int32)
        ray=mj.mj_ray(model,data,np.array([x,y,3.]),np.array([0.,0.,-1.]),None,True,-1,gid)
        if ray<0:
            raise ValueError(f"空射线 {(x,y)}")
        rows.append(dict(x=x,y=y,js_m=round(h,5),xml_m=round(3-ray,5),delta_mm=round((3-ray-h)*1000,2),
                         geom=model.geom(int(gid[0])).name))
    return rows

def slope(repo):
    import mujoco as mj
    import meic_livo.protocol as protocol
    if not Path(protocol.__file__).resolve().is_relative_to(repo):
        raise RuntimeError("请隔离其他 meic_livo 后再运行")
    src=repo/"physim/integrated_loop.py"
    # 只在内存中将两处前缀指向本仓库，保留所有控制与物理逻辑。
    code=src.read_text(encoding="utf-8").replace("/data/workspace/meic_sim",str(repo)).replace(
        "/data/workspace/meic_livo",str(repo/"meic_livo"))
    mod=types.ModuleType("offline_meic_loop")
    mod.__file__=str(src)
    exec(compile(code,str(src),"exec"),mod.__dict__)
    normal=mod.run_integrated(seed=7)
    with patch.object(mod.VirtualMCU,"feed",return_value=[]) as dropped:
        muted=mod.run_integrated(seed=7)
    return dict(mujoco=mj.__version__,normal=normal,drop_all=muted,blocked_frames=dropped.call_count)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo",nargs="?",default=".",type=Path)
    parser.add_argument("--seeds",type=int,default=100)
    parser.add_argument("--no-physics",action="store_true")
    args=parser.parse_args()
    if not 1<=args.seeds<=2000:
        parser.error("seeds 取 1 到 2000")
    repo=args.repo.resolve()
    if not (repo/"physim/integrated_loop.py").is_file():
        parser.error("请传入含 physim 的 meic_sim 根目录")
    sys.dont_write_bytecode=True
    sys.path[:0]=[str(repo),str(repo/"physim"),str(repo/"meic_livo/ros/meic_livo")]
    out={"errors":{},"counterexamples":[],"physics_requested":not args.no_physics}
    def check(name,fn):
        try:
            out[name]=fn()
        except Exception as exc:
            out["errors"][name]=f"{type(exc).__name__}: {str(exc)[:480]}"
    check("logic",lambda:logic(repo,args.seeds))
    check("serial",serial)
    if not args.no_physics:
        if "logic" in out:
            check("collision",lambda:field(repo,out["logic"]["field"]))
        check("slope",lambda:slope(repo))
    issues=out["counterexamples"]
    if "logic" in out:
        q=out["logic"]
        if not q["pad0"]["visible"] and not q["pad1"]["visible"] and q["pad0"]!=q["pad1"]:
            issues.append("看不到交接区时改变库存，观测或首动作随之改变")
        if abs(q["east"]["bearing_rad"])>.01:
            issues.append("朝正东方向看正东目标的相对方位非零")
        if abs(q["t05"]["actual"]-8)>.02:
            issues.append("8 秒残局没有按要求开始计时")
        if not q["t12"]["implemented"] and q["t12"]["reachable"]=="slice_of_legal_match":
            issues.append("未实现的 t12 被标记为可达")
        if q["generated"]["skipped"] or not q["generated"]["validForks"]:
            out["errors"]["coverage"]="存在未生成的题目或无有效变体"
        if q["generated"]["changed"]:
            issues.append("默认分叉通过静态检查，但初始观测发生了变化")
    if "serial" in out:
        a=out["serial"]
        if not all(a["accepted"]):
            issues.append("连续 STOP 回包被 Link 拒收")
        if not a["lift_capable"] and a["success_after_one_execute"]:
            issues.append("无升降能力时首个执行帧即成功")
    if any(abs(p["delta_mm"])>10 for p in out.get("collision",[])):
        issues.append("两个场地同一点相差超过本次预检阈值 10 mm")
    if "slope" in out and (out["slope"]["normal"]["outcome"]!="DONE" or out["slope"]["blocked_frames"]==0):
        out["errors"]["slope_coverage"]="正常组未完成或故障注入没有命中"
    if "slope" in out and out["slope"]["drop_all"]["outcome"]=="DONE":
        issues.append("阻断 MCU 全部输入后仍完成上坡")
    print(json.dumps(out,indent=2,ensure_ascii=False))
    return 2 if out["errors"] else int(bool(issues))

if __name__=="__main__":
    raise SystemExit(main())
