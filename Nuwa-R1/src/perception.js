// BR 可感知信息适配器（合成观测）。
//
// 这里把仿真真值“投影”成 BR 在上位机里能真正拿到的东西：本车状态、机构反馈、
// 剩余时间、可见塔的几何与颜色、证据年龄、交接区可见库存、球状态、对手可见位置。
// 明确标注为“合成观测”：位置、朝向、距离来自逻辑几何，不是真实相机/雷达；
// 不得据此报告真实感知性能。
//
// 禁止进入 BR 的字段（白名单之外）：比赛引擎对象、场景种子、场景文件名、
// 隐藏物料、真值坐标、对方计划、裁判答案、未来观测、比分明细。

import { createRng, hashString } from './rng.js'

export const OBSERVATION_SCHEMA = 'meic_sim.observation.v1'

// 允许出现在 observation 里的顶层键。构建器绝不输出其它键，测试会核对。
export const INPUT_WHITELIST = [
  'schema', 'episode_id', 'side', 'remaining_s', 'received_at_s',
  'ego', 'cargo', 'mechanism', 'towers', 'transfer_pad', 'ball',
  'opponent', 'static', 'history'
]

export function hashObservation(obs) {
  return hashString(stableStringify(obs)).toString(16)
}

function stableStringify(v) {
  if (v === null || typeof v !== 'object') return JSON.stringify(v)
  if (Array.isArray(v)) return '[' + v.map(stableStringify).join(',') + ']'
  const keys = Object.keys(v).sort()
  return '{' + keys.map(k => JSON.stringify(k) + ':' + stableStringify(v[k])).join(',') + '}'
}

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v))
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a))

// 车头朝向：与 engine 的 look 一致，yaw=0 表示朝北(-z)。bearing 返回从车头到目标。
function bearingTo(br, x, z) {
  const ang = Math.atan2(x - br.x, -(z - br.z))
  return wrap(ang - br.yaw)
}

export function createPerception(match, side = 'red', opts = {}) {
  const noiseSeed = opts.noiseSeed ?? 0
  const noiseLevel = opts.noiseLevel ?? 0 // 0 无噪声（合成真值几何）
  const rng = createRng(noiseSeed)
  const seen = new Map() // towerId -> { layers, at_s }
  const history = []

  function jitter() {
    if (noiseLevel <= 0) return 0
    return (rng() - 0.5) * 2 * noiseLevel
  }

  function towerObserved(br, tower) {
    const dist = Math.hypot(tower.x - br.x, tower.z - br.z)
    const rel = bearingTo(br, tower.x, tower.z)
    // 前方 ±120° 且 6 m 内才可见（几何）；颜色可读需 4.5 m 内。
    const inFov = Math.abs(rel) <= Math.PI * 0.667
    const inRange = dist <= 6
    return { dist, rel, inFov, inRange }
  }

  function occluded(br, towerIndex) {
    const tw = match.towers[towerIndex]
    for (let i = 0; i < match.towers.length; i++) {
      if (i === towerIndex) continue
      const o = match.towers[i]
      const dA = Math.hypot(tw.x - br.x, tw.z - br.z)
      const dB = Math.hypot(o.x - br.x, o.z - br.z)
      if (dB >= dA) continue
      const a = bearingTo(br, tw.x, tw.z)
      const b = bearingTo(br, o.x, o.z)
      if (Math.abs(wrap(a - b)) < 0.35) return true
    }
    return false
  }

  function buildObservation() {
    const br = match[side].br
    const now = match.time
    const towers = match.towers.map((tw, id) => {
      const { dist, rel, inFov, inRange } = towerObserved(br, tw)
      const occ = occluded(br, id)
      const visible = inFov && inRange && !occ
      if (visible) seen.set(id, { layers: tw.parts.slice(), at_s: now })
      const last = seen.get(id)
      return {
        id, level: tw.level,
        bearing_rad: +(rel + jitter() * 0.05).toFixed(4),
        distance_m: +(dist + jitter() * 0.08).toFixed(3),
        observed_layers: visible ? tw.parts.slice() : (last ? last.layers : null),
        visible, occluded: occ,
        evidence_age_s: last ? +(now - last.at_s).toFixed(2) : Infinity
      }
    })

    const pad = { x: match[side].sign * 3.662, z: 1.3 }
    const padDist = Math.hypot(pad.x - br.x, pad.z - br.z)
    const padRel = bearingTo(br, pad.x, pad.z)
    const padVisible = Math.abs(padRel) <= Math.PI * 0.667 && padDist <= 6
    const buf = match[side].buffer
    const transferPad = {
      bearing_rad: +padRel.toFixed(4),
      distance_m: +padDist.toFixed(3),
      blocks: count(buf, 'block'), caps: count(buf, 'cap'),
      visible: padVisible,
      evidence_age_s: padVisible ? 0 : 2.0
    }

    const ballStatus = match.ballOwner ? 'placed'
      : br.cargo.includes('ball') ? 'held'
        : match.ballReady ? 'available' : 'unknown'
    const ballPos = match.ballOwner ? { x: 0, z: 0 } : { x: 0, z: -4.25 }
    const ballDist = Math.hypot(ballPos.x - br.x, ballPos.z - br.z)
    const ballRel = bearingTo(br, ballPos.x, ballPos.z)
    const ballVisible = (ballStatus === 'available' || ballStatus === 'placed') &&
      Math.abs(ballRel) <= Math.PI * 0.667 && ballDist <= 6
    const ball = {
      status: ballStatus,
      bearing_rad: +ballRel.toFixed(4),
      distance_m: +ballDist.toFixed(3),
      visible: ballVisible,
      evidence_age_s: ballVisible ? 0 : 2.0
    }

    const other = match[side === 'red' ? 'blue' : 'red'].br
    const oDist = Math.hypot(other.x - br.x, other.z - br.z)
    const oRel = bearingTo(br, other.x, other.z)
    const oVisible = Math.abs(oRel) <= Math.PI * 0.667 && oDist <= 5
    const opponent = oVisible ? {
      bearing_rad: +oRel.toFixed(4),
      distance_m: +oDist.toFixed(3),
      visible: true, evidence_age_s: 0
    } : null

    const cargo = br.cargo.map((c, i) => ({ object_type: c, slot_id: i, held: true }))
    const level = br.upper ? (Math.abs(br.x) <= 1.5 && Math.abs(br.z) <= 1.5 ? 2 : 1) : 0

    const obs = {
      schema: OBSERVATION_SCHEMA,
      episode_id: opts.episodeId || null,
      side,
      remaining_s: +Math.max(0, 180 - match.time).toFixed(2),
      received_at_s: +now.toFixed(2),
      ego: {
        pose: { x: +(br.x + jitter() * 0.05).toFixed(3), z: +(br.z + jitter() * 0.05).toFixed(3), yaw: +(br.yaw + jitter() * 0.05).toFixed(3), level },
        confidence: +(1 - noiseLevel * 0.2).toFixed(3),
        vx: +br.vx.toFixed(3), vz: +br.vz.toFixed(3), omega: +br.omega.toFixed(3),
        docked: br.docked, upper: br.upper, penalty_s: br.penalty
      },
      cargo,
      mechanism: {
        task: br.task ? { kind: br.task.kind } : null,
        progress: br.progress,
        gripper_open: br.task ? (br.progress < 0.9 ? 0.2 : 0.8) : 0.8,
        faults: []
      },
      towers,
      transfer_pad: transferPad,
      ball,
      opponent,
      static: {
        tower_layout: match.towers.map((tw, id) => ({ id, x: tw.x, z: tw.z, level: tw.level }))
      },
      history: history.slice(-8)
    }
    // 记录紧凑历史（不含未来信息）。
    history.push({ at_s: +now.toFixed(2), towers: towers.map(t => ({ id: t.id, observed_layers: t.observed_layers, evidence_age_s: t.evidence_age_s })) })
    if (history.length > 64) history.shift()
    return obs
  }

  function reset() {
    seen.clear()
    history.length = 0
  }

  return { buildObservation, reset, seen }
}

const count = (arr, v) => arr.filter(x => x === v).length
