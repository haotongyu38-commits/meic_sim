// BR 可感知信息适配器（合成观测，非真实相机/雷达）。
//
// 观测必须区分三种状态：
//   visible    = 这一帧真的看到了（可以是空）
//   remembered = 以前看到过，仍在记忆有效期内（带 evidence_age_s）
//   unknown    = 从未看到或已过期；数值字段用 null，不能用 0 代替
//
// 真值（match）只在本模块内部用于“传感器看到什么”的模拟；输出不能携带
// 场景种子、文件名、裁判事件、未来帧、未观测库存或对手计划。
// 合成视觉的 ±120° 视场只作为带标签的调试模型，不是实际相机性能。

import { createRng, hashString } from './rng.js'

export const OBSERVATION_SCHEMA = 'meic_sim.observation.v2'
export const MEMORY_TTL_S = 10
export const FOV_HALF_RAD = Math.PI * 0.667
export const VISIBLE_RANGE_M = 6

// 允许出现在 observation 里的顶层键。构建器绝不输出其它键，测试会核对。
// 注意：episode_id 也不进入策略输入（题目身份只留在评测记录里）。
export const INPUT_WHITELIST = [
  'schema', 'side', 'remaining_s', 'received_at_s',
  'ego', 'cargo', 'mechanism', 'towers', 'transfer_pad', 'ball',
  'opponent', 'static', 'history'
]

export function hashObservation(obs) {
  return hashString(stableStringify(obs)).toString(16)
}

export function stableStringify(v) {
  if (v === null || typeof v !== 'object') return JSON.stringify(v)
  if (Array.isArray(v)) return '[' + v.map(stableStringify).join(',') + ']'
  const keys = Object.keys(v).sort()
  return '{' + keys.map(k => JSON.stringify(k) + ':' + stableStringify(v[k])).join(',') + '}'
}

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v))
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a))
const round = (v, n) => +v.toFixed(n)

// 车头朝向与 match.js 的 look() 完全一致：
//   look(r,p) = atan2(r.x-p.x, r.z-p.z) 是让车头正对 p 所需的 yaw。
// 所以从当前 yaw 到目标的相对方位 = wrap(look - yaw)。
// +x 东、 +z 南，yaw=0 朝北，yaw=-π/2 朝东。
export function bearingTo(br, x, z) {
  const heading = Math.atan2(br.x - x, br.z - z)
  return wrap(heading - br.yaw)
}

function inView(br, x, z, range = VISIBLE_RANGE_M) {
  const dist = Math.hypot(x - br.x, z - br.z)
  const rel = bearingTo(br, x, z)
  return { dist, rel, visible: Math.abs(rel) <= FOV_HALF_RAD && dist <= range }
}

export function createPerception(match, side = 'red', opts = {}) {
  const noiseSeed = opts.noiseSeed ?? 0
  const noiseLevel = opts.noiseLevel ?? 0 // 0 = 合成几何，无噪声
  const noiseFromS = opts.noiseFromS ?? null // 未来传感器噪声从这一逻辑时刻起生效
  const hasNoiseSeed = opts.noiseSeed !== undefined
  const rng = createRng(noiseSeed)
  const seen = new Map() // towerId -> { layers, at_s }
  const memory = { pad: null, ball: null, opponent: null }
  const history = []

  function jitter() {
    if (noiseLevel <= 0 || !hasNoiseSeed) return 0
    if (noiseFromS !== null && match.time < noiseFromS) return 0
    return (rng() - 0.5) * 2 * noiseLevel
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

  function rememberPad(now, blocks, caps) {
    memory.pad = { blocks, caps, at_s: now }
  }

  function padObservation(br, now) {
    // 交接区是静态场地位置，坐标本身可预知；库存必须看过才知道。
    const pad = { x: match[side].sign * 3.662, z: 1.3 }
    const view = inView(br, pad.x, pad.z)
    if (view.visible) {
      const buf = match[side].buffer
      const blocks = count(buf, 'block')
      const caps = count(buf, 'cap')
      rememberPad(now, blocks, caps)
      return {
        bearing_rad: round(view.rel, 4), distance_m: round(view.dist, 3),
        blocks, caps, visible: true, state: 'visible', evidence_age_s: 0
      }
    }
    const mem = memory.pad
    const age = mem ? now - mem.at_s : null
    if (mem && age >= 0 && age <= MEMORY_TTL_S) {
      return {
        bearing_rad: round(view.rel, 4), distance_m: round(view.dist, 3),
        blocks: mem.blocks, caps: mem.caps, visible: false,
        state: 'remembered', evidence_age_s: round(age, 2)
      }
    }
    return {
      bearing_rad: round(view.rel, 4), distance_m: round(view.dist, 3),
      blocks: null, caps: null, visible: false, state: 'unknown', evidence_age_s: null
    }
  }

  function towerObservation(br, tw, id, now) {
    const view = inView(br, tw.x, tw.z)
    const occ = occluded(br, id)
    const visible = view.visible && !occ
    if (visible) seen.set(id, { layers: tw.parts.slice(), at_s: now })
    const last = seen.get(id)
    const age = last ? now - last.at_s : null
    // 过期记忆同样要降级成 unknown，不能用旧层序继续当当前真值。
    const alive = last && age >= 0 && age <= MEMORY_TTL_S
    return {
      id, level: tw.level,
      bearing_rad: round(view.rel + jitter() * 0.05, 4),
      distance_m: round(view.dist + jitter() * 0.08, 3),
      observed_layers: visible ? tw.parts.slice() : (alive ? last.layers.slice() : null),
      visible, occluded: occ,
      state: visible ? 'visible' : (alive ? 'remembered' : 'unknown'),
      evidence_age_s: visible ? 0 : (alive ? round(age, 2) : null)
    }
  }

  function ballObservation(br, now) {
    const held = br.cargo.includes('ball')
    if (held) {
      return {
        status: 'held', body_position: null, visible: false, state: 'held',
        bearing_rad: null, distance_m: null, evidence_age_s: 0
      }
    }
    // 只有两个合法静态候选位置：初始球座与中央落座位。
    const home = { x: 0, z: -4.25 }, centre = { x: 0, z: 0 }
    const homeView = inView(br, home.x, home.z)
    const centreView = inView(br, centre.x, centre.z)
    let status = null, pos = null
    if (homeView.visible && match.ballReady && !match.ballOwner) { status = 'available'; pos = home }
    else if (centreView.visible && match.ballOwner) { status = 'placed'; pos = centre }
    if (status) {
      memory.ball = { status, pos: { ...pos }, at_s: now }
      return {
        status, body_position: { x: pos.x, z: pos.z }, visible: true, state: 'visible',
        bearing_rad: round(homeView.visible && pos === home ? homeView.rel : centreView.visible && pos === centre ? centreView.rel : 0, 4),
        distance_m: round(Math.hypot(pos.x - br.x, pos.z - br.z), 3), evidence_age_s: 0
      }
    }
    const mem = memory.ball
    const age = mem ? now - mem.at_s : null
    if (mem && age >= 0 && age <= MEMORY_TTL_S) {
      const v = inView(br, mem.pos.x, mem.pos.z)
      return {
        status: mem.status, body_position: { x: mem.pos.x, z: mem.pos.z }, visible: false,
        state: 'remembered', bearing_rad: round(v.rel, 4), distance_m: round(v.dist, 3),
        evidence_age_s: round(age, 2)
      }
    }
    return {
      status: 'unknown', body_position: null, visible: false, state: 'unknown',
      bearing_rad: null, distance_m: null, evidence_age_s: null
    }
  }

  function opponentObservation(br, now) {
    const other = match[side === 'red' ? 'blue' : 'red'].br
    const view = inView(br, other.x, other.z, 5)
    if (view.visible) {
      memory.opponent = { at_s: now, bearing_rad: round(view.rel, 4), distance_m: round(view.dist, 3) }
      return { bearing_rad: round(view.rel, 4), distance_m: round(view.dist, 3), visible: true, state: 'visible', evidence_age_s: 0 }
    }
    const mem = memory.opponent
    const age = mem ? now - mem.at_s : null
    if (mem && age >= 0 && age <= MEMORY_TTL_S) {
      return { bearing_rad: mem.bearing_rad, distance_m: mem.distance_m, visible: false, state: 'remembered', evidence_age_s: round(age, 2) }
    }
    return null
  }

  function buildObservation() {
    const br = match[side].br
    const now = match.time
    const towers = match.towers.map((tw, id) => towerObservation(br, tw, id, now))
    const transferPad = padObservation(br, now)
    const ball = ballObservation(br, now)
    const opponent = opponentObservation(br, now)

    const cargo = br.cargo.map((c, i) => ({ object_type: c, slot_id: i, held: true }))
    const level = br.upper ? (Math.abs(br.x) <= 1.5 && Math.abs(br.z) <= 1.5 ? 2 : 1) : 0

    const obs = {
      schema: OBSERVATION_SCHEMA,
      side,
      remaining_s: round(Math.max(0, 180 - match.time), 2),
      received_at_s: round(now, 2),
      ego: {
        pose: { x: round(br.x + jitter() * 0.05, 3), z: round(br.z + jitter() * 0.05, 3), yaw: round(br.yaw + jitter() * 0.05, 3), level },
        confidence: round(1 - noiseLevel * 0.2, 3),
        vx: round(br.vx, 3), vz: round(br.vz, 3), omega: round(br.omega, 3),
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
    // 记录紧凑历史（不含未来信息）。深拷贝快照，避免后续调用/消费者改写。
    history.push(structuredClone({
      at_s: round(now, 2),
      remaining_s: obs.remaining_s,
      towers: towers.map(t => ({ id: t.id, observed_layers: t.observed_layers, state: t.state, evidence_age_s: t.evidence_age_s })),
      transfer_pad: { state: transferPad.state, blocks: transferPad.blocks, caps: transferPad.caps },
      ball: { status: ball.status, state: ball.state }
    }))
    if (history.length > 64) history.shift()
    return obs
  }

  function reset() {
    seen.clear()
    memory.pad = memory.ball = memory.opponent = null
    history.length = 0
  }

  return { buildObservation, reset, seen, memory }
}

const count = (arr, v) => arr.filter(x => x === v).length

// 契约层工具：策略可以用它们安全地处理 unknown；不要在别处把 null 隐式转 0。
export function padCount(pad, kind) {
  if (!pad || pad[kind] === null || pad[kind] === undefined) return null
  return pad[kind]
}
export function padTotal(pad) {
  const b = padCount(pad, 'blocks'), c = padCount(pad, 'caps')
  return b === null || c === null ? null : b + c
}

export function deepFreeze(value) {
  if (value && typeof value === 'object' && !Object.isFrozen(value)) {
    Object.freeze(value)
    for (const key of Object.keys(value)) deepFreeze(value[key])
  }
  return value
}
