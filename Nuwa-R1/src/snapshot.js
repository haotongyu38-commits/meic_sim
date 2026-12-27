// 比赛状态保存与恢复。
// 序列化整个 Match 的仿真真值（供场景加载器、裁判、离线评测使用），
// 带版本号，可跨生成算法版本打开旧题。引用（focus / goal / task.focus）
// 显式编码，避免 JSON 循环引用和对象共享丢失。

import { Match } from './match.js'
import { createRng } from './rng.js'

export const SNAPSHOT_FORMAT = 'meic_sim.match.v1'

// 题目内容指纹：去重时排除题目身份、生成时间与分叉标注（同一局面换 ID 仍是同一题）。
export function contentKey(snapshot) {
  const copy = JSON.parse(JSON.stringify(snapshot))
  for (const k of ['episode_id', 'parent_id', 'created_at', 'note', 'changes', 'variant_of', 'variant_mode',
    'variant_attempts', 'lock_check', 'future_sensor_noise']) delete copy[k]
  return JSON.stringify(copy)
}
export const BALL = { x: 0, z: -4.25 }
export const CENTRE = { x: 0, z: 0 }

const SIDES = ['red', 'blue']
const ROLES = ['tr', 'br']

function point(x, z) { return { x, z } }
function clonePoint(p) { return point(p.x, p.z) }

// —— 引用编码 ----------------------------------------------------------
function encodeRef(m, v) {
  if (v === null || v === undefined) return null
  for (const side of SIDES) {
    const t = m[side]
    if (v === t.tr) return { r: 'robot', side, role: 'tr' }
    if (v === t.br) return { r: 'robot', side, role: 'br' }
  }
  if (v === BALL) return { r: 'ball' }
  if (v === CENTRE) return { r: 'centre' }
  const ti = m.towers.indexOf(v)
  if (ti >= 0) return { r: 'tower', i: ti }
  const ci = m.caps.indexOf(v)
  if (ci >= 0) return { r: 'cap', i: ci }
  for (const side of SIDES) {
    const bi = m[side].boxes.indexOf(v)
    if (bi >= 0) return { r: 'box', side, i: bi }
  }
  return { r: 'point', x: v.x, z: v.z }
}

function decodeRef(m, ref) {
  if (!ref) return null
  switch (ref.r) {
    case 'robot': return m[ref.side][ref.role]
    case 'ball': return BALL
    case 'centre': return CENTRE
    case 'tower': return m.towers[ref.i] || null
    case 'cap': return m.caps[ref.i] || null
    case 'box': return m[ref.side].boxes[ref.i] || null
    case 'point': return point(ref.x, ref.z)
    default: return null
  }
}

function encodeRobot(m, r) {
  return {
    x: r.x, z: r.z, role: r.role, yaw: r.yaw,
    vx: r.vx, vz: r.vz, omega: r.omega,
    cargo: r.cargo.slice(), action: r.action, penalty: r.penalty,
    progress: r.progress, focus: encodeRef(m, r.focus),
    task: r.task ? {
      kind: r.task.kind,
      item: r.task.item ? r.task.item.slice() : undefined,
      frames: r.task.frames, elapsed: r.task.elapsed,
      focus: encodeRef(m, r.task.focus || null)
    } : null,
    route: r.route.map(clonePoint), docked: r.docked, blocked: r.blocked,
    target: r.target, nav: r.nav, upper: r.upper
  }
}

function decodeRobot(m, data) {
  const r = {
    x: data.x, z: data.z, role: data.role, yaw: data.yaw,
    vx: data.vx, vz: data.vz, omega: data.omega,
    cargo: (data.cargo || []).slice(), action: data.action, penalty: data.penalty,
    progress: data.progress, focus: decodeRef(m, data.focus),
    task: null, route: (data.route || []).map(clonePoint), docked: data.docked,
    blocked: data.blocked, target: data.target, nav: data.nav, upper: data.upper
  }
  if (data.task) {
    r.task = {
      kind: data.task.kind,
      item: data.task.item ? data.task.item.slice() : undefined,
      frames: data.task.frames, elapsed: data.task.elapsed,
      focus: decodeRef(m, data.task.focus)
    }
  }
  return r
}

function encodeTeam(m, t) {
  return {
    side: t.side, sign: t.sign,
    spawn: clonePoint(t.spawn), brSpawn: clonePoint(t.brSpawn),
    boxes: t.boxes.map(b => ({ x: b.x, y: b.y, z: b.z })),
    buffer: t.buffer.slice(), rampOnly: t.rampOnly,
    tr: encodeRobot(m, t.tr), br: encodeRobot(m, t.br),
    score: t.score, points: { ...t.points }, protected: t.protected,
    full: t.full, retries: t.retries, capsDelivered: t.capsDelivered,
    blocksDelivered: t.blocksDelivered, flips: t.flips, nextFlip: t.nextFlip,
    l1Count: t.l1Count, l2Count: t.l2Count,
    goal: encodeRef(m, t.goal), strategy: t.strategy
  }
}

function decodeTeam(m, data) {
  const t = {
    side: data.side, sign: data.sign,
    spawn: clonePoint(data.spawn), brSpawn: clonePoint(data.brSpawn),
    boxes: (data.boxes || []).map(b => ({ x: b.x, y: b.y, z: b.z })),
    buffer: (data.buffer || []).slice(), rampOnly: data.rampOnly,
    tr: decodeRobot(m, data.tr), br: decodeRobot(m, data.br),
    score: data.score, points: { ...data.points }, protected: data.protected,
    full: data.full, retries: data.retries, capsDelivered: data.capsDelivered,
    blocksDelivered: data.blocksDelivered, flips: data.flips, nextFlip: data.nextFlip,
    l1Count: data.l1Count, l2Count: data.l2Count,
    goal: decodeRef(m, data.goal), strategy: data.strategy
  }
  return t
}

// —— 顶层序列化 ---------------------------------------------------------
export function serializeMatch(m, meta = {}) {
  const towers = m.towers.map(t => ({
    x: t.x, z: t.z, level: t.level, parts: t.parts.slice(),
    priority: t.priority, changed: t.changed
  }))
  const caps = m.caps.map(c => ({ x: c.x, z: c.z, orientation: c.orientation }))
  const data = {
    format: SNAPSHOT_FORMAT,
    episode_id: meta.episodeId || null,
    parent_id: meta.parentId || null,
    note: meta.note || null,
    created_at: meta.createdAt || null,
    options: { ...m.options },
    time_s: m.time, frames: m.frames, remainder: m.remainder,
    over: m.over, result: { ...m.result },
    ball: { ready: m.ballReady, owner: m.ballOwner, respawn: m.respawn },
    towers, caps,
    red: encodeTeam(m, m.red),
    blue: encodeTeam(m, m.blue),
    events: m.events.map(e => ({ side: e.side, text: e.text, time: e.time }))
  }
  return data
}

export function restoreMatch(data) {
  if (!data || data.format !== SNAPSHOT_FORMAT) {
    throw new Error('不支持的局面格式或版本：' + (data && data.format))
  }
  const m = new Match(data.options || {})
  // 重建 towers / caps（引用被 encodeRef/decodeRef 使用）
  m.towers = data.towers.map(t => ({
    x: t.x, z: t.z, level: t.level, parts: t.parts.slice(),
    priority: t.priority, changed: t.changed
  }))
  m.caps = data.caps.map(c => ({ x: c.x, z: c.z, orientation: c.orientation }))
  m.red = decodeTeam(m, data.red)
  m.blue = decodeTeam(m, data.blue)
  m.time = data.time_s
  m.frames = data.frames
  m.remainder = data.remainder
  m.over = data.over
  m.result = { ...data.result }
  m.ballReady = data.ball.ready
  m.ballOwner = data.ball.owner
  m.respawn = data.ball.respawn
  m.events = (data.events || []).map(e => ({ side: e.side, text: e.text, time: e.time }))
  return m
}

// —— 校验 --------------------------------------------------------------
export function validateState(m, opts = {}) {
  const errors = []
  const warn = []
  const push = (ok, msg) => { if (!ok) errors.push(msg) }

  const inField = r => Math.abs(r.x) <= 5.6 && Math.abs(r.z) <= 5.6
  for (const side of SIDES) {
    const t = m[side]
    for (const r of [t.tr, t.br]) {
      if (!inField(r)) push(false, `${side}.${r.role} 超出场地边界 (${r.x.toFixed(2)}, ${r.z.toFixed(2)})`)
      if (r.cargo.length > (r.role === 'TR' ? 3 : 2)) push(false, `${side}.${r.role} 超载 ${r.cargo.length}`)
      if (r.cargo.includes('ball') && r.cargo.length !== 1) push(false, `${side}.${r.role} 五色石未单独携带`)
      if (!Number.isFinite(r.x + r.z + r.yaw + r.vx + r.vz + r.omega)) push(false, `${side}.${r.role} 状态含非有限值`)
    }
    if (t.stock !== undefined && t.boxes.length !== t.stock && side === 'red') {
      // stock 是红队备料实时计数；序列化后用 boxes 长度即可。
      t.stock = t.boxes.length
    }
  }

  // 塔层序与朝向
  for (const t of m.towers) {
    if (t.parts.length > 3) errors.push(`塔(${t.x},${t.z}) 超过 3 层`)
    if (t.parts.length >= 3 && t.parts[2] !== 'red' && t.parts[2] !== 'blue') {
      errors.push(`塔(${t.x},${t.z}) 塔顶颜色非法`)
    }
    for (const p of t.parts) if (p !== 'red' && p !== 'blue') errors.push(`塔(${t.x},${t.z}) 层颜色非法: ${p}`)
  }

  // 五色石唯一性
  const ballHolders = SIDES.flatMap(s => [m[s].tr, m[s].br].filter(r => r.cargo.includes('ball')))
  if (ballHolders.length > 1) errors.push('五色石被多方同时持有')
  if (m.ballOwner && ballHolders.length) errors.push('五色石已安放但仍被持有')

  return { valid: errors.length === 0, errors, warnings: warn }
}

export function validateStateFull(m) {
  // 更强的一致性校验：块与塔顶总量守恒。
  const errors = []
  let blocks = 0
  let caps = 0
  for (const side of SIDES) {
    const t = m[side]
    blocks += t.boxes.length
    for (const r of [t.tr, t.br]) {
      blocks += r.cargo.filter(c => c === 'block').length
      caps += r.cargo.filter(c => c === 'cap').length
    }
    blocks += t.buffer.filter(c => c === 'block').length
    caps += t.buffer.filter(c => c === 'cap').length
  }
  caps += m.caps.length
  for (const t of m.towers) {
    // 塔顶与塔基/中段在 parts 里用颜色表示，类型由层序决定。
    blocks += Math.min(t.parts.length, 2)
    caps += t.parts.length >= 3 ? 1 : 0
  }
  const initialBlocks = (m.options.stock || 0) + (m.options.opponent ? 20 : 0)
  const initialCaps = 12
  if (blocks !== initialBlocks) errors.push(`块守恒失败：${blocks}/${initialBlocks}`)
  if (caps !== initialCaps) errors.push(`塔顶守恒失败：${caps}/${initialCaps}`)
  return { valid: errors.length === 0, errors }
}

// —— 生成唯一的 episode id ----------------------------------------------
export function makeEpisodeId(prefix = 'case') {
  const rng = createRng(Date.now() + Math.floor(Math.random() * 1e9))
  const stamp = new Date().toISOString().replace(/[-:.TZ]/g, '').slice(0, 14)
  const rand = Math.floor(rng() * 0xffffffff).toString(16).padStart(8, '0')
  return `${prefix}-${stamp}-${rand}`
}
