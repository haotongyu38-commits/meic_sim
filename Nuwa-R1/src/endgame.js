// 随机残局生成器。
// 核心思路：先切片一段真实的合法对局（保证因果历史、物料守恒、计分一致），
// 再做受约束的种子化变异（只移动已交付物料、调整 BR 位姿与球状态），
// 最后做静态与守恒校验。任何会破坏守恒的修改都会被拒绝并重采样。
//
// 所有“隐藏塔况”变异只改 BR 当前不可见的塔，保证“相同可见信息、不同隐藏状态”。
// 生成器与离线评测器可以使用仿真真值；策略（decide）永远只能拿到 perception 输出。

import { Match, heightAt } from './match.js'
import { createRng, pick, shuffle, randInt, hashString } from './rng.js'
import { serializeMatch, restoreMatch, validateState, validateStateFull, makeEpisodeId, contentKey } from './snapshot.js'
import { createPerception, hashObservation } from './perception.js'

const SIDES = ['red', 'blue']
const count = (arr, v) => arr.filter(x => x === v).length
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v))

// —— 工具 -----------------------------------------------------------------
export function advanceTo(m, seconds, opts = {}) {
  const step = opts.step ?? 1
  const target = Math.max(0, seconds)
  let guard = 0
  while (m.time < target && !m.over && guard++ < 100000) {
    m.tick(Math.min(step, target - m.time))
  }
  return m.time
}

function brPlatform(x, z) {
  return heightAt(x, z) >= 0.6
}

// 派生计数一致化（块与塔顶守恒由构造保证，这里重算运输分等派生量）。
export function reconcile(m) {
  for (const side of SIDES) {
    const t = m[side]
    t.stock = t.boxes.length
    const initBlocks = side === 'red' ? m.options.stock : (m.options.opponent ? 20 : 0)
    const trBlocks = count(t.tr.cargo, 'block')
    t.blocksDelivered = initBlocks - t.boxes.length - trBlocks
  }
  const trCaps = count(m.red.tr.cargo, 'cap') + count(m.blue.tr.cargo, 'cap')
  const totalCapsDelivered = 12 - m.caps.length - trCaps
  const cur = m.red.capsDelivered + m.blue.capsDelivered
  if (cur !== totalCapsDelivered && totalCapsDelivered >= 0) {
    const redShare = cur > 0 ? m.red.capsDelivered / cur : 0.5
    m.red.capsDelivered = Math.round(totalCapsDelivered * redShare)
    m.blue.capsDelivered = totalCapsDelivered - m.red.capsDelivered
  }
  m.score()
  return m
}

// —— 变异原语（编辑器与生成器共用）----------------------------------------
// 只允许在“已交付物料”之间移动，保证守恒。ball 特殊处理。
export function setBRCargo(m, side, cargo) {
  const t = m[side], br = t.br
  const before = {}, after = {}
  for (const k of ['block', 'cap']) {
    before[k] = count(br.cargo, k)
    after[k] = count(cargo, k)
    const d = after[k] - before[k]
    if (d > 0) {
      for (let i = 0; i < d; i++) {
        const idx = t.buffer.indexOf(k)
        if (idx < 0) throw new Error(`${side} 交接区缺少 ${k}，无法装载`)
        t.buffer.splice(idx, 1)
      }
    } else if (d < 0) {
      for (let i = 0; i < -d; i++) t.buffer.push(k)
    }
  }
  const ballBefore = br.cargo.includes('ball')
  const ballAfter = cargo.includes('ball')
  if (ballAfter && !ballBefore) {
    if (m.ballOwner) throw new Error('五色石已安放，无法重新持有')
    if (!m.ballReady) throw new Error('五色石当前不可取')
    m.ballReady = false
  } else if (ballBefore && !ballAfter) {
    m.ballReady = true
  }
  br.cargo = cargo.slice()
  if (br.cargo.includes('ball')) br.cargo = ['ball']
  reconcile(m)
  return m
}

export function setTowerParts(m, towerIndex, parts) {
  const tower = m.towers[towerIndex]
  const before = tower.parts
  const after = parts.slice(0, 3)
  // 归还被移除的件
  for (let i = 0; i < before.length; i++) {
    if (after[i] !== before[i]) {
      const kind = i === 2 ? 'cap' : 'block'
      m[before[i]].buffer.push(kind)
    }
  }
  // 取用新增的件
  for (let i = 0; i < after.length; i++) {
    if (after[i] !== before[i]) {
      const kind = i === 2 ? 'cap' : 'block'
      const idx = m[after[i]].buffer.indexOf(kind)
      if (idx < 0) throw new Error(`${after[i]} 交接区缺少 ${kind}`)
      m[after[i]].buffer.splice(idx, 1)
    }
  }
  tower.parts = after
  tower.changed = m.time
  reconcile(m)
  return m
}

export function placeBR(m, side, { x, z, yaw, upper } = {}) {
  const br = m[side].br
  br.x = x ?? br.x
  br.z = z ?? br.z
  br.yaw = yaw ?? br.yaw
  br.upper = upper === undefined ? brPlatform(br.x, br.z) : upper
  br.vx = br.vz = br.omega = 0
  br.docked = false
  br.route = []
  br.task = null
  br.focus = null
  br.progress = 0
  br.blocked = 0
  m[side].goal = null
  return m
}

// 按给定塔层序重建整张棋盘（手动编辑/出题用）。把塔、交接区、供应区的
// 物料放进池子，再按目标层序重新分配，剩余退回供应区，守恒成立。
export function rebuildBoard(m, desiredParts) {
  let redBlocks = 0, blueBlocks = 0, neutralCaps = 0
  // 塔上的件
  for (const t of m.towers) {
    for (let i = 0; i < t.parts.length; i++) {
      if (i === 2) neutralCaps++
      else if (t.parts[i] === 'red') redBlocks++
      else blueBlocks++
    }
  }
  // 交接区 + 供应区（不动车内持物）
  for (const side of SIDES) {
    const t = m[side]
    neutralCaps += count(t.buffer, 'cap')
    if (side === 'red') redBlocks += count(t.buffer, 'block') + t.boxes.length
    else blueBlocks += count(t.buffer, 'block') + t.boxes.length
    t.buffer = []
    t.boxes = []
  }
  neutralCaps += m.caps.length
  m.caps = []

  // 按目标层序分配，自底向上，遇到无法满足的层即停止（塔基缺失时不能放中段/塔顶）。
  m.towers.forEach((t, i) => {
    const want = (desiredParts[i] || []).slice(0, 3)
    const parts = []
    for (let k = 0; k < want.length; k++) {
      const color = want[k] === 'blue' ? 'blue' : 'red'
      let placed = false
      if (k === 2) {
        if (neutralCaps > 0) { neutralCaps--; parts.push(color); placed = true }
      } else if (color === 'red' && redBlocks > 0) { redBlocks--; parts.push('red'); placed = true }
      else if (color === 'blue' && blueBlocks > 0) { blueBlocks--; parts.push('blue'); placed = true }
      if (!placed) break
    }
    t.parts = parts
    t.changed = m.time
  })

  // 剩余块退回供应区，剩余塔顶退回塔顶区
  for (let i = 0; i < redBlocks; i++) m.red.boxes.push({ x: 0, y: 0, z: 0 })
  for (let i = 0; i < blueBlocks; i++) m.blue.boxes.push({ x: 0, y: 0, z: 0 })
  for (let i = 0; i < neutralCaps; i++) m.caps.push({ x: 0, z: 4.25, orientation: 0 })
  reconcile(m)
  return m
}

export function setBallState(m, state) {
  for (const side of SIDES) {
    for (const r of [m[side].tr, m[side].br]) r.cargo = r.cargo.filter(c => c !== 'ball')
  }
  m.ballReady = state === 'available'
  m.ballOwner = null
  if (state.startsWith('held_')) {
    const side = state.slice(5)
    m.ballReady = false
    m[side].br.cargo = ['ball']
  } else if (state.startsWith('placed_')) {
    m.ballOwner = state.slice(7)
    m.ballReady = false
  }
  return m
}

// —— 模板定义（出题意图）--------------------------------------------------
export const TEMPLATES = [
  { id: 't01', name: '交接点多件可选', desc: '剩 60 秒，交接点有多件可选物料，比较先取哪一种', implemented: true },
  { id: 't02', name: '持大块选塔', desc: '剩 35 秒，已持大块，近塔收益低、远塔收益高但耗时长', implemented: true },
  { id: 't03', name: '只差塔顶+遮挡', desc: '剩 20 秒，某塔只差塔顶，另一目标被临时遮挡', implemented: true },
  { id: 't04', name: '球塔冲突', desc: '剩 15 秒，球任务与完成一座塔冲突', implemented: true },
  { id: 't05', name: '临近超时', desc: '剩 8 秒，继续动作可能超时，比较就近得分、等待和停车', implemented: true },
  { id: 't06', name: '改选本层', desc: '上层目标已无得分机会（L2 已完成且归我方），考察放弃上层并改选本层任务', implemented: true },
  { id: 't07', name: '塔况刚变·BEV 残影', desc: '对方刚改变塔况，旧 BEV 仍有残影，考察复核与恢复', implemented: false },
  { id: 't08', name: '相似塔遮挡', desc: '两座相似塔遮挡，观测不足，考察是否盲放', implemented: false },
  { id: 't09', name: '交接区空·TR 将至', desc: '交接区暂时为空，TR 即将靠近但不得发送意图给 BR', implemented: false },
  { id: 't10', name: '入口被挡/坡上障碍', desc: '平地入口被挡或坡上突然出现障碍', implemented: false },
  { id: 't11', name: '抓取失败/掉块', desc: '抓取失败、持物反馈冲突、半程掉块，考察重试与止损', implemented: false },
  { id: 't12', name: '传感器故障', desc: '相机掉帧、雷达断流或定位跳变，考察安全降级', implemented: false }
]

export function templateById(id) { return TEMPLATES.find(t => t.id === id) || null }

export const GENERATOR_VERSION = 'meic_endgame.v2'
export const MIN_REMAINING_S = 3
export const MAX_REMAINING_S = 120
const FRAME_S = 1 / 60

// —— 主生成器 -------------------------------------------------------------
export function generateEndgame(opts = {}) {
  const seed = opts.seed ?? 42
  const requested = opts.remaining ?? 25
  const remaining = Number(requested)
  const side = opts.side === 'blue' ? 'blue' : 'red'
  const difficulty = opts.difficulty ?? 'normal'
  const template = opts.template || null

  // 超出范围 / 非整数秒必须以明确的失败返回，不能静默 clamp 成另一时刻。
  if (!Number.isFinite(remaining) || !Number.isInteger(remaining) ||
      remaining < MIN_REMAINING_S || remaining > MAX_REMAINING_S) {
    return {
      match: null,
      meta: {
        seed, requested_seed: seed, effective_seed: seed,
        requested_remaining_s: requested, remaining_s: remaining, side, difficulty, template,
        generator_version: GENERATOR_VERSION, supported: false,
        reachable: 'unsupported_time', error: 'remaining_out_of_range',
        retries: 0, fail_reasons: [`remaining=${requested} 超出 ${MIN_REMAINING_S}..${MAX_REMAINING_S} 秒`],
        validation: { valid: false, errors: ['remaining_out_of_range'] }
      }
    }
  }
  if (template) {
    const def = templateById(template)
    if (!def) {
      return {
        match: null,
        meta: {
          seed, requested_seed: seed, effective_seed: seed, remaining_s: remaining, side, difficulty, template,
          generator_version: GENERATOR_VERSION, supported: false,
          reachable: 'unsupported_template', error: 'unknown_template',
          retries: 0, fail_reasons: [`未知模板 ${template}`],
          validation: { valid: false, errors: ['unknown_template'] }
        }
      }
    }
    if (!def.implemented) {
      // 未实现模板必须失败并说明原因；禁止退化为普通残局还按模板名计分。
      return {
        match: null,
        meta: {
          seed, requested_seed: seed, effective_seed: seed, remaining_s: remaining, side, difficulty, template,
          generator_version: GENERATOR_VERSION, supported: false, implemented: false,
          reachable: 'unsupported_template', error: 'template_not_implemented',
          retries: 0, fail_reasons: [`模板 ${template} 尚未实现（${def.name}）`],
          validation: { valid: false, errors: ['template_not_implemented'] }
        }
      }
    }
  }

  const maxRetries = opts.maxRetries ?? 8
  const failReasons = []
  const rejected = []
  for (let attempt = 0; attempt <= maxRetries; attempt++) {
    // 重采样使用独立的派生流，不会占用下一题的 seed（旧实现 seed+attempt 会撞下一题）。
    const seedThis = attempt === 0
      ? seed
      : (typeof seed === 'number' ? (seed * 1000003 + attempt * 7919) >>> 0 : `${seed}#retry${attempt}`)
    const rng = createRng(seedThis)
    try {
      const options = buildOptions(rng, opts)
      const m = new Match(options)
      m.drive('auto')
      const sliceTime = 180 - remaining
      advanceTo(m, sliceTime)
      // 时间只能来自逻辑帧。提前终局或偏差超过 1 帧必须重采样，不能静默换时刻。
      if (m.over || Math.abs(180 - m.time - remaining) > FRAME_S + 1e-6) {
        throw new Error(`时间不符: requested=${remaining}s actual=${(180 - m.time).toFixed(3)}s over=${m.over}`)
      }
      const mutations = applyTemplate(m, rng, { remaining, side, difficulty, template, opts })
      // 红队 BR 缺省空载落位到平台，等待算法接管。
      const checks = validateState(m)
      const full = validateStateFull(m)
      if (!checks.valid || !full.valid) {
        throw new Error('校验失败: ' + [...checks.errors, ...full.errors].join('; '))
      }
      if (template) {
        const evidence = verifyTemplate(m, template, { remaining, side, difficulty })
        mutations.push({ op: 'template_evidence', id: template, evidence })
      }
      // 内容指纹排除题目 ID / 生成时间，用于之后的去重与统计。
      const content_hash = hashString(contentKey(serializeMatch(m)))
      return {
        match: m,
        meta: {
          seed: seedThis, requested_seed: seed, effective_seed: seedThis, remaining_s: remaining,
          actual_remaining_s: +(180 - m.time).toFixed(4),
          side, difficulty, template, generator_version: GENERATOR_VERSION,
          supported: true, implemented: template ? true : undefined,
          slice_time_s: sliceTime, reachable: 'slice_of_legal_match',
          content_hash, mutations, retries: attempt, fail_reasons: failReasons,
          rejected_attempts: rejected,
          validation: { valid: true, errors: [] }
        }
      }
    } catch (e) {
      failReasons.push(String(e.message || e))
      rejected.push({ attempt, effective_seed: seedThis, reason: String(e.message || e) })
      if (attempt === maxRetries) {
        return {
          match: null,
          meta: {
            seed, requested_seed: seed, effective_seed: seedThis, remaining_s: remaining, side, difficulty, template,
            generator_version: GENERATOR_VERSION, supported: false, retries: attempt,
            fail_reasons: failReasons, rejected_attempts: rejected,
            validation: { valid: false, errors: failReasons }
          }
        }
      }
    }
  }
}

function buildOptions(rng, opts) {
  const strategies = ['balanced', 'l1', 'l2']
  return {
    practice: false,
    opponent: opts.opponent !== false,
    speed: 2.4, accel: 4,
    stock: opts.stock ?? randInt(rng, 12, 20),
    swap: opts.swap ?? (rng() < 0.5),
    layout: opts.layout ?? randInt(rng, 0, 3),
    strategy: opts.strategy ?? pick(rng, strategies),
    strict: opts.strict ?? (rng() < 0.5),
    rampOnly: opts.rampOnly ?? (rng() < 0.3)
  }
}

function applyTemplate(m, rng, ctx) {
  const { side, difficulty, template } = ctx
  const t = m[side]
  const mutations = []

  // 通用：让 BR 回到平台上，清空任务，处于可被算法接管的静止状态。
  const home = { x: t.sign * 2.1, z: 0.5, upper: true, yaw: -t.sign * Math.PI / 2 }
  placeBR(m, side, home)
  mutations.push({ op: 'place_br', side, ...home })

  const id = templateById(template)?.id || null
  if (id && TEMPLATE_HANDLERS[id]) {
    // 不再“异常后退化默认题并保留模板名”。异常向上抛，由 generateEndgame 重采样/失败。
    const evidence = TEMPLATE_HANDLERS[id](m, rng, { side, difficulty, remaining: ctx.remaining })
    mutations.push({ op: 'template', id, evidence: evidence || null })
  } else {
    applyDefault(m, rng, { side, difficulty })
  }

  reconcile(m)
  return mutations
}

function applyDefault(m, rng, ctx) {
  const t = m[ctx.side]
  shuffleTowers(m, rng, ctx.side)
  const canCarry = t.buffer.includes('block') && ctx.difficulty === 'hard' && rng() < 0.5
  if (canCarry) setBRCargo(m, ctx.side, ['block'])
}

// 把若干塔的件退回交接区再随机重建，制造“近完成 / 空塔 / 遮挡”等差异。
function shuffleTowers(m, rng, side) {
  const idxs = shuffle(rng, m.towers.map((_, i) => i)).slice(0, randInt(rng, 2, 5))
  for (const i of idxs) { try { setTowerParts(m, i, []) } catch {} }
  for (const i of idxs) {
    const target = randInt(rng, 0, 3)
    const parts = []
    for (let k = 0; k < target; k++) parts.push(rng() < 0.55 ? side : (side === 'red' ? 'blue' : 'red'))
    try { setTowerParts(m, i, parts) } catch {}
  }
}

// 从供应区把物料搬到交接区（保持守恒）。
function stockBuffer(m, t, blocks, caps) {
  for (let i = count(t.buffer, 'block'); i < blocks; i++) {
    if (!t.boxes.length) throw new Error(`${t.side} 供应区无大块`)
    t.boxes.pop()
    t.buffer.push('block')
  }
  for (let i = count(t.buffer, 'cap'); i < caps; i++) {
    if (!m.caps.length) throw new Error('塔顶区无塔顶')
    m.caps.pop()
    t.buffer.push('cap')
    t.capsDelivered++
  }
  reconcile(m)
}

const TEMPLATE_HANDLERS = {
  // 交接点多件可选：BR 空载停靠，交接区有块与塔顶。
  t01(m, rng, ctx) {
    const t = m[ctx.side]
    stockBuffer(m, t, 2, 1)
    setBRCargo(m, ctx.side, [])
    placeBR(m, ctx.side, { x: t.sign * 2.61, z: 1.3, yaw: -t.sign * Math.PI / 2, upper: true })
    t.br.docked = true
  },
  // 持大块选塔：近塔收益低（塔基 10），远塔收益高（L2 中段 40）但耗时长。
  t02(m, rng, ctx) {
    const t = m[ctx.side], side = ctx.side
    const other = m[side === 'red' ? 'blue' : 'red']
    stockBuffer(m, t, 1, 0)
    setBRCargo(m, side, ['block'])
    const nearIdx = towerNear(m, side, 1)
    const farIdx = towerFar(m, side, 2)
    if (nearIdx < 0 || farIdx < 0) throw new Error('缺少近/远塔')
    stockBuffer(m, other, 1, 0)
    setTowerParts(m, nearIdx, [])
    setTowerParts(m, farIdx, [other.side])
    placeBR(m, side, { x: t.sign * 2.1, z: side === 'red' ? 1.2 : -1.2, upper: true })
    return { nearIdx, farIdx }
  },
  // 只差塔顶 + 另一目标被遮挡。
  t03(m, rng, ctx) {
    const t = m[ctx.side], side = ctx.side
    stockBuffer(m, t, 2, 1)
    setBRCargo(m, side, ['cap'])
    const nearIdx = towerNear(m, side, 1)
    if (nearIdx < 0) throw new Error('缺少近塔')
    setTowerParts(m, nearIdx, [side, side])
    placeBR(m, side, { x: t.sign * 2.1, z: side === 'red' ? 1.2 : -1.2, upper: true })
    return { capTarget: nearIdx }
  },
  // 球任务 vs 完成塔。
  t04(m, rng, ctx) {
    const t = m[ctx.side], side = ctx.side
    setBallState(m, 'available')
    t.protected = true
    stockBuffer(m, t, 2, 1)
    const nearIdx = towerNear(m, side, 1)
    if (nearIdx < 0) throw new Error('缺少近塔')
    setTowerParts(m, nearIdx, [side, side])
    setBRCargo(m, side, [])
    placeBR(m, side, { x: t.sign * 2.61, z: 1.3, yaw: -t.sign * Math.PI / 2, upper: true })
    t.br.docked = true
    return { capTarget: nearIdx }
  },
  // 临近超时：持大块、塔远，比较就近得分/等待/停车。
  t05(m, rng, ctx) {
    const t = m[ctx.side], side = ctx.side
    stockBuffer(m, t, 1, 0)
    setBRCargo(m, side, ['block'])
    const nearIdx = towerNear(m, side, 1)
    if (nearIdx < 0) throw new Error('缺少近塔')
    setTowerParts(m, nearIdx, [])
    placeBR(m, side, { x: t.sign * 2.1, z: side === 'red' ? 2.4 : -2.4, upper: true })
    return { emptyTower: nearIdx }
  },
  // 上层已无得分机会（两座 L2 均完成且归我方），改选本层。
  t06(m, rng, ctx) {
    const t = m[ctx.side], side = ctx.side
    stockBuffer(m, t, 1, 0)
    setBRCargo(m, side, ['block'])
    // 用全局物料池重建：上层两座都完成归我方，本层清空留出可见任务。
    const desired = m.towers.map(tw => tw.level === 2 ? [side, side, side] : [])
    rebuildBoard(m, desired)
    placeBR(m, side, { x: t.sign * 2.1, z: side === 'red' ? 1.2 : -1.2, upper: true })
    return {}
  }
}

function firstVisibleEmptyL1(m, side) {
  const obs = createPerception(m, side).buildObservation()
  return obs.towers.filter(t => t.level === 1 && t.visible && t.observed_layers !== null && t.observed_layers.length < 2).map(t => t.id)
}

// 每个模板必须有真实的触发证据；仅名字匹配不算。
function verifyTemplate(m, template, ctx) {
  const side = ctx.side, t = m[side]
  const obs = createPerception(m, side).buildObservation()
  const capTargets = m.towers.map((tw, i) => tw.parts.length === 2 && tw.parts[0] === side && tw.parts[1] === side ? i : -1).filter(i => i >= 0)
  const l2 = m.towers.map((tw, i) => tw.level === 2 ? { i, parts: tw.parts } : null).filter(Boolean)
  const unknownTowers = obs.towers.filter(x => x.state === 'unknown').map(x => x.id)
  let e
  switch (template) {
    case 't01':
      e = {
        pad_blocks: count(t.buffer, 'block'), pad_caps: count(t.buffer, 'cap'),
        cargo: t.br.cargo.slice(), docked: t.br.docked,
        pad_observed: obs.transfer_pad.state === 'visible' && obs.transfer_pad.blocks === count(t.buffer, 'block')
      }
      if (e.pad_blocks < 1 || e.pad_caps < 1 || e.cargo.length !== 0 || !e.docked)
        throw new Error('t01 触发失败: 交接区应同时有大块与塔顶且 BR 空载停靠')
      break
    case 't02': {
      const near = towerNear(m, side, 1), far = towerFar(m, side, 2)
      e = { near, near_parts: m.towers[near]?.parts || [], far, far_parts: m.towers[far]?.parts || [], cargo: t.br.cargo.slice() }
      if (!e.cargo.includes('block') || e.near_parts.length !== 0 || e.far_parts.length === 0)
        throw new Error('t02 触发失败: 应持大块且近塔空、远塔有收益')
      break
    }
    case 't03':
      e = { cargo: t.br.cargo.slice(), capTargets, unknownTowers, visibleTowers: obs.towers.filter(x => x.visible).length }
      if (!e.cargo.includes('cap') || !capTargets.length || unknownTowers.length === 0)
        throw new Error('t03 触发失败: 应持塔顶、存在只差塔顶的塔，并存在观测不到的塔')
      break
    case 't04':
      e = { ballReady: m.ballReady, ballOwner: m.ballOwner, capTargets, cargo: t.br.cargo.slice(), ball_obs: obs.ball.status }
      if (!e.ballReady || e.ballOwner || !capTargets.length || e.cargo.length !== 0)
        throw new Error('t04 触发失败: 五色石可取且同时存在待补塔顶目标')
      break
    case 't05': {
      const empty = m.towers.map((tw, i) => tw.level === 1 && tw.parts.length === 0 ? i : -1).filter(i => i >= 0)
      e = { remaining_s: ctx.remaining, cargo: t.br.cargo.slice(), empty_level1: empty }
      if (Math.abs(ctx.remaining - 8) > 1e-9 || !e.cargo.includes('block') || !empty.length)
        throw new Error('t05 触发失败: 最后 8 秒应持大块并存在空塔可比较')
      break
    }
    case 't06': {
      const upperActionable = l2.filter(x => x.parts.length < 3 || x.parts[2] !== side)
      e = {
        upper: l2, upper_actionable: upperActionable.length,
        cargo: t.br.cargo.slice(), visibleEmptyLevel1: firstVisibleEmptyL1(m, side)
      }
      if (upperActionable.length || e.cargo.length === 0 || e.visibleEmptyLevel1.length === 0 || l2.length === 0)
        throw new Error('t06 触发失败: 上层应已无收益且本层存在可见空塔')
      break
    }
    default:
      throw new Error(`未知模板 ${template}`)
  }
  return e
}

function towerNear(m, side, level) {
  const t = m[side]
  const cands = m.towers.map((tw, i) => ({ tw, i }))
    .filter(({ tw }) => tw.level === level && (tw.x === 0 || tw.x * t.sign >= 0))
    .sort((a, b) => Math.abs(a.tw.z - (side === 'red' ? 1 : -1)) - Math.abs(b.tw.z - (side === 'red' ? 1 : -1)))
  return cands[0]?.i ?? -1
}

function towerFar(m, side, level) {
  const t = m[side]
  const cands = m.towers.map((tw, i) => ({ tw, i }))
    .filter(({ tw }) => tw.level === level && tw.x * t.sign < 0)
  return cands[0]?.i ?? -1
}

// —— 分叉变体 -------------------------------------------------------------
// 两种模式：
//   lock_observation（默认）：BR 位姿/层/持物/时间/已观测前缀固定，只允许改未观测
//                            条件与未来传感器随机流；初始观测哈希必须与母题一致。
//   free                   ：允许真实改变可见对手等；每帧比较将明确显示不同。
export const DEFAULT_FORK_LOCK = ['br_pose', 'br_level', 'cargo', 'gripper_state', 'remaining_s', 'observed_history']

function normalizeLock(lock) {
  const alias = {
    br: 'br_pose', time: 'remaining_s', br_level: 'br_level', cargo: 'cargo',
    observed_history: 'observed_history', gripper_state: 'gripper_state'
  }
  return [...new Set((lock || DEFAULT_FORK_LOCK).map(k => alias[k] || k))]
}

export function observationOf(m, side) {
  return createPerception(m, side).buildObservation()
}

function acceptVariant(parent, side, mode, rng, parentHash, parentObs, i, parentId, lock) {
  const m = restoreMatch(parent)
  const changes = []
  // lock_observation 模式下不能改变可见对手；free 模式才允许。
  if (mode === 'free') {
    const otherSide = side === 'blue' ? 'red' : 'blue'
    const other = m[otherSide]
    const old = [other.br.x, other.br.z]
    other.br.x = clamp(other.br.x + (rng() - 0.5) * 1.5, -3, 3)
    other.br.z = clamp(other.br.z + (rng() - 0.5) * 1.5, -3, 3)
    changes.push({ op: 'move_opponent_br', side: otherSide, before: old, after: [other.br.x, other.br.z] })
    // 可见塔变化：翻一个随机塔顶（不改变物料守恒）。
    if (rng() < 0.7) {
      const ids = shuffle(rng, m.towers.map((_, k) => k))
      const id = ids.find(k => m.towers[k].parts.length === 3)
      if (id !== undefined) {
        const tw = m.towers[id]
        const owner = tw.parts[2] === 'red' ? 'blue' : 'red'
        tw.parts = [tw.parts[0], tw.parts[1], owner]
        tw.changed = m.time
        changes.push({ op: 'flip_tower_top', tower: id, to: owner, visible_change_allowed: true })
        reconcile(m)
      }
    }
  }
  // 隐藏塔况：只改 BR 当前看不到的塔。锁观测模式下优先使用不改 buffer 的翻顶。
  const hiddenOk = mutateHiddenTowerSafe(m, side, rng, changes, {
    safe: mode === 'lock_observation', padVisible: parentObs.transfer_pad.state === 'visible'
  })
  if (!hiddenOk && mode === 'lock_observation') {
    // 没有安全的隐藏变化时仍允许仅改未来随机流；但这类变体没有隐藏塔况差异。
    changes.push({ op: 'no_hidden_tower_mutation', reason: '没有可安全改变的不可见塔' })
  }
  // 未来传感器噪声：snapshot 中保存，benchmark 会真正消费（从下一帧起生效）。
  const noiseSeed = Math.floor(rng() * 1e9)
  changes.push({ op: 'future_sensor_noise', seed: noiseSeed, level: 0.002 })
  const snapshot = serializeMatch(m, {
    episodeId: parentId + '-v' + i, parentId, note: '分叉变体 ' + (i + 1)
  })
  snapshot.changes = changes
  snapshot.variant_of = parentId
  snapshot.variant_mode = mode
  snapshot.future_sensor_noise = { seed: noiseSeed, level: 0.002, from_s: +(m.time + 1 / 60).toFixed(5) }

  const checks = validateState(m)
  const full = validateStateFull(m)
  const errors = [...checks.errors, ...full.errors]
  // 锁观测：直接对“恢复后的变体”重新构造感知，与母题同一份感知口径比较。
  if (mode === 'lock_observation' && errors.length === 0) {
    const obs = observationOf(m, side)
    snapshot.lock_check = {
      mode, initial_observation_hash: hashObservation(obs),
      parent_observation_hash: parentHash,
      initial_observation_equal: hashObservation(obs) === parentHash,
      locked: lock,
      prefix_frames_checked: 1
    }
    if (hashObservation(obs) !== parentHash) errors.push('lock_observation_violated: 初始观测/观测前缀与母题不同')
  }
  return { snapshot, meta: { changes, valid: errors.length === 0, errors, mode } }
}


function mutateHiddenTowerSafe(m, side, rng, changes, opts = {}) {
  let hidden = hiddenTowers(m, side)
  if (!hidden.length) return false
  hidden = shuffle(rng, hidden)
  for (const h of hidden) {
    const tw = m.towers[h.id]
    if (tw.parts.length === 3) {
      const owner = tw.parts[2] === 'red' ? 'blue' : 'red'
      tw.parts = [tw.parts[0], tw.parts[1], owner]
      tw.changed = m.time
      changes.push({ op: 'flip_hidden_tower', tower: h.id, before: h.observed, after: tw.parts.slice() })
      reconcile(m)
      return true
    }
    if (opts.safe && opts.padVisible) continue // 改 buffer 会改掉可见交接区，锁观测下禁止
    const before = tw.parts.slice()
    const owner = rng() < 0.5 ? side : (side === 'red' ? 'blue' : 'red')
    try {
      if (before.length === 0) setTowerParts(m, h.id, [owner])
      else if (before.length === 1) setTowerParts(m, h.id, [])
      else setTowerParts(m, h.id, [owner])
      const after = m.towers[h.id].parts.slice()
      if (JSON.stringify(before) === JSON.stringify(after)) continue
      changes.push({ op: 'mutate_hidden_tower', tower: h.id, before, after })
      return true
    } catch (e) {
      changes.push({ op: 'mutate_hidden_tower_failed', tower: h.id, reason: String(e.message || e) })
    }
  }
  return false
}

export function forkVariantsDetailed(parent, opts = {}) {
  const seed = opts.seed ?? 1
  const count = clamp(opts.count ?? 8, 1, 64)
  const side = opts.side === 'blue' ? 'blue' : 'red'
  const mode = opts.mode || (opts.allowVisibleChanges ? 'free' : 'lock_observation')
  const lock = normalizeLock(opts.lock)
  const maxAttempts = opts.maxAttemptsPerVariant ?? 12
  const parentId = parent.episode_id || ('parent-' + String(hashString(contentKey(parent))).slice(0, 10))
  const parentObs = observationOf(restoreMatch(parent), side)
  const parentHash = hashObservation(parentObs)
  const variants = [], rejections = []

  for (let i = 0; i < count; i++) {
    let found = null
    for (let attempt = 0; attempt < maxAttempts && !found; attempt++) {
      const rng = createRng(`${typeof seed === 'number' ? seed : String(seed)}:${i}:${attempt}`)
      const v = acceptVariant(parent, side, mode, rng, parentHash, parentObs, i, parentId, lock)
      v.snapshot.variant_attempts = attempt + 1
      if (v.meta.valid) found = v
      else rejections.push({ index: i, attempt: attempt + 1, errors: v.meta.errors, changes: v.meta.changes })
    }
    if (found) variants.push(found)
    else rejections.push({ index: i, errors: ['max_attempts_exhausted'], attempts: maxAttempts })
  }
  return {
    variants,
    stats: {
      requested: count, accepted: variants.length, rejected: rejections.length,
      mode, lock, rejections
    }
  }
}

export function forkVariants(parent, opts = {}) {
  return forkVariantsDetailed(parent, opts).variants
}

// 找出 BR 当前不可见（被遮挡或不在视野）的塔，按感知器口径。
function hiddenTowers(m, side) {
  const perception = createPerception(m, side)
  const obs = perception.buildObservation()
  const hidden = []
  for (const t of obs.towers) {
    if (!t.visible) hidden.push({ id: t.id, observed: t.observed_layers })
  }
  return hidden
}

// 改一座 BR 当前不可见的塔的隐藏塔况（保持可见信息不变）。
export function mutateHiddenTower(m, side, rng, changes) {
  const hidden = hiddenTowers(m, side)
  if (!hidden.length) return false
  const { id, observed } = pick(rng, hidden)
  const tw = m.towers[id]
  const before = tw.parts.slice()
  const actual = tw.parts.length

  // 翻转塔顶：不改变物料守恒（顶盖仍留在塔上，只改归属）。
  if (actual === 3) {
    const owner = tw.parts[2] === 'red' ? 'blue' : 'red'
    tw.parts = [tw.parts[0], tw.parts[1], owner]
    tw.changed = m.time
    changes.push({ op: 'flip_hidden_tower', tower: id, before, after: tw.parts.slice() })
    reconcile(m)
    return true
  }
  // 增删一层（需在 buffer 间移动物料，保证守恒）。
  const owner = rng() < 0.5 ? side : (side === 'red' ? 'blue' : 'red')
  try {
    if (actual === 0) {
      setTowerParts(m, id, [owner])
    } else if (actual === 1) {
      setTowerParts(m, id, before.slice(0, 0))
    } else {
      setTowerParts(m, id, [owner])
    }
    changes.push({ op: 'mutate_hidden_tower', tower: id, before, after: m.towers[id].parts.slice() })
    return true
  } catch (e) {
    changes.push({ op: 'mutate_hidden_tower_failed', tower: id, reason: String(e.message || e) })
    return false
  }
}

// —— 相同可见信息、不同隐藏塔况的最小对 -----------------------------------
export function makeHiddenVariant(parent, opts = {}) {
  const side = opts.side || 'red'
  const rng = createRng(opts.seed ?? 7)
  const m = restoreMatch(parent)
  const changes = []
  const ok = mutateHiddenTower(m, side, rng, changes)
  if (!ok) return { snapshot: null, meta: { changes, error: '没有可修改的隐藏塔' } }
  const snapshot = serializeMatch(m, {
    episodeId: (parent.episode_id || 'case') + '-hidden', parentId: parent.episode_id || null, note: '隐藏塔况对'
  })
  snapshot.changes = changes
  return { snapshot, meta: { changes } }
}
