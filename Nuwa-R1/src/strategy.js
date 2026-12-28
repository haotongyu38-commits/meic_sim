// BR 自主决策算法接口与内置基线。
//
// 你的算法只需要实现：
//   { name, reset(context), decide(observation) -> action }
// 在 README 里标明应该改哪个文件、模型放哪里、如何运行一题。
//
// action 是高层意图，不包含轮速或位姿：
//   { intent: 'wait' | 'load' | 'build' | 'placeBall' | 'flip' | 'stop',
//     towerId?: number, confidence: 0..1, reason: string }
// 低层（路线、对准、能力校验、故障停车）仍由引擎负责。

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v))
const padKnown = p => p && p.blocks !== null && p.blocks !== undefined && p.caps !== null && p.caps !== undefined
const padHasMaterial = p => padKnown(p) && p.blocks + p.caps > 0

function act(intent, opts = {}) {
  return { intent, confidence: opts.confidence ?? 0.5, reason: opts.reason || intent, towerId: opts.towerId }
}

// —— 基线：时间感知的可解释启发式 ----------------------------------------
export function createBaseline() {
  let side = 'red'
  return {
    name: 'baseline',
    reset(ctx = {}) { side = ctx.side || 'red' },
    decide(obs) {
      const ego = obs.ego
      const cargo = obs.cargo.map(c => c.object_type)
      if (cargo.includes('ball')) return act('placeBall', { confidence: 0.95, reason: '持有五色石，前往中央基座安放' })

      const visible = obs.towers.filter(t => t.observed_layers !== null && t.visible)
      const needBlock = visible.filter(t => t.observed_layers.length < 2)
      const needCap = visible.filter(t => t.observed_layers.length === 2)
      const flippable = visible.filter(t => t.observed_layers.length === 3 &&
        t.observed_layers[2] !== side && (t.level === 2 || t.level === 1))

      const pad = obs.transfer_pad
      if (cargo.length === 0) {
        if (padHasMaterial(pad) && ego.docked) {
          return act('load', { confidence: 0.9, reason: '停靠交接区，加载物料' })
        }
        // 空载时若交接区有料，先回 dock 加载。
        if (padHasMaterial(pad)) {
          return act('load', { confidence: 0.7, reason: pad.visible ? '交接区有物料，返回加载' : '记忆中的交接区有物料（' + pad.evidence_age_s + 's前），返回复核' })
        }
        // 没有可搬运物料时，考虑翻塔。
        if (flippable.length && obs.remaining_s > 12) {
          const t = pickTower(flippable, side, 'flip', obs.remaining_s)
          return act('flip', { towerId: t.id, confidence: 0.6, reason: '翻对方塔顶以争分' })
        }
        return act('wait', { confidence: 0.5, reason: '无可用物料，等待交接' })
      }

      const kind = cargo[0]
      if (kind === 'block') {
        const candidates = needBlock
        if (candidates.length) {
          const t = pickTower(candidates, side, 'block', obs.remaining_s)
          return act('build', { towerId: t.id, confidence: 0.8, reason: '向可见且可建的塔放置大块' })
        }
        if (needCap.length === 0 && flippable.length && obs.remaining_s > 12) {
          const t = pickTower(flippable, side, 'flip', obs.remaining_s)
          return act('flip', { towerId: t.id, confidence: 0.5, reason: '无塔可建，改翻塔' })
        }
        return act('wait', { confidence: 0.4, reason: '手持大块但无可建目标，等待' })
      }
      if (kind === 'cap') {
        if (needCap.length) {
          const t = pickTower(needCap, side, 'cap', obs.remaining_s)
          return act('build', { towerId: t.id, confidence: 0.8, reason: '向只差塔顶的塔放置塔顶' })
        }
        if (obs.remaining_s <= 15) return act('stop', { confidence: 0.7, reason: '剩余时间不足且无塔顶目标，安全停车' })
        return act('wait', { confidence: 0.4, reason: '手持塔顶但无目标，等待' })
      }
      return act('wait', { confidence: 0.5, reason: '待命' })
    }
  }
}

// —— 贪心：只看即时得分，忽略距离 ----------------------------------------
export function createGreedy() {
  let side = 'red'
  return {
    name: 'greedy',
    reset(ctx = {}) { side = ctx.side || 'red' },
    decide(obs) {
      const cargo = obs.cargo.map(c => c.object_type)
      if (cargo.includes('ball')) return act('placeBall', { confidence: 0.95, reason: '贪心：安放五色石' })
      const visible = obs.towers.filter(t => t.observed_layers !== null && t.visible)
      const kind = cargo[0]
      if (kind === 'block') {
        const cands = visible.filter(t => t.observed_layers.length < 2)
        if (cands.length) {
          const best = cands.reduce((a, b) => (scoreBlock(a) >= scoreBlock(b) ? a : b))
          return act('build', { towerId: best.id, confidence: 0.7, reason: '贪心：选择即时得分最高的塔' })
        }
        const flips = visible.filter(t => t.observed_layers.length === 3 && t.observed_layers[2] !== side)
        if (flips.length) {
          const best = flips.reduce((a, b) => (a.level >= b.level ? a : b))
          return act('flip', { towerId: best.id, confidence: 0.6, reason: '贪心：翻塔争分' })
        }
      }
      if (kind === 'cap') {
        const cands = visible.filter(t => t.observed_layers.length === 2)
        if (cands.length) {
          const best = cands.reduce((a, b) => (a.level * 40 >= b.level * 40 ? a : b))
          return act('build', { towerId: best.id, confidence: 0.7, reason: '贪心：完成即时得分最高的塔' })
        }
      }
      if (cargo.length === 0 && padHasMaterial(obs.transfer_pad)) {
        return act('load', { confidence: 0.7, reason: '贪心：去加载物料' })
      }
      return act('wait', { confidence: 0.4, reason: '贪心：待命' })
    }
  }
}

// —— 随机策略（下界对照，仅用于统计，不是模型）---------------------------
export function createRandom(seed = 1) {
  let side = 'red', s = seed
  return {
    name: 'random',
    reset(ctx = {}) { side = ctx.side || 'red'; s = ctx.policy_seed ?? ctx.seed ?? seed },
    decide(obs) {
      s = (s * 1103515245 + 12345) >>> 0
      const cargo = obs.cargo.map(c => c.object_type)
      const visible = obs.towers.filter(t => t.visible && t.observed_layers !== null)
      if (cargo.includes('ball')) return act('placeBall', { reason: '随机：安放球' })
      const choices = []
      if (cargo.length === 0 && padHasMaterial(obs.transfer_pad)) choices.push(act('load'))
      const kind = cargo[0]
      if (kind === 'block') for (const t of visible.filter(t => t.observed_layers.length < 2)) choices.push(act('build', { towerId: t.id }))
      if (kind === 'cap') for (const t of visible.filter(t => t.observed_layers.length === 2)) choices.push(act('build', { towerId: t.id }))
      for (const t of visible.filter(t => t.observed_layers.length === 3 && t.observed_layers[2] !== side)) choices.push(act('flip', { towerId: t.id }))
      choices.push(act('wait'))
      return choices[s % choices.length]
    }
  }
}


// —— 收益优先的高层决策树（仅用 perception 的 visible/remembered/unknown） -----
// 设计参照 meic_livo：先看证据新鲜度/置信，再按“分数/时间/距离”比较动作价值；
// 不使用 match 真值、种子、未来帧。覆盖：持球/持块/持帽/空载、可见/记忆/未知塔、
// 翻塔、交接区有料/无料、时间紧迫、保护法则进度、L2 翻倍、公共塔。
export function createMaxProfit() {
  let side = 'red'
  return {
    name: 'maxprofit',
    reset(ctx = {}) { side = ctx.side || 'red' },
    decide(obs) {
      const cargo = (obs.cargo || []).map(c => c.object_type)
      const rem = Number(obs.remaining_s) || 0
      const towers = obs.towers || []
      const layout = obs.static?.tower_layout || []
      const xOf = id => { const t = layout.find(q => q.id === id); return t ? t.x : null }
      const layers = t => Array.isArray(t.observed_layers) ? t.observed_layers : null
      const ownFull = towers.filter(t => { const l = layers(t); return l && l.length === 3 && l[2] === side })
      const sharedFull = ownFull.filter(t => t.level === 2 || xOf(t.id) === 0)
      const protectedNow = ownFull.length >= 2 && sharedFull.length >= 1
      const ballUnplaced = obs.ball && obs.ball.status !== 'placed'
      const protectedBonus = () => (ballUnplaced ? 250 : 80)

      if (cargo.includes('ball')) return act('placeBall', { confidence: .99, reason: '收益树：持五色石 → 安放 (250)' })
      const kind = cargo[0] || null

      function eta(t, actionS) { return (Number(t.distance_m) || 0) / 0.9 + actionS }
      function freshPenalty(t) {
        if (t.visible) return 0
        // remembered: evidence_age_s is honest; stale evidence risks wrong layer
        return 5 + (Number(t.evidence_age_s) || 0) * 1.6
      }
      function protectionBonusAfterCap(t) {
        if (protectedNow) return 0
        const nf = ownFull.length + 1
        const ns = sharedFull.length + ((t.level === 2 || xOf(t.id) === 0) ? 1 : 0)
        if (nf >= 2 && ns >= 1) return protectedBonus()
        if (t.level === 2 || xOf(t.id) === 0) return 30
        return 0
      }
      function buildValue(t) {
        const l = layers(t); if (!l || l.length > 2) return -Infinity
        if (kind === 'block') {
          if (l.length >= 2) return -Infinity
          const gain = (l.length === 1 ? 20 : 10) * t.level
          // 接近成塔的中段更有价值；L2/公共塔对保护法则更重要
          let v = gain + (l.length === 1 ? 12 * t.level : 2 * t.level)
          if (t.level === 2 || xOf(t.id) === 0) v += 6
          return v
        }
        if (kind === 'cap') {
          if (l.length !== 2) return -Infinity
          let v = 40 * t.level + protectionBonusAfterCap(t)
          if (l[0] === side) v += 4
          if (l[1] === side) v += 6
          return v
        }
        return -Infinity
      }
      function flipValue(t) {
        const l = layers(t)
        if (!l || l.length !== 3 || l[2] === side) return -Infinity
        let v = 40 * t.level
        // flipping a top that blocks our own full tower/wins full + protection
        if (l[0] === side && l[1] === side) {
          const nf = ownFull.length + 1
          if (!protectedNow && nf >= 2 && (t.level === 2 || xOf(t.id) === 0 || sharedFull.length >= 1)) v += protectedBonus()
          else v += 10
        }
        v -= 4
        return v
      }
      function choose(cands) {
        let best = null, bestV = -Infinity
        for (const t of cands) {
          const v = buildValue(t) - freshPenalty(t) - (Number(t.distance_m) || 0) * (rem <= 18 ? 3.5 : 1.6)
          if (v > bestV) { bestV = v; best = t }
        }
        return best ? { t: best, v: bestV } : null
      }
      function chooseFlip(cands) {
        let best = null, bestV = -Infinity
        for (const t of cands) {
          const v = flipValue(t) - freshPenalty(t) - (Number(t.distance_m) || 0) * (rem <= 18 ? 3.0 : 1.2)
          if (v > bestV) { bestV = v; best = t }
        }
        return best ? { t: best, v: bestV } : null
      }
      const known = towers.filter(t => layers(t))
      const flips = chooseFlip(known)

      if (kind === 'block' || kind === 'cap') {
        const cands = known.filter(t => {
          const l = layers(t)
          return kind === 'block' ? l.length < 2 : l.length === 2
        })
        const pick = choose(cands)
        // A known build that finishes before time is always worth more than flipping.
        if (pick && eta(pick.t, .88) <= Math.max(0, rem - 0.5)) {
          const l = layers(pick.t)
          return act('build', { towerId: pick.t.id, confidence: clamp(.65 + Math.min(.25, pick.v / 200), 0, .99),
            reason: `收益树：${kind === 'cap' ? '补塔顶' : (l.length === 1 ? '放中段' : '放塔基')}，估值 ${pick.v.toFixed(1)}，d=${pick.t.distance_m}m` })
        }
        if (flips && eta(flips.t, 1.55) <= Math.max(0, rem - 0.5)) {
          return act('flip', { towerId: flips.t.id, confidence: .66, reason: `收益树：无合适建造目标 → 翻塔估值 ${flips.v.toFixed(1)}` })
        }
        // 手里有料但没有已知目标：回到交接区等待（不盲猜未知塔导致的物料不匹配）
        return act('wait', { confidence: .45, reason: '收益树：持料无已知合法目标 → 回交接区等待新观测' })
      }

      // 空载
      const pad = obs.transfer_pad
      const padKnown = pad && pad.state !== 'unknown' && pad.blocks !== null && pad.caps !== null && (pad.blocks + pad.caps) > 0
      if (padKnown) {
        const padValue = (pad.blocks || 0) * 8 + (pad.caps || 0) * 16 - (Number(pad.distance_m) || 0) * 1.2
        if (padValue > 0) return act('load', { confidence: .8, reason: `收益树：交接区有料 b=${pad.blocks} c=${pad.caps} → 先装载` })
      }
      if (flips) {
        return act('flip', { towerId: flips.t.id, confidence: .62, reason: `收益树：空载无料 → 翻塔估值 ${flips.v.toFixed(1)}` })
      }
      if (rem <= 2) return act('stop', { confidence: .8, reason: '收益树：时间不足，安全停车' })
      return act('wait', { confidence: .5, reason: '收益树：无已知可争取收益 → 等待' })
    }
  }
}

// —— 占位“MLP”（仅占位，固定噪声打散 tie，不是训练模型）------------------
export function createMlpPlaceholder(seed = 3) {
  const base = createBaseline()
  let s = seed
  return {
    name: 'mlp_placeholder',
    reset(ctx = {}) { base.reset(ctx); s = ctx.policy_seed ?? ctx.seed ?? seed },
    decide(obs) {
      const a = base.decide(obs)
      s = (s * 1664525 + 1013904223) >>> 0
      a.confidence = clamp(a.confidence + ((s % 100) - 50) / 1000, 0, 1)
      a.reason = '[占位 MLP] ' + a.reason
      return a
    }
  }
}

// —— 注册表 --------------------------------------------------------------
export const STRATEGIES = {
  baseline: createBaseline,
  greedy: createGreedy,
  random: createRandom,
  mlp_placeholder: createMlpPlaceholder,
  maxprofit: createMaxProfit
}

export function createStrategy(name, opts = {}) {
  const factory = STRATEGIES[name]
  if (!factory) throw new Error(`未知算法: ${name}，可用: ${Object.keys(STRATEGIES).join(', ')}`)
  return factory(opts.seed)
}

function scoreBlock(t) {
  // 塔基 10，中段 20；L2 翻倍。
  const base = t.observed_layers.length === 1 ? 20 : 10
  return base * t.level
}

function pickTower(candidates, side, kind, remaining) {
  const timeUrgent = remaining <= 12
  const s = t => {
    let score = 0
    if (kind === 'block') score = scoreBlock(t)
    else if (kind === 'cap') score = 40 * t.level
    else score = 40 * t.level
    // 距离代价：近塔优先，时间紧时权重更大。
    score -= t.distance_m * (timeUrgent ? 12 : 3)
    // 己方/公共优先（level 1 且 x==0 为公共；x 由 static 决定，这里按 level2 或公共处理）
    if (t.level === 2) score += 8
    return score
  }
  return candidates.reduce((a, b) => (s(a) >= s(b) ? a : b))
}
