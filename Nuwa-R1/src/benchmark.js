// 同一残局多算法对比 + 批量评测。
// 纯逻辑，不依赖浏览器或 Node 文件系统，GUI 与 CLI 共用。
// 每次运行都用同一份局面快照重建 Match，只把 BR 的高层决策换成指定算法。

import { restoreMatch, serializeMatch } from './snapshot.js'
import { advanceTo } from './endgame.js'
import { createStrategy } from './strategy.js'
import { createPerception, hashObservation, deepFreeze } from './perception.js'

const SIDES = ['red', 'blue']

export function makeBRController(match, side, strategyName, opts = {}) {
  const strategy = createStrategy(strategyName, { seed: opts.seed })
  const perception = createPerception(match, side, {
    noiseSeed: opts.noiseSeed, noiseLevel: opts.noiseLevel ?? 0,
    noiseFromS: opts.noiseFromS ?? null
  })
  strategy.reset({ side, remaining_s: Math.max(0, 180 - match.time), rules_profile: 'match', policy_seed: opts.seed })
  const record = []
  return {
    strategy, perception, record,
    reset(ctx) { strategy.reset(ctx); perception.reset() },
    decide() {
      const obs = perception.buildObservation()
      // 调用 decide 之前先算哈希；给策略一份深度冻结的副本，策略改不动历史或观测缓存。
      const hash = hashObservation(obs)
      const action = strategy.decide(deepFreeze(structuredClone(obs)))
      record.push({ time_s: +match.time.toFixed(2), action: { ...action }, obs_hash: hash })
      return action
    }
  }
}

export function runCase(snapshot, algo, opts = {}) {
  const side = opts.side || 'red'
  const m = restoreMatch(snapshot)
  const startTime = m.time
  const startScore = m[side].score
  const startFull = m[side].full
  const controller = makeBRController(m, side, algo, {
    seed: opts.seed, noiseSeed: opts.noiseSeed ?? snapshot.future_sensor_noise?.seed,
    noiseLevel: opts.noiseLevel ?? snapshot.future_sensor_noise?.level ?? 0,
    noiseFromS: snapshot.future_sensor_noise?.from_s ?? null
  })
  m.setBRController(side, controller)

  // 跑到终场（或到达指定剩余时间上限）。
  const limit = opts.runTo ?? 180
  advanceTo(m, limit, { step: 0.5 })
  if (opts.finish !== false && !m.over && limit >= 180) m.finish()

  const decisions = controller.record
  const first = decisions[0]?.action || null
  const firstTime = decisions[0]?.time_s ?? null
  const targetChanges = countTargetChanges(decisions)
  const finalScore = m[side].score
  const ballPoints = m[side].points.ball
  const fullTowers = m[side].full
  const violations = detectViolations(m, side)

  return {
    episode_id: snapshot.episode_id,
    parent_id: snapshot.parent_id || null,
    algo,
    side,
    started_at_s: +startTime.toFixed(2),
    remaining_at_start_s: +Math.max(0, 180 - startTime).toFixed(2),
    initial_score: startScore,
    final_score: finalScore,
    score_delta: finalScore - startScore,
    ball_points: ballPoints,
    full_towers: fullTowers,
    full_towers_delta: fullTowers - startFull,
    first_decision_time_s: firstTime,
    first_decision_latency_s: firstTime === null ? null : +(firstTime - startTime).toFixed(3),
    first_action: first,
    decisions_count: decisions.length,
    target_changes: targetChanges,
    violations,
    over: m.over,
    final_time_s: +m.time.toFixed(2),
    decisions
  }
}

export function countTargetChanges(decisions) {
  let changes = 0, last = null
  for (const d of decisions) {
    if ((d.action.intent === 'build' || d.action.intent === 'flip') && d.action.towerId !== undefined) {
      if (last !== null && last !== d.action.towerId) changes++
      last = d.action.towerId
    }
  }
  return changes
}

export function detectViolations(m, side) {
  const v = []
  const t = m[side]
  for (const r of [t.tr, t.br]) {
    if (Math.abs(r.x) > 5.6 || Math.abs(r.z) > 5.6) v.push(`${r.role} 越界`)
    const cap = r.role === 'TR' ? 3 : 2
    if (r.cargo.length > cap) v.push(`${r.role} 超载`)
    if (r.cargo.includes('ball') && r.cargo.length !== 1) v.push(`${r.role} 五色石未单独携带`)
  }
  return v
}

export function compareAlgorithms(cases, algoA, algoB, opts = {}) {
  const side = opts.side || 'red'
  const runs = opts.runs || 1
  const rows = []
  for (const snap of cases) {
    for (let r = 0; r < runs; r++) {
      const paired = { ...opts, side, seed: (opts.baseSeed ?? 0) + r }
      const a = runCase(snap, algoA, paired)
      const b = runCase(snap, algoB, paired)
      rows.push({ snapshot: snap, a, b })
    }
  }
  const stats = aggregate(rows, algoA, algoB)
  return { rows, stats, algoA, algoB, side }
}

export function aggregate(rows, algoA, algoB) {
  const n = rows.length
  let winA = 0, winB = 0, draw = 0, sameFirst = 0
  const deltas = []
  let sumA = 0, sumB = 0, violations = 0, failedA = 0, failedB = 0
  for (const { a, b } of rows) {
    const d = a.score_delta - b.score_delta
    deltas.push(d)
    sumA += a.score_delta
    sumB += b.score_delta
    if (d > 0) winA++
    else if (d < 0) winB++
    else draw++
    if (a.first_action?.intent === b.first_action?.intent && a.first_action?.towerId === b.first_action?.towerId) sameFirst++
    violations += a.violations.length + b.violations.length
    failedA += Number(Boolean(a.policy_failures?.length))
    failedB += Number(Boolean(b.policy_failures?.length))
  }
  const mean = n ? deltas.reduce((s, x) => s + x, 0) / n : null
  const variance = deltas.reduce((s, x) => s + (x - mean) ** 2, 0) / Math.max(1, n - 1)
  const sd = Math.sqrt(variance)
  const ci = n >= 2 ? sd / Math.sqrt(n) * 1.96 : null
  const conclusion = failedA || failedB ? '存在策略运行失败，分数仅作描述'
    : n < 2 ? '有效配对不足，无法比较'
    : mean > ci ? `${algoA} 显著占优` : mean < -ci ? `${algoB} 显著占优` : '差异不显著'
  return {
    n,
    mean_delta: mean === null ? null : +mean.toFixed(3),
    sd: +sd.toFixed(3),
    ci95: ci === null ? null : +ci.toFixed(3),
    wins: algoA === algoB ? { a: winA, b: winB, draw } : { [algoA]: winA, [algoB]: winB, draw },
    same_first_decision: sameFirst,
    same_first_rate: n ? +(sameFirst / n).toFixed(3) : null,
    mean_score_delta: algoA === algoB
      ? { a: n ? +(sumA / n).toFixed(3) : null, b: n ? +(sumB / n).toFixed(3) : null }
      : { [algoA]: n ? +(sumA / n).toFixed(3) : null, [algoB]: n ? +(sumB / n).toFixed(3) : null },
    violations,
    failed_runs: { a: failedA, b: failedB },
    conclusion
  }
}

// 生成一份可供离线评测使用的 observation 目录（对每个决策点保存观测）。
export function exportObservations(snapshot, algo, opts = {}) {
  const side = opts.side || 'red'
  const m = restoreMatch(snapshot)
  const controller = makeBRController(m, side, algo, { seed: opts.seed })
  m.setBRController(side, controller)
  advanceTo(m, opts.runTo ?? 180, { step: 0.5 })
  return controller.record.map((d, i) => ({
    index: i, time_s: d.time_s, obs_hash: d.obs_hash, action: d.action
  }))
}
