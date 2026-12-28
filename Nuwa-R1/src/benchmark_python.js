// P05：把持续运行的 Python 策略进程接进整局逻辑比赛（异步驱动）。
// 逻辑层仍是同一个 Match / snapshot；只是决策点由 await Python 进程给出。
import { restoreMatch } from './snapshot.js'
import { createPerception, hashObservation, deepFreeze } from './perception.js'
import { PythonPolicyProcess } from './python_policy.js'
import { runCase, aggregate, countTargetChanges, detectViolations } from './benchmark.js'

const INTENTS = new Set(['wait', 'load', 'build', 'placeBall', 'flip', 'stop'])

export function normalizeAction(action, towerCount) {
  if (!action || typeof action !== 'object') return { ok: false, reason: 'not_object' }
  if (!INTENTS.has(action.intent)) return { ok: false, reason: 'unknown_intent:' + action.intent }
  if (action.intent === 'build' || action.intent === 'flip') {
    if (!Number.isInteger(action.towerId) || action.towerId < 0 || action.towerId >= towerCount)
      return { ok: false, reason: 'invalid_tower_target:' + action.towerId }
  }
  return { ok: true }
}

export function atDecisionPoint(m, side) {
  const r = m[side].br
  if (m.over) return false
  if (r.penalty > 0) return false
  if (r.task) return false
  if (m.ballOwner && r.cargo.includes('ball')) return false
  if (r.blocked > 0) return false
  if (!r.upper) return false
  if (r.route.length) return false
  if (r.decideCooldown > 0) return false
  return true
}

function summarize(m, snapshot, algo, side, startTime, startScore, startFull, record) {
  const first = record[0]?.action || null
  return {
    episode_id: snapshot.episode_id,
    parent_id: snapshot.parent_id || null,
    algo,
    side,
    implementation: 'python_process',
    started_at_s: +startTime.toFixed(2),
    remaining_at_start_s: +Math.max(0, 180 - startTime).toFixed(2),
    initial_score: startScore,
    final_score: m[side].score,
    score_delta: m[side].score - startScore,
    ball_points: m[side].points.ball,
    full_towers: m[side].full,
    full_towers_delta: m[side].full - startFull,
    first_decision_time_s: record[0]?.time_s ?? null,
    first_decision_latency_s: record.length ? +(record[0].time_s - startTime).toFixed(3) : null,
    first_action: first,
    decisions_count: record.length,
    target_changes: countTargetChanges(record),
    violations: detectViolations(m, side),
    over: m.over,
    final_time_s: +m.time.toFixed(2),
    decisions: record,
  }
}

// 结果与同步 runCase 保持同样字段（除 python 专有字段），便于同一 CLI/网页对照。
export async function runCasePython(snapshot, algo, opts = {}) {
  const name = algo.startsWith('py:') ? algo.slice(3) : algo
  const side = opts.side || 'red'
  const m = restoreMatch(snapshot)
  const startTime = m.time
  const startScore = m[side].score
  const startFull = m[side].full
  const record = []
  const failures = []
  const timeoutMs = opts.timeoutMs ?? 500
  const policy = new PythonPolicyProcess({
    policy: name, side, policySeed: opts.seed ?? 0, timeoutMs,
    expectedVersion: opts.expectedVersion ?? null, python: opts.python,
  })
  let version = null
  let disabled = false
  let pendingAction = null
  let pendingRecord = null
  const perception = createPerception(m, side, {
    noiseSeed: opts.noiseSeed ?? snapshot.future_sensor_noise?.seed,
    noiseLevel: opts.noiseLevel ?? snapshot.future_sensor_noise?.level ?? 0,
    noiseFromS: opts.noiseFromS ?? snapshot.future_sensor_noise?.from_s ?? null
  })
  const controller = {
    decide() {
      if (!pendingRecord) {
        // 理论上不会发生：异步驱动器只在决策点补队列；保险返回 wait 并记录。
        pendingRecord = { time_s: +m.time.toFixed(2), action: { intent: 'wait', confidence: 0, reason: 'no queued action' }, obs_hash: hashObservation(perception.buildObservation()) }
      }
      record.push(pendingRecord)
      pendingRecord = null
      const a = pendingAction || { intent: 'wait', confidence: 0, reason: 'no action' }
      pendingAction = null
      return { ...a }
    }
  }
  m.setBRController(side, controller)
  const limit = opts.runTo ?? 180
  try {
    try {
      const ready = await policy.start()
      version = ready.version
      await policy.reset({ side, remaining_s: Math.max(0, 180 - m.time), rules_profile: 'match' })
    } catch (err) {
      disabled = true
      failures.push({ time_s: +m.time.toFixed(2), code: err.code || 'policy_start', message: err.message })
    }
    let guard = 0
    while (!m.over && m.time < limit - 1e-9 && guard++ < 200000) {
      await m.tickPolicyFrame(side, async () => {
        if (!atDecisionPoint(m, side)) return
        const obs = perception.buildObservation()
        const hash = hashObservation(obs)
        const t0 = Date.now()
        let action = { intent: 'wait', confidence: 0, reason: 'policy disabled' }
        let meta = {}
        if (!disabled) {
          try {
            const res = await policy.decide(deepFreeze(structuredClone(obs)))
            action = res.action
            meta = { inference_ms: res.inference_ms, inference_wall_ms: Date.now() - t0 }
          } catch (err) {
            failures.push({ time_s: +m.time.toFixed(2), code: err.code || 'policy_error', message: err.message })
            disabled = true
            action = { intent: 'wait', confidence: 0, reason: 'policy_failure:' + err.message }
            meta = { policy_error: err.message, inference_wall_ms: Date.now() - t0 }
          }
        }
        const v = normalizeAction(action, m.towers.length)
        if (!v.ok) {
          failures.push({ time_s: +m.time.toFixed(2), code: 'invalid_action', message: v.reason })
          meta = { ...meta, rejected_reason: v.reason }
          action = { intent: 'wait', confidence: 0, reason: 'rejected_invalid_action' }
        }
        pendingAction = action
        pendingRecord = { time_s: +m.time.toFixed(2), action: { ...action }, obs_hash: hash, input_hash_before_decide: true, ...meta }
      })
    }
    if (opts.finish !== false && !m.over && limit >= 180) m.finish()
  } finally {
    await policy.close()
  }
  const result = summarize(m, snapshot, algo, side, startTime, startScore, startFull, record)
  result.policy_version = version
  result.policy_failures = failures
  result.timeouts = failures.filter(f => f.code === 'policy_timeout').length
  result.invalid_actions = failures.filter(f => f.code === 'invalid_action').length
  return result
}

export async function compareAlgorithmsAsync(cases, algoA, algoB, opts = {}) {
  const side = opts.side || 'red'
  const runs = opts.runs || 1
  const rows = []
  for (const snap of cases) {
    for (let r = 0; r < runs; r++) {
      const paired = { ...opts, side, seed: (opts.baseSeed ?? 0) + r }
      const runA = algoA.startsWith('py:')
        ? await runCasePython(snap, algoA, paired)
        : runCase(snap, algoA, paired)
      const runB = algoB.startsWith('py:')
        ? await runCasePython(snap, algoB, paired)
        : runCase(snap, algoB, paired)
      rows.push({ snapshot: snap, a: runA, b: runB })
    }
  }
  return { rows, stats: aggregate(rows, algoA, algoB), algoA, algoB, side }
}

export { PythonPolicyProcess }
