// P05：持续运行整局的 Python 策略进程回归（超时、异常、版本、记忆、接管、A/A）。
import { test } from 'node:test'
import assert from 'node:assert/strict'
import { generateEndgame } from '../src/endgame.js'
import { serializeMatch, restoreMatch } from '../src/snapshot.js'
import { createPerception } from '../src/perception.js'
import { createBaseline } from '../src/strategy.js'
import { runCasePython, compareAlgorithmsAsync, normalizeAction } from '../src/benchmark_python.js'
import { PythonPolicyProcess } from '../src/python_policy.js'
import { runCase, compareAlgorithms } from '../src/benchmark.js'
import { STRATEGIES } from '../src/strategy.js'

const OBS = {
  schema: 'meic_sim.observation.v2', side: 'red', remaining_s: 25,
  ego: { docked: true }, cargo: [], towers: [], transfer_pad: { state: 'unknown', blocks: null, caps: null },
  ball: { status: 'unknown' }, opponent: null, history: []
}

function snapshotWithBlock() {
  for (let seed = 0; seed < 100; seed++) {
    const g = generateEndgame({ seed, remaining: 25, side: 'red', difficulty: 'hard', maxRetries: 12 })
    if (!g.match) continue
    if (!g.match.red.br.cargo.includes('block')) continue
    const snap = serializeMatch(g.match, { episodeId: 'py-' + seed })
    const obs = createPerception(restoreMatch(snap), 'red').buildObservation()
    if (createBaseline().decide(obs).intent !== 'wait') return { snap, seed }
  }
  throw new Error('找不到 baseline 首动作不是 wait 的母题')
}

test('JS 与 Python 在同一逻辑帧读取同一份观测，随机策略配对自比一致', async () => {
  const { snap } = snapshotWithBlock()
  const options = { runTo: snap.time_s + 4, seed: 7, timeoutMs: 2000 }
  STRATEGIES.test_wait = () => ({ reset() {}, decide() { return { intent: 'wait' } } })
  try {
    const js = runCase(snap, 'test_wait', options)
    const py = await runCasePython(snap, 'py:acceptance_wait', options)
    assert.ok(js.decisions.length > 1)
    assert.deepEqual(py.decisions.map(d => [d.time_s, d.obs_hash]), js.decisions.map(d => [d.time_s, d.obs_hash]))
  } finally {
    delete STRATEGIES.test_wait
  }
  const pair = compareAlgorithms([snap], 'random', 'random', { runs: 4, baseSeed: 2 })
  assert.ok(pair.rows.every(({ a, b }) => a.score_delta === b.score_delta))
  assert.deepEqual(pair.stats.wins, { a: 0, b: 0, draw: 4 })
})

test('只有一题且策略运行失败时不报告显著占优', async () => {
  const { snap } = snapshotWithBlock()
  const { stats } = await compareAlgorithmsAsync([snap], 'py:acceptance_error', 'baseline',
    { runTo: snap.time_s + 2, timeoutMs: 2000 })
  assert.equal(stats.n, 1)
  assert.equal(stats.ci95, null)
  assert.deepEqual(stats.failed_runs, { a: 1, b: 0 })
  assert.ok(!stats.conclusion.includes('显著占优'))
})

test('Python 策略进程 ready 带版本，且进程跨多次 decide 保持记忆', async () => {
  const p = new PythonPolicyProcess({ policy: 'acceptance_memory', timeoutMs: 1000 })
  const ready = await p.start()
  assert.match(String(ready.version), /acceptance_memory@[0-9a-f]{12}/)
  await p.reset({ side: 'red', remaining_s: 25 })
  const a1 = await p.decide(OBS)
  const a2 = await p.decide(OBS)
  const a3 = await p.decide(OBS)
  assert.equal(a1.action.intent, 'wait')
  assert.equal(a2.action.intent, 'load', '第二次 decide 必须记得第一次调用的历史')
  assert.equal(a3.action.intent, 'load')
  await p.close()
})

test('等待型 Python 策略真正接管整局（不是 JS 默认策略在跑）', async () => {
  const { snap } = snapshotWithBlock()
  const start = restoreMatch(snap).time
  const r = await runCasePython(snap, 'py:acceptance_wait', { side: 'red', runTo: start + 4, timeoutMs: 1000 })
  assert.ok(r.decisions_count >= 2, '整局中应有多个决策点')
  assert.equal(r.implementation, 'python_process')
  assert.equal(r.first_action.intent, 'wait')
  assert.ok(r.decisions.every(d => d.action.intent === 'wait'), '等待型策略不应出现 build/flip/load')
  assert.equal(r.policy_failures.length, 0)
  assert.ok(r.policy_version)
  // 同题 JS baseline 首动作不是 wait → 说明确实换了执行者
  const obs = createPerception(restoreMatch(snap), 'red').buildObservation()
  assert.notEqual(createBaseline().decide(obs).intent, 'wait')
})

test('超时被取消并计入失败分母，后续不沿用旧结果', async () => {
  const snap = serializeMatch(generateEndgame({ seed: 5, remaining: 25, side: 'red' }).match, { episodeId: 'slow' })
  const start = restoreMatch(snap).time
  const r = await runCasePython(snap, 'py:acceptance_timeout', { side: 'red', runTo: start + 1.5, timeoutMs: 100 })
  assert.ok(r.timeouts >= 1, JSON.stringify(r.policy_failures))
  assert.ok(r.policy_failures.some(f => f.code === 'policy_timeout'))
  assert.ok(r.decisions_count >= 1)
  assert.equal(r.first_action.intent, 'wait')
})

test('策略抛异常保留记录且不让整段评测崩溃', async () => {
  const snap = serializeMatch(generateEndgame({ seed: 6, remaining: 25, side: 'red' }).match, { episodeId: 'err' })
  const start = restoreMatch(snap).time
  const r = await runCasePython(snap, 'py:acceptance_error', { side: 'red', runTo: start + 1.5, timeoutMs: 1000 })
  assert.ok(r.policy_failures.some(f => f.code === 'policy_exception'), JSON.stringify(r.policy_failures))
  assert.equal(r.decisions_count >= 1, true)
  assert.equal(r.first_action.intent, 'wait')
})

test('版本不匹配启动失败', async () => {
  const p = new PythonPolicyProcess({ policy: 'acceptance_wait', expectedVersion: 'deadbeef', timeoutMs: 1000 })
  await assert.rejects(() => p.start(), /策略版本不匹配/)
  p.kill()
})

test('非法动作/非法目标在进入引擎前明确拒绝', () => {
  assert.equal(normalizeAction({ intent: 'build', towerId: 99 }, 10).ok, false)
  assert.equal(normalizeAction({ intent: 'nuke' }, 10).ok, false)
  assert.equal(normalizeAction({ intent: 'build', towerId: 3 }, 10).ok, true)
  assert.equal(normalizeAction({ intent: 'wait' }, 10).ok, true)
})

test('同算法 A/A 纯 Python 进程对照能产出配对行', async () => {
  const snap = serializeMatch(generateEndgame({ seed: 8, remaining: 25, side: 'red' }).match, { episodeId: 'aa' })
  const start = restoreMatch(snap).time
  const res = await compareAlgorithmsAsync([snap], 'py:acceptance_wait', 'py:acceptance_wait', {
    side: 'red', runTo: start + 3, timeoutMs: 1000
  })
  assert.equal(res.rows.length, 1)
  assert.equal(res.rows[0].a.first_action.intent, res.rows[0].b.first_action.intent)
  assert.equal(res.rows[0].a.policy_failures.length, 0)
})
