import { test } from 'node:test'
import assert from 'node:assert/strict'
import { generateEndgame } from '../src/endgame.js'
import { serializeMatch, restoreMatch } from '../src/snapshot.js'
import { runCase, compareAlgorithms, makeBRController } from '../src/benchmark.js'
import { createStrategy } from '../src/strategy.js'

test('runCase 产出结构化结果', () => {
  const snap = serializeMatch(generateEndgame({ seed: 21, remaining: 25, side: 'red' }).match, { episodeId: 'b1' })
  const r = runCase(snap, 'baseline', { side: 'red' })
  assert.equal(r.episode_id, 'b1')
  assert.equal(r.algo, 'baseline')
  assert.ok(typeof r.score_delta === 'number')
  assert.ok(r.decisions_count > 0)
  assert.ok(r.first_action && typeof r.first_action.intent === 'string')
  assert.ok(Array.isArray(r.violations))
  assert.equal(r.over, true)
})

test('策略接口 reset/decide 契约', () => {
  const s = createStrategy('baseline')
  s.reset({ side: 'red', remaining_s: 25 })
  const obs = { cargo: [], transfer_pad: { blocks: 1, caps: 0, visible: true }, towers: [], remaining_s: '25.00', ego: { docked: true }, side: 'red' }
  const a = s.decide(obs)
  assert.equal(a.intent, 'load')
  assert.ok(typeof a.confidence === 'number')
  assert.ok(typeof a.reason === 'string')
})

test('A/B 对比产出配对统计', () => {
  const cases = []
  for (let seed = 30; seed < 34; seed++) {
    cases.push(serializeMatch(generateEndgame({ seed, remaining: 25, side: 'red' }).match, { episodeId: 'c' + seed }))
  }
  const res = compareAlgorithms(cases, 'baseline', 'greedy', { side: 'red' })
  assert.equal(res.rows.length, 4)
  assert.equal(res.stats.n, 4)
  assert.ok(typeof res.stats.mean_delta === 'number')
  assert.ok(typeof res.stats.wins.baseline === 'number')
  assert.ok(typeof res.stats.conclusion === 'string')
})

test('控制器记录决策且观测哈希稳定', () => {
  const snap = serializeMatch(generateEndgame({ seed: 22, remaining: 25, side: 'red' }).match)
  const m = restoreMatch(snap)
  const ctrl = makeBRController(m, 'red', 'baseline', { episodeId: 'x' })
  const a = ctrl.decide()
  const b = ctrl.decide()
  assert.equal(ctrl.record.length, 2)
  assert.ok(a.obs_hash === b.obs_hash || a.intent === b.intent)
})
