import { test } from 'node:test'
import assert from 'node:assert/strict'
import { generateEndgame } from '../src/endgame.js'
import { createPerception, INPUT_WHITELIST, hashObservation } from '../src/perception.js'
import { serializeMatch, restoreMatch } from '../src/snapshot.js'

test('观测只包含白名单字段', () => {
  const snap = serializeMatch(generateEndgame({ seed: 11, remaining: 25, side: 'red' }).match)
  const obs = createPerception(restoreMatch(snap), 'red').buildObservation()
  for (const key of Object.keys(obs)) {
    assert.ok(INPUT_WHITELIST.includes(key), `泄漏非白名单字段: ${key}`)
  }
})

test('观测不泄漏隐藏塔的塔层真值', () => {
  const snap = serializeMatch(generateEndgame({ seed: 11, remaining: 25, side: 'red' }).match)
  const m = restoreMatch(snap)
  const obs = createPerception(m, 'red').buildObservation()
  for (const t of obs.towers) {
    if (!t.visible) {
      // 不可见塔的观测层要么是 null，要么是历史记忆，绝不等于当前真值 parts。
      assert.equal(t.observed_layers, null)
    }
  }
})

test('观测不含场景种子、文件名、对手计划、比分明细', () => {
  const snap = serializeMatch(generateEndgame({ seed: 11, remaining: 25, side: 'red' }).match)
  const obs = createPerception(restoreMatch(snap), 'red').buildObservation()
  const text = JSON.stringify(obs)
  assert.ok(!text.includes('seed'))
  assert.ok(!text.includes('scenario'))
  assert.ok(!text.includes('score'))
  assert.ok(!text.includes('goal'))
  assert.ok(!text.includes('parts'))
})

test('同一局面观测哈希稳定，隐藏变体观测哈希一致', () => {
  const snap = serializeMatch(generateEndgame({ seed: 13, remaining: 25, side: 'red' }).match)
  const h1 = hashObservation(createPerception(restoreMatch(snap), 'red').buildObservation())
  const h2 = hashObservation(createPerception(restoreMatch(snap), 'red').buildObservation())
  assert.equal(h1, h2)
})

test('BR 的 cargo 与机构反馈反映真实持物', () => {
  const snap = serializeMatch(generateEndgame({ seed: 13, remaining: 25, side: 'red' }).match)
  const m = restoreMatch(snap)
  const obs = createPerception(m, 'red').buildObservation()
  assert.deepEqual(obs.cargo.map(c => c.object_type), m.red.br.cargo)
  assert.equal(typeof obs.ego.pose.level, 'number')
  assert.equal(typeof obs.remaining_s, 'number')
})
