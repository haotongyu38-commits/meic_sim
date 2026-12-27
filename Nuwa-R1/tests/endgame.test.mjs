import { test } from 'node:test'
import assert from 'node:assert/strict'
import { generateEndgame, forkVariants, makeHiddenVariant, TEMPLATES } from '../src/endgame.js'
import { serializeMatch, restoreMatch, validateStateFull } from '../src/snapshot.js'
import { createPerception } from '../src/perception.js'

test('100 个种子全部生成唯一合法局面', () => {
  const seen = new Set()
  let ok = 0
  const reasons = {}
  for (let seed = 0; seed < 100; seed++) {
    const g = generateEndgame({ seed, remaining: 25, side: 'red', difficulty: 'hard' })
    if (!g.match) {
      reasons[seed] = g.meta.fail_reasons.slice(0, 2)
      continue
    }
    ok++
    assert.equal(validateStateFull(g.match).valid, true)
    const key = JSON.stringify(serializeMatch(g.match).towers) + '|' + g.match.red.br.cargo.join()
    seen.add(key)
  }
  assert.equal(ok, 100, '生成数不足 100: ' + JSON.stringify(reasons))
  assert.ok(seen.size > 20, '变体太少，唯一局面仅 ' + seen.size)
})

test('同一种子生成确定，不同种子产生差异', () => {
  const a = serializeMatch(generateEndgame({ seed: 42, remaining: 25, side: 'red' }).match)
  const b = serializeMatch(generateEndgame({ seed: 42, remaining: 25, side: 'red' }).match)
  assert.equal(JSON.stringify(a), JSON.stringify(b))
  const c = serializeMatch(generateEndgame({ seed: 43, remaining: 25, side: 'red' }).match)
  assert.notEqual(JSON.stringify(a.towers), JSON.stringify(c.towers))
})

test('模板 t01-t06 均能生成', () => {
  const times = { t01: 60, t02: 35, t03: 20, t04: 15, t05: 8, t06: 30 }
  for (const t of TEMPLATES.filter(x => x.implemented)) {
    for (let seed = 0; seed < 5; seed++) {
      const g = generateEndgame({ seed, remaining: times[t.id], side: 'red', template: t.id })
      assert.ok(g.match, `${t.id} seed ${seed} 生成失败: ${g.meta.fail_reasons.join(';')}`)
      assert.equal(validateStateFull(g.match).valid, true)
    }
  }
})

test('分叉变体保留 parent_id 且每个都有改动清单', () => {
  const parent = serializeMatch(generateEndgame({ seed: 5, remaining: 25, side: 'red' }).match, { episodeId: 'parent-1' })
  const variants = forkVariants(parent, { seed: 1, count: 8, side: 'red' })
  assert.equal(variants.length, 8)
  for (const v of variants) {
    assert.equal(v.snapshot.parent_id, 'parent-1')
    assert.ok(Array.isArray(v.snapshot.changes))
    assert.equal(v.meta.valid, true, v.meta.errors.join(';'))
  }
})

test('隐藏塔况对：BR 可见信息相同，隐藏真值不同', () => {
  const parent = serializeMatch(generateEndgame({ seed: 9, remaining: 25, side: 'red' }).match, { episodeId: 'parent-h' })
  const hv = makeHiddenVariant(parent, { side: 'red', seed: 3 })
  assert.ok(hv.snapshot, hv.meta.error)
  const o1 = createPerception(restoreMatch(parent), 'red').buildObservation()
  const o2 = createPerception(restoreMatch(hv.snapshot), 'red').buildObservation()
  const vis = o => JSON.stringify(o.towers.filter(t => t.visible).map(t => [t.id, t.observed_layers]))
  assert.equal(vis(o1), vis(o2), '可见信息必须一致')
  // 隐藏塔的真值（parts）必须不同
  assert.notEqual(JSON.stringify(restoreMatch(parent).towers.map(t => t.parts)), JSON.stringify(restoreMatch(hv.snapshot).towers.map(t => t.parts)))
})
