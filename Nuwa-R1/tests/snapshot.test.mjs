import { test } from 'node:test'
import assert from 'node:assert/strict'
import { Match } from '../src/match.js'
import { serializeMatch, restoreMatch, validateState, validateStateFull, SNAPSHOT_FORMAT } from '../src/snapshot.js'
import { generateEndgame } from '../src/endgame.js'

test('序列化/恢复往返保持一致且可复现', () => {
  const g = generateEndgame({ seed: 42, remaining: 25, side: 'red' })
  assert.ok(g.match)
  const a = serializeMatch(g.match, { episodeId: 'ep-1' })
  const b = serializeMatch(g.match, { episodeId: 'ep-1' })
  assert.equal(a.format, SNAPSHOT_FORMAT)
  assert.equal(JSON.stringify(a), JSON.stringify(b), '同一状态序列化应确定')
  const m2 = restoreMatch(a)
  assert.equal(m2.time, g.match.time)
  assert.equal(m2.towers.length, 10)
  assert.equal(m2.caps.length, g.match.caps.length)
  assert.deepEqual(m2.red.br.cargo, g.match.red.br.cargo)
  assert.deepEqual(m2.red.tr.route, g.match.red.tr.route)
  assert.deepEqual(m2.ballOwner, g.match.ballOwner)
  // 恢复后继续推进不会破坏守恒
  const full = validateStateFull(m2)
  assert.equal(full.valid, true, full.errors.join(';'))
})

test('拒绝未知版本/格式', () => {
  assert.throws(() => restoreMatch({ format: 'unknown.v9' }), /不支持/)
})

test('校验能发现越界、超载与球非法携带', () => {
  const m = new Match()
  m.red.tr.x = 99
  const v = validateState(m)
  assert.equal(v.valid, false)
  assert.ok(v.errors.some(e => e.includes('边界')))
  m.red.tr.x = 0
  m.red.tr.cargo = ['block', 'block', 'block', 'block']
  assert.equal(validateState(m).valid, false)
  m.red.tr.cargo = ['ball', 'block']
  assert.equal(validateState(m).valid, false)
})

test('块与塔顶守恒在生成局面中成立', () => {
  for (const seed of [0, 1, 7, 42, 99]) {
    const g = generateEndgame({ seed, remaining: 20, side: 'red', difficulty: 'normal' })
    assert.ok(g.match, `seed ${seed} 生成失败`)
    const full = validateStateFull(g.match)
    assert.equal(full.valid, true, full.errors.join(';'))
    assert.equal(validateState(g.match).valid, true)
  }
})
