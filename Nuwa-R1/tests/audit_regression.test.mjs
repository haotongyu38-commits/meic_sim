// MEIC_SIM_FINAL.md 九个反例里 A1–A5 的自动回归（JS 逻辑层）。
// 这些测试在修复前分别失败；修复后必须同时通过，且断言不能放宽。
import { test } from 'node:test'
import assert from 'node:assert/strict'
import { Match } from '../src/match.js'
import { createPerception, bearingTo, hashObservation } from '../src/perception.js'
import { createBaseline, createGreedy } from '../src/strategy.js'
import {
  generateEndgame, forkVariants, forkVariantsDetailed, TEMPLATES
} from '../src/endgame.js'
import { serializeMatch, restoreMatch, contentKey } from '../src/snapshot.js'

const wrap = a => Math.atan2(Math.sin(a), Math.cos(a))

test('A1 看不见交接区时，库存变化不改变观测和首动作（JS 策略）', () => {
  const m = new Match()
  const b = m.red.br
  Object.assign(b, { x: 0, z: -2, yaw: 0, upper: true, cargo: [], docked: false })
  m.red.buffer = []
  const obs0 = createPerception(m, 'red').buildObservation()
  const act0 = createBaseline().decide(obs0).intent
  m.red.buffer = ['block']
  const obs1 = createPerception(m, 'red').buildObservation()
  const act1 = createBaseline().decide(obs1).intent

  assert.equal(obs0.transfer_pad.visible, false)
  assert.equal(obs0.transfer_pad.state, 'unknown')
  assert.equal(obs0.transfer_pad.blocks, null, '未观测库存必须是 null，不能是 0 或真实值')
  assert.deepEqual(obs0.transfer_pad, obs1.transfer_pad)
  assert.equal(hashObservation(obs0), hashObservation(obs1))
  assert.equal(act0, 'wait')
  assert.equal(act1, act0)
})

test('A1 目标进入视野后必须能更新（不是把信息永久遮蔽）', () => {
  const m = new Match()
  const b = m.red.br
  Object.assign(b, { x: -2.61, z: 1.3, yaw: Math.PI / 2, upper: true, cargo: [], docked: true })
  m.red.buffer = []
  const empty = createPerception(m, 'red').buildObservation()
  const actEmpty = createBaseline().decide(empty).intent
  m.red.buffer = ['block']
  const seen = createPerception(m, 'red').buildObservation()
  assert.equal(seen.transfer_pad.visible, true)
  assert.equal(seen.transfer_pad.state, 'visible')
  assert.equal(seen.transfer_pad.blocks, 1)
  assert.equal(createBaseline().decide(seen).intent, 'load')
  assert.notEqual(actEmpty, 'load', '空交接区不应返回 load')
})

test('A2 match.look 与 perception.bearingTo 是同一套 yaw 约定', () => {
  for (const yaw of [0, Math.PI / 2, -Math.PI / 2, Math.PI, -Math.PI + 1e-6, Math.PI - 1e-6,
    0.7, -0.7, 2.4, -2.4]) {
    const br = { x: 0.3, z: -0.4, yaw }
    // 已知前向向量：yaw=0 朝北(-z)，yaw=+π/2 朝西(-x)，yaw=-π/2 朝东(+x)。
    const fx = -Math.sin(yaw), fz = -Math.cos(yaw)
    for (const d of [0.6, 1.0, 2.5]) {
      const px = br.x + d * fx, pz = br.z + d * fz
      const matchHeading = Math.atan2(br.x - px, br.z - pz)
      assert.ok(Math.abs(wrap(bearingTo(br, px, pz))) < 1e-9, `正前方应为 0 (yaw=${yaw})`)
      assert.ok(Math.abs(wrap(bearingTo(br, px, pz) - (matchHeading - yaw))) < 1e-9)
    }
    // 斜向：右前方 45°（顺时针为负）与左前方 45°。
    for (const [off, sign] of [[Math.PI / 4, 1], [-Math.PI / 4, 1], [Math.PI * 0.75, 1], [-Math.PI * 0.75, 1]]) {
      // 用 match.look 的反函数构造目标：前向旋转 off（匹配 yaw 约定）。
      const tx = br.x + 1.2 * -Math.sin(yaw + off)
      const tz = br.z + 1.2 * -Math.cos(yaw + off)
      assert.ok(Math.abs(wrap(bearingTo(br, tx, tz) - wrap(off))) < 1e-9,
        `offset=${off} yaw=${yaw} rel=${bearingTo(br, tx, tz)} sign=${sign}`)
    }
  }
})

test('A2 朝东看正东塔：相对角为 0 且可见；红蓝镜像一致', () => {
  for (const side of ['red', 'blue']) {
    const m = new Match()
    const bx = side === 'red' ? -1 : 1
    const yaw = side === 'red' ? -Math.PI / 2 : Math.PI / 2
    Object.assign(m[side].br, { x: bx, z: 2.7, yaw, upper: true })
    const obs = createPerception(m, side).buildObservation()
    const t = obs.towers[1]
    assert.ok(Math.abs(t.bearing_rad) < 1e-6, `${side}: 正东目标 bearing=${t.bearing_rad}`)
    assert.equal(t.visible, true, `${side}: 正东目标应可见`)
  }
})

test('A2 转弯跨过 ±π 时相对角连续且取最小角', () => {
  for (const yaw of [Math.PI - 0.05, -Math.PI + 0.05, Math.PI, -Math.PI]) {
    const br = { x: 0, z: 0, yaw }
    // 目标略偏左：yaw+0.1 方向的点。
    const off = 0.1
    const px = 2 * -Math.sin(yaw + off), pz = 2 * -Math.cos(yaw + off)
    const rel = bearingTo(br, px, pz)
    assert.ok(Math.abs(wrap(rel - off)) < 1e-9, `yaw=${yaw} rel=${rel}`)
    assert.ok(Math.abs(rel) <= Math.PI)
  }
})

test('A3 剩余 3/5/8/10/15/25/60/120 秒都来自逻辑帧，误差 ≤ 1 帧', () => {
  for (const remaining of [3, 5, 8, 10, 15, 25, 60, 120]) {
    const g = generateEndgame({ seed: 42, remaining, side: 'red', difficulty: 'hard', maxRetries: 12 })
    assert.ok(g.match, `${remaining}s 生成失败: ${g.meta.fail_reasons}`)
    assert.equal(g.meta.remaining_s, remaining)
    assert.ok(Math.abs((180 - g.match.time) - remaining) <= 1 / 60 + 1e-6,
      `remaining=${remaining} actual=${180 - g.match.time}`)
    assert.ok(Math.abs(g.meta.actual_remaining_s - (180 - g.match.time)) < 1e-3)
    assert.equal(g.match.over, false)
  }
})

test('A3 超出范围请求明确拒绝，不静默改时间段', () => {
  for (const remaining of [0, 1, 2, 121, 180, -5, 8.5, NaN]) {
    const g = generateEndgame({ seed: 1, remaining, side: 'red' })
    assert.equal(g.match, null, `remaining=${remaining} 应拒绝`)
    assert.equal(g.meta.error, 'remaining_out_of_range')
    assert.equal(g.meta.reachable, 'unsupported_time')
    assert.equal(g.meta.validation.valid, false)
  }
})

test('A4 未实现模板明确失败，绝不能返回普通残局冒名', () => {
  for (const t of TEMPLATES.filter(x => !x.implemented)) {
    const g = generateEndgame({ seed: 42, template: t.id, remaining: 25 })
    assert.equal(g.match, null, `${t.id} 未实现却返回了局面`)
    assert.equal(g.meta.error, 'template_not_implemented')
    assert.equal(g.meta.reachable, 'unsupported_template')
    assert.equal(g.meta.implemented, false)
  }
  const unknown = generateEndgame({ seed: 42, template: 't99', remaining: 25 })
  assert.equal(unknown.match, null)
  assert.equal(unknown.meta.error, 'unknown_template')
})

test('A4 t01-t06 每个都有实际触发证据，并在元数据中可查', () => {
  const times = { t01: 60, t02: 35, t03: 20, t04: 15, t05: 8, t06: 30 }
  for (const t of TEMPLATES.filter(x => x.implemented)) {
    const g = generateEndgame({ seed: 3, template: t.id, remaining: times[t.id], difficulty: 'hard', maxRetries: 12 })
    assert.ok(g.match, `${t.id} 生成失败: ${g.meta.fail_reasons}`)
    const ev = g.meta.mutations.find(m => m.op === 'template_evidence')
    assert.ok(ev && ev.evidence, `${t.id} 缺少触发证据`)
    assert.ok(g.meta.mutations.some(m => m.op === 'template' && m.id === t.id && m.evidence !== undefined))
  }
})

test('A4 t05 的最后 8 秒不被其它时间替代；t05 非 8 秒须失败', () => {
  const ok = generateEndgame({ seed: 4, template: 't05', remaining: 8 })
  assert.ok(ok.match)
  assert.ok(Math.abs((180 - ok.match.time) - 8) <= 1 / 60 + 1e-6)
  const bad = generateEndgame({ seed: 4, template: 't05', remaining: 25, maxRetries: 1 })
  assert.equal(bad.match, null)
})

test('A5 默认分叉是锁观测：初始观测与锁定字段逐项相同', () => {
  const parent = serializeMatch(generateEndgame({ seed: 7, remaining: 25, side: 'red' }).match, { episodeId: 'fork-parent' })
  const parentObs = createPerception(restoreMatch(parent), 'red').buildObservation()
  const parentHash = hashObservation(parentObs)
  const detail = forkVariantsDetailed(parent, { seed: 1, count: 8, side: 'red' })
  assert.equal(detail.stats.requested, 8)
  assert.equal(detail.stats.mode, 'lock_observation')
  assert.equal(detail.stats.accepted, 8, JSON.stringify(detail.stats.rejections))
  for (const v of detail.variants) {
    const m = restoreMatch(v.snapshot)
    assert.equal(JSON.stringify(m.red.br.cargo), JSON.stringify(restoreMatch(parent).red.br.cargo))
    assert.equal(m.time, restoreMatch(parent).time)
    assert.equal(m.red.br.x, restoreMatch(parent).red.br.x)
    const obs = createPerception(m, 'red').buildObservation()
    assert.equal(hashObservation(obs), parentHash)
    assert.equal(v.snapshot.lock_check.initial_observation_equal, true)
    assert.equal(v.snapshot.lock_check.parent_observation_hash, parentHash)
  }
})

test('A5 母题 100 题×8 变体：接纳的锁观测变体初始观测全部一致', () => {
  let accepted = 0
  for (let seed = 0; seed < 100; seed++) {
    const g = generateEndgame({ seed, remaining: 25, side: 'red', difficulty: 'hard', maxRetries: 12 })
    assert.ok(g.match)
    const parent = serializeMatch(g.match, { episodeId: `p-${seed}` })
    const parentObs = createPerception(restoreMatch(parent), 'red').buildObservation()
    const parentHash = hashObservation(parentObs)
    for (const v of forkVariants(parent, { seed: 1, count: 8, side: 'red' })) {
      assert.equal(v.meta.valid, true, v.meta.errors.join(';'))
      const obs = createPerception(restoreMatch(v.snapshot), 'red').buildObservation()
      assert.equal(hashObservation(obs), parentHash, `seed ${seed} 变体观测变了`)
      accepted++
    }
  }
  assert.equal(accepted, 800)
})

test('A5 自由变化模式真的能改变可见观测（与锁观测模式分开）', () => {
  const parent = serializeMatch(generateEndgame({ seed: 9, remaining: 25, side: 'red' }).match, { episodeId: 'free-parent' })
  const parentHash = hashObservation(createPerception(restoreMatch(parent), 'red').buildObservation())
  const detail = forkVariantsDetailed(parent, { seed: 2, count: 8, side: 'red', mode: 'free' })
  assert.equal(detail.stats.mode, 'free')
  assert.ok(detail.stats.accepted > 0)
  let changed = 0
  for (const v of detail.variants) {
    const obs = createPerception(restoreMatch(v.snapshot), 'red').buildObservation()
    if (hashObservation(obs) !== parentHash) changed++
  }
  assert.ok(changed > 0, '自由模式应允许可见变化')
})

test('隐藏球/对手/未观测塔变化不改变观测与 JS 策略首动作', () => {
  // 把 BR 放在 (0,4) 朝南：交接区、初始球座、L2 塔都在背向半场，做“只改隐藏条件”的对照。
  const base0 = new Match()
  Object.assign(base0.red.br, { x: 0, z: 4, yaw: Math.PI, upper: false, cargo: [], docked: false })
  Object.assign(base0.blue.br, { x: 0, z: -4, yaw: Math.PI })
  const base = serializeMatch(base0, { episodeId: 'hidden' })
  const o0 = createPerception(restoreMatch(base), 'red').buildObservation()
  const a0 = createBaseline().decide(o0).intent
  assert.equal(o0.transfer_pad.state, 'unknown')
  assert.equal(o0.ball.visible, false)
  assert.equal(o0.opponent, null)

  const variants = []
  { const x = restoreMatch(base); x.ballReady = !x.ballReady; variants.push(['ball', x]) }
  { const x = restoreMatch(base); x.blue.br.x = -4.2; x.blue.br.z = -4.2; variants.push(['opponent', x]) }
  { const x = restoreMatch(base); x.ballOwner = 'red'; x.ballReady = false; variants.push(['ballPlaced', x]) }
  { const x = restoreMatch(base); x.towers[4].parts = ['red']; variants.push(['hiddenTower', x]) }
  for (const [name, x] of variants) {
    const o = createPerception(x, 'red').buildObservation()
    assert.equal(hashObservation(o), hashObservation(o0), `${name} 改变了不可见观测`)
    assert.equal(createBaseline().decide(o).intent, a0, `${name} 改变了首动作`)
  }
})

test('观测里不含 episode_id（题目身份不进入策略输入）', () => {
  const g = generateEndgame({ seed: 22, remaining: 25, side: 'red' })
  const snap = serializeMatch(g.match, { episodeId: 'secret-episode-id' })
  const obs = createPerception(restoreMatch(snap), 'red', {}).buildObservation()
  assert.ok(!('episode_id' in obs))
  assert.ok(!JSON.stringify(obs).includes('secret-episode-id'))
})

test('去重指纹排除题目 ID 与生成时间', () => {
  const g = generateEndgame({ seed: 23, remaining: 25, side: 'red' })
  const a = serializeMatch(g.match, { episodeId: 'a', createdAt: '2026-01-01T00:00:00Z' })
  const b = serializeMatch(g.match, { episodeId: 'b', createdAt: '2026-12-31T00:00:00Z' })
  assert.equal(contentKey(a), contentKey(b))
  const c = restoreMatch(a); c.towers[0].parts = ['red']
  const d = serializeMatch(c, { episodeId: 'c' })
  assert.notEqual(contentKey(a), contentKey(d))
})

test('贪心策略也遵守 unknown 语义（不能把 null 当 0）', () => {
  const m = new Match()
  Object.assign(m.red.br, { x: 0, z: -2, yaw: 0, upper: true, cargo: [] })
  m.red.buffer = ['block']
  const obs = createPerception(m, 'red').buildObservation()
  assert.equal(obs.transfer_pad.blocks, null)
  assert.equal(createGreedy().decide(obs).intent, 'wait')
})

test('A5 蓝方 100 题×8 变体锁观测同样全部一致', () => {
  let accepted = 0
  for (let seed = 0; seed < 100; seed++) {
    const g = generateEndgame({ seed, remaining: 25, side: 'blue', difficulty: 'hard', maxRetries: 12 })
    assert.ok(g.match, `blue seed ${seed} 生成失败`)
    const parent = serializeMatch(g.match, { episodeId: `blue-${seed}` })
    const parentHash = hashObservation(createPerception(restoreMatch(parent), 'blue').buildObservation())
    for (const v of forkVariants(parent, { seed: 1, count: 8, side: 'blue' })) {
      assert.equal(v.meta.valid, true, v.meta.errors.join(';'))
      const obs = createPerception(restoreMatch(v.snapshot), 'blue').buildObservation()
      assert.equal(hashObservation(obs), parentHash)
      accepted++
    }
  }
  assert.equal(accepted, 800)
})
