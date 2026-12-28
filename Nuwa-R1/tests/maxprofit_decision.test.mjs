// 收益优先决策树：广覆盖分支 + camera-observation 输入 + 随机残局收益评测
import { test } from 'node:test'
import assert from 'node:assert/strict'
import { createStrategy } from '../src/strategy.js'
import { generateEndgame } from '../src/endgame.js'
import { serializeMatch } from '../src/snapshot.js'
import { runCase } from '../src/benchmark.js'

const VALID = new Set(['wait', 'load', 'build', 'flip', 'placeBall', 'stop'])
function T(id, level, x, z, layers, opts = {}) {
  return { id, level, bearing_rad: 0, distance_m: opts.dist ?? 2, observed_layers: layers,
    visible: opts.visible ?? true, occluded: false, state: opts.state ?? (layers ? (opts.visible===false?'remembered':'visible') : 'unknown'),
    evidence_age_s: opts.age ?? 0 }
}
function O(over = {}) {
  return {
    schema: 'meic_sim.observation.v2', side: 'red', remaining_s: 25,
    ego: { pose: { x: -4.35, z: -5.15, yaw: 0, level: 0 }, docked: true, upper: false, penalty_s: 0 },
    cargo: [], mechanism: { task: null, progress: 0, gripper_open: 0.8, faults: [] },
    towers: [], transfer_pad: { blocks: 0, caps: 0, visible: true, state: 'visible', bearing_rad: 0, distance_m: 1, evidence_age_s: 0 },
    ball: { status: 'unknown', body_position: null, visible: false, state: 'unknown', bearing_rad: null, distance_m: null, evidence_age_s: null },
    opponent: null, static: { tower_layout: [] }, history: [], ...over
  }
}
function decide(obs) {
  const s = createStrategy('maxprofit')
  s.reset({ side: obs.side || 'red', remaining_s: obs.remaining_s })
  const a = s.decide(obs)
  assert.ok(VALID.has(a.intent), JSON.stringify(a))
  assert.ok(a.confidence >= 0 && a.confidence <= 1)
  assert.equal(typeof a.reason, 'string')
  return a
}

test('maxprofit 覆盖所有高层意图：placeBall / build / flip / load / wait / stop', () => {
  const ball = decide(O({ cargo: [{ object_type: 'ball' }] }))
  assert.equal(ball.intent, 'placeBall')
  const build = decide(O({ cargo: [{ object_type: 'block' }], towers: [T(0, 1, 2.7, 2.7, [])] }))
  assert.equal(build.intent, 'build')
  const flip = decide(O({ towers: [T(0, 1, 2.7, 2.7, ['blue', 'blue', 'blue'])] }))
  assert.equal(flip.intent, 'flip')
  const load = decide(O({ transfer_pad: { blocks: 2, caps: 1, visible: true, state: 'visible', distance_m: 1.2, evidence_age_s: 0 } }))
  assert.equal(load.intent, 'load')
  const wait = decide(O({ remaining_s: 20 }))
  assert.equal(wait.intent, 'wait')
  const stop = decide(O({ remaining_s: 1 }))
  assert.equal(stop.intent, 'stop')
})

test('持帽优先补已知 2 层塔；持块优先中段/L2；未知塔不盲猜', () => {
  const cap = decide(O({ cargo: [{ object_type: 'cap' }], towers: [T(0, 1, 2.7, 2.7, ['blue', 'red'])], static: { tower_layout: [{ id: 0, x: 2.7, z: 2.7, level: 1 }] } }))
  assert.equal(cap.intent, 'build'); assert.equal(cap.towerId, 0)
  const block = decide(O({ cargo: [{ object_type: 'block' }], towers: [
    T(0, 1, 2.7, 2.7, [], { dist: 1.2 }), T(1, 1, 0, 2.7, ['blue'], { dist: 1.5 })],
    static: { tower_layout: [{ id: 0, x: 2.7, z: 2.7, level: 1 }, { id: 1, x: 0, z: 2.7, level: 1 }] } }))
  assert.equal(block.intent, 'build'); assert.equal(block.towerId, 1)
  const l2 = decide(O({ cargo: [{ object_type: 'block' }], towers: [
    T(0, 1, 0, 2.7, ['blue'], { dist: 1 }), T(1, 2, 1.25, 1.25, ['blue'], { dist: 1.2 })],
    static: { tower_layout: [{ id: 0, x: 0, z: 2.7, level: 1 }, { id: 1, x: 1.25, z: 1.25, level: 2 }] } }))
  assert.equal(l2.intent, 'build'); assert.equal(l2.towerId, 1)
  const unknown = decide(O({ cargo: [{ object_type: 'block' }], towers: [T(0, 1, 2.7, 2.7, null, { state: 'unknown', visible: false, age: null })] }))
  assert.equal(unknown.intent, 'wait')
})

test('记忆中的塔仍可建；过期/未知不能当 0 层使用', () => {
  const remembered = decide(O({ cargo: [{ object_type: 'block' }], towers: [T(0, 1, 0, 2.7, ['blue'], { visible: false, state: 'remembered', age: 1.5 })] }))
  assert.equal(remembered.intent, 'build')
  const stale = decide(O({ cargo: [{ object_type: 'block' }], towers: [T(0, 1, 0, 2.7, null, { visible: false, state: 'unknown', age: null })] }))
  assert.equal(stale.intent, 'wait')
  const missingLayers = decide(O({ cargo: [{ object_type: 'block' }], towers: [T(0, 1, 0, 2.7, null, { visible: true, state: 'visible' })] }))
  assert.equal(missingLayers.intent, 'wait')
})

test('保护法则：补共享/L2 塔顶会给更高收益；无料时翻塔优先于空等', () => {
  const towers = [
    T(0, 1, 2.7, 2.7, ['red', 'red', 'red'], { dist: 5 }), // 1 个己方满塔（非公共）
    T(1, 1, -2.7, 2.7, ['blue', 'blue'], { dist: 2 }),
    T(2, 1, 0, 2.7, ['blue', 'blue'], { dist: 2 }),
  ]
  const a = decide(O({ cargo: [{ object_type: 'cap' }], towers,
    static: { tower_layout: [{ id: 0, x: 2.7, z: 2.7, level: 1 }, { id: 1, x: -2.7, z: 2.7, level: 1 }, { id: 2, x: 0, z: 2.7, level: 1 }] } }))
  assert.equal(a.intent, 'build'); assert.equal(a.towerId, 2)
  const flip = decide(O({ towers: [T(0, 2, 1.25, 1.25, ['red', 'red', 'blue'])] }))
  assert.equal(flip.intent, 'flip')
})

test('持料但无任何已知合法目标 → 回交接区等待/翻塔，不乱发不合法 build', () => {
  const noTarget = decide(O({ cargo: [{ object_type: 'cap' }], towers: [T(0, 1, 2.7, 2.7, ['blue'])], static: { tower_layout: [{ id: 0, x: 2.7, z: 2.7, level: 1 }] } }))
  assert.ok(['wait', 'flip'].includes(noTarget.intent))
  const tight = decide(O({ cargo: [{ object_type: 'block' }], remaining_s: 1.2, towers: [T(0, 1, 2.7, 2.7, [], { dist: 4 })] }))
  assert.ok(['wait', 'flip', 'stop'].includes(tight.intent))
})

test('随机残局（红/蓝、10~60s、normal/hard）：maxprofit 平均收益显著高于 baseline/greedy', () => {
  const specs = []
  for (const rem of [10, 15, 25, 40, 60]) for (let k = 0; k < 3; k++) {
    const seed = rem * 5 + k
    const side = k % 2 ? 'blue' : 'red'
    const difficulty = k % 2 ? 'hard' : 'normal'
    const g = generateEndgame({ seed, remaining: rem, side, difficulty })
    if (g.match) specs.push({ snapshot: serializeMatch(g.match, { episodeId: `t-${rem}-${seed}` }), side })
  }
  const means = {}
  for (const algo of ['baseline', 'greedy', 'maxprofit']) {
    const ds = specs.map(sp => runCase(sp.snapshot, algo, { side: sp.side }).score_delta)
    means[algo] = ds.reduce((a, b) => a + b, 0) / ds.length
  }
  assert.ok(means.maxprofit > means.baseline + 10, JSON.stringify(means))
  assert.ok(means.maxprofit > means.greedy + 5, JSON.stringify(means))
})
