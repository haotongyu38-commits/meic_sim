// 随机残局生成 + 只用 camera-derived perception 观测的决策树评测。
// maxprofit 是 strategy.js 中的可解释收益树；baseline/greedy 为仓库现有对照。
import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { generateEndgame } from '../src/endgame.js'
import { serializeMatch } from '../src/snapshot.js'
import { runCase } from '../src/benchmark.js'

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..')
const OUT = path.join(ROOT, 'artifacts/decision-tree-maxprofit-20261228')
fs.mkdirSync(OUT, { recursive: true })

// 覆盖：剩余 10~60s、红蓝双方、normal/hard、不同种子 → 70 个随机残局
const specs = []
for (const rem of [10, 15, 20, 25, 30, 40, 60]) for (let k = 0; k < 10; k++) {
  const seed = rem * 7 + k
  const side = k % 2 ? 'blue' : 'red'
  const difficulty = k % 3 === 0 ? 'normal' : 'hard'
  const g = generateEndgame({ seed, remaining: rem, side, difficulty, maxRetries: 12 })
  if (g.match) specs.push({ rem, seed, side, difficulty, snapshot: serializeMatch(g.match, { episodeId: `tree-${rem}-${seed}` }) })
}
const algos = ['baseline', 'greedy', 'maxprofit']
const results = {}
for (const algo of algos) {
  results[algo] = specs.map((sp, i) => {
    const r = runCase(sp.snapshot, algo, { side: sp.side })
    return { ep: r.episode_id, rem: sp.rem, seed: sp.seed, side: sp.side, difficulty: sp.difficulty,
      delta: r.score_delta, final_score: r.final_score, initial_score: r.initial_score,
      first_intent: r.first_action?.intent || null, decisions: r.decisions_count, violations: r.violations.length }
  })
}
function stat(rows) {
  const ds = rows.map(r => r.delta)
  const sorted = ds.slice().sort((a, b) => a - b)
  return { n: rows.length, mean_delta: +(ds.reduce((a, b) => a + b, 0) / ds.length).toFixed(3),
    median_delta: sorted[Math.floor(sorted.length / 2)],
    mean_final: +(rows.reduce((a, b) => a + b.final_score, 0) / rows.length).toFixed(2),
    wins: ds.filter(x => x > 0).length, losses: ds.filter(x => x < 0).length, ties: ds.filter(x => x === 0).length,
    intents: Object.fromEntries([...new Set(rows.map(r => r.first_intent))].filter(Boolean).map(k => [k, rows.filter(r => r.first_intent === k).length])),
    violations: rows.reduce((a, b) => a + b.violations, 0) }
}
const summary = Object.fromEntries(algos.map(a => [a, stat(results[a])]))
const paired = {}
for (const b of ['baseline', 'greedy']) {
  const ds = results.maxprofit.map((r, i) => r.delta - results[b][i].delta)
  paired[b] = { mean_gain: +(ds.reduce((a, c) => a + c, 0) / ds.length).toFixed(3),
    maxprofit_better: ds.filter(x => x > 0).length, worse: ds.filter(x => x < 0).length, ties: ds.filter(x => x === 0).length }
}
const perRem = {}
for (const rem of [10, 15, 20, 25, 30, 40, 60]) {
  perRem[rem] = Object.fromEntries(algos.map(a => {
    const rows = results[a].filter(r => r.rem === rem); const ds = rows.map(r => r.delta)
    return [a, +(ds.reduce((x, y) => x + y, 0) / ds.length).toFixed(2)]
  }))
}
// 带观测噪声的鲁棒性（camera-derived perception noise）
const noisy = {}
for (const algo of algos) {
  const rows = specs.slice(0, 30).map((sp, i) => {
    const r = runCase(sp.snapshot, algo, { side: sp.side, noiseLevel: 0.06, noiseSeed: 100 + i })
    return r.score_delta
  })
  noisy[algo] = +(rows.reduce((a, b) => a + b, 0) / rows.length).toFixed(2)
}
const report = { format: 'meic_sim.decision_tree_eval.v1', reference: 'meic_livo policy/autonomy evidence-gated selection + routes decision state machine', dataset: { cases: specs.length, rem: [10, 15, 20, 25, 30, 40, 60], sides: ['red', 'blue'], difficulty: ['normal', 'hard'] }, summary, paired_vs_maxprofit: paired, mean_delta_by_remaining: perRem, noisy_06_mean_delta: noisy, results }
fs.writeFileSync(path.join(OUT, 'eval.json'), JSON.stringify(report, null, 2) + '\n')
fs.writeFileSync(path.join(OUT, 'summary.json'), JSON.stringify({ dataset: report.dataset, summary, paired, perRem, noisy }, null, 2) + '\n')
console.log(JSON.stringify({ dataset: report.dataset, summary, paired, perRem, noisy }, null, 2))
