// meic_sim 命令行入口（逻辑版）。GUI 与 CLI 共用同一套生成器/评测器。
// 由 scripts/sim.sh 调用，确保使用 Node 22。

import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { generateEndgame, forkVariants, makeHiddenVariant, TEMPLATES, advanceTo } from '../src/endgame.js'
import { serializeMatch, restoreMatch, makeEpisodeId, validateStateFull } from '../src/snapshot.js'
import { runCase, compareAlgorithms, makeBRController } from '../src/benchmark.js'

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..')
const casesDir = path.resolve(root, '..', 'cases')

function arg(argv, name, def) {
  const i = argv.indexOf(name)
  return i >= 0 ? argv[i + 1] : def
}
function has(argv, name) { return argv.includes(name) }

function writeCase(snapshot, dir = casesDir) {
  const id = snapshot.episode_id || makeEpisodeId('case')
  snapshot.episode_id = id
  snapshot.created_at = new Date().toISOString()
  const casedir = path.join(dir, id)
  fs.mkdirSync(path.join(casedir, 'observation'), { recursive: true })
  fs.writeFileSync(path.join(casedir, 'scenario.json'), JSON.stringify(snapshot, null, 2))
  return casedir
}

function readCase(dir) {
  const f = dir.endsWith('.json') ? dir : path.join(dir, 'scenario.json')
  return JSON.parse(fs.readFileSync(f, 'utf8'))
}

function summary(snap) {
  return {
    episode_id: snap.episode_id,
    parent_id: snap.parent_id,
    remaining_s: +(180 - snap.time_s).toFixed(2),
    red_br_cargo: snap.red.br.cargo,
    towers: snap.towers.map(t => t.parts.join('') || '-').join(' '),
    ball_owner: snap.ball.owner,
    red_score: snap.red.score,
    blue_score: snap.blue.score
  }
}

async function cmdEndgame(argv) {
  const seed = parseInt(arg(argv, '--seed', '42'), 10)
  const remaining = parseInt(arg(argv, '--remaining', '25'), 10)
  const side = arg(argv, '--side', 'red')
  const difficulty = arg(argv, '--difficulty', 'hard')
  const template = arg(argv, '--template', null)
  const count = parseInt(arg(argv, '--count', '1'), 10)
  const g = generateEndgame({ seed, remaining, side, difficulty, template, maxRetries: 12 })
  if (!g.match) {
    console.error('生成失败:', g.meta.fail_reasons.join('; '))
    process.exit(1)
  }
  const out = []
  for (let i = 0; i < count; i++) {
    const gg = i === 0 ? g : generateEndgame({ seed: seed + i, remaining, side, difficulty, template, maxRetries: 12 })
    const snap = serializeMatch(gg.match, { episodeId: makeEpisodeId('endgame'), createdAt: new Date().toISOString() })
    const dir = writeCase(snap)
    out.push({ dir, ...summary(snap) })
  }
  console.log(JSON.stringify({ generated: out, meta: { reachable: g.meta.reachable, template, retries: g.meta.retries } }, null, 2))
}

async function cmdRetry(argv) {
  const dir = arg(argv, '--case', null)
  const algo = arg(argv, '--algo', 'baseline')
  const side = arg(argv, '--side', 'red')
  if (!dir) { console.error('缺少 --case <目录或 scenario.json>'); process.exit(1) }
  const snap = readCase(dir)
  const r = runCase(snap, algo, { side })
  console.log(JSON.stringify(r, (k, v) => k === 'decisions' ? undefined : v, 2))
}

async function cmdFork(argv) {
  const dir = arg(argv, '--case', null)
  const count = parseInt(arg(argv, '--count', '8'), 10)
  const seed = parseInt(arg(argv, '--seed', '1'), 10)
  const side = arg(argv, '--side', 'red')
  const lock = arg(argv, '--lock', 'br,cargo,time').split(',').map(s => s.trim())
  if (!dir) { console.error('缺少 --case'); process.exit(1) }
  const parent = readCase(dir)
  const variants = forkVariants(parent, { seed, count, side, lock })
  const saved = []
  for (const v of variants) {
    if (!v.meta.valid) continue
    const d = writeCase(v.snapshot)
    saved.push({ dir: d, ...summary(v.snapshot), changes: v.snapshot.changes })
  }
  console.log(JSON.stringify({ variants: saved.length, list: saved }, null, 2))
}

async function cmdBenchmark(argv) {
  const side = arg(argv, '--side', 'red')
  const algoA = arg(argv, '--algo', 'baseline')
  const algoB = arg(argv, '--algo2', 'greedy')
  const seeds = parseInt(arg(argv, '--seeds', '0'), 10)
  const dir = arg(argv, '--case', null)
  const remaining = parseInt(arg(argv, '--remaining', '25'), 10)
  const cases = []
  if (dir) {
    cases.push(readCase(dir))
  } else if (seeds > 0) {
    for (let s = 0; s < seeds; s++) {
      const g = generateEndgame({ seed: s, remaining, side, difficulty: 'hard', maxRetries: 12 })
      cases.push(serializeMatch(g.match, { episodeId: 'bench-' + s }))
    }
  } else {
    console.error('需要 --case 或 --seeds'); process.exit(1)
  }
  const res = compareAlgorithms(cases, algoA, algoB, { side })
  // 保存每局原始结果
  for (const row of res.rows) {
    const casedir = path.join(casesDir, row.a.episode_id || makeEpisodeId('bench'))
    fs.mkdirSync(path.join(casedir, 'observation'), { recursive: true })
    fs.writeFileSync(path.join(casedir, 'result.json'), JSON.stringify({ a: strip(row.a), b: strip(row.b) }, null, 2))
  }
  console.log(JSON.stringify({ stats: res.stats, per_case: res.rows.map(r => ({
    episode: r.a.episode_id,
    [algoA]: { first: r.a.first_action?.intent, delta: r.a.score_delta, tower: r.a.first_action?.towerId ?? null },
    [algoB]: { first: r.b.first_action?.intent, delta: r.b.score_delta, tower: r.b.first_action?.towerId ?? null }
  })) }, null, 2))
}

function strip(r) { const { decisions, ...rest } = r; return rest }

async function cmdDoctor() {
  const checks = []
  const node = process.version
  checks.push(['node', node, /^v(1[89]|2[0-9])/.test(node) ? 'ok' : '需要 Node 18+'])
  const n = +process.version.slice(1).split('.')[0]
  checks.push(['esm/top-level-await', typeof structuredClone === 'function' ? 'ok' : 'ok', n >= 18 ? 'ok' : 'fail'])
  for (const [k, v, ok] of checks) console.log(`${k.padEnd(24)} ${v.padEnd(12)} ${ok}`)
}

const cmds = { endgame: cmdEndgame, retry: cmdRetry, fork: cmdFork, benchmark: cmdBenchmark, doctor: cmdDoctor }

const name = process.argv[2] || 'doctor'
const fn = cmds[name]
if (!fn) {
  console.error(`未知命令: ${name}。可用: ${Object.keys(cmds).join(', ')}`)
  process.exit(1)
}
await fn(process.argv.slice(2))
