// 残局工具箱 GUI：随机出题、保存现场、分叉、重赛、换算法对比、手动编辑、批量评测。
// 保留原比赛模式与可视化；本模块只通过传入的 api 与 main.js 交互。

import { generateEndgame, forkVariants, rebuildBoard, setBallState, TEMPLATES } from './endgame.js'
import { serializeMatch, restoreMatch, makeEpisodeId, validateStateFull } from './snapshot.js'
import { compareAlgorithms, runCase } from './benchmark.js'
import { STRATEGIES } from './strategy.js'

const $ = id => document.getElementById(id)

export function mountEndgameToolbox(api) {
  const strategyOptions = [
    ['__native__', '原版内置 BR'],
    ['baseline', '自研 baseline'],
    ['greedy', '自研 greedy'],
    ['mlp_placeholder', '自研 mlp_placeholder'],
    ['random', 'random 下界']
  ]
  const selectStrategy = (id, chosen) =>
    '<select id="' + id + '">' + strategyOptions.map(([v, t]) =>
      '<option value="' + v + '"' + (v === chosen ? ' selected' : '') + '>' + t + '</option>').join('') + '</select>'

  function download(name, obj) {
    const a = document.createElement('a')
    a.href = URL.createObjectURL(new Blob([JSON.stringify(obj, null, 2)], { type: 'application/json' }))
    a.download = name
    a.click()
    setTimeout(() => URL.revokeObjectURL(a.href), 10000)
  }

  function snapshot() {
    return serializeMatch(api.match, { episodeId: makeEpisodeId('snap') })
  }

  function openToolbox() {
    const area = api.open('残局工具箱 · BR 决策出题与对比', `
      <h3>随机新残局</h3>
      <div class="eg-grid">
        <label>种子 <input id="eg-seed" type="number" value="${Math.floor(Math.random()*1000000)}"></label>
        <label>剩余秒 <input id="eg-remaining" type="number" value="25" min="3" max="120"></label>
        <label>难度 <select id="eg-diff"><option>easy</option><option selected>normal</option><option>hard</option><option>extreme</option></select></label>
        <label>红蓝方 <select id="eg-side"><option value="red" selected>红队</option><option value="blue">蓝队</option></select></label>
        <label>模板 <select id="eg-template"><option value="">通用（切片+变异）</option>${TEMPLATES.map(t => '<option value="' + t.id + '">' + t.id + ' ' + t.name + '</option>').join('')}</select></label>
      </div>
      <div class="actions"><button id="eg-go" class="primary">随机生成</button></div>

      <h3>BR 算法接管（实时接管红队 BR）</h3>
      <div class="eg-grid">
        <label>算法 ${selectStrategy('eg-live', api.getBRStrategy())}</label>
      </div>
      <div class="actions">
        <button id="eg-takeover" class="primary">接管 BR</button>
        <button id="eg-native" class="flat">还原原版 BR</button>
      </div>

      <h3>当前局操作</h3>
      <div class="actions">
        <button id="eg-save" class="flat">保存现场</button>
        <button id="eg-fork" class="flat">基于当前局分叉</button>
        <button id="eg-retry" class="flat">重试本局</button>
        <button id="eg-back" class="flat">返回原局</button>
      </div>

      <h3>换算法重赛 / 批量评测</h3>
      <div class="eg-grid">
        <label>算法 A ${selectStrategy('eg-a', api.getBRStrategy())}</label>
        <label>算法 B ${selectStrategy('eg-b', 'greedy')}</label>
        <label>批量题数 <input id="eg-n" type="number" value="10" min="1" max="200"></label>
      </div>
      <div class="actions">
        <button id="eg-ab" class="flat">本局 A/B 对比</button>
        <button id="eg-batch" class="primary">批量评测并统计</button>
      </div>

      <h3>手动编辑状态（裁判视角，编辑的是仿真真值）</h3>
      <p class="hint-note">策略拿到的仍是合成观测；编辑只改变真值，不直接喂给 BR。</p>
      <div class="eg-grid">
        <label>BR x <input id="ed-x" type="number" step="0.1"></label>
        <label>BR z <input id="ed-z" type="number" step="0.1"></label>
        <label>BR 偏航 <input id="ed-yaw" type="number" step="0.1"></label>
        <label>剩余秒 <input id="ed-time" type="number" value="25"></label>
        <label>BR 持物 <select id="ed-cargo"><option value="">空载</option><option value="block">block</option><option value="cap">cap</option><option value="ball">ball</option></select></label>
        <label>球状态 <select id="ed-ball"><option value="">不变</option><option value="available">available</option><option value="placed_red">placed_red</option><option value="placed_blue">placed_blue</option></select></label>
      </div>
      <label>塔层序（10 座，用 r/b 或 -，逗号分隔）<input id="ed-towers" style="width:100%" value=""></label>
      <div class="actions"><button id="ed-apply" class="flat">应用编辑</button><button id="ed-random-tower" class="flat">随机塔况</button></div>
      <div id="eg-status" class="eg-status"></div>
      <div class="actions"><button id="eg-close" class="primary">返回赛场</button></div>
    `, 'Bot')

    const g = id => $(id)
    const status = msg => { g('eg-status').textContent = msg }

    g('eg-takeover').onclick = () => {
      const name = g('eg-live').value
      api.setBRStrategy(name)
      api.close()
      api.toast(name === '__native__' ? '已还原原版 BR' : '已用 ' + name + ' 接管红队 BR')
    }
    g('eg-native').onclick = () => {
      api.setBRStrategy('__native__')
      api.close()
      api.toast('已还原原版 BR')
    }

    g('eg-go').onclick = () => {
      const seed = +g('eg-seed').value
      const remaining = +g('eg-remaining').value
      const side = g('eg-side').value
      const difficulty = g('eg-diff').value
      const template = g('eg-template').value || null
      const res = generateEndgame({ seed, remaining, side, difficulty, template, maxRetries: 12 })
      if (!res.match) { status('生成失败：' + res.meta.fail_reasons.join('; ')); return }
      const snap = serializeMatch(res.match, { episodeId: makeEpisodeId('endgame') })
      api.parentSnapshot = snap
      api.restoreSnapshot(snap)
      api.close()
      api.toast('已生成随机残局 · 剩余 ' + remaining + ' 秒 · ' + side)
    }

    g('eg-save').onclick = () => {
      const snap = snapshot()
      api.parentSnapshot = snap
      download((snap.episode_id || 'case') + '.scenario.json', snap)
      status('已保存现场 ' + snap.episode_id)
    }

    g('eg-fork').onclick = () => {
      const parent = snapshot()
      api.parentSnapshot = parent
      const variants = forkVariants(parent, { seed: 1, count: 8, side: 'red' })
      const valid = variants.filter(v => v.meta.valid)
      status('分叉 ' + valid.length + '/' + variants.length + ' 个合法变体（已下载 scenario.json）')
      download('variants.json', { parent: parent.episode_id, variants: valid.map(v => v.snapshot) })
      if (valid.length) { api.restoreSnapshot(valid[0].snapshot); api.toast('已载入第 1 个变体，返回原局可回母题') }
    }

    g('eg-retry').onclick = () => {
      api.restoreSnapshot(snapshot())
      api.close()
      api.toast('已从当前状态重开本局')
    }

    g('eg-back').onclick = () => {
      if (api.parentSnapshot) {
        api.restoreSnapshot(api.parentSnapshot)
        api.close()
        api.toast('已返回原局')
      } else status('尚无保存的母题')
    }

    g('eg-ab').onclick = () => {
      const snap = snapshot()
      const a = g('eg-a').value, b = g('eg-b').value
      const res = compareAlgorithms([snap], a === '__native__' ? 'baseline' : a, b === '__native__' ? 'baseline' : b, { side: 'red' })
      status(renderStats(res.stats, a, b))
    }

    g('eg-batch').onclick = () => {
      const n = +g('eg-n').value || 10
      const a = g('eg-a').value, b = g('eg-b').value
      const cases = []
      for (let s = 0; s < n; s++) {
        const gg = generateEndgame({ seed: s, remaining: 25, side: 'red', difficulty: 'hard', maxRetries: 12 })
        if (gg.match) cases.push(serializeMatch(gg.match, { episodeId: 'bench-' + s }))
      }
      const res = compareAlgorithms(cases, a === '__native__' ? 'baseline' : a, b === '__native__' ? 'baseline' : b, { side: 'red' })
      status(renderStats(res.stats, a, b, n))
    }

    g('ed-random-tower').onclick = () => {
      const m = api.match
      const rng = seed => { let x = seed; return () => (x = (x * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff }
      const r = rng(+g('eg-seed').value || 1)
      const parts = m.towers.map(() => {
        const n = Math.floor(r() * 4)
        return Array.from({ length: Math.min(3, n) }, (_, i) => i === 2 ? (r() < 0.5 ? 'red' : 'blue') : (r() < 0.5 ? 'red' : 'blue'))
      })
      rebuildBoard(m, parts)
      fillEditor()
      api.update(); api.world.dirty = true
      status('已随机塔况（物料守恒保持）')
    }

    function fillEditor() {
      const m = api.match, br = m.red.br
      g('ed-x').value = br.x.toFixed(2)
      g('ed-z').value = br.z.toFixed(2)
      g('ed-yaw').value = br.yaw.toFixed(2)
      g('ed-time').value = Math.max(0, Math.round(180 - m.time))
      g('ed-towers').value = m.towers.map(t => t.parts.map(p => p[0]).join('') || '-').join(',')
    }
    fillEditor()

    g('ed-apply').onclick = () => {
      try {
        const m = api.match
        const x = +g('ed-x').value, z = +g('ed-z').value, yaw = +g('ed-yaw').value
        if (Number.isFinite(x) && Number.isFinite(z)) {
          m.red.br.x = x; m.red.br.z = z; m.red.br.yaw = yaw
          m.red.br.upper = Math.abs(x) <= 3 && Math.abs(z) <= 3
          m.red.br.vx = m.red.br.vz = m.red.br.omega = 0
          m.red.br.route = []; m.red.br.task = null; m.red.br.focus = null
        }
        const cargo = g('ed-cargo').value
        const parts = g('ed-towers').value.split(',').map(s => {
          s = s.trim().toLowerCase()
          if (!s || s === '-') return []
          return s.split('').map(c => c === 'b' ? 'blue' : 'red').slice(0, 3)
        })
        if (parts.length >= 10 && parts.slice(0, 10).some(p => p.length)) rebuildBoard(m, parts.slice(0, 10))
        const ball = g('ed-ball').value
        if (ball) setBallState(m, ball)
        if (cargo === 'ball') { m.red.br.cargo = ['ball']; m.ballReady = false; m.ballOwner = null }
        else if (cargo) {
          m.red.br.cargo = [cargo]
          if (cargo === 'cap') { /* 从交接区扣一个 cap，不足则由 rebuild 维持 */ }
        } else m.red.br.cargo = []
        m.time = Math.max(0, 180 - +g('ed-time').value)
        m.frames = Math.round(m.time * 60)
        const full = validateStateFull(m)
        api.update(); api.world.dirty = true
        status(full.valid ? '已应用编辑，守恒校验通过' : '已应用，但注意：' + full.errors.join('; '))
      } catch (e) { status('编辑失败：' + (e.message || e)) }
    }

    g('eg-close').onclick = () => api.close()
  }

  function renderStats(s, a, b, n) {
    return '对比 ' + (n || s.n) + ' 局 · ' + a + ' vs ' + b + '：' +
      '均值分差 ' + s.mean_delta + '（95%CI ±' + s.ci95 + '）' +
      ' | 胜平负 ' + s.wins[a] + '/' + s.wins.draw + '/' + s.wins[b] +
      ' | 首动作一致率 ' + (s.same_first_rate * 100).toFixed(0) + '%' +
      ' | 结论：' + s.conclusion +
      ' | 违规 ' + s.violations
  }

  // 快捷键：N 随机、Shift+N 分叉、Shift+R 原局重赛、B 批量。
  function handleKey(code, shift) {
    if (code === 'KeyN' && !shift) { openToolbox(); return true }
    if (code === 'KeyN' && shift) { forkNow(); return true }
    if (code === 'KeyR' && shift) { api.restoreSnapshot(snapshot()); api.toast('原局重赛'); return true }
    if (code === 'KeyB') { openToolbox(); return true }
    return false
  }

  function forkNow() {
    const parent = snapshot()
    api.parentSnapshot = parent
    const variants = forkVariants(parent, { seed: 1, count: 8, side: 'red' }).filter(v => v.meta.valid)
    if (variants.length) { api.restoreSnapshot(variants[0].snapshot); api.toast('分叉 ' + variants.length + ' 个变体，已载入第 1 个') }
    else api.toast('无合法变体')
  }

  return { openToolbox, handleKey }
}
