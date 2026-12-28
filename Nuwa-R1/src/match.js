// 女娲补天 V4. Distances in metres, angles in radians, +x east and +z south.
// No wall-clock or rendering dependencies. All state transitions run at 60 Hz.
const HZ = 60, DT = 1 / HZ
const SIDES = ['red', 'blue']
const ball = { x: 0, z: -4.25 }
const centre = { x: 0, z: 0 }
const labels = { storage: '储存区', caps: '第一公共区', transfer: '传递区', ball: '五色石' }
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v))
const point = (x, z) => ({ x, z })
const distance = (a, b) => Math.hypot(a.x - b.x, a.z - b.z)
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a))
const look = (r, p) => Math.atan2(r.x - p.x, r.z - p.z)
const count = (items, kind) => items.filter(v => v === kind).length
const pair = side => side === 'red' ? 'blue' : 'red'
const inLane = (x, z) => Math.abs(x) >= 3 && Math.abs(x) <= 4 && Math.abs(z) <= 2.7

import { heightAt } from './field.generated.js'
export { heightAt }

function robot(x, z, role) {
  return {
    x, z, role, yaw: 0, vx: 0, vz: 0, omega: 0, cargo: [], action: '准备就绪',
    penalty: 0, progress: 0, focus: null, task: null, route: [], docked: false,
    blocked: 0, target: null, nav: null, upper: false,
    decideCooldown: 0, lastDecision: null
  }
}

function team(side, options) {
  const sign = side === 'red' ? -1 : 1
  const swap = side === 'red' && options.swap
  const spawn = point(sign * (swap ? 4.35 : 5.15), 5.15)
  const brSpawn = point(sign * (swap ? 5.15 : 4.35), 5.15)
  const boxes = []
  const stock = side === 'red' ? options.stock : options.opponent ? 20 : 0
  for (let i = 0; i < stock; i++) {
    const col = i % 5, row = Math.floor(i / 5) % 2
    boxes.push({ x: sign * (3.72 + col * .39), y: Math.floor(i / 10) * .35, z: -4.73 - .44 * row })
  }
  return {
    side, sign, spawn, brSpawn, boxes, stock: boxes.length, buffer: [],
    rampOnly: side === 'red' && options.rampOnly,
    tr: robot(spawn.x, spawn.z, 'TR'), br: robot(brSpawn.x, brSpawn.z, 'BR'),
    score: 0, points: { transport: 0, l1: 0, l2: 0, ball: 0 },
    protected: false, full: 0, retries: 0, capsDelivered: 0, blocksDelivered: 0,
    flips: 0, nextFlip: 40, l1Count: 0, l2Count: 0, goal: null,
    strategy: side === 'red' ? options.strategy : 'balanced'
  }
}

function makeTowers() {
  const towers = []
  for (const z of [1, -1]) {
    for (const x of [-1, 0, 1]) towers.push({ ...point(x * 2.7, z * 2.7), level: 1 })
    for (const x of [-1, 1]) towers.push({ ...point(x * 1.25, z * 1.25), level: 2 })
  }
  return towers.map(t => ({ ...t, parts: [], priority: null, changed: -100 }))
}

// Rulebook p.20, Figures 6–7. Red face normal in N/E/S/W order.
function makeCaps(layout) {
  const patterns = [
    '002 13 20 31 022',
    '131 02 31 20 313',
    '313 20 31 02 131',
    '200 13 02 31 220'
  ]
  const pattern = patterns[layout].replaceAll(' ', '')
  const caps = []
  for (let z = -2; z <= 2; z++) for (let x = -2; x <= 2; x++) {
    if ((x + z) % 2 === 0 && (x || z)) {
      caps.push({ x: x * .2, z: 4.25 + z * .2, orientation: Number(pattern[caps.length]) })
    }
  }
  return caps
}

function stop(r) { r.vx = r.vz = r.omega = 0 }
function turnTo(r, yaw) {
  const heading = wrap(yaw - r.yaw)
  r.omega = clamp(heading * HZ, -3, 3)
  r.yaw = wrap(r.yaw + r.omega * DT)
}
function moveSpeed(r, vx, vz, accel) {
  const dx = vx - r.vx, dz = vz - r.vz
  const f = Math.min(1, accel * DT / (Math.hypot(dx, dz) || 1e-9))
  r.vx += dx * f
  r.vz += dz * f
}
function startTask(r, kind, action, focus, duration, item) {
  stop(r)
  r.task = { kind, item, frames: Math.round(duration * HZ), elapsed: 0 }
  r.focus = focus
  r.progress = 0
  r.action = action
}
function endTask(r) {
  stop(r)
  r.task = r.focus = null
  r.progress = 0
  r.action = '就绪'
}
function advanceTask(r) {
  if (r.focus && distance(r, r.focus) > .01) turnTo(r, look(r, r.focus))
  r.progress = ++r.task.elapsed / r.task.frames
  return r.progress >= 1
}

// The visibility graph uses the vehicle footprint expanded around obstacles.
// Endpoints already inside a keep-out area may exit, e.g. after a close manual stop.
function intersects(a, b, rect) {
  let lo = 0, hi = 1
  for (const [start, end, min, max] of [[a.x, b.x, rect[0], rect[1]], [a.z, b.z, rect[2], rect[3]]]) {
    if (Math.abs(end - start) < 1e-9) {
      if (start < min || start > max) return false
    } else {
      const v = (min - start) / (end - start), w = (max - start) / (end - start)
      lo = Math.max(lo, Math.min(v, w))
      hi = Math.min(hi, Math.max(v, w))
      if (lo > hi) return false
    }
  }
  return hi > 1e-6 && lo > 1e-6
}
function shortest(start, end, nodes, obstacles) {
  const graph = [start, end, ...nodes]
  const dist = graph.map(() => Infinity), prev = [], visited = []
  dist[0] = 0
  while (true) {
    let u = -1
    for (let i = 0; i < graph.length; i++) {
      if (!visited[i] && dist[i] < Infinity && (u < 0 || dist[i] < dist[u])) u = i
    }
    if (u < 0) return []
    if (u === 1) break
    visited[u] = true
    for (let i = 1; i < graph.length; i++) {
      if (visited[i]) continue
      const d = dist[u] + distance(graph[u], graph[i])
      if (d < dist[i] && !obstacles.some(rect => intersects(graph[u], graph[i], rect))) {
        dist[i] = d
        prev[i] = u
      }
    }
  }
  const route = []
  for (let i = 1; i; i = prev[i]) route.unshift(graph[i])
  return route
}

// s is the local team sign. Both sides use exactly the same legal corridors.
function routeTR(team, end) {
  const s = team.sign, local = p => point(s * p.x, p.z)
  const nodes = []
  for (const z of [-3.54, 3.54]) {
    nodes.push(point(3.5, z), point(4.67, z), point(2.96, z))
  }
  nodes.push(point(4.67, 0), point(3.5, 0))
  const obstacles = [[-2, 3.319, -3.319, 3.319], [3.681, 4.319, -3.019, 3.019]]
  if (team.rampOnly) obstacles.push([3.319, 3.681, 1.48, 3.019])
  // Keep the chassis off both supply piles on the way past them.
  if (end.x * s > 1) obstacles.push([-1, .82, 3.43, 5.1])
  return shortest(local(team.tr), local(end), nodes, obstacles).map(local)
}

function routeBR(team, end, towers, other) {
  const s = team.sign
  const nodes = [point(s * 2.1, 0), point(s * 2.1, 1.3), point(s * .82, 0)]
  const obstacles = [[-.49, .49, -.49, .49]]
  // Opposite half of L1 stays off limits, even for a BR turning on L2.
  if (s < 0) obstacles.push([-.36, 4, 1.16, 4], [-.36, 4, -4, -1.16], [1.16, 4, -4, 4])
  else obstacles.push([-4, .36, 1.16, 4], [-4, .36, -4, -1.16], [-4, -1.16, -4, 4])
  for (const t of towers) {
    obstacles.push([t.x - .54, t.x + .54, t.z - .54, t.z + .54])
  }
  for (const z of [1, -1]) {
    nodes.push(point(s * 2.1, z * 2.06), point(s * .87, z * 2.06),
      point(s * 2.1, z * .64), point(-.62, z * .62), point(.62, z * .62))
  }
  if (other.upper) {
    obstacles.push([other.x - .64, other.x + .64, other.z - .64, other.z + .64])
  }
  return shortest(team.br, end, nodes, obstacles)
}

const transfer = team => point(team.sign * 3.662, 1.3)
const dock = team => point(team.sign * 2.61, 1.3)
function approach(team, t) {
  const k = Math.sign(t.z)
  if (t.level === 2) return point(Math.sign(t.x) * .87, k * .66)
  return t.x ? point(team.sign * 2.1, k * 2.38) : point(team.sign * .49, k * 2.12)
}

// Keep velocities continuous during acceleration, turn before passing a corner,
// brake to a standstill at a waypoint rather than teleporting between tiles.
function follow(r, speed, accel) {
  const p = r.route[0]
  if (!p) return false
  const d = distance(r, p)
  if (d < .018) {
    r.route.shift()
    stop(r)
    return false
  }
  const v = Math.min(speed, Math.sqrt(1.8 * accel * d), d * HZ)
  turnTo(r, look(r, p))
  moveSpeed(r, v * (p.x - r.x) / d, v * (p.z - r.z) / d, accel)
  return true
}

function nearest(r, items) {
  let best = null
  for (const p of items) {
    if (!best || distance(p, r) < distance(best, r) - .001 ||
      (p.y > best.y && Math.abs(distance(r, p) - distance(r, best)) < .001)) best = p
  }
  return best
}

export class Match {
  constructor(options = {}) {
    this.options = {
      practice: false, opponent: true, speed: 2.4, accel: 4, stock: 20,
      swap: false, layout: 0, strategy: 'balanced', strict: false, rampOnly: false, ...options
    }
    const o = this.options
    o.stock = clamp(Math.round(o.stock), 0, 20)
    o.layout = clamp(Math.round(o.layout), 0, 3)
    this.red = team('red', o)
    this.blue = team('blue', o)
    this.blue.tr.target = o.opponent ? 'auto' : null
    this.towers = makeTowers()
    this.caps = makeCaps(o.layout)
    this.events = []
    this.ballReady = true
    this.ballOwner = null
    this.respawn = 0
    this.time = this.frames = this.remainder = 0
    this.over = false
    this.result = { winner: null, reason: '' }
    // 算法接管钩子：side -> { reset(context), decide() }。缺省 null 表示沿用原生 BR。
    this.brControllers = {}
  }

  get target() { return this.red.tr.target }
  get opponent() { return this.options.opponent }
  get nav() { return this.red.tr.nav }
  get waypoints() { return this.red.tr.route }
  get hint() {
    if (this.over) return '本局已结束'
    const r = this.red.tr
    if (r.penalty > 0) return '等待重启 · ' + Math.ceil(r.penalty) + ' 秒'
    if (r.task) return r.action
    const info = this.context(this.red)
    if (info.kind || info.urgent) return info.text
    if (r.nav) return '前往' + labels[r.nav]
    return info.text
  }

  event(team, text) {
    this.events.push({ side: team.side, text, time: this.time })
    if (this.events.length > 300) this.events.shift()
  }

  // In the simulator a referee automatically grants an ordinary reset.
  // Forced retries use 15 seconds of live match time, per §5.3.3.
  retry(role = 'TR') {
    if (this.over) return false
    const t = this.red, r = role === 'BR' ? t.br : t.tr
    if (r.penalty > 0) return false
    this.resetRobot(t, r, '')
    return true
  }

  resetRobot(t, r, foul) {
    const isBR = r === t.br
    const high = isBR && r.upper
    const start = high ? point(t.sign * 1.83, -2.60) : isBR ? t.brSpawn : t.spawn
    const keep = r.cargo.filter(v => v !== 'ball')
    if (keep.length < r.cargo.length && !this.ballOwner) this.ballReady = true
    const target = r.target === 'auto' ? 'auto' : null
    Object.assign(r, robot(start.x, start.z, r.role), {
      cargo: keep, target, upper: high, penalty: foul ? 15 : 0,
      action: foul ? '强制重试' : '重新启动'
    })
    if (isBR) {
      t.goal = null
      for (const tower of this.towers) if (tower.priority === t.side) tower.priority = null
    } else if (t.br.task?.kind === 'receiveBall') {
      endTask(t.br)
    }
    t.retries++
    this.event(t, r.role + (foul ? ' ' + foul + '，强制重试 15 秒' : ' 已获准重试'))
  }

  drive(target = null) {
    if (this.over || (target !== 'auto' && target !== null && !Object.hasOwn(labels, target))) return false
    const t = this.red
    if (target === 'ball' && (!t.protected || this.ballOwner || t.tr.cargo.length)) {
      this.event(t, this.ballOwner ? '首球已安放' : !t.protected ? '保护法则尚未满足' : '请先交付当前载荷')
      return false
    }
    if ((target === 'caps' && !this.caps.length) || (target === 'storage' && !t.stock)) {
      this.event(t, labels[target] + '已空')
      return false
    }
    this.assign(t, target)
    return true
  }

  assign(t, target) {
    const r = t.tr
    r.target = target
    r.nav = null
    r.route = []
    r.blocked = 0
    if (target && r.penalty <= 0 && !r.task) this.planTR(t)
  }

  // The TR aims for two full towers first: 3 boxes, then 1 box + 2 caps.
  // Its only inputs are visible world state and its own inventory.
  nextTrip(t) {
    const r = t.tr
    const load = r.cargo.length
    if (load === 3 || r.cargo.includes('ball')) return 'transfer'
    if (!this.ballOwner && !t.br.cargo.includes('ball') && t.protected && !load) return 'ball'
    const blocks = t.blocksDelivered + count(r.cargo, 'block')
    const caps = t.capsDelivered + count(r.cargo, 'cap')
    if (!this.ballOwner && !t.protected && !load && caps >= 2 && t.full < 2 &&
        (t.buffer.includes('cap') || t.br.cargo.includes('cap')) &&
        this.towers.filter(a => a.parts.length === 2 && (a.level === 2 || a.x * t.sign >= 0)).length + t.full >= 2)
      return null
    if (t.stock && (!this.caps.length || blocks < 4 * (1 + Math.floor(caps / 2)))) return 'storage'
    if (caps < Math.floor(blocks / 2) && this.caps.length) return 'caps'
    if (load) return 'transfer'
    if (t.stock) return 'storage'
    if (this.caps.length) return 'caps'
    return null
  }

  destination(t, key) {
    if (key === 'transfer') return transfer(t)
    if (key === 'ball') return point(t.sign * .55, -4.25)
    if (key === 'storage') {
      // Clear the front row before advancing into the rear row.
      const front = t.boxes.filter(b => b.z > -5)
      const wanted = nearest(point(t.sign * 4.48, -4), front.length ? front : t.boxes)
      if (wanted) return point(t.sign * Math.min(5.1, Math.abs(wanted.x)), wanted.z + .60)
    }
    if (key === 'caps') {
      const wanted = nearest(point(t.sign * 1.1, 4.25), this.caps)
      if (wanted) return point(Math.max(.025, wanted.x * t.sign + .52) * t.sign, 4.25)
    }
    return null
  }

  planTR(t) {
    const r = t.tr
    r.nav = r.target === 'auto' ? this.nextTrip(t) : r.target
    const end = this.destination(t, r.nav)
    if (!end) {
      r.nav = null
      r.route = []
      if (r.target !== 'auto') r.target = null
      return
    }
    r.route = routeTR(t, end)
  }

  context(t, requested = null) {
    const r = t.tr
    const wants = key => !requested || requested === key
    const cargo = r.cargo
    const loaded = cargo.includes('ball')
    if (wants('transfer') && Math.abs(r.x * t.sign - 3.5) <= .23 && Math.abs(r.z - 1.3) <= .34) {
      if (!cargo.length) return { text: '空载 · 请先拾取积木' }
      if (loaded) {
        if (this.ballOwner) return { text: '五色石无效，请申请重试', urgent: true }
        if (!t.br.docked || t.br.task || t.br.cargo.length || t.br.penalty > 0) {
          return { text: '等待 BR 到位直交', urgent: true }
        }
        return { text: '交接五色石', kind: 'pass', focus: t.br }
      }
      return { text: '交付积木', kind: 'transfer', focus: point(t.sign * 3.19, 1.3) }
    }
    if (loaded && this.ballOwner) return { text: '五色石无效，请申请重试', urgent: true }
    if (cargo.length >= 3 || loaded) return { text: '前往传递区' }
    if (wants('storage') && r.z < -3.7 && r.x * t.sign > 2.9) {
      const box = nearest(r, t.boxes)
      if (box && distance(r, box) <= .93) return { text: '抓取塔基', kind: 'block', focus: box }
      if (!box) return { text: '储存区已空' }
    }
    if (wants('caps') && r.z > 3.36 && Math.abs(r.x) < 1.4) {
      const cap = nearest(r, this.caps)
      if (cap && distance(r, cap) <= .90) return { text: '抓取塔顶', kind: 'cap', focus: cap }
      if (!cap) return { text: '塔顶已取完' }
    }
    if (wants('ball') && distance(r, ball) <= 1.12) {
      if (this.ballOwner) return { text: '首球已安放', urgent: true }
      if (!t.protected) return { text: '保护法则未满足，禁止进入', urgent: true }
      if (cargo.length) return { text: '须空载取五色石', urgent: true }
      if (!this.ballReady) return { text: '等待补球', urgent: true }
      if (distance(r, ball) <= .88) return { text: '抓取五色石', kind: 'ball', focus: ball }
    }
    if (cargo.length) return { text: '前往传递区' }
    if (t.protected && !this.ballOwner && !t.br.cargo.includes('ball')) return { text: '前往五色石基座' }
    if (t.blocksDelivered >= 2 * (1 + t.capsDelivered) && this.caps.length) return { text: '前往第一公共区取塔顶' }
    return { text: t.stock ? '前往储存区' : this.caps.length ? '前往第一公共区' : '等待 BR 建塔' }
  }

  interact() {
    const t = this.red, r = t.tr
    if (this.over || r.task || r.penalty > 0) return false
    const info = this.context(t)
    if (!info.kind) {
      this.event(t, info.text)
      return false
    }
    this.assign(t, null)
    this.beginTR(t, info)
    return true
  }

  beginTR(t, info) {
    const duration = { block: .56, cap: .49, ball: .78, pass: .75, transfer: .66 }[info.kind]
    startTask(t.tr, info.kind, info.text, info.focus, duration)
    if (info.kind === 'pass') {
      startTask(t.br, 'receiveBall', '交接五色石', point(t.sign * 3.19, 1.3), duration)
    }
  }

  finishTR(t) {
    const r = t.tr, kind = r.task.kind
    if (kind === 'block' || kind === 'cap') {
      const pool = kind === 'block' ? t.boxes : this.caps
      const idx = pool.indexOf(r.focus)
      if (idx !== -1) {
        pool.splice(idx, 1)
        r.cargo.push(kind)
        t.stock = t.boxes.length
        this.event(t, (kind === 'block' ? '已抓取塔基 / 中段' : '已抓取塔顶') + ' · ' + r.cargo.length + '/3')
      }
    } else if (kind === 'transfer') {
      t.buffer.push(...r.cargo)
      t.blocksDelivered += count(r.cargo, 'block')
      t.capsDelivered += count(r.cargo, 'cap')
      this.event(t, '交付 ' + r.cargo.length + ' 件 · +' + 5 * r.cargo.length)
      r.cargo = []
      this.score()
    } else if (kind === 'ball' && this.ballReady && !this.ballOwner) {
      this.ballReady = false
      this.respawn = this.time + 1.8
      r.cargo.push('ball')
      this.event(t, '已取五色石，须直接交给 BR')
    } else if (kind === 'pass' && t.br.task?.kind === 'receiveBall' && !this.ballOwner) {
      t.br.cargo.push(r.cargo.pop())
      endTask(t.br)
      this.event(t, '五色石交接完成')
    }
    endTask(r)
    this.assign(t, r.target)
  }

  obstruction(t, x, z) {
    const u = x * t.sign, w = Math.abs(z), r = t.tr
    const margin = .32
    if (Math.abs(x) > 5.5 - margin || w > 5.5 - margin) return '场地围栏'
    if (u < 3 + margin && w < 3 + margin) {
      return r.z > .8 && r.z < 1.8 && Math.abs(r.x) > 3 ? '越入 L1' : 'L1 围栏'
    }
    if (u > 4 - margin && u < 4 + margin && w < 2.7 + margin) return '请从坡道或阶梯驶入'
    if (t.rampOnly && u >= 3+margin && u <= 4-margin && z > 1.8-margin && z < 2.7+margin)
      return '仅坡道模式 · 请从北端驶入'
    const north = Math.abs(z + 4.25), south = Math.abs(z - 4.25)
    if (north < .5 + margin && u < .5 + margin && !t.protected) return '未获五色石资格'
    if (u < margin + .015) {
      if (south > .6 - margin && north > .5 - margin) return '进入对方专属区'
      const edge = north < .5 ? .5 : .6
      if (u < margin - edge) return '进入对方专属区'
    }
    if (Math.hypot(x, z + 4.25) < .46) return '五色石基座'
    if (u > 3 && z < -4.20 && t.boxes.some(b => Math.abs(x - b.x) < .49 && Math.abs(z - b.z) < .49)) {
      return '靠近储存区'
    }
    if (u < 1 && z > 3.3 && this.caps.some(b => Math.abs(x - b.x) < .416 && Math.abs(z - b.z) < .416)) {
      return '靠近塔顶'
    }
    const other = this[pair(t.side)].tr
    if (this.options.opponent && Math.hypot(other.x - x, other.z - z) < .64) return '对方 TR'
    const br = t.br
    if (Math.hypot(br.x - x, br.z - z) < .64 && Math.abs(heightAt(x, z) - heightAt(br.x, br.z)) < .35) {
      return '请让行 BR'
    }
    return ''
  }

  moveTR(t) {
    const r = t.tr
    let reason = ''
    const axes = ['x', 'z']
    for (const axis of axes) {
      const v = axis === 'x' ? 'vx' : 'vz'
      if (!r[v]) continue
      const to = r[axis] + r[v] * DT
      const hit = this.obstruction(t, axis === 'x' ? to : r.x, axis === 'z' ? to : r.z)
      if (hit) {
        r[v] = 0
        reason = hit
      } else r[axis] = to
    }
    if (!reason) { r.blocked = 0; return }
    if (this.options.strict && !r.target && ['未获五色石资格', '越入 L1', '进入对方专属区'].includes(reason)) {
      this.resetRobot(t, r, reason)
      return
    }
    r.action = reason
    if (!r.target) return
    // Stop for moving obstructions. If a target changed during the trip,
    // resolve it from the new board state, without passing through another TR.
    if (++r.blocked >= 18) {
      r.blocked = 0
      const info = this.context(t, r.nav)
      if (info.kind) {
        if (r.target === 'auto') this.beginTR(t, info)
        else this.assign(t, null)
      } else if (reason === '对方 TR' && r.target === 'auto') {
        r.nav = r.cargo.length ? 'transfer' : t.stock ? 'storage' : 'transfer'
        r.route = routeTR(t, this.destination(t, r.nav))
      } else this.planTR(t)
    }
  }

  updateTR(t, input) {
    const r = t.tr
    if (r.task) {
      if (advanceTask(r)) this.finishTR(t)
      return
    }
    const { forward = 0, right = 0, turn = 0, brake = false } = input
    if (r.target && (forward || right || turn || brake)) this.assign(t, null)
    let speed = t.side === 'red' ? this.options.speed : 1.76
    const accel = t.side === 'red' ? this.options.accel : 3.2
    speed *= 1 - .043 * r.cargo.length
    if (inLane(r.x, r.z)) {
      if (r.z > 1.78) speed = Math.min(speed, .84)
      if (r.z < .82) speed = Math.min(speed, 1.70)
    }
    if (r.target) {
      if (r.nav === 'ball' && this.ballOwner) {
        this.assign(t, r.target === 'auto' ? 'auto' : null)
        stop(r)
        return
      }
      if (r.nav === 'transfer' && !t.br.upper && r.z > 3.55) {
        r.action = '请让行 BR'
        stop(r)
        return
      }
      if (this.ballOwner && r.cargo.includes('ball') && r.target === 'auto') {
        this.resetRobot(t, r, '')
        return
      }
      if (!r.nav) this.planTR(t)
      if (r.route.length) {
        r.action = '前往' + labels[r.nav]
        if (follow(r, speed, accel)) this.moveTR(t)
        return
      }
      stop(r)
      if (!r.nav) { r.action = '待命'; return }
      const info = this.context(t, r.nav)
      if (r.target !== 'auto') {
        r.action = '已到达' + labels[r.nav]
        this.event(t, r.action)
        this.assign(t, null)
      } else if (info.kind) this.beginTR(t, info)
      else {
        r.action = info.text
        if (!info.urgent) this.planTR(t)
      }
      return
    }
    const mag = Math.max(1, Math.hypot(forward, right))
    r.omega += clamp((brake ? 0 : -3 * turn) - r.omega, -12 * DT, 12 * DT)
    r.yaw = wrap(r.yaw + r.omega * DT)
    const cos = Math.cos(r.yaw), sin = Math.sin(r.yaw)
    const vx = (cos * right - sin * forward) * speed / mag
    const vz = (-sin * right - cos * forward) * speed / mag
    moveSpeed(r, brake ? 0 : vx, brake ? 0 : vz, brake ? 12 : accel)
    r.action = brake ? '制动' : Math.hypot(r.vx, r.vz) > .02 ? '手动驾驶' : '待命'
    this.moveTR(t)
  }

  // BR decisions depend on visible towers and the transfer pad only. They
  // cannot be steered or overridden by TR controls once the match starts.
  chooseTower(t, kind) {
    const other = this[pair(t.side)]
    let best = null, bestRank = Infinity
    for (const tower of this.towers) {
      const isPublic = tower.level === 2 || !tower.x
      if (!isPublic && tower.x * t.sign < 0) continue
      if (tower.priority && tower.priority !== t.side) continue
      if (other.goal === tower) continue
      const parts = tower.parts
      if (kind === 'block' && parts.length >= 2) continue
      if (kind === 'cap' && parts.length !== 2) continue
      if (kind === 'flip' && (!isPublic || parts[2] !== other.side || this.time < tower.changed + 10)) continue
      const far = tower.x * t.sign < 0
      // Prefer an approach on our side of L2. Only cross the constriction
      // alongside the pedestal when the other BR has cleared that lane.
      if (far && other.br.upper && (Math.abs(other.br.x) < 1.85 && Math.abs(other.br.z) < 1.85 ||
          other.br.route.some(p => Math.abs(p.x) < 1.75 && Math.abs(p.z) < 1.75))) continue
      const order = t.strategy === 'l1' ? [0, 1, 2] : t.strategy === 'l2' ? [2, 0, 1] : [0, 2, 1]
      const group = tower.level === 2 ? 2 : isPublic ? 1 : 0
      let rank = order.indexOf(group) * 5 + (far ? 24 : 0) + (tower.z < 0 ? 1 : 0)
      if (kind === 'block') {
        if (parts.length && !far) rank -= 40
        if (isPublic && !t.protected && this.towers.some(a => a.parts[0] === t.side && a !== tower)) rank -= 12
      }
      if (kind === 'cap' && !t.protected && isPublic) rank -= 20
      if (kind === 'flip') rank = (tower.level === 1 ? 5 : 0) + distance(t.br, tower)
      if (rank < bestRank) { bestRank = rank; best = tower }
    }
    return best
  }

  loadBR(t) {
    const cargo = []
    const available = this.towers.filter(a => (a.level === 2 || a.x * t.sign >= 0) &&
      (!a.priority || a.priority === t.side) && a !== this[pair(t.side)].goal)
    const ready = available.filter(a => a.parts.length === 2).length
    const tops = Math.min(ready, count(t.buffer, 'cap'), 2)
    if (this.chooseTower(t, 'cap')) for (let i = 0; i < tops; i++) cargo.push('cap')
    if (this.chooseTower(t, 'block')) {
      const slots = available.reduce((sum, a) => sum + Math.max(0, 2 - a.parts.length), 0)
      const n = Math.min(2 - cargo.length, count(t.buffer, 'block'), slots)
      for (let i = 0; i < n; i++) cargo.push('block')
    }
    if (cargo.length) {
      startTask(t.br, 'load', '接收积木', point(t.sign * 3.19, 1.3), .62, cargo)
      return true
    }
    return false
  }

  finishBR(t) {
    const r = t.br, { kind, item } = r.task, tower = t.goal
    if (kind === 'load') {
      for (const p of item) {
        const idx = t.buffer.indexOf(p)
        if (idx >= 0) r.cargo.push(...t.buffer.splice(idx, 1))
      }
    } else if (kind === 'placeBall' && !this.ballOwner) {
      this.ballOwner = t.side
      this.ballReady = false
      r.cargo = []
      this.event(t, '五色石安放成功 · +250，比赛继续')
    } else if (kind === 'place' && tower) {
      const level = tower.level, idx = tower.parts.length
      if (idx < 3 && r.cargo[0] === (idx === 2 ? 'cap' : 'block')) {
        r.cargo.shift()
        tower.parts.push(t.side)
        tower.changed = this.time
        this.event(t, 'L' + level + ' ' + ['塔基', '中段', '全塔'][idx] + ' · +' + (10 << idx) * level)
      }
    } else if (kind === 'flip' && tower?.parts.length === 3) {
      tower.parts[2] = t.side
      tower.changed = this.time
      t.nextFlip = this.time + 20
      t.flips++
      this.event(t, '翻转 L' + tower.level + ' 塔顶 · +' + tower.level * 40)
    }
    endTask(r)
    t.goal = null
    this.score()
  }

  planBR(t) {
    const r = t.br
    const other = this[pair(t.side)].br
    const kind = r.cargo[0]
    let target = null, action = ''
    if (kind === 'ball') {
      if (this.ballOwner) { this.resetRobot(t, r, ''); return }
      action = '前往中央基座'
      target = point(t.sign * .60, 0)
      if (distance(r, target) < .035) {
        startTask(r, 'placeBall', '放置五色石', centre, 1.12)
        return
      }
    } else {
      if (!kind && r.docked && t.buffer.length && this.loadBR(t)) return
      const canFlip = this.time >= t.nextFlip && t.blocksDelivered > 0 && !t.tr.cargo.includes('ball')
      const build = kind && this.chooseTower(t, kind)
      // One held piece still leaves a free slot for lifting and replacing a
      // cap, e.g. when the opponent finished the last available construction.
      const tower = build || (canFlip && r.cargo.length < 2 && this.chooseTower(t, 'flip'))
      if (tower) {
        t.goal = tower
        const flip = !build
        target = approach(t, tower)
        action = '前往 L' + tower.level + (flip ? ' 翻塔' : ' 建塔')
        if (distance(r, target) < .035) {
          const label = ['放置塔基', '放置中段', '放置塔顶'][tower.parts.length]
          startTask(r, flip ? 'flip' : 'place', flip ? '翻转塔顶' : label, tower, flip ? 1.55 : .88)
          return
        }
      }
    }
    if (!target) {
      target = dock(t)
      if (distance(r, target) < .035) {
        r.docked = true
        r.action = '等待交接'
        turnTo(r, -t.sign * Math.PI / 2)
        return
      }
      action = '返回传递区'
    }
    // Wait outside L2 if the other BR is still on the return leg after
    // crossing the centre. This uses its physical location, not a command.
    if (other.upper && other.x * t.sign > -.35 && Math.abs(other.z) < 1.8 && Math.abs(r.x) > 1.85 &&
        Math.abs(target.x) <= 1.5 && Math.abs(target.z) <= 1.5) {
      t.goal = null
      r.action = '等待 L2 通道'
      r.blocked = 12
      return
    }
    r.docked = false
    r.action = action
    r.route = routeBR(t, target, this.towers, other)
    if (!r.route.length) {
      t.goal = null
      r.action = '等待通道'
      r.blocked = 12
    }
  }

  setBRController(side, ctrl) {
    this.brControllers[side] = ctrl || null
    return this
  }

  updateBR(t) {
    const ctrl = this.brControllers[t.side]
    if (ctrl) {
      this.updateBRControlled(t, ctrl)
      return
    }
    const r = t.br, other = this[pair(t.side)].br
    if (r.task) {
      if (r.task.kind === 'receiveBall') {
        if (t.tr.task?.kind !== 'pass') endTask(r)
        else r.progress = t.tr.progress
      } else if (advanceTask(r)) this.finishBR(t)
      return
    }
    if (this.ballOwner && r.cargo.includes('ball')) { this.resetRobot(t, r, ''); return }
    if (r.blocked > 0) { r.blocked--; return }
    if (!r.route.length) {
      if (r.upper) {
        this.planBR(t)
        return
      }
      if (distance(r, dock(t)) < .035) {
        r.upper = r.docked = true
        return
      }
      r.action = '经阶梯进入 L1'
      r.route = [point(t.sign * 3.5, 3.54), point(t.sign * 3.5, 1.30), dock(t)]
      if (Math.abs(r.x) > 5) r.route.unshift(point(r.x, 4.18))
    }
    const onStep = r.z > 1.78 && r.z < 2.95 && Math.abs(r.x) >= 3
    const speed = onStep ? .88 : r.upper ? 1.50 : 1.9
    if (!follow(r, speed, 4.4)) return
    const p = point(r.x + r.vx * DT, r.z + r.vz * DT)
    if (!r.upper && distance(p, t.tr) < .64 && distance(p, t.tr) < distance(r, t.tr)) {
      stop(r)
      r.action = '等待通道'
      return
    }
    if (r.upper && other.upper && distance(p, other) < .64 && distance(p, other) < distance(r, other)) {
      // Yield and recompute without contesting an occupied construction site.
      stop(r)
      r.route = []
      t.goal = null
      r.blocked = t.sign > 0 ? 18 : 10
      return
    }
    r.x = p.x
    r.z = p.z
  }

  // —— 算法接管：高层策略选任务，低层引擎负责路线、对准与能力校验。------
  updateBRControlled(t, ctrl) {
    const r = t.br, other = this[pair(t.side)].br
    if (r.task) {
      if (r.task.kind === 'receiveBall') {
        if (t.tr.task?.kind !== 'pass') endTask(r)
        else r.progress = t.tr.progress
      } else if (advanceTask(r)) this.finishBR(t)
      return
    }
    if (this.ballOwner && r.cargo.includes('ball')) { this.resetRobot(t, r, ''); return }
    if (r.blocked > 0) { r.blocked--; return }

    // 平台入口（与原生一致，冷启动时先爬上 L1，不做策略决策）。
    if (!r.upper) {
      if (!r.route.length) {
        if (distance(r, dock(t)) < .035) { r.upper = r.docked = true; return }
        r.action = '经阶梯进入 L1'
        r.route = [point(t.sign * 3.5, 3.54), point(t.sign * 3.5, 1.30), dock(t)]
        if (Math.abs(r.x) > 5) r.route.unshift(point(r.x, 4.18))
      }
      this.controlledFollow(t, other)
      return
    }

    if (r.route.length) {
      this.controlledFollow(t, other)
      return
    }

    // 静止决策点。0.5 秒防抖，避免 60 Hz 抖动与目标反复切换。
    if (r.decideCooldown > 0) { r.decideCooldown--; return }
    const action = ctrl.decide()
    r.decideCooldown = 30
    r.lastDecision = action
    this.executeBRDecision(t, action, other)
  }

  controlledFollow(t, other) {
    const r = t.br
    const onStep = r.z > 1.78 && r.z < 2.95 && Math.abs(r.x) >= 3
    const speed = onStep ? .88 : r.upper ? 1.50 : 1.9
    if (!follow(r, speed, 4.4)) return
    const p = point(r.x + r.vx * DT, r.z + r.vz * DT)
    if (!r.upper && distance(p, t.tr) < .64 && distance(p, t.tr) < distance(r, t.tr)) {
      stop(r)
      r.action = '等待通道'
      return
    }
    if (r.upper && other.upper && distance(p, other) < .64 && distance(p, other) < distance(r, other)) {
      stop(r)
      r.route = []
      t.goal = null
      r.blocked = t.sign > 0 ? 18 : 10
      return
    }
    r.x = p.x
    r.z = p.z
  }

  executeBRDecision(t, action, other) {
    const r = t.br
    const intent = action?.intent || 'wait'
    if (intent === 'stop') { stop(r); r.action = '安全停车'; r.docked = false; return }
    if (intent === 'wait') {
      if (!r.docked) {
        if (distance(r, dock(t)) < .035) { r.docked = true; return }
        r.route = routeBR(t, dock(t), this.towers, other)
        r.action = '返回交接区'
        if (!r.route.length) { r.action = '等待通道'; r.blocked = 12 }
        return
      }
      stop(r); r.action = '等待交接'; turnTo(r, -t.sign * Math.PI / 2); return
    }
    if (intent === 'load') {
      if (!r.docked) {
        if (distance(r, dock(t)) < .035) { r.docked = true; return }
        r.route = routeBR(t, dock(t), this.towers, other)
        r.action = '返回交接区'
        if (!r.route.length) { r.action = '等待通道'; r.blocked = 12 }
        return
      }
      if (t.buffer.length && this.loadBR(t)) return
      stop(r); r.action = '等待交接'; return
    }
    if (intent === 'placeBall') {
      if (this.ballOwner) { this.resetRobot(t, r, ''); return }
      const target = point(t.sign * .60, 0)
      if (distance(r, target) < .035) {
        startTask(r, 'placeBall', '放置五色石', centre, 1.12)
        return
      }
      r.route = routeBR(t, target, this.towers, other)
      r.action = '前往中央基座'
      if (!r.route.length) { r.action = '等待通道'; r.blocked = 12 }
      return
    }
    if (intent === 'build' || intent === 'flip') {
      const tower = this.towers[action.towerId]
      if (!tower) { r.action = '目标无效'; stop(r); return }
      if (intent === 'build') {
        if (!r.cargo.length) { r.action = '空载，无法建塔'; stop(r); return }
        const idx = tower.parts.length
        if (idx >= 3) { r.action = '塔已满'; stop(r); return }
        const need = idx === 2 ? 'cap' : 'block'
        if (r.cargo[0] !== need) { r.action = '物料不匹配'; stop(r); return }
      }
      if (intent === 'flip' && tower.parts.length !== 3) { r.action = '无塔顶可翻'; stop(r); return }
      t.goal = tower
      const target = approach(t, tower)
      if (distance(r, target) < .035) {
        const label = intent === 'flip' ? '翻转塔顶' : ['放置塔基', '放置中段', '放置塔顶'][tower.parts.length]
        startTask(r, intent === 'flip' ? 'flip' : 'place', label, tower, intent === 'flip' ? 1.55 : .88)
        return
      }
      r.route = routeBR(t, target, this.towers, other)
      r.action = intent === 'flip' ? '前往翻塔' : '前往建塔'
      if (!r.route.length) { t.goal = null; r.action = '等待通道'; r.blocked = 12 }
      return
    }
    stop(r); r.action = '未知意图，停车'
  }

  updatePriority() {
    for (const tower of this.towers) {
      if (tower.level === 1 && tower.x) continue
      let holder = null
      for (const side of SIDES) {
        const t = this[side], r = t.br
        if (!r.upper || r.penalty > 0) continue
        // Include the gripper and its payload in the protected volume.
        const touching = tower.level === 2
          ? Math.abs(r.x - tower.x) <= .57 && Math.abs(r.z - tower.z) <= .57
          : Math.abs(r.x) <= .82 && Math.abs(r.z) >= 1.93 && r.z * tower.z > 0
        if (touching || (t.goal === tower && r.task)) {
          if (holder) {
            // §6.6.2, no priority for the central pedestal.
            if (tower.priority) {
              this.resetRobot(this[pair(tower.priority)], this[pair(tower.priority)].br, '侵入优先区')
              holder = tower.priority
            } else {
              for (const s of SIDES) this.resetRobot(this[s], this[s].br, '同时侵入优先区')
              holder = null
            }
            break
          }
          holder = side
        }
      }
      tower.priority = holder
    }
  }

  // §8.1 + Appendix 2: never double-count a box's transport points.
  // On the buzzer, on-board boxes lose their 5 points. The cap delivery
  // counter is the referee's historical record, regardless of final position.
  score(audit = false) {
    for (const side of SIDES) {
      const t = this[side]
      t.full = t.l1Count = t.l2Count = 0
      let shared = false
      const held = audit ? count(t.br.cargo, 'block') : 0
      const points = {
        transport: (t.capsDelivered + t.blocksDelivered - held) * 5,
        l1: 0, l2: 0, ball: this.ballOwner === side ? 250 : 0
      }
      for (const tower of this.towers) {
        const upper = tower.level === 2
        for (let i = 0; i < tower.parts.length; i++) {
          if (tower.parts[i] !== side) continue
          points[upper ? 'l2' : 'l1'] += (10 << i) * tower.level
          if (upper) t.l2Count++
          else t.l1Count++
          if (i === 2) {
            t.full++
            if (upper || !tower.x) shared = true
          }
        }
      }
      if (!t.protected && t.full >= 2 && shared) {
        t.protected = true
        this.event(t, '满足保护法则 · 五色石已解锁')
      }
      t.points = points
      t.score = points.transport + points.l1 + points.l2 + points.ball
    }
  }

  finish() {
    if (this.over) return
    this.over = true
    for (const side of SIDES) {
      stop(this[side].tr)
      stop(this[side].br)
    }
    this.score(true)
    const red = this.red, blue = this.blue
    const rules = [
      [red.score - blue.score, '核定总分'],
      [red.points.ball - blue.points.ball, '五色石'],
      [red.full - blue.full, '同色塔顶数量'],
      [red.l2Count - blue.l2Count, 'L2 得分件数'],
      [red.l1Count - blue.l1Count, 'L1 得分件数']
    ]
    const tie = rules.find(([delta]) => delta !== 0)
    this.result = tie ? { winner: tie[0] > 0 ? 'red' : 'blue', reason: tie[1] }
      : { winner: null, reason: '同分 · 需裁判评定技术水平与体育精神' }
  }

  beginFrame() {
    this.time = ++this.frames / HZ
    if (!this.ballReady && !this.ballOwner && this.time >= this.respawn) this.ballReady = true
  }

  updateRobotFrame(t, r, input) {
    if (r.penalty > 0) {
      r.penalty = Math.max(0, (Math.round(r.penalty * HZ) - 1) / HZ)
      if (!r.penalty) {
        r.action = '重新启动'
        this.event(t, r.role + ' 已获准重启')
      }
    } else if (r === t.tr) this.updateTR(t, t.side === 'red' ? input : {})
    else this.updateBR(t)
  }

  endFrame(sample) {
    this.updatePriority()
    if (this.time >= 180 && !this.options.practice) this.finish()
    if (sample && this.frames % 6 === 0) sample()
  }

  // Await an external strategy just before the same BR update used by tick().
  async tickPolicyFrame(policySide, prepare) {
    if (this.over) return
    this.beginFrame()
    for (const side of SIDES) {
      if (!this.options.opponent && side === 'blue') continue
      const t = this[side]
      this.updateRobotFrame(t, t.tr, {})
      if (side === policySide) await prepare()
      this.updateRobotFrame(t, t.br, {})
    }
    this.endFrame()
  }

  tick(dt, input = {}, sample) {
    if (this.over || !Number.isFinite(dt) || dt <= 0) return
    this.remainder += dt * HZ
    const n = Math.floor(this.remainder + 1e-9)
    this.remainder -= n
    for (let i = 0; i < n && !this.over; i++) {
      this.beginFrame()
      for (const side of SIDES) {
        if (!this.options.opponent && side === 'blue') continue
        const t = this[side]
        this.updateRobotFrame(t, t.tr, input)
        this.updateRobotFrame(t, t.br, input)
      }
      this.endFrame(sample)
    }
  }
}
