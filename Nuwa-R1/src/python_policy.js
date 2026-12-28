// P05：持续运行整局的 Python 策略进程适配器（JSON Lines / stdin-stdout）。
// - 一个进程负责一整局，reset(context) 只调用一次；decide(observation) 逐帧复用同一实例。
// - 支持超时取消、异常、进程退出、版本校验；超时会杀掉进程，绝不使用旧结果。
import { spawn } from 'node:child_process'
import { existsSync } from 'node:fs'
import { fileURLToPath } from 'node:url'
import path from 'node:path'

const REPO_ROOT = fileURLToPath(new URL('../../', import.meta.url))
export const POLICY_SERVER = path.join(REPO_ROOT, 'br_policy', 'policy_server.py')

export function resolvePython() {
  const explicit = process.env.MEIC_PYTHON
  if (explicit) return explicit
  for (const p of [path.join(REPO_ROOT, '.venv/bin/python'),
    path.join(REPO_ROOT, '.venv/bin/python3')]) {
    if (existsSync(p)) return p
  }
  return 'python3'
}

export class PolicyError extends Error {
  constructor(code, message, detail) { super(message); this.code = code; this.detail = detail }
}

export class PythonPolicyProcess {
  constructor({ policy, side = 'red', policySeed = 0, timeoutMs = 500, expectedVersion = null,
    python = resolvePython(), server = POLICY_SERVER, cwd = path.dirname(POLICY_SERVER) }) {
    this.policy = policy
    this.side = side
    this.policySeed = policySeed
    this.timeoutMs = timeoutMs
    this.expectedVersion = expectedVersion
    this.python = python
    this.server = server
    this.cwd = cwd
    this.nextId = 1
    this.pending = new Map()
    this.buffer = ''
    this.error = null
    this.ready = null
    this.version = null
  }

  async start() {
    if (this.proc) return this.ready
    this.proc = spawn(this.python, [this.server, '--policy', this.policy], {
      cwd: this.cwd, stdio: ['pipe', 'pipe', 'pipe'], env: { ...process.env }
    })
    this.proc.stdout.setEncoding('utf8')
    this.proc.stdout.on('data', chunk => this._onData(chunk))
    // may close right after a timed-out request kills the child -> write() emits async EPIPE
    this.proc.stdin.on('error', () => {})
    this.proc.stderr.setEncoding('utf8')
    this.proc.stderr.on('data', chunk => { this.stderr = (this.stderr || '') + chunk })
    this.proc.on('exit', (code, signal) => {
      const err = new PolicyError('policy_exited', `Python 策略进程退出 code=${code} signal=${signal}`)
      for (const [, p] of this.pending) p.reject(err)
      this.pending.clear()
      if (this._readyReject) this._readyReject(err)
    })
    this.proc.on('error', err => {
      const e = new PolicyError('policy_spawn', `无法启动 Python 策略: ${err.message}`)
      if (this._readyReject) this._readyReject(e)
    })
    this.ready = new Promise((resolve, reject) => {
      this._readyResolve = resolve
      this._readyReject = reject
      const timer = setTimeout(() => reject(new PolicyError('policy_start_timeout', 'Python 策略 ready 超时')), 10000)
      const done = v => { clearTimeout(timer); resolve(v) }
      this._readyDone = done
    })
    // 等待 ready / error 行在 _onData 中处理
    return this.ready
  }

  _onData(chunk) {
    this.buffer += chunk
    let idx
    while ((idx = this.buffer.indexOf('\n')) >= 0) {
      const line = this.buffer.slice(0, idx).trim()
      this.buffer = this.buffer.slice(idx + 1)
      if (!line) continue
      let msg
      try { msg = JSON.parse(line) } catch { this.stderr = (this.stderr || '') + line + '\n'; continue }
      if (msg.type === 'ready') {
        this.version = msg.version
        if (this.expectedVersion && msg.version !== this.expectedVersion) {
          const e = new PolicyError('policy_version_mismatch',
            `策略版本不匹配: 期望 ${this.expectedVersion}，实际 ${msg.version}`)
          this._readyReject && this._readyReject(e)
          this.kill()
        } else if (this._readyResolve) {
          this._readyResolve(msg)
        }
      } else if (msg.type === 'error' && !msg.id) {
        const e = new PolicyError('policy_protocol', msg.error || 'policy error')
        this._readyReject && this._readyReject(e)
      } else if (msg.type === 'result' && msg.id !== undefined) {
        const p = this.pending.get(msg.id)
        if (!p) continue
        this.pending.delete(msg.id)
        clearTimeout(p.timer)
        if (msg.ok) p.resolve(msg)
        else p.reject(new PolicyError('policy_exception', msg.error || 'policy decide failed', msg))
      }
    }
  }

  _request(obj, timeoutMs = this.timeoutMs) {
    if (!this.proc || this.proc.exitCode !== null) {
      return Promise.reject(new PolicyError('policy_not_running', 'Python 策略进程未运行'))
    }
    const id = this.nextId++
    const line = JSON.stringify({ ...obj, id }) + '\n'
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.pending.delete(id)
        this.kill()
        reject(new PolicyError('policy_timeout', `Python 策略超时 ${timeoutMs}ms（已取消/终止）`))
      }, timeoutMs)
      this.pending.set(id, { resolve, reject, timer })
      try { this.proc.stdin.write(line) } catch (err) {
        clearTimeout(timer); this.pending.delete(id); reject(new PolicyError('policy_write', err.message))
      }
    })
  }

  async reset(context = {}) {
    await this.start()
    const ctx = { ...context, side: this.side, policy_seed: this.policySeed }
    return this._request({ type: 'reset', context: ctx })
  }

  async decide(observation) {
    return this._request({ type: 'decide', observation })
  }

  kill() {
    try { this.proc && this.proc.kill('SIGKILL') } catch { /* ignore */ }
  }

  async close() {
    if (!this.proc) return
    if (this.proc.exitCode === null) {
      try { this.proc.stdin.write(JSON.stringify({ type: 'shutdown' }) + '\n') } catch { /* ignore */ }
      await new Promise(resolve => {
        const timer = setTimeout(() => { this.kill(); resolve() }, 1000)
        this.proc.once('exit', () => { clearTimeout(timer); resolve() })
      })
    }
    this.proc = null
  }
}
