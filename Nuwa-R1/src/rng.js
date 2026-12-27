// 可复现的随机源。所有随机残局生成、分叉、噪声注入共用这一个实现，
// 避免浏览器 Math.random 与 Node 之间不可复现。
// mulberry32 是确定性的 32 位 PRNG；hash 用于把字符串种子变成整数。

export function hashString(s) {
  let h = 1779033703 ^ s.length
  for (let i = 0; i < s.length; i++) {
    h = Math.imul(h ^ s.charCodeAt(i), 3432918353)
    h = (h << 13) | (h >>> 19)
  }
  h = Math.imul(h ^ (h >>> 16), 2246822507)
  h = Math.imul(h ^ (h >>> 13), 3266489909)
  return (h ^= h >>> 16) >>> 0
}

export function createRng(seed) {
  let a = (typeof seed === 'number' ? seed : hashString(String(seed))) >>> 0
  a = a || 1
  return function rng() {
    a |= 0
    a = (a + 0x6d2b79f5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

export function pick(rng, arr) {
  return arr[Math.floor(rng() * arr.length)]
}

export function shuffle(rng, arr) {
  const a = arr.slice()
  for (let i = a.length - 1; i > 0; i--) {
    const j = Math.floor(rng() * (i + 1))
    ;[a[i], a[j]] = [a[j], a[i]]
  }
  return a
}

export function randInt(rng, lo, hi) {
  return lo + Math.floor(rng() * (hi - lo + 1))
}

export function randRange(rng, lo, hi) {
  return lo + rng() * (hi - lo)
}
