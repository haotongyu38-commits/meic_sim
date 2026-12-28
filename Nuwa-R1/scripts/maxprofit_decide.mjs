// stdin JSON observation -> maxprofit high-level action JSON.
// Used by physim to actually pick the next tower inside the MuJoCo autonomous loop.
import { createStrategy } from '../src/strategy.js'
const chunks = []
for await (const c of process.stdin) chunks.push(c)
const obs = JSON.parse(Buffer.concat(chunks).toString())
const name = process.argv[2] || 'maxprofit'
const s = createStrategy(name)
s.reset({ side: obs.side || 'red', remaining_s: obs.remaining_s })
process.stdout.write(JSON.stringify(s.decide(obs)))
