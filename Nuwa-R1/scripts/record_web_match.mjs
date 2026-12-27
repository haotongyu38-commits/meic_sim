// Record the ACTUAL Nuwa-R1-V4 competition scene from the built offline web app.
// This is the zip's logic simulation (full 11x11 field, L1/L2, stairs, 10 towers,
// two detailed vehicle models). It is NOT the MuJoCo physics closed loop.
import { chromium } from 'playwright-core'
import { pathToFileURL, fileURLToPath } from 'node:url'
import fs from 'node:fs/promises'
import path from 'node:path'

function arg(name, def) {
  const i = process.argv.indexOf('--' + name)
  return i >= 0 ? process.argv[i + 1] : def
}
const FPS = Number(arg('fps', 10))
const RATE = arg('rate', '4')
const MAX_S = Number(arg('max-seconds', 80))
const OUTDIR = path.resolve(arg('out-dir', '../artifacts/demo-match-20261228/frames'))
const HTML = path.resolve(arg('html', path.join(path.dirname(fileURLToPath(import.meta.url)), '../Nuwa-R1.html')))
const VIEW_SCHEDULE = [[0, '1'], [8, '2'], [16, '3'], [22, '4'], [28, '1']]
const IMPORT_GLB = arg('import-glb', '')

await fs.mkdir(OUTDIR, { recursive: true })
for (const f of await fs.readdir(OUTDIR)) if (/^\d+\.jpg$/.test(f)) await fs.unlink(path.join(OUTDIR, f))
const browser = await chromium.launch({ channel: process.env.NUWA_BROWSER || 'chrome', headless: true })
const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 1 })
const pageErrors = []
page.on('pageerror', e => pageErrors.push(e.message))
await page.goto(pathToFileURL(HTML).href)
await page.waitForSelector('#loader[hidden]', { state: 'attached', timeout: 20000 })

// Optionally put OUR URDF-derived mesh into the zip's exact arena via the built-in import flow.
let importedGlb = null, importStatus = null
if (IMPORT_GLB) {
  await page.click('#garage')
  await page.selectOption('#role', 'br')
  await page.setInputFiles('#file', path.resolve(IMPORT_GLB))
  await page.waitForSelector('#apply:enabled', { timeout: 30000 })
  importStatus = await page.locator('#cadStatus').innerText()
  await page.click('#apply')
  await page.waitForSelector('#modal', { state: 'hidden', timeout: 10000 })
  await page.waitForTimeout(300)
  await page.keyboard.press('1')
  importedGlb = path.resolve(IMPORT_GLB)
  console.log('IMPORTED', importedGlb, importStatus.replace(/\n/g, ' '))
}

// 4x speed to show a full match in ≤ ~50 seconds.
await page.click('#settings')
await page.selectOption('#opt-rate', RATE)
await page.click('#save')
await page.click('#play')
await page.keyboard.press('t') // TR auto (BR is autonomous in the base app)

const frames = []
const start = Date.now()
let idx = 0
let viewIdx = 0
let over = false
while ((Date.now() - start) / 1000 < MAX_S) {
  const elapsed = (Date.now() - start) / 1000
  while (viewIdx + 1 < VIEW_SCHEDULE.length && elapsed >= VIEW_SCHEDULE[viewIdx + 1][0]) {
    viewIdx++
    await page.keyboard.press(VIEW_SCHEDULE[viewIdx][1])
  }
  const shot = path.join(OUTDIR, String(idx).padStart(5, '0') + '.jpg')
  await page.screenshot({ path: shot, type: 'jpeg', quality: 88 })
  const state = await page.evaluate(() => ({
    time: document.querySelector('#time')?.innerText ?? '',
    red: document.querySelector('#redScore')?.innerText ?? '',
    blue: document.querySelector('#blueScore')?.innerText ?? '',
    phase: document.querySelector('#phase')?.innerText ?? '',
    play: document.querySelector('#play span')?.textContent ?? '',
  }))
  frames.push({ i: idx, t: +((Date.now() - start) / 1000).toFixed(3), view: VIEW_SCHEDULE[viewIdx][1], ...state })
  idx++
  if (state.play === '查看赛果' || state.time === '00:00') { over = true; break }
  const next = start + idx * (1000 / FPS)
  const wait = next - Date.now()
  if (wait > 0) await page.waitForTimeout(wait)
}
await page.screenshot({ path: path.join(OUTDIR, 'final.jpg'), type: 'jpeg', quality: 90 })
const meta = {
  source: 'Nuwa-R1-V4.zip 同名原版网页比赛场景 (built Nuwa-R1.html)',
  kind: 'web_logic_simulation_full_match',
  rate: RATE, fps: FPS, frames: idx, over, real_seconds: +((Date.now() - start) / 1000).toFixed(2),
  view_schedule_seconds: VIEW_SCHEDULE, imported_glb: importedGlb, import_status: importStatus,
  final: frames[frames.length - 1] || null,
  page_errors: pageErrors,
  note: '11x11 full competition field / stairs / L1 L2 / 10 tower sites / detailed TR+BR models; not MuJoCo physics; not real robot'
}
await fs.writeFile(path.join(OUTDIR, 'meta.json'), JSON.stringify(meta, null, 2) + '\n')
console.log(JSON.stringify(meta, null, 2))
await browser.close()
if (!over) process.exitCode = 2
