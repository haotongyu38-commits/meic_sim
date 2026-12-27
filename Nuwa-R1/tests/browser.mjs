// End-to-end smoke tests on a disposable, local-only browser context.
import {chromium} from 'playwright-core'
import assert from 'node:assert/strict'
import fs from 'node:fs/promises'
import path from 'node:path'
import {pathToFileURL} from 'node:url'
const offline=process.argv.includes('--offline')
const out=path.resolve('screenshots',offline?'offline':'')
await fs.mkdir(out,{recursive:true})
const browser=await chromium.launch({channel:process.env.NUWA_BROWSER||'msedge',headless:true})
const url=offline?pathToFileURL(path.resolve(process.env.NUWA_HTML||'Nuwa-R1.html')).href:'http://127.0.0.1:8765/'
const errors=[]
try{
 const page=await browser.newPage({viewport:{width:1536,height:864}})
 if(offline){
   await page.context().setOffline(true)
   page.on('request',r=>{if(/^https?:/.test(r.url()))errors.push('External request: '+r.url())})
 }
 await page.route('**/*',route=>route.request().url().startsWith(url)?route.continue():route.abort())
 page.on('pageerror',e=>{console.error(e);errors.push(e.message)})
 page.on('console',e=>{if(e.type()==='error'||e.type()==='warning')console.log(e.text().slice(0,500))})
 await page.goto(url)
 const shot=async(name)=>{await page.screenshot({animations:'disabled',path:path.join(out,name+'.png')})}
 const press=k=>page.keyboard.press(k)
 const click=s=>page.locator(s).click({timeout:5000})
 await page.waitForSelector('#loader[hidden]',{state:'attached',timeout:15000}).catch(async()=>{throw Error(await page.locator('body').innerText())})
 await shot('全场')
 await press('2')
 await page.waitForSelector('.cams .on[data-view="1"]')
 await shot('跟随')
 await press('3')
 await page.waitForSelector('.cams .on[data-view="2"]')
 await shot('车载')
 await press('4')
 await page.waitForSelector('.cams .on[data-view="3"]')
 await shot('俯视')
 await press('1')
 for(const [width,height] of [[1280,720],[900,625],[390,844]]){
   await page.setViewportSize({width,height})
   await page.waitForFunction(()=>document.querySelector('#world').width===innerWidth)
   await shot('响应式'+width)
 }
 await page.setViewportSize({width:1536,height:864})
 const files=process.env.NUWA_FILES||(offline?'node_modules/occt-import-js/test/testfiles/simple-basic-cube/cube.stp':'')
 if(files){
   for(const file of files.split(';')){
     await click('#garage')
     if(offline)assert.ok(await page.locator('#native').isHidden())
     const choose=page.waitForEvent('filechooser')
     await click('#drop')
     await (await choose).setFiles(path.resolve(file))
     await page.waitForSelector('#apply:enabled',{timeout:12000}).catch(async()=>{throw Error(await page.locator('#cadStatus').innerText())})
     const label=page.locator('#cadStatus')
     const dims=async()=>(await label.innerText()).split('约 ')[1].split(' mm')[0].split(' × ').sort()
     const before=await dims()
     await click('[data-axis=x]')
     assert.deepEqual(await dims(),before)
     await shot('模型'+path.extname(file).slice(1))
     await click('#apply')
     await page.waitForSelector('#modal',{state:'hidden'})
     await shot('模型上车'+path.extname(file).slice(1))
     await click('#play');await page.keyboard.down('w')
     await page.waitForFunction(()=>Number(document.querySelector('#speed').textContent)>0)
     await page.keyboard.up('w');await press('p')
     await click('#restart');await click('#again')
     await click('#garage');await click('#restore')
     console.log(path.basename(file),'preview, rotation, drive, restart and restore OK.')
   }
 }
 if(!process.env.NUWA_QUICK){
   await press('1')
   await click('#play')
   await page.keyboard.down('w')
   await page.waitForFunction(()=>Number(document.querySelector('#speed').textContent)>0)
   await page.keyboard.up('w')
   await press('p')
   await page.waitForSelector('#pause:visible')
   await click('#restart');await click('#again')
   await click('#settings');await page.selectOption('#opt-rate','8');await click('#save')
   await click('#navigate');await click('[data-nav="storage"]')
   await page.getByText('抓取塔基',{exact:true}).first().waitFor({timeout:10000})
   await press('f')
   await page.waitForFunction(()=>document.querySelector('#capacity').textContent==='1 / 3')
   await press('t')
   await page.waitForFunction(()=>Number(document.querySelector('#redScore').textContent)>50)
   await shot('比赛中')
   await page.waitForSelector('#review:enabled',{timeout:55000})
   await shot('赛果')
   await click('#review');await page.waitForSelector('.playback')
   await page.locator('.playback input').fill('360')
   await press('2');await shot('回放')
   await press('1')
   await click('#exit');await click('#again')
   assert.equal(await page.locator('#time').innerText(),'03:00')
   await click('#mode');await click('#play');await click('#scoreboard')
   await click('#end');await click('#again')
   console.log('Drive, reset, navigation, pickup, automatic match, scoring and replay OK.')
 }
 assert.deepEqual(errors,[])
}finally{await browser.close()}
