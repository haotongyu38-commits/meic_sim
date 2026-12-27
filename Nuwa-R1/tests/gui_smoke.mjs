import {chromium} from 'playwright-core'
const browser = await chromium.launch({executablePath:'/usr/bin/google-chrome', headless:true, args:['--no-sandbox','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader']})
const page = await browser.newPage({viewport:{width:1400,height:860}})
const errors=[]
page.on('pageerror',e=>errors.push('pageerror: '+e.message))
page.on('console',e=>{if(e.type()==='error')errors.push('console: '+e.text().slice(0,400))})
await page.goto('file:///data/workspace/meic_sim/Nuwa-R1/Nuwa-R1.html')
await page.waitForTimeout(3000)
// 打开工具箱
await page.click('#endgame')
await page.waitForSelector('#eg-go',{timeout:5000})
// 接管 BR
await page.selectOption('#eg-live','baseline')
await page.click('#eg-takeover')
await page.waitForTimeout(500)
// 随机出题
await page.click('#endgame')
await page.fill('#eg-seed','42'); await page.fill('#eg-remaining','25')
await page.click('#eg-go')
await page.waitForTimeout(1500)
console.log('phase:', await page.locator('#phase').innerText(), 'time:', await page.locator('#time').innerText())
// 开赛跑几秒看 BR 是否被算法接管（activity 变化）
await page.click('#play')
await page.waitForTimeout(2500)
console.log('activity:', await page.locator('#activity').innerText())
console.log('errors:', errors.length ? errors.join('\n') : 'none')
await browser.close()
