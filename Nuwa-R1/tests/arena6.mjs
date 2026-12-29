import {chromium} from 'playwright-core'
import {pathToFileURL} from 'node:url'
import assert from 'node:assert/strict'
const browser=await chromium.launch({executablePath:process.env.CHROME||'/usr/bin/chromium',args:['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader']})
try{
 const p=await browser.newPage({viewport:{width:1440,height:900}})
 const errors=[]
 p.on('pageerror',e=>{errors.push(e.message);console.error(e)})
 await p.goto(pathToFileURL(process.argv[2]).href)
 await p.click('#endgame')
 await p.fill('#eg-seed','42')
 await p.click('#eg-go')
 await p.waitForSelector('#modal',{state:'hidden'})
 await p.waitForTimeout(1300)
 console.log(await p.innerText('#time'))
 assert.equal(await p.innerText('#time'),'00:25')
 await p.screenshot({path:'Nuwa_field.png'})
 await p.click('#v5')
 for(const [key,idx] of [['entry',112],['upper',132]]){
  await p.selectOption('#flight',key)
  await p.locator('#seek6').evaluate((el,i)=>{el.value=i;el.dispatchEvent(new Event('input'))},idx)
  await p.waitForFunction(i=>document.querySelector('dialog[open] output').innerText.startsWith((i*.04).toFixed(2)),idx)
  await p.screenshot({path:'Nuwa_'+key+'.png'})
 }
 await p.click('#cam6')
 await p.click('#play6')
 await p.waitForTimeout(1200)
 await p.click('#back6')
 assert.equal(await p.innerText('#time'),'00:25')
 assert.deepEqual(errors,[])
 console.log('PASS')
} finally {await browser.close()}
