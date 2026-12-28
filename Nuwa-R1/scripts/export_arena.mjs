// Export the web-buildArena scene (textures + baked OBJ per material) for MuJoCo.
import { chromium } from 'playwright-core'
import http from 'node:http'
import fs from 'node:fs/promises'
import path from 'node:path'
const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), '../..')
const OUT = path.join(ROOT, 'models/web_arena')
const TEX = path.join(OUT, 'textures')
await fs.mkdir(TEX,{recursive:true})
const MIME={'.html':'text/html','.js':'text/javascript','.mjs':'text/javascript','.json':'application/json','.png':'image/png','.jpg':'image/jpeg','.svg':'image/svg+xml'}
const server=http.createServer(async(req,res)=>{try{let u=new URL(req.url,'http://x').pathname; let f=path.join(ROOT,decodeURIComponent(u)); if(!f.startsWith(ROOT)){res.writeHead(403);res.end();return} let data=await fs.readFile(f); res.writeHead(200,{'content-type':MIME[path.extname(f)]||'application/octet-stream'}); res.end(data)}catch(e){res.writeHead(404);res.end('nf')}})
await new Promise(r=>server.listen(0,'127.0.0.1',r)); const port=server.address().port
const browser=await chromium.launch({channel:'chrome',headless:true}); const page=await browser.newPage({viewport:{width:1000,height:700}})
page.on('pageerror',e=>console.log('PAGEERROR',e.message.slice(0,300))); page.on('console',m=>{if(m.type()==='error')console.log('CONSOLE',m.text().slice(0,200))})
await page.goto(`http://127.0.0.1:${port}/Nuwa-R1/scripts/arena_export.html`)
await page.waitForFunction(()=>window.__arena_export, {timeout:120000})
const data=await page.evaluate(()=>window.__arena_export)
if(data.error){console.error(data.error); await browser.close(); server.close(); process.exit(1)}
const texMap={}
for (const t of data.textures){
  if(!t.dataUrl){console.log('no dataurl',t.id);continue}
  const key='tex_'+t.id.replace(/-/g,'').slice(0,10)
  const b64=t.dataUrl.split(',')[1]
  const file=path.join(TEX,key+'.png')
  await fs.writeFile(file, Buffer.from(b64,'base64'))
  texMap[key]={file:path.relative(OUT,file),width:t.width,height:t.height,flipY:t.flipY,key,id:t.id}
  console.log('texture',key,t.width+'x'+t.height,Buffer.from(b64,'base64').length)
}
const manifest={source:'Nuwa-R1-V4.zip / Nuwa-R1/src/arena.js buildArena(scene) (rig excluded)',coord:'MuJoCo x = web x, y = -web z, z = web y',groups:[],textures:texMap,stats:data.stats}
for(const g of data.groups){
  const file=path.join(OUT,g.name+'.obj'); await fs.writeFile(file,g.obj)
  const tex=g.map?texMap[g.map]:null
  manifest.groups.push({name:g.name,file:path.relative(OUT,file),hex:g.hex,map:tex?tex.key:null,basic:g.basic,materialType:g.materialType,tris:g.tris})
}
await fs.writeFile(path.join(OUT,'arena_manifest.json'),JSON.stringify(manifest,null,2)+'\n')
console.log(JSON.stringify(manifest.stats,null,2))
console.log('groups',manifest.groups.length,'textures',Object.keys(manifest.textures).length)
await browser.close(); server.close()
