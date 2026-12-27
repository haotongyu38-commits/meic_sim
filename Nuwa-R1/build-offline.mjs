// Produce a self-contained document that works from file:// without a server.
import {build} from 'vite'
import {readFileSync,writeFileSync} from 'node:fs'
import {gzipSync} from 'node:zlib'
import assert from 'node:assert/strict'

const read=file=>readFileSync(file,'utf8')
const cad='node_modules/occt-import-js/dist/'
const {output}=await build({
  configFile:false, publicDir:false,
  build:{
    write:false, modulePreload:false, cssCodeSplit:false,
    rollupOptions:{input:'src/main.js',output:{format:'iife',inlineDynamicImports:true}}
  }
})
const js=output.filter(item=>item.type==='chunk')
const styles=output.filter(item=>item.fileName.endsWith('.css'))
assert.equal(js.length,1)
assert.equal(styles.length,1)
assert.deepEqual(js[0].dynamicImports,[])

const safe=s=>s.replace(/<\/script/gi,'<\\/script')
const logo='data:image/svg+xml;base64,'+readFileSync('public/logo.svg').toString('base64')
const engine=read(cad+'occt-import-js.js')+'\n;\n'+read('public/step-worker.js')
const binary=gzipSync(readFileSync(cad+'occt-import-js.wasm'),{level:9}).toString('base64')
const notices=['node_modules/three/LICENSE','node_modules/lucide/LICENSE',cad+'license.occt-import-js.txt',cad+'license.occt.txt']
  .map(file=>file+'\n'+read(file)).join('\n\n')
const embedded=[
  '<script type="text/plain" id="nuwa-cad-worker">'+safe(engine)+'</script>',
  '<script type="text/plain" id="nuwa-cad-wasm">'+binary+'</script>',
  '<script type="text/plain" id="licenses">'+safe(notices)+'</script>',
  '<script>'+safe(js[0].code)+'</script>'
].join('\n')
const entry='<script type="module" src="./src/main.js"></script>'
let html=read('index.html')
assert.ok(html.includes(entry))
html=html.replaceAll('./logo.svg',logo)
  .replace('</title>',' · 离线分享版</title>')
  .replace('</head>',()=>'<style>'+styles[0].source+'</style></head>')
  .replace(entry,()=>embedded)
assert.ok(!/<(?:script|link|img)\b[^>]*(?:href|src)="\.\//.test(html))
writeFileSync('Nuwa-R1.html',html)
console.log('Nuwa-R1.html',Buffer.byteLength(html),'bytes')
