import { defineConfig } from 'vite'
import fs from 'node:fs'
import path from 'node:path'
const cadFiles=['occt-import-js.js','occt-import-js.wasm','license.occt-import-js.txt','license.occt.txt']
const src=name=>path.resolve('node_modules/occt-import-js/dist',name)
export default defineConfig({
  base:'./', build:{chunkSizeWarningLimit:1000},
  plugins:[{name:'local-cad',
    configureServer(s){
      s.middlewares.use('/cad',(req,res,next)=>{
        const file=req.url.slice(1)
        if(!cadFiles.includes(file))return next()
        res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.wasm')?'application/wasm':'text/plain')
        fs.createReadStream(src(file)).pipe(res)
      })
    },
    generateBundle(){
      for(const file of cadFiles)this.emitFile({type:'asset',fileName:'cad/'+file,source:fs.readFileSync(src(file))})
      for(const lib of ['lucide','three'])this.emitFile({type:'asset',fileName:lib+'-LICENSE.txt',source:fs.readFileSync('node_modules/'+lib+'/LICENSE')})
    }
  }]
})
