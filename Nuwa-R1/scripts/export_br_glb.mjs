// Export the same BR vehicle (vehicle.js geometry, copied into URDF visuals) as GLB,
// so it can be imported via the original web app's "导入模型" into the zip's full arena.
import * as THREE from 'three'
import { GLTFExporter } from 'three/addons/exporters/GLTFExporter.js'
import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { createVehicle } from '../src/vehicle.js'
const HERE = path.dirname(fileURLToPath(import.meta.url))
const ROOT = path.resolve(HERE, '../..')
const OUT = path.join(ROOT, 'models/nuwa_r1_v4/br_nuwa_v4_visual.glb')
const v = createVehicle('red', 'BR')
// remove the cargo placeholder groups (hidden; not part of the vehicle appearance)
for (const child of [...v.root.children]) {
  if (child.isGroup && ['block', 'cap', 'ball'].includes(child.name)) v.root.remove(child)
}
v.root.updateMatrixWorld(true)
if (typeof globalThis.FileReader === 'undefined') {
  // GLTFExporter only needs readAsArrayBuffer for binary blobs in Node.
  globalThis.FileReader = class {
    readAsArrayBuffer(blob) {
      blob.arrayBuffer().then(b => { this.result = b; this.onloadend?.({ target: this }); this.onload?.({ target: this }) })
    }
    readAsDataURL(blob) {
      blob.arrayBuffer().then(b => {
        this.result = `data:${blob.type || 'application/octet-stream'};base64,${Buffer.from(b).toString('base64')}`
        this.onloadend?.({ target: this }); this.onload?.({ target: this })
      })
    }
  }
}
const exporter = new GLTFExporter()
const buf = await exporter.parseAsync(v.root, { binary: true, onlyVisible: true })
fs.writeFileSync(OUT, Buffer.from(buf))
console.log('wrote', OUT, fs.statSync(OUT).size)
