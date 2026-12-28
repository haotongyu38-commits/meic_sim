// Export original createItem visuals (blocks/caps/ball) for MuJoCo dynamic props.
import * as THREE from 'three'
import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { createItem } from '../src/vehicle.js'

const HERE = path.dirname(fileURLToPath(import.meta.url))
const ROOT = path.resolve(HERE, '../..')
const OUT = path.join(ROOT, 'models/web_items')
fs.mkdirSync(OUT, { recursive: true })
const M = new THREE.Matrix4().set(1,0,0,0, 0,0,-1,0, 0,1,0,0, 0,0,0,1) // web (x,y,z) -> MuJoCo (x,-z,y)

function collect(root) {
  root.updateMatrixWorld(true)
  const groups = new Map()
  root.traverse(o => {
    if (!o.isMesh) return
    const g = o.geometry, pos = g.attributes.position, col = g.attributes.color, nrm = g.attributes.normal
    if (!pos) return
    const world = new THREE.Matrix4().multiplyMatrices(M, o.matrixWorld)
    const nm = new THREE.Matrix3().getNormalMatrix(world)
    const v = new THREE.Vector3(), n = new THREE.Vector3()
    for (let i=0;i<pos.count;i+=3) {
      const c=new THREE.Color(); if (col) c.fromBufferAttribute(col,i); else c.setRGB(.5,.5,.5)
      const hex=c.getHexString(); if(!groups.has(hex)) groups.set(hex,{positions:[],normals:[],tris:0}); const gg=groups.get(hex)
      for(let k=0;k<3;k++){
        v.fromBufferAttribute(pos,i+k).applyMatrix4(world); gg.positions.push(v.x,v.y,v.z)
        if(nrm){n.fromBufferAttribute(nrm,i+k).applyMatrix3(nm).normalize(); gg.normals.push(n.x,n.y,n.z)} else gg.normals.push(0,0,1)
      }
      gg.tris++
    }
  })
  return groups
}
function writeObj(name, g) {
  const lines=['# original Nuwa-R1 createItem mesh; MuJoCo coords x=-? (x,-z,y); metres']
  for(let i=0;i<g.positions.length;i+=3) lines.push(`v ${g.positions[i].toFixed(6)} ${g.positions[i+1].toFixed(6)} ${g.positions[i+2].toFixed(6)}`)
  for(let i=0;i<g.normals.length;i+=3) lines.push(`vn ${g.normals[i].toFixed(6)} ${g.normals[i+1].toFixed(6)} ${g.normals[i+2].toFixed(6)}`)
  for(let i=0;i<g.positions.length/3;i+=3) lines.push(`f ${i+1}//${i+1} ${i+2}//${i+2} ${i+3}//${i+3}`)
  const file=path.join(OUT,name+'.obj'); fs.writeFileSync(file,lines.join('\n')+'\n'); return path.relative(OUT,file)
}
const manifest={source:'Nuwa-R1-V4.zip vehicle.js createItem', coord:'MuJoCo x=x_web, y=-z_web, z=y_web', items:{}}
const jobs=[['block_red',()=>createItem('block','red')],['block_blue',()=>createItem('block','blue')],
  ['ball',()=>createItem('ball','red')]]
for(let o=0;o<6;o++) jobs.push([`cap_o${o}`,()=>createItem('cap','red',o)])
for(const [name,mk] of jobs){
  const groups=collect(mk()); const arr=[]
  for(const [hex,g] of [...groups.entries()].sort((a,b)=>b[1].tris-a[1].tris)){
    arr.push({mesh:writeObj(`${name}_${hex}`,g),hex,tris:g.tris})
  }
  manifest.items[name]={groups:arr}
}
fs.writeFileSync(path.join(OUT,'items_manifest.json'),JSON.stringify(manifest,null,2)+'\n')
console.log('items',Object.keys(manifest.items).length,'groups',Object.values(manifest.items).reduce((a,b)=>a+b.groups.length,0))
