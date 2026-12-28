// Export all four original web vehicle variants (red/blue TR/BR) as colored OBJ sets.
// Same approach as export_nuwa_v4_meshes.mjs (vehicle.js geometry at initial state).
import * as THREE from 'three'
import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { createVehicle } from '../src/vehicle.js'

const HERE = path.dirname(fileURLToPath(import.meta.url))
const ROOT = path.resolve(HERE, '../..')
const OUTROOT = path.join(ROOT, 'models/web_vehicles')
const R_URDF = new THREE.Matrix4().set(0,0,-1,0, -1,0,0,0, 0,1,0,-0.121, 0,0,0,1)
const R_ONLY = new THREE.Matrix4().set(0,0,-1,0, -1,0,0,0, 0,1,0,0, 0,0,0,1)

function collect(meshes, matrix = null, combineWorld = false) {
  const groups = new Map()
  for (const mesh of meshes) {
    const geom = mesh.geometry, pos = geom.attributes.position
    if (!pos) continue
    const col = geom.attributes.color, nrm = geom.attributes.normal
    const M = matrix ? (combineWorld ? matrix.clone().multiply(mesh.matrixWorld) : matrix.clone()) : mesh.matrixWorld.clone()
    const N = new THREE.Matrix3().getNormalMatrix(M)
    for (let i = 0; i + 2 < pos.count; i += 3) {
      const c = new THREE.Color()
      if (col) c.fromBufferAttribute(col, i); else c.setRGB(0.5,0.5,0.5)
      const hex = c.getHexString()
      if (!groups.has(hex)) groups.set(hex, {positions:[], normals:[], tris:0})
      const g = groups.get(hex)
      for (let k = 0; k < 3; k++) {
        const p = new THREE.Vector3().fromBufferAttribute(pos, i + k).applyMatrix4(M)
        g.positions.push(p.x, p.y, p.z)
        const n = new THREE.Vector3().fromBufferAttribute(nrm || new THREE.BufferAttribute(new Float32Array(pos.count*3).fill(0),3), i + k).applyMatrix3(N).normalize()
        g.normals.push(n.x, n.y, n.z)
      }
      g.tris++
    }
  }
  return groups
}
function writeObj(name, g) {
  const lines = ['# original Nuwa-R1 web vehicle mesh; URDF link frame x-forward y-left z-up; metres']
  for (let i=0;i<g.positions.length;i+=3) lines.push(`v ${g.positions[i].toFixed(6)} ${g.positions[i+1].toFixed(6)} ${g.positions[i+2].toFixed(6)}`)
  for (let i=0;i<g.normals.length;i+=3) lines.push(`vn ${g.normals[i].toFixed(6)} ${g.normals[i+1].toFixed(6)} ${g.normals[i+2].toFixed(6)}`)
  for (let i=0;i<g.positions.length/3;i+=3) lines.push(`f ${i+1}//${i+1} ${i+2}//${i+2} ${i+3}//${i+3}`)
  const file = path.join(OUTROOT, name)
  fs.writeFileSync(file, lines.join('\n') + '\n')
  return path.relative(OUTROOT, file)
}
const summary = []
for (const side of ['red','blue']) for (const role of ['TR','BR']) {
  const key = `${side}_${role}`
  const dir = path.join(OUTROOT, key)
  fs.mkdirSync(dir, { recursive: true })
  // remove old objs in this dir
  for (const f of fs.readdirSync(dir)) if (f.endsWith('.obj')) fs.unlinkSync(path.join(dir,f))
  const vehicle = createVehicle(side, role)
  vehicle.root.updateMatrixWorld(true)
  const body = vehicle.root.getObjectByName('prototype')
  const manifest = { source: 'Nuwa-R1-V4.zip vehicle.js', side, role, links: {} }
  const addLink = (linkKey, groups) => {
    const out = []
    for (const [hex,g] of [...groups.entries()].sort((a,b)=>b[1].tris-a[1].tris)) {
      const file = writeObj(`${key}/${linkKey}_${hex}.obj`, g)
      out.push({mesh:file, color_hex:hex, triangles:g.tris})
    }
    manifest.links[linkKey] = {groups:out}
  }
  // Split the body into the frame + mechanism links.  At q=0 (web initial
  // handY/handZ/span pose) all mechanism visuals are exactly the previous base visuals.
  const frameMesh = body.children.find(c => c.isMesh && c.name === `${role}-${side}`)
  if (!frameMesh) throw new Error(`frame mesh not found for ${key}`)
  const mechMeshes = body.children.filter(c => c.isMesh && c.visible && c !== frameMesh)
  addLink('base_link', collect([frameMesh], R_URDF, true))
  addLink('lift_link', collect(mechMeshes.filter(m => !(m.name?.startsWith('reach-') || m.name?.startsWith('jaw-'))), R_URDF, true))
  addLink('reach_link', collect(mechMeshes.filter(m => m.name?.startsWith('reach-')), R_URDF, true))
  addLink('jaw_left_link', collect(mechMeshes.filter(m => m.name === 'jaw--1'), R_URDF, true))
  addLink('jaw_right_link', collect(mechMeshes.filter(m => m.name === 'jaw-1'), R_URDF, true))
  const hubs = body.children.filter(c => c.isGroup && c.children.some(m => m.name?.startsWith('tyre')))
  for (const hub of hubs) {
    const x3 = hub.position.x, z3 = hub.position.z
    const xU = -z3, yU = -x3
    const name = `${xU>0?'front':'rear'}_${yU>0?'left':'right'}`
    const fork = hub.children.find(m => m.name?.startsWith('upright'))
    const tyre = hub.children.find(m => m.name?.startsWith('tyre'))
    addLink(`steer_${name}_link`, collect([fork], R_ONLY))
    addLink(`wheel_${name}_link`, collect([tyre], R_ONLY))
  }
  manifest.mechanism_frame_note = 'q=0 equals web initial handY/handZ/span pose; lift/reach/jaws visuals are in base axes.'
  manifest.init_pose = {handY: role === 'BR' ? .416 : .326, handZ: -.168, span: .183}
  fs.writeFileSync(path.join(dir,'mesh_manifest.json'), JSON.stringify(manifest,null,2)+'\n')
  const tris = Object.values(manifest.links).reduce((a,l)=>a+l.groups.reduce((x,g)=>x+g.triangles,0),0)
  summary.push({key, links:Object.keys(manifest.links).length, groups:Object.values(manifest.links).reduce((a,l)=>a+l.groups.length,0), tris})
}
fs.writeFileSync(path.join(OUTROOT,'index.json'), JSON.stringify({source:'Nuwa-R1-V4.zip vehicle.js, all four variants', vehicles:summary},null,2)+'\n')
console.log(JSON.stringify(summary,null,2))
