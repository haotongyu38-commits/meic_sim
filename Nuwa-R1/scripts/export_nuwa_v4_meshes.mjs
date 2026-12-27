// Export the ACTUAL procedural vehicle from Nuwa-R1-V4.zip vehicle.js as colored OBJ meshes.
// Source: our repo's Nuwa-R1/src/vehicle.js (sha256 matches the zip).
// Mapping from three.js vehicle frame (x lateral, y up, z back) to URDF base frame:
//   x_urdf = -z_three (forward), y_urdf = -x_three (left), z_urdf = y_three - 0.121 (up)
// base_link origin is 0.121 m above ground, matching config/robot.profile.yaml and full_field.
import * as THREE from 'three'
import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { createVehicle } from '../src/vehicle.js'

const HERE = path.dirname(fileURLToPath(import.meta.url))
const ROOT = path.resolve(HERE, '../..')
const OUT = path.join(ROOT, 'models/nuwa_r1_v4/meshes')
fs.mkdirSync(OUT, { recursive: true })

const R_URDF = new THREE.Matrix4().set(
  0, 0, -1, 0,
  -1, 0, 0, 0,
  0, 1, 0, -0.121,
  0, 0, 0, 1
)
const R_ONLY = new THREE.Matrix4().set(
  0, 0, -1, 0,
  -1, 0, 0, 0,
  0, 1, 0, 0,
  0, 0, 0, 1
)

const vehicle = createVehicle('red', 'BR')
vehicle.root.updateMatrixWorld(true)
const body = vehicle.root.getObjectByName('prototype')

function collect(meshes, matrix = null, combineWorld = false) {
  // -> map colorHex -> {positions, normals, tris}
  const groups = new Map()
  for (const mesh of meshes) {
    const geom = mesh.geometry
    const pos = geom.attributes.position
    if (!pos) continue
    const col = geom.attributes.color
    const nrm = geom.attributes.normal
    const M = (matrix ? (combineWorld ? matrix.clone().multiply(mesh.matrixWorld) : matrix.clone()) : mesh.matrixWorld.clone())
    const N = new THREE.Matrix3().getNormalMatrix(M)
    for (let i = 0; i + 2 < pos.count; i += 3) {
      // each merged sub-geometry is non-indexed and constant color per triangle
      const c = new THREE.Color()
      if (col) c.fromBufferAttribute(col, i)
      else c.setRGB(0.5, 0.5, 0.5)
      const hex = c.getHexString()
      if (!groups.has(hex)) groups.set(hex, { positions: [], normals: [], faces: [], triangles: 0, color: c.toArray().slice(0, 3) })
      const g = groups.get(hex)
      const base = g.positions.length / 3
      for (let k = 0; k < 3; k++) {
        const p = new THREE.Vector3().fromBufferAttribute(pos, i + k).applyMatrix4(M)
        g.positions.push(p.x, p.y, p.z)
        if (nrm) {
          const n = new THREE.Vector3().fromBufferAttribute(nrm, i + k).applyMatrix3(N).normalize()
          g.normals.push(n.x, n.y, n.z)
        }
      }
      g.faces.push(base + 1, base + 2, base + 3)
      g.triangles++
    }
  }
  return groups
}

function writeObj(name, g) {
  const lines = ['# generated from Nuwa-R1/src/vehicle.js by scripts/export_nuwa_v4_meshes.mjs',
                 '# frame: URDF robot link (x forward, y left, z up); units m']
  for (let i = 0; i < g.positions.length; i += 3) {
    lines.push(`v ${g.positions[i].toFixed(6)} ${g.positions[i + 1].toFixed(6)} ${g.positions[i + 2].toFixed(6)}`)
  }
  for (let i = 0; i < g.normals.length; i += 3) {
    lines.push(`vn ${g.normals[i].toFixed(6)} ${g.normals[i + 1].toFixed(6)} ${g.normals[i + 2].toFixed(6)}`)
  }
  for (let i = 0, vi = 1; i < g.faces.length; i += 3) {
    if (g.normals.length) {
      lines.push(`f ${g.faces[i]}//${vi} ${g.faces[i + 1]}//${vi + 1} ${g.faces[i + 2]}//${vi + 2}`)
      vi += 3
    } else lines.push(`f ${g.faces[i]} ${g.faces[i + 1]} ${g.faces[i + 2]}`)
  }
  const file = `${name}_${g._hex || 'c'}.obj`
  fs.writeFileSync(path.join(OUT, file), lines.join('\n') + '\n')
  return file
}

const manifest = { source: 'Nuwa-R1-V4.zip / Nuwa-R1/src/vehicle.js',
  coordinate_frame: 'URDF robot link: x forward, y left, z up; base_link is 0.121 m above ground',
  mapping: 'x_urdf=-z_three, y_urdf=-x_three, z_urdf=y_three-0.121',
  links: {} }

function addLink(key, groups, translations = 0) {
  const out = []
  for (const [hex, g] of [...groups.entries()].sort((a, b) => b[1].triangles - a[1].triangles)) {
    const g2 = { ...g, _hex: hex }
    out.push({ mesh: path.relative(ROOT, path.join(OUT, writeObj(key, g2))), color_hex: hex,
               rgba: g.color.map(v => Number(v.toFixed(4))), triangles: g.triangles })
  }
  manifest.links[key] = { groups: out }
}

// Body: frame + lift/slides/reach/jaws in their current (initial) pose. This represents the
// actual detailed BR appearance from the zip; drops (invisible) is skipped.
const bodyMeshes = body.children.filter(c => c.isMesh && c.visible)
addLink('base_link', collect(bodyMeshes, R_URDF, true))

// Four swerve modules: fork -> steer link mesh, tyre -> wheel link mesh (local, hub center origin).
const hubGroups = body.children.filter(c => c.isGroup && c.children.some(m => m.name?.startsWith('tyre')))
for (const hub of hubGroups) {
  const x3 = hub.position.x, z3 = hub.position.z
  const xU = -z3, yU = -x3
  const name = `${xU > 0 ? 'front' : 'rear'}_${yU > 0 ? 'left' : 'right'}`
  const fork = hub.children.find(m => m.name?.startsWith('upright'))
  const tyre = hub.children.find(m => m.name?.startsWith('tyre'))
  // local geometry, transform by URDF rotation only (not hub translation: URDF link frame is hub center)
  addLink(`steer_${name}_link`, collect([fork], R_ONLY))
  addLink(`wheel_${name}_link`, collect([tyre], R_ONLY))
}

manifest.note = 'Visual meshes exported from the exact procedural geometry (vertex colors split into material groups). Collision primitives in URDF remain simplified for stable physics.'
fs.writeFileSync(path.join(ROOT, 'models/nuwa_r1_v4/mesh_manifest.json'), JSON.stringify(manifest, null, 2) + '\n')
console.log('wrote', OUT, 'links', Object.keys(manifest.links).length,
            'files', fs.readdirSync(OUT).length)
