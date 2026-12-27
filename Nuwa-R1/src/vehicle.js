import * as THREE from 'three'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js'

// The module centres and tyre radius match R1's app_chassis_data.c. The lift,
// frame, jaws and BR are an illustrative mechanism, not measured CAD.
const OFFSET = .210
const RADIUS = .054
const PI = Math.PI
const half = PI / 2
const top = [-half, 0, 0]
const front = [0, PI, 0]
const axle = [0, 0, half]
const directions = [-1, 1]
const ink = 0x111925, tyre = 0x1a202a, carbon = 0x2a3440, steel = 0x8295a8
const alloy = 0xc4d0db, white = 0xf3f7fd, amber = 0xffac25
const lamp = new THREE.Color(0x96fbff).multiplyScalar(2.3)
const brake = new THREE.Color(0xff2919).multiplyScalar(2.4)
const paint = side => side === 'blue' ? 0x165bea : 0xea2539
const geometryCache = new Map()
const finish = new THREE.MeshStandardMaterial({
  vertexColors: true, metalness: .21, roughness: .5
})
const cardboard = new THREE.MeshStandardMaterial({
  vertexColors: true, roughness: .78
})
const gold = new THREE.MeshStandardMaterial({
  vertexColors: true, roughness: .32, metalness: .42, emissive: 0x442300
})

// Each rigid subassembly is a single mesh. Author in mm, bake transforms,
// vertex colours and edge details once, then share the geometry.
function assembly(key, draw, material = finish) {
  if (!geometryCache.has(key)) {
    const parts = []
    function part(geo, tint, x, y, z, rot) {
      if (geo.index) geo = geo.toNonIndexed()
      geo.deleteAttribute('uv')
      if (rot) geo.applyMatrix4(new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(...rot)))
      geo.translate(x, y, z)
      const color = new THREE.Color(tint)
      const rgb = new Float32Array(geo.attributes.position.count * 3)
      for (let i = 0; i < rgb.length; i += 3) color.toArray(rgb, i)
      geo.setAttribute('color', new THREE.BufferAttribute(rgb, 3))
      parts.push(geo)
    }
    function box(tint, x, y, z, w, h, d, rot) {
      part(new THREE.BoxGeometry(w, h, d), tint, x, y, z, rot)
    }
    function cyl(tint, x, y, z, r, h, rot, sides = 12) {
      part(new THREE.CylinderGeometry(r, r, h, sides), tint, x, y, z, rot)
    }
    function plate(tint, x, y, z, w, h, depth, r, rot) {
      const u = w / 2, v = h / 2
      const rim = [[-u+r,-v],[u-r,-v],[u,-v+r],[u,v-r],[u-r,v],[-u+r,v],[-u,v-r],[-u,-v+r]]
      const outline = new THREE.Shape(rim.map(([a, b]) => new THREE.Vector2(a, b)))
      const geo = new THREE.ExtrudeGeometry(outline, { depth, bevelEnabled: false })
      part(geo.translate(0, 0, -depth/2), tint, x, y, z, rot)
    }
    function tube(tint, knots, r) {
      const curve = new THREE.CatmullRomCurve3(knots.map(p => new THREE.Vector3(...p)))
      part(new THREE.TubeGeometry(curve, 12, r, 6), tint, 0, 0, 0)
    }
    function print(tint, x, y, z, text, size, rot) {
      const pitch = size * .91
      for (let i = 0; i < text.length; ++i) {
        const [outer, ...holes] = letters[text[i]].map(points =>
          points.map(([a,b]) => new THREE.Vector2((a - 4) * size / 10, (b - 5) * size / 10)))
        const shape = new THREE.Shape(outer)
        shape.holes.push(...holes.map(h => new THREE.Path(h)))
        const glyph = new THREE.ShapeGeometry(shape)
        const offset = (i - (text.length - 1) / 2) * pitch
        part(glyph.translate(offset, 0, 0), tint, x, y, z, rot)
      }
    }
    draw({part, box, cyl, plate, tube, print})
    const merged = mergeGeometries(parts, false).scale(.001, .001, .001)
    merged.computeBoundingSphere()
    geometryCache.set(key, merged)
  }
  const mesh = new THREE.Mesh(geometryCache.get(key), material)
  mesh.name = key
  mesh.castShadow = mesh.receiveShadow = true
  return mesh
}

// Vector stencils preserve the markings at close range without external fonts.
const letters = {
  T: [[[0,10],[8,10],[8,7.6],[5.3,7.6],[5.3,0],[2.7,0],[2.7,7.6],[0,7.6]]],
  R: [[[0,0],[0,10],[6.4,10],[8,8.4],[8,4.9],[6.2,3.5],[8.2,0],[5.2,0],[3.3,3.4],[2.6,3.4],[2.6,0]],
      [[2.6,5.6],[5.3,5.6],[5.3,7.8],[2.6,7.8]]],
  B: [[[0,0],[0,10],[6.4,10],[8,8.4],[8,6],[7,5],[8,4],[8,1.5],[6.4,0]],
      [[2.6,6],[5.3,6],[5.3,8],[2.6,8]],[[2.6,2],[5.3,2],[5.3,4],[2.6,4]]],
  0: [[[0,1.6],[0,8.4],[1.6,10],[6.4,10],[8,8.4],[8,1.6],[6.4,0],[1.6,0]],
      [[2.6,2.2],[5.4,2.2],[5.4,7.8],[2.6,7.8]]],
  1: [[[3,0],[3,7.2],[.9,6.4],[.9,8.6],[4,10],[5.7,10],[5.7,0]]],
  2: [[[0,0],[0,4.6],[1.5,6],[5.4,6],[5.4,7.8],[0,7.8],[0,10],[6.5,10],[8,8.5],[8,5.4],[6.5,3.8],[2.6,3.8],[2.6,2.2],[8,2.2],[8,0]]]
}

/** Centred V4 match props. Cap red face: 0 north, 1 east, 2 south,
 *  3 west, 4 up, 5 down. All four side faces are half red and half blue. */
export function createItem(kind, side = 'red', orientation = 0) {
  const obj = new THREE.Group()
  obj.name = kind
  if (kind === 'ball') {
    obj.add(assembly('stone', ({part}) => {
      part(new THREE.SphereGeometry(104.6, 36, 24), 0xffc334, 0, 0, 0)
      // Curved seams on the six panels of the gold volleyball.
      const p = new THREE.Vector3()
      for (let axis = 0; axis < 3; axis++) for (const s of directions) {
        const points = []
        for (let i = 0; i <= 24; i++) {
          const t = i * PI / 24
          p.set(Math.cos(t), Math.sin(t), s * .35 * Math.sin(2*t)).normalize()
          if (s < 0) p.y *= -1
          points.push(p.clone().multiplyScalar(104).applyEuler(new THREE.Euler(axis * PI/3, 0, 0)))
        }
        part(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points), 24, 1.35, 5), 0xb97916, 0, 0, 0)
      }
    }, gold))
  } else if (kind === 'cap') {
    const cap = assembly('cap', ({part}) => {
      for (const s of directions) {
        part(new RoundedBoxGeometry(200, 100, 200, 1, 1.3), s > 0 ? 0xdf2222 : 0x3200ff, 0, s * 50, 0)
      }
    }, cardboard)
    if (orientation === 5) cap.rotation.x = PI
    else if (orientation !== 4) cap.rotation.set(-half, -orientation * half, 0, 'YXZ')
    obj.add(cap)
  } else {
    obj.add(assembly('block-' + side, ({part}) => {
      part(new RoundedBoxGeometry(350, 350, 350, 1, 3), side === 'blue' ? 0x3200ff : 0xdf2222, 0, 0, 0)
    }, cardboard))
  }
  return obj
}

function makeWheel(side, sign) {
  const hub = new THREE.Group()
  const fork = assembly('upright-' + sign, ({box, cyl}) => {
    cyl(ink, 0, 61, 0, 38, 11)
    for (const s of directions) {
      box(steel, s * 38, 30, 0, 6, 63, 19)
      box(carbon, s * 38, 55, 0, 12, 12, 23)
      cyl(steel, s * 38, 0, 0, 10, 6, axle)
      cyl(ink, s * 42, 0, 0, 6, 3, axle, 6)
    }
    cyl(amber, sign * 44, 39, 1, 6, 2, axle, 8)
  })
  const wheel = assembly('tyre-' + side, ({box, cyl}) => {
    cyl(tyre, 0, 0, 0, 52.5, 57, axle, 24)
    for (const s of directions) {
      cyl(ink, s * 27, 0, 0, 49, 5, axle, 24)
      cyl(alloy, s * 29, 0, 0, 37, 3, axle, 24)
      cyl(carbon, s * 30, 0, 0, 31, 3, axle, 18)
      cyl(paint(side), s * 31, 0, 0, 20, 3, axle)
      for (let j = 0; j < 6; j++) {
        const a = j * PI / 3
        box(steel, s * 32, 26 * Math.cos(a), 26 * Math.sin(a), 2, 14, 6, [a + .2, 0, 0])
      }
    }
    for (let i = 0; i < 20; i++) {
      const a = i * PI / 10
      box(0x26303a, 0, 52 * Math.cos(a), 52 * Math.sin(a), 54, 3.5, 7, [a, 0, 0])
    }
  })
  hub.add(fork, wheel)
  return {hub, wheel}
}

function frame(side, role) {
  const tint = paint(side), builder = role === 'BR'
  const id = builder ? '02' : '01'
  const crest = builder ? 634 : 532
  return assembly(role + '-' + side, ({box, cyl, plate, tube, print}) => {
    // Shock bumper, aluminium spars and the load deck.
    plate(ink, 0, 134, 0, 558, 572, 26, 46, top)
    plate(steel, 0, 151, 0, 579, 592, 14, 48, top)
    plate(carbon, 0, 170, 0, 588, 606, 25, 49, top)
    plate(alloy, 0, 188, 0, 569, 589, 12, 48, top)
    plate(ink, 0, 197, -63, 390, 404, 6, 26, top)
    plate(tint, 0, 201, -63, 336, 354, 3, 20, top)
    // Chevrons identify the mechanical front of an omnidirectional chassis.
    for (const s of directions) {
      for (const z of [-183, -143]) {
        box(white, s * 48, 203.5, z, 109, 1, 17, [0, -s * .45, 0])
      }
      box(ink, s * 175, 200, -65, 14, 8, 330)
      box(alloy, s * 175, 204, -65, 7, 2, 330)
      for (const q of directions) {
        cyl(steel, s * 210, 117, q * 210, 51, 11, null, 16)
        cyl(ink, s * 210, 120, q * 210, 42, 12)
        const ang = s * q * PI / 4
        box(ink, s * 267, 159, q * 271, 63, 44, 32, [0, ang, 0])
      }
    }
    print(white, 0, 204, -24, role, 124, top)
    print(white, 0, 204, 75, id, 34, top)
    plate(ink, 0, 161, -296, 486, 66, 26, 17)
    plate(tint, 0, 159, -309, 449, 50, 11, 12)
    plate(carbon, 0, 164, -316, 213, 41, 7, 7)
    print(white, 0, 164, -320, role + id, 31, front)
    plate(ink, 0, 161, 298, 485, 71, 22, 16)
    plate(tint, 0, 162, 308, 455, 55, 10, 12)
    plate(ink, 0, 162, 315, 225, 36, 9, 9)
    for (let i = -6; i <= 6; i++) box(steel, i*15, 162, 320, 5, 24, 2, [0, 0, -.32])
    // Low battery compartment, exposed cooling louvers and return leads.
    plate(carbon, 0, 259, 221, 408, 134, 139, 16)
    plate(ink, 0, 256, 292, 344, 100, 9, 14)
    plate(steel, 0, 258, 296, 315, 89, 7, 11)
    plate(ink, 0, 258, 302, 289, 75, 8, 9)
    for (let i = -3; i <= 3; i++) box(carbon, 0, 258 + i*9, 307, 266, 4, 5)
    plate(alloy, 0, 327, 223, 384, 119, 7, 14, top)
    plate(ink, 0, 332, 232, 176, 91, 6, 8, top)
    for (let i = -5; i <= 5; i++) box(steel, i*14, 340, 232, 6, 15, 78)
    for (const s of directions) {
      const sideView = [0, s * half, 0]
      // Boxed side sills, vented fairings and number plates.
      plate(ink, s * 285, 171, -6, 488, 91, 27, 16, sideView)
      plate(white, s * 299, 178, -6, 457, 89, 10, 18, sideView)
      plate(tint, s * 306, 178, -81, 286, 82, 6, 14, sideView)
      print(white, s * 310, 179, -86, role + id, 51, sideView)
      for (let i = 0; i < 6; i++) {
        box(carbon, s * 305, 179, 88 + i * 19, 4, 53, 9, [-.35, 0, 0])
      }
      plate(white, s * 242, 215, -73, 82, 367, 39, 19, top)
      plate(tint, s * 242, 236, -122, 69, 255, 8, 14, top)
      plate(carbon, s * 242, 237, 54, 68, 94, 10, 9, top)
      for (let i = 0; i < 5; ++i) box(steel, s * 242, 242, 27 + 14 * i, 50, 5, 6)
      for (const z of [-193, -166, -139]) box(white, s * 242, 241, z, 61, 3, 13, [0, -s * .31, 0])
      for (const z of [-229, -17]) cyl(steel, s * 242, 243, z, 6, 6, null, 6)
      plate(ink, s * 177, 161, -315, 87, 43, 12, 10)
      plate(lamp, s * 177, 164, -322, 69, 16, 4, 5)
      box(amber, s * 177, 147, -322, 55, 4, 4)
      plate(ink, s * 172, 162, 313, 89, 39, 9, 8)
      for (let i = -1; i <= 1; ++i) box(brake, s * (172 + 22 * i), 162, 319, 14, 27, 4)

      // Extrusion columns, black guide tracks, cross braces and pulley drums.
      const height = crest - 190, mid = 190 + height/2
      plate(ink, s * 224, 216, 201, 90, 154, 48, 16, top)
      box(steel, s * 221, mid, 184, 55, height, 60)
      box(ink, s * 221, mid, 154, 40, height, 7)
      box(alloy, s * 221, mid, 150, 12, height, 7)
      box(alloy, s * 248, mid, 184, 8, height, 56)
      box(ink, s * 252, mid, 184, 3, height, 14)
      cyl(steel, s * 184, mid, 171, 10, height)
      cyl(ink, s * 232, mid, 222, 11, height)
      cyl(tint, s * 232, 276, 222, 13, 52)
      box(carbon, s * 248, 304, 117, 24, 234, 27, [.57, 0, 0])
      box(tint, s * 261, 304, 117, 5, 230, 16, [.57, 0, 0])
      for (const y of [245, 363]) cyl(alloy, s * 266, y, 117 + (y - 304) * .64, 7, 8, axle, 6)
      box(ink, s * 221, crest - 8, 184, 68, 54, 86)
      cyl(tint, s * 259, crest - 6, 189, 27, 19, axle, 18)
      cyl(steel, s * 271, crest - 6, 189, 15, 7, axle)
      cyl(ink, s * 276, crest - 6, 189, 8, 6, axle, 6)
      tube(ink, [[s*224,232,248],[s*232,289,263],[s*177,357,250],[s*125,322,246]], 9)
      tube(s > 0 ? amber : tint, [[s*224,232,266],[s*231,290,276],[s*168,365,263],[s*111,323,246]], 6)
      if (builder) {
        box(carbon, s * 170, mid, 192, 26, height, 36)
        box(amber, s * 170, mid, 171, 14, height, 7)
        cyl(steel, s * 170, 361, 197, 20, 98)
        plate(ink, s * 260, 477, 189, 94, 253, 17, 12, sideView)
        plate(white, s * 270, 486, 189, 82, 231, 8, 9, sideView)
        plate(tint, s * 276, 525, 189, 82, 153, 6, 8, sideView)
        print(white, s * 280, 525, 189, id, 62, [0, s * half, half])
        for (let i = 0; i < 3; ++i) box(ink, s * 276, 389 + 20*i, 189, 5, 9, 62, [.18,0,0])
      }
    }
    // Rear identification panel and perception bar.
    const badge = crest - 72
    plate(ink, 0, badge, 206, 410, 159, 72, 22)
    plate(white, 0, badge, 244, 417, 143, 12, 20)
    plate(tint, -69, badge, 253, 253, 138, 9, 15)
    print(white, -76, badge, 258, role, 98)
    print(ink, 128, badge + 9, 251, id, 61)
    for (let i = 0; i < 4; ++i) box(tint, 92 + i * 24, badge - 40, 252, 15, 17, 3, [0, 0, -.32])
    plate(tint, 0, badge, 166, 388, 131, 12, 16)
    print(white, 0, badge, 159, role, 88, front)
    plate(white, 0, crest, 190, 442, 112, 26, 16, top)
    plate(tint, 0, crest + 15, 190, 378, 89, 9, 14, top)
    plate(ink, 0, crest - 11, 140, 288, 48, 51, 12)
    for (const s of directions) {
      box(lamp, s * 97, crest - 11, 113, 55, 11, 5)
      cyl(steel, s * 33, crest - 11, 110, 19, 13, top)
      cyl(ink, s * 33, crest - 11, 103, 14, 9, top)
      cyl(0x2c679d, s * 33, crest - 11, 97, 8, 5, top)
    }
    // A low LiDAR puck on TR, two optical sensors on BR.
    for (const x of builder ? [-35, 35] : [0]) {
      const r = builder ? 28 : 42, h = builder ? 10 : 20
      cyl(ink, x, crest + 22, 197, r + 4, 15, null, 20)
      cyl(steel, x, crest + 32, 197, r, 10, null, 20)
      cyl(ink, x, crest + 36 + h / 2, 197, r - 3, h, null, 20)
      cyl(lamp, x, crest + 34 + h, 197, r - 2, 5, null, 20)
      cyl(carbon, x, crest + 41 + h, 197, r, 9, null, 20)
    }
    cyl(amber, 136, crest + 23, 193, 29, 10)
    cyl(ink, 136, crest + 33, 193, 15, 11)
    cyl(0xf02020, 136, crest + 45, 193, 22, 15, null, 18)
    print(white, -126, crest + 21, 192, id, 49, top)
  })
}

function makeLift(body, side, role) {
  const tint = paint(side)
  const innerRails = assembly('telescopic', ({box}) => {
    for (const s of directions) {
      box(alloy, s * 212, 500, 138, 31, 1000, 20)
      box(carbon, s * 212, 500, 129, 14, 1000, 7)
    }
  })
  const lift = assembly('lift-' + side + role, ({box, cyl, plate}) => {
    for (const s of directions) {
      const face = [0, s * half, 0]
      box(ink, s * 219, 0, 125, 62, 78, 32)
      box(steel, s * 237, 0, 94, 44, 53, 52)
      plate(ink, s * 232, 0, -70, 396, 58, 43, 13, face)
      plate(tint, s * 255, 0, -70, 374, 55, 9, 10, face)
      plate(white, s * 262, 0, -138, 218, 49, 7, 10, face)
      for (let j = 0; j < 4; ++j) {
        box(ink, s * 266, 0, -203+j*25, 4, 39, 12, [-.4, 0, 0])
      }
      for (const z of [-239, 99]) cyl(alloy, s * 266, 0, z, 7, 9, axle, 6)
      box(steel, s * 231, 27, -69, 35, 8, 366)
      box(carbon, s * 231, 30, -69, 12, 5, 343)
      if (role === 'BR') box(amber, s * 231, 34, -69, 6, 4, 332)
    }
  })
  const slides = assembly('slides', ({box}) => {
    for (const s of directions) {
      box(alloy, s * 234, 0, 500, 27, 32, 1000)
      box(ink, s * 248, 0, 500, 5, 12, 1000)
    }
  })
  const drops = assembly('drops', ({box}) => {
    for (const s of directions) {
      box(carbon, s * 234, 500, 0, 29, 1000, 58)
      box(steel, s * 249, 500, 0, 4, 1000, 23)
    }
  })
  const reach = assembly('reach-' + side, ({box, cyl, plate}) => {
    for (const s of directions) {
      const face = [0, s * half, 0]
      plate(tint, s * 234, -40, 0, 105, 146, 43, 15, face)
      plate(white, s * 258, -40, 0, 95, 120, 9, 12, face)
      cyl(carbon, s * 265, -63, 0, 32, 16, axle, 18)
      cyl(steel, s * 275, -63, 0, 19, 6, axle)
      cyl(ink, s * 279, -63, 0, 10, 6, axle, 6)
      box(amber, s * 234, -37, -55, 30, 13, 9)
    }
  })
  const jaws = directions.map(s => assembly('jaw-' + s, ({box, cyl, plate}) => {
    plate(ink, s * 27, 0, 0, 156, 99, 20, 13, [0, s * half, 0])
    box(steel, s * 71, 0, 0, 79, 24, 24)
    for (const z of [-44, 44]) {
      cyl(amber, s * 13, 0, z, 21, 17, axle)
      cyl(tyre, s * 6, 0, z, 28, 12, axle)
    }
  }))
  body.add(innerRails, lift, slides, drops, reach, ...jaws)
  return (height, depth, radius) => {
    const y = THREE.MathUtils.clamp(height, .245, 1.06)
    innerRails.position.y = .218
    innerRails.scale.y = y - .153
    lift.position.y = slides.position.y = y + .063
    const z = THREE.MathUtils.clamp(depth, -.586, -.065)
    const drop = Math.max(0, y - height) * THREE.MathUtils.smoothstep(-z, .42, .51)
    slides.position.z = z
    slides.scale.z = -z - .03
    drops.visible = drop > .001
    drops.position.set(0, lift.position.y - drop, z)
    drops.scale.y = Math.max(.0001, drop)
    reach.position.set(0, lift.position.y - drop, z)
    for (let j = 0; j < jaws.length; j++) {
      jaws[j].position.set(directions[j] * radius, y - drop, z)
    }
  }
}

function steer({hub, wheel}, localX, localZ, omega, dt) {
  // Add the local tangential component for each module. Nearest-axis
  // steering allows reversal without turning the module through 180°.
  const vx = localX + omega * hub.position.z
  const vz = localZ - omega * hub.position.x
  if (Math.abs(vx) + Math.abs(vz) < .001) return
  const a = Math.atan2(-vx, -vz) - hub.rotation.y
  const shortest = Math.atan2(Math.sin(2 * a), Math.cos(2 * a)) / 2
  const limit = 2 * PI * dt
  hub.rotation.y += THREE.MathUtils.clamp(shortest, -limit, limit)
  const speed = -vx * Math.sin(hub.rotation.y) - vz * Math.cos(hub.rotation.y)
  wheel.rotation.x = (wheel.rotation.x - speed * dt / RADIUS) % (2 * PI)
}

const diameter = kind => kind === 'block' ? .35 : kind === 'ball' ? .21 : .20
const smooth = t => THREE.MathUtils.smoothstep(t, 0, 1)
const lerp = THREE.MathUtils.lerp
const deck = .204

export function createVehicle(side, role) {
  const root = new THREE.Group(), body = new THREE.Group()
  const builder = role === 'BR'
  root.name = side + '-' + role
  body.name = 'prototype'
  root.add(body)
  body.add(frame(side, role))
  const wheels = []
  for (const z of directions) for (const x of directions) {
    const module = makeWheel(side, x)
    module.hub.position.set(x * OFFSET, RADIUS, z * OFFSET)
    wheels.push(module)
    body.add(module.hub)
  }
  const moveLift = makeLift(body, side, role)
  // Objects stay attached to root when the prototype is replaced with CAD.
  const slots = Array.from({ length: builder ? 2 : 3 }, () => {
    const slot = {
      block: createItem('block', side), cap: createItem('cap', side, side === 'red' ? 4 : 5),
      ball: createItem('ball', side)
    }
    for (const prop of Object.values(slot)) {
      prop.visible = false
      prop.position.y = .38
      root.add(prop)
    }
    return slot
  })
  let lastCount = 0, source = null, pickup = null
  const upright = new THREE.Quaternion()
  const pickupOrientation = new THREE.Euler(0, 0, 0, 'YXZ')
  let handY = builder ? .416 : .326, handZ = -.168, span = .183
  moveLift(handY, handZ, span)
  function update(state, dt = 0) {
    const { vx = 0, vz = 0, omega = 0, yaw = 0, progress = 0, focus, cargo = [] } = state
    const cos = Math.cos(yaw), sin = Math.sin(yaw)
    const localX = vx * cos - vz * sin, localZ = vx * sin + vz * cos
    for (const module of wheels) steer(module, localX, localZ, omega, dt)
    const kind = state.task?.kind
    const pass = kind === 'pass', unload = kind === 'transfer'
    const place = kind === 'place' || kind === 'placeBall'
    const flip = kind === 'flip'
    const toField = place || pass || unload
    const dist = focus ? Math.hypot(focus.x - state.x, focus.z - state.z) : 0
    const radius = kind === 'ball' || kind === 'receiveBall' ? .105
      : kind === 'cap' || flip || (kind === 'load' && state.task.item[0] === 'cap') ? .10 : .175
    const stack = focus?.parts?.length || 0
    let targetY = (focus?.y || 0) + radius
    if (place || flip) {
      targetY = kind === 'placeBall' ? .861 :
        (focus?.level === 2 ? .9 : .6) - root.position.y +
        Math.min(2, stack) * .35 + (stack >= 2 ? .10 : .175)
    } else if (kind === 'ball') targetY = .561
    else if (pass || kind === 'receiveBall') targetY = .46
    const stroke = smooth(progress / .82)
    const depth = -Math.min(.586, Math.max(.10, dist))
    // Retain the source across the exact tick where the engine removes the
    // prop from storage. Lift before retracting to clear cargo already aboard.
    if (cargo.length > lastCount && source) pickup = { ...source, elapsed: 0, first: lastCount }
    if (cargo.length < lastCount || state.action === '准备就绪') pickup = null
    lastCount = cargo.length
    source = focus && !toField && !flip ? {
      x: focus.x, z: focus.z, base: targetY - radius,
      orientation: focus.orientation ?? 1
    } : null
    if (pickup) {
      pickup.elapsed += dt
      if (pickup.elapsed >= .29) pickup = null
    }
    let y = deck, gripY = builder ? .416 : .326, gripZ = -.168, grip = .183
    // BR consumes the head of its queue first. Stack that piece on top.
    const releaseIndex = builder ? cargo.length - 1 : 0
    for (let i = 0; i < slots.length; ++i) {
      const slot = slots[i], type = cargo[builder ? cargo.length - 1 - i : i]
      slot.block.visible = type === 'block'
      slot.cap.visible = type === 'cap'
      slot.ball.visible = type === 'ball'
      if (!type) continue
      const r = diameter(type) / 2
      const item = slot[type]
      let itemX = 0, itemY = y + r, itemZ = -.065
      item.quaternion.identity()
      const active = toField && (unload || i === releaseIndex)
      if (active) {
        const end = unload ? itemY - deck : targetY
        const arc = Math.max(itemY, end) + .085
        itemY = lerp(lerp(itemY, arc, smooth(progress/.33)), end, smooth((progress-.62)/.34))
        itemZ = lerp(itemZ, depth, smooth((progress-.16)/.58))
      } else if (pickup && i >= pickup.first) {
        const t = pickup.elapsed / .29, slide = smooth((t-.15)/.75)
        const dx = pickup.x - state.x, dz = pickup.z - state.z
        itemX = lerp(dx * cos - dz * sin, 0, slide)
        itemZ = lerp(dx * sin + dz * cos, itemZ, slide)
        itemY = lerp(pickup.base + r + (builder ? y-deck : 0), itemY, smooth(t/.58)) + .087 * Math.sin(PI*t)
        if (type === 'cap') {
          pickupOrientation.set(side === 'blue' ? half : -half, -yaw - pickup.orientation * half, 0)
          item.quaternion.setFromEuler(pickupOrientation).slerp(upright, smooth(t))
        }
      }
      item.position.set(itemX, itemY, itemZ)
      if (!toField || active) {
        gripY = itemY
        gripZ = itemZ
        grip = r + (active ? .036 * smooth((progress-.85)/.14) : 0)
      }
      y += 2 * r
    }
    if (focus && !toField) {
      gripY = lerp(gripY, targetY, stroke) + (flip ? .12 * Math.sin(progress * PI) : 0)
      gripZ = lerp(gripZ, depth, stroke)
      grip = lerp(grip, radius + .019 * (1 - smooth((progress-.66)/.26)), stroke)
    }
    const damping = 1 - Math.exp(-dt * 25)
    handY = lerp(handY, gripY, damping)
    handZ = lerp(handZ, gripZ, damping)
    span = lerp(span, grip, damping)
    moveLift(handY, handZ, span)
  }
  return {root, body, update}
}
