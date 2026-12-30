// How things look: light, materials, and geometry built from the simulator's plain shapes.
// Metres, Z up, same frame as the simulator.
import * as THREE from 'three'
import { RoundedBoxGeometry } from './vendor/RoundedBoxGeometry.js'
import { mergeGeometries } from './vendor/BufferGeometryUtils.js'

const { SRGBColorSpace, Vector3, Matrix4, Quaternion } = THREE
const srgb = c => new THREE.Color().setRGB(c[0], c[1], c[2], SRGBColorSpace)
const paint = (color, roughness, metalness = 0, more) =>
  new THREE.MeshStandardMaterial({ color, roughness, metalness, ...more })
const CASTS = 1 // layer of everything that darkens the desk under it

export const quat = q => new Quaternion(q[1], q[2], q[3], q[0])
export const poseOf = g => new Matrix4().compose(new Vector3(...g.pos), quat(g.quat), new Vector3(1, 1, 1))

function mesh(geometry, material, { cast = true, receive = true } = {}) {
  const m = new THREE.Mesh(geometry, material)
  m.castShadow = cast
  m.receiveShadow = receive
  if (cast) m.layers.enable(CASTS)
  return m
}

/** Smooth normals across shallow edges and keep sharp ones sharp. */
export function crease(pos, index, limit = Math.cos(0.6)) {
  const faces = index.length / 3, sum = new Float32Array(index.length), unit = new Float32Array(index.length)
  const a = new Vector3(), b = new Vector3(), c = new Vector3()
  for (let f = 0; f < faces; f++) {
    a.fromArray(pos, 3 * index[3 * f]); b.fromArray(pos, 3 * index[3 * f + 1]); c.fromArray(pos, 3 * index[3 * f + 2])
    b.sub(a).cross(c.sub(a)).toArray(sum, 3 * f)
    b.normalize().toArray(unit, 3 * f)
  }
  const start = new Uint32Array(pos.length / 3 + 1), corners = new Uint32Array(index.length)
  for (const v of index) start[v + 1]++
  for (let v = 1; v < start.length; v++) start[v] += start[v - 1]
  const fill = start.slice()
  index.forEach((v, k) => { corners[fill[v]++] = k })
  const position = [], normal = [], out = new Uint32Array(index.length)
  for (let v = 0; v < start.length - 1; v++) {
    const first = position.length / 3
    for (let i = start[v]; i < start[v + 1]; i++) {
      const f = 3 * Math.floor(corners[i] / 3)
      a.set(0, 0, 0)
      for (let j = start[v]; j < start[v + 1]; j++) {
        const g = 3 * Math.floor(corners[j] / 3)
        if (unit[f] * unit[g] + unit[f + 1] * unit[g + 1] + unit[f + 2] * unit[g + 2] > limit) {
          a.x += sum[g]; a.y += sum[g + 1]; a.z += sum[g + 2]
        }
      }
      a.normalize()
      let k = first
      while (k < position.length / 3 && normal[3 * k] * a.x + normal[3 * k + 1] * a.y + normal[3 * k + 2] * a.z < 0.9995) k++
      if (k === position.length / 3) {
        position.push(pos[3 * v], pos[3 * v + 1], pos[3 * v + 2])
        normal.push(a.x, a.y, a.z)
      }
      out[corners[i]] = k
    }
  }
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.Float32BufferAttribute(position, 3))
  g.setAttribute('normal', new THREE.Float32BufferAttribute(normal, 3))
  g.setIndex(new THREE.BufferAttribute(out, 1))
  return g
}

/** The same for a three.js shape, after joining corners that meet. */
function soft(shape, limit) {
  const { position } = shape.attributes, order = shape.index?.array ?? Array(position.count).keys()
  const ids = new Map(), pos = [], index = [], v = new Vector3()
  for (const i of order) {
    const id = v.fromBufferAttribute(position, i).toArray().map(x => Math.round(x * 1e6)).join()
    if (!ids.has(id)) { ids.set(id, ids.size); pos.push(v.x, v.y, v.z) }
    index.push(ids.get(id))
  }
  const whole = index.filter((_, k) => { const [a, b, c] = index.slice(k - k % 3, k - k % 3 + 3); return a !== b && b !== c && a !== c })
  return crease(pos, whole, limit)
}

/** One arm link: every part merged into one plastic and one metal mesh, coloured per vertex. */
export function link(geoms, meshes) {
  const root = new THREE.Group(), piles = { plastic: [], metal: [] }
  for (const g of geoms) {
    const [r, green, b] = g.rgba, brass = r > 0.8 && green > 0.6 && b < 0.4
    const steel = Math.max(r, green, b) - Math.min(r, green, b) < 0.08 && r > 0.21 && r < 0.5
    const color = brass ? srgb(g.rgba) : steel ? srgb([r + 0.25, green + 0.25, b + 0.25]) : srgb(g.rgba)
    const part = meshes.get(g.mesh).clone().applyMatrix4(poseOf(g)), n = part.attributes.position.count
    const colors = new Float32Array(3 * n)
    for (let i = 0; i < n; i++) color.toArray(colors, 3 * i)
    part.setAttribute('color', new THREE.BufferAttribute(colors, 3))
    piles[brass || steel ? 'metal' : 'plastic'].push(part)
  }
  const look = { plastic: [0.5, 0], metal: [0.36, 0.9] }
  for (const [kind, parts] of Object.entries(piles)) {
    if (parts.length) root.add(mesh(mergeGeometries(parts), paint(0xffffff, ...look[kind], { vertexColors: true })))
  }
  return root
}

const upright = g => g.rotateX(Math.PI / 2) // three.js turns things about Y, the simulator about Z

function plain({ type, size: [a, b, c] }) {
  if (type === 'box') return new RoundedBoxGeometry(2 * a, 2 * b, 2 * c, 4, Math.min(0.0016, a, b, c))
  if (type === 'sphere') return new THREE.SphereGeometry(a, 48, 32)
  if (type === 'capsule') return upright(new THREE.CapsuleGeometry(a, 2 * b, 12, 32))
  const r = Math.min(0.0016, b / 2)
  const side = [[0, -b], [a - r, -b], [a - r * 0.3, -b + r * 0.3], [a, -b + r], [a, b - r], [a - r * 0.3, b - r * 0.3], [a - r, b], [0, b]]
  return upright(soft(new THREE.LatheGeometry(side.map(p => new THREE.Vector2(...p)), 64)))
}

/** The simulator makes a cup from a ring of flat panels. Turn that back into one round cup. */
function cup(geoms) {
  const wall = geoms[0], up = new Vector3(0, 0, 1).applyQuaternion(quat(wall.quat))
  const lean = Math.hypot(up.x, up.y), [t, , half] = wall.size
  const mid = Math.hypot(wall.pos[0], wall.pos[1]), h = 2 * wall.pos[2]
  const top = mid + lean * half + t, low = mid - lean * half + t
  const side = [[0, 0], [low - 0.002, 0], [low - 0.0005, 0.0006], [low, 0.002], [top, h - t], [top - 0.3 * t, h - 0.3 * t],
    [top - t, h], [top - 1.7 * t, h - 0.3 * t], [top - 2 * t, h - t], [low - 2 * t, 0.005], [low - 2 * t - 0.002, 0.003], [0, 0.003]]
  const parts = [upright(soft(new THREE.LatheGeometry(side.map(p => new THREE.Vector2(...p)), 72)))]
  const handle = geoms.slice(1).filter(g => g.type === 'box' && Math.abs(g.quat[0]) > 0.999 && g.size[1] > 0.004 && g.pos[0] > top)
  if (handle.length) {
    const out = Math.max(...handle.map(g => g.pos[0])), zs = handle.map(g => g.pos[2])
    const lo = Math.min(...zs), hi = Math.max(...zs), x = top - t
    const path = new THREE.CatmullRomCurve3([[x, hi], [out - 0.006, hi], [out, hi - 0.01], [out, lo + 0.012], [out - 0.008, lo], [x, lo]]
      .map(([px, pz]) => new Vector3(px, 0, pz)))
    parts.push(new THREE.TubeGeometry(path, 48, 0.0048, 16).deleteAttribute('uv'))
  }
  return mergeGeometries(parts)
}

export function object(geoms) {
  const root = new THREE.Group(), material = paint(srgb(geoms[0].rgba), 0.6)
  if (geoms.length > 12) root.add(mesh(cup(geoms), material))
  else for (const g of geoms) root.add(mesh(plain(g).applyMatrix4(poseOf(g)), material))
  return root
}

/** Flat slab with round corners, standing on z = 0. */
function plate(w, d, h, r, bevel, { hole, fine = 3 } = {}) {
  const round = (s, x0, y0, x1, y1, q) => {
    s.moveTo(x0 + q, y0)
    s.lineTo(x1 - q, y0); s.absarc(x1 - q, y0 + q, q, -Math.PI / 2, 0)
    s.lineTo(x1, y1 - q); s.absarc(x1 - q, y1 - q, q, 0, Math.PI / 2)
    s.lineTo(x0 + q, y1); s.absarc(x0 + q, y1 - q, q, Math.PI / 2, Math.PI)
    s.lineTo(x0, y0 + q); s.absarc(x0 + q, y0 + q, q, Math.PI, 1.5 * Math.PI)
    return s
  }
  const x = w / 2 - bevel, y = d / 2 - bevel, shape = round(new THREE.Shape(), -x, -y, x, y, r)
  if (hole) shape.holes.push(round(new THREE.Path(), ...hole, 0.002))
  const g = new THREE.ExtrudeGeometry(shape, { depth: h - 2 * bevel, bevelThickness: bevel, bevelSize: bevel, bevelSegments: fine, curveSegments: 4 * fine })
  return soft(g.translate(0, 0, bevel), Math.cos(0.7))
}

const span = g => ({ x0: g.pos[0] - g.size[0], x1: g.pos[0] + g.size[0], y0: g.pos[1] - g.size[1], y1: g.pos[1] + g.size[1], z0: g.pos[2] - g.size[2], z1: g.pos[2] + g.size[2] })
const LEGENDS = { caps: 'caps lock', rshift: 'shift', ctrl: 'control', opt: 'option', ropt: 'option', cmd: 'command', rcmd: 'command', space: '', power: '', left: '◀', right: '▶', up: '▲', down: '▼' }

/** Keys share one picture of the whole keyboard, so all of them are one draw call. */
function keyboard(keys, field) {
  const scale = 7400, canvas = document.createElement('canvas'), c = canvas.getContext('2d')
  const w = field.x1 - field.x0, d = field.y1 - field.y0
  canvas.width = w * scale; canvas.height = d * scale
  c.fillStyle = '#17181a'; c.fillRect(0, 0, canvas.width, canvas.height)
  c.fillStyle = '#e9eaea'; c.textAlign = 'center'; c.textBaseline = 'middle'
  const caps = new THREE.BatchedMesh(keys.length, 40000, 80000, paint(0xffffff, 0.62))
  for (const k of keys) {
    const [hx, hy, hz] = k.size, text = LEGENDS[k.name] ?? (k.name.length === 1 ? k.name.toUpperCase() : k.name)
    const arrow = '◀▶▲▼'.includes(text)
    c.font = `500 ${text.length === 1 ? (arrow ? 22 : 46) : 25}px system-ui, sans-serif`
    if (text) c.fillText(text, (k.x - field.x0) * scale, (field.y1 - k.y) * scale + 2)
    const g = plate(2 * hx, 2 * hy, 2 * hz, 0.0016, 0.0002, { fine: 1 }).translate(0, 0, -hz)
    const { position } = g.attributes, uv = new THREE.Float32BufferAttribute(2 * position.count, 2)
    for (let i = 0; i < position.count; i++) uv.setXY(i, (k.x + position.getX(i) - field.x0) / w, (k.y + position.getY(i) - field.y0) / d)
    g.setAttribute('uv', uv)
    k.id = caps.addInstance(caps.addGeometry(g))
  }
  caps.material.map = new THREE.CanvasTexture(canvas)
  caps.material.map.colorSpace = SRGBColorSpace
  caps.material.map.anisotropy = 16
  caps.receiveShadow = true
  caps.frustumCulled = false
  return caps
}

/** A 16-inch laptop with the simulator's outer size, key field and hinge. keys: [{name, size, x, y}] */
export function laptop(baseGeoms, lidGeoms, keys) {
  const grey = paint(0x85898e, 0.4, 0.85), black = paint(0x060607, 0.35), base = new THREE.Group(), lid = new THREE.Group()
  const slabs = baseGeoms.map(span), all = key => slabs.map(s => s[key])
  const w = 2 * Math.max(...all('x1')), d = 2 * Math.max(...all('y1')), z0 = Math.min(...all('z0'))
  const deck = slabs.filter(s => s.z0 > z0 + 0.004 && s.z1 - s.z0 > 0.001), top = Math.max(...deck.map(s => s.z1))
  const left = deck.find(s => s.x1 < 0), right = deck.find(s => s.x0 > 0), pad = slabs.find(s => s.z1 - s.z0 < 0.001)
  const field = { x0: left.x1, x1: right.x0, y0: left.y0, y1: left.y1 }
  const well = plate(field.x1 - field.x0 + 0.004, field.y1 - field.y0 + 0.004, 0.001, 0.002, 0.0002)
  base.add(mesh(plate(w, d, top - z0, 0.011, 0.0011, { hole: [field.x0, field.y0, field.x1, field.y1] }).translate(0, 0, z0), grey))
  base.add(mesh(well.translate((field.x0 + field.x1) / 2, (field.y0 + field.y1) / 2, top - 0.0036), black))
  const track = new THREE.Mesh(plate(pad.x1 - pad.x0, pad.y1 - pad.y0, 0.0004, 0.005, 0.0002), paint(0x8d9196, 0.33, 0.8))
  track.position.set((pad.x0 + pad.x1) / 2, (pad.y0 + pad.y1) / 2, top - 0.0002)
  track.receiveShadow = true
  base.add(track)

  const [shell, glass] = lidGeoms, h = 2 * shell.size[2], thick = 2 * shell.size[1]
  const stand = g => g.rotateX(Math.PI / 2).translate(0, 0, shell.pos[2]) // slab z becomes -y, the side you look at
  lid.add(mesh(stand(plate(w, h, thick, 0.009, 0.0009).translate(0, 0, -thick)), grey))
  lid.add(mesh(stand(plate(w - 0.004, h - 0.004, 0.0004, 0.008, 0.0001)), black, { cast: false }))
  const canvas = document.createElement('canvas')
  canvas.width = 1728; canvas.height = Math.round(1728 * (glass.size[2] - 0.002) / (glass.size[0] - 0.002))
  const picture = new THREE.CanvasTexture(canvas)
  picture.colorSpace = SRGBColorSpace
  picture.anisotropy = 16
  const screen = new THREE.Mesh(new THREE.PlaneGeometry(2 * glass.size[0] - 0.004, 2 * glass.size[2] - 0.004), new THREE.MeshBasicMaterial({ map: picture, toneMapped: false }))
  screen.rotation.x = Math.PI / 2
  screen.position.set(0, -0.0008, glass.pos[2])
  lid.add(screen)
  return { base, lid, caps: keyboard(keys, field), show: (text, dark) => { write(canvas, text, dark); picture.needsUpdate = true } }
}

/** The laptop's screen: only what has been typed, newest lines last. */
function write(canvas, text, dark) {
  const c = canvas.getContext('2d'), { width: w, height: h } = canvas, size = 92, step = 122, edge = 110
  c.fillStyle = '#060607'; c.fillRect(0, 0, w, h)
  c.fillStyle = dark ? '#22262a' : '#f6f7f7'
  c.beginPath(); c.roundRect(0, 0, w, h, 22); c.fill()
  c.font = `500 ${size}px system-ui, sans-serif`
  const lines = []
  for (const paragraph of text.split('\n')) {
    let line = ''
    for (const ch of paragraph) {
      if (c.measureText(line + ch).width > w - 2 * edge) {
        const cut = line.lastIndexOf(' ') + 1 || line.length
        lines.push(line.slice(0, cut))
        line = line.slice(cut)
      }
      line += ch
    }
    lines.push(line)
  }
  const seen = lines.slice(-Math.floor((h - 1.4 * edge) / step))
  c.fillStyle = dark ? '#f0f1f1' : '#1d1f21'
  c.textBaseline = 'middle'
  seen.forEach((l, i) => c.fillText(l, edge, edge + step * (i + 0.4)))
  c.fillStyle = dark ? '#5cc885' : '#1f7f45'
  c.fillRect(edge + c.measureText(seen.at(-1)).width + 6, edge + step * (seen.length - 0.6) - 52, 6, 100)
}

/** Fine straight grain, stretched along the desk. */
function grain() {
  const w = 1024, h = 1024, canvas = document.createElement('canvas'), c = canvas.getContext('2d')
  canvas.width = w; canvas.height = h
  const table = Float32Array.from({ length: 65536 }, (_, i) => { const s = Math.sin(i * 127.1 + 11.7) * 43758.5453; return s - Math.floor(s) })
  const noise = (x, y) => {
    const i = Math.floor(x), j = Math.floor(y), u = x - i, v = y - j, s = u * u * (3 - 2 * u), t = v * v * (3 - 2 * v)
    const at = (a, b) => table[((a & 255) + 256 * (b & 255)) & 65535]
    return (at(i, j) * (1 - s) + at(i + 1, j) * s) * (1 - t) + (at(i, j + 1) * (1 - s) + at(i + 1, j + 1) * s) * t
  }
  const image = c.createImageData(w, h)
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const bend = 7 * noise(x / 330, y / 260), ring = 0.5 + 0.5 * Math.sin((y / 21 + bend) * 2)
    const v = 236 - 13 * ring * noise(x / 200, y / 30) - 20 * noise(x / 90, y / 2.2) + 14 * noise(x / 300, y / 60)
    image.data.set([v, v - 2, v - 5, 255], 4 * (y * w + x))
  }
  c.putImageData(image, 0, 0)
  const t = new THREE.CanvasTexture(canvas)
  t.colorSpace = SRGBColorSpace
  t.wrapS = t.wrapT = THREE.MirroredRepeatWrapping
  t.anisotropy = 16
  return t
}

export function desk({ size: [x, y, z], rgba }) {
  const g = new RoundedBoxGeometry(2 * x, 2 * y, 2 * z, 5, 0.004), { position, uv } = g.attributes
  for (let i = 0; i < position.count; i++) uv.setXY(i, position.getX(i) / 0.62, (position.getY(i) + position.getZ(i)) / 0.5)
  return mesh(g, paint(srgb(rgba).lerp(new THREE.Color(0xffffff), 0.05).offsetHSL(0, -0.05, 0), 0.58, 0, { map: grain() }), { cast: false })
}

/** Soft dark patches where things meet the desk: a blurred picture of what is just above it. */
export class Contact {
  constructor({ pos, size: [x, y, z] }, reach = 0.09) {
    const target = () => new THREE.WebGLRenderTarget(1024, Math.round(1024 * y / x))
    this.a = target(); this.b = target()
    this.eye = new THREE.OrthographicCamera(-x, x, y, -y, 0, reach)
    this.eye.position.set(pos[0], pos[1], pos[2] + z)
    this.eye.up.set(0, 1, 0)
    this.eye.lookAt(pos[0], pos[1], 1)
    this.eye.layers.set(CASTS)
    this.depth = new THREE.MeshDepthMaterial({ side: THREE.DoubleSide, blending: THREE.NoBlending })
    this.depth.onBeforeCompile = s => {
      s.fragmentShader = s.fragmentShader.replace(/gl_FragColor = vec4\( vec3\( 1.0 - fragCoordZ \), opacity \);/, 'float near = 1.0 - fragCoordZ; gl_FragColor = vec4(0.0, 0.0, 0.0, near * near);')
    }
    this.blur = new THREE.ShaderMaterial({
      uniforms: { map: { value: null }, step: { value: new THREE.Vector2() } },
      vertexShader: 'varying vec2 at; void main() { at = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
      fragmentShader: `uniform sampler2D map; uniform vec2 step; varying vec2 at;
        void main() { float sum = 0.0, all = 0.0;
          for (int i = -12; i <= 12; i++) { float w = exp(-float(i * i) / 60.0); sum += w * texture2D(map, at + step * float(i)).a; all += w; }
          gl_FragColor = vec4(0.0, 0.0, 0.0, sum / all); }`,
      blending: THREE.NoBlending, depthTest: false, depthWrite: false,
    })
    this.page = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), this.blur)
    this.page.frustumCulled = false
    this.flat = new THREE.Camera()
    const g = new THREE.PlaneGeometry(2 * x, 2 * y)
    for (let i = 0; i < 4; i++) g.attributes.uv.setX(i, 1 - g.attributes.uv.getX(i)) // seen from below
    this.sheet = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ map: this.a.texture, transparent: true, depthWrite: false, opacity: 0.62 }))
    this.sheet.position.set(pos[0], pos[1], pos[2] + z + 0.0002)
  }

  update(renderer, scene) {
    const { a, b, blur, page, flat } = this, auto = renderer.shadowMap.autoUpdate
    const pass = (from, to, x, y) => {
      blur.uniforms.map.value = from.texture
      blur.uniforms.step.value.set(x / a.width, y / a.height)
      renderer.setRenderTarget(to)
      renderer.render(page, flat)
    }
    renderer.shadowMap.autoUpdate = false
    scene.overrideMaterial = this.depth
    renderer.setRenderTarget(a)
    renderer.clear()
    renderer.render(scene, this.eye)
    scene.overrideMaterial = null
    pass(a, b, 1.1, 0); pass(b, a, 0, 1.1); pass(a, b, 0.5, 0); pass(b, a, 0, 0.5)
    renderer.setRenderTarget(null)
    renderer.shadowMap.autoUpdate = auto
  }
}

/** A white room with a large softbox overhead and two strips, plus one key light for shadows. */
export function studio(renderer, scene) {
  const room = new THREE.Scene(), glow = v => new THREE.MeshBasicMaterial({ color: new THREE.Color(v, v, v), side: THREE.DoubleSide })
  room.add(new THREE.Mesh(new THREE.BoxGeometry(12, 12, 12), glow(0.55)))
  for (const [x, y, z, w, h, v] of [[0, -1, 5, 7, 5, 5], [-5, -2, 2, 3, 6, 3], [5, 3, 2.5, 4, 5, 2], [0, 0, -5.5, 12, 12, 0.3]]) {
    const panel = new THREE.Mesh(new THREE.PlaneGeometry(w, h), glow(v))
    panel.position.set(x, y, z)
    panel.up.set(0, 0.01, 1)
    panel.lookAt(0, 0, 0)
    room.add(panel)
  }
  const bake = new THREE.PMREMGenerator(renderer)
  scene.environment = bake.fromScene(room, 0.09).texture
  bake.dispose()
  const key = new THREE.DirectionalLight(0xfffaf3)
  key.position.set(-0.1, -0.5, 1.6)
  key.target.position.set(0.35, 0, 0)
  key.castShadow = true
  key.shadow.mapSize.set(4096, 4096)
  key.shadow.radius = 5
  key.shadow.normalBias = 0.0008
  key.shadow.bias = -0.0002
  Object.assign(key.shadow.camera, { left: -0.75, right: 0.85, top: 0.7, bottom: -0.6, near: 0.4, far: 3 })
  scene.add(key, key.target)
  return dark => {
    scene.environmentIntensity = dark ? 0.55 : 0.66
    key.intensity = dark ? 1.6 : 2.3
  }
}
