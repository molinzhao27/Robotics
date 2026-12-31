// ---- Replay of recorded solver states. Follows mesh.js, which supplies SPEC, inflate and decodeMesh.
// Only recorded frames are ever drawn. Nothing is blended between two of them.

const { Vector3, Matrix4, Quaternion, Color } = THREE
const $ = id => document.getElementById(id)
const PAD = '#0878b8', BAD = '#c2410c', REST = '#6b7280', MM_PER_N = 9, SLIDES = .98
const app = { trial: 0, frame: 0, view: 'hand', real: true, speed: 1, playing: false }
let poster = false, FRAMES, hand = [], object, stand, renderer, dirty = true
const T = () => SPEC.trials[app.trial], F = () => FRAMES[app.trial][app.frame]
const num = (x, d = 1) => (Math.abs(x) < .5 * 10 ** -d ? 0 : x).toFixed(d).replace('-', '\u2212')
const unit = (x, u, d) => `${num(x, d)}\u00a0${u}`
const make = (tag, props = {}, ...kids) => { const e = document.createElement(tag); for (const k in props) k.includes('-') ? e.setAttribute(k, props[k]) : e[k] = props[k]; e.append(...kids.filter(k => k != null)); return e }
const press = (box, key, value) => { for (const b of box.querySelectorAll(`[data-${key}]`)) b.setAttribute('aria-pressed', b.dataset[key] === String(value)) }
const lacks = what => T().missing.includes(what)
const holder = () => T().stand ? 'stand' : 'table'
const usage = c => c.f && Math.hypot(...c.f) / Math.max(1e-6, T().parts[c.n].mu * c.N)
const drawnParts = () => new Set(F().c.map(c => c.n))

// ---- Scene, in the recorded world: millimetres, Z up.
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(26, 1, 5, 5000)
camera.up.set(0, 0, 1)
const canvas = $('view'), over = $('over'), ink = over.getContext('2d')
const controls = new THREE.OrbitControls(camera, canvas)
Object.assign(controls, { enableDamping: false, minDistance: 60, maxDistance: 1500 })
controls.addEventListener('change', () => { dirty = true })

function light(x, y, z, power) { const l = new THREE.DirectionalLight('#ffffff', power); l.position.set(x, y, z); scene.add(l) }
const sun = new THREE.DirectionalLight('#fff6e6', 2.8)   // Low morning sun from the front left. The rest is sky.
sun.position.set(-260, -420, 760); sun.castShadow = true
sun.shadow.mapSize.set(2048, 2048); sun.shadow.bias = -.0006; sun.shadow.normalBias = .6; sun.shadow.radius = 4
Object.assign(sun.shadow.camera, { left: -260, right: 260, top: 260, bottom: -260, near: 200, far: 1400 })
scene.add(sun)
light(2, -.5, 1, 1.5); light(-1.6, .6, .5, 1.2); light(.5, 2, .8, 1.1); light(0, 0, -1, 1)
const solid = color => new THREE.MeshStandardMaterial({ color, roughness: .75, metalness: 0, side: THREE.DoubleSide })

function buildScene(raw) {
  for (const info of SPEC.meshes) {
    const m = new THREE.Mesh(decodeMesh(info, raw), solid(info.color || '#c3c8c6'))
    m.castShadow = m.receiveShadow = true
    m.matrixAutoUpdate = false
    m.userData = info
    hand.push(m)
    scene.add(m)
    if (info.kind !== 'rest' && info.kind !== 'look') continue
    // Fills depth first, so a faded part shows only its nearest surface.
    const veil = new THREE.Mesh(m.geometry, new THREE.MeshBasicMaterial({ colorWrite: false, transparent: true, side: THREE.DoubleSide }))
    veil.matrixAutoUpdate = false; veil.renderOrder = 3; veil.userData = { veil: true }
    m.userData.under = veil
    scene.add(veil)
  }
  const table = new THREE.Mesh(new THREE.PlaneGeometry(700, 700, 28, 28), solid('#cfd4d0')), grid = []
  for (let k = -350; k <= 350; k += 50) grid.push(k, -350, .1, k, 350, .1, -350, k, .1, 350, k, .1)
  table.position.z = -.4; table.receiveShadow = true
  scene.add(table, lines(grid, '#b4bbb6'))
}
function lines(points, color) {
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.Float32BufferAttribute(points, 3))
  return new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color }))
}
/** A sharp-edged box, so its tilt is easy to read. */
function box(x, y, z) {
  const p = [], n = [], at = (a, b, c) => [a * x, b * y, c * z]
  for (let k = 0; k < 3; k++) for (const s of [-1, 1]) {
    const q = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([u, v]) => { const c = [0, 0, 0]; c[k] = s; c[(k + 1) % 3] = u * s; c[(k + 2) % 3] = v; return at(...c) })
    for (const i of [0, 1, 2, 0, 2, 3]) { p.push(...q[i]); const m = [0, 0, 0]; m[k] = s; n.push(...m) }
  }
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.Float32BufferAttribute(p, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(n, 3))
  return g
}
/** The recorded object and its support. Lines on it show any turn. */
function buildObject() {
  for (const o of [object, stand]) if (o) scene.remove(o)
  const { shape, size: s, stand: h } = T(), marks = []
  let g
  const ring = (r, f) => { for (let k = 0; k < 64; k++) marks.push(...f(r, k / 64 * 2 * Math.PI), ...f(r, (k + 1) / 64 * 2 * Math.PI)) }
  if (shape === 'sphere') {
    g = new THREE.SphereGeometry(s[0], 48, 32)
    const r = s[0] * 1.002
    ring(r, (r, a) => [r * Math.cos(a), r * Math.sin(a), 0]); ring(r, (r, a) => [r * Math.cos(a), 0, r * Math.sin(a)]); ring(r, (r, a) => [0, r * Math.cos(a), r * Math.sin(a)])
  } else if (shape === 'cylinder') {
    g = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 48).rotateX(Math.PI / 2)
    for (const z of [-s[1], s[1]]) ring(s[0], (r, a) => [r * Math.cos(a), r * Math.sin(a), z])
    marks.push(s[0], 0, -s[1], s[0], 0, s[1])
  } else {
    g = box(...s)
    const c = [-1, 1]
    for (const a of c) for (const b of c) marks.push(-s[0], a * s[1], b * s[2], s[0], a * s[1], b * s[2], a * s[0], -s[1], b * s[2], a * s[0], s[1], b * s[2], a * s[0], b * s[1], -s[2], a * s[0], b * s[1], s[2])
  }
  object = new THREE.Mesh(g, solid('#e7c878'))
  object.add(lines(marks, '#6d5312'))
  object.renderOrder = 2; object.castShadow = object.receiveShadow = true
  scene.add(object)
  stand = h ? new THREE.Mesh(new THREE.CylinderGeometry(16, 16, h, 40).rotateX(Math.PI / 2), solid('#aab1ad')) : null
  if (stand) { stand.castShadow = stand.receiveShadow = true; stand.position.z = h / 2; scene.add(stand) }
}

/** CAD colours, with the near-black ones lifted so their shape can be read. */
const tint = c => { const k = new Color(c), l = Math.max(k.r, k.g, k.b); return l < .06 ? k.multiplyScalar(.06 / Math.max(l, .01)) : k }
const M = {}, P = new Vector3(), Q = new Quaternion(), ONE = new Vector3(1, 1, 1)
function place() {
  const f = F(), loaded = new Map(f.c.map(c => [c.n, T().parts[c.n].grip])), near = app.view === 'contact'
  T().links.forEach((k, i) => (M[k] ||= new Matrix4()).compose(P.fromArray(f.L, 7 * i), Q.fromArray(f.L, 7 * i + 3), ONE))
  for (const m of hand) {
    const { part, link, kind } = m.userData, touches = part && T().parts[part]
    m.matrix.copy(M[link])
    m.matrixWorldNeedsUpdate = true
    m.visible = (kind === 'cad' || kind === 'look') === app.real
    m.material.color.set(loaded.has(part) ? loaded.get(part) ? PAD : BAD : app.real ? tint(m.userData.color) : touches ? '#aeb8bb' : '#c3c8c6')
    const faint = near && !touches
    m.material.transparent = faint; m.material.opacity = faint ? .3 : 1; m.material.depthWrite = !faint
    m.renderOrder = faint ? 4 : 0
    const under = m.userData.under
    if (under) { under.visible = faint && m.visible; under.matrix.copy(m.matrix); under.matrixWorldNeedsUpdate = true }
  }
  object.position.fromArray(f.o); object.quaternion.fromArray(f.o, 3)
  object.material.transparent = near; object.material.opacity = near ? .5 : 1; object.material.depthWrite = !near
  dirty = true
}

// ---- Camera. The world never turns, only the eye moves.
const TURN = { front: [0, -1, .12], side: [1, 0, .12], above: [.001, -.12, 1] }
function look(dir, reach) {
  const to = new Vector3().fromArray(F().o), wide = canvas.clientWidth / Math.max(1, canvas.clientHeight)
  if (app.view === 'hand') {  // Keep the lifted hand and the table in one picture.
    const span = new THREE.Box3()
    for (const k of [0, FRAMES[app.trial].length - 1]) { const f = FRAMES[app.trial][k]; for (let i = 0; i < T().links.length; i++) span.expandByPoint(P.fromArray(f.L, 7 * i)); span.expandByPoint(P.fromArray(f.o)) }
    span.expandByPoint(P.set(0, 0, 0))
    span.getCenter(to); reach = .5 * span.getSize(P).length()
  }
  controls.target.copy(to)
  camera.position.copy(to).addScaledVector(new Vector3(...dir).normalize(), reach / Math.sin(camera.fov * Math.PI / 360) / Math.min(1, wide * .95))
  controls.update()
}
/** The side from which the contact forces are seen most squarely. */
function clearSide() {
  const all = FRAMES[app.trial], f = all[all.length - 1].c.length ? all[all.length - 1] : all.find(x => x.c.length > 1) || all[0]
  let best = -1, dir = [1, -1, .5]
  for (let a = 0; a < 24; a++) for (const z of [.15, .45]) {
    const d = new Vector3(Math.cos(a * Math.PI / 12), Math.sin(a * Math.PI / 12), z).normalize()
    const seen = f.c.reduce((s, c) => s + c.N * (1 - Math.abs(d.dot(P.fromArray(c.u)))), 0) - .05 * z + .08 * -d.y
    if (seen > best) { best = seen; dir = d.toArray() }
  }
  return dir
}
function home() { app.view === 'contact' ? look(clearSide(), 46) : look([-.9, -1.1, .42]) }

// ---- Drawing. WebGL when there is one, else a plain painter on the processor.
const V = new Vector3(), screen = p => { V.fromArray(p).project(camera); return [(V.x + 1) / 2 * canvas.clientWidth, (1 - V.y) / 2 * canvas.clientHeight] }
function painter() {
  const g = canvas.getContext('2d'), W = canvas.width, H = canvas.height, all = [], mvp = new Matrix4(), c = new Color()
  g.fillStyle = '#e4e7e4'; g.fillRect(0, 0, W, H)
  scene.updateMatrixWorld(); camera.updateMatrixWorld()
  const pv = new Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse)
  scene.traverse(o => {
    if (!o.isMesh || !o.visible || o.userData.veil || o.material.opacity < .4) return
    const p = o.geometry.attributes.position.array, idx = o.geometry.index?.array, n = p.length / 3, s = new Float32Array(3 * n), e = mvp.multiplyMatrices(pv, o.matrixWorld).elements
    for (let k = 0; k < n; k++) {
      const x = p[3 * k], y = p[3 * k + 1], z = p[3 * k + 2], w = e[3] * x + e[7] * y + e[11] * z + e[15]
      s[3 * k] = ((e[0] * x + e[4] * y + e[8] * z + e[12]) / w + 1) * W / 2; s[3 * k + 1] = (1 - (e[1] * x + e[5] * y + e[9] * z + e[13]) / w) * H / 2; s[3 * k + 2] = w
    }
    c.copy(o.material.color).convertLinearToSRGB?.()
    const flat = o.geometry.type === 'PlaneGeometry', count = idx ? idx.length : n, m = o.matrixWorld.elements
    for (let k = 0; k < count; k += 3) {
      const i = 3 * (idx ? idx[k] : k), j = 3 * (idx ? idx[k + 1] : k + 1), l = 3 * (idx ? idx[k + 2] : k + 2)
      if (s[i + 2] < 5 || s[j + 2] < 5 || s[l + 2] < 5) continue   // Reaches behind the eye. The table is cut small so little is lost.
      const area = (s[j] - s[i]) * (s[l + 1] - s[i + 1]) - (s[l] - s[i]) * (s[j + 1] - s[i + 1])
      if (area > -.3 && !flat) continue
      const ux = p[j] - p[i], uy = p[j + 1] - p[i + 1], uz = p[j + 2] - p[i + 2], vx = p[l] - p[i], vy = p[l + 1] - p[i + 1], vz = p[l + 2] - p[i + 2]
      const a = uy * vz - uz * vy, b = uz * vx - ux * vz, d = ux * vy - uy * vx, r = Math.hypot(a, b, d) || 1
      const nx = (m[0] * a + m[4] * b + m[8] * d) / r, ny = (m[1] * a + m[5] * b + m[9] * d) / r, nz = (m[2] * a + m[6] * b + m[10] * d) / r
      const lit = flat ? .97 : Math.min(1.12, .62 + .26 * Math.max(0, -.3 * nx - .5 * ny + .8 * nz) + .2 * Math.max(0, .9 * nx + .2 * nz) + .1 * Math.max(0, ny))
      all.push([flat ? 1e9 : s[i + 2] + s[j + 2] + s[l + 2], s, i, j, l, `rgb(${255 * c.r * lit | 0},${255 * c.g * lit | 0},${255 * c.b * lit | 0})`])
    }
  })
  all.sort((a, b) => b[0] - a[0])
  g.lineWidth = .7
  for (const [, s, i, j, l, color] of all) { g.fillStyle = g.strokeStyle = color; g.beginPath(); g.moveTo(s[i], s[i + 1]); g.lineTo(s[j], s[j + 1]); g.lineTo(s[l], s[l + 1]); g.closePath(); g.fill(); g.stroke() }
}
/** Arrows and names. An arrow ends at the contact and shows the push on the object. */
function annotate() {
  const w = canvas.clientWidth, h = canvas.clientHeight, notes = [], near = app.view === 'contact'
  ink.setTransform(over.width / w, 0, 0, over.height / h, 0, 0)
  ink.clearRect(0, 0, w, h)
  ink.lineCap = 'round'
  for (const c of F().c) {
    const push = [0, 1, 2].map(k => c.N * c.u[k] + (c.f ? c.f[k] : 0)), tip = screen(c.at), tail = screen(c.at.map((x, k) => x - push[k] * MM_PER_N))
    const color = T().parts[c.n].grip ? PAD : BAD, dx = tip[0] - tail[0], dy = tip[1] - tail[1], long = Math.hypot(dx, dy) || 1, ux = dx / long, uy = dy / long, head = Math.min(11, long)
    for (const [width, style] of [[near ? 7 : 5.5, '#fff'], [near ? 3.5 : 2.5, color]]) {
      ink.strokeStyle = style; ink.lineWidth = width
      ink.beginPath(); ink.moveTo(...tail); ink.lineTo(...tip); ink.moveTo(tip[0] - head * (ux - .55 * uy), tip[1] - head * (uy + .55 * ux)); ink.lineTo(...tip); ink.lineTo(tip[0] - head * (ux + .55 * uy), tip[1] - head * (uy - .55 * ux)); ink.stroke()
    }
    if (near) notes.push({ x: tail[0] - 14 * ux, y: tail[1] - 14 * uy, right: ux < 0, tip, text: `${T().parts[c.n].name} ${unit(c.N, 'N', 2)}`, more: usage(c) >= SLIDES ? 'Sliding' : '' })
  }
  notes.sort((a, b) => a.y - b.y)
  notes.forEach((n, k) => { if (k) n.y = Math.max(n.y, notes[k - 1].y + 40); n.y = Math.min(Math.max(n.y, 44), h - 34 - 40 * (notes.length - 1 - k)) })
  for (const n of notes) {
    ink.font = '600 14px "Instrument Sans",sans-serif'
    const wide = ink.measureText(n.text).width
    const x = Math.min(Math.max(n.right ? n.x : n.x - wide, 12), w - wide - 12)
    if (Math.abs(n.y - n.tip[1]) < 16 && n.tip[0] > x - 14 && n.tip[0] < x + wide + 14) n.y = n.tip[1] + 24   // Never cover the arrow.
    ink.lineWidth = 5; ink.strokeStyle = '#f4f5f3'; ink.lineJoin = 'round'
    const put = (t, y, color) => { ink.fillStyle = color; ink.strokeText(t, x, y); ink.fillText(t, x, y) }
    put(n.text, n.y + 5, '#16191a')
    if (n.more) { ink.font = '500 13px "Instrument Sans",sans-serif'; put(n.more, n.y + 21, '#16191a') }
  }
}
function draw() {
  dirty = false
  renderer ? renderer.render(scene, camera) : painter()
  annotate()
}
function resize() {
  const w = canvas.clientWidth, h = canvas.clientHeight, r = Math.min(devicePixelRatio || 1, 2)
  if (renderer) { renderer.setPixelRatio(r); renderer.setSize(w, h, false) } else { canvas.width = w; canvas.height = h }
  over.width = w * r; over.height = h * r
  camera.aspect = w / Math.max(1, h)
  camera.updateProjectionMatrix()
  dirty = true
}

// ---- Timeline
const nearest = t => FRAMES[app.trial].reduce((b, f, k, all) => Math.abs(f.t - t) < Math.abs(all[b].t - t) ? k : b, 0)
let toX = t => t
function strips() {
  const W = Math.max(280, $('strips').clientWidth), left = 34, right = W - 4,   // #scrub in the style sheet keeps to these.
    all = FRAMES[app.trial], small = W < 560, work = T().effort, H = work ? small ? 46 : 44 : small ? 52 : 62, top = 38, low = top + H + 28, tq = low + H + 24, end = work ? tq + 30 : low + H
  toX = t => left + (right - left) * t / T().end
  const split = all.map(f => f.c.reduce((s, c) => { s[T().parts[c.n].grip ? 0 : 1] += c.N; return s }, [0, 0]))
  const most = Math.max(1, Math.ceil(Math.max(...split.flat(), ...all.map(f => f.sup ?? 0)))), lifts = all.map(f => f.lift), loLift = Math.min(0, ...lifts), hiLift = Math.max(10, ...lifts)
  const y1 = v => top + H * (1 - v / most), y2 = v => low + H * (1 - (v - loLift) / (hiLift - loLift))
  const path = (v, y) => all.map((f, k) => `${k ? 'L' : 'M'}${toX(f.t).toFixed(1)} ${y(v[k]).toFixed(1)}`).join('')
  const bad = Object.values(T().parts).filter(p => !p.grip)
  let s = `<svg height="${end + 6}" role="img" aria-label="Push on the object, lift${work ? ' and highest joint torque' : ''} over time">`
  T().phases.forEach(([name, a, b], k) => { s += `<rect x="${toX(a)}" y="18" width="${toX(b) - toX(a)}" height="${end - 18}" fill="${k % 2 ? '#e9ece9' : 'none'}"/>`; if (toX(b) - toX(a) > name.length * 6.6 + 8) s += `<text x="${toX(a) + 4}" y="13">${name}</text>` })
  s += `<text class="key" x="${left + 4}" y="${top - 5}">Push on the object, N</text>`
  s += `<text class="key" x="${left + 4}" y="${low - 5}">Lift, mm</text>`
  for (const [y, v] of [[y1(0), 0], [y1(most), most], [y2(0), 0], [y2(hiLift), Math.round(hiLift)]]) s += `<line x1="${left}" x2="${right}" y1="${y}" y2="${y}" stroke="#c9cecb"/><text x="${left - 6}" y="${y + 4}" text-anchor="end">${v}</text>`
  if (!lacks('support')) s += `<path d="${path(all.map(f => f.sup), y1)}" fill="none" stroke="${REST}" stroke-width="1.5" stroke-dasharray="3 3"/>`
  if (bad.length) s += `<path d="${path(split.map(x => x[1]), y1)}" fill="none" stroke="${BAD}" stroke-width="2"/>`
  s += `<path d="${path(split.map(x => x[0]), y1)}" fill="none" stroke="${PAD}" stroke-width="2"/><path d="${path(lifts, y2)}" fill="none" stroke="#16191a" stroke-width="2"/>`
  if (work) {  // Every solver step is in here. Each point is the highest of ten.
    const y3 = v => tq + 30 * (1 - v / T().cap)
    s += `<text class="key" x="${left + 4}" y="${tq - 5}">Highest joint torque, N·m</text>`
    for (const v of [0, T().cap]) s += `<line x1="${left}" x2="${right}" y1="${y3(v)}" y2="${y3(v)}" stroke="#c9cecb" ${v ? 'stroke-dasharray="6 4"' : ''}/><text x="${left - 6}" y="${y3(v) + 4}" text-anchor="end">${v}</text>`
    s += `<path d="${work.map((v, k) => `${k ? 'L' : 'M'}${toX((10 * k + 5) * T().dt).toFixed(1)} ${y3(v).toFixed(1)}`).join('')}" fill="none" stroke="#16191a" stroke-width="1.5"/>`
  }
  // First touch of each wrong part, timed at the full solver rate.
  for (const p of bad) s += `<path d="M${toX(p.first)} ${y1(0)}l-5 9h10z" fill="${BAD}"/>`
  let x = right
  for (const [name, color] of [...(lacks('support') ? [] : [[T().stand ? 'Stand' : 'Table', REST]]), ...(bad.length ? [['Other parts', BAD]] : []), ['Grip pads', PAD]]) {
    if (small) break
    s += `<text x="${x}" y="${top - 5}" text-anchor="end" style="font-weight:600;fill:${color}">${name}</text>`; x -= name.length * 7 + 18
  }
  s += `<line id="cursor" y1="18" y2="${end}" stroke="#16191a" stroke-width="1.5"/></svg>`
  if (small) s += `<p style="font-size:13px;font-weight:600"><span style="color:${PAD}">Grip pads</span> &nbsp; ${bad.length ? `<span style="color:${BAD}">Other parts</span> &nbsp; ` : ''}${lacks('support') ? '' : `<span style="color:${REST}">${T().stand ? 'Stand' : 'Table'}</span>`}</p>`
  $('strips').innerHTML = s
}

// ---- Words
function panels() {
  const t = T(), v = t.verdict, box = $('verdict')
  box.replaceChildren(make('p', { className: 'what', textContent: t.what + (t.tilt == null ? '' : t.tilt ? `. Wrist tilted ${num(t.tilt, 0)}°` : '. Wrist level') }), make('h2', { textContent: v.head }), make('p', { textContent: v.line }))
  if (v.reasons.length) box.append(make('ul', {}, ...v.reasons.map(r => make('li', {}, make('span', { textContent: r.t == null ? '' : `${num(r.t, 2)} s` }),
    r.t == null ? make('span', { textContent: r.text }) : make('button', { textContent: r.text, 'data-seek': r.t, onclick: () => seek(r) })))))
  if (v.clean) box.append(make('p', { textContent: `It lifted ${unit(v.lift, 'mm')} and the object moved ${unit(v.slip, 'mm')} in the hand. This is one simulated run, not proof of a grip.` }))
  if (t.note) box.append(make('p', { textContent: t.note }))
  if (t.repeats && !t.sets) box.append(make('p', { textContent: t.repeats.locked ? `The same grasp was clean in ${t.repeats.clean} of ${t.repeats.total} moved start positions. They repeat a fixed older set, so they are not new evidence.`
    : `The same grasp was clean in ${t.repeats.clean} of ${t.repeats.total} other start positions, kept back until it was fixed.` }))
  if (!t.note && t.offset?.some(x => x)) box.append(make('p', { textContent: `${t.sets ? 'This is one of the older set.' : 'This is one of them.'} The hand came in ${unit(Math.hypot(...t.offset), 'mm')} off its planned place.` }))
  if (v.asides.length) box.append(make('p', { textContent: v.asides.join(' ') }))
  if (v.older) box.append(make('p', { textContent: 'An older check looked only after the lift began, and called this run clean.' }))
  $('often').hidden = !t.sets
  if (t.sets) $('often').replaceChildren(make('h3', { textContent: 'How often this grip worked' }), make('table', {},
    make('thead', {}, make('tr', {}, make('th', { scope: 'col', textContent: 'Start positions' }), ...t.sets.heads.map(x => make('th', { scope: 'col', textContent: x })))),
    make('tbody', {}, ...t.sets.rows.map(([what, ...cells]) => make('tr', {}, make('th', { scope: 'row', textContent: what }), ...cells.map(x => make('td', { textContent: x })))))), make('p', { textContent: t.sets.note }))
  const gaps = Object.values(t.parts).map(p => p.off).filter(x => x != null), pads = t.soft_mu ? `${t.soft_mu} on the pads and ${t.mu} elsewhere` : `${t.mu} everywhere, pads included`
  const row = (b, s) => make('li', {}, make('b', { textContent: b + ' ' }), s)
  $('limits').replaceChildren(make('h3', { textContent: 'What this cannot tell you' }), make('ul', {},
    row('Simulation only.', 'No real hand has done this. The fingers follow a scripted move, not the real motor control.'),
    row('Nothing is soft.', `Pads are solved as rigid shapes. Friction is an assumed ${pads}.`),
    row('Shapes are simplified.', `The hand is ${SPEC.pieces.toLocaleString('en')} convex pieces cut from its CAD. ${gaps.length ? `At these contacts they sit up to ${unit(Math.max(...gaps), 'mm', 2)} off the real surface.` : 'This file does not record how far they sit off the real surface.'}`),
    ...(t.creep?.mm >= .5 ? [row('Held objects creep.', `One contact slid ${unit(t.creep.mm, 'mm')} during the hold while using at most ${Math.round(100 * t.creep.use)}% of its friction. The solver softens friction, so this drift says nothing about real pads.`)] : []),
    row('Wires were checked apart.', 'The solver leaves them out, and the picture shows them in their resting shape. ' + (t.wires ? `Bent to all ${t.wires.frames} recorded poses, they cleared the object, ${t.stand ? 'the stand, ' : ''}the table and the hand. The nearest wire passed ${unit(t.wires.object, 'mm')} from the object, and the nearest wire connector ${unit(t.wires.tap, 'mm')}.`
      : 'Their bent shape has not been checked for this run.')),
    ...(t.missing.length ? [row('Some numbers were not recorded.', 'Friction force, contact depth and the stand\u2019s share are missing here. Arrows show the straight push only.')] : []),
    row('One start position.', 'Moving the object a few millimetres can change the result.'),
    row('Some touches fall between frames.', `You see ${t.frames} of ${t.steps.toLocaleString('en')} solver steps. The verdict uses them all.`)))
  const e = t.errors, src = $('source')
  src.replaceChildren(...[
    `Case ${t.case}. ${t.final ? 'On the list of final trials.' : 'Preview only: ' + t.why.join('; ') + '.'}${t.modes.length ? ' Run with ' + t.modes.join(', ') + '.' : ''}`,
    `The hand was rebuilt from the recorded joint angles. ${e.link_mm == null ? `Every recorded contact point lies within ${num(e.hand_surface_mm, 2)} mm of the part it names and ${num(e.object_surface_mm, 2)} mm of the object.` : `Every contact point lands within ${num(e.link_mm, 3)} mm of its recorded place.`}${e.solver_balance != null ? ` While held, the solver's own upward force equals the object's weight within ${num(100 * e.solver_balance, 1)}%. ${e.balance == null ? 'The drawn arrows leave friction out.' : `The drawn arrows miss it by ${num(100 * e.balance, 1)}%, because their direction is approximate.`}` : e.balance ? ` While held, the recorded forces add up to the object's weight within ${num(100 * e.balance, 1)}%.` : ''}`,
    ...(t.adopted ? [`Converted from ${t.adopted}. ${t.derived.join(' ')}`] : ['Slide distance is worked out from the recorded poses. All other numbers are as recorded.']),
    'Each dot is the average point of one part.',
    ...(t.wires?.flaws ? [`Wire check: ${t.wires.flaws === 1 ? 'one wire bundle is' : `${t.wires.flaws} wire bundles are`} drawn up to ${unit(t.wires.flaw, 'mm', 3)} into the connector they are fixed to. It is a known flaw of the drawn curve. At the solved points the overlap is zero.`] : []),
    `Parts that never touch the object are drawn with fewer triangles.${SPEC.wires ? ` The ${SPEC.wires} wire parts are drawn on the real surface but the solver did not collide them.` : ''} Contact between hand parts uses simpler shapes that are not drawn.`,
    ...(SPEC.glb ? [`The export kept no part files, so shapes come from its assembly file. Every part matched the size, place, triangle count and volume listed in the manifest. Assembly ${SPEC.glb}`] : []),
    `Recorded result ${v.raw}`, ...Object.entries(t.sha).map(([k, x]) => `${k.replace(/_(json|py)$/, '.$1').replaceAll('_', ' ')} ${x}`)].map(x => make('p', { textContent: x })))
}
function now() {
  const f = F(), t = T(), rows = [], add = (a, b, note) => { rows.push(make('dt', { textContent: a }), make('dd', { textContent: b })); if (note) rows.push(make('p', { className: 'wide', textContent: note })) }
  add('Lift', unit(f.lift, 'mm'))
  add(!t.verdict.held && t.stand ? 'Carried by the stand or table' : `Carried by the ${holder()}`, f.sup == null ? 'Not recorded' : unit(f.sup, 'N', 2))
  add(t.verdict.held ? 'Moved in the hand' : 'Moved from its place in the hand', f.t < t.phases[4][1] ? 'Counted from the lift' : unit(f.move, 'mm'), f.t < t.phases[4][1] ? '' : 'Object centre against the palm, finger flex included')
  if (f.tau == null) add('Highest joint torque', `${num(t.verdict.peak, 2)} of ${t.cap}\u00a0N·m`, 'For the whole run. This file has no torque per frame')
  else add('Highest joint torque', `${num(f.tau, 2)} of ${t.cap}\u00a0N·m`, f.cap ? 'At the torque limit' : '')
  const list = f.c.slice().sort((a, b) => b.N - a.N).map(c => {
    const p = t.parts[c.n], u = usage(c)
    return make('li', { className: p.grip ? '' : 'bad', 'data-part': c.n }, make('div', { className: 'top' }, make('b', { textContent: p.name }), make('b', { textContent: unit(c.N, 'N', 2) })),
      make('small', { textContent: p.role }), make('small', {}, u == null ? 'Friction not recorded' : make(u >= SLIDES ? 'strong' : 'span', { textContent: u >= SLIDES ? 'Sliding, at its friction limit' : `At ${Math.round(100 * u)}% of its friction limit` }), `. Slid ${unit(c.s, 'mm')} so far`),
      make('small', { textContent: `${p.material}. ${c.n}${app.real && p.off != null ? `. Contacts within ${unit(Math.max(.01, p.off), 'mm', 2)} of the real surface` : ''}` }))
  })
  for (const [part, fixture, N] of f.fix) list.push(make('li', { className: 'bad' }, make('div', { className: 'top' }, make('b', { textContent: `${part} on the ${fixture}` }), make('b', { textContent: unit(N, 'N', 2) }))))
  for (const [a, b] of f.self) list.push(make('li', { className: 'bad' }, make('b', { textContent: `Hand touches itself, ${a.replaceAll('_', ' ')} and ${b.replaceAll('_', ' ')}` })))
  if (!list.length) list.push(make('p', { textContent: 'Nothing on the hand touches the object.' }))
  $('now').replaceChildren(make('h3', { textContent: 'At this moment' }), make('dl', {}, ...rows), make('ul', { id: 'touch' }, ...list))
  const phase = t.phases.find(([, a, b]) => f.t >= a && f.t < b)?.[0] || 'Hold'
  $('clock').replaceChildren(make('b', { textContent: `${num(f.t, 3)} s` }), make('span', { textContent: ` ${phase}, frame ${app.frame + 1} of ${t.frames}` }))
  $('scrub').value = app.frame
  $('scrub').setAttribute('aria-valuetext', `${num(f.t, 2)} seconds, ${phase}`)
  for (const k of ['x1', 'x2']) $('cursor').setAttribute(k, toX(f.t))
}

// ---- Moves
function show(k) {
  const before = new Vector3().fromArray(F().o)
  poster = false
  app.frame = Math.min(Math.max(0, k), T().frames - 1)
  if (app.view === 'contact') {  // Ride along with the object. The view keeps its direction.
    const by = new Vector3().fromArray(F().o).sub(before)
    camera.position.add(by); controls.target.add(by); controls.update()
  }
  place(); now()
}
function seek(r) {
  stop()
  let k = nearest(r.t)
  if (r.n) {  // The nearest recorded frame that caught this touch, if any did.
    const hits = FRAMES[app.trial].flatMap((f, i) => f.c.some(c => c.n === r.n) ? [i] : [])
    if (hits.length) k = hits.reduce((a, b) => Math.abs(FRAMES[app.trial][b].t - r.t) < Math.abs(FRAMES[app.trial][a].t - r.t) ? b : a)
    $('say').textContent = hits.length ? '' : 'This touch was too short to fall on a recorded frame.'
  }
  show(k); view('contact')
}
function view(name) { app.view = name; press($('views'), 'view', name); place(); home() }
function choose(k) {
  stop()
  app.trial = k; app.frame = 0; poster = false
  tabs()
  const tab = $('trials').querySelector(`[data-trial="${k}"]`); if (tab) $('trials').scrollLeft = tab.offsetLeft - $('trials').offsetLeft - 60
  $('scrub').max = T().frames - 1
  const good = T().verdict.clean
  $('stamp').replaceChildren(make('b', { className: good ? '' : 'bad', textContent: good ? '\u2713 Clean in this run' : '\u2715 Rejected' }),
    ` ${T().final ? 'Recorded simulation' : `${SPEC.stamp || 'Old data'}, not a result`}${renderer ? '' : '. Simplified drawing, faded parts left out'}`)
  buildObject(); strips(); panels(); place(); now(); home()
}
let from = 0, base = 0
const ICON = { play: 'M6 3.5l11 6.5-11 6.5z', stop: 'M5 4h3.6v12H5zM11.4 4H15v12h-3.6z' }
function stop() { app.playing = false; icon() }
function icon() { $('play').querySelector('path').setAttribute('d', app.playing ? ICON.stop : ICON.play); $('play').setAttribute('aria-label', app.playing ? 'Pause' : 'Play') }
function play() {
  if (app.playing) return stop()
  if (poster || app.frame === T().frames - 1) show(0)
  app.playing = true; from = performance.now(); base = F().t; icon()
}
function tick(at) {
  requestAnimationFrame(tick)
  if (app.playing) {
    const t = base + (at - from) / 1000 * app.speed, all = FRAMES[app.trial]
    let k = app.frame
    while (k + 1 < all.length && all[k + 1].t <= t) k++
    if (k !== app.frame) show(k)
    if (k === all.length - 1) stop()
  }
  if (dirty) draw()
}
const speed = v => { app.speed = v; from = performance.now(); base = F().t; press($('speed'), 'speed', v) }

/** The runs of one group, and the groups above them when there are any. */
function tabs() {
  const groups = [...new Set(SPEC.trials.map(t => t.group))], mine = T().group
  $('groups').hidden = groups.length < 2
  if (!$('groups').children.length) for (const g of groups) {
    const k = SPEC.trials.findIndex(t => t.group === g), t = SPEC.trials[k], s = t.sets?.short || (t.repeats && { count: `${t.repeats.clean} of ${t.repeats.total}`, what: 'repeats' })
    $('groups').append(make('button', { 'data-group': g, onclick: () => choose(k) }, make('span', { textContent: g }), make('small', { textContent: s ? `${s.count} ${s.what}` : '' })))
  }
  press($('groups'), 'group', mine)
  $('trials').replaceChildren(...SPEC.trials.flatMap((t, k) => t.group !== mine ? [] : [make('button', { 'data-trial': k, onclick: () => { choose(k); $('trials').querySelector(`[data-trial="${k}"]`).focus() } }, t.label,
    make('small', { className: t.verdict.clean ? '' : 'bad', textContent: (t.verdict.clean ? '\u2713 Clean' : '\u2715 Rejected') + (t.repeats && groups.length < 2 ? `, repeats ${t.repeats.clean} of ${t.repeats.total}` : '') }))]))
  press($('trials'), 'trial', app.trial)
  const top = $('groups').querySelector('[aria-pressed=true]'); if (top) $('groups').scrollLeft = top.offsetLeft - $('groups').offsetLeft - 60
}
function wire() {
  $('views').onclick = e => { const { view: v, turn } = e.target.dataset; if (v) view(v); if (turn) look(TURN[turn], 46) }
  $('real').onchange = e => { app.real = e.target.checked; place(); now() }
  $('play').onclick = play
  $('back').onclick = () => { stop(); show(app.frame - 1) }
  $('next').onclick = () => { stop(); show(app.frame + 1) }
  $('speed').onclick = e => { if (e.target.dataset.speed) speed(+e.target.dataset.speed) }
  $('scrub').oninput = e => { stop(); show(+e.target.value) }
  const strip = $('strips'), to = e => show(nearest((e.clientX - strip.getBoundingClientRect().left - toX(0)) / (toX(1) - toX(0))))
  strip.onpointerdown = e => { stop(); strip.setPointerCapture(e.pointerId); to(e) }
  strip.onpointermove = e => { if (strip.hasPointerCapture(e.pointerId)) to(e) }
  canvas.onkeydown = e => {
    const turn = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key], zoom = { '+': .87, '=': .87, '-': 1.15 }[e.key]
    if (!turn && !zoom) return
    e.preventDefault()
    const d = camera.position.clone().sub(controls.target), s = new THREE.Spherical().setFromVector3(new Vector3(d.x, d.z, -d.y))
    if (turn) { s.theta += .12 * turn[0]; s.phi = Math.min(3, Math.max(.1, s.phi - .12 * turn[1])) } else s.radius *= zoom
    d.setFromSpherical(s); camera.position.copy(controls.target).add(new Vector3(d.x, -d.z, d.y)); controls.update()
  }
  addEventListener('keydown', e => { if (e.key === ' ' && !e.target.closest('button,input,summary')) { e.preventDefault(); play() } })
  new ResizeObserver(() => { resize() }).observe($('scene'))
  let wide = innerWidth
  addEventListener('resize', () => { if (innerWidth !== wide) { wide = innerWidth; strips(); now() } })
}

(async () => {
  try {
    const [raw, text] = [await inflate('mesh'), await inflate('frames')]
    FRAMES = JSON.parse(new TextDecoder().decode(text))
    SPEC.trials.forEach((t, k) => { t.frames = FRAMES[k].length })
    try { renderer = new THREE.WebGLRenderer({ canvas, antialias: true }); renderer.setClearColor('#e4e7e4'); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap } catch { renderer = null; app.real = false }
    $('real').checked = app.real
    document.body.classList.toggle('final', SPEC.final)
    document.body.classList.toggle('plain', !renderer)
    $('status').textContent = SPEC.final ? 'Simulation only. No hardware has done this.' : SPEC.banner ? `${SPEC.banner} ${SPEC.made ? SPEC.made + '. ' : ''}Not a result.` : `Preview on old data${SPEC.made ? ', ' + SPEC.made : ''}. Not a result.`
    await document.fonts.ready
    buildScene(raw); wire(); resize()
    const link = new URLSearchParams(location.hash.slice(1)), k = +link.get('trial') - 1
    icon(); speed(1); choose(SPEC.trials[k] ? k : 0)
    if (link.get('t')) show(nearest(+link.get('t')))
    if (location.hash) view(link.get('view') === 'contact' ? 'contact' : 'hand')
    else { show(nearest(T().phases[5][1])); view('contact'); poster = true }   // Opens on the grip. Play still starts from the beginning.
    $('wait').hidden = true
    document.body.dataset.draw = renderer ? 'webgl' : 'plain'
    document.body.dataset.ready = 'true'
    requestAnimationFrame(tick)
  } catch (e) { $('wait').textContent = 'This replay could not be opened.'; throw e }
})()
window.replay = { app, SPEC, scene, camera, hand, get frames() { return FRAMES }, get object() { return object }, show, view, choose, seek, speed, usage, drawnParts, get dirty() { return dirty } }
