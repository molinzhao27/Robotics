// ---- Offline viewer for one Contour geometry. SPEC.edition says which.
// Reuses mesh.js, stage.js and soft.js from hands/hand20/viewer/src/.

const $ = id => document.getElementById(id)
const make = (tag, props = {}, ...children) => {
  const e = Object.assign(document.createElement(tag), props)
  for (const [k, v] of Object.entries(props)) if (k.includes('-')) e.setAttribute(k, v)
  e.append(...children.filter(c => c !== null && c !== undefined))
  return e
}

const canvas = $('view'), panel = $('panel'), body = $('body')
const LAYER_INFO = [
  ['structure', 'Frame', 'Palm, finger links, thumb links, tips and their screws'],
  ['transmission', 'Gears and cables', 'Spread rods, miter gears, drums, wheels and 0.45 mm cables'],
  ['drives', 'Drives', 'Twenty Mosrac J1506. The four in the thumb are drawn in three parts each'],
  ['reference', 'Electronics and wiring', 'Board, plugs and wire bundles are space claims, not measured parts'],
]
const DIGIT_ORDER = ['all', 'thumb', 'index', 'middle', 'ring', 'little', 'palm']
const LAYER_LABEL = Object.fromEntries(LAYER_INFO.map(([k, label]) => [k, label]))
const DIGIT_LABEL = { all: 'All', thumb: 'Thumb', index: 'Index', middle: 'Middle', ring: 'Ring', little: 'Little', palm: 'Palm' }
const VIEWS = { three: [-32, 14], back: [0, 4], palm: [176, 5], side: [68, 9], detail: [-24, 18], nails: null, profile: null }

const GLOVE = SPEC.glove
const COVERS = { hand: 'Bare hand', glove: 'White glove', both: 'See-through' }
/** The glove has one shape for each fitted pose. In any other pose the hand stays bare. */
const fitted = (pose = app.pose) => GLOVE?.poses[pose]
const coverNow = () => fitted() ? app.cover : 'hand'
const poseList = () => new Intl.ListFormat('en', { type: 'conjunction' }).format(SPEC.pose_order.filter(p => fitted(p)).map(p => SPEC.poses[p].name))

let stage
const app = {
  pose: SPEC.pose_order[0] || 'neutral',
  view: 'three',
  digit: 'all',
  panel: '',
  picked: null,
  layers: { structure: true, transmission: true, drives: true, reference: true },
  cover: 'hand', // what was asked for: hand, glove or both. coverNow() is what this pose can show
  marks: false,
  coded: false, // the CAD colour code instead of the material colours
  turned: false,
  busy: false,
}

// ---- Motion helpers

const ease = t => t < .5 ? 4 * t * t * t : 1 - (2 - 2 * t) ** 3 / 2
const tweens = new Map()
function tween(name, ms, step) {
  tweens.get(name)?.done()
  if (calm.matches) ms = 0
  return new Promise(resolve => {
    const entry = { from: performance.now(), ms, step, done: () => { tweens.delete(name); resolve() } }
    if (!ms) { step(1); stage.touch(); return resolve() }
    tweens.set(name, entry)
  })
}
function runTweens(now) {
  for (const [, t] of [...tweens]) {
    const u = Math.min(1, Math.max(0, (now - t.from) / t.ms))
    t.step(ease(u))
    if (u === 1) t.done()
  }
  return tweens.size > 0
}

// ---- Scene & 399-part BatchedMesh management

const parts = SPEC.parts.map((p, id) => ({
  ...p,
  id,
  base: new Color(p.c),
  code: new Color(p.cad || p.c),
  T0: p.t ? new Matrix4().fromArray(p.t) : new Matrix4(),
  slot: null,
  overrides: {}, // pose -> { batch, id }
  activeSlot: null,
  mode: 'hide',
  tint: '',
}))

const allBatches = []
const loadedChunks = {}
const gloveBatches = {}
const ghostDepth = new THREE.MeshBasicMaterial({ colorWrite: false, transparent: true, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 })
const ghostColor = new THREE.MeshStandardMaterial({ color: '#aab4b8', roughness: .9, transparent: true, opacity: .07, depthWrite: false })
ghostColor.onBeforeCompile = s => { s.fragmentShader = '#define STUDIO_DIFFUSE 1.\n' + s.fragmentShader }
const veil = ghostColor.clone()
veil.onBeforeCompile = ghostColor.onBeforeCompile
Object.assign(veil, { opacity: .2 })
veil.color.set('#eef1f0')

function ghostOf(batch, material, order) {
  const g = new THREE.BatchedMesh(batch.maxInstanceCount, 3, 3, material)
  g.geometry.dispose()
  g._matricesTexture.dispose()
  Object.assign(g, {
    geometry: batch.geometry, _geometryInfo: batch._geometryInfo, _matricesTexture: batch._matricesTexture, _geometryInitialized: true, _geometryCount: batch._geometryCount,
    _instanceInfo: batch._instanceInfo.map(i => ({ ...i, visible: false })), perObjectFrustumCulled: false, sortObjects: false,
  })
  g.castShadow = g.receiveShadow = false
  g.renderOrder = order
  g.frustumCulled = false
  return g
}

function buildBatches(entries, geometries, faint = ghostColor) {
  const group = new THREE.Group()
  const byFinish = new Map()
  for (const e of entries) {
    if (!byFinish.has(e.finish)) byFinish.set(e.finish, [])
    byFinish.get(e.finish).push(e)
  }
  const created = []
  for (const [finish, list] of byFinish) {
    const used = [...new Set(list.map(e => e.meshIdx))]
    const sum = key => used.reduce((n, i) => n + SPEC.meshes[i][key], 0)
    const batch = new THREE.BatchedMesh(list.length, sum('v'), sum('i'), studioMaterial(finish, null))
    batch.perObjectFrustumCulled = batch.sortObjects = batch.frustumCulled = false
    batch.castShadow = batch.receiveShadow = true
    const ids = new Map(used.map(i => [i, batch.addGeometry(geometries.get(i))]))
    batch.userData = { parts: list.map(e => e.part) }
    for (const e of list) {
      const id = batch.addInstance(ids.get(e.meshIdx))
      e.assign({ batch, id })
      batch.setColorAt(id, e.color)
      batch.setMatrixAt(id, e.matrix)
      batch.setVisibleAt(id, false)
    }
    const depth = ghostOf(batch, ghostDepth, 5), color = ghostOf(batch, faint, 6)
    color.userData.host = batch
    batch.userData.ghosts = [depth, color]
    group.add(batch, depth, color)
    allBatches.push(batch)
    created.push(batch)
  }
  stage.scene.add(group)
  return created
}

async function loadBase() {
  if (loadedChunks.base) return loadedChunks.base
  return loadedChunks.base = (async () => {
    const data = await inflate('geo-base')
    const geoms = new Map()
    for (let i = 0; i < SPEC.meshes.length; i++) {
      if (SPEC.meshes[i].chunk === 'base') geoms.set(i, decodeMesh(SPEC.meshes[i], data))
    }
    const entries = parts.map(p => ({
      part: p, finish: p.f, meshIdx: p.m, color: p.base, matrix: p.T0,
      assign: slot => { p.slot = slot },
    }))
    buildBatches(entries, geoms)
    geoms.clear()
  })()
}

async function loadPoseChunk(pose) {
  const ps = SPEC.poses[pose]
  if (!ps || !ps.chunk || loadedChunks[pose]) return loadedChunks[pose]
  return loadedChunks[pose] = (async () => {
    const data = await inflate('geo-' + ps.chunk)
    const geoms = new Map()
    for (let i = 0; i < SPEC.meshes.length; i++) {
      if (SPEC.meshes[i].chunk === ps.chunk) geoms.set(i, decodeMesh(SPEC.meshes[i], data))
    }
    const ident = new Matrix4()
    const entries = Object.entries(ps.overrides).map(([idxStr, mIdx]) => {
      const p = parts[+idxStr]
      return {
        part: p, finish: p.f, meshIdx: mIdx, color: p.base, matrix: ident,
        assign: slot => { p.overrides[pose] = slot },
      }
    })
    buildBatches(entries, geoms)
    geoms.clear()
  })()
}

async function loadGlove(pose) {
  const fit = fitted(pose)
  if (!fit) return
  return gloveBatches[pose] ||= (async () => {
    const data = await inflate('geo-' + fit.chunk), geoms = new Map(), ident = new Matrix4()
    for (let i = 0; i < SPEC.meshes.length; i++) if (SPEC.meshes[i].chunk === fit.chunk) geoms.set(i, decodeMesh(SPEC.meshes[i], data))
    const entry = (part, mesh, matrix) => ({ part, finish: part.f, meshIdx: mesh, color: new Color(part.c), matrix, assign: () => {} })
    const list = [
      ...fit.parts.map(p => entry({ ...p, glove: pose }, p.m, ident)),
      ...fit.touch.map(t => entry({ n: 'spot_' + t.n, r: `${parts.find(p => p.n === t.n).r}, ${gapText(t.mm)}`, c: '#FF8A1F', f: 'soft', glove: pose, spot: t.n }, fit.ball, new Matrix4().makeTranslation(...t.at))),
    ]
    const made = buildBatches(list, geoms, veil)
    made.loaded = true
    return gloveBatches[pose] = made
  })()
}
const gapText = mm => mm < .01 ? 'under 0.01\u00a0mm' : mm > .094 ? 'just under 0.1\u00a0mm' : `${mm.toFixed(2)}\u00a0mm`

// ---- Pose application & visibility

const tmpM = new Matrix4()
const colorOf = p => app.coded ? p.code : p.base
const TONE = { pick: new Color('#ff8a1f'), hover: new Color('#ffb765') }

function syncVisibility() {
  const ps = SPEC.poses[app.pose]
  for (const b of allBatches) {
    for (let i = 0; i < b.userData.parts.length; i++) {
      b.setVisibleAt(i, false)
      for (const g of b.userData.ghosts) g.setVisibleAt(i, false)
    }
  }
  for (const p of parts) {
    const ovSlot = p.overrides[app.pose]
    const slot = ovSlot || p.slot
    p.activeSlot = slot
    if (!slot) continue
    if (!ovSlot) {
      const arr = ps.transforms[String(p.id)]
      if (arr) tmpM.fromArray(arr)
      else tmpM.copy(p.T0)
      slot.batch.setMatrixAt(slot.id, tmpM)
    }
    const layerOn = !!app.layers[p.k]
    const digitMatch = app.digit === 'all' || coverNow() === 'glove' || p.d === app.digit
    p.mode = !layerOn ? 'hide' : digitMatch ? 'show' : 'ghost'
    slot.batch.setVisibleAt(slot.id, p.mode === 'show')
    for (const g of slot.batch.userData.ghosts) g.setVisibleAt(slot.id, p.mode === 'ghost')
    slot.batch.setColorAt(slot.id, p.tint ? TONE[p.tint] : colorOf(p))
  }
  const cover = coverNow()
  for (const b of gloveBatches[app.pose]?.loaded ? gloveBatches[app.pose] : []) {
    b.userData.parts.forEach((p, i) => {
      // Seen through, the nails stay solid so their line can be read against the fork below.
      const show = p.spot ? app.marks && cover !== 'hand' : cover === 'glove' || (cover === 'both' && !!p.d)
      b.setVisibleAt(i, show)
      b.userData.ghosts[1].setVisibleAt(i, cover === 'both' && !p.d && !p.spot)
      if (cover === 'both' && !p.d && !p.spot) b.userData.ghosts[0].setVisibleAt(i, true)
    })
  }
  for (const b of allBatches) {
    let anyShow = false, anyGhost = false
    for (let i = 0; i < b.userData.parts.length; i++) {
      if (b.getVisibleAt(i)) anyShow = true
      if (b.userData.ghosts[0].getVisibleAt(i)) anyGhost = true
    }
    b.visible = anyShow
    for (const g of b.userData.ghosts) g.visible = anyGhost
  }
  settleShadows()
  stage.touch()
}

function tint(kind, list) {
  const chosen = new Set(list)
  let changed = false
  for (const p of parts) {
    const next = chosen.has(p) ? kind : p.tint === kind ? '' : p.tint
    if (next === p.tint || (kind === 'hover' && p.tint === 'pick')) continue
    p.tint = next
    if (p.activeSlot) p.activeSlot.batch.setColorAt(p.activeSlot.id, next ? TONE[next] : colorOf(p))
    changed = true
  }
  if (changed) stage.touch()
}

async function choosePose(pose, dissolveMs = 360) {
  if (app.busy || !(pose in SPEC.poses)) return
  if (pose === app.pose && dissolveMs > 0) return
  app.busy = true
  try {
    await loadPoseChunk(pose)
    if (app.cover !== 'hand') await loadGlove(pose)
    if (dissolveMs > 0) stage.dissolve(dissolveMs)
    app.pose = pose
    syncVisibility()
    describe()
    if (app.panel === 'glove') openPanel('glove', false)
    if (!app.turned || !fitted()) goView(app.view, 500)
    say(`${SPEC.poses[pose].name}. ${$('line').textContent}`)
  } finally { app.busy = false }
}

async function chooseCover(cover, dissolveMs = 300) {
  if (app.busy || !GLOVE || !(cover in COVERS)) return false
  if (cover !== 'hand' && !fitted()) {
    say(`No glove in this pose. It is fitted to ${poseList()}.`)
    return false
  }
  if (cover === app.cover) return true
  app.busy = true
  try {
    if (cover !== 'hand') await loadGlove(app.pose)
    if (dissolveMs > 0) stage.dissolve(dissolveMs)
    const solo = app.digit !== 'all'
    app.cover = cover
    syncVisibility()
    describe()
    if (app.panel === 'glove') openPanel('glove', false)
    if (!app.turned && (solo || !VIEWS[app.view])) goView(VIEWS[app.view] ? app.view : cover === 'hand' ? 'three' : app.view, 500)
    say(COVERS[cover])
    return true
  } finally { app.busy = false }
}

// ---- Camera, framing & Home

const frameShift = { x: 0, y: 0 }
const narrow = () => innerWidth <= 760
const shallow = () => innerHeight <= 520 && innerWidth >= 600

function clearArea() {
  const a = openArea()
  if (GLOVE && !(narrow() && app.panel)) a.b += 40
  return a
}
function openArea() {
  if (shallow()) return { l: 28, r: app.panel ? 350 : 110, t: 24, b: 112 }
  if (narrow()) return app.panel ? { l: 14, r: 14, t: 116, b: innerHeight * .54 + 8 } : { l: 14, r: 14, t: 132, b: 198 }
  return { l: 70, r: app.panel ? 390 : 70, t: 48, b: 152 }
}
function targetShift() {
  const a = clearArea()
  return { x: (a.r - a.l) / 2, y: (a.b - a.t) / 2 }
}
function applyShift() {
  const [w, h] = stage.size
  stage.camera.setViewOffset(w, h, frameShift.x, frameShift.y, w, h)
  stage.backdrop(.5 - frameShift.x / w, .53 + frameShift.y / h)
}

function directionFrom([azimuth, elevation]) {
  const a = azimuth * Math.PI / 180, e = elevation * Math.PI / 180
  return new Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), Math.cos(a) * Math.cos(e))
}

const gloveOn = () => coverNow() !== 'hand'
const FINGERS = ['index', 'middle', 'ring', 'little']
/** The nails a view is about: the chosen finger, or those that face the same way as the index. */
function nailSet(view) {
  const nails = fitted().nails
  if (app.digit in nails) return [nails[app.digit]]
  const way = new Vector3(...nails.index.n)
  return (view === 'profile' ? FINGERS.slice(0, 2) : FINGERS).map(d => nails[d]).filter(n => way.dot(new Vector3(...n.n)) > .5)
}
function nailBox(view) {
  const box = new THREE.Box3(), set = nailSet(view)
  for (const nail of set) box.expandByPoint(new Vector3(...nail.c))
  return box.expandByScalar(set.length > 1 ? 15 : 13)
}
/** Square to the nails, or level with the edge of the nearest, from the side with no finger in the way. */
function nailDirection(view) {
  const set = nailSet(view)
  if (view === 'nails') return set.reduce((v, nail) => v.add(new Vector3(...nail.n)), new Vector3()).normalize()
  const outer = !(app.digit in fitted().nails) || app.digit === 'index' || app.digit === 'thumb'
  return new Vector3(...set[0].s).multiplyScalar(outer ? -1 : 1).addScaledVector(new Vector3(...set[0].n), .06).normalize()
}

function activeBox(detailOnly = false) {
  const box = new THREE.Box3(), one = new THREE.Box3(), M = new Matrix4()
  // With the glove on, a finger is looked at rather than taken out.
  const only = coverNow() === 'glove' && app.digit !== 'all' ? app.digit : ''
  if (gloveOn() && !only && app.digit === 'all' && !detailOnly) {
    for (const b of gloveBatches[app.pose]?.loaded ? gloveBatches[app.pose] : []) b.userData.parts.forEach((p, i) => {
      if (!p.spot) box.union(b.getBoundingBoxAt(b.getGeometryIdAt(i), one))
    })
  }
  for (const p of parts) {
    if (!p.activeSlot || p.mode !== 'show') continue
    if (detailOnly && (p.d === 'palm' || p.k === 'reference')) continue
    if (only && (p.d !== only || p.k === 'reference')) continue
    const { batch, id } = p.activeSlot
    batch.getBoundingBoxAt(batch.getGeometryIdAt(id), one)
    batch.getMatrixAt(id, M)
    box.union(one.applyMatrix4(M))
  }
  if (box.isEmpty()) {
    return new THREE.Box3(new Vector3(...SPEC.size.lo), new Vector3(...SPEC.size.hi))
  }
  return box
}

function fit(box, direction, margin = 1.04) {
  const [w, h] = stage.size, a = clearArea()
  const tanV = Math.tan(stage.camera.fov * Math.PI / 360), tanH = tanV * w / h
  const fx = tanH * Math.max(.2, (w - a.l - a.r) / w), fy = tanV * Math.max(.2, (h - a.t - a.b) / h)
  const right = new Vector3().crossVectors(new Vector3(0, 1, 0), direction).normalize(), up = new Vector3().crossVectors(direction, right)
  const corners = Array.from({ length: 8 }, (_, i) => new Vector3(i & 1 ? box.max.x : box.min.x, i & 2 ? box.max.y : box.min.y, i & 4 ? box.max.z : box.min.z))
  const target = box.getCenter(new Vector3())
  let distance = 0
  for (let pass = 0; pass < 4; pass++) {
    distance = 0
    let l = 1e9, r = -1e9, t = -1e9, b = 1e9
    for (const c of corners) {
      const p = c.clone().sub(target), z = p.dot(direction), x = p.dot(right), y = p.dot(up)
      distance = Math.max(distance, Math.abs(x) / fx + z, Math.abs(y) / fy + z)
    }
    for (const c of corners) {
      const p = c.clone().sub(target), k = 1 / (distance - p.dot(direction))
      l = Math.min(l, p.dot(right) * k); r = Math.max(r, p.dot(right) * k); t = Math.max(t, p.dot(up) * k); b = Math.min(b, p.dot(up) * k)
    }
    target.addScaledVector(right, (l + r) / 2 * distance).addScaledVector(up, (t + b) / 2 * distance)
  }
  return { target, distance: distance * margin }
}
/** Up close the white knit runs behind the controls, so they get a dark ground there. */
function ground(distance, direction) {
  const all = new THREE.Box3(new Vector3(...SPEC.size.lo), new Vector3(...SPEC.size.hi))
  document.body.classList.toggle('close', gloveOn() && distance < .8 * fit(all, direction).distance)
}

function fly(direction, goal, ms = 750) {
  const { camera, controls } = stage
  const from = new THREE.Spherical().setFromVector3(camera.position.clone().sub(controls.target))
  const to = new THREE.Spherical().setFromVector3(direction)
  const start = controls.target.clone(), shift0 = { ...frameShift }, shift1 = targetShift()
  let turn = to.theta - from.theta
  turn -= Math.round(turn / (2 * Math.PI)) * 2 * Math.PI
  const at = new THREE.Spherical()
  controls.enabled = false
  ground(goal.distance, direction)
  return tween('camera', ms, u => {
    at.set(from.radius * (goal.distance / from.radius) ** u, from.phi + (to.phi - from.phi) * u, from.theta + turn * u).makeSafe()
    controls.target.lerpVectors(start, goal.target, u)
    camera.position.setFromSpherical(at).add(controls.target)
    camera.lookAt(controls.target)
    frameShift.x = shift0.x + (shift1.x - shift0.x) * u
    frameShift.y = shift0.y + (shift1.y - shift0.y) * u
    applyShift()
  }).then(() => { controls.enabled = true })
}

async function showNails(view) {
  if (!gloveOn() && !await chooseCover('glove')) return
  return goView(view)
}

function goView(view = app.view, ms = 750) {
  if (VIEWS[view] === null && !gloveOn()) view = 'three'
  app.view = view
  app.turned = false
  for (const b of $('views').querySelectorAll('[data-view]')) {
    b.setAttribute('aria-pressed', b.dataset.view === view)
    if (b.dataset.view === view && narrow()) $('views').scrollTo({ left: b.offsetLeft - ($('views').clientWidth - b.offsetWidth) / 2, behavior: calm.matches ? 'auto' : 'smooth' })
  }
  const near = VIEWS[view] === null
  const dir = near ? nailDirection(view) : directionFrom(VIEWS[view] || VIEWS.three)
  const goal = fit(near ? nailBox(view) : activeBox(view === 'detail'), dir, view === 'detail' ? .95 : 1.04)
  return fly(dir, goal, ms)
}

function goHome(ms = 650) {
  app.digit = 'all'
  app.picked = null
  tint('pick', [])
  if (app.panel === 'part') openPanel('')
  for (const b of $('digits').children) b.setAttribute('aria-pressed', b.dataset.digit === 'all')
  syncVisibility()
  return goView('three', ms)
}

function settleShadows() {
  const box = activeBox(false)
  const sphere = box.getBoundingSphere(new THREE.Sphere())
  stage.bounds(sphere.center, sphere.radius * 1.1 + 12)
}

// ---- Picking

const ray = new THREE.Raycaster()
function pick(x, y) {
  if (stage.partAt) return stage.partAt(x, y)
  const [w, h] = stage.size
  stage.camera.updateProjectionMatrix()
  stage.camera.updateMatrixWorld() // the last frame may be older than the last move
  ray.setFromCamera(new Vector2(x / w * 2 - 1, 1 - y / h * 2), stage.camera)
  const hits = ray.intersectObjects(allBatches.filter(b => b.visible), false)
  return hits.length ? hits[0].object.userData.parts[hits[0].batchId] : null
}

// ---- Panels

const title = text => { $('panel-title').textContent = text }
const say = text => { $('say').textContent = text }
const pairs = rows => rows.filter(r => r && r[1] !== undefined && r[1] !== null && r[1] !== '').flatMap(([k, v, small]) => [
  make('dt', { textContent: k }), make('dd', { className: 'num' }, String(v), small ? make('small', { textContent: small }) : null)])

function describe() {
  const ps = SPEC.poses[app.pose]
  $('name').textContent = ps.name
  const line = $('line')
  const cover = coverNow(), wanted = app.cover !== 'hand'
  // The pinch gap is a fact about the hand, so it stays whatever is drawn over it.
  line.textContent = (cover !== 'hand' ? `${cover === 'glove' ? 'White glove' : 'Glove seen through'}, ${fitted().confirmed ? 'fitted to this pose' : 'fit to be confirmed in this pose'}`
    : wanted ? `${ps.line.replace(/\.$/, '')}. No glove here. It is fitted to ${poseList()}.` : ps.line).replace(/ mm\b/g, '\u00a0mm')
  line.classList.toggle('warn', app.pose === 'pinch_index')
  for (const b of $('poses').children) {
    b.setAttribute('aria-pressed', b.dataset.pose === app.pose)
    b.classList.toggle('bare', wanted && !fitted(b.dataset.pose))
  }
  if (!GLOVE) return
  for (const b of $('cover').children) {
    b.setAttribute('aria-pressed', b.dataset.cover === cover)
    b.setAttribute('aria-disabled', b.dataset.cover !== 'hand' && !fitted())
  }
  for (const b of $('views').querySelectorAll('.near')) b.setAttribute('aria-disabled', !fitted())
  document.body.dataset.cover = cover
  document.body.classList.toggle('unfit', wanted && !fitted())
}

function toggle(name, small, checked, attr, onchange) {
  const input = make('input', { type: 'checkbox', checked, ...attr, onchange: () => onchange(input.checked) })
  return make('label', { className: 'toggle' }, make('span', {}, make('b', { textContent: name }), make('small', { textContent: small })), input)
}

function layersPanel() {
  title('Layers')
  for (const [key, label, sub] of LAYER_INFO) {
    const count = parts.filter(p => p.k === key).length
    body.append(toggle(`${label} (${count})`, sub, app.layers[key], { 'data-layer': key }, on => {
      app.layers[key] = on
      syncVisibility()
      say(`${label} ${on ? 'shown' : 'hidden'}`)
    }))
  }
  const show = keep => { for (const [k] of LAYER_INFO) app.layers[k] = keep(k); syncVisibility(); openPanel('layers', false) }
  body.append(make('p', { className: 'acts' },
    make('button', { className: 'act', textContent: 'Show all', onclick: () => show(() => true) }),
    make('button', { className: 'act', textContent: 'Only gears and cables', onclick: () => show(k => k === 'transmission') })))
  body.append(make('h3', { textContent: 'Colour' }), toggle('CAD colours', 'Blue cables run along the back, orange along the palm. Otherwise parts show their listed material.', app.coded, { 'data-colour': 'cad' }, on => {
    app.coded = on
    syncVisibility()
    say(on ? 'CAD colours' : 'Material colours')
  }))
}

function partsPanel() {
  title(`Parts (${parts.length})`)
  const query = make('input', { className: 'search', type: 'search', placeholder: 'Name, finger or material', 'aria-label': 'Filter parts' })
  const list = make('ul', { className: 'list' })
  const find = p => [p.r, p.n, p.d, LAYER_LABEL[p.k], p.sub, p.mat, p.env?.step_name].join(' ').toLowerCase()
  const render = () => {
    const words = query.value.trim().toLowerCase().split(/\s+/)
    const filtered = parts.filter(p => words.every(w => find(p).includes(w)))
    list.replaceChildren(...filtered.slice(0, 150).map(p => {
      const sw = make('i')
      sw.style.background = '#' + colorOf(p).getHexString()
      return make('li', {}, make('button', { className: app.picked === p ? 'on' : '', onclick: () => selectPart(p) },
        sw, make('span', {}, make('b', { textContent: p.r }), make('small', { textContent: material(p)[0] || LAYER_LABEL[p.k] }))))
    }))
    if (!filtered.length) list.append(make('li', { className: 'more', textContent: 'No part matches.' }))
    if (filtered.length > 150) list.append(make('li', { className: 'more', textContent: `First 150 of ${filtered.length}. Type to narrow the list.` }))
  }
  query.oninput = render
  body.append(query, list)
  render()
}

/** The parts list packs sources and doubts into one string. Lead with the material and keep the rest below. */
function material(p) {
  const text = p.mat || '', cut = text.search(/\s*[([]/), name = (cut < 0 ? text : text.slice(0, cut)).replace(/^\d+x\s+/, '').trim()
  const guess = /^assumed\b/i.test(name) || /\bassumed\b/i.test(text)
  const plain = name.replace(/^assumed\s+/i, '')
  return [plain && plain[0].toUpperCase() + plain.slice(1), guess ? 'Assumed, not confirmed' : '']
}

function partPanel() {
  const p = app.picked
  if (!p) return
  title(p.r)
  if (p.env) body.append(make('p', { className: 'alert', textContent: 'Unmeasured space claim. Do not make or order from it.' }))
  else if (/^HOLD\b/.test(p.hurd)) body.append(make('p', { className: 'alert', textContent: 'On hold. See the source notes before making or ordering it.' }))
  const [name, guess] = material(p)
  body.append(make('dl', {}, ...pairs([
    ['Material', name, guess],
    ['Size', p.sz.map(x => x.toFixed(x < 10 ? 1 : 0)).join(' × ') + ' mm', 'outside, in the neutral pose'],
    ['Group', p.sub || LAYER_LABEL[p.k]],
    ['CAD name', p.n],
    ['STEP name', p.env?.step_name],
  ])))
  body.append(make('p', { className: 'acts' },
    make('button', { className: 'act', textContent: p.d === 'palm' ? 'Show only the palm' : `Show only the ${DIGIT_LABEL[p.d].toLowerCase()}${p.d === 'thumb' ? '' : ' finger'}`, onclick: () => isolateDigit(p.d) }),
    make('button', { className: 'act', textContent: 'Clear', onclick: () => openPanel('') })))
  const notes = [['Material', p.mat], ['Process', p.proc], ['Before use', p.hurd], ['Reference', p.env?.note]].filter(n => n[1])
  if (notes.length) body.append(make('details', {}, make('summary', { textContent: 'Source notes' }), ...notes.map(([k, v]) => make('p', { className: 'minor note' }, make('b', { textContent: k + '. ' }), v))))
}

function infoPanel() {
  title(`Contour, ${SPEC.edition.name}`)
  const outline = SPEC.size.hi.map((x, i) => Math.round(x - SPEC.size.lo[i]))
  body.append(
    make('p', { textContent: 'An alternate, tendon-driven design study. It is not the HAND20 Slim hand. Do not mix their parts, joint positions or poses.' }),
    make('p', { textContent: SPEC.edition.about }),
    make('dl', {}, ...pairs([
      ['Parts', SPEC.part_count, SPEC.envelope_count ? `${SPEC.envelope_count} of them are unmeasured space claims for the board, plugs and wire bundles` : ''],
      ['Drives', '20 Mosrac J1506', 'Rods spread the fingers. Gears bend the knuckles and middle joints, cables the end joints. The thumb is driven directly.'],
      GLOVE && ['White glove', `Drawn in ${poseList()}`, 'One separate shape for each'],
      ['Poses', SPEC.pose_order.length, 'Fixed. The view fades between them because no path has been checked.'],
      ['Outline', `${outline[0]} × ${outline[1]} × ${outline[2]} mm`, 'neutral pose'],
      ['Drawing', stage.soft ? 'Simplified, without WebGL 2' : 'Full 3D'],
    ])))
  if (SPEC.poses.pinch_index) body.append(make('h3', { textContent: 'Pinch approach' }), make('p', { textContent: SPEC.poses.pinch_index.line }))
  body.append(make('p', { className: 'minor', textContent: 'Drawings only. Nothing here has been built, moved or load tested.' }),
    make('details', {}, make('summary', { textContent: 'Licences' }), make('pre', { textContent: $('licenses').content.textContent })))
}

function glovePanel() {
  title('White glove')
  const fit = fitted()
  body.append(make('p', { textContent: 'One knit cover for the whole hand with five separate satin nails, drawn over the 399 parts. It is meant to come off. Nobody has made it or tried to put it on.' }))
  if (!fit) {
    body.append(make('p', { className: 'alert', textContent: `Not drawn in ${SPEC.poses[app.pose].name}. The knit would press against itself there, and that shape has not been worked out.` }),
      make('p', { className: 'acts' }, ...SPEC.pose_order.filter(p => fitted(p)).map(p => make('button', { className: 'act', textContent: SPEC.poses[p].name, 'data-fit': p, onclick: async () => { if (app.cover === 'hand') app.cover = 'glove'; await choosePose(p) } }))))
  } else {
    if (!fit.confirmed) body.append(make('p', { className: 'alert', textContent: `Fit to be confirmed in ${SPEC.poses[app.pose].name}. The gaps come from the drawing alone. Nothing has been tried on a real hand.` }))
    const list = make('ul', { className: 'list' }, ...fit.touch.map(t => {
      const p = parts.find(q => q.n === t.n)
      return make('li', {}, make('button', { 'data-spot': t.n, onclick: () => showSpot(t) }, make('i', { style: 'background:#ff8a1f' }), make('b', { textContent: p.r }), make('small', { className: 'num', textContent: gapText(t.mm) })))
    }))
    body.append(make('h3', { textContent: `Where the knit rests in ${SPEC.poses[app.pose].name}` }),
      make('p', { className: 'minor', textContent: `Under ${GLOVE.near} mm in the model, so in practice it touches. The knit there would rub or press.` }), list,
      toggle('Mark these spots', 'Orange dots on the glove', app.marks, { 'data-marks': '' }, async on => {
        app.marks = on
        if (on && !gloveOn()) await chooseCover('both')
        syncVisibility()
        say(on ? 'Spots marked' : 'Marks hidden')
      }),
      make('dl', {}, ...pairs([
        ['Knit', `${fit.wall[1].toFixed(2)} mm thick`, `Drawn thinner under the nails and where fingers press together, ${fit.wall[0].toFixed(2)} mm at the least`],
        ['Fitted poses', poseList(), 'One shape each, nothing in between'],
      ])))
  }
  body.append(make('p', { className: 'minor', textContent: 'Shape only. Stretch, seams, wrinkles, grip, wear and movement are not modelled. The screw under each nail can be reached only with the nail and glove off.' }))
}
/** Looks at one tight spot through the glove, on its own finger and from the side it is on. */
async function showSpot(t) {
  const part = parts.find(p => p.n === t.n), M = new Matrix4()
  app.marks = true
  app.digit = part.d
  for (const b of $('digits').children) b.setAttribute('aria-pressed', b.dataset.digit === app.digit)
  if (coverNow() !== 'both') await chooseCover('both', 0)
  syncVisibility()
  tint('pick', [part])
  const input = body.querySelector('[data-marks]')
  if (input) input.checked = true
  const { batch, id } = part.activeSlot
  batch.getMatrixAt(id, M)
  const middle = batch.getBoundingBoxAt(batch.getGeometryIdAt(id), new THREE.Box3()).applyMatrix4(M).getCenter(new Vector3())
  const at = new Vector3(...t.at), dir = at.clone().sub(middle).normalize().add(new Vector3(0, .25, 0)).normalize()
  app.turned = true
  for (const b of $('views').querySelectorAll('[data-view]')) b.setAttribute('aria-pressed', false)
  say(`${part.r}, ${gapText(t.mm)}`)
  return fly(dir, fit(new THREE.Box3().setFromCenterAndSize(at, new Vector3(44, 44, 44)), dir))
}

const PANELS = { glove: glovePanel, layers: layersPanel, parts: partsPanel, info: infoPanel, part: partPanel }
function openPanel(name, focus = true) {
  const old = app.panel
  if (name !== 'part') { app.picked = null; tint('pick', []) }
  app.panel = name
  body.replaceChildren()
  panel.hidden = !name
  document.body.classList.toggle('sheet', !!name)
  document.body.dataset.panel = name
  for (const b of $('tabs').children) b.setAttribute('aria-expanded', b.dataset.panel === name)
  if (name) {
    PANELS[name]()
    body.scrollTop = 0
    if (focus) $('panel-title').focus({ preventScroll: true })
  }
  if (!old !== !name) {
    if (narrow()) goView(app.view, 500)
    else {
      const a = { ...frameShift }, b = targetShift()
      tween('shift', 400, u => { frameShift.x = a.x + (b.x - a.x) * u; frameShift.y = a.y + (b.y - a.y) * u; applyShift() })
    }
  }
}
function closePanel() {
  const opener = [...$('tabs').children].find(b => b.dataset.panel === app.panel)
  openPanel('')
  ;(opener || canvas).focus({ preventScroll: true })
}

function selectPart(part) {
  if (!part || !part.n) return
  if (part.glove) return openPanel('glove', false)
  app.picked = part
  tint('pick', [part])
  openPanel('part', false)
  say(`Selected ${part.r}`)
}

function isolateDigit(digit) {
  app.digit = digit
  for (const b of $('digits').children) b.setAttribute('aria-pressed', b.dataset.digit === digit)
  syncVisibility()
  goView(app.view, 550)
  say(digit === 'all' ? 'Showing the whole hand' : `Showing ${coverNow() === 'glove' ? 'the' : 'only'} ${DIGIT_LABEL[digit].toLowerCase()}`)
}

// ---- Pointer, keys & controls

function wirePointer() {
  let down = null, hoverAt = null, over = null
  const tip = $('tip')
  const clearHover = () => { hoverAt = null; if (over) { over = null; tint('hover', []) } tip.hidden = true; canvas.classList.remove('over') }
  canvas.addEventListener('pointerdown', e => {
    down = e.isPrimary ? [e.clientX, e.clientY, performance.now()] : null
    $('hint').classList.add('gone')
    clearHover()
  })
  canvas.addEventListener('pointerup', e => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 6 || performance.now() - down[2] > 600) { down = null; return }
    down = null
    const p = pick(e.clientX, e.clientY)
    if (p) selectPart(p)
    else if (app.panel === 'part') openPanel('')
  })
  canvas.addEventListener('pointercancel', () => { down = null })
  canvas.addEventListener('pointermove', e => { if (e.pointerType === 'mouse' && !e.buttons) hoverAt = [e.clientX, e.clientY] })
  canvas.addEventListener('pointerleave', clearHover)
  canvas.addEventListener('dblclick', () => goHome())
  stage.each(() => {
    if (!hoverAt || tweens.size) return false
    const [x, y] = hoverAt
    hoverAt = null
    const p = pick(x, y)
    if (p !== over) {
      over = p
      tint('hover', p && p.id !== undefined && p !== app.picked ? [p] : [])
      tip.textContent = p ? p.r || p.n : ''
      canvas.classList.toggle('over', !!p)
    }
    tip.hidden = !p
    if (p) tip.style.transform = `translate(${Math.min(x + 14, innerWidth - tip.offsetWidth - 8)}px,${Math.max(8, y - 34)}px)`
    return false
  })
  if (GLOVE) stage.controls.addEventListener('end', () => {
    const from = stage.camera.position.clone().sub(stage.controls.target)
    ground(from.length(), from.normalize())
  })
  stage.controls.addEventListener('start', () => {
    tweens.get('camera')?.done()
    app.turned = true
    for (const b of $('views').querySelectorAll('[data-view]')) b.setAttribute('aria-pressed', false)
  })
}

function orbitBy(theta, phi, zoom = 1) {
  const { camera, controls } = stage, s = new THREE.Spherical().setFromVector3(camera.position.clone().sub(controls.target))
  s.theta += theta; s.phi += phi; s.radius = Math.min(controls.maxDistance, Math.max(controls.minDistance, s.radius * zoom))
  camera.position.setFromSpherical(s.makeSafe()).add(controls.target)
  app.turned = true
  stage.touch()
}

function wireControls() {
  $('edition').textContent = `Alternate design, ${SPEC.edition.name}`
  document.title = `HAND20 Contour, ${SPEC.edition.name}, alternate tendon-driven hand`
  canvas.addEventListener('keydown', e => {
    const step = .09, act = {
      ArrowLeft: () => orbitBy(-step, 0), ArrowRight: () => orbitBy(step, 0), ArrowUp: () => orbitBy(0, -step), ArrowDown: () => orbitBy(0, step),
      '+': () => orbitBy(0, 0, .9), '=': () => orbitBy(0, 0, .9), '-': () => orbitBy(0, 0, 1.11), 0: () => goHome(),
    }[e.key]
    if (act && !e.metaKey && !e.ctrlKey && !e.altKey) { act(); e.preventDefault() }
  })
  for (const pose of SPEC.pose_order) {
    $('poses').append(make('button', { textContent: SPEC.poses[pose].name, 'data-pose': pose, onclick: () => choosePose(pose) }))
  }
  for (const d of DIGIT_ORDER) {
    $('digits').append(make('button', { textContent: DIGIT_LABEL[d], 'data-digit': d, 'aria-pressed': d === 'all', onclick: () => isolateDigit(d) }))
  }
  if (GLOVE) {
    document.body.classList.add('gloved')
    $('cover').hidden = false
    for (const [key, name] of Object.entries(COVERS)) $('cover').append(make('button', { textContent: name, 'data-cover': key, onclick: () => chooseCover(key) }))
    for (const b of document.querySelectorAll('.near, #tabs [data-panel=glove]')) b.hidden = false
  }
  for (const b of $('tabs').children) b.onclick = () => app.panel === b.dataset.panel ? closePanel() : openPanel(b.dataset.panel)
  for (const b of $('views').querySelectorAll('[data-view]')) b.onclick = () => VIEWS[b.dataset.view] === null ? showNails(b.dataset.view) : goView(b.dataset.view)
  $('home-btn').onclick = () => goHome()
  $('close').onclick = closePanel
  $('status').textContent = 'Not HAND20 Slim. What is this?'
  $('status').onclick = () => openPanel('info')
  addEventListener('keydown', e => { if (e.key === 'Escape' && app.panel) closePanel() })
  let timer
  addEventListener('resize', () => {
    applyShift()
    clearTimeout(timer)
    timer = setTimeout(() => goView(app.view, 0), 120)
  })
}

// ---- Start

async function start() {
  const query = new URLSearchParams(location.hash.slice(1))
  let plain = query.get('draw') === 'plain' || !hasWebGL2()
  if (!plain) {
    try { stage = createStage(canvas) } catch { plain = true }
  }
  if (plain) stage = createSoftStage(canvas)
  stage.controls.enablePan = true
  stage.controls.screenSpacePanning = true
  document.body.dataset.draw = plain ? 'plain' : 'full'
  $('plain').hidden = !plain
  stage.ground((SPEC.size?.lo[1] ?? -30) - .6)
  stage.glow(1)
  stage.each(runTweens)
  wireControls()
  wirePointer()
  await loadBase()
  const asked = query.get('pose')
  if (asked && asked in SPEC.poses) {
    await loadPoseChunk(asked)
    app.pose = asked
  }
  const view = query.get('view') in VIEWS ? query.get('view') : 'three'
  const cover = query.get('cover') in COVERS ? query.get('cover') : VIEWS[view] === null ? 'glove' : 'hand'
  if (GLOVE && cover !== 'hand') {
    app.cover = cover
    await loadGlove(app.pose)
  }
  stage.camera.position.copy(directionFrom([VIEWS.three[0] - 20, VIEWS.three[1] + 4]).multiplyScalar(760))
  stage.start()
  syncVisibility()
  describe()
  $('wait').remove()
  document.body.dataset.ready = 'true'
  await goView(view, 900)
  setTimeout(() => $('hint').classList.add('gone'), 6000)
  document.body.dataset.ready = 'done'
  // Idle prefetch remaining poses
  for (const pose of SPEC.pose_order) {
    if (pose === app.pose) continue
    await new Promise(r => (window.requestIdleCallback || (f => setTimeout(f, 300)))(r, { timeout: 3000 }))
    await loadPoseChunk(pose)
  }
  document.body.dataset.loaded = 'true'
}

window.contourViewer = {
  app, SPEC, parts, get stage() { return stage },
  choosePose, chooseCover, coverNow, showNails, glove: gloveBatches, goView, goHome, openPanel, isolateDigit, selectPart, syncVisibility, pick,
}
start().catch(err => {
  console.error(err)
  const w = $('wait') || document.body.appendChild(make('p', { id: 'wait' }))
  w.textContent = 'Contour 3D view could not be opened.'
})
