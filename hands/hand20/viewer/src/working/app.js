// ---- Interface

const $ = id => document.getElementById(id)
const make = (tag, props = {}, ...children) => {
  const e = Object.assign(document.createElement(tag), props)
  for (const [k, v] of Object.entries(props)) if (k.includes('-')) e.setAttribute(k, v)
  e.append(...children.filter(c => c !== null && c !== undefined))
  return e
}
const N = SPEC.notes
const canvas = $('view'), panel = $('panel'), body = $('body')
const DIGIT = { thumb: 'Thumb', index: 'Index', middle: 'Middle', ring: 'Ring', little: 'Little' }
const HAND_ORDER = ['thumb', 'index', 'middle', 'ring', 'little']
const MOTION = {
  spread: ['Spread', 'toward little finger'], mcp: ['Knuckle', 'bend'], pip: ['Middle joint', 'bend'], dip: ['End joint', 'bend'],
  opposition: ['Opposition', 'across the palm'], cmc: ['Base', 'bend'], ip: ['End joint', 'bend'],
}
const motionOf = name => { const [d, m] = name.split('_'); return { digit: DIGIT[d], ...(m === 'mcp' && d === 'thumb' ? { label: 'Middle joint' } : { label: MOTION[m][0] }) } }
const jointTitle = name => { const m = motionOf(name); return `${m.digit}, ${m.label.toLowerCase()}` }
const LOOKS = [...COVER_IDS, 'bare']

let stage, hand
const app = { look: 'bare', finish: 'white', panel: '', view: 'three', nail: 'all', outline: true, digit: 'index', joint: null, picked: null, isolate: null, peel: 1, layers: 0, pose: 'neutral', busy: false, replay: null, motion: { start: 'open', end: workingMount ? 'round_ok' : 'pinch_index', fan: 'slim' } }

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

// ---- Camera

// Drives take their output screws from the little-finger side and their wires
// from the thumb side, so each of those faces gets its own camera.
const VIEWS = { three: workingMount ? [-65, 8] : [-30, 15], back: [0, 4], palm: [174, 5], nails: [-18, 28], profile: null, screws: [62, 9], wires: [-72, 8] }
const frameShift = { x: 0, y: 0 }
const narrow = () => innerWidth <= 760
const shallow = () => innerHeight <= 520 && innerWidth >= 600

function clearArea() {
  // Pixels kept free of interface on each edge.
  if (shallow() && lens) return { l: 150, r: app.panel ? 340 : 130, t: 24, b: 150 }
  if (narrow() && lens && !app.panel) return { l: 20, r: 20, t: 130, b: 250 }
  if (shallow()) return { l: 30, r: app.panel ? 340 : 110, t: 24, b: 118 }
  if (narrow()) return app.panel ? { l: 16, r: 16, t: app.panel === 'joint' ? 170 : 104, b: innerHeight * .52 + 8 } : { l: 14, r: 14, t: $('shown').hidden ? 116 : 168, b: 196 }
  if (lens) return { l: 190, r: app.panel ? 390 : 190, t: 150, b: 236 }
  return { l: app.panel === 'joint' ? 50 : 70, r: app.panel ? 390 : 70, t: app.panel === 'joint' ? 196 : isNail(app.view) ? 84 : 46, b: 172 }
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

function fit(box, direction, margin = 1) {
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

function fly(direction, goal, ms = 900) {
  const { camera, controls } = stage
  // Finish any drag inertia before applying a preset camera or resetting the orbit.
  if (controls.enableDamping) {
    controls.enableDamping = false
    controls.update()
    controls.enableDamping = true
  }
  const from = new THREE.Spherical().setFromVector3(camera.position.clone().sub(controls.target))
  const to = new THREE.Spherical().setFromVector3(direction)
  const start = controls.target.clone(), shift0 = { ...frameShift }, shift1 = targetShift()
  let turn = to.theta - from.theta
  turn -= Math.round(turn / (2 * Math.PI)) * 2 * Math.PI
  const at = new THREE.Spherical()
  controls.enabled = false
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

function handBox() {
  const box = hand.bounds(p => p.mode !== 'hide' && (p.mode === 'show' || app.panel === 'joint' || app.isolate))
  return box.isEmpty() ? new THREE.Box3(new Vector3(-85, -25, -40), new Vector3(60, 199, 25)) : box
}

function nailsBox() {
  const box = new THREE.Box3(), tips = fingertips(hand.q), p = new Vector3()
  for (const d of SPEC.skeleton.digits) {
    box.expandByPoint(p.fromArray(tips[d]))
    const last = joints.filter(j => j.digit === d).at(-1)
    if (last) box.expandByPoint(p.setFromMatrixPosition(hand.frames[last.name]))
  }
  return box.isEmpty() ? handBox() : box.expandByScalar(14)
}

// ---- Nails, one or all, square on and from the side

const nailFrames = () => SPEC.nails?.[coverSet()]
/** What the picker marks: the nail asked for, or the middle one, which has an approved outline, where one has to be chosen. */
const chosenNail = view => app.nail === 'all' && view === 'profile' ? ['middle', 'index', 'ring', 'little', 'thumb'].find(d => nailFrames()?.[d]) : app.nail
const isNail = view => view === 'nails' || view === 'profile'
/** The chosen nail, or all the fingers' nails, with the thumb where Slim lies flat and the thumb is beside them. World places, for the pose on screen. */
function nailSet(view) {
  const M = nailFrames()
  const at = d => {
    const { j, c, n, s } = M[d], f = hand.frames[j]
    return { d, c: new Vector3(...c).applyMatrix4(f), n: new Vector3(...n).transformDirection(f), s: new Vector3(...s).transformDirection(f) }
  }
  const one = chosenNail(view)
  const all = ['index', 'middle', 'ring', 'little', ...(SPEC.profile === 'slim' && app.pose === 'neutral' ? ['thumb'] : [])]
  return one === 'all' ? all.filter(d => M[d]).map(at) : [at(one)]
}
function nailGoal(view) {
  const set = nailSet(view), box = new THREE.Box3()
  for (const o of set) box.expandByPoint(o.c)
  box.expandByScalar(15)
  const direction = new Vector3()
  // Square to the nails that face the index's way. Fingers curled further stay in frame, seen as they are.
  for (const o of set) o.n.dot(set[0].n) > .5 && direction.add(o.n)
  direction.normalize()
  const thumb = set.length > 1 && !canPose() && set.find(o => o.d === 'thumb')
  if (!thumb) return [direction, fit(box, direction, 1.02)]
  // Seam and Pearl in Flat: turn part way to the thumb's nail and look from 10 degrees higher, then lift all five off the shade below.
  direction.addScaledVector(thumb.n, .55).normalize()
  direction.addScaledVector(new Vector3(0, 1, 0), Math.tan(Math.PI / 18)).normalize()
  const goal = fit(box, direction, 1.02)
  goal.target.y -= 2
  return [direction, goal]
}

// ---- One fingertip, alone and level. Bone frame of verification/fingertips: +Y right, +Z up, seen along X.

const SIDE = new THREE.Box3(new Vector3(-15, 77.5, -.1), new Vector3(16, 102.5, .1))  // one scale for every finger
const alone = () => app.view === 'profile' && !app.replay && !app.isolate && app.panel !== 'joint' && nailFrames()?.[chosenNail('profile')] || null
const sectionFor = digit => SPEC.section?.digits?.[digit] || (SPEC.section?.line && SPEC.section.digit === digit ? SPEC.section : null)
function sectionPath(data) {
  if (!data) return ''
  if (data.line) return 'M' + data.line.map(p => p.join(' ')).join('L')
  const trace = (ys, zs) => {
    let d = '', open = false
    for (let i = 0; i < ys.length; i++) {
      const y = ys[i], z = zs[i]
      if (y == null || z == null || !Number.isFinite(y) || !Number.isFinite(z)) { open = false; continue }
      d += (open ? 'L' : 'M') + y + ' ' + z
      open = true
    }
    return d
  }
  return trace(data.y_mm, data.dorsal_z_mm) + trace(data.y_mm, data.palmar_z_mm)
}
let lens = false
/** Show one tip or the whole hand. The profile lens is so long that nearness changes size by under half a percent. */
function syncAlone() {
  const one = alone(), { camera, controls } = stage
  const digit = chosenNail('profile'), sec = one ? sectionFor(digit) : null
  hand.setAlone(one && { joint: one.j, box: one.b })
  document.body.classList.toggle('alone', !!one)
  $('outline').hidden = !one || !sec
  if (sec) $('section').firstElementChild.firstElementChild.setAttribute('d', sectionPath(sec))
  if (lens === !!one) return
  lens = !!one
  camera.fov = lens ? 1 : 24
  camera.near = lens ? 300 : 10
  camera.far = lens ? 12000 : 4000
  controls.minDistance = lens ? 900 : 70
  controls.maxDistance = lens ? 9000 : 1600
  stage.study(lens)
  stage.ground(lens ? -1e4 : (SPEC.size?.lo[1] ?? -25) - .6)
}
/** Other tasks need the whole hand again. */
function leaveAlone() {
  if (app.view === 'profile') { app.view = 'three'; goView('three', 0) }
}
/** Lay the scale bar and the approved line over the picture, from the same camera. */
function placeSection() {
  if (!lens) return $('section').toggleAttribute('hidden', true), false
  const [w, h] = stage.size, at = (y, z) => { const v = new Vector3(y - 14, z + 90, 0).project(stage.camera); return [(v.x + 1) / 2 * w, (1 - v.y) / 2 * h] }
  stage.camera.updateProjectionMatrix()
  stage.camera.updateMatrixWorld()
  const mm = h / 2 / (Math.tan(stage.camera.fov * Math.PI / 360) * stage.camera.position.distanceTo(stage.controls.target))
  $('bar').style.width = `${(10 * mm).toFixed(1)}px`
  const square = stage.camera.getWorldDirection(new Vector3()).z < -.99999, line = $('section')
  line.toggleAttribute('hidden', !(square && app.outline && !$('outline').hidden))
  const o = at(0, 0), y = at(1, 0), z = at(0, 1), text = [y[0] - o[0], y[1] - o[1], z[0] - o[0], z[1] - o[1], ...o].map(n => n.toFixed(2)).join(' ')
  if (line.dataset.at !== text) line.firstElementChild.setAttribute('transform', `matrix(${line.dataset.at = text})`)
  return false
}
function syncNails() {
  const M = nailFrames(), on = !!M && isNail(app.view)
  $('fingers').hidden = !on
  document.body.classList.toggle('nailed', on)
  $('views').querySelector('[data-view=profile]').hidden = !M
  if (M && app.nail !== 'all' && !M[app.nail]) app.nail = 'all'
  for (const b of $('fingers').children) {
    b.hidden = b.dataset.nail === 'all' ? app.view === 'profile' : !M?.[b.dataset.nail]
    b.setAttribute('aria-pressed', b.dataset.nail === chosenNail(app.view))
  }
}
function showNail(digit) {
  app.nail = digit
  say(digit === 'all' ? 'Nails together' : `${DIGIT[digit]} ${app.view === 'profile' ? 'fingertip from the side' : 'nail'}`)
  return goView(app.view, 600)
}

function goView(view = app.view, ms = 900) {
  if (view === 'profile' && !nailFrames()) view = 'nails'
  app.view = view
  syncNails()
  app.turned = false
  for (const b of $('views').children) {
    b.setAttribute('aria-pressed', b.dataset.view === view)
    if (b.dataset.view === view && narrow()) $('views').scrollTo({ left: b.offsetLeft - ($('views').clientWidth - b.offsetWidth) / 2, behavior: calm.matches ? 'auto' : 'smooth' })
  }
  if (lens !== !!alone()) { stage.dissolve(calm.matches ? 0 : ms && 420); ms = 0 }
  refresh()
  settleShadows()
  if (lens) return fly(new Vector3(0, 0, 1), fit(SIDE, new Vector3(0, 0, 1)), 0)
  if (isNail(view) && nailFrames()) return fly(...nailGoal(view), ms)
  const direction = directionFrom(app.layers > .02 && view === 'three' ? [-62, 12] : VIEWS[view])
  const goal = fit(view === 'nails' ? nailsBox() : handBox(), direction, view === 'nails' ? 1.06 : 1)
  if (view !== 'nails') app.reach = goal.distance
  return fly(direction, goal, ms)
}

/** Keep the direction someone chose, and move only far enough to fit a new shape. */
function reframe(box = handBox(), ms = 600) {
  const { camera, controls } = stage, goal = fit(box, camera.position.clone().sub(controls.target).normalize())
  app.reach = goal.distance
  return fly(camera.position.clone().sub(controls.target).normalize(), goal, ms)
}

function settleShadows() {
  if (lens) return stage.bounds(new Vector3(0, 90, 0), 26)
  const box = handBox()
  const sphere = box.getBoundingSphere(new THREE.Sphere())
  stage.bounds(sphere.center, sphere.radius * 1.08 + 12)
}

// ---- What is visible

function refresh() {
  syncAlone()
  const cover = coverSet()
  // `x` names the cover that replaces this part, such as Plate and its longer guard screws.
  const showBase = p => p.cover ? p.y === cover && app.peel > 0 ? 'show' : 'hide' : p.x === cover && app.peel >= 1 ? 'hide' : 'show'
  const wiredLive = !!(hand.wireRig && hand.wireRig.allValid)
  if (app.replay) {
    hand.display(p => p.cover || (!wiredLive && p.g === 'electronics') ? 'hide' : 'show')
    $('replay-badge').textContent = wiredLive ? 'Wired mechanism · covers hidden' : 'Rigid hand · wiring and covers hidden'
  } else if (app.panel === 'joint' && app.joint) {
    hand.display(p => p.cover ? 'hide' : p.s.some(s => s[0] === app.joint) ? 'show' : 'ghost', .035)
  } else if (app.isolate) {
    hand.display(p => app.isolate.has(p) ? 'show' : p.cover ? 'hide' : 'ghost')
  } else if (lens) hand.display(p => p.cover && p.y === cover && (!canPose() || p.l === hand.state.alone.joint) ? 'show' : 'hide')
  else hand.display(showBase)
  // Slim's one-piece white skins, Seam and Pearl, while one is on screen.
  const skin = SPEC.profile === 'slim' && cover && app.peel > 0 && !canPose() && !app.replay && !(app.panel === 'joint' && app.joint) && (!app.isolate || [...app.isolate].some(p => p.cover))
  stage.keyLight(skin ? 'front' : 'side')
  $('peel-row').hidden = !cover || !!app.replay
  $('replay-badge').hidden = !app.replay
  if (app.replay) document.body.dataset.replay = wiredLive ? 'wired' : 'rigid'
  else delete document.body.dataset.replay
  settleShadows()
}
/** Which cover geometry fits the current look and pose. */
const coverSet = () => {
  if (app.look === 'bare' || SPEC.covers[app.look].poseable) return app.look === 'bare' ? '' : app.look
  // A fitted skin is drawn only at the exact angles it was shaped for, whatever the pose is called.
  const set = SPEC.covers[app.look].sets[app.pose], q = set && wholePose(app.pose)
  return q && joints.every(j => Math.abs(hand.q[j.name] - q[j.name]) < 1e-6) ? set : ''
}

function setReveal(value) {
  app.peel = value
  const size = SPEC.covers[app.look]?.size
  if (size) {
    const lo = size.lo[1] - 24, top = Math.max(size.hi[1], 210) + 34
    hand.reveal.constant = -hand.reveal.normal.y * (lo + (top - lo) * value)
  }
  const s = $('peel')
  s.value = Math.round(value * 100)
  s.setAttribute('aria-valuetext', value >= 1 ? 'Fully on' : value <= 0 ? 'Off' : `${Math.round(value * 100)} percent on`)
  fill(s)
  stage.touch()
}

function setLayers(value) {
  const was = app.layers
  app.layers = hand.state.layers = value
  $('layer').value = Math.round(value * 100)
  fill($('layer'))
  hand.place()
  settleShadows()
  return was
}

const fill = input => input.style.setProperty('--fill', `${(input.value - input.min) / (input.max - input.min) * 100}%`)

async function chooseLook(look, animate = true) {
  if (workingMount && look !== 'bare') return
  if (app.busy || (look === app.look && animate && !app.replay)) return
  if (app.replay) {
    // The move ends here. Go back to the pose it began from, not to an angle half way.
    const { saved } = app.replay
    exitReplay(false)
    setPose(saved.pose in SPEC.skeleton.poses ? saved.pose : saved.q, 0)
  }
  app.busy = true
  try {
    leaveFocus()
    if (look !== 'bare') {
      if (!hand.loaded[look]) say(`Loading ${N.looks[look].name}`)
      await hand.load(look)
    }
    const old = app.look
    if (animate && old !== 'bare') await tween('peel', 480 * app.peel, u => setReveal(app.peel * (1 - u)))
    app.look = look
    describe()
    if (look !== 'bare') setReveal(0)
    if (look !== 'bare' && !knows(app.pose)) {
      const asked = app.pose, q = { ...hand.q }, home = nearestShape(q)
      await hand.load(SPEC.covers[look].sets[home])
      await setPose(home)
      tellShape(asked, home, q)
    }
    if (look !== 'bare') await hand.load(coverSet())
    const glow = stage.glowing, aim = look === 'bare' ? 1 : 0
    tween('glow', 700, u => stage.glow(glow + (aim - glow) * u))
    setReveal(look === 'bare' ? 1 : 0)
    app.peel = look === 'bare' ? 1 : .001
    refresh()
    if (look !== 'bare') await tween('peel', animate ? 900 : 0, u => setReveal(Math.max(.001, u)))
    refresh()
    if (app.panel) openPanel(app.panel === 'part' ? '' : app.panel, false)
    syncNails()
    if (!$('shown').hidden && !isNail(app.view) && app.panel !== 'joint') app.turned ? reframe() : goView(app.view, 600)
    if (isNail(app.view) && (!app.turned || app.view === 'profile') && app.panel !== 'joint') goView(app.view, 600)
    say(`${N.looks[look].name}. ${N.looks[look].line}`)
  } finally { app.busy = false }
}

function describe() {
  const look = N.looks[app.look]
  $('name').textContent = workingMount ? poseLabel(app.pose) : look.name
  $('line').textContent = look.line
  $('shown').hidden = true
  for (const b of $('looks').children) b.setAttribute('aria-pressed', b.dataset.look === app.look)
}
const say = text => { $('say').textContent = text }

// ---- Pose

const wholePose = name => Object.fromEntries(joints.map(j => [j.name, SPEC.skeleton.poses[name][j.name] ?? 0]))
plateOn = () => app.look === 'mechanical'
const canPose = () => app.look === 'bare' || SPEC.covers[app.look].poseable
const knows = name => canPose() ? Object.hasOwn(SPEC.skeleton.poses, name) : name in SPEC.covers[app.look].sets

/** The modelled shape nearest to these angles. Rest wins a near tie, because it is the calm one. */
function nearestShape(q) {
  const off = name => { const w = wholePose(name); return Math.sqrt(joints.reduce((n, j) => n + (w[j.name] - q[j.name]) ** 2, 0) / joints.length) - (name === 'rest' ? 2 : 0) }
  return Object.keys(SPEC.covers[app.look].sets).sort((a, b) => off(a) - off(b))[0]
}
const freeLook = () => SPEC.covers.mechanical?.poseable ? 'mechanical' : 'bare'
/** Says which shape is on screen instead of the pose that was asked for, with one way to see that pose. */
function tellShape(asked, home, q) {
  const name = N.looks[app.look].name, free = freeLook(), known = asked in SPEC.skeleton.poses, on = `${free === 'bare' ? 'the mechanism' : N.looks[free].name}`
  const text = `Shown in ${poseLabel(home)}. ${name} has not been shaped for ${known ? poseLabel(asked) : 'your own pose'}.`
  $('shown').replaceChildren(make('span', { textContent: text }), make('button', { textContent: `See ${known ? poseLabel(asked) : 'it'} on ${on}`, onclick: async () => {
    await chooseLook(free)
    if (known) await choosePose(asked); else await setPose(q)
  } }))
  $('shown').hidden = false
}

async function choosePose(name) {
  if (app.busy || (app.pose === name && !app.replay) || !knows(name)) return
  if (app.replay) exitReplay(false)
  app.busy = true
  try {
    if (!canPose()) await hand.load(SPEC.covers[app.look].sets[name])
    const faded = setPose(name, workingMount ? 0 : 420)
    $('shown').hidden = true
    if (app.panel !== 'joint' && (nailFrames() ? !isNail(app.view) || !app.turned : app.view !== 'nails')) app.turned ? reframe() : goView(app.view, 600)
    await faded
  } finally { app.busy = false }
}

// These shortcuts share the same validated pose and path tables as every other preset.
const chooseRoundOk = () => workingMount && choosePose('round_ok')
const enterRoundOkPath = start => workingMount && enterReplay(start, 'round_ok', 'slim')

/** Lead with hero or open when genuinely supported by the active look and wires. */
const homePose = () => {
  const prefs = [...(N.start_poses || (N.start_pose ? [N.start_pose] : [])), 'hero', 'open']
  for (const p of prefs) {
    if (!(p in SPEC.skeleton.poses) || !knows(p)) continue
    if (app.look === 'bare' && !SPEC.wires[p] && hand.parts.some(x => x.w?.length)) continue
    return p
  }
  return 'neutral'
}

/** A preset is a separate target. Only a registered route can move between poses. */
function setPose(name, ms = 420) {
  if (workingMount) {
    if (typeof name === 'string' && !Object.hasOwn(SPEC.skeleton.poses, name)) return false
    if (typeof name !== 'string' && (!name || typeof name !== 'object' || Object.keys(name).length !== joints.length
      || joints.some(j => !Object.hasOwn(name, j.name) || !Number.isFinite(name[j.name])
        || name[j.name] < j.limits[0] || name[j.name] > j.limits[1]))) return false
    if (app.replay) exitReplay(false)
    ms = 0
  }
  if (ms) stage.dissolve(ms)
  Object.assign(hand.q, typeof name === 'string' ? wholePose(name) : name)
  moved(typeof name === 'string' ? name : 'custom')
  settleShadows()
  return tween('pose', ms, () => {})
}
function moved(pose) {
  const same = app.pose === pose
  app.pose = pose
  if (workingMount) $('name').textContent = poseLabel(pose)
  hand.place()
  if (hand.checkWires(pose) || (!same && !canPose())) refresh()
  syncPose()
}

/** Same rule as motion_warnings() in handcad/skeleton.py. */
function converging() {
  const names = ['index', 'middle', 'ring', 'little']
  return names.slice(1).map((d, i) => [names[i], d, hand.q[names[i] + '_spread'] - hand.q[d + '_spread']]).filter(p => p[2] > N.stack.converge_deg + 1e-6)
}

// B1–S3 against the 416 thumb MCP assembly, from the measured CAD samples.
// Each row fixes MCP at a half degree. Columns start at −15° CMC with
// half-degree steps. y/3/4 name the nearest part at nominal jacket contact.
// ! includes the mesh, cable, and chord allowances plus the design margin.
// The additional per-row witness is an exact 1/256° contact-side sample.
// No rounding, extrapolation, inferred clearance, or extra motion authority.
const thumbWireRows = [
  '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '333yyyyyyyyyyy!',
  '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '333yyyyyyyyyyy!',
  '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '333yyyyyyyyyyy!',
  '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '333yyyyyyyyyyy!',
  '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '333yyyyyyyyyyy!', '33yyyyyyyyyyyy!',
  '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!',
  '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!',
  '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!', '33yyyyyyyyyyyy!',
  '3yyyyyyyyyyyyy!', '3yyyyyyyyyyyyy!', '3yyyyyyyyyyyyy!', '3yyyyyyyyyyyyy!',
  '3yyyyyyyyyyyyy!', '3yyyyyyyyyyyyy!', '3yyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!',
  'yyyyyyyyyyyyyy!', 'yyyyyyyyyyyyyy!', '4yyyyyyyyyyyyy!', '4yyyyyyyyyyyyy!',
  '4yyyyyyyyyyyyy!', '4yyyyyyyyyyyyy!', '4yyyyyyyyyyyyy!', '4yyyyyyyyyyyyy!',
  '4yyyyyyyyyyyyy!', '4yyyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!',
  '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!',
  '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!',
  '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '444yyyyyyyyyyy!',
  '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '444yyyyyyyyyyy!',
  '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '444yyyyyyyyyyy!',
  '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '444yyyyyyyyyyy!',
  '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '444yyyyyyyyyyy!', '44yyyyyyyyyyyy!',
  '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!', '44yyyyyyyyyyyy!',
  '44yyyyyyyyyyyy!!', '44yyyyyyyyyyyyy!!!!', '44yyyyyyyyyyyyyyyyyy!!!!', '44yyyyyyyyyyyyyyyyyyyyyy!!!!',
  '44yyyyyyyyyyyyyyyyyyyyyyyyyy!!!!', '44yyyyyyyyyyyyyyyyyyyyyyyyyyyyyyy!!!!', '44yyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyy!!!!'
]
const thumbWireEdges = [
  -2121, -2121, -2123, -2123, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2124, -2123,
  -2121, -2121, -2121, -2123, -2123, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2124,
  -2123, -2121, -2121, -2121, -2123, -2123, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124,
  -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124,
  -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123,
  -2124, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2123, -2122, -2121, -2121, -2122,
  -2123, -2124, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2123, -2122, -2121, -2121,
  -2122, -2123, -2124, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2123, -2122, -2121,
  -2121, -2122, -2123, -2124, -2124, -2124, -2123, -2122, -2121, -2121, -2122, -2123, -2124, -2124, -2123, -2122,
  -2121, -1921, -1379, -835, -285, 271, 807
]
function thumbWireRisk(q) {
  const m = 2 * q.thumb_mcp, c = 2 * q.thumb_cmc
  if (!Number.isInteger(m) || m < 0 || m >= thumbWireRows.length) return '?'
  if (Number.isInteger(c) && c >= -30 && c <= 130) return thumbWireRows[m][c + 30] || ''
  return q.thumb_cmc * 256 === thumbWireEdges[m] ? 'y' : '?'
}

// Keep this visible above the scrollable Pose panel, including on a phone.
// Any independent drive and broad-screen warnings remain in the panel.
function syncThumbWarning() {
  const code = !app.replay && app.pose === 'custom' ? thumbWireRisk(hand.q) : ''
  let notice = $('thumb-wire')
  if (!notice && !code) return
  if (!notice) {
    notice = make('p', { id: 'thumb-wire', role: 'status', 'aria-atomic': 'true' })
    notice.style.cssText = 'color:var(--amber);font-size:clamp(12px,3.4vw,15px);font-weight:600;line-height:1.3'
    $('title').append(notice)
  }
  if (notice.dataset.risk === code) return
  const message = { y: 'Thumb wire may hit yoke', 3: 'Thumb wire may hit screw 3', 4: 'Thumb wire may hit screw 4',
    '!': 'Thumb wire near joint', '?': 'Thumb wire can snag' }
  notice.dataset.risk = code
  notice.textContent = code ? message[code] + ' · Use Staged moves' : ''
  notice.hidden = !code
  $('line').hidden = !!code
}

function syncPose() {
  syncThumbWarning()
  if (app.panel !== 'pose') return
  for (const row of body.querySelectorAll('[data-joint]')) {
    const value = hand.q[row.dataset.joint], input = row.querySelector('input')
    if (document.activeElement !== input || tweens.has('pose')) input.value = value
    input.setAttribute('aria-valuetext', `${Math.round(value)} degrees`)
    row.querySelector('output').textContent = `${Math.round(value)}°`
    fill(input)
  }
  for (const b of body.querySelectorAll('[data-pose]')) b.setAttribute('aria-pressed', !app.replay && b.dataset.pose === app.pose)
  if ($('pose-check')) $('pose-check').textContent = app.replay ? '' : poseCheck()
  const out = $('gap')
  if (!out) return
  const lost = hand.missingWires()
  $('wires').textContent = lost ? `${lost === 1 ? 'One wire run is' : lost + ' wire runs are'} hidden. Wires are drawn for the ${Object.keys(SPEC.wires).length ? 'poses they were shaped in' : 'flat hand'}, and a bent shape would be a guess.` : ''
  const g = nearestGap(), near = g.mm < N.stack.near_mm, turning = R ? [] : converging(), broken = conflicts(hand.q)
  const marked = new Set(broken.flatMap(c => c.joints))
  for (const row of body.querySelectorAll('[data-joint]')) row.classList.toggle('off', marked.has(row.dataset.joint))
  for (const b of body.querySelectorAll('[data-digit]')) b.classList.toggle('off', [...marked].some(j => j.startsWith(b.dataset.digit)))
  const fit = broken.length ? fitted(hand.q) : null
  $('fit').hidden = !fit || !!$('thumb-wire')?.dataset.risk
  out.textContent = g.mm > 9.95 ? 'over 10 mm' : g.mm < .005 ? R ? 'not certain' : 'overlap' : `${g.mm.toFixed(2)} mm`
  $('gap-where').textContent = `${jointTitle(g.a)} and ${jointTitle(g.b).toLowerCase()}`
  out.closest('dl').classList.toggle('alert', near)
  const cause = turning.map(([a, b]) => `${DIGIT[a]} turns toward ${DIGIT[b].toLowerCase()}`).join(', ')
  const text = broken.length ? [...broken.slice(0, 2).map(explain), broken.length > 2 && `${broken.length - 2} more like this.`,
    !fit && 'No nearby pose is free of these warnings. Straighten a finger or the thumb.'].filter(Boolean).join(' ') : [cause && cause + '.', g.mm < .005 ? 'These drives occupy the same space in this pose.'
    : near ? `That is under the ${N.stack.near_mm} mm the design aims to keep between moving parts.`
    : cause ? 'The gap between them closes quickly.' : [N.poses[app.pose]?.[1], padNote(app.pose)].filter(Boolean).join(' ')].filter(Boolean).join(' ')
  if ($('clash').textContent !== text) $('clash').textContent = text
  $('clash').classList.toggle('alert', near || turning.length > 0 || broken.length > 0)
}
const nearestGap = () => R ? nearestDrives(hand.q) : hand.nearestStacks()
const degrees = x => `${+x.toFixed(1)}°`
function explain(c) {
  if (c.kind === 'thumb') return 'Thumb base bend must stay at least 5° while thumb opposition is between 20° and 70°.'
  if (c.kind === 'bend') return `${DIGIT[c.digit]} finger folds too close to its own base${plateOn() ? ' for the Plate cover' : ''}. At this knuckle bend the screen stops its middle and end joints at about ${Math.round(c.fold[0])}° and ${Math.round(c.fold[1])}°.`
  if (c.kind === 'side') return `${DIGIT[c.a]} and ${DIGIT[c.b].toLowerCase()} fingers may be too close. The outline check cannot confirm the ${R.min_gap} mm side gap this design asks for.`
  return `The drives at ${jointTitle(c.a).toLowerCase()} and ${jointTitle(c.b).toLowerCase()} come under the ${R.margin} mm this design keeps.`
}

// ---- Verified staged motion replay

const MOTION_POSES = workingMount
  ? [...new Set(M.paths.flatMap(p => [p.start, p.end].map(name => name.replace(/\+fan$/, ''))))]
  : ['open', 'hero', 'rest', 'personal', 'pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little', 'fist', 'neutral', 'spread']
const MOTION_QUICK = workingMount ? [
  ['open', 'round_ok'], ['open', 'neutral'], ['neutral', 'round_ok'], ['open', 'pinch_index'],
  ['open', 'pinch_middle'], ['open', 'pinch_ring'], ['open', 'pinch_little'], ['open', 'fist'],
  ['neutral', 'fist'], ['rest', 'round_ok'], ['personal', 'round_ok']
] : [
  ['open', 'pinch_index'], ['open', 'pinch_middle'], ['open', 'pinch_ring'], ['open', 'pinch_little'],
  ['open', 'fist'], ['rest', 'pinch_index'], ['rest', 'pinch_little'], ['rest', 'fist'], ['open', 'hero'],
]
function poseLabel(name) {
  if (!name) return ''
  if (name === 'round_ok') return 'Round OK'
  if (name === 'ready_ok') return 'Thumb in position'
  if (/^(via_)?fold(\+fan)?$/.test(name)) return 'Fingers folded'
  const fan = name.endsWith('+fan')
  const base = name.replace(/\+fan$/, '').replace(/^contact_/, 'pinch_')
  let label = N.poses[base]?.[0]
  if (!label) {
    if (base.startsWith('pregrasp_') && base.endsWith('_near')) label = DIGIT[base.slice(9,-5)] + ' approach'
    else if (base.startsWith('pregrasp_')) label = `${DIGIT[base.slice(9)] || base.slice(9)} pregrasp`
    else if (/^via\d+$/.test(base)) label = `Via ${base.slice(3)}`
    else label = base[0].toUpperCase() + base.slice(1).replaceAll('_', ' ')
  }
  return fan ? `${label}, personal spread` : label
}

function enterReplay(start = app.motion.start, end = app.motion.end, fan = app.motion.fan) {
  app.motion = { start, end, fan }
  if (!app.replay) leaveAlone()
  const path = motionPath(start, end, fan)
  if (!playable(path)) {
    // Never leave an earlier move on screen under the new names.
    if (app.replay) exitReplay(true); else syncMotion()
    return null
  }
  const saved = app.replay?.saved || { look: app.look, pose: app.pose, q: { ...hand.q }, layers: app.layers }
  if (app.layers) setLayers(0)
  app.replay = { path, s: 0, playing: false, fan, start, end, saved, sample: null }
  stage.glow(1)
  // One distance that holds the whole move, so no finger leaves the picture half way.
  const reach = new THREE.Box3()
  for (const w of path.waypoints) {
    if (!setReplayProgress(w.s)) return null
    refresh(); reach.union(handBox())
  }
  setReplayProgress(0)
  refresh()
  reframe(reach)
  say(`Staged move, ${poseLabel(path.start)} to ${poseLabel(path.end)}. ${moveCheck(path)}. ${$('replay-badge').textContent}.`)
  return app.replay
}

/** Returns false, and leaves the move, if a wire has no solved shape there. */
function setReplayProgress(s, fromTick = false) {
  if (!app.replay) return false
  if (workingMount && (!playable(app.replay.path) || !Number.isFinite(s) || s < 0 || s > 1
    || app.replay.path.start !== motionTag(app.motion.start, app.motion.fan)
    || app.replay.path.end !== motionTag(app.motion.end, app.motion.fan)
    || app.replay.path.fan !== app.motion.fan)) {
    exitReplay(true)
    say('Playback stopped. The selected path or time does not match its checked data.')
    return false
  }
  const sample = sampleMotion(app.replay.path, s)
  app.replay.s = sample.s
  app.replay.sample = sample
  if (workingMount) $('name').textContent = sample.s === 0 ? poseLabel(app.replay.start)
    : sample.s === 1 ? poseLabel(app.replay.end) : 'Staged move'
  Object.assign(hand.q, sample.q)
  hand.place()
  if (!hand.wireRig?.allValid) {
    stopped.add(routeKey(app.replay.path))
    exitReplay(true)
    say('Stopped. A wire has no checked shape there.')
    return false
  }
  if (hand.checkWires('custom')) refresh()
  if (!fromTick || sample.s <= 0 || sample.s >= 1) settleShadows()
  syncMotion()
  syncPose()
  return true
}

function toggleReplayPlay() {
  if (!app.replay && !enterReplay()) return
  if (app.replay.s >= 1 - 1e-6 && !setReplayProgress(0)) return
  app.replay.playing = !app.replay.playing
  syncMotion()
}

function reverseReplay() {
  const { start, end, fan } = app.motion
  app.motion = { start: end, end: start, fan }
  if (app.replay) {
    const rev = motionPath(app.motion.start, app.motion.end, fan)
    if (playable(rev)) {
      app.replay.path = rev
      app.replay.start = app.motion.start
      app.replay.end = app.motion.end
      setReplayProgress(1 - app.replay.s)
      return
    }
    if (workingMount) return exitReplay(true)
  }
  syncMotion()
}

function stepReplay(delta) {
  if (!app.replay && !enterReplay()) return
  app.replay.playing = false
  const wps = app.replay.path.waypoints, cur = app.replay.s
  let target = cur
  if (delta > 0) target = (wps.find(w => w.s > cur + 1e-4) || wps.at(-1)).s
  else target = ([...wps].reverse().find(w => w.s < cur - 1e-4) || wps[0]).s
  setReplayProgress(target)
}

function exitReplay(restore = true) {
  if (!app.replay) return
  const { saved } = app.replay
  app.replay = null
  if (restore) {
    app.look = saved.look
    app.layers = hand.state.layers = saved.layers
    $('layer').value = Math.round(saved.layers * 100)
    fill($('layer'))
    app.pose = saved.pose
    Object.assign(hand.q, saved.pose in SPEC.skeleton.poses ? wholePose(saved.pose) : saved.q)
    hand.checkWires(app.pose)
    hand.place()
    stage.glow(app.look === 'bare' ? 1 : 0)
    describe()
    refresh()
    reframe()
    say(`Restored ${poseLabel(app.pose)}.`)
  } else {
    hand.checkWires(app.pose)
    refresh()
  }
  syncMotion()
  syncPose()
}

function tickReplay(gap) {
  if (!app.replay?.playing) return false
  const next = app.replay.s + gap / 4500
  if (next >= 1) {
    app.replay.playing = false
    setReplayProgress(1, false)
    return false
  }
  setReplayProgress(next, true)
  return true
}

/** A listed move counts only while every wire on screen has its solved shape. */
const moveCheck = path => refused(path) ? REFUSAL[path.guard.cause] || CHECK.none
  : playable(path) && (!app.replay || hand.wireRig.allValid) ? CHECK.path : CHECK.none
const mm = x => `${x.toFixed(2)}\u00a0mm`
/** Part names from the audit, in the words this page uses. */
const auditName = name => {
  const joint = joints.find(j => `_${name}_`.includes(`_${j.name}_`)), tip = /_(cup|pad)$/.test(name)
  const kind = [[/_cup$/, 'tip cover'], [/_pad$/, 'pad'], [/^plate_/, 'cover'], [/^loom_/, 'wires'], [/^drive_/, 'drive']].find(([r]) => r.test(name))?.[1] || 'part'
  return `${!joint ? 'palm' : tip ? joint.digit : jointTitle(joint.name).toLowerCase().replace(',', '')} ${kind}`
}
/** How near the thumb pad and one tip cover come in the audit, or nothing. */
function padNote(pose) {
  const finger = pose.replace(/^pinch_/, ''), gap = finger !== pose && M?.paths.find(p => p.fan === 'slim' && guarded(p) && p.guard.pads?.[finger])?.guard.pads[finger]
  return gap ? `With Plate fitted, the pad and tip cover are drawn ${mm(gap)} apart. No touch or grip is shown.` : ''
}
/** What a clear result still leaves open, and how near the soft pads come. */
function moveNote(path) {
  if (moveCheck(path) !== CHECK.path) return ''
  if (path.start === 'round_ok' || path.end === 'round_ok')
    return 'The thumb holds its angle as the fingers finish closing. The model leaves 0.165 mm between the pads at Round OK. Cable fit is under review.'
  const pads = Object.entries(path.guard.pads || {}).map(([f, gap]) => `${DIGIT[f].toLowerCase()} ${path.end === 'round_ok' ? `${gap.toFixed(3)}\u00a0mm` : mm(gap)}`)
  return `Audited with Plate fitted. Wire gaps are sampled, not proven in between.${pads.length
    ? ` Thumb pad to tip cover, closest: ${pads.join(', ')}. No touch or grip is shown.` : ''}`
}
/** Why a listed move does not play, and the other finger spread if that one passed. */
/** No current result for these exact parts and this exact route, so nothing moves. */
const uncheckedNote = path => `${path.newer ? 'This route is newer than the last clearance audit.' : guarded(path) ? 'A wire on screen has no checked shape for this move.' : 'This move has no clearance result for these exact parts.'} It does not play until it is checked.`
function refusalNote(path) {
  const { gap, cause } = path.guard, other = app.motion.fan === 'slim' ? 'personal' : 'slim'
  // With no clear move on the list, the parts have changed since. The refusal still stands.
  const why = gap ? `${M.paths.some(guarded) ? 'The' : 'In the last audit, on earlier parts, the'} ${auditName(gap.pair[0])} and ${auditName(gap.pair[1])} come to ${mm(gap.mm)}, under the ${mm(gap.target)} target.${cause === 'below_target' && gap.apart ? ' They do not touch in the model.' : ''}` : 'The last audit refused this move.'
  return `${why} It does not play here.${guarded(motionPath(app.motion.start, app.motion.end, other)) ? ` The ${other === 'personal' ? 'Personal' : 'Slim'} finger spread passes.` : ''}`
}
const poseCheck = () => app.pose === 'round_ok' && workingMount
  ? 'Visual only · thumb pitch exceeds the pad limit'
  : R && canPose() && !conflicts(hand.q).length ? CHECK.screen : CHECK.none

function syncMotion() {
  if (app.panel !== 'pose' || !M) return
  const box = $('motion-box')
  if (!box) return
  const { start, end, fan } = app.motion
  const path = app.replay?.path || motionPath(start, end, fan), no = refused(path)
  const fromSel = $('motion-from'), toSel = $('motion-to')
  if (fromSel && fromSel.value !== start) fromSel.value = start
  if (toSel && toSel.value !== end) toSel.value = end
  for (const b of box.querySelectorAll('[data-fan]')) b.setAttribute('aria-pressed', b.dataset.fan === fan)
  for (const b of box.querySelectorAll('[data-route]')) b.setAttribute('aria-pressed', b.dataset.route === `${start}>${end}`)
  const play = $('motion-play'), scrub = $('motion-scrub'), prev = $('motion-prev'), next = $('motion-next'), rev = $('motion-rev'), exit = $('motion-exit')
  const routeEl = $('motion-route'), stageEl = $('motion-stage'), unsupported = $('motion-unsupported')
  const ok = playable(path)
  play.disabled = scrub.disabled = prev.disabled = next.disabled = !ok
  rev.disabled = !path
  exit.hidden = !app.replay
  $('motion-check').textContent = path ? moveCheck(path) : ''
  $('motion-check').classList.toggle('no', no)
  $('motion-note').textContent = ok ? moveNote(path) : ''
  if (!ok) {
    play.textContent = 'Play'
    scrub.value = 0
    fill(scrub)
    routeEl.textContent = `${poseLabel(start)} to ${poseLabel(end)}`
    stageEl.textContent = ''
    unsupported.hidden = false
    const df = M.summary?.direct_fail, tot = M.summary?.direct_total || M.summary?.total || M.paths.length
    unsupported.textContent = no ? refusalNote(path) : path ? uncheckedNote(path) : start === end
      ? 'Choose two different poses.'
      : `No staged path from ${poseLabel(start)} to ${poseLabel(end)}${fan === 'personal' ? ' with the personal spread' : ''}. ${df == null ? 'Only' : `${df} of ${tot} direct moves failed a sampled check, so only`} published staged moves play.`
    return
  }
  unsupported.hidden = true
  const s = app.replay ? app.replay.s : 0
  const sample = app.replay?.sample || sampleMotion(path, s)
  const pct = Math.round(s * 100)
  play.textContent = app.replay?.playing ? 'Pause' : 'Play'
  play.setAttribute('aria-pressed', !!app.replay?.playing)
  scrub.value = (s * 100).toFixed(1)
  scrub.setAttribute('aria-valuetext', `${pct} percent, stage ${sample.stageIndex + 1} of ${sample.stageCount}, ${poseLabel(sample.fromStage)} to ${poseLabel(sample.toStage)}`)
  fill(scrub)
  routeEl.textContent = `${poseLabel(path.start)} to ${poseLabel(path.end)}`
  stageEl.textContent = app.replay
    ? `Stage ${sample.stageIndex + 1} of ${sample.stageCount}, ${poseLabel(sample.fromStage)} to ${poseLabel(sample.toStage)}`
    : `${sample.stageCount} stage${sample.stageCount === 1 ? '' : 's'}`
}

function motionSection() {
  const box = make('div', { id: 'motion-box', className: 'motion-box' })
  const opts = () => MOTION_POSES.filter(p => workingMount || p in SPEC.skeleton.poses).map(p => make('option', { value: p, textContent: poseLabel(p) }))
  const chooser = (id, label, end) => make('label', {}, label, make('select', { id, onchange: e => {
    app.motion[end] = e.target.value
    if (app.replay) enterReplay(app.motion.start, app.motion.end, app.motion.fan); else syncMotion()
  } }, ...opts()))
  const swap = make('button', { id: 'motion-rev', className: 'motion-swap', title: 'Reverse', 'aria-label': 'Reverse direction', onclick: reverseReplay })
  swap.innerHTML = '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M2.5 5.5h10m-3-3 3 3m1 5h-10m3-3-3 3 3 3"/></svg>'
  const selects = make('div', { className: 'motion-selects' }, chooser('motion-from', 'From', 'start'), swap, chooser('motion-to', 'To', 'end'))
  const play = make('button', { id: 'motion-play', className: 'motion-btn', textContent: 'Play', onclick: toggleReplayPlay })
  const prev = make('button', { id: 'motion-prev', className: 'motion-btn ghost', 'aria-label': 'Previous stage', title: 'Previous stage', textContent: 'Back', onclick: () => stepReplay(-1) })
  const next = make('button', { id: 'motion-next', className: 'motion-btn ghost', 'aria-label': 'Next stage', title: 'Next stage', textContent: 'Next', onclick: () => stepReplay(1) })
  const scrub = make('input', {
    id: 'motion-scrub', type: 'range', min: 0, max: 100, step: .5, value: 0, 'aria-label': 'Motion path position',
    oninput: e => {
      if (!app.replay && !enterReplay()) return
      app.replay.playing = false
      setReplayProgress(+e.target.value / 100)
    },
    onchange: () => { if (app.replay) settleShadows() },
  })
  // Pairs people ask for first, one line per starting pose.
  const quick = make('div', { className: 'routes' })
  for (const start of new Set(MOTION_QUICK.map(r => r[0]))) {
    const row = make('div', { className: 'pick', role: 'group', 'aria-label': `From ${poseLabel(start).toLowerCase()}` }, make('span', { textContent: `From ${poseLabel(start).toLowerCase()}` }))
    for (const [a, b] of MOTION_QUICK) {
      if (a !== start || !motionPath(a, b, 'slim')) continue
      row.append(make('button', { textContent: poseLabel(b), 'data-route': `${a}>${b}`, onclick: () => enterReplay(a, b, app.motion.fan) }))
    }
    if (row.children.length > 1) quick.append(row)
  }
  const fans = make('div', { className: 'pick', role: 'group', 'aria-label': 'Finger spread' }, make('span', { textContent: 'Finger spread' }))
  for (const [fan, label] of [['slim', 'Slim'], ['personal', 'Personal']]) fans.append(make('button', { textContent: label, 'data-fan': fan, onclick: () => {
    app.motion.fan = fan
    if (app.replay) enterReplay(app.motion.start, app.motion.end, fan); else syncMotion()
  } }))
  if (!workingMount || M.paths.some(p => p.fan === 'personal')) quick.append(fans)
  box.append(make('h3', { textContent: 'Staged moves' }), selects,
    make('div', { className: 'motion-bar' }, play, scrub, prev, next),
    make('p', { className: 'motion-meta' }, make('strong', { id: 'motion-route' })),
    make('p', { id: 'motion-check', className: 'check', role: 'status' }),
    make('p', { id: 'motion-note', className: 'minor' }),
    make('p', { id: 'motion-stage', className: 'motion-stage', role: 'status' }),
    make('p', { id: 'motion-unsupported', className: 'alert', role: 'status', hidden: true }),
    make('button', { id: 'motion-exit', className: 'act motion-exit', hidden: true, textContent: 'Leave motion', onclick: () => exitReplay(true) }),
    quick,
    make('p', { className: 'minor', textContent: '44 native paths and 12 display paths. Round OK holds the thumb still on its final approach. Ten of the 44 direct moves failed a separate check. Only staged paths play. Speed is for viewing only.' }))
  return box
}
const rankOf = name => (Object.keys(N.poses).indexOf(name) + 99) % 99
/** Two names for the same angles need only one button. */
const presetNames = () => Object.keys(SPEC.skeleton.poses).sort((a, b) => rankOf(a) - rankOf(b)).filter(name => !Object.keys(SPEC.skeleton.poses)
  .some(o => o.length > name.length && o.startsWith(name + '_') && joints.every(j => wholePose(o)[j.name] === wholePose(name)[j.name])))

function posePanel() {
  title('Pose')
  const presets = make('div', { className: 'pick', role: 'group', 'aria-label': 'Presets' })
  for (const name of presetNames()) presets.append(make('button', { textContent: N.poses[name]?.[0] || name[0].toUpperCase() + name.slice(1).replaceAll('_', ' '), 'data-pose': name, onclick: () => choosePose(name) }))
  if (!canPose()) {
    const name = N.looks[app.look].name, sets = Object.keys(SPEC.covers[app.look].sets)
    const shaped = [...presets.children].filter(b => sets.includes(b.dataset.pose)), rest = [...presets.children].filter(b => !shaped.includes(b)), free = freeLook()
    for (const b of rest) { b.disabled = true; b.setAttribute('aria-describedby', 'shapes') }
    presets.replaceChildren(...shaped, ...rest)
    body.append(presets, make('p', { className: 'check', role: 'status' }, make('span', { textContent: 'This pose ' }), make('b', { id: 'pose-check' })))
    body.append(make('p', { id: 'shapes', style: 'margin-top:10px', textContent: rest.length
      ? `${name} is one soft skin. It has not been shaped for the grey poses, so they are not shown on it.`
      : `${name} is one soft skin, shaped for each of these poses and nothing in between.` }),
    make('button', { className: 'act', textContent: `Move every joint on ${free === 'bare' ? 'the mechanism' : N.looks[free].name}`, onclick: () => chooseLook(free).then(() => openPanel('pose')) }))
    if (M?.paths.length) body.append(motionSection())
    syncMotion()
    syncPose()
    return
  }
  const digits = make('div', { className: 'pick', role: 'group', 'aria-label': 'Finger' }), sliders = make('div')
  const show = digit => {
    app.digit = digit
    for (const b of digits.children) b.setAttribute('aria-pressed', b.dataset.digit === digit)
    sliders.replaceChildren(...joints.filter(j => j.digit === digit).map(j => {
      const id = 'q-' + j.name
      const input = make('input', { type: 'range', id, min: j.limits[0], max: j.limits[1], step: 1, value: hand.q[j.name] })
      const mark = on => hand.tint('hover', on ? hand.parts.filter(p => p.g === 'drive' && p.s[0]?.[0] === j.name) : [])
      input.oninput = () => { if (app.replay) exitReplay(false); hand.q[j.name] = +input.value; moved('custom') }
      input.onfocus = input.onpointerenter = () => mark(true)
      input.onblur = input.onpointerleave = () => mark(false)
      input.onchange = settleShadows
      return make('div', { className: 'joint', 'data-joint': j.name }, make('label', { htmlFor: id, textContent: motionOf(j.name).label }), make('output', { htmlFor: id }), input)
    }))
    syncPose()
  }
  for (const d of HAND_ORDER) digits.append(make('button', { textContent: DIGIT[d], 'data-digit': d, onclick: () => show(d) }))
  body.append(presets, make('p', { className: 'check', role: 'status' }, make('span', { textContent: 'This pose ' }), make('b', { id: 'pose-check' })), ...(M?.paths.length ? [motionSection()] : []), make('h3', { textContent: 'Twenty joints, one at a time' }), digits, sliders,
    make('dl', { className: 'gap' }, make('dt', { textContent: 'Closest drives' }), make('dd', {}, make('output', { id: 'gap' }), make('small', { id: 'gap-where' }))),
    make('p', { id: 'clash', role: 'status' }),
    make('button', { id: 'fit', className: 'act', hidden: true, textContent: 'Go to a nearby pose without these warnings', onclick: () => { const q = fitted(hand.q); if (q) setPose(q) } }),
    make('p', { id: 'wires', className: 'minor' }),
    make('p', { className: 'minor', textContent: `Presets switch instantly. Only the listed staged routes have a motion check. ${R ? 'The broad screen covers joint limits, finger outlines and drive boxes. It misses thumb links, the palm, wires, covers and the way to a pose.' : 'The gap ignores arms, bones, wiring and covers.'}` }))
  syncMotion()
  show(app.digit)
}

// ---- One joint, opened

const STACK_LABEL = { ear_screw: 'Seat screws', seat: 'Fixed seat', stator: 'Drive', adapter: 'Adapter', arm: 'Moving arm', rotor_screw: 'Output screws' }
let tags = []
function setTags(joint) {
  tags = []
  $('labels').replaceChildren()
  if (!joint) return
  const order = ['ear_screw', 'seat', 'stator', 'adapter', 'arm', 'rotor_screw']
  for (const role of order) {
    const group = hand.parts.filter(p => p.s.some(s => s[0] === joint && s[1] === role))
    if (!group.length || (Math.max(...group[0].d) >= 75)) continue
    const el = make('div', { className: 'tag' }, make('span', { textContent: STACK_LABEL[role] }))
    $('labels').append(el)
    tags.push({ el, role, group })
  }
}
function placeTags() {
  if (!tags.length) return
  const [w, h] = stage.size, p = new Vector3(), a = hand.axisOf(app.joint), o = hand.originOf(app.joint).clone()
  const X = { ear_screw: -2.4, seat: -.5, stator: 0, adapter: 10.3, arm: 11.9, rotor_screw: 13 }
  const placed = tags.map(t => {
    const along = X[t.role] + STACK[t.role] * hand.state.openness
    p.copy(o).addScaledVector(a, along).project(stage.camera)
    return { t, x: (p.x + 1) * w / 2, y: (1 - p.y) * h / 2 }
  }).sort((m, n) => m.x - n.x)
  // Labels share two lines above whatever is standing highest.
  let top = 1e9
  const box = hand.bounds(p => p.mode === 'show')
  for (let i = 0; i < 8; i++) {
    p.set(i & 1 ? box.max.x : box.min.x, i & 2 ? box.max.y : box.min.y, i & 4 ? box.max.z : box.min.z).project(stage.camera)
    top = Math.min(top, (1 - p.y) * h / 2)
  }
  top = Math.max(top, narrow() ? 132 : 176)
  placed.forEach(({ t, x, y }, i) => {
    t.el.style.transform = `translate(${x.toFixed(1)}px,${y.toFixed(1)}px)`
    t.el.style.setProperty('--rise', `${Math.max(12, y - top - 2 + (i % 2) * 24).toFixed(0)}px`)
    t.el.style.opacity = Math.max(0, hand.state.openness * 2 - 1)
  })
}

async function openJoint(name) {
  app.joint = hand.state.open = name
  app.digit = name.split('_')[0]
  refresh()
  setTags(name)
  hand.place()
  const a = hand.axisOf(name), perp = new Vector3(0, 0, 1)
  perp.addScaledVector(a, -perp.dot(a))
  if (perp.length() < .5) perp.set(-1, 0, 0).addScaledVector(a, a.x)
  const direction = perp.normalize().multiplyScalar(1.25).addScaledVector(a, .62).add(new Vector3(0, .42, 0)).normalize()
  const o = hand.originOf(name), box = new THREE.Box3()
  for (const x of [-46, 62]) box.expandByPoint(o.clone().addScaledVector(a, x))
  box.expandByVector(new Vector3(13, 17, 13))
  const from = hand.state.openness
  tween('open', 900, u => { hand.state.openness = from + (1 - from) * u; hand.place() })
  fly(direction, fit(box, direction, 1.02), 900)
}
function closeJoint() {
  if (!hand.state.open) return
  setTags(null)
  const from = hand.state.openness
  tween('open', 420, u => { hand.state.openness = from * (1 - u); hand.place() }).then(() => { if (app.panel !== 'joint') hand.state.open = null })
  app.joint = null
}

function jointPanel(name = app.joint || `${app.digit}_${app.digit === 'thumb' ? 'mcp' : 'pip'}`) {
  title('One joint, opened')
  const digits = make('div', { className: 'pick', role: 'group', 'aria-label': 'Finger' }), which = make('div', { className: 'pick', role: 'group', 'aria-label': 'Joint' })
  const facts = make('div'), digit = name.split('_')[0]
  for (const d of HAND_ORDER) digits.append(make('button', { textContent: DIGIT[d], 'aria-pressed': d === digit, onclick: () => reopen(joints.filter(j => j.digit === d)[joints.filter(j => j.digit === digit).findIndex(j => j.name === name)].name) }))
  for (const j of joints.filter(j => j.digit === digit)) which.append(make('button', { textContent: motionOf(j.name).label, 'aria-pressed': j.name === name, onclick: () => reopen(j.name) }))
  const reopen = n => { body.replaceChildren(); jointPanel(n) }
  const rows = Object.entries(STACK_LABEL).map(([role, label]) => {
    const found = hand.parts.filter(p => !p.cover && p.s.some(s => s[0] === name && s[1] === role))
    if (!found.length) return null
    const b = SPEC.bom[found[0].b], m = b.meta
    return [label, `${found.length > 1 ? found.length + ' × ' : ''}${b.sku || b.title}`, [b.sku ? null : b.material, m.thread && m.length_mm && `${m.thread}, ${m.length_mm} mm long`].filter(Boolean).join(', ')]
  })
  facts.append(make('dl', {}, ...pairs([['Range', `${jointByName[name].limits[0]}° to ${jointByName[name].limits[1]}°`, bendNote(name)], ...rows])),
    make('p', { className: 'minor', style: 'margin-top:14px', textContent: 'The output face is also the only bearing. Its load rating is unknown until a sample is tested.' }))
  body.append(digits, which, facts)
  openJoint(name)
}

function bendNote(name) {
  const [digit, joint] = name.split('_'), k = ['pip', 'dip'].indexOf(joint)
  if (k < 0 || !R?.fingers[digit]) return ''
  const full = Object.fromEntries(['mcp', 'pip', 'dip'].map(j => [`${digit}_${j}`, jointByName[`${digit}_${j}`].limits[1]])), fold = unfold(digit, full)
  return fold[name] < full[name] - .5 ? `about ${Math.round(fold[name])}° in a full curl` : ''
}

const current = p => p.y === 'mechanism' ? !p.x || p.x !== coverSet() : p.y === coverSet()
/** How many the current look uses. */
const countOf = b => b.quantity - (b.fewer?.[coverSet()] || 0)
const pairs = rows => rows.filter(r => r && r[1] !== undefined && r[1] !== null && r[1] !== '').flatMap(([k, v, small]) => [
  make('dt', { textContent: k }), make('dd', { className: 'num' }, String(v), small ? make('small', { textContent: small }) : null)])

// ---- Parts

function setFinish(mode) {
  app.finish = hand.setFinish(mode)
  for (const b of body.querySelectorAll('[data-finish]')) b.setAttribute('aria-pressed', b.dataset.finish === app.finish)
  if (app.panel === 'parts') {
    for (const btn of body.querySelectorAll('[data-bom]')) {
      const i = +btn.dataset.bom, b = SPEC.bom[i], sw = btn.querySelector('i')
      if (sw && hand.parts.some(p => p.b === i && p.ws)) sw.style.background = app.finish === 'white' ? WHITE_STRUCTURE_COLOR : b.color
    }
  }
  return app.finish
}

const SYSTEMS = { all: ['All', () => true], drive: ['Drives', b => ['drive', 'transmission'].includes(b.group)], structure: ['Structure', b => ['finger', 'thumb', 'palm'].includes(b.group)], wiring: ['Wiring', b => b.group === 'electronics'], cover: ['Cover', b => COVER_IDS.includes(b.group)] }
const MADE = { buy: 'bought', print: '3D printed', machine: 'machined', cast: 'cast', textile: 'sewn', reference: 'reference only' }
let system = 'all'
function partsPanel() {
  title('Parts')
  const list = make('ul', { className: 'list' }), filters = make('div', { className: 'pick', role: 'group', 'aria-label': 'System' })
  const finishBar = make('div', { className: 'pick', role: 'group', 'aria-label': 'Finish' },
    make('span', { textContent: 'Finish' }),
    ...[['white', 'White'], ['engineering', 'Engineering']].map(([mode, label]) =>
      make('button', { textContent: label, 'data-finish': mode, 'aria-pressed': app.finish === mode, onclick: () => { setFinish(mode); say(`${label} finish`) } })))
  const show = (key, act = true) => {
    system = key
    for (const b of filters.children) b.setAttribute('aria-pressed', b.dataset.system === key)
    const rows = SPEC.bom.map((b, i) => [b, i]).filter(([b]) => (b.layer === 'mechanism' || b.layer === app.look) && countOf(b) > 0 && SYSTEMS[key][1](b))
    list.replaceChildren(...rows.map(([b, i]) => {
      const swatch = make('i')
      swatch.style.background = app.finish === 'white' && hand.parts.some(p => p.b === i && p.ws) ? WHITE_STRUCTURE_COLOR : b.color
      const button = make('button', { 'data-bom': i, onclick: () => {
        const on = button.classList.contains('on')
        for (const o of list.querySelectorAll('.on')) o.classList.remove('on')
        if (on) return show(key)
        button.classList.add('on')
        isolate(hand.parts.filter(p => p.b === i && current(p)))
        say(`Showing ${b.title}`)
      } }, swatch, make('span', {}, make('b', { textContent: b.title }), make('small', { textContent: `${b.material}, ${MADE[b.process]}` })), make('span', { className: 'num', textContent: countOf(b) }))
      return make('li', {}, button)
    }))
    if (act) isolate(key === 'all' ? null : hand.parts.filter(p => current(p) && SYSTEMS[key][1](SPEC.bom[p.b])))
  }
  for (const [key, [label]] of Object.entries(SYSTEMS)) {
    if (key === 'cover' && app.look === 'bare') continue
    filters.append(make('button', { textContent: label, 'data-system': key, onclick: () => show(key) }))
  }
  const lost = hand.missingWires()
  body.append(...(app.look === 'bare' ? [finishBar] : []), filters, list, ...(lost ? [make('p', { className: 'minor', style: 'margin-top:14px', textContent: 'Some wire runs are hidden because their joints have moved. Go back to the flat pose to see them all.' })] : []))
  show(system === 'cover' && app.look === 'bare' ? 'all' : system)
}
function isolate(list) {
  if (list?.length) leaveAlone()
  app.isolate = list && list.length ? new Set(list) : null
  refresh()
}

function select(part, focusPanel = false) {
  app.picked = part
  hand.tint('pick', part ? [part] : [])
  if (part) openPanel('part', focusPanel)
}
function partPanel() {
  const p = app.picked, b = SPEC.bom[p.b], joint = p.s[0]?.[0], m = b.meta, count = countOf(b)
  title(b.title)
  const where = joint ? jointTitle(joint) : p.l === 'palm' ? 'Palm' : jointTitle(p.l)
  body.append(make('p', { textContent: where }), make('dl', {}, ...pairs([
    ['Material', b.material, m.finish],
    ['Made', MADE[b.process][0].toUpperCase() + MADE[b.process].slice(1)],
    ['Part', b.sku],
    ['Size', p.d.map(x => x.toFixed(x < 10 ? 1 : 0)).join(' × ') + ' mm'],
    ['Thread', m.thread && (m.length_mm ? `${m.thread}, ${m.length_mm} mm long` : m.thread)],
    ['Mass', m.mass_g && `${m.mass_g} g each`],
    ['In the hand', count === 1 ? 'One' : `${count} of this kind`],
  ])))
  if (m.uncertainty) body.append(make('h3', { textContent: 'Still open' }), make('p', { textContent: m.uncertainty }))
  if (count > 1) body.append(make('button', { className: 'act', textContent: `Show all ${count}`, onclick: () => { hand.tint('pick', []); isolate(hand.parts.filter(o => o.b === p.b && current(o))) } }))
  if (joint && !p.cover) body.append(make('button', { className: 'act', textContent: 'Open this joint', onclick: () => { app.joint = joint; openPanel('joint') } }))
}

// ---- Notes

function notesPanel() {
  title('What to know')
  const size = SPEC.covers[app.look]?.size || SPEC.size
  body.append(make('p', { textContent: N.disclaimer }))
  if (SPEC.draft) body.append(make('p', { className: 'alert', textContent: `Draft page. ${SPEC.problems.length} gaps in the source files.` }),
    make('details', {}, make('summary', { textContent: 'Gaps' }), make('pre', { textContent: SPEC.problems.join('\n') })))
  body.append(make('h3', { textContent: 'Open risks' }))
  const list = make('ul', { className: 'list risk' })
  for (const r of N.risks) list.append(make('li', {}, make('button', { onclick: () => showRisk(r) }, make('b', { textContent: r.title }), make('small', { textContent: r.body }))))
  const outline = size && size.hi.map((x, i) => Math.round(x - size.lo[i]))
  const packedCovers = COVER_IDS.filter(k => SPEC.covers[k]).map(k => N.looks[k].name).join(', ') || 'None'
  body.append(list, make('h3', { textContent: 'Measurements' }), make('dl', {}, ...pairs([
    ...N.facts,
    ['Covers packed', packedCovers, SPEC.draft ? 'Draft build — final covers pending' : 'All three covers included'],
    outline && ['Outline', `${outline[0]} × ${outline[1]} × ${outline[2]} mm`, 'flat pose, with wrist, from this model']])),
  make('details', {}, make('summary', { textContent: 'Licences' }), make('pre', { textContent: $('licenses').content.textContent })))
}
async function showRisk(r) {
  if (r.groups?.some(g => COVER_IDS.includes(g))) {
    isolate(null)
    if (!r.groups.includes(app.look)) {
      const next = r.groups.find(g => SPEC.covers[g])
      if (next) await chooseLook(next)
    }
  } else isolate(hand.parts.filter(p => !p.cover && (r.joints ? p.s.some(s => r.joints.includes(s[0])) && Math.max(...p.d) < 75 : r.groups.includes(p.g))))
  goView(r.view)
}

// ---- Panels

const title = text => { $('panel-title').textContent = text }
function leaveFocus() {
  closeJoint()
  app.isolate = null
  app.picked = null
  hand.tint('pick', [])
  hand.tint('hover', [])
}
const PANELS = { pose: posePanel, joint: jointPanel, parts: partsPanel, notes: notesPanel, part: partPanel }
function openPanel(name, focus = true) {
  if (name === 'joint') leaveAlone()
  const old = app.panel, keep = name === 'part' ? app.picked : null
  if (app.replay && name !== 'pose') exitReplay(true)
  if (old === 'joint' && name !== 'joint') closeJoint()
  if (name !== 'part') { app.picked = null; hand.tint('pick', []) }
  if (name !== 'part' || old !== 'parts') app.isolate = name === 'part' && old === 'part' ? app.isolate : null
  app.panel = name
  if (keep) app.picked = keep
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
  if (name !== 'joint') {
    refresh()
    if (old === 'joint') goView(app.view)
    else if (!old !== !name) narrow() || lens ? goView(app.view, 600) : slide()
  }
}
function slide() {
  const a = { ...frameShift }, b = targetShift()
  tween('shift', 450, u => { frameShift.x = a.x + (b.x - a.x) * u; frameShift.y = a.y + (b.y - a.y) * u; applyShift() })
}
function closePanel() {
  const opener = [...$('tabs').children].find(b => b.dataset.panel === app.panel)
  openPanel('')
  ;(opener || canvas).focus({ preventScroll: true })
}

// ---- Pointer and keys

function wirePointer() {
  let down = null, hoverAt = null, over = null
  const tip = $('tip')
  const clearHover = () => { hoverAt = null; if (over) { over = null; hand.tint('hover', []) } tip.hidden = true; canvas.classList.remove('over') }
  canvas.addEventListener('pointerdown', e => {
    down = e.isPrimary ? [e.clientX, e.clientY, performance.now()] : null
    $('hint').classList.add('gone')
    clearHover()
  })
  canvas.addEventListener('pointerup', e => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 6 || performance.now() - down[2] > 600) { down = null; return }
    down = null
    const part = hand.pick(e.clientX, e.clientY)
    if (part) select(part)
    else if (app.panel === 'part') openPanel('')
  })
  canvas.addEventListener('pointercancel', () => { down = null })
  canvas.addEventListener('pointermove', e => { if (e.pointerType === 'mouse' && !e.buttons) hoverAt = [e.clientX, e.clientY] })
  canvas.addEventListener('pointerleave', clearHover)
  canvas.addEventListener('dblclick', () => goView(app.view))
  stage.each(() => {
    if (!hoverAt || tweens.size) return false
    const [x, y] = hoverAt
    hoverAt = null
    const part = hand.pick(x, y)
    if (part !== over) {
      over = part
      hand.tint('hover', part && part !== app.picked ? [part] : [])
      tip.textContent = part ? SPEC.bom[part.b].title : ''
      canvas.classList.toggle('over', !!part)
    }
    tip.hidden = !part
    if (part) tip.style.transform = `translate(${Math.min(x + 14, innerWidth - tip.offsetWidth - 8)}px,${Math.max(8, y - 34)}px)`
    return false
  })
  stage.controls.addEventListener('start', () => {
    tweens.get('camera')?.done()
    app.turned = true
    for (const b of $('views').children) b.setAttribute('aria-pressed', false)
  })
}

function orbitBy(theta, phi, zoom = 1) {
  const { camera, controls } = stage, s = new THREE.Spherical().setFromVector3(camera.position.clone().sub(controls.target))
  s.theta += theta; s.phi += phi; s.radius = Math.min(controls.maxDistance, Math.max(controls.minDistance, s.radius * zoom))
  camera.position.setFromSpherical(s.makeSafe()).add(controls.target)
  stage.touch()
}
function wireKeys() {
  canvas.addEventListener('keydown', e => {
    const step = .09, act = {
      ArrowLeft: () => orbitBy(-step, 0), ArrowRight: () => orbitBy(step, 0), ArrowUp: () => orbitBy(0, -step), ArrowDown: () => orbitBy(0, step),
      '+': () => orbitBy(0, 0, .9), '=': () => orbitBy(0, 0, .9), '-': () => orbitBy(0, 0, 1.11), 0: () => goView('three'),
    }[e.key]
    if (act && !e.metaKey && !e.ctrlKey && !e.altKey) { act(); e.preventDefault() }
  })
  addEventListener('keydown', e => { if (e.key === 'Escape' && app.panel) closePanel() })
}

function wireControls() {
  for (const look of LOOKS) {
    const ready = look === 'bare' || SPEC.covers[look]
    $('looks').append(make('button', { textContent: N.looks[look].name, 'data-look': look, disabled: !ready, title: ready ? '' : 'Not exported yet', onclick: () => chooseLook(look) }))
  }
  $('outline').onclick = () => { app.outline = !app.outline; $('outline').setAttribute('aria-pressed', app.outline); stage.touch() }
  if (SPEC.section?.label) $('outline').textContent = SPEC.section.label
  if (SPEC.section?.title) $('outline').title = SPEC.section.title
  if (SPEC.section) $('section').firstElementChild.firstElementChild.setAttribute('d', sectionPath(sectionFor(SPEC.section.digit)))
  for (const d of ['all', 'thumb', 'index', 'middle', 'ring', 'little']) $('fingers').append(make('button', { textContent: DIGIT[d] || 'All', 'data-nail': d, onclick: () => showNail(d) }))
  for (const b of $('tabs').children) b.onclick = () => app.panel === b.dataset.panel ? closePanel() : openPanel(b.dataset.panel)
  for (const b of $('views').children) b.onclick = () => goView(b.dataset.view)
  $('close').onclick = closePanel
  $('status').onclick = () => openPanel('notes')
  $('status').textContent = workingMount ? 'Cable fit under review · No powered certification' : SPEC.draft ? `Draft. ${N.risks.length} open risks` : `Concept study, ${N.risks.length} open risks`
  $('peel').oninput = e => {
    const was = app.peel
    setReveal(e.target.value / 100)
    if ((was <= 0) !== (app.peel <= 0)) refresh()
  }
  $('layer').oninput = e => {
    if (app.panel === 'joint') openPanel('')
    const was = setLayers(e.target.value / 100)
    if (!was && app.layers) { const d = directionFrom([-62, 12]); hand.state.layers = 1; hand.place(); const goal = fit(handBox(), d); hand.state.layers = app.layers; hand.place(); fly(d, goal, 800) }
  }
  $('layer').onchange = () => { if (!app.layers) goView(app.view) }
  for (const s of [$('peel'), $('layer')]) fill(s)
  let timer
  addEventListener('resize', () => {
    applyShift()
    clearTimeout(timer)
    timer = setTimeout(() => app.panel === 'joint' && app.joint ? openJoint(app.joint) : goView(app.view, 0), 120)
  })
}

// ---- Start

async function start() {
  await verifyWorkingHand()
  const query = new URLSearchParams(location.hash.slice(1))
  let plain = query.get('draw') === 'plain' || !hasWebGL2()
  if (!plain) {
    try { stage = createStage(canvas) } catch { plain = true }
  }
  if (plain) stage = createSoftStage(canvas)
  document.body.dataset.draw = plain ? 'plain' : 'full'
  $('plain').hidden = !plain
  hand = createHand(stage)
  if (query.get('finish') === 'engineering') app.finish = hand.setFinish('engineering')
  stage.ground((SPEC.size?.lo[1] ?? -25) - .6)
  stage.each(runTweens)
  stage.each((now, gap) => tickReplay(gap))
  let shade = -1
  stage.each(() => {
    placeTags()
    placeSection()
    const near = stage.camera.position.distanceTo(stage.controls.target) / (app.reach || 1)
    const next = app.look === 'bare' || app.panel === 'joint' || lens ? 0 : isNail(app.view) && !app.turned ? 1 : Math.round(20 * Math.min(1, Math.max(0, (.92 - near) / .25))) / 20
    if (next !== shade) $('scrim').style.opacity = shade = next
    return false
  })
  if (SPEC.profile === 'slim') $('product').textContent = workingMount ? 'HAND20 · CAD study' : 'HAND20 Slim'
  wireControls(); wirePointer(); wireKeys()
  for (const k of ['mechanism', ...Object.values(SPEC.wires)]) await hand.load(k)
  const first = COVER_IDS.find(k => SPEC.covers[k]) || 'bare'
  const look = LOOKS.includes(query.get('look')) && (query.get('look') === 'bare' || SPEC.covers[query.get('look')]) ? query.get('look') : first
  if (Object.hasOwn(VIEWS, query.get('view'))) app.view = query.get('view')
  if (Object.hasOwn(DIGIT, query.get('nail'))) app.nail = query.get('nail')
  const from = VIEWS[app.view] || VIEWS.nails
  stage.camera.position.copy(directionFrom([from[0] - 24, from[1] + 4]).multiplyScalar(900))
  stage.glow(look === 'bare' ? 1 : 0)
  stage.start()
  if (look !== 'bare') await hand.load(look)
  app.look = look
  const asked = Object.hasOwn(SPEC.skeleton.poses, query.get('pose')) ? query.get('pose') : '', pose = !asked ? homePose() : knows(asked) ? asked : nearestShape(wholePose(asked))
  if (!canPose()) await hand.load(SPEC.covers[look].sets[pose])
  describe()
  if (asked && asked !== pose) tellShape(asked, pose)
  if (look !== 'bare') { setReveal(0); app.peel = .001 }
  setPose(pose, 0)
  refresh()
  $('wait').remove()
  document.body.dataset.ready = 'true'
  const arrive = goView(app.view, workingMount ? 0 : 1500)
  if (look !== 'bare') await tween('peel', 1500, u => setReveal(Math.max(.001, u)))
  await arrive
  if (jointByName[query.get('joint')]) { app.joint = query.get('joint'); openPanel('joint', false) }
  else if (PANELS[query.get('panel')] && query.get('panel') !== 'part') openPanel(query.get('panel'), false)
  setTimeout(() => $('hint').classList.add('gone'), 7000)
  document.body.dataset.ready = 'done'
  // Remaining covers unpack while the page is idle, one at a time.
  for (const k of Object.keys(SPEC.covers)) {
    await new Promise(r => (window.requestIdleCallback || (f => setTimeout(f, 400)))(r, { timeout: 4000 }))
    for (const set of new Set(Object.values(SPEC.covers[k].sets))) await hand.load(set)
  }
  document.body.dataset.loaded = 'true'
}

window.hand20 = { app, nearestGap, get stage() { return stage }, get hand() { return hand }, SPEC, fingertips, solve, fingerGaps, driveGaps, curlGap, fitted, rules: R, conflicts, wholePose, presetNames, setPose, choosePose, chooseLook, setFinish, chooseRoundOk, enterRoundOkPath, openPanel, goView, openJoint, setLayers, setReveal, refresh, motionPath, sampleMotion, enterReplay, exitReplay, setReplayProgress, toggleReplayPlay, reverseReplay, stepReplay, showNail, nailSet, coverSet }
start().catch(error => {
  console.error(error)
  const wait = $('wait') || document.body.appendChild(make('p', { id: 'wait' }))
  document.body.dataset.ready = 'error'
  wait.textContent = expectedPayloads
    ? 'The hand could not be verified. Open an intact offline file in a current browser.'
    : 'The hand could not be shown. Try a current version of Chrome, Safari or Firefox.'
})
