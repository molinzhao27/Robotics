// The live desk: draw what the server simulates, and turn dragging into the messages it understands.
// Metres here, millimetres on the wire. See docs/CONTRACT.md.
import * as THREE from 'three'
import { OrbitControls } from './vendor/OrbitControls.js'
import { Contact, crease, desk as deskMesh, laptop, link, object, poseOf, quat, studio } from './look.js'

const $ = id => document.getElementById(id)
const { Vector2, Vector3, Matrix4, Quaternion, MathUtils: { clamp, degToRad, radToDeg } } = THREE
const canvas = $('desk'), marks = $('marks'), root = document.body
const LABELS = { yaw: 'Turn', pitch: 'Wrist' }
// The arm's links in joint order, and the axis each of the first four turns about.
const LINKS = ['turret', 'upper', 'fore', 'wrist', 'hand', 'hook']
const AXES = [[0, 0, 1], [0, -1, 0], [0, -1, 0], [0, -1, 0]].map(a => new Vector3(...a))
const LIFT = 0.015 // how far a dragged object floats above what is under it
const still = matchMedia('(prefers-reduced-motion: reduce)'), night = matchMedia('(prefers-color-scheme: dark)')

// ---- Stage

const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true })
renderer.setClearColor(0, 0)
renderer.toneMapping = THREE.NeutralToneMapping
renderer.shadowMap.enabled = true
renderer.shadowMap.type = THREE.PCFShadowMap
renderer.shadowMap.autoUpdate = false
const stage = new THREE.Scene(), camera = new THREE.PerspectiveCamera(30, 1, 0.03, 12)
camera.up.set(0, 0, 1)
const light = studio(renderer, stage)

const parts = new Map() // body name -> { name, kind, root, boxes, from, to, now, matrix }
let scene, live, order = [], mac, contact, deskBox
let state = { q: [], cmd: [], tip: new Vector3(), typed: '' }, tipFrom = new Vector3(), tipTo = new Vector3()
let arrived = 0, moving = false, dirty = true, redraw = true

const pose = (p, i) => ({ at: new Vector3().fromArray(p, 7 * i), turn: quat(p.slice(7 * i + 3, 7 * i + 7)) })

/** A box around each piece, for finding what the pointer is on. */
function boxes(geoms, meshes) {
  return geoms.map(g => {
    const [a, b, c] = g.size ?? [], out = poseOf(g), into = out.clone().invert()
    if (g.type === 'mesh') return { out, into, box: meshes.get(g.mesh).boundingBox }
    const half = new Vector3(...{ box: [a, b, c], sphere: [a, a, a], cylinder: [a, a, b], capsule: [a, a, a + b] }[g.type])
    return { out, into, half, box: new THREE.Box3(half.clone().negate(), half) }
  })
}

const loaded = new Map() // mesh id -> geometry
async function load(msg) {
  const wanted = new Set(msg.bodies.flatMap(b => b.geoms).filter(g => g.type === 'mesh' && !loaded.has(g.mesh)).map(g => g.mesh))
  await Promise.all([...wanted].map(async id => {
    const data = await (await fetch(`mesh/${id}?v=${msg.v}`)).arrayBuffer(), [nv, ni] = new Uint32Array(data, 0, 2)
    const g = crease(new Float32Array(data, 8, 3 * nv), new Uint32Array(data, 8 + 12 * nv, ni))
    g.computeBoundingBox()
    loaded.set(id, g)
  }))
}

/** Make the bodies of a new scene, keeping every one that did not change. */
function build(msg, p) {
  const old = new Map(parts)
  const same = JSON.stringify(msg.bodies.filter(b => b.kind === 'mac'))
  const drop = part => { if (part.root) { stage.remove(part.root); part.root.traverse(o => { o.geometry?.dispose(); o.material?.dispose() }) } }
  parts.clear()
  if (mac && mac.same !== same) { drop({ root: mac.caps }); mac = null }
  if (!mac && msg.bodies.some(b => b.kind === 'mac')) {
    const at = name => msg.bodies.findIndex(b => b.name === name), home = pose(p, at('mac')), back = home.turn.clone().invert()
    const keys = msg.bodies.flatMap((b, i) => b.geoms.filter(g => g.key).map(g => {
      const spot = pose(p, i).at.sub(home.at).applyQuaternion(back)
      return { name: g.key, body: b.name, size: g.size, x: spot.x, y: spot.y }
    }))
    mac = { ...laptop(msg.bodies[at('mac')].geoms, msg.bodies[at('lid')].geoms, keys), keys, same }
    stage.add(mac.caps)
    mac.show(state.typed, night.matches)
  }
  order = msg.bodies.map((b, i) => {
    const was = old.get(b.name), json = JSON.stringify(b.geoms), first = pose(p, i)
    if (was?.json === json && (b.kind !== 'mac' || b.geoms[0]?.key || was.root === mac.base || was.root === mac.lid)) {
      old.delete(b.name)
      parts.set(b.name, was)
      return was
    }
    const part = { name: b.name, kind: b.kind, json, boxes: boxes(b.geoms, loaded), matrix: new Matrix4(), from: first, to: first, now: pose(p, i) }
    if (b.kind === 'arm') part.root = link(b.geoms, loaded)
    if (b.kind === 'object') part.root = object(b.geoms)
    if (b.kind === 'mac' && !b.geoms[0]?.key) part.root = b.name === 'lid' ? mac.lid : mac.base
    if (b.kind === 'desk') {
      const top = b.geoms.find(g => g.type === 'box')
      const slab = deskMesh(top)
      slab.applyMatrix4(poseOf(top))
      part.root = new THREE.Group().add(slab)
      contact = new Contact(top)
      deskBox = { x0: top.pos[0] - top.size[0], x1: top.pos[0] + top.size[0], y0: top.pos[1] - top.size[1], y1: top.pos[1] + top.size[1] }
      stage.add(contact.sheet)
    }
    if (part.root) { part.root.matrixAutoUpdate = false; stage.add(part.root) }
    parts.set(b.name, part)
    return part
  })
  for (const part of old.values()) drop(part)
  live = msg
  redraw = true
}

/** Glide from where things are drawn to the newest state over about one message interval. */
function settle(now) {
  const t = still.matches ? 1 : clamp((now - arrived) / 42, 0, 1)
  for (const part of order) {
    part.now.at.lerpVectors(part.from.at, part.to.at, t)
    part.now.turn.slerpQuaternions(part.from.turn, part.to.turn, t)
    part.matrix.compose(part.now.at, part.now.turn, new Vector3(1, 1, 1))
    part.root?.matrix.copy(part.matrix)
  }
  state.tip.lerpVectors(tipFrom, tipTo, t)
  if (mac) pressKeys()
  if (t === 1) moving = false
}

function pressKeys() {
  const back = parts.get('mac').matrix.clone().invert(), m = new Matrix4()
  const down = mac.keys.map(k => m.copy(back).multiply(parts.get(k.body).matrix).elements[14]), rest = Math.max(...down)
  mac.keys.forEach((k, i) => {
    const travel = rest - down[i], deep = clamp(travel / 0.0006, 0, 1)
    // Real travel is 1 mm. Show a little more, and light the cap, so it reads from across the desk.
    mac.caps.setMatrixAt(k.id, m.makeTranslation(0, 0, -0.7 * travel).premultiply(parts.get(k.body).matrix))
    mac.caps.setColorAt(k.id, new THREE.Color().setScalar(1 + 3 * deep))
  })
}

// ---- Server

let socket, retry = 400
const send = msg => { if (socket?.readyState === 1) socket.send(JSON.stringify(msg)) }
/** While dragging, say the same thing only once. */
const stream = msg => { const text = JSON.stringify(msg); if (drag.sent !== text) { drag.sent = text; send(msg) } }
const mm = (...v) => v.map(x => Math.round(x * 1e4) / 10)

function connect() {
  socket = new WebSocket(new URL('ws', location.href.replace(/^http/, 'ws')))
  socket.onopen = () => { retry = 400; root.classList.remove('lost'); say() }
  socket.onclose = () => {
    root.classList.add('lost')
    drag = null
    say()
    setTimeout(connect, retry)
    retry = Math.min(retry * 1.6, 3000)
  }
  socket.onmessage = async ({ data }) => {
    const msg = JSON.parse(data)
    if (msg.t === 'scene') {
      scene = null
      await load(msg)
      scene = msg
    } else if (msg.t === 'state' && scene?.v === msg.v) onState(msg)
  }
}

function onState(msg) {
  const first = !live
  if (live !== scene) {
    const known = new Set(parts.keys())
    build(scene, msg.p)
    if (first) start()
    const fresh = [...parts.keys()].find(n => !known.has(n) && parts.get(n).kind === 'object')
    if (fresh && drag?.asked && drag.kind === 'carry') { hold(parts.get(fresh)); if (drag.let) { pulls.object(); release() } }
  }
  settle(performance.now())
  order.forEach((part, i) => {
    part.from = { at: part.now.at.clone(), turn: part.now.turn.clone() }
    part.to = pose(msg.p, i)
    moving ||= part.from.at.distanceToSquared(part.to.at) > 1e-11 || Math.abs(part.from.turn.dot(part.to.turn)) < 1 - 1e-9
  })
  tipFrom.copy(first ? tipTo.fromArray(msg.tip).divideScalar(1000) : state.tip)
  tipTo.fromArray(msg.tip).divideScalar(1000)
  if (msg.typed !== state.typed) { mac?.show(msg.typed, night.matches); dirty = true }
  const agent = state.agent
  state = { ...msg, tip: state.tip }
  arrived = performance.now()
  if (agent !== msg.agent) say()
  if (msg.agent || msg.typed) changed()
  showJoints()
}

function say() {
  $('line').textContent = root.classList.contains('lost') ? 'Lost the simulator. Reconnecting…' : state.agent ?? ''
}

function changed() { $('reset').hidden = false }

// ---- Joints

const rows = []
function makeJoints() {
  live.joints.forEach((joint, i) => {
    const el = document.createElement('div'), label = LABELS[joint.name] ?? joint.name[0].toUpperCase() + joint.name.slice(1)
    el.className = 'joint'
    el.innerHTML = '<span></span><b></b><i></i>'
    el.firstChild.textContent = label
    for (const [k, v] of Object.entries({ role: 'slider', tabindex: 0, 'aria-label': label, 'aria-valuemin': Math.round(joint.min), 'aria-valuemax': Math.round(joint.max) })) el.setAttribute(k, v)
    const row = { el, joint, value: el.children[1], until: 0 }
    const set = v => {
      row.wanted = clamp(v, joint.min, joint.max)
      row.until = performance.now() + 700
      send({ t: 'joint', i, v: row.wanted })
      changed()
      showJoints()
    }
    const base = () => row.until > performance.now() ? row.wanted : state.cmd[i]
    let from = null
    el.onpointerdown = e => {
      if (e.button || row.input) return
      from = { x: e.clientX, v: base(), moved: false }
      el.setPointerCapture(e.pointerId)
    }
    el.onpointermove = e => {
      if (!from) return
      if (!from.moved && Math.abs(e.clientX - from.x) < 3) return
      from.moved = true
      el.classList.add('held')
      from.v = clamp(from.v + (e.clientX - from.x) * (joint.max - joint.min) / (e.shiftKey ? 1600 : 320), joint.min, joint.max)
      from.x = e.clientX
      set(from.v)
    }
    el.onpointerup = () => { if (from && !from.moved) type(); el.onpointercancel() }
    el.onpointercancel = () => { from = null; el.classList.remove('held') }
    el.onpointerenter = el.onfocus = () => { glow(i) }
    el.onpointerleave = el.onblur = () => { glow(-1) }
    el.onkeydown = e => {
      if (row.input || e.metaKey || e.ctrlKey) return
      const step = { ArrowUp: 1, ArrowRight: 1, ArrowDown: -1, ArrowLeft: -1, PageUp: 10, PageDown: -10 }[e.key]
      if (step) set(Math.round(base()) + step * (e.shiftKey ? 10 : 1))
      else if (e.key === 'Home') set(joint.min)
      else if (e.key === 'End') set(joint.max)
      else if (e.key === 'Enter') type()
      else if (/^[-\d]$/.test(e.key)) type(e.key)
      else return
      e.preventDefault()
    }
    const type = text => {
      const input = row.input = document.createElement('input')
      input.inputMode = 'text'
      input.setAttribute('aria-label', label)
      input.value = text ?? Math.round(base())
      row.value.replaceWith(input)
      input.focus()
      if (!text) input.select()
      const close = keep => {
        if (!row.input) return
        const v = parseFloat(input.value.replace('−', '-'))
        row.input = null
        input.replaceWith(row.value)
        if (keep && Number.isFinite(v)) set(v)
      }
      input.onblur = () => close(true)
      input.onkeydown = e => {
        e.stopPropagation()
        if (e.key === 'Enter' || e.key === 'Escape') { close(e.key === 'Enter'); el.focus() }
      }
    }
    $('joints').append(el)
    rows.push(row)
  })
}

function showJoints() {
  const now = performance.now()
  rows.forEach(({ el, joint, value, until, wanted }, i) => {
    const v = now < until ? wanted : state.q[i], n = Math.round(v) || 0
    const text = `${n < 0 ? '−' : ''}${Math.abs(n)}${joint.unit === 'deg' ? '°' : ' mm'}`
    if (value.textContent === text) return
    value.textContent = text
    el.setAttribute('aria-valuenow', n)
    el.setAttribute('aria-valuetext', text)
    el.style.setProperty('--at', clamp((v - joint.min) / (joint.max - joint.min), 0, 1))
  })
}

/** Light one link of the arm and its row. */
let lit = -1
function glow(i) {
  if (i === lit) return
  lit = i
  LINKS.forEach((name, k) => {
    parts.get(name)?.root.traverse(o => o.material?.emissive.setRGB(...(k === i ? [0.008, 0.09, 0.03] : [0, 0, 0])))
    rows[k]?.el.classList.toggle('lit', k === i)
  })
  dirty = true
}

// ---- Pointing

const pointer = { x: -1e4, y: -1e4, shift: false, touch: false, fresh: false }
const caster = new THREE.Raycaster(), size = new Vector2()
const project = v => { const p = v.clone().project(camera); return new Vector2((p.x + 1) * size.x / 2, (1 - p.y) * size.y / 2) }
const aim = () => { caster.setFromCamera(new Vector2(2 * pointer.x / size.x - 1, 1 - 2 * pointer.y / size.y), camera); return caster.ray }
const onPlane = (normal, point) => aim().intersectPlane(new THREE.Plane().setFromNormalAndCoplanarPoint(normal, point), new Vector3())
const UP = new Vector3(0, 0, 1)

/** Nearest body along a ray, testing the boxes around its pieces. */
function cast(ray, wants) {
  let best = null
  const local = new THREE.Ray(), hit = new Vector3(), inverse = new Matrix4()
  for (const part of order) {
    if (!part.root || !wants(part)) continue
    inverse.copy(part.matrix).invert()
    for (const b of part.boxes) {
      local.copy(ray).applyMatrix4(inverse).applyMatrix4(b.into)
      if (!local.intersectBox(b.box, hit)) continue
      const point = hit.clone().applyMatrix4(b.out).applyMatrix4(part.matrix), far = point.distanceTo(ray.origin)
      if (!best || far < best.far) best = { part, point, far }
    }
  }
  return best
}
/** Height of whatever is under a desk point, or null past the edge. */
const under = (x, y, z, wants) => cast(new THREE.Ray(new Vector3(x, y, z), new Vector3(0, 0, -1)), wants)?.point.z ?? null
const solid = except => part => part.kind !== 'arm' && part.name !== 'lid' && part !== except
const onDesk = p => p.x > deskBox.x0 && p.x < deskBox.x1 && p.y > deskBox.y0 && p.y < deskBox.y1

/** What the pointer would grab here. */
function find() {
  const tip = project(state.tip), dx = pointer.x - tip.x, dy = pointer.y - tip.y, reach = pointer.touch ? 40 : 28
  if (Math.hypot(dx, dy) < reach) return { kind: 'claw', cursor: 'grab', i: -1 }
  if (Math.abs(dx) < 20 && Math.abs(dy) < reach + 24) return { kind: 'claw', tall: true, cursor: 'ns-resize', i: -1 }
  const hit = cast(aim(), () => true)
  if (!hit) return null
  const { part, point } = hit, i = LINKS.indexOf(part.name)
  if (i >= 4) return { kind: 'claw', cursor: 'grab', i }
  if (i >= 0) return { kind: 'link', cursor: 'grab', i, part, point }
  if (part.kind === 'object') return { kind: 'object', cursor: 'grab', part, point }
  if (part.kind === 'mac') {
    const b = parts.get('mac'), p = point.clone().applyMatrix4(b.matrix.clone().invert())
    const turn = part.name === 'mac' && cornerOf(p) < 0.05
    return { kind: turn ? 'turn' : 'mac', cursor: turn ? TURN : 'grab', part: b, point }
  }
  return null
}
const cornerOf = p => {
  const x = Math.max(...parts.get('mac').boxes.map(b => b.half.x)), y = Math.max(...parts.get('mac').boxes.map(b => b.half.y))
  return Math.hypot(x - Math.abs(p.x), y - Math.abs(p.y))
}
const arrow = '<path d="M7 17A9 9 0 0 1 17 7M7 17l-3.500-3.500M7 17l4-3M17 7l-3.500-3.500M17 7l-3 4"/>'
const TURN = `url("data:image/svg+xml,${encodeURIComponent(`<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" fill="none" stroke-linecap="round" stroke-linejoin="round"><g stroke="#fff" stroke-width="4">${arrow}</g><g stroke="#000" stroke-width="1.700">${arrow}</g></svg>`)}") 12 12, alias`

let drag = null, used = false
const settling = new Map() // object name -> set down, then let go

function grab(what) {
  drag = what
  const p = what.part?.now
  if (what.kind === 'claw') { used = true; drag.goal = state.tip.clone() }
  if (what.kind === 'link') drag.spot = what.point.clone().applyMatrix4(what.part.matrix.clone().invert())
  if (what.kind === 'object') hold(what.part, what.point)
  if (what.kind === 'mac') Object.assign(drag, { off: p.at.clone().sub(what.point), yaw: yawOf(p.turn) })
  if (what.kind === 'turn') Object.assign(drag, { at: p.at.clone(), yaw: yawOf(p.turn), from: Math.atan2(what.point.y - p.at.y, what.point.x - p.at.x) })
  changed()
}
const yawOf = q => 2 * Math.atan2(q.z, q.w)

/** Start moving an object. Without a grabbed point it hangs centred under the pointer. */
function hold(part, point) {
  const at = part.now.at, box = new THREE.Box3().setFromObject(part.root), wide = box.getSize(new Vector3())
  settling.delete(part.name)
  drag = {
    ...drag, kind: 'object', part, name: part.name, plane: point?.z ?? at.z, off: point ? at.clone().sub(point) : new Vector3(),
    rest: at.z - (under(at.x, at.y, at.z + 0.001, solid(part)) ?? 0), foot: Math.min(wide.x, wide.y) / 2,
  }
  $('carry')?.remove()
}

/** Top of whatever would be under an object standing here. */
function floorAt(x, y, { part, foot }) {
  const spots = [[0, 0], [foot, 0], [-foot, 0], [0, foot], [0, -foot]]
  return Math.max(...spots.map(([a, b]) => under(x + a, y + b, 0.5, solid(part)) ?? 0))
}

/** Runs once a frame while something is held. */
const pulls = {
  claw() {
    const tall = drag.tall || pointer.shift, goal = drag.goal
    const normal = tall ? camera.getWorldDirection(new Vector3()).setZ(0).normalize() : UP
    if (drag.was !== tall) {
      const p = onPlane(normal, goal)
      if (!p) return
      drag.off = goal.clone().sub(p)
      drag.was = tall
    }
    const p = onPlane(normal, goal)?.add(drag.off)
    if (!p || p.distanceTo(goal) > 2) return
    if (tall) goal.z = clamp(p.z, 0.001, 0.62)
    else { goal.x = p.x; goal.y = p.y; goal.clampLength(0, 0.9) }
    stream({ t: 'arm', xyz: mm(...goal) })
  },
  link() {
    // Turn the joint by however much brings the grabbed spot back under the pointer.
    const at = drag.spot.clone().applyMatrix4(drag.part.matrix), axis = AXES[drag.i].clone().applyQuaternion(drag.part.now.turn)
    const step = axis.cross(at.clone().sub(drag.part.now.at)).multiplyScalar(0.01), here = project(at)
    const slope = project(at.clone().add(step)).sub(here).multiplyScalar(degToRad(1) / 0.01) // pixels per degree
    const error = new Vector2(pointer.x, pointer.y).sub(here), turn = error.dot(slope) / Math.max(slope.lengthSq(), 0.5)
    const { min, max } = live.joints[drag.i]
    stream({ t: 'joint', i: drag.i, v: clamp(state.q[drag.i] + clamp(turn, -25, 25), min, max) })
  },
  object() {
    const p = onPlane(UP, new Vector3(0, 0, drag.plane))?.add(drag.off)
    if (!p) return
    p.x = clamp(p.x, deskBox.x0 - 0.12, deskBox.x1 + 0.12); p.y = clamp(p.y, deskBox.y0 - 0.12, deskBox.y1 + 0.12)
    drag.out = !onDesk(p)
    fade(drag.part, drag.out ? 0.35 : 1)
    drag.at = p
    stream({ t: 'pull', name: drag.name, xyz: mm(p.x, p.y, floorAt(p.x, p.y, drag) + drag.rest + LIFT) })
  },
  mac() {
    const p = onPlane(UP, drag.point)?.add(drag.off)
    if (p) stream({ t: 'mac', xy: mm(p.x, p.y), yaw: radToDeg(drag.yaw) })
  },
  turn() {
    const p = onPlane(UP, drag.point), { at } = drag
    if (p) stream({ t: 'mac', xy: mm(at.x, at.y), yaw: radToDeg(drag.yaw + Math.atan2(p.y - at.y, p.x - at.x) - drag.from) })
  },
  carry() {
    $('carry').style.translate = `${pointer.x}px ${pointer.y}px`
    if (performance.now() - drag.asked > 1500) return release() // no room for it
    const p = onPlane(UP, new Vector3())
    if (drag.asked || !p || !onDesk(p)) return
    drag.asked = performance.now()
    send({ t: 'add', kind: drag.what, xy: mm(p.x, p.y) })
  },
}

function release(cancel) {
  const d = drag
  drag = null
  if (!d) return
  pointer.fresh = dirty = true
  $('carry')?.remove()
  if (d.kind === 'claw') send({ t: 'arm_end' })
  if (d.kind === 'object') {
    if (cancel || d.out) send({ t: 'remove', name: d.name })
    else settling.set(d.name, { ...d, until: performance.now() + 260 })
  }
}

function setDown(now) {
  for (const [name, d] of settling) {
    if (now > d.until || !d.at) { send({ t: 'drop', name }); settling.delete(name) }
    else send({ t: 'pull', name, xyz: mm(d.at.x, d.at.y, floorAt(d.at.x, d.at.y, d) + d.rest + 0.0005) })
  }
}

const fade = (part, opacity) => part.root.traverse(o => { if (o.material) { o.material.transparent = opacity < 1; o.material.opacity = opacity } })

const track = e => { Object.assign(pointer, { x: e.clientX, y: e.clientY, shift: e.shiftKey, touch: e.pointerType === 'touch', fresh: true }); dirty = true }
addEventListener('pointermove', track)
canvas.addEventListener('pointerdown', e => {
  document.activeElement?.blur()
  if (!live) return
  track(e)
  if (drag?.placing) { e.stopImmediatePropagation(); pulls[drag.kind](); return } // the click that sets it down
  openShapes(false)
  const what = e.button === 0 && find()
  if (!what) return
  e.stopImmediatePropagation() // not an orbit
  canvas.setPointerCapture(e.pointerId)
  grab(what)
}, true)
addEventListener('pointerup', e => {
  if (!drag) return
  if (drag.placing) {
    // A click on a shape picks it up and the next click sets it down. Dragging it out needs only one.
    const slip = Math.hypot(e.clientX - drag.start.x, e.clientY - drag.start.y) < 6
    if (slip && !drag.picked) { drag.picked = true; return }
    if (drag.kind === 'carry' && drag.asked) { drag.let = true; return } // still on its way
  }
  release()
})
addEventListener('pointercancel', () => release())
addEventListener('keydown', e => {
  if (e.key === 'Shift') { pointer.shift = true; return }
  if (e.key === 'Escape') { if (drag?.placing) release(true); openShapes(false) }
  if (e.key.toLowerCase() === 'r' && !e.metaKey && !e.ctrlKey && !e.altKey) reset()
})
addEventListener('keyup', e => { if (e.key === 'Shift') pointer.shift = false })

function reset() {
  release(true)
  send({ t: 'reset' })
  $('reset').hidden = true
}
$('reset').onclick = reset

// ---- Adding

const SHAPES = {
  cube: '<path fill="#f7c652" d="M14 3 24 8.500 14 14 4 8.500Z"/><path fill="#e2a21f" d="M4 8.500 14 14V25L4 19.500Z"/><path fill="#c98a12" d="M24 8.500 14 14V25L24 19.500Z"/>',
  ball: '<circle cx="14" cy="14" r="10" fill="#dd4c42"/><ellipse cx="10.500" cy="9.500" rx="3.500" ry="2.500" fill="#ee857d"/>',
  can: '<path fill="#4084c4" d="M7 6V22a7 3 0 0 0 14 0V6Z"/><ellipse cx="14" cy="6" rx="7" ry="3" fill="#7fb2df"/>',
  marker: '<path stroke="#4c64a3" stroke-width="5.500" stroke-linecap="round" d="M6 21 22 7"/>',
  cup: '<path fill="#e2583a" d="M5 6 7.500 23a6.500 2.500 0 0 0 13 0L23 6Z"/><ellipse cx="14" cy="6" rx="9" ry="3" fill="#a93c24"/>',
  mug: '<path fill="none" stroke="#cfccc3" stroke-width="2.500" d="M19 10c7-1 7 10 0 9"/><path fill="#e4e1d8" d="M4 7V22a7.500 2.700 0 0 0 15 0V7Z"/><ellipse cx="11.500" cy="7" rx="7.500" ry="2.700" fill="#a8a498"/>',
}
const picture = kind => `<svg viewBox="0 0 28 28">${SHAPES[kind] ?? SHAPES.cube}</svg>`

function makeShapes() {
  for (const kind of live.kinds) {
    const b = document.createElement('button')
    b.innerHTML = picture(kind)
    b.setAttribute('aria-label', `Add a ${kind}`)
    b.onpointerdown = e => {
      if (e.button) return
      b.releasePointerCapture(e.pointerId)
      track(e)
      release(true)
      drag = { kind: 'carry', what: kind, placing: true, start: { x: e.clientX, y: e.clientY } }
      const icon = new DOMParser().parseFromString(picture(kind), 'text/html').querySelector('svg')
      icon.id = 'carry'
      root.append(icon)
      openShapes(false)
      pulls.carry()
    }
    b.onclick = e => { if (!e.detail) { send({ t: 'add', kind, xy: [230, -190] }); changed() } } // from the keyboard
    $('shapes').append(b)
  }
}
function openShapes(open) {
  $('shapes').hidden = !open
  $('plus').setAttribute('aria-expanded', open)
}
$('plus').onclick = () => openShapes($('shapes').hidden)

// ---- Marks over the picture

function drawMarks() {
  const tip = project(state.tip), far = drag?.kind === 'claw' && !state.reach
  const near = !drag && !state.agent && Math.hypot(pointer.x - tip.x, pointer.y - tip.y) < 90
  marks.classList.toggle('on', !used && !drag && !state.agent)
  marks.classList.toggle('near', near)
  marks.classList.toggle('held', drag?.kind === 'claw')
  marks.classList.toggle('far', far)
  $('ring').setAttribute('transform', `translate(${tip.x} ${tip.y})`)
  if (drag?.kind === 'claw') {
    const z = under(state.tip.x, state.tip.y, state.tip.z, p => p.kind !== 'arm'), foot = state.tip.clone().setZ(z ?? 0), low = project(foot)
    const away = low.distanceTo(tip) > 26 ? low.clone().sub(tip).setLength(24).add(tip) : low
    $('drop').setAttribute('d', `M${away.x} ${away.y}L${low.x} ${low.y}`)
    const loop = Array.from({ length: 24 }, (_, i) => project(foot.clone().add(new Vector3(Math.cos(i * Math.PI / 12), Math.sin(i * Math.PI / 12), 0).multiplyScalar(0.007))))
    $('spot').setAttribute('d', z === null ? '' : `M${loop.map(p => `${p.x} ${p.y}`).join('L')}Z`)
  }
  const want = far && project(drag.goal)
  $('wish').setAttribute('d', want && want.distanceTo(tip) > 30 ? `M${want.x} ${want.y}h.01M${want.x} ${want.y}L${tip.x + (want.x - tip.x) * 24 / want.distanceTo(tip)} ${tip.y + (want.y - tip.y) * 24 / want.distanceTo(tip)}` : '')
}

// ---- Camera and frames

const orbit = new OrbitControls(camera, canvas), FROM = new Vector3(0.7, -0.86, 0.58).normalize(), CENTRE = new Vector3(0.21, -0.02, 0.15)
Object.assign(orbit, { enableDamping: !still.matches, dampingFactor: 0.12, minDistance: 0.3, maxDistance: 3.6, minPolarAngle: 0.05, maxPolarAngle: 1.45, rotateSpeed: 0.7, zoomSpeed: 0.8 })
orbit.addEventListener('change', () => {
  const t = orbit.target, c = t.clone()
  t.set(clamp(t.x, -0.1, 0.9), clamp(t.y, -0.3, 0.3), clamp(t.z, 0, 0.4))
  camera.position.add(t.clone().sub(c))
  dirty = true
})
orbit.addEventListener('start', () => { flight = null })
// What the first view must show: the raised arm, the laptop's outline and, given the width, the desk's near corner.
const EXTENT = [[-0.1, -0.03, 0.36], [0, 0, 0.38], [0.12, 0.27, 0.25], [0.48, 0.27, 0.25], [0.48, -0.07, 0], [0.33, -0.22, 0], [0.16, -0.22, 0], [-0.038, -0.3, 0]]
let flight = null, homeAt = 1.6

/** Choose the distance and picture shift that fit the arm and the laptop beside the readouts. */
function frame() {
  const narrow = size.x <= 640, pad = narrow ? { l: 10, r: 10, t: 70, b: 165 } : { l: 190, r: 70, t: 64, b: 64 }
  const probe = camera.clone()
  probe.clearViewOffset()
  const extent = narrow ? EXTENT.slice(0, -1) : EXTENT
  for (homeAt = 0.6; homeAt < 3.5; homeAt += 0.02) {
    probe.position.copy(FROM).multiplyScalar(homeAt).add(CENTRE)
    probe.lookAt(CENTRE)
    probe.updateMatrixWorld()
    const seen = extent.map(c => new Vector3(...c).project(probe)), xs = seen.map(p => (p.x + 1) * size.x / 2), ys = seen.map(p => (1 - p.y) * size.y / 2)
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys)
    if (x1 - x0 > size.x - pad.l - pad.r || y1 - y0 > size.y - pad.t - pad.b) continue
    camera.setViewOffset(size.x, size.y, (x0 + x1 - size.x - pad.l + pad.r) / 2, (y0 + y1 - size.y - pad.t + pad.b) / 2, size.x, size.y)
    break
  }
}
function goHome(now) {
  const to = FROM.clone().multiplyScalar(homeAt).add(CENTRE)
  if (now || still.matches) { camera.position.copy(to); orbit.target.copy(CENTRE); orbit.update() }
  else flight = { t: performance.now(), a: camera.position.clone(), b: to, c: orbit.target.clone() }
}
function fly(now) {
  const u = clamp((now - flight.t) / 650, 0, 1), s = u * u * (3 - 2 * u), { a, b, c } = flight
  orbit.target.lerpVectors(c, CENTRE, s)
  camera.position.lerpVectors(a, b, s)
  if (u === 1) flight = null
}
canvas.addEventListener('dblclick', () => { if (live && !find()) goHome() })

function resize() {
  size.set(innerWidth, innerHeight)
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
  renderer.setSize(size.x, size.y, false)
  camera.aspect = size.x / size.y
  camera.updateProjectionMatrix()
  const home = !live || Math.abs(camera.position.distanceTo(orbit.target) - homeAt) < 0.03
  frame()
  if (home) goHome(true)
  dirty = true
}
function theme() { light(night.matches); mac?.show(state.typed, night.matches); redraw = true }

function start() {
  makeJoints()
  makeShapes()
  root.classList.add('ready')
}

function tick(now) {
  requestAnimationFrame(tick)
  if (!live) return
  if (flight) fly(now)
  orbit.update()
  if (moving) { settle(now); redraw = true }
  if (drag) pulls[drag.kind]()
  if (settling.size) setDown(now)
  if (!(redraw || dirty || drag)) return
  if (pointer.fresh && !drag && !pointer.touch) {
    const over = document.elementFromPoint(pointer.x, pointer.y) === canvas && find()
    canvas.style.cursor = over?.cursor ?? 'default'
    if (!document.querySelector('.joint:hover')) glow(over && over.i >= 0 ? over.i : rows.findIndex(r => r.el === document.activeElement))
  }
  if (drag) canvas.style.cursor = drag.kind === 'carry' ? 'none' : drag.tall ? 'ns-resize' : drag.kind === 'turn' ? TURN : 'grabbing'
  pointer.fresh = false
  camera.updateMatrixWorld()
  if (redraw) { contact.update(renderer, stage); renderer.shadowMap.needsUpdate = true }
  renderer.render(stage, camera)
  drawMarks()
  redraw = dirty = false
}

addEventListener('resize', resize)
night.addEventListener('change', theme)
resize()
theme()
connect()
requestAnimationFrame(tick)
