// The live simulator: draw what the server simulates, and turn interaction into the messages it understands.
// Metres here, millimetres on the wire. Supports Talon desk arm and all robotic hand projects.
import * as THREE from 'three'
import { OrbitControls } from './vendor/OrbitControls.js'
import { Contact, crease, desk as deskMesh, laptop, link, object, poseOf, quat, studio } from './look.js'

const $ = id => document.getElementById(id)
const { Vector2, Vector3, Matrix4, Quaternion, MathUtils: { clamp, degToRad, radToDeg } } = THREE
const canvas = $('desk'), marks = $('marks'), root = document.body
const LABELS = { yaw: 'Turn', pitch: 'Wrist' }
const ACRONYMS = new Set(['ok', 'ik', 'fk', 'mcp', 'pip', 'dip', 'cmc', 'abd'])
// Talon arm links in joint order, and the axis each of the first four turns about.
const LINKS = ['turret', 'upper', 'fore', 'wrist', 'hand', 'hook']
const AXES = [[0, 0, 1], [0, -1, 0], [0, -1, 0], [0, -1, 0]].map(a => new Vector3(...a))
const LIFT = 0.015 // how far a dragged object floats above what is under it
const MESH_MAGIC = 0x4d534832 // 'MSH2'
const still = matchMedia('(prefers-reduced-motion: reduce)'), night = matchMedia('(prefers-color-scheme: dark)')
const decoder = new TextDecoder()

const pretty = s => String(s || '').split(/[_-]+/).filter(Boolean)
  .map(w => ACRONYMS.has(w.toLowerCase()) ? w.toUpperCase() : w[0].toUpperCase() + w.slice(1)).join(' ')

// ---- Pre-allocated scratch objects (zero-GC hot loop)

const _v0 = new Vector3(), _v1 = new Vector3(), _v2 = new Vector3(), _v3 = new Vector3()
const _one = new Vector3(1, 1, 1), _up = new Vector3(0, 0, 1), _down = new Vector3(0, 0, -1)
const _q0 = new Quaternion()
const _m0 = new Matrix4(), _m1 = new Matrix4(), _inv = new Matrix4()
const _c0 = new THREE.Color()
const _ray = new THREE.Ray(), _localRay = new THREE.Ray(), _plane = new THREE.Plane()
const _v2a = new Vector2(), _v2b = new Vector2(), _hit = new Vector3()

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

const parts = new Map() // body name -> { name, kind, isKey, root, boxes, from, to, now, matrix }
let scene = null, live = null, order = [], mac = null, contact = null, deskBox = null
let currentProject = null, loadedProject = null
let wantedProject = new URLSearchParams(location.search).get('project')
let loaded = new Map(), pendingMeshes = null, loadSeq = 0, loadingV = -1, bufferedState = null
let state = { q: [], cmd: [], tip: new Vector3(), typed: '', agent: '', reach: true, warn: [] }
const tipFrom = new Vector3(), tipTo = new Vector3()
let arrived = 0, moving = false, dirty = true, forceShadow = true, lastShadow = 0, lastHover = 0
let caps = { desk: true, ik: true, objects: true, mac: true }
let activePose = null, activeCam = null, jointsCollapsed = false

function makePose(p, i) {
  const o = 7 * i
  return {
    at: new Vector3(p[o], p[o + 1], p[o + 2]),
    turn: new Quaternion(p[o + 4], p[o + 5], p[o + 6], p[o + 3]),
  }
}

function disposeObject(obj) {
  if (!obj) return
  obj.traverse(o => {
    o.geometry?.dispose()
    if (Array.isArray(o.material)) for (const m of o.material) m.dispose()
    else o.material?.dispose()
  })
}

/** A box around each piece, for finding what the pointer is on. */
function boxes(geoms, meshes) {
  const outList = []
  for (const g of geoms) {
    const out = poseOf(g), into = out.clone().invert()
    if (g.type === 'mesh') {
      const box = meshes.get(g.mesh)?.boundingBox
      if (box) outList.push({ out, into, box })
      continue
    }
    const [a, b, c] = g.size ?? []
    const dims = { box: [a, b, c], sphere: [a, a, a], cylinder: [a, a, b], capsule: [a, a, a + b] }[g.type]
    if (!dims) continue
    const half = new Vector3(...dims)
    outList.push({ out, into, half, box: new THREE.Box3(half.clone().negate(), half) })
  }
  return outList
}

/** Load all required meshes from bundled /meshes.bin?v= (pre-creased!), with per-mesh fallback. */
async function loadMeshes(msg, meshMap) {
  const wanted = new Set(msg.bodies.flatMap(b => b.geoms).filter(g => g.type === 'mesh' && !meshMap.has(g.mesh)).map(g => g.mesh))
  if (!wanted.size) return meshMap
  try {
    const res = await fetch(`meshes.bin?v=${msg.v}`)
    if (res.ok) {
      const buf = await res.arrayBuffer()
      if (buf.byteLength >= 8) {
        const dv = new DataView(buf)
        const magic = dv.getUint32(0, true)
        if (magic === MESH_MAGIC) {
          const count = dv.getUint32(4, true)
          let off = 8
          for (let m = 0; m < count; m++) {
            const meshId = dv.getUint32(off, true); off += 4
            const nv = dv.getUint32(off, true); off += 4
            const ni = dv.getUint32(off, true); off += 4
            const posBytes = 12 * nv, idxBytes = 4 * ni
            if (!meshMap.has(meshId)) {
              const pos = new Float32Array(buf.slice(off, off + posBytes))
              const nrm = new Float32Array(buf.slice(off + posBytes, off + 2 * posBytes))
              const idx = new Uint32Array(buf.slice(off + 2 * posBytes, off + 2 * posBytes + idxBytes))
              const g = new THREE.BufferGeometry()
              g.setAttribute('position', new THREE.BufferAttribute(pos, 3))
              g.setAttribute('normal', new THREE.BufferAttribute(nrm, 3))
              g.setIndex(new THREE.BufferAttribute(idx, 1))
              g.computeBoundingBox()
              meshMap.set(meshId, g)
            }
            off += 2 * posBytes + idxBytes
            wanted.delete(meshId)
          }
        }
      }
    }
  } catch { /* fall through to per-mesh fallback */ }

  if (wanted.size) {
    await Promise.all([...wanted].map(async id => {
      const data = await (await fetch(`mesh/${id}?v=${msg.v}`)).arrayBuffer()
      const [nv, ni] = new Uint32Array(data, 0, 2)
      const g = crease(new Float32Array(data, 8, 3 * nv), new Uint32Array(data, 8 + 12 * nv, ni))
      g.computeBoundingBox()
      meshMap.set(id, g)
    }))
  }
  return meshMap
}

/** Fully clear current 3D scene and GPU resources when switching projects. */
function teardownProject() {
  drag = null
  $('carry')?.remove()
  settling.clear()
  flight = null
  moving = false
  lit = -1
  litBody = null
  used = false
  activePose = null
  activeCam = null
  for (const part of parts.values()) {
    if (part.root && (!mac || (part.root !== mac.base && part.root !== mac.lid))) {
      stage.remove(part.root)
      disposeObject(part.root)
    }
  }
  parts.clear()
  order = []
  if (mac) {
    stage.remove(mac.caps, mac.base, mac.lid)
    mac.dispose()
    mac = null
  }
  if (contact) {
    stage.remove(contact.sheet)
    contact.dispose()
    contact = null
  }
  deskBox = null
  for (const g of loaded.values()) g.dispose()
  loaded.clear()
  state = { q: [], cmd: [], tip: new Vector3(), typed: '', agent: '', reach: true, warn: [] }
}

/** Make the bodies of a new scene, keeping every one that did not change. */
function build(msg, p) {
  const old = new Map(parts)
  const macBodies = msg.bodies.filter(b => b.kind === 'mac')
  const sameMac = JSON.stringify(macBodies)
  const drop = part => {
    if (part.root && (!mac || (part.root !== mac.base && part.root !== mac.lid))) {
      stage.remove(part.root)
      disposeObject(part.root)
    }
  }
  parts.clear()
  if (mac && (mac.same !== sameMac || !macBodies.length)) {
    stage.remove(mac.caps, mac.base, mac.lid)
    mac.dispose()
    mac = null
  }
  if (!mac && macBodies.length) {
    const at = name => msg.bodies.findIndex(b => b.name === name)
    const macIdx = at('mac'), lidIdx = at('lid')
    if (macIdx >= 0 && lidIdx >= 0) {
      const home = makePose(p, macIdx), back = home.turn.clone().invert()
      const keys = msg.bodies.flatMap((b, i) => b.geoms.filter(g => g.key).map(g => {
        const spot = makePose(p, i).at.sub(home.at).applyQuaternion(back)
        return { name: g.key, body: b.name, size: g.size, x: spot.x, y: spot.y }
      }))
      const lap = laptop(msg.bodies[macIdx].geoms, msg.bodies[lidIdx].geoms, keys)
      mac = {
        ...lap, keys, same: sameMac,
        keyParts: null,
        down: new Float32Array(keys.length),
        prevTravel: new Float32Array(keys.length),
        lastBase: new Float32Array(16).fill(NaN),
      }
      stage.add(mac.caps)
      mac.show(state.typed, night.matches)
    }
  }
  order = msg.bodies.map((b, i) => {
    const was = old.get(b.name), json = JSON.stringify(b.geoms)
    if (was?.json === json && (b.kind !== 'mac' || was.isKey || (mac && (was.root === mac.base || was.root === mac.lid)))) {
      old.delete(b.name)
      parts.set(b.name, was)
      return was
    }
    const isKey = Boolean(b.geoms[0]?.key || b.name.startsWith('key:'))
    const initial = makePose(p, i)
    const part = {
      name: b.name, kind: b.kind, isKey, json,
      boxes: isKey ? [] : boxes(b.geoms, loaded),
      matrix: new Matrix4(),
      from: { at: initial.at.clone(), turn: initial.turn.clone() },
      to: { at: initial.at.clone(), turn: initial.turn.clone() },
      now: initial,
    }
    if (b.kind === 'desk') {
      const top = b.geoms.find(g => g.type === 'box')
      part.root = new THREE.Group()
      for (const g of b.geoms) {
        if (g === top) {
          const slab = deskMesh(top)
          slab.applyMatrix4(poseOf(top))
          part.root.add(slab)
        } else {
          part.root.add(link([g], loaded))
        }
      }
      if (top) {
        if (contact) { stage.remove(contact.sheet); contact.dispose() }
        contact = new Contact(top)
        deskBox = { x0: top.pos[0] - top.size[0], x1: top.pos[0] + top.size[0], y0: top.pos[1] - top.size[1], y1: top.pos[1] + top.size[1] }
        stage.add(contact.sheet)
      }
    } else if (b.kind === 'mac' && !isKey && mac) {
      part.root = b.name === 'lid' ? mac.lid : mac.base
    } else if (b.kind === 'object') {
      part.root = object(b.geoms, loaded)
    } else if (b.kind !== 'mac' && b.geoms.length) {
      part.root = link(b.geoms, loaded)
    }
    if (part.root) { part.root.matrixAutoUpdate = false; stage.add(part.root) }
    parts.set(b.name, part)
    return part
  })
  for (const part of old.values()) drop(part)
  if (mac) {
    mac.keyParts = mac.keys.map(k => parts.get(k.body))
    mac.lastBase.fill(NaN)
  }
  live = msg
  caps = msg.capabilities ?? { desk: true, ik: true, objects: true, mac: Boolean(mac) }
  forceShadow = true
  dirty = true
}

/** Glide from where things are drawn to the newest state over about one message interval. */
function settle(now) {
  const t = still.matches ? 1 : clamp((now - arrived) / 42, 0, 1)
  for (let i = 0; i < order.length; i++) {
    const part = order[i]
    part.now.at.lerpVectors(part.from.at, part.to.at, t)
    part.now.turn.slerpQuaternions(part.from.turn, part.to.turn, t)
    part.matrix.compose(part.now.at, part.now.turn, _one)
    if (part.root) part.root.matrix.copy(part.matrix)
  }
  if (caps.ik) state.tip.lerpVectors(tipFrom, tipTo, t)
  if (mac) pressKeys()
  if (t === 1) moving = false
}

function pressKeys() {
  const macPart = parts.get('mac')
  if (!macPart || !mac.keyParts) return
  const baseEl = macPart.matrix.elements
  let baseMoved = false
  for (let i = 0; i < 16; i++) {
    if (Math.abs(baseEl[i] - mac.lastBase[i]) > 1e-7 || Number.isNaN(mac.lastBase[i])) {
      baseMoved = true
      mac.lastBase[i] = baseEl[i]
    }
  }
  _m0.copy(macPart.matrix).invert()
  const { keys, keyParts, down, prevTravel } = mac
  let rest = -Infinity
  for (let i = 0; i < keys.length; i++) {
    const kp = keyParts[i]
    if (!kp) continue
    const z = _m1.copy(_m0).multiply(kp.matrix).elements[14]
    down[i] = z
    if (z > rest) rest = z
  }
  for (let i = 0; i < keys.length; i++) {
    const kp = keyParts[i]
    if (!kp) continue
    const travel = rest - down[i]
    if (baseMoved || travel > 1e-5 || prevTravel[i] > 1e-5) {
      const deep = clamp(travel / 0.0006, 0, 1)
      // Real travel is 1 mm. Show a little more, and light the cap, so it reads from across the desk.
      _m1.makeTranslation(0, 0, -0.7 * travel).premultiply(kp.matrix)
      mac.caps.setMatrixAt(keys[i].id, _m1)
      mac.caps.setColorAt(keys[i].id, _c0.setScalar(1 + 3 * deep))
      prevTravel[i] = travel
    }
  }
}

// ---- Server

let socket, retry = 400
const send = msg => { if (socket?.readyState === 1) socket.send(JSON.stringify(msg)) }
/** While dragging, say the same thing only once. */
const stream = msg => { const text = JSON.stringify(msg); if (drag.sent !== text) { drag.sent = text; send(msg) } }
const mm = (...v) => v.map(x => Math.round(x * 1e4) / 10)

function connect() {
  socket = new WebSocket(new URL('ws?fmt=bin', location.href.replace(/^http/, 'ws')))
  socket.binaryType = 'arraybuffer'
  socket.onopen = () => { retry = 400; root.classList.remove('lost'); say() }
  socket.onclose = () => {
    root.classList.add('lost')
    drag = null
    $('carry')?.remove()
    if (currentProject) wantedProject = currentProject
    say()
    setTimeout(connect, retry)
    retry = Math.min(retry * 1.6, 3000)
  }
  socket.onmessage = async ({ data }) => {
    if (data instanceof ArrayBuffer) {
      const dv = new DataView(data)
      const v = dv.getUint32(0, true)
      const nBodies = dv.getUint32(4, true)
      const p = new Float32Array(data, 8, 7 * nBodies)
      const metaOff = 8 + 28 * nBodies
      const metaLen = dv.getUint32(metaOff, true)
      const meta = JSON.parse(decoder.decode(new Uint8Array(data, metaOff + 4, metaLen)))
      if (scene?.v === v) onState(meta, p)
      else if (loadingV === v) bufferedState = { v, meta, p }
      return
    }
    const msg = JSON.parse(data)
    if (msg.t === 'scene') {
      if (wantedProject && msg.project && wantedProject !== msg.project && msg.projects?.some(p => p.id === wantedProject)) {
        const pick = wantedProject
        wantedProject = null
        send({ t: 'select', project: pick })
        return
      }
      wantedProject = null
      const seq = ++loadSeq
      loadingV = msg.v
      bufferedState = null
      scene = null
      const proj = msg.project ?? 'talon'
      const isNewProject = proj !== loadedProject
      const nextMeshes = await loadMeshes(msg, isNewProject ? new Map() : loaded)
      if (seq !== loadSeq) {
        if (isNewProject) for (const g of nextMeshes.values()) g.dispose()
        return
      }
      if (isNewProject) {
        if (pendingMeshes && pendingMeshes !== loaded) {
          for (const g of pendingMeshes.values()) g.dispose()
        }
        pendingMeshes = nextMeshes
      }
      scene = msg
      if (bufferedState?.v === msg.v) {
        const b = bufferedState
        bufferedState = null
        onState(b.meta, b.p)
      }
    } else if (msg.t === 'state') {
      if (scene?.v === msg.v) onState(msg, msg.p)
      else if (loadingV === msg.v) bufferedState = { v: msg.v, meta: msg, p: msg.p }
    }
  }
}

function onState(meta, p) {
  const firstEver = !live
  const proj = scene.project ?? 'talon'
  const switched = proj !== currentProject
  if (live !== scene) {
    const known = switched ? new Set() : new Set(parts.keys())
    if (switched) {
      if (!firstEver) teardownProject()
      if (pendingMeshes) { loaded = pendingMeshes; pendingMeshes = null }
      currentProject = proj
      loadedProject = proj
      updateUrl(proj)
    }
    build(scene, p)
    if (switched || firstEver) {
      setupProjectUI()
      fitProjectView(true)
      root.classList.add('ready')
    } else {
      syncOptions()
      if (scene.joints.length !== rows.length) makeJoints()
    }
    if (!switched) {
      const fresh = [...parts.keys()].find(n => !known.has(n) && parts.get(n).kind === 'object')
      if (fresh && drag?.asked && drag.kind === 'carry') {
        hold(parts.get(fresh))
        if (drag.let) { pulls.object(); release() }
      }
    }
  }

  settle(performance.now())
  for (let i = 0; i < order.length; i++) {
    const part = order[i], o = 7 * i
    part.from.at.copy(part.now.at)
    part.from.turn.copy(part.now.turn)
    part.to.at.set(p[o], p[o + 1], p[o + 2])
    part.to.turn.set(p[o + 4], p[o + 5], p[o + 6], p[o + 3])
    if (!moving && (part.from.at.distanceToSquared(part.to.at) > 1e-11 || Math.abs(part.from.turn.dot(part.to.turn)) < 1 - 1e-9)) {
      moving = true
    }
  }

  const tipArr = meta.tip
  if (Array.isArray(tipArr) && tipArr.length === 3) {
    if (firstEver || switched) {
      tipTo.fromArray(tipArr).divideScalar(1000)
      tipFrom.copy(tipTo)
      state.tip.copy(tipTo)
    } else {
      tipFrom.copy(state.tip)
      tipTo.fromArray(tipArr).divideScalar(1000)
    }
  }

  const typed = meta.typed ?? ''
  if (typed !== state.typed) { mac?.show(typed, night.matches); dirty = true }
  const prevAgent = state.agent ?? ''
  const nextAgent = meta.agent ?? ''
  state = {
    q: meta.q ?? [],
    cmd: meta.cmd ?? meta.q ?? [],
    tip: state.tip,
    load: meta.load,
    typed,
    agent: nextAgent,
    reach: meta.reach ?? true,
    warn: meta.warn ?? [],
  }
  arrived = performance.now()
  if (prevAgent !== nextAgent) say()
  if (nextAgent || typed) changed()
  showWarn()
  showJoints()
  if (switched || firstEver) {
    settle(performance.now())
    forceShadow = true
    dirty = true
  }
}

function updateUrl(proj) {
  const url = new URL(location.href)
  if (url.searchParams.get('project') !== proj) {
    url.searchParams.set('project', proj)
    history.replaceState(null, '', url)
  }
  const info = live?.projects?.find(p => p.id === proj) ?? scene?.projects?.find(p => p.id === proj)
  document.title = info ? `${info.name} — Deskworld` : 'Deskworld'
}

function say() {
  $('line').textContent = root.classList.contains('lost') ? 'Lost the simulator. Reconnecting…' : state.agent ?? ''
}

function showWarn() {
  const w = $('warn'), list = Array.isArray(state.warn) ? state.warn.filter(Boolean) : state.warn ? [String(state.warn)] : []
  if (!list.length) { w.hidden = true; return }
  w.textContent = list.join(' · ')
  w.hidden = false
}

function changed() { $('reset').hidden = false }

// ---- Project Switcher, Options, Poses, Cameras

function selectProject(id) {
  if (!id || id === currentProject) return
  for (const b of $('projects').children) {
    const on = b.dataset.id === id
    b.classList.toggle('active', on)
    b.setAttribute('aria-selected', on)
  }
  const url = new URL(location.href)
  url.searchParams.set('project', id)
  history.replaceState(null, '', url)
  send({ t: 'select', project: id })
}

function makeProjects() {
  const wrap = $('projects'), list = live.projects ?? []
  wrap.innerHTML = ''
  wrap.hidden = list.length < 2
  for (const p of list) {
    const b = document.createElement('button')
    b.type = 'button'
    b.role = 'tab'
    b.dataset.id = p.id
    b.textContent = p.name
    if (p.subtitle) b.title = p.subtitle
    const on = p.id === currentProject
    b.classList.toggle('active', on)
    b.setAttribute('aria-selected', on)
    b.onclick = () => selectProject(p.id)
    wrap.append(b)
  }
}

function makeOptions() {
  const wrap = $('options'), list = live.options ?? []
  wrap.innerHTML = ''
  wrap.hidden = !list.length
  for (const opt of list) {
    const b = document.createElement('button')
    b.type = 'button'
    b.dataset.key = opt.key
    b.textContent = opt.label || pretty(opt.key)
    b.setAttribute('aria-pressed', Boolean(opt.value))
    b.onclick = () => {
      const next = b.getAttribute('aria-pressed') !== 'true'
      b.setAttribute('aria-pressed', next)
      send({ t: 'option', key: opt.key, value: next })
      changed()
    }
    wrap.append(b)
  }
}

function syncOptions() {
  const map = new Map((live?.options ?? []).map(o => [o.key, Boolean(o.value)]))
  for (const b of $('options').children) {
    if (map.has(b.dataset.key)) b.setAttribute('aria-pressed', map.get(b.dataset.key))
  }
}

function setActivePose(name) {
  activePose = name
  for (const b of $('poses').children) b.classList.toggle('active', b.dataset.pose === name)
}

function setActiveCam(name) {
  activeCam = name
  for (const b of $('cameras').children) b.classList.toggle('active', b.dataset.cam === name)
}

function makeBar() {
  const bar = $('bar'), posesEl = $('poses'), camsEl = $('cameras'), sep = $('bar-sep')
  const poses = live.poses ?? [], cams = live.cameras ?? []
  posesEl.innerHTML = ''
  camsEl.innerHTML = ''
  for (const name of poses) {
    const b = document.createElement('button')
    b.type = 'button'
    b.dataset.pose = name
    b.textContent = pretty(name)
    b.onclick = () => {
      setActivePose(name)
      send({ t: 'pose', name })
      changed()
    }
    posesEl.append(b)
  }
  for (const cam of cams) {
    const b = document.createElement('button')
    b.type = 'button'
    b.dataset.cam = cam.name
    b.textContent = cam.label || pretty(cam.name)
    b.onclick = () => goCamera(cam)
    camsEl.append(b)
  }
  posesEl.hidden = !poses.length
  camsEl.hidden = !cams.length
  sep.hidden = !(poses.length && cams.length)
  bar.hidden = !(poses.length || cams.length)
  root.classList.toggle('no-bar', bar.hidden)
}

function setupProjectUI() {
  $('reset').hidden = true
  $('plus').hidden = !(caps.objects && live.kinds?.length)
  openShapes(false)
  marks.hidden = !caps.ik
  if (!caps.ik) marks.classList.remove('on', 'near', 'held', 'far')
  makeProjects()
  makeOptions()
  makeJoints()
  makeShapes()
  makeBar()
  showWarn()
  say()
}

// ---- Joints

let rows = []
function formatJointValue(v, joint) {
  const span = Math.abs(joint.max - joint.min)
  const unit = joint.unit === 'deg' ? '°' : joint.unit === 'mm' ? ' mm' : joint.unit ? ` ${joint.unit}` : ''
  const num = span <= 5 ? Math.round(v * 10) / 10 : (Math.round(v) || 0)
  const abs = span <= 5 ? Math.abs(num).toFixed(1) : String(Math.abs(num))
  return { num, text: `${num < 0 ? '−' : ''}${abs}${unit}` }
}

function makeJoints() {
  const panel = $('joints')
  panel.innerHTML = ''
  rows = []
  const joints = live.joints ?? []
  const grouped = joints.length > 6
  panel.classList.toggle('grouped', grouped)
  jointsCollapsed = grouped && size.x <= 640
  panel.classList.toggle('collapsed', jointsCollapsed)

  let container = panel
  if (grouped) {
    const toggle = document.createElement('button')
    toggle.type = 'button'
    toggle.className = 'joints-toggle'
    const updateToggle = () => {
      toggle.setAttribute('aria-expanded', !jointsCollapsed)
      toggle.innerHTML = `<span>Joints ${jointsCollapsed ? '▸' : '▾'}</span><small>${joints.length}</small>`
    }
    updateToggle()
    toggle.onclick = () => {
      jointsCollapsed = !jointsCollapsed
      panel.classList.toggle('collapsed', jointsCollapsed)
      updateToggle()
    }
    container = document.createElement('div')
    container.className = 'joints-scroll'
    panel.append(toggle, container)
  }

  let lastGroup = null
  joints.forEach((joint, i) => {
    if (grouped && joint.group && joint.group !== lastGroup) {
      lastGroup = joint.group
      const heading = document.createElement('div')
      heading.className = 'joint-group'
      heading.textContent = pretty(joint.group)
      container.append(heading)
    }
    const el = document.createElement('div')
    const label = joint.label || LABELS[joint.name] || pretty(joint.name)
    el.className = 'joint'
    el.innerHTML = '<span></span><b></b><i></i>'
    el.firstChild.textContent = label
    for (const [k, v] of Object.entries({
      role: 'slider', tabindex: 0, 'aria-label': label,
      'aria-valuemin': Math.round(joint.min), 'aria-valuemax': Math.round(joint.max),
    })) el.setAttribute(k, v)

    const row = { el, joint, value: el.children[1], until: 0 }
    const set = v => {
      row.wanted = clamp(v, joint.min, joint.max)
      row.until = performance.now() + 700
      setActivePose(null)
      send({ t: 'joint', i, v: row.wanted })
      changed()
      showJoints()
    }
    const base = () => row.until > performance.now() ? row.wanted : (state.cmd[i] ?? state.q[i] ?? 0)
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
      const span = Math.abs(joint.max - joint.min), unitStep = span <= 5 ? 0.1 : 1
      if (step) set((span <= 5 ? base() : Math.round(base())) + step * unitStep * (e.shiftKey ? 10 : 1))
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
      input.value = text ?? formatJointValue(base(), joint).num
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
    container.append(el)
    rows.push(row)
  })
}

function showJoints() {
  const now = performance.now()
  for (let i = 0; i < rows.length; i++) {
    const { el, joint, value, until, wanted } = rows[i]
    const v = now < until ? wanted : state.q[i]
    if (v == null || !Number.isFinite(v)) continue
    const { num, text } = formatJointValue(v, joint)
    if (value.textContent === text) continue
    value.textContent = text
    el.setAttribute('aria-valuenow', num)
    el.setAttribute('aria-valuetext', text)
    const denom = joint.max - joint.min
    el.style.setProperty('--at', denom ? clamp((v - joint.min) / denom, 0, 1) : 0)
  }
}

/** Light one body and its joint row. */
let lit = -1, litBody = null
function setBodyGlow(name, on) {
  if (!name) return
  const p = parts.get(name)
  if (!p?.root) return
  p.root.traverse(o => {
    if (o.material?.emissive) {
      if (on) o.material.emissive.setRGB(0.008, 0.09, 0.03)
      else o.material.emissive.setRGB(0, 0, 0)
    }
  })
}

function glow(i) {
  if (i === lit) return
  if (lit >= 0) rows[lit]?.el.classList.remove('lit')
  setBodyGlow(litBody, false)
  lit = i
  litBody = i >= 0 ? (live?.joints?.[i]?.body ?? LINKS[i] ?? null) : null
  if (i >= 0) {
    rows[i]?.el.classList.add('lit')
    setBodyGlow(litBody, true)
  }
  dirty = true
}

// ---- Pointing

const pointer = { x: -1e4, y: -1e4, shift: false, touch: false, fresh: false }
const caster = new THREE.Raycaster(), size = new Vector2()
const project = (v, out = new Vector2()) => {
  _v3.copy(v).project(camera)
  return out.set((_v3.x + 1) * size.x / 2, (1 - _v3.y) * size.y / 2)
}
const aim = () => {
  _v2a.set(2 * pointer.x / size.x - 1, 1 - 2 * pointer.y / size.y)
  caster.setFromCamera(_v2a, camera)
  return caster.ray
}
const onPlane = (normal, point, out = new Vector3()) => aim().intersectPlane(_plane.setFromNormalAndCoplanarPoint(normal, point), out)

/** Nearest body along a ray, testing the boxes around its pieces. */
function cast(ray, wants) {
  let best = null
  for (let i = 0; i < order.length; i++) {
    const part = order[i]
    if (!part.root || part.isKey || !wants(part)) continue
    _inv.copy(part.matrix).invert()
    const bList = part.boxes
    for (let j = 0; j < bList.length; j++) {
      const b = bList[j]
      _localRay.copy(ray).applyMatrix4(_inv).applyMatrix4(b.into)
      if (!_localRay.intersectBox(b.box, _hit)) continue
      _hit.applyMatrix4(b.out).applyMatrix4(part.matrix)
      const far = _hit.distanceTo(ray.origin)
      if (!best || far < best.far) best = { part, point: _hit.clone(), far }
    }
  }
  return best
}

/** Height of whatever is under a desk point, or null past the edge. */
function under(x, y, z, wants) {
  _ray.origin.set(x, y, z)
  _ray.direction.copy(_down)
  return cast(_ray, wants)?.point.z ?? null
}
const solid = except => part => part.kind !== 'arm' && part.name !== 'lid' && part !== except
const onDesk = p => Boolean(deskBox && p.x > deskBox.x0 && p.x < deskBox.x1 && p.y > deskBox.y0 && p.y < deskBox.y1)

/** What the pointer would grab (or hover-highlight) here. */
function find() {
  if (caps.ik) {
    const tip = project(state.tip, _v2b), dx = pointer.x - tip.x, dy = pointer.y - tip.y, reach = pointer.touch ? 40 : 28
    if (Math.hypot(dx, dy) < reach) return { kind: 'claw', cursor: 'grab', i: -1 }
    if (Math.abs(dx) < 20 && Math.abs(dy) < reach + 24) return { kind: 'claw', tall: true, cursor: 'ns-resize', i: -1 }
  }
  const hit = cast(aim(), () => true)
  if (!hit) return null
  const { part, point } = hit
  if (caps.ik) {
    const i = LINKS.indexOf(part.name)
    if (i >= 4) return { kind: 'claw', cursor: 'grab', i }
    if (i >= 0) return { kind: 'link', cursor: 'grab', i, part, point }
  }
  if (caps.objects && part.kind === 'object') return { kind: 'object', cursor: 'grab', part, point }
  if (caps.mac && mac && part.kind === 'mac') {
    const b = parts.get('mac')
    if (b) {
      const p = _v0.copy(point).applyMatrix4(_m0.copy(b.matrix).invert())
      const turn = part.name === 'mac' && cornerOf(p) < 0.05
      return { kind: turn ? 'turn' : 'mac', cursor: turn ? TURN : 'grab', part: b, point }
    }
  }
  // On hands / non-IK robots, hovering highlights the corresponding joint without hijacking orbit drag.
  if (!caps.ik && live?.joints?.length) {
    const idx = live.joints.findIndex(j => j.body === part.name)
    if (idx >= 0) return { kind: 'hover', cursor: 'default', i: idx }
  }
  return null
}

const cornerOf = p => {
  const boxesMac = parts.get('mac').boxes
  let x = 0, y = 0
  for (const b of boxesMac) { if (b.half) { if (b.half.x > x) x = b.half.x; if (b.half.y > y) y = b.half.y } }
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
  if (what.kind === 'link') drag.spot = what.point.clone().applyMatrix4(_m0.copy(what.part.matrix).invert())
  if (what.kind === 'object') hold(what.part, what.point)
  if (what.kind === 'mac') Object.assign(drag, { off: p.at.clone().sub(what.point), yaw: yawOf(p.turn) })
  if (what.kind === 'turn') Object.assign(drag, { at: p.at.clone(), yaw: yawOf(p.turn), from: Math.atan2(what.point.y - p.at.y, what.point.x - p.at.x) })
  changed()
}
const yawOf = q => 2 * Math.atan2(q.z, q.w)

/** Start moving an object. Without a grabbed point it hangs centred under the pointer. */
function hold(part, point) {
  const at = part.now.at, box = new THREE.Box3().setFromObject(part.root), wide = box.getSize(_v0)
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
  let best = 0
  for (const [a, b] of spots) {
    const z = under(x + a, y + b, 0.5, solid(part)) ?? 0
    if (z > best) best = z
  }
  return best
}

/** Runs once a frame while something is held. */
const pulls = {
  claw() {
    const tall = drag.tall || pointer.shift, goal = drag.goal
    const normal = tall ? camera.getWorldDirection(_v0).setZ(0).normalize() : _up
    if (drag.was !== tall) {
      const p = onPlane(normal, goal, _v1)
      if (!p) return
      drag.off = goal.clone().sub(p)
      drag.was = tall
    }
    const p = onPlane(normal, goal, _v1)?.add(drag.off)
    if (!p || p.distanceTo(goal) > 2) return
    if (tall) goal.z = clamp(p.z, 0.001, 0.62)
    else { goal.x = p.x; goal.y = p.y; goal.clampLength(0, 0.9) }
    stream({ t: 'arm', xyz: mm(goal.x, goal.y, goal.z) })
  },
  link() {
    // Turn the joint by however much brings the grabbed spot back under the pointer.
    const at = _v0.copy(drag.spot).applyMatrix4(drag.part.matrix)
    const axis = _v1.copy(AXES[drag.i]).applyQuaternion(drag.part.now.turn)
    const step = axis.cross(_v2.copy(at).sub(drag.part.now.at)).multiplyScalar(0.01)
    const here = project(at, new Vector2())
    const slope = project(_v2.copy(at).add(step), new Vector2()).sub(here).multiplyScalar(degToRad(1) / 0.01)
    const error = _v2a.set(pointer.x, pointer.y).sub(here), turn = error.dot(slope) / Math.max(slope.lengthSq(), 0.5)
    const { min, max } = live.joints[drag.i]
    stream({ t: 'joint', i: drag.i, v: clamp(state.q[drag.i] + clamp(turn, -25, 25), min, max) })
  },
  object() {
    if (!deskBox) return
    const p = onPlane(_up, _v0.set(0, 0, drag.plane), _v1)?.add(drag.off)
    if (!p) return
    p.x = clamp(p.x, deskBox.x0 - 0.12, deskBox.x1 + 0.12); p.y = clamp(p.y, deskBox.y0 - 0.12, deskBox.y1 + 0.12)
    drag.out = !onDesk(p)
    fade(drag.part, drag.out ? 0.35 : 1)
    drag.at = p.clone()
    stream({ t: 'pull', name: drag.name, xyz: mm(p.x, p.y, floorAt(p.x, p.y, drag) + drag.rest + LIFT) })
  },
  mac() {
    const p = onPlane(_up, drag.point, _v1)?.add(drag.off)
    if (p) stream({ t: 'mac', xy: mm(p.x, p.y), yaw: radToDeg(drag.yaw) })
  },
  turn() {
    const p = onPlane(_up, drag.point, _v1), { at } = drag
    if (p) stream({ t: 'mac', xy: mm(at.x, at.y), yaw: radToDeg(drag.yaw + Math.atan2(p.y - at.y, p.x - at.x) - drag.from) })
  },
  carry() {
    const icon = $('carry')
    if (icon) icon.style.translate = `${pointer.x}px ${pointer.y}px`
    if (performance.now() - drag.asked > 1500) return release()
    const p = onPlane(_up, _v0.set(0, 0, 0), _v1)
    if (drag.asked || !p || !onDesk(p)) return
    drag.asked = performance.now()
    send({ t: 'add', kind: drag.what, xy: mm(p.x, p.y) })
  },
}

function release(cancel) {
  const d = drag
  drag = null
  if (!d) return
  pointer.fresh = true
  dirty = true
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

// On pointermove do NOT unconditionally dirty WebGL — let hover check decide!
const track = e => {
  pointer.x = e.clientX
  pointer.y = e.clientY
  pointer.shift = e.shiftKey
  pointer.touch = e.pointerType === 'touch'
  pointer.fresh = true
}
addEventListener('pointermove', track)
canvas.addEventListener('pointerdown', e => {
  document.activeElement?.blur()
  if (!live) return
  track(e)
  if (drag?.placing) { e.stopImmediatePropagation(); pulls[drag.kind](); return }
  openShapes(false)
  const what = e.button === 0 && find()
  if (!what || what.kind === 'hover') return
  e.stopImmediatePropagation() // not an orbit
  canvas.setPointerCapture(e.pointerId)
  grab(what)
}, true)
addEventListener('pointerup', e => {
  if (!drag) return
  if (drag.placing) {
    const slip = Math.hypot(e.clientX - drag.start.x, e.clientY - drag.start.y) < 6
    if (slip && !drag.picked) { drag.picked = true; return }
    if (drag.kind === 'carry' && drag.asked) { drag.let = true; return }
  }
  release()
})
addEventListener('pointercancel', () => release())
addEventListener('keydown', e => {
  if (e.target?.tagName === 'INPUT') return
  if (e.key === 'Shift') { pointer.shift = true; return }
  if (e.key === 'Escape') { if (drag?.placing) release(true); openShapes(false) }
  if (e.key.toLowerCase() === 'r' && !e.metaKey && !e.ctrlKey && !e.altKey) reset()
})
addEventListener('keyup', e => { if (e.key === 'Shift') pointer.shift = false })

function reset() {
  release(true)
  setActivePose(null)
  send({ t: 'reset' })
  $('reset').hidden = true
}
$('reset').onclick = reset

// ---- Adding (Talon objects)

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
  const wrap = $('shapes')
  wrap.innerHTML = ''
  if (!caps.objects || !live.kinds?.length) return
  for (const kind of live.kinds) {
    const b = document.createElement('button')
    b.type = 'button'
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
    b.onclick = e => { if (!e.detail) { send({ t: 'add', kind, xy: [230, -190] }); changed() } }
    wrap.append(b)
  }
}
function openShapes(open) {
  $('shapes').hidden = !open
  $('plus').setAttribute('aria-expanded', open)
}
$('plus').onclick = () => openShapes($('shapes').hidden)

// ---- Marks over the picture (Talon IK claw)

function drawMarks() {
  if (!caps.ik) return
  const tip = project(state.tip, _v2b), far = drag?.kind === 'claw' && !state.reach
  const near = !drag && !state.agent && Math.hypot(pointer.x - tip.x, pointer.y - tip.y) < 90
  marks.classList.toggle('on', !used && !drag && !state.agent)
  marks.classList.toggle('near', near)
  marks.classList.toggle('held', drag?.kind === 'claw')
  marks.classList.toggle('far', far)
  $('ring').setAttribute('transform', `translate(${tip.x} ${tip.y})`)
  if (drag?.kind === 'claw') {
    const z = under(state.tip.x, state.tip.y, state.tip.z, p => p.kind !== 'arm')
    const foot = _v0.copy(state.tip).setZ(z ?? 0), low = project(foot, new Vector2())
    const away = low.distanceTo(tip) > 26 ? low.clone().sub(tip).setLength(24).add(tip) : low
    $('drop').setAttribute('d', `M${away.x} ${away.y}L${low.x} ${low.y}`)
    let path = ''
    if (z !== null) {
      for (let i = 0; i < 24; i++) {
        _v1.set(foot.x + Math.cos(i * Math.PI / 12) * 0.007, foot.y + Math.sin(i * Math.PI / 12) * 0.007, foot.z)
        const pt = project(_v1, _v2a)
        path += `${i ? 'L' : 'M'}${pt.x} ${pt.y}`
      }
      path += 'Z'
    }
    $('spot').setAttribute('d', path)
  }
  const want = far && project(drag.goal, _v2a)
  if (want && want.distanceTo(tip) > 30) {
    const d = want.distanceTo(tip)
    $('wish').setAttribute('d', `M${want.x} ${want.y}h.01M${want.x} ${want.y}L${tip.x + (want.x - tip.x) * 24 / d} ${tip.y + (want.y - tip.y) * 24 / d}`)
  } else {
    $('wish').setAttribute('d', '')
  }
}

// ---- Camera, Framing, Orbit & Shadow Fit

const orbit = new OrbitControls(camera, canvas)
const DEFAULT_FROM = new Vector3(0.7, -0.86, 0.58).normalize()
const DEFAULT_CENTRE = new Vector3(0.21, -0.02, 0.15)
const DEFAULT_EXTENT = [[-0.1, -0.03, 0.36], [0, 0, 0.38], [0.12, 0.27, 0.25], [0.48, 0.27, 0.25], [0.48, -0.07, 0], [0.33, -0.22, 0], [0.16, -0.22, 0], [-0.038, -0.3, 0]]
let targetBounds = { min: new Vector3(-0.1, -0.3, 0), max: new Vector3(0.9, 0.3, 0.4) }
let flight = null, homeAt = 1.6, homePos = DEFAULT_FROM.clone().multiplyScalar(1.6).add(DEFAULT_CENTRE), homeTarget = DEFAULT_CENTRE.clone()

Object.assign(orbit, {
  enableDamping: !still.matches, dampingFactor: 0.12,
  minDistance: 0.3, maxDistance: 3.6, minPolarAngle: 0.05, maxPolarAngle: 1.5,
  rotateSpeed: 0.7, zoomSpeed: 0.8,
})
orbit.addEventListener('change', () => {
  const t = orbit.target
  _v0.copy(t)
  t.set(
    clamp(t.x, targetBounds.min.x, targetBounds.max.x),
    clamp(t.y, targetBounds.min.y, targetBounds.max.y),
    clamp(t.z, targetBounds.min.z, targetBounds.max.z),
  )
  camera.position.add(_v1.copy(t).sub(_v0))
  dirty = true
})
orbit.addEventListener('start', () => { flight = null; setActiveCam(null) })

const isDeskLayout = () => Boolean(caps.desk && caps.mac)

/** Compute bounding center & radius for shadow frustum and orbit bounds. */
function projectBounds() {
  const center = live?.center?.length === 3 ? new Vector3(...live.center) : DEFAULT_CENTRE.clone()
  const pts = live?.extent?.length ? live.extent : DEFAULT_EXTENT
  let r = 0
  for (const pt of pts) {
    const d = _v0.set(pt[0], pt[1], pt[2]).distanceTo(center)
    if (d > r) r = d
  }
  return { center, radius: Math.max(r, 0.16) }
}

/** Choose Talon's responsive distance & viewOffset so the arm and laptop sit clear of readouts. */
function frameDesk() {
  const narrow = size.x <= 640, pad = narrow ? { l: 10, r: 10, t: 70, b: 165 } : { l: 190, r: 70, t: 64, b: 74 }
  const probe = camera.clone()
  probe.clearViewOffset()
  const extent = narrow ? DEFAULT_EXTENT.slice(0, -1) : DEFAULT_EXTENT
  for (homeAt = 0.6; homeAt < 3.5; homeAt += 0.02) {
    probe.position.copy(DEFAULT_FROM).multiplyScalar(homeAt).add(DEFAULT_CENTRE)
    probe.lookAt(DEFAULT_CENTRE)
    probe.updateMatrixWorld()
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity
    for (const c of extent) {
      const p = _v0.set(c[0], c[1], c[2]).project(probe)
      const sx = (p.x + 1) * size.x / 2, sy = (1 - p.y) * size.y / 2
      if (sx < x0) x0 = sx; if (sx > x1) x1 = sx
      if (sy < y0) y0 = sy; if (sy > y1) y1 = sy
    }
    if (x1 - x0 > size.x - pad.l - pad.r || y1 - y0 > size.y - pad.t - pad.b) continue
    camera.setViewOffset(size.x, size.y, (x0 + x1 - size.x - pad.l + pad.r) / 2, (y0 + y1 - size.y - pad.t + pad.b) / 2, size.x, size.y)
    break
  }
  homePos.copy(DEFAULT_FROM).multiplyScalar(homeAt).add(DEFAULT_CENTRE)
  homeTarget.copy(DEFAULT_CENTRE)
}

function fitProjectView(instant = false) {
  if (!live) return
  const { center, radius } = projectBounds()
  const wide = isDeskLayout()

  // Tighten or widen directional shadow frustum for crisp shadows on both 1.2 m desk and 0.25 m hands.
  light.fit(wide ? [0.25, 0, 0.08] : center, wide ? Math.max(radius, 0.8) : radius * 1.15)

  // Configure near plane & orbit bounds for project scale.
  if (wide) {
    camera.near = 0.03; camera.far = 12
    orbit.minDistance = 0.3; orbit.maxDistance = 3.6; orbit.maxPolarAngle = 1.45
    targetBounds = { min: new Vector3(-0.1, -0.3, 0), max: new Vector3(0.9, 0.3, 0.4) }
    camera.updateProjectionMatrix()
    frameDesk()
  } else {
    camera.near = 0.01; camera.far = 10
    orbit.minDistance = Math.max(0.08, radius * 0.45)
    orbit.maxDistance = Math.max(1.4, radius * 7)
    orbit.maxPolarAngle = 1.65
    const pad = Math.max(radius * 1.4, 0.25)
    targetBounds = {
      min: new Vector3(center.x - pad, center.y - pad, Math.min(-0.05, center.z - pad)),
      max: new Vector3(center.x + pad, center.y + pad, center.z + pad * 1.2),
    }
    camera.clearViewOffset()
    camera.updateProjectionMatrix()
    const cam0 = live.cameras?.[0]
    if (cam0?.pos && cam0?.target) {
      homePos.set(...cam0.pos)
      homeTarget.set(...cam0.target)
      // Pull back gently on narrow portrait screens so the hand fits comfortably.
      if (size.x < size.y) {
        const aspectBoost = clamp(size.y / size.x * 0.72, 1, 1.55)
        homePos.sub(homeTarget).multiplyScalar(aspectBoost).add(homeTarget)
      }
      homeAt = homePos.distanceTo(homeTarget)
    } else {
      homeTarget.copy(center)
      homeAt = radius * 3.2
      homePos.copy(DEFAULT_FROM).multiplyScalar(homeAt).add(center)
    }
  }
  const cam0 = live.cameras?.[0]
  setActiveCam(cam0?.name ?? null)
  flyTo(homePos, homeTarget, instant)
}

function goCamera(cam) {
  if (!cam) return
  setActiveCam(cam.name)
  if (isDeskLayout() && cam.name === 'home') {
    frameDesk()
    flyTo(homePos, homeTarget, false)
    return
  }
  camera.clearViewOffset()
  camera.updateProjectionMatrix()
  const pos = _v0.set(...cam.pos)
  const tgt = _v1.set(...cam.target)
  if (!isDeskLayout() && size.x < size.y) {
    const aspectBoost = clamp(size.y / size.x * 0.72, 1, 1.55)
    pos.sub(tgt).multiplyScalar(aspectBoost).add(tgt)
  }
  flyTo(pos, tgt, false)
}

function goHome(now) {
  const cam0 = live?.cameras?.[0]
  setActiveCam(cam0?.name ?? null)
  if (isDeskLayout()) frameDesk()
  else { camera.clearViewOffset(); camera.updateProjectionMatrix() }
  flyTo(homePos, homeTarget, now)
}

function flyTo(pos, target, instant) {
  if (instant || still.matches) {
    flight = null
    camera.position.copy(pos)
    orbit.target.copy(target)
    orbit.update()
    dirty = true
  } else {
    flight = {
      t: performance.now(),
      a: camera.position.clone(), b: pos.clone(),
      c: orbit.target.clone(), d: target.clone(),
    }
    dirty = true
  }
}

function fly(now) {
  const u = clamp((now - flight.t) / 600, 0, 1), s = u * u * (3 - 2 * u)
  orbit.target.lerpVectors(flight.c, flight.d, s)
  camera.position.lerpVectors(flight.a, flight.b, s)
  dirty = true
  if (u === 1) flight = null
}

canvas.addEventListener('dblclick', () => { if (live && !find()) goHome() })

function resize() {
  size.set(innerWidth, innerHeight)
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
  renderer.setSize(size.x, size.y, false)
  camera.aspect = size.x / size.y
  camera.updateProjectionMatrix()
  const atHome = !live || Math.abs(camera.position.distanceTo(orbit.target) - homeAt) < 0.04
  if (!live || isDeskLayout()) {
    frameDesk()
    if (atHome) flyTo(homePos, homeTarget, true)
  } else if (atHome && live.cameras?.[0]?.pos && live.cameras?.[0]?.target) {
    homePos.set(...live.cameras[0].pos)
    homeTarget.set(...live.cameras[0].target)
    if (size.x < size.y) {
      const aspectBoost = clamp(size.y / size.x * 0.72, 1, 1.55)
      homePos.sub(homeTarget).multiplyScalar(aspectBoost).add(homeTarget)
    }
    homeAt = homePos.distanceTo(homeTarget)
    flyTo(homePos, homeTarget, true)
  }
  dirty = true
}

function theme() {
  light(night.matches)
  mac?.show(state.typed, night.matches)
  forceShadow = true
  dirty = true
}

// ---- Main Frame Loop

function tick(now) {
  requestAnimationFrame(tick)
  if (!live) return
  if (flight) fly(now)
  orbit.update()

  let shadowDue = forceShadow
  if (moving) {
    settle(now)
    dirty = true
    if (!moving) shadowDue = true // final crisp shadow pass when motion stops
    else if (now - lastShadow >= 33) shadowDue = true // throttle continuous shadows to <=30 Hz
  }

  if (drag) {
    pulls[drag.kind]()
    dirty = true
  }
  if (settling.size) setDown(now)

  // Idle hover picking throttled to ~20 Hz; NEVER triggers WebGL render unless glow() actually changes!
  if (pointer.fresh && !drag && !pointer.touch) {
    if (dirty || now - lastHover >= 50) {
      lastHover = now
      pointer.fresh = false
      const over = document.elementFromPoint(pointer.x, pointer.y) === canvas && find()
      canvas.style.cursor = over?.cursor ?? 'default'
      if (!document.querySelector('.joint:hover')) {
        glow(over && over.i >= 0 ? over.i : rows.findIndex(r => r.el === document.activeElement))
      }
      if (caps.ik) drawMarks()
    }
  }
  if (drag) {
    canvas.style.cursor = drag.kind === 'carry' ? 'none' : drag.tall ? 'ns-resize' : drag.kind === 'turn' ? TURN : 'grabbing'
  }

  if (!(shadowDue || dirty)) return
  camera.updateMatrixWorld()
  if (shadowDue) {
    contact?.update(renderer, stage)
    renderer.shadowMap.needsUpdate = true
    lastShadow = now
    forceShadow = false
  }
  renderer.render(stage, camera)
  if (caps.ik) drawMarks()
  dirty = false
}

addEventListener('resize', resize)
night.addEventListener('change', theme)
resize()
theme()
connect()
requestAnimationFrame(tick)
