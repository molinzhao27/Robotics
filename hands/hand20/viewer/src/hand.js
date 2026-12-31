// ---- The hand: kinematics, instanced parts, layers and the open joint.

const LAYER_LIFT = { cover: 118, wiring: 62, structure: 0, drive: -74 }
const STACK = { ear_screw: -38, seat: -21, contacts: 0, stator: 0, rotor: 8, adapter: 18, arm: 29, rotor_screw: 46 }
const COVER_IDS = ['balanced', 'organic', 'mechanical']

const joints = SPEC.skeleton.joints.map(j => ({
  ...j, T: new Matrix4().fromArray(j.origin), D: new Matrix4().fromArray(j.drive), a: new Vector3(...j.axis),
}))
const jointByName = Object.fromEntries(joints.map(j => [j.name, j]))

/** World from link for every link. The same chain as handcad/skeleton.py. */
function solve(q, into = {}) {
  into.palm ||= new Matrix4()
  const turn = new Matrix4()
  for (const j of joints) {
    into[j.name] ||= new Matrix4()
    into[j.name].multiplyMatrices(into[j.parent], j.T).multiply(turn.makeRotationAxis(j.a, q[j.name] * Math.PI / 180))
  }
  return into
}

function fingertips(q) {
  const F = solve(q)
  return Object.fromEntries(SPEC.skeleton.digits.map(d => {
    const lastJoint = joints.filter(j => j.digit === d).at(-1).name
    return [d, new Vector3(0, SPEC.skeleton.lengths[d][2], 0).applyMatrix4(F[lastJoint]).toArray()]
  }))
}

/** On Slim, the nails of Seam and Pearl are shown whiter than their near-white skins, so their edges read. Shading only. */
const satinNail = p => SPEC.profile === 'slim' && p.f === 'nail' && ['balanced', 'organic'].includes(p.y.split('@')[0])
/** Warm white structural presenting finish driven by tools/white_finish/role_map.py (`p.ws === 1`).
 *  Matches plate_*_dip_cup soft warm white (#E6E5E0); actuator cans, fasteners, pads, PCBs, insulators, looms/wires stay faithful. */
const WHITE_STRUCTURE_COLOR = '#E6E5E0'
const isWhiteStructure = p => p.y === 'mechanism' && !!p.ws

function createHand(stage) {
  let finishMode = 'white'
  const parts = SPEC.parts.map((p, id) => {
    const ws = isWhiteStructure(p)
    const eng = new Color(satinNail(p) ? '#FEFEFD' : p.c)
    const white = new Color(WHITE_STRUCTURE_COLOR)
    return {
      ...p, id, ws, ef: p.ef || p.f, f: ws ? 'present' : satinNail(p) ? 'satin' : p.f, T: p.t ? new Matrix4().fromArray(p.t) : null, look: p.y.split('@')[0], cover: COVER_IDS.includes(p.y.split('@')[0]), mode: 'hide', tint: '',
      slot: null, matrix: new Matrix4(), engColor: eng, whiteColor: white, base: (ws ? white : eng).clone(),
    }
  })
  const reveal = new THREE.Plane(new Vector3(.16, -1, .2).normalize(), 1e4)
  const batches = [], geometries = new Map(), frames = {}, loaded = {}
  let wireRig = null
  const q = Object.fromEntries(joints.map(j => [j.name, 0]))
  const state = { layers: 0, open: null, openness: 0, alone: null }
  const ghostDepth = new THREE.MeshBasicMaterial({ colorWrite: false, transparent: true, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 })
  const ghostColor = new THREE.MeshStandardMaterial({ color: '#aab4b8', roughness: .9, transparent: true, opacity: .1, depthWrite: false })
  ghostColor.onBeforeCompile = s => { s.fragmentShader = '#define STUDIO_DIFFUSE 1.\n' + s.fragmentShader }

  function ghostOf(batch, material, order) {
    // A second draw list over the same buffers and transforms (three r187).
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

  function assemble(layer) {
    const group = new THREE.Group()
    const listAll = parts.filter(p => p.y === layer && p.m >= 0)
    // Each presentation group keeps the original material it will recover in Engineering.
    // Never pool a warm-white link with actuator hardware made from the same alloy.
    const key = p => p.ws ? 'present/' + p.ef : p.f
    const byFinish = Map.groupBy ? Map.groupBy(listAll, key) : listAll
      .reduce((m, p) => m.set(key(p), [...m.get(key(p)) || [], p]), new Map())
    for (const list of byFinish.values()) {
      const finish = list[0].ws ? 'present' : list[0].f
      const used = [...new Set(list.map(p => p.m))]
      const sum = key => used.reduce((n, i) => n + SPEC.meshes[i][key], 0)
      const cover = COVER_IDS.includes(layer.split('@')[0])
      const batch = new THREE.BatchedMesh(list.length, sum('v'), sum('i'), studioMaterial(finish, cover ? reveal : null))
      if (finish === 'present') applyPresentMaterial(batch.material, finishMode, list[0].ef)
      batch.perObjectFrustumCulled = batch.sortObjects = batch.frustumCulled = false
      batch.castShadow = batch.receiveShadow = true
      const ids = new Map(used.map(i => {
        const g = geometries.get(i), id = batch.addGeometry(g)
        return [i, id]
      }))
      batch.userData = { parts: list }
      for (const p of list) {
        const id = batch.addInstance(ids.get(p.m))
        p.slot = { batch, id }
        batch.setColorAt(id, p.base)
        batch.setVisibleAt(id, false)
      }
      const depth = ghostOf(batch, ghostDepth, 5), color = ghostOf(batch, ghostColor, 6)
      color.userData.host = batch
      batch.userData.ghosts = [depth, color]
      group.add(batch, depth, color)
      batches.push(batch)
    }
    stage.scene.add(group)
    for (const p of parts) if (p.y === layer) geometries.delete(p.m)
    if (state.alone) trim()
  }

  async function load(layer) {
    return loaded[layer] ||= (async () => {
      const data = await inflate('geo-' + layer)
      for (let i = 0; i < SPEC.meshes.length; i++) if (SPEC.meshes[i].chunk === layer) geometries.set(i, decodeMesh(SPEC.meshes[i], data))
      assemble(layer)
      if (layer === 'mechanism' && SPEC.wireRig && !wireRig) {
        const wdata = await inflate('geo-wirerig')
        wireRig = createWireRig(SPEC.wireRig, wdata, parts, stage)
        const depth = ghostOf(wireRig.batch, ghostDepth, 5), color = ghostOf(wireRig.batch, ghostColor, 6)
        color.userData.host = wireRig.batch
        wireRig.batch.userData.ghosts = [depth, color]
        stage.scene.add(wireRig.batch, depth, color)
        batches.push(wireRig.batch)
      }
      place()
    })()
  }

  // One fingertip on its own: its bone lies level, distal to the right and the back of the finger up.
  const LEVEL = new Matrix4().makeBasis(new Vector3(0, 0, 1), new Vector3(1, 0, 0), new Vector3(0, 1, 0)).setPosition(-14, 90, 0)
  const root = new Matrix4()
  /** `alone` is { joint, box }. A one-piece skin is cut by the box, never reshaped. */
  function setAlone(alone) {
    if (state.alone?.joint === alone?.joint && state.alone?.box === alone?.box) return
    state.alone = alone
    trim()
    place()
  }
  function trim() {
    const b = state.alone?.box, [lo, hi] = b || []
    const sides = b ? [[1, 0, 0, 14 - lo[1]], [-1, 0, 0, hi[1] - 14], [0, 1, 0, -90 - lo[2]], [0, -1, 0, 90 + hi[2]], [0, 0, 1, -lo[0]], [0, 0, -1, hi[0]]].map(([x, y, z, c]) => new THREE.Plane(new Vector3(x, y, z), c)) : []
    for (const batch of batches) {
      if (!batch.userData.parts[0].cover || batch.material.clippingPlanes.length === 1 + sides.length && !sides.length) continue
      batch.material.clippingPlanes = [reveal, ...sides]
      batch.material.needsUpdate = true
    }
  }

  const offset = new Vector3(), M = new Matrix4(), axis = new Vector3()
  function place() {
    solve(q, frames)
    if (wireRig) wireRig.update(q)
    const openAxis = state.open && axisOf(state.open, axis)
    if (state.alone) root.copy(frames[state.alone.joint]).invert().premultiply(LEVEL)
    for (const p of parts) {
      if (!p.slot) continue
      if (p.lr !== undefined && wireRig) {
        const j = jointByName[wireRig.bundles[p.lr].joint]
        p.matrix.multiplyMatrices(frames[j.parent], j.D)
      } else {
        p.matrix.copy(frames[p.l])
        if (p.T) p.matrix.multiply(p.T)
      }
      if (state.alone) {
        p.matrix.premultiply(root)
        p.slot.batch.setMatrixAt(p.slot.id, p.matrix)
        continue
      }
      offset.set(0, 0, state.layers * LAYER_LIFT[p.cover ? 'cover' : p.k])
      if (openAxis) {
        const role = p.s.find(s => s[0] === state.open)?.[1]
        // A part as large as the palm frame stays put as context.
        if (role && Math.max(...p.d) < 75) offset.addScaledVector(openAxis, STACK[role] * state.openness)
      }
      const e = p.matrix.elements
      e[12] += offset.x; e[13] += offset.y; e[14] += offset.z
      p.slot.batch.setMatrixAt(p.slot.id, p.matrix)
    }
    stage.touch()
  }

  function axisOf(name, into = new Vector3()) {
    const j = jointByName[name]
    return into.setFromMatrixColumn(M.multiplyMatrices(frames[j.parent], j.D), 0).normalize()
  }
  const originOf = (name, into = new Vector3()) => into.setFromMatrixPosition(frames[name])

  /** A wire is only drawn while it still has the shape it was modelled in. */
  function wireFits(p, pose) {
    const layer = SPEC.wires[pose]
    if (p.y.startsWith('mechanism@')) return p.y === layer
    if (p.lr !== undefined) return (wireRig ? wireRig.bundles[p.lr].valid : false) && !(layer && parts.some(o => o.y === layer && o.n === p.n))
    if (p.y !== 'mechanism') return p.y === layer
    return p.w.every(j => Math.abs(q[j]) < .01) && !(layer && parts.some(o => o.y === layer && o.n === p.n))
  }
  /** Marks wires whose joints have moved. True if that set changed. */
  function checkWires(pose) {
    let changed = false
    for (const p of parts) if (p.w || p.lr !== undefined || p.y.startsWith('mechanism@')) {
      const off = !wireFits(p, pose)
      changed ||= off !== !!p.off
      p.off = off
    }
    return changed
  }
  const missingWires = () => parts.filter(p => p.off && p.y === 'mechanism' && !parts.some(o => (o.w || o.y.startsWith('mechanism@')) && !o.off && o.n === p.n)).length

  /** Per part mode: 'show', 'ghost' or 'hide'. */
  function display(mode, ghost = .1) {
    ghostColor.opacity = ghost
    for (const p of parts) {
      p.mode = p.off ? 'hide' : mode(p)
      if (!p.slot) continue
      const { batch, id } = p.slot
      batch.setVisibleAt(id, p.mode === 'show')
      for (const g of batch.userData.ghosts) g.setVisibleAt(id, p.mode === 'ghost')
    }
    for (const b of batches) {
      b.visible = b.userData.parts.some(p => p.mode === 'show')
      for (const g of b.userData.ghosts) g.visible = b.userData.parts.some(p => p.mode === 'ghost')
    }
    stage.touch()
  }

  const tone = { pick: new Color('#ff8a1f'), hover: new Color('#ffb765') }
  function tint(name, list) {
    const chosen = new Set(list)
    let changed = false
    for (const p of parts) {
      const next = chosen.has(p) ? name : p.tint === name ? '' : p.tint
      if (next === p.tint || (name === 'hover' && p.tint === 'pick')) continue
      p.tint = next
      p.slot?.batch.setColorAt(p.slot.id, next ? tone[next] : p.base)
      changed = true
    }
    if (changed) stage.touch()
  }

  const ray = new THREE.Raycaster()
  function pick(x, y) {
    if (stage.partAt) return stage.partAt(x, y)
    const [w, h] = stage.size
    stage.camera.updateProjectionMatrix()
    ray.setFromCamera(new Vector2(x / w * 2 - 1, 1 - y / h * 2), stage.camera)
    const hits = ray.intersectObjects(batches.filter(b => b.visible), false)
      .filter(hit => !hit.object.userData.parts[0].cover || hit.object.material.clippingPlanes.every(o => o.distanceToPoint(hit.point) >= 0))
    return hits.length ? hits[0].object.userData.parts[hits[0].batchId] : null
  }

  function bounds(filter) {
    const box = new THREE.Box3(), one = new THREE.Box3()
    for (const p of parts) {
      if (!p.slot || !filter(p)) continue
      const { batch, id } = p.slot
      batch.getBoundingBoxAt(batch.getGeometryIdAt(id), one)
      box.union(one.applyMatrix4(p.matrix))
    }
    return box
  }

  // ---- Gap between drive stacks on different digits, as plain cylinders.
  const cylinders = SPEC.notes.stack.cylinders, probes = cylinders.map(([x0, x1, r]) => {
    const list = []
    for (let i = 0; i < 24; i++) {
      const c = Math.cos(i * Math.PI / 12), s = Math.sin(i * Math.PI / 12)
      for (const x of [x0, x1]) for (const k of [1, .5]) list.push(new Vector3(x, c * r * k, s * r * k))
      for (const u of [.25, .5, .75]) list.push(new Vector3(x0 + (x1 - x0) * u, c * r, s * r))
    }
    return list
  })
  const rivals = joints.flatMap((a, i) => joints.slice(i + 1).filter(b => b.digit !== a.digit).map(b => [a, b]))
  const between = new Matrix4(), probe = new Vector3(), A = new Vector3(), B = new Vector3()
  const world = Object.fromEntries(joints.map(j => [j.name, new Matrix4()]))
  function oneWay(from, to, best) {
    between.copy(to).invert().multiply(from)
    for (const list of probes) for (const p of list) {
      probe.copy(p).applyMatrix4(between)
      const radial = Math.hypot(probe.y, probe.z)
      for (const [x0, x1, r] of cylinders) {
        const dx = Math.max(x0 - probe.x, probe.x - x1, 0), dr = Math.max(radial - r, 0)
        best = Math.min(best, Math.hypot(dx, dr))
      }
    }
    return best
  }
  function nearestStacks() {
    for (const j of joints) world[j.name].multiplyMatrices(frames[j.parent], j.D)
    const pairs = rivals.map(([a, b]) => ({ a: a.name, b: b.name, d: A.setFromMatrixPosition(world[a.name]).distanceTo(B.setFromMatrixPosition(world[b.name])) })).sort((m, n) => m.d - n.d)
    let best = { mm: 1e9 }
    for (const p of pairs) {
      if (p.d - 34.6 > best.mm) break
      const mm = oneWay(world[p.b], world[p.a], oneWay(world[p.a], world[p.b], 1e9))
      if (mm < best.mm - 1e-4) best = { mm, a: p.a, b: p.b }
    }
    return best
  }

  function setFinish(mode) {
    const next = mode === 'engineering' ? 'engineering' : 'white'
    finishMode = next
    for (const b of batches) if (b.userData.parts?.[0]?.ws) applyPresentMaterial(b.material, next, b.userData.parts[0].ef)
    for (const p of parts) {
      if (!p.ws) continue
      p.f = next === 'white' ? 'present' : p.ef
      p.base.copy(next === 'white' ? p.whiteColor : p.engColor)
      if (!p.tint && p.slot) p.slot.batch.setColorAt(p.slot.id, p.base)
    }
    stage.touch()
    return finishMode
  }

  solve(q, frames)
  return { nearestStacks, setAlone, checkWires, missingWires, setFinish, get finish() { return finishMode }, get wireRig() { return wireRig }, parts, q, state, frames, reveal, load, place, display, tint, pick, bounds, axisOf, originOf, loaded }
}
