// ---- Live 15-bundle LUT wire rig (mirrors slim/wiring/shapes.py and tools/rig/wires.py).
//
// Evaluates 4-conductor bundles (0.63 mm OD, 44 interior nodes + 2 clamped tail
// ends = 46 nodes) in the crossing motor's drive frame using the solved shapes.npz
// LUT and exact constant-axis Rodrigues carry, then sweeps constant-topology
// minimum-rotation Bishop tubes in-place. Kinematic rendering only.

const WIRE_SIDES = 8
const WIRE_COUNT = 4
const WIRE_INTERIOR = 44
const WIRE_NODES = WIRE_INTERIOR + 2
const WIRE_VERTS_PER_COND = WIRE_NODES * WIRE_SIDES + 2
const WIRE_VERTS_PER_BUNDLE = WIRE_COUNT * WIRE_VERTS_PER_COND
const WIRE_TRIS_PER_COND = (WIRE_NODES - 1) * WIRE_SIDES * 2 + WIRE_SIDES * 2
const WIRE_INDEX_PER_BUNDLE = WIRE_COUNT * WIRE_TRIS_PER_COND * 3

const WIRE_RING_CA = Float64Array.from({ length: WIRE_SIDES }, (_, s) => Math.cos(2 * Math.PI * s / WIRE_SIDES))
const WIRE_RING_SA = Float64Array.from({ length: WIRE_SIDES }, (_, s) => Math.sin(2 * Math.PI * s / WIRE_SIDES))

function buildWireIndices() {
  const idx = new Uint32Array(WIRE_INDEX_PER_BUNDLE)
  let o = 0
  for (let w = 0; w < WIRE_COUNT; w++) {
    const base = w * WIRE_VERTS_PER_COND
    const capStart = base + WIRE_NODES * WIRE_SIDES
    const capEnd = capStart + 1
    for (let i = 0; i < WIRE_NODES - 1; i++) {
      const r0 = base + i * WIRE_SIDES
      const r1 = base + (i + 1) * WIRE_SIDES
      for (let s = 0; s < WIRE_SIDES; s++) {
        const sn = (s + 1) % WIRE_SIDES
        idx[o++] = r0 + s; idx[o++] = r1 + s; idx[o++] = r1 + sn
        idx[o++] = r0 + s; idx[o++] = r1 + sn; idx[o++] = r0 + sn
      }
    }
    for (let s = 0; s < WIRE_SIDES; s++) {
      const sn = (s + 1) % WIRE_SIDES
      idx[o++] = capStart; idx[o++] = base + sn; idx[o++] = base + s
    }
    const rLast = base + (WIRE_NODES - 1) * WIRE_SIDES
    for (let s = 0; s < WIRE_SIDES; s++) {
      const sn = (s + 1) % WIRE_SIDES
      idx[o++] = capEnd; idx[o++] = rLast + s; idx[o++] = rLast + sn
    }
  }
  return idx
}

function decodeWireLUT(info, data) {
  const bundles = []
  let at = 0
  for (const b of info.bundles) {
    const k = b.angles.length
    const n = k * WIRE_COUNT * WIRE_INTERIOR
    const nodes = new Float32Array(n * 3)
    for (let c = 0; c < 3; c++) {
      let value = 0
      for (let i = 0; i < n; i++) {
        const j = at + c * n + i
        const z = data[j] | (data[j + 3 * n] << 8)
        value = (value + (z & 1 ? -(z >> 1) - 1 : z >> 1)) & 65535
        nodes[3 * i + c] = b.lo[c] + value * b.step
      }
    }
    at += 6 * n
    bundles.push({
      ...b,
      k,
      nodes,
      lastQ: NaN,
      valid: true,
      centerlines: new Float64Array(WIRE_COUNT * WIRE_NODES * 3),
    })
  }
  return bundles
}

/** Evaluate 4x46 centerlines in drive_frame(bundle.joint) at angle qDeg. */
function evalWireBundle(bundle, qDeg, endTail) {
  const ang = bundle.angles, k = bundle.k, ax = bundle.axis, nodes = bundle.nodes, out = bundle.centerlines
  if (!(qDeg >= ang[0] - 1e-4 && qDeg <= ang[k - 1] + 1e-4)) {
    bundle.valid = false
    return false
  }
  bundle.valid = true
  let i = 0
  while (i < k - 2 && ang[i + 1] < qDeg) i++
  const span = ang[i + 1] - ang[i]
  const w = span > 0 ? Math.min(1, Math.max(0, (qDeg - ang[i]) / span)) : 0
  const d0 = ax * (qDeg - ang[i]) * Math.PI / 180
  const d1 = ax * (qDeg - ang[i + 1]) * Math.PI / 180
  const stridePose = WIRE_COUNT * WIRE_INTERIOR * 3
  const base0 = i * stridePose, base1 = (i + 1) * stridePose
  const invN = 1 / (WIRE_INTERIOR - 1)

  for (let c = 0; c < WIRE_COUNT; c++) {
    const cOff = c * WIRE_INTERIOR * 3
    const oBase = c * WIRE_NODES * 3
    for (let m = 0; m < WIRE_INTERIOR; m++) {
      const f = m * invN
      const t0 = d0 * f, c0 = Math.cos(t0), s0 = Math.sin(t0)
      const t1 = d1 * f, c1 = Math.cos(t1), s1 = Math.sin(t1)
      const p0 = base0 + cOff + 3 * m
      const p1 = base1 + cOff + 3 * m
      const x0 = nodes[p0], y0 = nodes[p0 + 1], z0 = nodes[p0 + 2]
      const x1 = nodes[p1], y1 = nodes[p1 + 1], z1 = nodes[p1 + 2]
      // Rodrigues rotation around [axis, 0, 0]: x unchanged, (y, z) rotated by d*f
      const ay = y0 * c0 - z0 * s0, az = y0 * s0 + z0 * c0
      const by = y1 * c1 - z1 * s1, bz = y1 * s1 + z1 * c1
      const dst = oBase + 3 * (m + 1)
      out[dst] = x0 + w * (x1 - x0)
      out[dst + 1] = ay + w * (by - ay)
      out[dst + 2] = az + w * (bz - az)
    }
    // Straight clamped start and end tails (shapes._tails)
    const s1 = oBase + 3, s2 = oBase + 6
    let dx = out[s2] - out[s1], dy = out[s2 + 1] - out[s1 + 1], dz = out[s2 + 2] - out[s1 + 2]
    let inv = endTail / (Math.hypot(dx, dy, dz) || 1)
    out[oBase] = out[s1] - dx * inv
    out[oBase + 1] = out[s1 + 1] - dy * inv
    out[oBase + 2] = out[s1 + 2] - dz * inv

    const e1 = oBase + 3 * WIRE_INTERIOR, e0 = e1 - 3, eDst = e1 + 3
    dx = out[e1] - out[e0]; dy = out[e1 + 1] - out[e0 + 1]; dz = out[e1 + 2] - out[e0 + 2]
    inv = endTail / (Math.hypot(dx, dy, dz) || 1)
    out[eDst] = out[e1] + dx * inv
    out[eDst + 1] = out[e1 + 1] + dy * inv
    out[eDst + 2] = out[e1 + 2] + dz * inv
  }
  return true
}

/** Sweep constant-topology Bishop tubes into pos/norm at vertexStart. */
function sweepWireBundle(centerlines, radius, pos, norm, vertexStart) {
  let minX = 1e9, minY = 1e9, minZ = 1e9, maxX = -1e9, maxY = -1e9, maxZ = -1e9
  const T = new Float64Array(WIRE_NODES * 3)

  for (let c = 0; c < WIRE_COUNT; c++) {
    const cOff = c * WIRE_NODES * 3
    for (let i = 0; i < WIRE_NODES; i++) {
      const a = i === 0 ? 0 : i - 1
      const b = i === WIRE_NODES - 1 ? WIRE_NODES - 1 : i + 1
      const tx = centerlines[cOff + 3 * b] - centerlines[cOff + 3 * a]
      const ty = centerlines[cOff + 3 * b + 1] - centerlines[cOff + 3 * a + 1]
      const tz = centerlines[cOff + 3 * b + 2] - centerlines[cOff + 3 * a + 2]
      const l = 1 / (Math.hypot(tx, ty, tz) || 1)
      T[3 * i] = tx * l; T[3 * i + 1] = ty * l; T[3 * i + 2] = tz * l
    }
    // Initial normal perpendicular to T[0] from ref [1, 0, 0]
    let nx = 1 - T[0] * T[0], ny = -T[0] * T[1], nz = -T[0] * T[2]
    let nl = Math.hypot(nx, ny, nz)
    if (nl < 1e-6) {
      if (Math.abs(T[2]) < .8) { nx = -T[2] * T[0]; ny = -T[2] * T[1]; nz = 1 - T[2] * T[2] }
      else { nx = -T[1] * T[0]; ny = 1 - T[1] * T[1]; nz = -T[1] * T[2] }
      nl = Math.hypot(nx, ny, nz) || 1
    }
    nx /= nl; ny /= nl; nz /= nl

    const vBase = vertexStart + c * WIRE_VERTS_PER_COND
    for (let i = 0; i < WIRE_NODES; i++) {
      const tx = T[3 * i], ty = T[3 * i + 1], tz = T[3 * i + 2]
      if (i > 0) {
        const t0x = T[3 * (i - 1)], t0y = T[3 * (i - 1) + 1], t0z = T[3 * (i - 1) + 2]
        const vx = t0y * tz - t0z * ty, vy = t0z * tx - t0x * tz, vz = t0x * ty - t0y * tx
        const s = Math.hypot(vx, vy, vz)
        const cos = Math.min(1, Math.max(-1, t0x * tx + t0y * ty + t0z * tz))
        if (s > 1e-10) {
          const ax = vx / s, ay = vy / s, az = vz / s
          const dot = ax * nx + ay * ny + az * nz
          const cx = ay * nz - az * ny, cy = az * nx - ax * nz, cz = ax * ny - ay * nx
          const k = 1 - cos
          nx = nx * cos + cx * s + ax * dot * k
          ny = ny * cos + cy * s + ay * dot * k
          nz = nz * cos + cz * s + az * dot * k
        }
        const d = nx * tx + ny * ty + nz * tz
        nx -= d * tx; ny -= d * ty; nz -= d * tz
        const inv = 1 / (Math.hypot(nx, ny, nz) || 1)
        nx *= inv; ny *= inv; nz *= inv
      }
      const bx = ty * nz - tz * ny, by = tz * nx - tx * nz, bz = tx * ny - ty * nx
      const px = centerlines[cOff + 3 * i], py = centerlines[cOff + 3 * i + 1], pz = centerlines[cOff + 3 * i + 2]
      if (px - radius < minX) minX = px - radius; if (px + radius > maxX) maxX = px + radius
      if (py - radius < minY) minY = py - radius; if (py + radius > maxY) maxY = py + radius
      if (pz - radius < minZ) minZ = pz - radius; if (pz + radius > maxZ) maxZ = pz + radius
      for (let s = 0; s < WIRE_SIDES; s++) {
        const ca = WIRE_RING_CA[s], sa = WIRE_RING_SA[s]
        const rx = ca * nx + sa * bx, ry = ca * ny + sa * by, rz = ca * nz + sa * bz
        const o = 3 * (vBase + i * WIRE_SIDES + s)
        pos[o] = px + radius * rx; pos[o + 1] = py + radius * ry; pos[o + 2] = pz + radius * rz
        norm[o] = rx; norm[o + 1] = ry; norm[o + 2] = rz
      }
    }
    // Start & end cap centers
    const capS = 3 * (vBase + WIRE_NODES * WIRE_SIDES)
    pos[capS] = centerlines[cOff]; pos[capS + 1] = centerlines[cOff + 1]; pos[capS + 2] = centerlines[cOff + 2]
    norm[capS] = -T[0]; norm[capS + 1] = -T[1]; norm[capS + 2] = -T[2]
    const capE = capS + 3, last = cOff + 3 * (WIRE_NODES - 1), tLast = 3 * (WIRE_NODES - 1)
    pos[capE] = centerlines[last]; pos[capE + 1] = centerlines[last + 1]; pos[capE + 2] = centerlines[last + 2]
    norm[capE] = T[tLast]; norm[capE + 1] = T[tLast + 1]; norm[capE + 2] = T[tLast + 2]
  }
  return [minX, minY, minZ, maxX, maxY, maxZ]
}

function createWireRig(info, data, parts, stage) {
  const bundles = decodeWireLUT(info, data)
  const radius = info.od / 2, endTail = info.end
  const templateIndex = buildWireIndices()
  const count = bundles.length
  const batch = new THREE.BatchedMesh(count, count * WIRE_VERTS_PER_BUNDLE, count * WIRE_INDEX_PER_BUNDLE, studioMaterial('flex', null))
  batch.perObjectFrustumCulled = batch.sortObjects = batch.frustumCulled = false
  batch.castShadow = batch.receiveShadow = true
  batch.userData = { parts: [], dynamic: true }

  const ranges = []
  for (let i = 0; i < count; i++) {
    const g = new THREE.BufferGeometry()
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(WIRE_VERTS_PER_BUNDLE * 3), 3))
    g.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(WIRE_VERTS_PER_BUNDLE * 3), 3))
    g.setIndex(new THREE.BufferAttribute(templateIndex, 1))
    const gid = batch.addGeometry(g)
    const id = batch.addInstance(gid)
    const p = parts.find(row => row.lr === i)
    batch.userData.parts.push(p)
    p.slot = { batch, id }
    batch.setColorAt(id, p.base)
    batch.setVisibleAt(id, false)
    ranges.push({ gid, id, range: batch.getGeometryRangeAt(gid), part: p, bundle: bundles[i] })
  }

  function update(q) {
    const pos = batch.geometry.attributes.position.array
    const norm = batch.geometry.attributes.normal.array
    let dirty = false, allValid = true
    for (const r of ranges) {
      const qDeg = q[r.bundle.joint]
      if (Math.abs(qDeg - r.bundle.lastQ) < 1e-6) {
        allValid = allValid && r.bundle.valid
        continue
      }
      r.bundle.lastQ = qDeg
      const ok = evalWireBundle(r.bundle, qDeg, endTail)
      allValid = allValid && ok
      if (!ok) continue
      const bb = sweepWireBundle(r.bundle.centerlines, radius, pos, norm, r.range.vertexStart)
      const infoG = batch._geometryInfo[r.gid]
      if (infoG) {
        infoG.boundingBox ||= new THREE.Box3()
        infoG.boundingBox.min.set(bb[0], bb[1], bb[2])
        infoG.boundingBox.max.set(bb[3], bb[4], bb[5])
        infoG.boundingSphere ||= new THREE.Sphere()
        infoG.boundingBox.getBoundingSphere(infoG.boundingSphere)
      }
      dirty = true
    }
    if (dirty) {
      batch.geometry.attributes.position.needsUpdate = true
      batch.geometry.attributes.normal.needsUpdate = true
    }
    return allValid
  }

  /** Evaluate world-space centerlines for every bundle at pose q (for verification). */
  function worldCenterlines(q) {
    const F = solve(q), out = {}, M = new Matrix4(), v = new Vector3()
    for (const r of ranges) {
      const b = r.bundle, j = jointByName[b.joint]
      if (!evalWireBundle(b, q[b.joint], endTail)) { out[b.name] = null; continue }
      b.lastQ = NaN // force sweep refresh on next live update
      M.multiplyMatrices(F[j.parent], j.D)
      const e = M.elements, cl = b.centerlines, pts = []
      for (let c = 0; c < WIRE_COUNT; c++) {
        const wire = []
        for (let m = 0; m < WIRE_NODES; m++) {
          const o = (c * WIRE_NODES + m) * 3
          v.set(cl[o], cl[o + 1], cl[o + 2]).applyMatrix4(M)
          wire.push([v.x, v.y, v.z])
        }
        pts.push(wire)
      }
      out[b.name] = pts
    }
    return out
  }

  return { batch, bundles, ranges, update, worldCenterlines, get allValid() { return bundles.every(b => b.valid) } }
}
