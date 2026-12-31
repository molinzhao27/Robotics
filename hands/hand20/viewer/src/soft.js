// ---- The same stage without a graphics card.
//
// Some embedded windows switch WebGL off. This draws the exported triangles on
// the CPU into a 2D canvas, with the lights and finishes of stage.js. While the
// view moves it uses a welded copy of each mesh, about a millimetre coarse.
// Once still it draws every triangle and averages a few passes in short slices,
// so the window stays responsive and the processor goes idle afterwards.

function hasWebGL2() {
  try {
    const gl = document.createElement('canvas').getContext('webgl2')
    gl?.getExtension('WEBGL_lose_context')?.loseContext()
    return !!gl
  } catch { return false }
}

const WELD_MM = 1.1, REST_PASSES = 14, SLICE_MS = 9, SHADOW = 640

/** Positions, normals and triangles of one packed part, full and welded. */
function softMesh(geometry, range) {
  const P = geometry.attributes.position.array, Q = geometry.attributes.normal.array, Z = geometry.attributes.zone?.array
  const { vertexStart: v0, vertexCount: n, start, count } = range
  const full = { p: P.subarray(3 * v0, 3 * (v0 + n)), n: Q.subarray(3 * v0, 3 * (v0 + n)), z: Z?.subarray(v0, v0 + n), i: new Uint32Array(count) }
  const index = geometry.index.array
  for (let k = 0; k < count; k++) full.i[k] = index[start + k] - v0
  // Points weld by cell. Normals weld by cell and facing, so edges stay crisp.
  const cells = new Map(), faces = new Map(), cell = new Uint32Array(n), face = new Uint32Array(n), at = [], N = [], own = []
  for (let k = 0; k < n; k++) {
    const x = full.p[3 * k], y = full.p[3 * k + 1], z = full.p[3 * k + 2], a = full.n[3 * k], b = full.n[3 * k + 1], c = full.n[3 * k + 2]
    const key = ((Math.round(x / WELD_MM) + 512) * 1024 + Math.round(y / WELD_MM) + 512) * 1024 + Math.round(z / WELD_MM) + 512
    let g = cells.get(key)
    if (g === undefined) { cells.set(key, g = at.length / 4); at.push(0, 0, 0, 0) }
    at[4 * g] += x; at[4 * g + 1] += y; at[4 * g + 2] += z; at[4 * g + 3]++
    const A = Math.abs(a), B = Math.abs(b), C = Math.abs(c)
    const side = A > B && A > C ? (a > 0 ? 0 : 1) : B > C ? (b > 0 ? 2 : 3) : c > 0 ? 4 : 5
    let f = faces.get(g * 6 + side)
    if (f === undefined) { faces.set(g * 6 + side, f = own.length); own.push(g); N.push(0, 0, 0) }
    N[3 * f] += a; N[3 * f + 1] += b; N[3 * f + 2] += c
    cell[k] = g; face[k] = f
  }
  const lite = { p: new Float32Array(own.length * 3), n: new Float32Array(N), i: null }
  own.forEach((g, f) => {
    for (let a = 0; a < 3; a++) lite.p[3 * f + a] = at[4 * g + a] / at[4 * g + 3]
    const l = Math.hypot(lite.n[3 * f], lite.n[3 * f + 1], lite.n[3 * f + 2]) || 1
    lite.n[3 * f] /= l; lite.n[3 * f + 1] /= l; lite.n[3 * f + 2] /= l
  })
  const kept = []
  for (let k = 0; k < count; k += 3) {
    const a = full.i[k], b = full.i[k + 1], c = full.i[k + 2]
    if (cell[a] !== cell[b] && cell[b] !== cell[c] && cell[a] !== cell[c]) kept.push(face[a], face[b], face[c])
  }
  lite.i = new Uint32Array(kept)
  return { full, lite }
}

/** Light arriving from the softboxes, blurred for one roughness, by direction. */
const LOOK_W = 64, LOOK_H = 32
function softLight(roughness) {
  const points = []
  const a = new Vector3(), n = new Vector3(), u = new Vector3(), v = new Vector3(), up = new Vector3(0, 1, 0)
  for (const [w, h, level, x, y, z, tint] of SOFTBOXES) {
    a.set(x, y, z); n.copy(a).normalize()
    u.crossVectors(up, n).normalize(); v.crossVectors(n, u)
    const color = new Color(tint || '#ffffff'), W = 5, H = 14
    for (let i = 0; i < W; i++) for (let k = 0; k < H; k++) {
      const p = a.clone().addScaledVector(u, ((i + .5) / W - .5) * w).addScaledVector(v, ((k + .5) / H - .5) * h), r = p.length()
      const e = level * w * h / W / H * Math.max(0, p.dot(n) / r) / (r * r)
      p.divideScalar(r)
      points.push([p.x, p.y, p.z, e * color.r, e * color.g, e * color.b])
    }
  }
  const out = new Float32Array(LOOK_W * LOOK_H * 3), diffuse = roughness === null
  const alpha = diffuse ? 1 : Math.max(.09, roughness * roughness), power = diffuse ? 1 : 2 / (alpha * alpha) - 1, gain = (power + 1) / (2 * Math.PI)
  for (let j = 0; j < LOOK_H; j++) for (let i = 0; i < LOOK_W; i++) {
    const t = (j + .5) / LOOK_H * Math.PI, f = (i + .5) / LOOK_W * 2 * Math.PI, x = Math.sin(t) * Math.sin(f), y = Math.cos(t), z = Math.sin(t) * Math.cos(f)
    let s = Math.min(1, Math.max(0, (y + .7) / 1.5)), k = 3 * (j * LOOK_W + i)
    s = s * s * (3 - 2 * s)
    const g = .9 + .3 * z
    let r = (.016 + .072 * s) * g, G = (.018 + .078 * s) * g, b = (.02 + .084 * s) * g
    for (const p of points) {
      const c = p[0] * x + p[1] * y + p[2] * z
      if (c <= 0 || (power > 20 && power * (1 - c) > 9)) continue
      const m = diffuse ? c / Math.PI : gain * c ** power
      r += p[3] * m; G += p[4] * m; b += p[5] * m
    }
    out[k] = r; out[k + 1] = G; out[k + 2] = b
  }
  return out
}

function createSoftStage(canvas) {
  const paint = canvas.getContext('2d', { alpha: false })
  if (!paint) throw Error('no 2D canvas')
  const veil = document.createElement('canvas'), small = document.createElement('canvas')
  veil.id = 'veil'
  veil.setAttribute('aria-hidden', 'true')
  canvas.after(veil)
  const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(24, 1, 10, 4000), controls = new THREE.OrbitControls(camera, canvas)
  Object.assign(controls, { enableDamping: true, dampingFactor: .09, rotateSpeed: .75, zoomSpeed: .9, minDistance: 70, maxDistance: 1600, zoomToCursor: !coarse })

  const meshes = new WeakMap(), tables = new Map(), M = new Matrix4(), tint = new Color()
  const table = r => { if (!tables.has(r)) tables.set(r, softLight(r)); return tables.get(r) }
  function dynamicMesh(geometry, range) {
    const P = geometry.attributes.position.array, Q = geometry.attributes.normal.array
    const { vertexStart: v0, vertexCount: n, start, count } = range
    const i = new Uint32Array(count), index = geometry.index.array
    for (let k = 0; k < count; k++) i[k] = index[start + k] - v0
    const full = { p: P.subarray(3 * v0, 3 * (v0 + n)), n: Q.subarray(3 * v0, 3 * (v0 + n)), z: null, i }
    return { full, lite: full }
  }
  function meshOf(batch, id) {
    const g = batch.getGeometryIdAt(id)
    if (!meshes.has(batch.geometry)) meshes.set(batch.geometry, [])
    const list = meshes.get(batch.geometry)
    if (batch.userData.dynamic) return list[g] ||= dynamicMesh(batch.geometry, batch.getGeometryRangeAt(g))
    return list[g] ||= softMesh(batch.geometry, batch.getGeometryRangeAt(g))
  }

  /** Every visible part with its matrix, colour and finish. */
  function collect() {
    const solid = [], ghost = []
    scene.traverse(o => {
      if (!o.isBatchedMesh || !o.visible) return
      const parts = o.userData.parts, faint = !parts && o.material.colorWrite
      if (!parts && !faint) return
      const host = parts ? o : o.userData.host
      host.userData.parts.forEach((part, id) => {
        if (!o.getVisibleAt(id)) return
        o.getMatrixAt(id, M)
        const row = { part, m: Float64Array.from(M.elements), mesh: meshOf(o, id) }
        if (faint) return ghost.push(Object.assign(row, { opacity: o.material.opacity }))
        o.getColorAt(id, tint)
        const f = FINISHES[part.f], k = o.material.color.r, planes = o.material.clippingPlanes || [], plane = planes[0]
        solid.push(Object.assign(row, {
          r: tint.r * k, g: tint.g * k, b: tint.b * k, metal: f.metalness, rough: f.roughness, coat: f.clearcoat || 0,
          sheen: f.sheen || 0, envScale: Math.min(f.envMapIntensity || 1, 1.8),
          spec: table(f.roughness), coatSpec: f.clearcoat ? table(f.clearcoatRoughness ?? .2) : null,
          weave: !shared.relief.value ? 0 : { knit: 1, dip: .35, twill: 1, grip: 1 }[part.f] || 0, dots: part.f === 'grip' ? 2 : part.f === 'knit' || part.f === 'dip' ? 1 : 0,
          gauge: part.f === 'twill' ? 15.7 : 10.47, plane: plane && (plane.constant < 900 || planes.length > 1) ? plane : null, cuts: planes.slice(1),
        }))
      })
    })
    return { solid, ghost }
  }

  // ---- Triangles to pixels
  let X = new Float32Array(1), Y = X, D = X, C = X
  function room(n) { if (X.length < n) { n = Math.ceil(n * 1.3); X = new Float32Array(n); Y = new Float32Array(n); D = new Float32Array(n); C = new Float32Array(n) } }

  function buffers(w, h) {
    const n = w * h
    return { w, h, depth: new Float32Array(n), part: new Uint16Array(n), normal: new Float32Array(3 * n), zone: new Uint8Array(n), far: new Float32Array(n), ghost: new Float32Array(n) }
  }
  const eye = new Float64Array(16), VP = new Matrix4()

  /** One part into depth, part number, normal and grip zone. Larger depth is nearer. */
  function raster(b, row, code, mesh, faint) {
    const { w, h } = b, m = row.m, e = eye, p = mesh.p, n = p.length / 3, N = mesh.n, I = mesh.i, zones = mesh.z
    const T = new Float64Array(16)
    for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) T[4 * c + r] = e[r] * m[4 * c] + e[4 + r] * m[4 * c + 1] + e[8 + r] * m[4 * c + 2] + e[12 + r] * m[4 * c + 3]
    room(n)
    const plane = row.plane, cuts = row.cuts || [], half = w / 2, tall = h / 2
    const kx = plane && plane.normal.x * m[0] + plane.normal.y * m[1] + plane.normal.z * m[2], ky = plane && plane.normal.x * m[4] + plane.normal.y * m[5] + plane.normal.z * m[6]
    const kz = plane && plane.normal.x * m[8] + plane.normal.y * m[9] + plane.normal.z * m[10], k0 = plane && plane.normal.x * m[12] + plane.normal.y * m[13] + plane.normal.z * m[14] + plane.constant
    for (let i = 0, k = 0; i < n; i++, k += 3) {
      const x = p[k], y = p[k + 1], z = p[k + 2], v = 1 / (T[3] * x + T[7] * y + T[11] * z + T[15])
      X[i] = (T[0] * x + T[4] * y + T[8] * z + T[12]) * v * half + half
      Y[i] = tall - (T[1] * x + T[5] * y + T[9] * z + T[13]) * v * tall
      D[i] = v
      if (!plane) continue
      let c = kx * x + ky * y + kz * z + k0
      if (cuts.length) {
        const wx = m[0] * x + m[4] * y + m[8] * z + m[12], wy = m[1] * x + m[5] * y + m[9] * z + m[13], wz = m[2] * x + m[6] * y + m[10] * z + m[14]
        // The cut across the finger stays exact between corners. The other sides only drop what lies outside.
        const side = o => o.normal.x * wx + o.normal.y * wy + o.normal.z * wz + o.constant
        for (const o of cuts.slice(1)) c = Math.min(c, side(o))
        c = c < 0 ? c : side(cuts[0])
      }
      C[i] = c
    }
    const depth = faint ? b.ghost : b.depth, solid = b.depth, out = b.normal, id = b.part, Z = b.zone
    for (let t = 0; t < I.length; t += 3) {
      const i = I[t]; let j = I[t + 1], k = I[t + 2]
      const x0 = X[i], y0 = Y[i]; let x1 = X[j], y1 = Y[j], x2 = X[k], y2 = Y[k]
      let area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0), back = 0
      if (area >= 0) {
        if (!plane || area === 0) continue
        const s = j; j = k; k = s
        x1 = X[j]; y1 = Y[j]; x2 = X[k]; y2 = Y[k]; area = -area; back = 32768
      }
      if (!(area < 0)) continue
      let xa = x0 < x1 ? x0 : x1, xb = x0 > x1 ? x0 : x1, ya = y0 < y1 ? y0 : y1, yb = y0 > y1 ? y0 : y1
      if (x2 < xa) xa = x2; if (x2 > xb) xb = x2; if (y2 < ya) ya = y2; if (y2 > yb) yb = y2
      xa = Math.ceil(xa - .5); ya = Math.ceil(ya - .5); xb = Math.floor(xb - .5); yb = Math.floor(yb - .5)
      if (xa < 0) xa = 0; if (ya < 0) ya = 0; if (xb >= w) xb = w - 1; if (yb >= h) yb = h - 1
      if (xa > xb || ya > yb) continue
      const d0 = D[i], d1 = D[j], d2 = D[k]
      if (d0 <= 0 || d1 <= 0 || d2 <= 0 || d0 > .1 || d1 > .1 || d2 > .1) continue
      if (plane && C[i] < 0 && C[j] < 0 && C[k] < 0) continue
      const q = 1 / area, ax = (y1 - y2) * q, bx = (y2 - y0) * q
      for (let y = ya; y <= yb; y++) {
        let a = ((xa + .5 - x1) * (y1 - y2) + (y + .5 - y1) * (x2 - x1)) * q, c = ((xa + .5 - x2) * (y2 - y0) + (y + .5 - y2) * (x0 - x2)) * q
        for (let x = xa, o = y * w + xa; x <= xb; x++, o++, a += ax, c += bx) {
          const g = 1 - a - c
          if (a < -1e-6 || c < -1e-6 || g < -1e-6) continue
          const d = a * d0 + c * d1 + g * d2
          if (d <= depth[o] || (faint && d <= solid[o])) continue
          if (plane && a * C[i] + c * C[j] + g * C[k] < 0) continue
          depth[o] = d
          if (faint) { b.far[o] = Math.abs((a * N[3 * i + 2] + c * N[3 * j + 2] + g * N[3 * k + 2])); continue }
          id[o] = code | back
          const u = 3 * o
          out[u] = a * N[3 * i] + c * N[3 * j] + g * N[3 * k]
          out[u + 1] = a * N[3 * i + 1] + c * N[3 * j + 1] + g * N[3 * k + 1]
          out[u + 2] = a * N[3 * i + 2] + c * N[3 * j + 2] + g * N[3 * k + 2]
          if (zones) Z[o] = a * zones[i] + c * zones[j] + g * zones[k]
        }
      }
    }
  }

  // ---- Lights, in the turning frame of stage.js
  const focus = new Vector3(0, 90, 0), yaw = new Quaternion(), upward = new Vector3(0, 1, 0)
  let spanSize = 190, floorY = -26, glow = 0, count = 0, dirty = true, busyUntil = 0, width = 1, height = 1, wait = 0, cost = 30, center = [.5, .56]
  let still = null, fast = null, sum = null, job = null, seen = null, rows = null, moveScale = .62, picture = null
  const listeners = []

  function lamp(x, y, z, level, tone) {
    const d = new Vector3(x, y, z).normalize().applyQuaternion(yaw), u = new Vector3().crossVectors(upward, d).normalize(), v = new Vector3().crossVectors(d, u)
    const color = new Color(tone)
    return { d, u, v, r: color.r * level / Math.PI, g: color.g * level / Math.PI, b: color.b * level / Math.PI, map: null, k: SHADOW / 2 / (spanSize * 1.02) }
  }
  /** Distance towards the light, from the welded meshes. */
  function* shade(l, solid) {
    const map = l.map = new Float32Array(SHADOW * SHADOW).fill(-1e9), S = SHADOW, k = l.k, { d, u, v } = l
    for (const row of solid) {
      const m = row.m, p = row.mesh.lite.p, I = row.mesh.lite.i, n = p.length / 3, plane = row.plane, cuts = row.cuts
      room(n)
      for (let i = 0, j = 0; i < n; i++, j += 3) {
        const a = p[j], b = p[j + 1], c = p[j + 2]
        const x = m[0] * a + m[4] * b + m[8] * c + m[12], y = m[1] * a + m[5] * b + m[9] * c + m[13], z = m[2] * a + m[6] * b + m[10] * c + m[14]
        const gx = x - focus.x, gy = y - focus.y, gz = z - focus.z
        X[i] = (gx * u.x + gy * u.y + gz * u.z) * k + S / 2
        Y[i] = (gx * v.x + gy * v.y + gz * v.z) * k + S / 2
        D[i] = gx * d.x + gy * d.y + gz * d.z
        C[i] = plane ? x * plane.normal.x + y * plane.normal.y + z * plane.normal.z + plane.constant : 1
        if (plane) for (const o of cuts) C[i] = Math.min(C[i], x * o.normal.x + y * o.normal.y + z * o.normal.z + o.constant)
      }
      for (let t = 0; t < I.length; t += 3) {
        const i = I[t], j = I[t + 1], h = I[t + 2]
        if (C[i] < 0 || C[j] < 0 || C[h] < 0) continue
        const x0 = X[i], y0 = Y[i], x1 = X[j], y1 = Y[j], x2 = X[h], y2 = Y[h], area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if (Math.abs(area) < 1e-6) continue
        const xa = Math.max(0, Math.ceil(Math.min(x0, x1, x2) - .5)), xb = Math.min(S - 1, Math.floor(Math.max(x0, x1, x2) - .5))
        const ya = Math.max(0, Math.ceil(Math.min(y0, y1, y2) - .5)), yb = Math.min(S - 1, Math.floor(Math.max(y0, y1, y2) - .5)), q = 1 / area
        for (let y = ya; y <= yb; y++) for (let x = xa; x <= xb; x++) {
          const a = ((x1 - x - .5) * (y2 - y - .5) - (x2 - x - .5) * (y1 - y - .5)) * q, b = ((x2 - x - .5) * (y0 - y - .5) - (x0 - x - .5) * (y2 - y - .5)) * q, c = 1 - a - b
          if (a < 0 || b < 0 || c < 0) continue
          const z = a * D[i] + b * D[j] + c * D[h], o = y * S + x
          if (z > map[o]) map[o] = z
        }
      }
      yield
    }
  }
  /** Lit share at a point, softened over four texels. */
  function lit(l, x, y, z, bias) {
    x -= focus.x; y -= focus.y; z -= focus.z
    const S = SHADOW, { d, u, v, k, map } = l, a = (x * u.x + y * u.y + z * u.z) * k + S / 2 - .5, b = (x * v.x + y * v.y + z * v.z) * k + S / 2 - .5
    const i = Math.floor(a), j = Math.floor(b)
    if (i < 0 || j < 0 || i >= S - 1 || j >= S - 1) return 1
    const t = x * d.x + y * d.y + z * d.z + bias, o = j * S + i, fx = a - i, fy = b - j
    return ((map[o] < t ? 1 - fx : 0) + (map[o + 1] < t ? fx : 0)) * (1 - fy) + ((map[o + S] < t ? 1 - fx : 0) + (map[o + S + 1] < t ? fx : 0)) * fy
  }

  // ---- Colour
  const E = new Float64Array(3)
  function look(map, x, y, z) {
    // Bilinear read of a direction table in the light rig's own frame.
    const f = Math.atan2(x, z) / (2 * Math.PI), a = (f < 0 ? f + 1 : f) * LOOK_W - .5, b = Math.min(LOOK_H - 1.001, Math.max(0, Math.acos(Math.max(-1, Math.min(1, y))) / Math.PI * LOOK_H - .5))
    const i = Math.floor(a), j = Math.floor(b), u = a - i, v = b - j, i0 = (i + LOOK_W) % LOOK_W, i1 = (i0 + 1) % LOOK_W
    const p = 3 * (j * LOOK_W + i0), q = 3 * (j * LOOK_W + i1), r = p + 3 * LOOK_W, s = q + 3 * LOOK_W, A = (1 - u) * (1 - v), B = u * (1 - v), G = (1 - u) * v, H = u * v
    for (let c = 0; c < 3; c++) E[c] = map[p + c] * A + map[q + c] * B + map[r + c] * G + map[s + c] * H
  }
  const smooth = (a, b, x) => { x = Math.min(1, Math.max(0, (x - a) / (b - a))); return x * x * (3 - 2 * x) }
  /** relief() of stage.js: yarn and grip dots at a point of the cloth, in mm. */
  let yarnHeight = 0, dotHeight = 0
  function cloth(u, v, row, zone, keep, far) {
    const x = u * row.gauge, y = v * row.gauge * 1.25
    yarnHeight = (keep ? .5 + keep * (Math.abs(Math.cos(x * .5)) * .55 + (.5 + .5 * Math.sin(y + 2.6 * Math.abs(Math.sin(x * .5)))) * .45 - .5) : .5) * row.weave
    dotHeight = 0
    if (!zone) return yarnHeight
    const gy = v / .823, gx = u / .95 + .5 * (Math.floor(gy) & 1), dx = (gx - Math.floor(gx) - .5) * .95, dy = (gy - Math.floor(gy) - .5) * .823
    dotHeight = (.42 + far * (1 - smooth(.15, .33, Math.hypot(dx, dy)) - .42)) * zone
    return yarnHeight + (row.weave + .7 - yarnHeight) * dotHeight
  }
  const ray = [new Vector3(), new Vector3(), new Vector3()]
  /** Lights every drawn pixel and adds it to `into` as premultiplied linear colour. */
  function* colour(b, list, key, dome, env, into, bounds) {
    const { w, h } = b, cx = camera.position.x, cy = camera.position.y, cz = camera.position.z, cut = shared.cutColor.value
    const [o0, ox, oy] = ray, angle = Math.atan2(cx - controls.target.x, cz - controls.target.z), ca = Math.cos(angle), sa = Math.sin(angle), base = table(null)
    const mmPerPixel = ox.length()
    for (let y = bounds[1]; y <= bounds[3]; y++) {
      for (let x = bounds[0], o = y * w + x; x <= bounds[2]; x++, o++) {
        const near = b.depth[o], faint = b.ghost[o], t = 4 * o
        let R = 0, G = 0, B = 0, alpha = 0
        if (near > 0) {
          const code = b.part[o], row = list.solid[code & 32767], m = row.m, dist = 1 / near
          let vx = o0.x + ox.x * x + oy.x * y, vy = o0.y + ox.y * x + oy.y * y, vz = o0.z + ox.z * x + oy.z * y
          const px = cx + vx * dist, py = cy + vy * dist, pz = cz + vz * dist
          alpha = 1
          if (code & 32768) { R = cut.r * .75; G = cut.g * .75; B = cut.b * .75 } else {
            let na = b.normal[3 * o], nb = b.normal[3 * o + 1], nc = b.normal[3 * o + 2], tone = 1, rough = 0
            if (row.weave) {
              const size = mmPerPixel * dist, keep = 1 - smooth(.9, 2.6, size * row.gauge * 1.25), far = 1 - smooth(.2, .6, size / .823)
              const zone = row.dots === 2 ? 1 : row.dots ? smooth(.42, .62, b.zone[o] / 255) : 0
              tone = 1 - .045 * row.weave
              if (keep > .01 || (zone && far > .01)) {
                // Position on the part, then the slope of the relief around it.
                const gx = px - m[12], gy = py - m[13], gz = pz - m[14]
                const qx = m[0] * gx + m[1] * gy + m[2] * gz, qy = m[4] * gx + m[5] * gy + m[6] * gz, qz = m[8] * gx + m[9] * gy + m[10] * gz
                const A = Math.abs(na), Bn = Math.abs(nb), Cn = Math.abs(nc), axis = A > Bn && A > Cn ? 0 : Bn > Cn ? 1 : 2
                const u = axis ? qx : qz, v = axis === 1 ? qz : qy, step = Math.max(.03, size * .5)
                const h1 = cloth(u + step, v, row, zone, keep, far), h2 = cloth(u, v + step, row, zone, keep, far), h0 = cloth(u, v, row, zone, keep, far)
                const su = (h1 - h0) / step * .055, sv = (h2 - h0) / step * .055, l = Math.hypot(na, nb, nc)
                if (axis) na -= su * l; else nc -= su * l
                if (axis === 1) nc -= sv * l; else nb -= sv * l
                tone = 1 - .09 * row.weave + .09 * yarnHeight; tone += (1 - tone) * dotHeight
                rough = dotHeight
              }
            }
            let nx = m[0] * na + m[4] * nb + m[8] * nc, ny = m[1] * na + m[5] * nb + m[9] * nc, nz = m[2] * na + m[6] * nb + m[10] * nc
            const l = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz || 1), s = 1 / Math.sqrt(vx * vx + vy * vy + vz * vz)
            nx *= l; ny *= l; nz *= l; vx *= s; vy *= s; vz *= s
            const nv = Math.max(.02, -(nx * vx + ny * vy + nz * vz)), r = row.r * tone, g = row.g * tone, bl = row.b * tone, matte = 1 - row.metal
            const f = (1 - nv) ** 5, rx = vx + 2 * nv * nx, ry = vy + 2 * nv * ny, rz = vz + 2 * nv * nz
            const a2 = Math.max(row.rough, .3) ** 4
            for (const light of [key, dome]) {
              const nl = nx * light.d.x + ny * light.d.y + nz * light.d.z
              if (nl <= 0) continue
              const open = light.map ? lit(light, px + nx * 1.3, py + ny * 1.3, pz + nz * 1.3, 1) : 1
              if (!open) continue
              // One GGX lobe for the lamp, over a plain matte base.
              const hx = light.d.x - vx, hy = light.d.y - vy, hz = light.d.z - vz, hl = 1 / Math.hypot(hx, hy, hz), nh = Math.max(0, (nx * hx + ny * hy + nz * hz) * hl)
              const den = nh * nh * (a2 - 1) + 1, lobe = a2 / (den * den) * .25 / Math.max(.12, nl * .5 + nv * .5) * nl * open, k = nl * open * matte
              R += light.r * (r * k + lobe * (.04 * matte + r * row.metal)); G += light.g * (g * k + lobe * (.04 * matte + g * row.metal)); B += light.b * (bl * k + lobe * (.04 * matte + bl * row.metal))
            }
            look(base, nx * ca - nz * sa, ny, nx * sa + nz * ca)
            R += E[0] * env * r * matte; G += E[1] * env * g * matte; B += E[2] * env * bl * matte
            look(row.spec, rx * ca - rz * sa, ry, rx * sa + rz * ca)
            const lift = f * (1 - row.rough) * .5, dull = (1 - .4 * row.rough - .3 * rough) * row.envScale
            R += E[0] * dull * (.04 * matte + r * row.metal + lift); G += E[1] * dull * (.04 * matte + g * row.metal + lift); B += E[2] * dull * (.04 * matte + bl * row.metal + lift)
            if (row.sheen) { const sh = row.sheen * f * .16; R += E[0] * sh; G += E[1] * sh; B += E[2] * sh }
            if (row.coat) {
              if (row.coatSpec) look(row.coatSpec, rx * ca - rz * sa, ry, rx * sa + rz * ca)
              const c = row.coat * (.05 + .55 * f)
              R += E[0] * c; G += E[1] * c; B += E[2] * c
            }
          }
        }
        if (faint > near) {
          const v = .22 + .3 * b.far[o], k = list.ghost[0].opacity
          R = R * (1 - k) + v * k; G = G * (1 - k) + v * 1.03 * k; B = B * (1 - k) + v * 1.05 * k; alpha += (1 - alpha) * k
        }
        into[t] += R; into[t + 1] += G; into[t + 2] += B; into[t + 3] += alpha
      }
      if (!(y & 15)) yield
    }
  }

  /** neutral() of stage.js, then sRGB. */
  const curve = new Uint8ClampedArray(4097)
  for (let i = 0; i <= 4096; i++) { const c = i / 4096; curve[i] = 255 * (c <= .0031308 ? c * 12.92 : 1.055 * c ** (1 / 2.4) - .055) + .5 }
  const grain = Float32Array.from({ length: 1024 }, (_, i) => { const s = Math.sin(i * 12.9898) * 43758.5453; return (s - Math.floor(s) - .5) / 255 })
  const T3 = new Float64Array(3)
  function toned(r, g, b) {
    const k = .95 * (1 + .22 * glow)
    r *= k; g *= k; b *= k
    const x = Math.min(r, g, b), o = x < .08 ? x - 6.25 * x * x : .04
    r -= o; g -= o; b -= o
    const p = Math.max(r, g, b)
    if (p >= .74) {
      const q = 1 - .0676 / (p - .48), s = q / p, m = 1 - 1 / (.12 * (p - q) + 1)
      r = r * s * (1 - m) + q * m; g = g * s * (1 - m) + q * m; b = b * s * (1 - m) + q * m
    }
    T3[0] = r; T3[1] = g; T3[2] = b
  }

  /** Backdrop and lit floor, coarse because both are smooth. */
  const COARSE = 4
  function setting(w, h, key, into) {
    const gw = Math.ceil(w / COARSE) + 2, gh = Math.ceil(h / COARSE) + 2, [o0, ox, oy] = ray, cx = camera.position.x, cy = camera.position.y, cz = camera.position.z
    const out = into || new Float32Array(gw * gh * 3), wide = Math.min(w / h, 1.7), low = cy > floorY + 1
    const mix = (a, b, t) => a + (b - a) * t
    for (let j = 0, k = 0; j < gh; j++) for (let i = 0; i < gw; i++, k += 3) {
      const x = i * COARSE, y = j * COARSE, ex = (x / w - center[0]) * wide * .95, ey = 1 - y / h - center[1], d = Math.hypot(ex, ey), a = smooth(0, .95, d), s = smooth(0, .72, d)
      let r = mix(mix(.0125, .0045, a), mix(.05, .006, s), glow), g = mix(mix(.0142, .0052, a), mix(.057, .0069, s), glow), b = mix(mix(.0155, .0058, a), mix(.062, .0077, s), glow)
      const vy = o0.y + ox.y * x + oy.y * y
      if (low && vy < 0) {
        const t = (floorY - cy) / vy, px = cx + (o0.x + ox.x * x + oy.x * y) * t, pz = cz + (o0.z + ox.z * x + oy.z * y) * t, away = Math.hypot(px, pz) / 430
        if (away < 1) {
          const cover = .8 * (1 - away * away) ** 2.4, l = key.r * key.d.y * lit(key, px, floorY + .3, pz, .5) + .1
          r = r * (1 - cover) + .0137 * l * cover; g = g * (1 - cover) + .0168 * l * cover; b = b * (1 - cover) + .0185 * l * cover
        }
      }
      out[k] += r; out[k + 1] += g; out[k + 2] += b
    }
    return out
  }

  function show(b, data, total, back, backs, to) {
    const { w, h } = b, gw = Math.ceil(w / COARSE) + 2, image = to.createImageData(w, h), pix = image.data, f = 1 / total, bf = 1 / backs / (COARSE * COARSE)
    for (let y = 0, o = 0; y < h; y++) {
      const j = y / COARSE | 0, v = y - j * COARSE, row = 3 * j * gw
      for (let x = 0; x < w; x++, o++) {
        const t = 4 * o, i = x / COARSE | 0, u = x - i * COARSE, p = row + 3 * i, n = p + 3 * gw, A = (COARSE - u) * (COARSE - v) * bf, B = u * (COARSE - v) * bf, G = (COARSE - u) * v * bf, H = u * v * bf
        const a = data[t + 3] * f, rest = 1 - a, noise = grain[(x * 37 + y * 101 + (x * y & 511)) & 1023]
        let r = 0, g = 0, l = 0
        if (rest > .001) {
          r = (back[p] * A + back[p + 3] * B + back[n] * G + back[n + 3] * H) * rest
          g = (back[p + 1] * A + back[p + 4] * B + back[n + 1] * G + back[n + 4] * H) * rest
          l = (back[p + 2] * A + back[p + 5] * B + back[n + 2] * G + back[n + 5] * H) * rest
        }
        if (a > 0) { const k = f / a; toned(data[t] * k, data[t + 1] * k, data[t + 2] * k); r += T3[0] * a; g += T3[1] * a; l += T3[2] * a }
        // Dither in display space keeps the dark gradient free of steps.
        const ed = noise * 255
        pix[t] = curve[Math.min(4096, Math.max(0, r * 4096 + .5)) | 0] + ed + .5
        pix[t + 1] = curve[Math.min(4096, Math.max(0, g * 4096 + .5)) | 0] + ed + .5
        pix[t + 2] = curve[Math.min(4096, Math.max(0, l * 4096 + .5)) | 0] + ed + .5
        pix[t + 3] = 255
      }
    }
    to.putImageData(image, 0, 0)
  }

  const halton = (i, b) => { let f = 1, r = 0; while (i) { f /= b; r += f * (i % b); i = Math.floor(i / b) } return r }
  /** One whole picture. pass < 0 is the quick one for motion. */
  function* picturePass(b, pass, data, back) {
    const quick = pass < 0, angle = Math.atan2(camera.position.x - controls.target.x, camera.position.z - controls.target.z)
    yaw.setFromAxisAngle(upward, angle)
    camera.updateMatrixWorld()
    camera.updateProjectionMatrix()
    const e = camera.projectionMatrix.elements
    if (!quick) {
      e[8] += (halton(pass + 1, 2) - .5) * 2 / b.w; e[9] += (halton(pass + 1, 3) - .5) * 2 / b.h
      camera.projectionMatrixInverse.copy(camera.projectionMatrix).invert()
    }
    eye.set(VP.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse).elements)
    // World step per pixel at unit depth.
    const forward = new Vector3(0, 0, -1).transformDirection(camera.matrixWorld)
    const at = (x, y) => { const v = new Vector3(x / b.w * 2 - 1, 1 - y / b.h * 2, .5).unproject(camera).sub(camera.position); return v.divideScalar(v.dot(forward)) }
    ray[0].copy(at(.5, .5)); ray[1].copy(at(1.5, .5)).sub(ray[0]); ray[2].copy(at(.5, 1.5)).sub(ray[0])
    const list = collect()
    let key, dome
    const { from, power } = shared.key
    if (quick) {
      key = lamp(...from, power, '#fffdfa'); dome = lamp(.5, .55, .9, .34, '#e9f1fa')
      yield* shade(key, list.solid)
    } else {
      const r = .13 * Math.sqrt(halton(pass + 1, 2)), t = 6.2832 * halton(pass + 1, 3)
      key = lamp(from[0] + r * Math.cos(t), from[1] + r * Math.sin(t), from[2] - r * Math.cos(t), power, '#fffdfa')
      const y = 1 - (shared.relief.value ? 1.42 : 2) * halton(pass + 1, 5), h = Math.sqrt(1 - y * y), a = 6.2832 * halton(pass + 1, 7)
      dome = lamp(h * Math.cos(a), y, h * Math.sin(a) + .16, shared.relief.value ? 1.05 : 1.7, '#e9f1fa')
      yield* shade(key, list.solid)
      yield* shade(dome, list.solid)
    }
    b.depth.fill(0); b.ghost.fill(0); b.zone.fill(0)
    yield
    for (const [i, row] of list.solid.entries()) { raster(b, row, i, quick ? row.mesh.lite : row.mesh.full, false); yield }
    for (const row of list.ghost) { raster(b, row, 0, row.mesh.lite, true); yield }
    seen = { w: b.w, h: b.h, part: quick ? b.part : b.part.slice(), depth: quick ? b.depth : b.depth.slice(), list: list.solid }
    // Only light the rows and columns that hold something.
    const box = [b.w, b.h, -1, -1]
    for (let y = 0, o = 0; y < b.h; y++) for (let x = 0; x < b.w; x++, o++) if (b.depth[o] || b.ghost[o]) {
      if (x < box[0]) box[0] = x; if (x > box[2]) box[2] = x; if (y < box[1]) box[1] = y; box[3] = y
    }
    yield
    setting(b.w, b.h, key, back)
    yield
    yield* colour(b, list, key, dome, quick ? .9 : .35, data, box)
  }

  const cells = b => (Math.ceil(b.w / COARSE) + 2) * (Math.ceil(b.h / COARSE) + 2) * 3
  function drawFast() {
    const w = Math.max(2, Math.round(canvas.width * moveScale)), h = Math.max(2, Math.round(canvas.height * moveScale))
    if (!fast || fast.w !== w || fast.h !== h) { fast = buffers(w, h); fast.data = new Float32Array(w * h * 4); small.width = w; small.height = h }
    fast.data.fill(0)
    const back = new Float32Array(cells(fast))
    for (const _ of picturePass(fast, -1, fast.data, back));
    const pen = small.getContext('2d')
    show(fast, fast.data, 1, back, 1, pen)
    paint.imageSmoothingQuality = 'high'
    paint.drawImage(small, 0, 0, canvas.width, canvas.height)
  }
  function* refine() {
    if (!still || still.w !== canvas.width || still.h !== canvas.height) { still = buffers(canvas.width, canvas.height); sum = new Float32Array(still.w * still.h * 4) }
    sum.fill(0)
    const back = new Float32Array(cells(still))
    for (let pass = 0; pass < REST_PASSES; pass++) {
      yield* picturePass(still, pass, sum, back)
      yield
      if (pass < 4 || pass % 3 === 1 || pass === REST_PASSES - 1) show(still, sum, pass + 1, back, pass + 1, paint)
      count = pass + 1
      yield
    }
  }

  let last = 0
  function frame(now) {
    requestAnimationFrame(frame)
    const gap = Math.min(now - last, 50)
    last = now
    let moving = now < busyUntil
    for (const f of listeners) moving = f(now, gap) || moving
    moving = controls.update() || moving
    if (document.hidden) return
    if (moving || dirty) {
      // Leave as much time free as a frame takes, so the window never locks up.
      dirty = true; job = null; count = 0
      if (now < wait) return
      const from = performance.now()
      drawFast()
      cost = cost * .7 + (performance.now() - from) * .3
      if (cost > 42 && moveScale > .3) { moveScale *= .85; cost *= .75 } else if (cost < 16 && moveScale < .8) { moveScale *= 1.1; cost *= 1.2 }
      wait = performance.now() + Math.min(cost * .5, 30)
      dirty = false
      return
    }
    if (count >= REST_PASSES) return
    job ||= refine()
    const end = performance.now() + SLICE_MS
    while (performance.now() < end) if (job.next().done) { job = null; break }
  }

  function resize() {
    width = Math.max(1, canvas.clientWidth); height = Math.max(1, canvas.clientHeight)
    let pixel = Math.min(devicePixelRatio || 1, 2)
    while (width * height * pixel * pixel > 1.7e6) pixel *= .95
    canvas.width = Math.max(2, Math.round(width * pixel)); canvas.height = Math.max(2, Math.round(height * pixel))
    camera.aspect = width / height
    veil.getAnimations().forEach(a => a.finish())
    dirty = true
  }

  return {
    soft: true, scene, camera, controls, canvas, resize,
    get size() { return [width, height] },
    get settled() { return !dirty && count >= REST_PASSES },
    get samples() { return count },
    get cost() { return cost },
    start() { resize(); addEventListener('resize', resize); requestAnimationFrame(frame) },
    each(f) { listeners.push(f) },
    touch() { dirty = true },
    hold(ms) { busyUntil = Math.max(busyUntil, performance.now() + ms) },
    /** The old picture fades out over the new one. */
    dissolve(ms) {
      if (calm.matches || !canvas.width) return
      veil.width = canvas.width; veil.height = canvas.height
      veil.getContext('2d').drawImage(canvas, 0, 0)
      veil.animate([{ opacity: 1 }, { opacity: 0 }], { duration: ms, easing: 'ease-in-out' })
    },
    backdrop(x, y) { center = [x, y] },
    glow(v) { glow = v; dirty = true },
    get glowing() { return glow },
    study(on) { shared.relief.value = on ? 0 : 1; dirty = true },
    keyLight(name) { if (shared.key !== KEY_LIGHTS[name]) { shared.key = KEY_LIGHTS[name]; dirty = true } },
    ground(y) { floorY = y },
    bounds(c, radius) { focus.copy(c); if (Math.abs(radius - spanSize) >= 2) spanSize = radius },
    /** Part under a point of the page, from the picture itself. */
    partAt(x, y) {
      if (!seen) return null
      const o = Math.min(seen.h - 1, y / height * seen.h | 0) * seen.w + Math.min(seen.w - 1, x / width * seen.w | 0)
      return seen.depth[o] ? seen.list[seen.part[o] & 32767].part : null
    },
  }
}
