// ---- Which joint combinations go together. Mirrors motion_warnings() and
// feasible_pose() in slim/profile.py, and the extra Plate curl rule of
// slim/architecture/motion_guard.py. These are the only motion rules of the Slim hand.
//
// A screen on joint limits, finger outlines, folded fingers and drive boxes,
// nothing more. The numbers come from the generator. Hands without such rules
// leave this off.

const R = SPEC.skeleton.rules
const RAD = Math.PI / 180

/** Set by the page: is the Plate cover the one on this hand? */
let plateOn = () => false
/** How far a folded finger must stay from its own base. The Plate tip covers reach further than
 *  the hard tip, see PLATE_CURL_GAP in slim/architecture/motion_guard.py. */
const curlNeed = () => plateOn() ? Math.max(R.curl_gap, R.plate_curl_gap) : R.curl_gap

/** Points [y, z] in the spread frame: knuckle, middle joint, end joint, tip core. */
function sideView(digit, q) {
  const [a, b, c] = SPEC.skeleton.lengths[digit], view = [[R.back, 0]]
  let turn = 0
  for (const [k, n] of [['_mcp', a], ['_pip', b], ['_dip', c - R.tip_allowance - 6.6]]) {
    turn -= q[digit + k] * RAD
    const [y, z] = view.at(-1)
    view.push([y + n * Math.cos(turn), z + n * Math.sin(turn)])
  }
  return view
}

/** World [x, y] corners that hold the finger and its spread drive, from the back. */
function outline(digit, q, F) {
  const view = sideView(digit, q), y = view.map(p => p[0]), [lo, hi] = R.stack
  const dy = view[3][0] - view[2][0], dz = view[3][1] - view[2][1], n = Math.hypot(dy, dz)
  const root = y[2] + R.root_end[0] * dy / n, half = R.root_end[1] * Math.abs(dz / n)
  const near = Math.min(y[0], y[1], y[2]), far = Math.max(y[0], y[1], y[2])
  const bands = [[lo, hi, near - R.hinge, far + R.hinge], [-R.seat_half_x, R.seat_half_x, near - R.seat, far + R.seat],
    [lo, hi, root - half, root + half], [-R.tip_half_x, R.tip_half_x, y[3] - R.tip, y[3] + R.tip], [-R.hinge, R.hinge, -R.hinge, R.hinge]]
  const e = F[digit + '_spread'].elements
  return bands.flatMap(([x0, x1, y0, y1]) => [x0, x1].flatMap(x => [y0, y1].map(v => [e[0] * x + e[4] * v + e[12], e[1] * x + e[5] * v + e[13]])))
}
const compass = Array.from({ length: 241 }, (_, i) => [Math.cos((i / 2 - 60) * RAD), -Math.sin((i / 2 - 60) * RAD)])

/** Smallest guaranteed gap between each pair of neighbouring fingers, in mm. */
function fingerGaps(q) {
  const F = solve(q), sides = Object.fromEntries(Object.keys(R.fingers).map(f => [f, outline(f, q, F)]))
  return R.neighbours.map(([a, b]) => {
    let gap = -Infinity
    for (const [x, y] of compass) {
      let from = -Infinity, to = Infinity
      for (const p of sides[a]) from = Math.max(from, p[0] * x + p[1] * y)
      for (const p of sides[b]) to = Math.min(to, p[0] * x + p[1] * y)
      gap = Math.max(gap, to - from)
    }
    return { a, b, gap }
  })
}

/** From a folded finger to its own spread drive and seat, in mm. */
function curlGap(digit, q) {
  const [, pip, dip, end] = sideView(digit, q), at = t => [0, 1].map(i => dip[i] + t * (end[i] - dip[i]))
  const discs = [[pip, R.seat], [[(pip[0] + dip[0]) / 2, (pip[1] + dip[1]) / 2], R.bone], [dip, R.seat], ...[.55, .8, 1].map(t => [at(t), R.tip])]
  return Math.min(...[[R.radius, ...R.stack], [R.seat, ...R.seat_z]].flatMap(([y, z0, z1]) =>
    discs.map(([p, r]) => Math.hypot(Math.max(0, Math.abs(p[0]) - y), Math.max(0, z0 - p[1], p[1] - z1)) - r)))
}

const beside = new Set(R ? R.neighbours.map(p => p.join()) : [])
const rivalDrives = R ? joints.flatMap((a, i) => joints.slice(i + 1)
  .filter(b => a.name !== b.parent && !beside.has(a.digit + ',' + b.digit)).map(b => [a, b])) : []

/** Lower bound on the gap of one pair of boxed drives, by separating axes. */
function boxGap(A, B) {
  const h = [(R.stack[1] - R.stack[0]) / 2, R.radius, R.radius], mid = (R.stack[1] + R.stack[0]) / 2
  const a = A.elements, b = B.elements, col = (e, i) => [e[4 * i], e[4 * i + 1], e[4 * i + 2]]
  const ax = [0, 1, 2].map(i => col(a, i)), bx = [0, 1, 2].map(i => col(b, i))
  const d = [0, 1, 2].map(i => a[12 + i] + ax[0][i] * mid - b[12 + i] - bx[0][i] * mid)
  const dot = (u, v) => u[0] * v[0] + u[1] * v[1] + u[2] * v[2]
  const tests = [...ax, ...bx, ...ax.flatMap(u => bx.map(v => [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]))]
  let best = -Infinity
  for (const t of tests) {
    const n = Math.hypot(...t)
    if (n < 1e-10) continue
    let size = 0
    for (let i = 0; i < 3; i++) size += (Math.abs(dot(t, ax[i])) + Math.abs(dot(t, bx[i]))) * h[i]
    best = Math.max(best, (Math.abs(dot(t, d)) - size) / n)
  }
  return best
}
function driveGaps(q, pairs = rivalDrives) {
  const F = solve(q), at = Object.fromEntries(joints.map(j => [j.name, new Matrix4().multiplyMatrices(F[j.parent], j.D)]))
  return pairs.map(([a, b]) => ({ a: a.name, b: b.name, gap: boxGap(at[a.name], at[b.name]) }))
}

/** Closest boxed drives on two different digits. The true gap is never smaller. */
const strangers = R ? joints.flatMap((a, i) => joints.slice(i + 1).filter(b => a.digit !== b.digit).map(b => [a, b])) : []
function nearestDrives(q) {
  const g = driveGaps(q, strangers).reduce((m, n) => n.gap < m.gap ? n : m)
  return { mm: g.gap, a: g.a, b: g.b }
}

/** Most bend the middle joint pairs with at this knuckle angle. */
const pipCap = (digit, q) => {
  const [start, slope] = R.derate[digit] || [0, 0]
  return R.pip_top - slope * Math.max(0, q[digit + '_mcp'] - start)
}

/** Opens the middle and end joints of one finger together until it clears its base. */
function unfold(digit, q, need = curlNeed()) {
  const pip = digit + '_pip', dip = digit + '_dip', out = { ...q, [pip]: Math.min(q[pip], pipCap(digit, q)) }
  if (curlGap(digit, out) >= need) return out
  const scaled = k => ({ ...out, [pip]: out[pip] * k, [dip]: out[dip] * k })
  let low = 0, high = 1
  for (let i = 0; i < 18; i++) {
    const middle = (low + high) / 2
    if (curlGap(digit, scaled(middle)) >= need) low = middle; else high = middle
  }
  return scaled(low)
}

/** Explicit coupled (MCP, PIP, DIP) self-curl guard for all four fingers.
 *  Mirrors slim/profile.py:coupled_curl_warnings() without altering joint bounds, and with
 *  `need` set to the Plate value also motion_guard.plate_warnings(). */
function coupledCurlWarnings(q, need) {
  if (!R) return []
  need ??= curlNeed()
  const out = []
  for (const digit in R.fingers) {
    const pip = q[digit + '_pip'], cap = pipCap(digit, q), gap = curlGap(digit, q)
    const overCap = pip > cap + 1e-6, underGap = !(gap >= need)
    if (!overCap && !underGap) continue
    const fold = unfold(digit, q, need)
    out.push({
      kind: 'bend', digit, gap, cap, overCap, underGap,
      fold: ['_pip', '_dip'].map(k => fold[digit + k]),
      joints: ['_mcp', '_pip', '_dip'].map(k => digit + k),
    })
  }
  return out
}

/** Raw self-curl clearance and coupled repair at each finger's limit-cube corner.
 *  Mirrors slim/profile.py:limit_cube_curl_report() on the published joint limits. */
function limitCubeCurlReport() {
  if (!R) return {}
  const neutral = Object.fromEntries(joints.map(j => [j.name, 0]))
  const out = {}
  for (const digit in R.fingers) {
    const q = { ...neutral }
    for (const s of ['_mcp', '_pip', '_dip']) q[digit + s] = jointByName[digit + s].limits[1]
    const repaired = unfold(digit, q, R.curl_gap)
    out[digit] = {
      raw_curl_gap_mm: curlGap(digit, q),
      repaired_pip_deg: repaired[digit + '_pip'],
      repaired_dip_deg: repaired[digit + '_dip'],
      repaired_curl_gap_mm: curlGap(digit, repaired),
    }
  }
  return out
}

/** Everything this combination breaks. Empty means no conflict is known. */
function conflicts(q, need) {
  if (!R) return []
  const out = []
  if (q.thumb_opposition >= 20 - 1e-6 && q.thumb_opposition <= 70 + 1e-6 && q.thumb_cmc < 5 - 1e-6) {
    out.push({ kind: 'thumb', joints: ['thumb_opposition', 'thumb_cmc'] })
  }
  for (const w of coupledCurlWarnings(q, need)) out.push(w)
  for (const { a, b, gap } of fingerGaps(q)) if (gap < R.min_gap) out.push({ kind: 'side', a, b, gap, joints: [a + '_spread', b + '_spread'] })
  // A finger folded onto itself is reported once, not again as two of its drives.
  for (const { a, b, gap } of driveGaps(q)) if (gap < R.margin && !out.some(c => c.kind === 'bend' && a.startsWith(c.digit) && b.startsWith(c.digit))) out.push({ kind: 'drive', a, b, gap, joints: [a, b] })
  return out
}

/** The same answer as feasible_pose(), or motion_guard.plate_pose() with Plate on, or null where that raises. */
function fitted(q, need = curlNeed()) {
  let out = {}, best = null
  for (const j of joints) out[j.name] = Math.min(Math.max(q[j.name], j.limits[0]), j.limits[1])
  for (const digit in R.fingers) out = unfold(digit, out, need)
  for (let i = 0; i <= 40; i++) {
    const trial = { ...out }
    for (const k in trial) if (k.endsWith('_spread')) trial[k] = out[k] * (i / 40)
    if (Math.min(...fingerGaps(trial).map(g => g.gap)) < R.min_gap) break
    best = trial
  }
  return best && !conflicts(best, need).length ? best : null
}

// ---- Verified staged motion paths (mirrors slim/reach/paths.py).
// Strictly piecewise-linear between consecutive listed waypoints in listed or
// exact reverse order. Never interpolates directly between endpoints.

const M = SPEC.skeleton.motion || null
const expectedPayloads = null
const workingMount = SPEC.mount === 'HAND20_R120_L8'
const registered = new WeakSet()
let verifiedInputs = false

function fixedData(value) {
  if (value && typeof value === 'object' && !Object.isFrozen(value)) {
    for (const child of Object.values(value)) fixedData(child)
    Object.freeze(value)
  }
  return value
}

async function checkPayload(id, text) {
  const expected = expectedPayloads?.[id]
  if (!expected) throw Error('Missing data receipt')
  const digest = await crypto.subtle.digest('SHA-256', new TextEncoder().encode(text))
  const actual = Array.from(new Uint8Array(digest), n => n.toString(16).padStart(2, '0')).join('')
  if (expected !== actual) throw Error('Changed data in ' + id)
}

async function verifyWorkingHand() {
  fixedData(SPEC)
  if (!workingMount || !expectedPayloads || SPEC.wireRig?.curve !== 'g1-midpoint-v1'
    || SPEC.source.wires !== '0ba8aacb2a20a409' || SPEC.wireRig.od !== .63
    || SPEC.source.manifest !== '270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d'
    || SPEC.source.scene !== '5b63a88b6dd3c76dfe92732b7817c44fc3d0c0e4086afbb5ee78637da8bf73c1'
    || SPEC.source.bank !== '786f0674f5a422d8605882424c5459882338129426352686a28be55ea823e2e5'
    || SPEC.source.skeleton !== 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'
    || SPEC.source.guard_sha256 !== '0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9'
    || SPEC.skeleton.joints.length !== 20 || Object.keys(SPEC.covers).length !== 0 || SPEC.draft !== false
    || new Set(SPEC.parts.map(row => row.n)).size !== 416 || SPEC.parts.filter(p => p.stl_sha256).length !== 391
    || SPEC.parts.filter(p => p.ws).length !== 40 || SPEC.parts.filter(p => p.c === '#E6E5E0').length !== 45
    || SPEC.parts.filter(p => p.n.startsWith('loom_') && p.c === '#223438').length !== 25
    || SPEC.source.physical_release !== false || SPEC.source.strict_pad_qualified !== false
    || SPEC.schema !== 'hand20.working_viewer.r120l8.v1'
    || SPEC.parts.length !== 416 || SPEC.wireRig?.bundles.length !== 15 || SPEC.source.roll_deg !== -120
    || SPEC.source.lift_deg !== 8 || SPEC.source.motor_approval !== false || SPEC.source.load_qualified !== false
    || M?.schema !== 'hand20.r120l8.paths.v1') throw Error('Different model or missing guard')
  await checkPayload('spec', document.getElementById('spec').textContent)
  if (!Array.isArray(M.paths) || M.paths.length !== M.summary.staged_pass ||
      new Set(M.paths.map(p => p.id)).size !== M.paths.length) throw Error('Incomplete motion registration')
  if (M.paths.length && (SPEC.moves !== 'audited' || !SPEC.source.method || !SPEC.source.release
    || !SPEC.source.visual_hinges || !SPEC.source.visual_sweeps || !SPEC.source.inventory_sha256
    || !SPEC.source.allowlist_sha256 || SPEC.source.playback !== true
    || SPEC.source.inventory_sha256 !== '71d07a1f01666f4a07bf4c2ec65be07531f3fcea36b0f6877e2bbfc4969b4d00'
    || SPEC.source.method !== '166c4117d7058d1bfa3507548890986188dce09f4821f2969efbd5b555b07a59'
    || SPEC.source.display_sha256 !== 'b5afc52ef57ad50c0fa31a4da30f085effc33ab500eac41962664580ac455e21'
    || SPEC.source.visual_sweeps !== '84257813daa0d7c4399ff24659337e9807b23c29ea0ce258b4df57fe62f7b950'
    || SPEC.source.visual_hinges !== '49a2c61666fc8158b3504413fd5ca4e279305b6cb4b2536741b4e9d3c1eee0f7'
    || SPEC.source.allowlist_sha256 !== '51c9f62bbb9c1e419bc4cd48a70728741cf1418ca8ad4c6d9f268b279426f099'
    || SPEC.source.direct_sha256 !== 'f1e6cd79e27963dbce3badd35ddb95ae41fe1ce7d780b54dcd67dd27f4b619c4'
    || SPEC.source.program_sha256 !== '2ac2b141c2a092dd7b45f3d02f0602f240517d315aa078c186094be82e7e30c0'
    || SPEC.source.program_release !== '696bce0fa6a28483e06f910e1e8b3313f636890a8177af33b9cecbc9f815acf7'
    || M.summary.total !== 56 || M.paths.length !== 56 || M.paths.filter(p => p.guard?.native_id).length !== 44
    || M.summary.direct_total !== 44 || M.summary.direct_pass !== 34 || M.summary.direct_fail !== 10)) throw Error('Missing motion receipt')
  if (!M.paths.length && (SPEC.moves !== 'unavailable' || SPEC.source.playback !== false || M.samples.length)) throw Error('Missing motion data')
  const pad = name => name === 'round_ok' ? 'index' : /^pinch_(index|middle|ring|little)(?:\+fan)?$/.exec(name)?.[1] || null
  for (const path of M.paths) {
    const g = path.guard, w = path.waypoints
    const round = path.end === 'round_ok'
    if (w.some(k => k.name === 'near_ok') || path.start === 'round_ok' ||
        (!g.native_id && !round && !['neutral>open','neutral>rest','neutral>hero','neutral>personal','neutral>fist',
          'neutral>spread','open>personal','open>spread'].includes(path.id)) ||
        (path.end.replace(/\+fan$/, '') === 'fist' && !/^(via_)?fold(\+fan)?$/.test(w.at(-2).name)) ||
        (round && (w.length !== 3 || w[1].name !== 'ready_ok' || path.fan !== 'slim'
          || g.native_id || !['neutral','open','personal','rest'].includes(path.start)
          || joints.some((j,i) => w[2].q[i] !== SPEC.skeleton.poses.round_ok[j.name]
            || w[0].q[i] !== SPEC.skeleton.poses[path.start][j.name]
            || w[1].q[i] !== (j.digit === 'thumb' ? w[2].q[i] : .9*w[2].q[i]))))) throw Error('Invalid thumb staging')
    if (g?.verdict !== 'clear' || !g.waypoints_sha256 || !g.exact_sha256
      || g.scene_sha256 !== SPEC.source.scene || g.method_sha256 !== SPEC.source.method
      || g.program_sha256 !== SPEC.source.program_sha256 || g.legs.length !== w.length - 1
      || g.leg_samples.length !== g.legs.length || g.leg_samples.some(n => !Number.isInteger(n) || n < 1)
      || g.pad_permission.length !== w.length - 1 || !['slim', 'personal'].includes(path.fan)
      || g.pad_permission.some((x,i) => x !== ((i === 0 && pad(path.start)) || (i === w.length-2 && pad(path.end)) || null))
      || w.some(k => k.q.some((v,i) => v < joints[i].limits[0] || v > joints[i].limits[1]))
      || g.receipt_sha256 !== (g.native_id ? SPEC.source.allowlist_sha256 : round ? SPEC.source.display_sha256 : path.id === 'neutral>open' ? SPEC.source.visual_sweeps : SPEC.source.program_sha256) || g.motor_approval !== false || g.parts !== 416
      || g.wire_stamp !== SPEC.source.wires || w.length < 2 || w[0].s !== 0 || w.at(-1).s !== 1
      || w.some((p, i) => !Number.isFinite(p.s) || (i && w[i-1].s >= p.s) || p.q.length !== 20 || !p.q.every(Number.isFinite))
      || w[0].name !== path.start || w.at(-1).name !== path.end || path.id !== path.start + '>' + path.end)
      throw Error('Stale path receipt')
    registered.add(path)
  }
  verifiedInputs = true
}

/** Construct a direction from one immutable verified route. Never accept caller-supplied angles. */
function directedPath(source, reversed) {
  if (!verifiedInputs || !registered.has(source) || !M.paths.includes(source) || typeof reversed !== 'boolean') return null
  let row = { ...source, reversed }
  if (reversed) {
    const waypoints = [...source.waypoints].reverse().map(w => ({
      s: source.guard.native_id ? +(1 - w.s).toFixed(5) : 1 - w.s, name: w.name, q: w.q,
    }))
    const guard = { ...source.guard, pad_permission: [...source.guard.pad_permission].reverse() }
    guard.leg_samples = [...guard.leg_samples].reverse()
    guard.legs = [...guard.legs].reverse()
    row = { ...row, guard, id: source.end + '>' + source.start, start: source.end, end: source.start, waypoints }
  }
  fixedData(row)
  registered.add(row)
  return row
}

function motionTag(name, fan = 'slim') {
  const clean = name.replace(/^contact_/, 'pinch_')
  if (fan === 'slim' || clean === 'hero' || clean.endsWith('+fan')) return clean
  if (fan === 'personal') return `${clean}+fan`
  return clean
}

/** Exact verified path from start to end (reversing a stored path if needed), or null. */
function motionPath(start, end, fan = 'slim') {
  if (!M || typeof start !== 'string' || typeof end !== 'string' || !start || !end || start === end
    || !['slim', 'personal'].includes(fan)) return null
  const a = motionTag(start, fan), b = motionTag(end, fan)
  const fwd = M.paths.find(p => p.fan === fan && p.start === a && p.end === b)
  if (fwd) return directedPath(fwd, false)
  const rev = M.paths.find(p => p.fan === fan && p.start === b && p.end === a)
  return rev ? directedPath(rev, true) : null
}

/** The only things this page may say about clearance. */
const CHECK = {
  path: 'Checked path, nominal geometry',
  screen: 'Broad screen only, collisions possible',
  none: 'Not checked',
}
/** Why motion_guard refused a move. Too close is not the same as touching. */
const REFUSAL = {
  below_target: 'Below clearance target',
  contact: 'Parts touch in the model',
  inside: 'One part sits inside another in the model',
  screen: 'Stopped by the broad screen',
}
/** build.py attaches a clear `guard` only when motion_guard audited these exact parts, wires and waypoints. */
const guarded = path => path?.guard?.verdict === 'clear' && !!path.guard.waypoints_sha256 && !!SPEC.wireRig
  && (!workingMount || (verifiedInputs && registered.has(path)))
/** Anything audited without a clear verdict never plays. */
const refused = path => !!path?.guard && 'verdict' in path.guard && path.guard.verdict !== 'clear'
/** Only a clear move plays, and only with the audited wires on screen. Anything missing, stale or unknown stays still. */
const stopped = new Set(), routeKey = path => [path.start, path.end].sort().join() + path.fan
const playable = path => guarded(path) && !!hand?.wireRig && !stopped.has(routeKey(path))

/** Evaluate one joint configuration and stage metadata at s in [0, 1]. */
function sampleMotion(path, s) {
  if (workingMount && (!guarded(path) || !Number.isFinite(s) || s < 0 || s > 1)) throw Error('Invalid route or progress')
  const u = Math.min(1, Math.max(0, Number(s) || 0))
  const wps = path.waypoints, n = wps.length
  let seg = 0
  if (u >= wps[n - 1].s) seg = n - 2
  else for (let i = 0; i < n - 1; i++) if (u >= wps[i].s && u <= wps[i + 1].s) { seg = i; break }
  const w0 = wps[seg], w1 = wps[seg + 1], span = w1.s - w0.s
  const t = span <= 0 ? 0 : Math.min(1, Math.max(0, (u - w0.s) / span))
  const q = {}
  for (let i = 0; i < joints.length; i++) q[joints[i].name] = t === 0 ? w0.q[i] : t === 1 ? w1.q[i] : w0.q[i] + t * (w1.q[i] - w0.q[i])
  return { q, s: u, stageIndex: seg, stageCount: n - 1, fromStage: w0.name, toStage: w1.name }
}
