// ---- Geometry payload. Mirrors pack() in mesh.py.

const SPEC = JSON.parse(document.getElementById('spec').textContent)

async function inflate(id) {
  const node = document.getElementById(id)
  const text = atob(node.textContent.trim())
  node.remove()
  const bytes = new Uint8Array(text.length)
  for (let i = 0; i < text.length; i++) bytes[i] = text.charCodeAt(i)
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('deflate'))
  return new Uint8Array(await new Response(stream).arrayBuffer())
}

function decodeMesh(info, data) {
  const { v, i: count, lo, step } = info
  let at = info.at
  const position = new Float32Array(v * 3), normal = new Float32Array(v * 3), index = new Uint32Array(count)
  for (let k = 0; k < 3; k++) {
    let value = 0
    for (let n = 0; n < v; n++) {
      const j = at + k * v + n, z = data[j] | data[j + 3 * v] << 8
      value = value + (z & 1 ? -(z >> 1) - 1 : z >> 1) & 65535
      position[3 * n + k] = lo[k] + value * step
    }
  }
  at += 6 * v
  let a = 0, b = 0
  for (let n = 0; n < v; n++) {
    let z = data[at + n]
    a = a + (z & 1 ? -(z >> 1) - 1 : z >> 1) << 24 >> 24
    z = data[at + v + n]
    b = b + (z & 1 ? -(z >> 1) - 1 : z >> 1) << 24 >> 24
    let x = a / 127, y = b / 127
    const w = 1 - Math.abs(x) - Math.abs(y)
    if (w < 0) {
      const t = (1 - Math.abs(y)) * (x >= 0 ? 1 : -1)
      y = (1 - Math.abs(x)) * (y >= 0 ? 1 : -1)
      x = t
    }
    const s = 1 / Math.hypot(x, y, w)
    normal[3 * n] = x * s; normal[3 * n + 1] = y * s; normal[3 * n + 2] = w * s
  }
  at += 2 * v
  let next = 0
  for (let n = 0; n < count; n++) {
    const code = data[at + n] | data[at + count + n] << 8 | data[at + 2 * count + n] << 16 | data[at + 3 * count + n] << 24
    index[n] = next - code
    if (!code) next++
  }
  at += 4 * count
  const g = new THREE.BufferGeometry()
  if (info.z) g.setAttribute('zone', new THREE.BufferAttribute(data.slice(at, at + v), 1, true))
  g.setAttribute('position', new THREE.BufferAttribute(position, 3))
  g.setAttribute('normal', new THREE.BufferAttribute(normal, 3))
  g.setIndex(new THREE.BufferAttribute(index, 1))
  return g
}
