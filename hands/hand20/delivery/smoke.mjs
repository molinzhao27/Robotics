// Opens a delivery page from file:// in headless Chrome with the network cut off,
// follows its own local pages (not the 3D viewer) and checks each at four sizes.
//   node delivery/smoke.mjs dist/index.html [screenshot folder]
// Needs Chrome and Node 22+. No packages, no server. Exits nonzero on any problem.
import { spawn } from 'node:child_process'
import { existsSync, mkdirSync, mkdtempSync, readdirSync, rmSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { dirname, join, relative, resolve, sep } from 'node:path'
import { fileURLToPath, pathToFileURL } from 'node:url'

const [file, shots] = process.argv.slice(2)
const chrome = [process.env.CHROME, '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(p => p && existsSync(p))
if (!file || !existsSync(file) || !chrome) { console.error(chrome ? 'usage: smoke.mjs PAGE [FOLDER]' : 'Chrome not found, set CHROME'); process.exit(2) }
if (shots) mkdirSync(shots, { recursive: true })

const root = dirname(resolve(file))
const profile = mkdtempSync(join(tmpdir(), 'hand20-index-'))
const child = spawn(chrome, ['--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run', '--no-default-browser-check', '--disable-extensions', '--disable-background-networking', '--disable-component-update', '--host-resolver-rules=MAP * ~NOTFOUND', '--hide-scrollbars', 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] })
let done = false
const finish = code => {
  if (done) return
  done = true
  child.once('exit', () => { rmSync(profile, { recursive: true, force: true, maxRetries: 5, retryDelay: 100 }); process.exit(code) })
  child.kill()
  setTimeout(() => { child.kill('SIGKILL') }, 3000)
}
setTimeout(() => { console.error('timed out after 150 s'); finish(1) }, 150_000)

let passed = 0
const failed = []
const check = (name, ok, detail = '') => { if (ok) passed++; else { failed.push(name); console.log('FAIL', name, detail) } }

try {
  const endpoint = await new Promise((yes, no) => {
    let text = ''
    child.on('error', no)
    child.stderr.on('data', d => { text += d; const m = text.match(/ws:\/\/\S+/); if (m) yes(m[0]) })
  })
  const socket = new WebSocket(endpoint)
  await new Promise((yes, no) => { socket.onopen = yes; socket.onerror = no })
  let id = 0, session
  const waiting = new Map(), problems = [], requests = []
  socket.onmessage = ({ data }) => {
    const m = JSON.parse(data)
    if (m.id) { const w = waiting.get(m.id); waiting.delete(m.id); m.error ? w.no(Error(m.error.message)) : w.yes(m.result) }
    if (m.method === 'Runtime.exceptionThrown') problems.push(m.params.exceptionDetails.text)
    if (m.method === 'Log.entryAdded' && ['error', 'warning'].includes(m.params.entry.level)) problems.push(m.params.entry.text)
    if (m.method === 'Network.requestWillBeSent') requests.push(m.params.request.url)
    if (m.method === 'Network.loadingFailed') problems.push(m.params.errorText)
  }
  const send = (method, params = {}, sessionId = session) => new Promise((yes, no) => { waiting.set(++id, { yes, no }); socket.send(JSON.stringify({ id, method, params, sessionId })) })
  const run = async expression => (await send('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true })).result.value
  const { targetId } = await send('Target.createTarget', { url: 'about:blank' })
  session = (await send('Target.attachToTarget', { targetId, flatten: true })).sessionId
  for (const domain of ['Page', 'Runtime', 'Network', 'Log']) await send(domain + '.enable')

  const queue = [pathToFileURL(resolve(file)).href]
  // Also discover manually staged standalone Contour viewers under dist/contour/viewer/.
  const contourViewerDir = join(root, 'contour', 'viewer')
  if (existsSync(contourViewerDir)) {
    for (const entry of readdirSync(contourViewerDir).sort()) {
      if (entry.endsWith('.html')) {
        const vurl = pathToFileURL(join(contourViewerDir, entry)).href
        if (!queue.includes(vurl)) queue.push(vurl)
      }
    }
  }
  const sizes = [['desk', 1440, 900, false], ['short', 1280, 680, false], ['phone', 390, 844, true], ['small', 360, 640, true]]
  for (let i = 0; i < queue.length && i < 200; i++) {
    const url = queue[i]
    const where = relative(root, fileURLToPath(url)).split(sep).join('/')
    const slug = where.replace(/\.html$/, '').replaceAll('/', '--')
    const isStandaloneViewer = where.startsWith('contour/viewer/') || /^contour\/contour-.*\.html$/.test(where)
    for (const [name, width, height, mobile] of sizes) {
      await send('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: 1, mobile })
      await send('Page.navigate', { url })
      for (let n = 0; n < 200 && !(await run(`location.href === ${JSON.stringify(url)} && document.readyState === 'complete'`)); n++) await new Promise(r => setTimeout(r, 50))
      const seen = await run(`({
        title: document.title,
        wide: document.documentElement.scrollWidth,
        tall: document.documentElement.scrollHeight,
        styled: getComputedStyle(document.body).backgroundColor,
        canvas: (() => { const c = document.querySelector('canvas'); return c ? { w: c.getBoundingClientRect().width, h: c.getBoundingClientRect().height } : null })(),
        broken: [...document.images].filter(i => !i.naturalWidth).map(i => i.getAttribute('src')),
        anchors: [...document.querySelectorAll('a[href^="#"]')].filter(a => !document.getElementById(a.hash.slice(1))).map(a => a.hash),
        primary: document.querySelector('[data-primary]')?.getBoundingClientRect().bottom ?? null,
        pages: [...document.querySelectorAll('a[href]')].map(a => a.href.split('#')[0]).filter(h => h.startsWith('file:') && h.endsWith('.html'))
      })`)
      const at = `${where} @${name}`
      if (isStandaloneViewer) {
        check(`${at}: viewer opens, dark WebGL backdrop`, seen.title.startsWith('HAND20') && seen.styled === 'rgb(12, 14, 15)', `${seen.title} (${seen.styled})`)
        check(`${at}: viewer canvas sized`, Boolean(seen.canvas && seen.canvas.w > 0 && seen.canvas.h > 0), JSON.stringify(seen.canvas))
      } else {
        check(`${at}: opens, styled`, seen.title.startsWith('HAND20') && seen.styled === 'rgb(11, 11, 11)', seen.title)
      }
      check(`${at}: no sideways scroll`, seen.wide <= width, `${seen.wide} of ${width} px`)
      check(`${at}: pictures load`, seen.broken.length === 0, seen.broken.join(' '))
      check(`${at}: section links land`, seen.anchors.length === 0, seen.anchors.join(' '))
      // The main actions must not need a scroll. The smallest phone is allowed one.
      if (!isStandaloneViewer && seen.primary !== null && name !== 'small') check(`${at}: main actions on the first screen`, seen.primary <= height, `end at ${Math.round(seen.primary)} of ${height} px`)
      for (const next of seen.pages) {
        const inside = fileURLToPath(next).startsWith(root + sep)
        if (inside && !next.includes('/dist/viewer/') && !next.endsWith('/viewer/hand20.html') && !queue.includes(next)) queue.push(next)
      }
      if (shots && name !== 'small') {
        const { data } = await send('Page.captureScreenshot', { format: 'png' })
        writeFileSync(join(shots, `${slug}-${name}.png`), Buffer.from(data, 'base64'))
        if (name !== 'short') {
          const full = await send('Page.captureScreenshot', { format: 'png', captureBeyondViewport: true, clip: { x: 0, y: 0, width, height: Math.min(seen.tall, 9000), scale: 1 } })
          writeFileSync(join(shots, `${slug}-${name}-full.png`), Buffer.from(full.data, 'base64'))
        }
      }
    }
  }
  const outside = requests.filter(u => !/^(file|data|about):/.test(u))
  check('nothing asks the network', outside.length === 0, outside.slice(0, 3).join(' '))
  check('no page errors', problems.length === 0, problems.slice(0, 3).join(' | '))
  console.log(`${queue.length} pages at ${sizes.length} sizes: ${passed} passed, ${failed.length} failed`)
  finish(failed.length ? 1 : 0)
} catch (error) {
  console.error(error.message)
  finish(1)
}
