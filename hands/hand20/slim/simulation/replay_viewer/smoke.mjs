// Opens the built page from file:// in installed Chrome and drives it. Processor drawing only, never the graphics card.
//   node slim/simulation/replay_viewer/smoke.mjs PAGE [screenshot folder] [--no-webgl]
// No packages. Exits nonzero on a page error, a network request or a wrong result.
import { spawn } from 'node:child_process'
import { existsSync, mkdirSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join, resolve } from 'node:path'
import { pathToFileURL } from 'node:url'

const args = process.argv.slice(2), plain = args.includes('--no-webgl'), [file, shots] = args.filter(a => a !== '--no-webgl')
const chrome = [process.env.CHROME, '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(p => p && existsSync(p))
if (!file || !chrome) { console.error(chrome ? 'usage: smoke.mjs PAGE [FOLDER] [--no-webgl]' : 'Chrome not found, set CHROME'); process.exit(2) }
if (shots) mkdirSync(shots, { recursive: true })
const profile = mkdtempSync(join(tmpdir(), 'replay-'))
const child = spawn(chrome, ['--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run', '--disable-extensions', '--disable-background-networking', '--hide-scrollbars',
  '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE localhost', ...(plain ? ['--disable-gpu', '--disable-webgl', '--disable-webgl2'] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader']), 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] })
const finish = code => { child.kill(); setTimeout(() => { rmSync(profile, { recursive: true, force: true, maxRetries: 5 }); process.exit(code) }, 400) }
setTimeout(() => { console.error('timed out after 280 s'); finish(1) }, 280_000).unref()

const endpoint = await new Promise(r => { let t = ''; child.stderr.on('data', d => { t += d; const m = t.match(/ws:\/\/\S+/); if (m) r(m[0]) }) })
const ws = new WebSocket(endpoint)
await new Promise(r => ws.onopen = r)
let id = 0
const waiting = new Map(), problems = [], requests = []
ws.onmessage = ({ data }) => {
  const m = JSON.parse(data)
  if (m.id) { const w = waiting.get(m.id); waiting.delete(m.id); m.error ? w.no(Error(m.error.message)) : w.yes(m.result) }
  if (m.method === 'Runtime.exceptionThrown') problems.push(m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text)
  if (m.method === 'Runtime.consoleAPICalled' && m.params.type === 'error' && !(plain && /WebGL/.test(m.params.args[0]?.value))) problems.push(m.params.args.map(a => a.value ?? a.description).join(' '))
  if (m.method === 'Network.requestWillBeSent') requests.push(m.params.request.url.slice(0, 90))
}
const send = (method, params = {}, sessionId) => new Promise((yes, no) => { waiting.set(++id, { yes, no }); ws.send(JSON.stringify({ id, method, params, sessionId })) })
const { targetId } = await send('Target.createTarget', { url: 'about:blank' })
const { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true })
const page = (m, p) => send(m, p, sessionId)
const run = async code => {
  const r = await page('Runtime.evaluate', { expression: `(async()=>{${code}})()`, awaitPromise: true, returnByValue: true })
  if (r.exceptionDetails) throw Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text)
  return r.result.value
}
const wait = ms => new Promise(r => setTimeout(r, ms))
const until = async (code, ms = 20000) => { const end = Date.now() + ms; while (Date.now() < end) { if (await run(`return ${code}`)) return; await wait(50) } throw Error('never true: ' + code) }
const size = (width, height, mobile = false) => page('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: 1, mobile })
const shoot = async name => { await until('!replay.dirty'); await wait(60); if (shots) writeFileSync(join(shots, name + '.png'), Buffer.from((await page('Page.captureScreenshot', { format: 'png' })).data, 'base64')) }
const tap = async s => { const [x, y] = await run(`const e=document.querySelector(${JSON.stringify(s)});e.scrollIntoView({block:'nearest'});const r=e.getBoundingClientRect();return [r.x+r.width/2,r.y+r.height/2]`); for (const type of ['mousePressed', 'mouseReleased']) await page('Input.dispatchMouseEvent', { type, x, y, button: 'left', clickCount: 1 }) }
const key = async k => { for (const type of ['keyDown', 'keyUp']) await page('Input.dispatchKeyEvent', { type, key: k, code: k, windowsVirtualKeyCode: { ArrowRight: 39, ArrowLeft: 37 }[k] }) }
let bad = 0, done = 0
const check = (name, ok, detail = '') => { done++; bad += !ok; console.log(ok ? 'ok  ' : 'FAIL', name, detail) }
const text = s => run(`return document.querySelector(${JSON.stringify(s)}).innerText.replace(/\\u00a0/g,' ')`)

try {
  for (const d of ['Page', 'Runtime', 'Network']) await page(d + '.enable')
  await size(1440, 900)
  const url = pathToFileURL(resolve(file)).href, began = Date.now()
  await page('Page.navigate', { url })
  await until(`document.body?.dataset.ready==='true'`, 30000)
  check('opens from disk', url.startsWith('file:'), `${((Date.now() - began) / 1000).toFixed(1)} s`)
  check(plain ? 'draws without WebGL' : 'draws with WebGL', await run('return document.body.dataset.draw') === (plain ? 'plain' : 'webgl'))
  check('opens on a grip', await run(`return replay.app.trial===0&&replay.app.view==='contact'&&replay.drawnParts().size>0`))
  const trials = await run('return replay.SPEC.trials.map(t=>({label:t.label,group:t.group,sets:t.sets,wires:t.wires,missing:t.missing,note:t.note,frames:t.frames,final:t.final,clean:t.verdict.clean,raw:t.verdict.raw,n:t.verdict.reasons.length}))'), final = await run('return replay.SPEC.final')
  const banner = await text('#status')
  check('says what it is', final ? /Simulation only/.test(banner) : /Not a result/.test(banner), banner)

  for (let k = 0; k < trials.length; k++) {
    const t = trials[k]
    await run(`replay.choose(${k});replay.view('hand')`)
    const head = await text('#verdict')
    check(`${t.label}: result matches the record`, /^clean_/.test(t.raw) === t.clean && head.includes(t.clean ? 'Clean in this run' : 'no credit as a grip') && (t.clean ? t.n === 0 : t.n > 0), `${t.raw}, ${t.n} reasons`)
    const often = await run(`const e=document.getElementById('often');return e.hidden?null:e.innerText`), told = await text('#limits')
    check(`${t.label}: counts are the ones in its tables`, t.sets ? t.sets.rows.flat().every(x => often.includes(x)) && t.sets.heads.every(x => often.includes(x)) : often === null, t.sets ? t.sets.rows.map(r => r.join(' ')).join('; ') : 'no table')
    check(`${t.label}: says what is known of its wires`, told.includes(t.wires ? 'they cleared the object' : 'has not been checked for this run') && (!t.wires?.flaws || await run(`return document.getElementById('source').textContent.includes('known flaw of the drawn curve')`)))
    if (t.missing.length) check(`${t.label}: says what was not recorded`, told.includes('Some numbers were not recorded') && await run(`replay.show(90);return /Friction not recorded/.test(document.getElementById('touch').innerText)&&!/friction limit/.test(document.getElementById('touch').innerText)&&/Not recorded/.test(document.querySelector('#now dl').innerText)`))
    if (t.group) check(`${t.label}: only its own group is listed`, await run(`return document.querySelector('#groups [aria-pressed=true]').dataset.group===${JSON.stringify(t.group)}&&[...document.querySelectorAll('#trials [data-trial]')].every(b=>replay.SPEC.trials[b.dataset.trial].group===${JSON.stringify(t.group)})`))
    // The browser places each link and dot itself, so compare it with the recorded contact points.
    const worst = await run(`let w=0;const A=replay.frames[${k}];for(let i=0;i<A.length;i++){replay.show(i);for(const c of A[i].c){const m=replay.hand.find(m=>m.userData.part===c.n&&m.userData.kind==='slab').matrix.clone().invert().elements,a=c.at;const p=[0,1,2].map(r=>m[r]*a[0]+m[4+r]*a[1]+m[8+r]*a[2]+m[12+r]);const g=replay.hand.find(m=>m.userData.part===c.n&&m.userData.kind==='slab').geometry;g.computeBoundingBox();const b=g.boundingBox;w=Math.max(w,b.min.x-p[0],p[0]-b.max.x,b.min.y-p[1],p[1]-b.max.y,b.min.z-p[2],p[2]-b.max.z)}}return w`)
    const tag = await text(`#trials [data-trial="${k}"]`), stamp = await text('#stamp')
    check(`${t.label}: labelled ${t.clean ? 'clean' : 'rejected'} on its tab and picture`, [tag, stamp].every(x => /Clean/.test(x) === t.clean && /Rejected/.test(x) !== t.clean) && (t.final || /not a result/.test(stamp)), stamp)
    check(`${t.label}: every contact sits on its own part`, worst < .3, `${worst.toFixed(3)} mm outside at worst`)
    const seen = await run(`const A=replay.frames[${k}];let ok=true;for(const i of [0,40,70,A.length-1]){replay.show(i);const li=[...document.querySelectorAll('#touch li[data-part]')].map(e=>e.dataset.part).sort().join();ok&&=li===A[i].c.map(c=>c.n).sort().join()&&Math.abs(replay.object.position.z-A[i].o[2])<1e-9}return ok`)
    check(`${t.label}: list and object follow the recorded frame`, seen)
    await run('replay.show(replay.frames[replay.app.trial].length-1)')
    await shoot(`trial${k + 1}-end`)
    const at = await run(`const r=replay.SPEC.trials[${k}].verdict.reasons.find(r=>r.n);if(r)replay.seek(r);else{replay.show(50);replay.view('contact')}return r?[r.n,replay.drawnParts().has(r.n)]:null`)
    if (at) check(`${t.label}: a reason opens the moment it happened`, at[1], at[0])
    await shoot(`trial${k + 1}-contact`)
    if (plain && !k) {
      const floor = await run(`const c=document.getElementById('view'),g=c.getContext('2d');return [.03,.3,.7,.97].map(x=>[...g.getImageData(c.width*x|0,c.height*.96|0,1,1).data].slice(0,3))`), off = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])))
      check('the table is whole in the plain drawing', floor.every(x => off(x, floor[0]) < 6 && off(x, [228, 231, 228]) > 12), floor.join(' | '))
    }
    if (at) check(`${t.label}: the wrong part is called out`, /must not/.test(await text('#touch')))
    else if (!t.clean) check(`${t.label}: says why it failed`, (await run(`return document.querySelectorAll('#verdict li').length`)) === t.n && t.n > 0, `${t.n} reasons`)
  }
  // Playback may only ever show recorded frames, in order, at the right pace.
  await run(`replay.choose(0);replay.speed(1);window.seen=[];const s=replay.object;const f=()=>{seen.push([replay.app.frame,s.position.z]);if(seen.length<4000&&!window.halt)requestAnimationFrame(f)};f()`)
  const start = Date.now()
  await tap('#play'); await until('replay.app.frame>=20', 15000); await tap('#play')
  const took = (Date.now() - start) / 1000
  const played = await run(`window.halt=1;const A=replay.frames[0];return {last:replay.app.frame,t:A[replay.app.frame].t,ordered:seen.every((x,i)=>!i||x[0]>=seen[i-1][0]),recorded:seen.every(x=>Math.abs(x[1]-A[x[0]].o[2])<1e-9),stopped:!replay.app.playing}`)
  check('plays recorded frames only, in order', played.ordered && played.recorded && played.stopped && played.last >= 20 && played.t <= took + .05, `reached ${played.t} s after ${took.toFixed(1)} s`)
  await tap('#next'); check('one step is one recorded frame', await run('return replay.app.frame') === played.last + 1)
  await run(`document.getElementById('scrub').focus()`); await key('ArrowRight')
  check('arrow key steps the timeline', await run('return replay.app.frame') === played.last + 2)
  const surfaces = () => run(`replay.view('hand');const real=document.getElementById('real').checked;return [real,replay.hand.every(m=>m.visible===(['cad','look'].includes(m.userData.kind)===real))]`)
  const first = await surfaces(); await tap('#real'); const other = await surfaces()
  check('the switch swaps the whole hand between CAD and collision shapes', first[1] && other[1] && first[0] === !plain && other[0] === plain, `opened on ${first[0] ? 'CAD' : 'collision shapes'}`)
  await run(`replay.choose(${Math.min(1, trials.length - 1)});replay.show(90);replay.view('contact')`); await shoot('real-surface'); await tap('#real')
  const limits = await text('#limits')
  check('limits are on the page', ['Simulation only', 'Nothing is soft', 'Shapes are simplified', 'One start position'].every(x => limits.includes(x)))

  for (const [w, h, mobile] of [[390, 844, true], [320, 640, true], [844, 390, true], [820, 1180, true], [1024, 700, false]]) {
    await size(w, h, mobile); await wait(120)
    const fit = await run(`return [document.documentElement.scrollWidth-innerWidth,[...document.querySelectorAll('#keys button,#trials button,#groups button,#views button')].filter(b=>b.offsetParent&&b.scrollWidth>b.clientWidth+1).length]`)
    const edge = await run(`return document.getElementById('scene').getBoundingClientRect().right-document.getElementById('stamp').getBoundingClientRect().right`)
    // A page that is too wide makes a phone zoom out, which hides the overflow, so look for what sticks out.
    const out = await run(`return [...document.querySelectorAll('body *')].filter(e=>e.offsetParent&&!e.closest('#groups,#trials,svg')&&e.getBoundingClientRect().right>${w}+1).map(e=>e.tagName+(e.id?'#'+e.id:'')+' '+Math.round(e.getBoundingClientRect().right)).slice(0,6)`)
    check(`fits ${w} × ${h}`, fit[0] <= 0 && !fit[1] && edge >= 15 && !out.length && await run('return innerWidth') === w, [...fit, await run('return innerWidth'), ...out].join(', '))
    if (w < 560) check('every run is in sight or cut by the edge', await run(`replay.choose(0);return ['#trials button','#groups button'].every(q=>{const b=[...document.querySelectorAll(q)].map(e=>e.getBoundingClientRect()),e=b.at(-1);return !e||e.right<=innerWidth||b.some(r=>r.left<innerWidth-12&&r.right>innerWidth)})`), await run(`return ['#trials button','#groups button'].map(q=>[...document.querySelectorAll(q)].map(e=>e.getBoundingClientRect()).map(r=>`+'`${Math.round(r.left)}-${Math.round(r.right)}`'+`).join(' ')).join(' | ')`))
    if (w === 390) { await run('replay.choose(0);replay.show(78);replay.view("contact");scrollTo(0,0)'); await shoot('phone-top'); await run('scrollTo(0,420)'); await shoot('phone-verdict'); await run('scrollTo(0,99999)'); await shoot('phone-limits'); if (trials[0].group) { await run('scrollTo(0,0)'); await tap('#groups button:nth-child(2)'); check('a group opens its first run', await run(`return replay.app.trial`) === trials.findIndex(t => t.group !== trials[0].group)); await run('replay.show(78);replay.view("contact");scrollTo(0,0)'); await shoot('phone-group2') } }
    if (w === 844 || w === 1024) await shoot(`fit-${w}`)
  }
  check('no network requests', requests.every(u => u.startsWith('file:') || u.startsWith('data:') || u.startsWith('blob:')), requests.filter(u => /^http/.test(u)).join())
  check('no page errors', !problems.length, problems.join(' | ').slice(0, 400))
} catch (e) { check('ran to the end', false, String(e.stack || e)) }
console.log(bad ? `${bad} of ${done} checks failed` : `all ${done} checks passed`)
finish(bad ? 1 : 0)
