// Offline headless Chrome QA for any Contour viewer: revised fork, v4.2 or earlier fitted tips.
// Relocates the HTML to a fresh temp folder, blocks network, and tests WebGL2 or --no-webgl CPU fallback.
//   node contour/viewer/smoke.mjs /path/to/contour-fork.html [shots_dir] [--no-webgl]
import { spawn } from 'node:child_process'
import { copyFileSync, existsSync, mkdirSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { basename, join, resolve } from 'node:path'
import { pathToFileURL } from 'node:url'

const rawArgs = process.argv.slice(2)
const noWebGL = rawArgs.includes('--no-webgl')
const [file, shots] = rawArgs.filter(a => a !== '--no-webgl')
const chrome = [process.env.CHROME, '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(p => p && existsSync(p))
if (!file || !chrome) { console.error(chrome ? 'usage: smoke.mjs PAGE [FOLDER] [--no-webgl]' : 'Chrome not found'); process.exit(2) }
if (shots) mkdirSync(shots, { recursive: true })

// Relocate a standalone copy to verify zero relative-path or host-folder dependencies
const work = mkdtempSync(join(tmpdir(), 'contour-viewer-'))
const profile = join(work, 'profile')
const relocated = join(work, basename(file))
copyFileSync(resolve(file), relocated)

const flags = [
  '--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`,
  '--no-first-run', '--disable-extensions', '--disable-background-networking', '--hide-scrollbars',
  '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE localhost',
  ...(noWebGL ? ['--disable-webgl', '--disable-webgl2'] : process.platform === 'darwin' ? ['--use-angle=metal'] : []),
  'about:blank',
]
const child = spawn(chrome, flags, { stdio: ['ignore', 'ignore', 'pipe'] })
const finish = code => { child.kill(); setTimeout(() => { rmSync(work, { recursive: true, force: true, maxRetries: 5 }); process.exit(code) }, 400) }
setTimeout(() => { console.error('timed out after 140 s'); finish(1) }, 140_000).unref()

const endpoint = await new Promise(r => { let t = ''; child.stderr.on('data', d => { t += d; const m = t.match(/ws:\/\/\S+/); if (m) r(m[0]) }) })
const ws = new WebSocket(endpoint)
await new Promise(r => ws.onopen = r)
let id = 0
const waiting = new Map(), problems = [], requests = []
ws.onmessage = ({ data }) => {
  const m = JSON.parse(data)
  if (m.id) { const w = waiting.get(m.id); waiting.delete(m.id); m.error ? w.no(Error(m.error.message)) : w.yes(m.result) }
  if (m.method === 'Runtime.exceptionThrown') problems.push(m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text)
  if (m.method === 'Runtime.consoleAPICalled' && ['error', 'warning'].includes(m.params.type)) problems.push(m.params.args.map(a => a.value ?? a.description).join(' '))
  if (m.method === 'Log.entryAdded' && m.params.entry.level === 'error') problems.push(m.params.entry.text)
  if (m.method === 'Network.requestWillBeSent') requests.push(m.params.request.url.slice(0, 90))
}
const { targetId } = await send('Target.createTarget', { url: 'about:blank' })
const { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true })
function send(method, params = {}, sessionId) { return new Promise((yes, no) => { waiting.set(++id, { yes, no }); ws.send(JSON.stringify({ id, method, params, sessionId })) }) }
const page = (m, p) => send(m, p, sessionId)
const run = async code => {
  const r = await page('Runtime.evaluate', { expression: `(async()=>{${code}})()`, awaitPromise: true, returnByValue: true })
  if (r.exceptionDetails) throw Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text)
  return r.result.value
}
const wait = ms => new Promise(r => setTimeout(r, ms))
const until = async (code, ms = 25000) => { const end = Date.now() + ms; while (Date.now() < end) { if (await run(`return ${code}`)) return; await wait(60) } throw Error('never true: ' + code) }
const size = (width, height, mobile = false, scale = 1) => page('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: scale, mobile })
// The CPU drawing takes seconds to settle, so it is pictured less often. Every check still runs.
const shoot = async (name, both = true) => {
  if (!shots || (noWebGL && !both)) return
  await until('contourViewer.stage.settled', noWebGL ? 45000 : 25000)
  const { data } = await page('Page.captureScreenshot', { format: 'png' })
  writeFileSync(join(shots, name + '.png'), Buffer.from(data, 'base64'))
}
const results = []
const check = (name, ok, detail = '') => { results.push([ok, name, detail]); console.log(ok ? 'ok  ' : 'FAIL', name, detail) }

try {
  for (const d of ['Page', 'Runtime', 'Network', 'Log']) await page(d + '.enable')
  await size(1440, 900)
  const began = Date.now(), url = pathToFileURL(relocated).href
  await page('Page.navigate', { url })
  await until(`document.body?.dataset.ready==='done'`, noWebGL ? 45000 : 25000)
  check('opens relocated copy from file://', url.startsWith('file:'), `${((Date.now() - began) / 1000).toFixed(1)} s`)
  const draw = await run(`return [document.body.dataset.draw, !!contourViewer.stage.soft, !document.getElementById('plain').hidden]`)
  check(noWebGL ? 'blocked WebGL falls back to CPU renderer' : 'WebGL2 renderer active', noWebGL ? draw[0] === 'plain' && draw[1] && draw[2] : draw[0] === 'full' && !draw[1] && !draw[2], draw.join(', '))
  await until(`document.body.dataset.loaded==='true'`, noWebGL ? 45000 : 25000)

  const inv = await run(`const v=contourViewer;return {parts:v.parts.length,placed:v.parts.filter(p=>p.slot).length,envs:v.parts.filter(p=>p.env).length,poses:v.SPEC.pose_order,pinchName:v.SPEC.poses.pinch_index?.name,pinchLine:v.SPEC.poses.pinch_index?.line}`)
  check('all 399 parts and 16 keepout envelopes present', inv.parts === 399 && inv.placed === 399 && inv.envs === 16, `${inv.placed}/${inv.parts} parts, ${inv.envs} envelopes`)
  const tips = await run(`const v=contourViewer;return ['index','middle','ring','little'].map(d=>v.parts.find(p=>p.n==='metal_'+d+'_distal_tip')).map(p=>{
    const one=new (v.stage.camera.position.constructor)();const m=p.activeSlot.batch,box=m.getBoundingBoxAt(m.getGeometryIdAt(p.activeSlot.id),(m.boundingBox||(m.computeBoundingBox(),m.boundingBox)).clone());
    return +box.getSize(one).length().toFixed(1)})`)
  check('all four fingertips are drawn at full size', tips.every(x => x > 8 && x < 25), tips.join(', ') + ' mm across')
  // Each version may state only its own gaps.
  const kind = await run(`return contourViewer.SPEC.edition.id`)
  const honest = line => /not a closed grip/i.test(line) && (kind === 'fitted' ? !/\d mm/.test(line) : line.includes(kind === 'v42' ? '4.52 mm' : '4.51 mm') && line.includes('fork'))
  check('Pinch approach states only what was measured', inv.pinchName === 'Pinch approach' && honest(inv.pinchLine), `${kind}. ${inv.pinchName}: ${inv.pinchLine}`)
  const who = await run(`return [document.querySelector('.mark').textContent, document.title, document.getElementById('status').textContent]`)
  check('page says it is the alternate hand, not Slim', /Contour.*alternate/i.test(who[0]) && /alternate/.test(who[1]) && /Not HAND20 Slim/.test(who[2]), who.join(' / '))
  const about = await run(`contourViewer.openPanel('info');const t=document.getElementById('body').textContent;contourViewer.openPanel('');return t`)
  check('About names the hand, version and drives', about.includes('not the HAND20 Slim hand') && about.includes('20 Mosrac J1506') && (kind === 'fork') === about.includes('This is the current version') && about.includes('Nothing here has been built'))
  check('twenty drives sit in the drives layer', await run(`return new Set(contourViewer.parts.filter(p=>p.k==='drives').map(p=>p.n.replace(/_(stator|rotor|contacts)$/,''))).size`) === 20)
  const paint = await run(`const v=contourViewer,at=n=>{const p=v.parts.find(p=>p.n===n),c=p.activeSlot.batch.getColorAt(p.activeSlot.id,p.base.clone());return c.getHexString()};
    const name='c03_index_strand_D',a=at(name);v.openPanel('layers');document.querySelector('[data-colour=cad]').click();const b=at(name);document.querySelector('[data-colour=cad]').click();const c=at(name);v.openPanel('');return [a,b,c]`)
  check('steel cable looks like steel until CAD colours are asked for', paint[0] === 'b9bdbe' && paint[1] === '1f77b4' && paint[2] === paint[0], paint.join(' > '))
  await shoot('desk-neutral')

  // Distinct named poses (graceful + pinch_index + fist)
  await run(`await contourViewer.choosePose('graceful')`)
  await shoot('desk-graceful', false)
  await run(`await contourViewer.choosePose('pinch_index')`)
  const pinchUi = await run(`return [document.getElementById('name').textContent, document.getElementById('line').textContent]`)
  check('Pinch approach UI shows honest label & gap note', pinchUi[0] === 'Pinch approach' && honest(pinchUi[1].replace(/\u00a0/g, ' ')), pinchUi.join(' — '))
  await shoot('desk-pinch-approach', false)
  await run(`await contourViewer.choosePose('neutral')`)

  // Layer toggles: transmission & reference separate
  await run(`contourViewer.openPanel('layers')`)
  const layerCheck = await run(`
    document.querySelector('[data-layer=reference]').click();
    const refOff = contourViewer.parts.filter(p=>p.k==='reference'&&p.mode==='show').length;
    document.querySelector('[data-layer=reference]').click();
    const refOn = contourViewer.parts.filter(p=>p.k==='reference'&&p.mode==='show').length;
    return [refOff, refOn]`)
  check('reference keepout layer toggles cleanly', layerCheck[0] === 0 && layerCheck[1] >= 16, `off=${layerCheck[0]}, on=${layerCheck[1]}`)
  await run(`contourViewer.app.layers.structure=false;contourViewer.app.layers.drives=false;contourViewer.app.layers.reference=false;contourViewer.syncVisibility();contourViewer.openPanel('')`)
  await shoot('desk-transmission', false)
  await run(`contourViewer.app.layers.structure=true;contourViewer.app.layers.drives=true;contourViewer.app.layers.reference=true;contourViewer.syncVisibility()`)

  // Digit isolation + Home
  await run(`contourViewer.isolateDigit('index')`)
  const iso = await run(`return [contourViewer.parts.filter(p=>p.d==='index'&&p.mode==='show').length, contourViewer.parts.filter(p=>p.d!=='index'&&p.mode==='show').length]`)
  check('digit isolation isolates index cleanly', iso[0] > 20 && iso[1] === 0, `index=${iso[0]}, other=${iso[1]}`)
  await run(`await contourViewer.goHome(0)`)
  const homeOk = await run(`return contourViewer.app.digit==='all' && contourViewer.parts.filter(p=>p.mode==='show').length===399`)
  check('Home resets isolation and framing', homeOk)

  // Click part inspection
  const spot = await run(`const [w,H]=contourViewer.stage.size;for(let y=.32;y<.72;y+=.03)for(let x=.36;x<.64;x+=.03){const p=contourViewer.pick(x*w,y*H);if(p&&p.n)return [x*w,y*H,p.n]}return null`)
  if (!spot) throw Error('no clickable part found')
  for (const type of ['mousePressed', 'mouseReleased']) await page('Input.dispatchMouseEvent', { type, x: spot[0], y: spot[1], button: 'left', clickCount: 1 })
  await wait(400)
  check('clicking a part opens it', await run(`return contourViewer.app.picked?.n===${JSON.stringify(spot[2])}&&!document.getElementById('panel').hidden`), spot[2])
  await page('Input.dispatchKeyEvent', { type: 'keyDown', key: 'Escape' })
  check('Escape closes panel', await run(`return document.getElementById('panel').hidden`))

  // Orbit + zoom
  const cam = () => run(`return contourViewer.stage.camera.position.toArray()`)
  const far = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]))
  let a = await cam()
  await page('Input.dispatchMouseEvent', { type: 'mousePressed', x: 700, y: 400, button: 'left', clickCount: 1 })
  for (let i = 1; i < 7; i++) await page('Input.dispatchMouseEvent', { type: 'mouseMoved', x: 700 + 20 * i, y: 400, button: 'left', buttons: 1 })
  await page('Input.dispatchMouseEvent', { type: 'mouseReleased', x: 820, y: 400, button: 'left', clickCount: 1 })
  await wait(350); let b = await cam(); check('drag orbits hand', far(a, b) > 20)
  await page('Input.dispatchMouseEvent', { type: 'mouseWheel', x: 700, y: 400, deltaX: 0, deltaY: -400 })
  await wait(350); a = await cam(); check('scroll zooms', far(a, b) > 10)

  await run(`document.getElementById('view').focus()`)
  for (const type of ['keyDown', 'keyUp']) await page('Input.dispatchKeyEvent', { type, key: 'ArrowLeft' })
  await wait(200); b = await cam(); check('arrow keys turn the hand', far(a, b) > 5)
  await run(`document.activeElement.blur()`)

  // The fitted glove
  const gloved = await run(`return contourViewer.SPEC.glove_poses`)
  if (!gloved.length) check('no glove on this version, and no glove controls', await run(`return [...document.querySelectorAll('#cover,.near,#tabs [data-panel=glove]')].every(e=>e.hidden)`))
  else {
    // What is drawn: every solid or seen-through glove piece, and how many hand parts are solid.
    const drawn = () => run(`const v=contourViewer,n={knit:0,veil:0,nail:0,spot:0};
      for(const [pose,list] of Object.entries(v.glove))for(const b of list)b.userData.parts.forEach((p,i)=>{const on=b.visible&&b.getVisibleAt(i),g=b.userData.ghosts[1],veil=g.visible&&g.getVisibleAt(i);
        if((on||veil)&&pose!==v.app.pose)n.stray=(n.stray||0)+1;if(p.spot)n.spot+=on;else if(p.d)n.nail+=on;else{n.knit+=on;n.veil+=veil}});
      return {...n,parts:v.parts.filter(p=>p.mode==='show').length,line:document.getElementById('line').textContent,cover:v.coverNow(),view:v.app.view}`)
    const tap = sel => run(`document.querySelector(${JSON.stringify(sel)}).click();await new Promise(r=>setTimeout(r,60));for(let i=0;i<400&&contourViewer.app.busy;i++)await new Promise(r=>setTimeout(r,30))`)
    await run(`await contourViewer.goHome(0)`)
    let g = await drawn()
    check('opens on the bare hand with the glove one tap away', g.cover === 'hand' && !g.knit && !g.veil && !g.nail && await run(`const r=document.querySelector('[data-cover=glove]').getBoundingClientRect();return r.width>60&&r.height>24`))
    check('fitted in Neutral, Graceful and Rest only', gloved.join() === 'neutral,graceful,rest', gloved.join(', '))
    await tap('[data-cover=glove]')
    for (const pose of gloved) {
      await tap(`[data-pose=${pose}]`); g = await drawn()
      check(`white glove is on in ${pose}, with its own shape`, g.knit === 1 && g.nail === 5 && !g.veil && !g.stray && g.parts === 399 && (await run(`return contourViewer.SPEC.glove.poses.${pose}.confirmed`) ? /, fitted to this pose/ : /to be confirmed/).test(g.line), `${g.line}. ${g.knit} knit, ${g.nail} nails, ${g.parts} parts`)
      await shoot('glove-' + pose, pose === 'neutral')
      for (const view of ['nails', 'profile']) {
        await tap(`[data-view=${view}]`); await run(`await contourViewer.goView('${view}',0)`)
        const seen = await run(`const v=contourViewer,f=v.SPEC.glove.poses[v.app.pose].nails,[w,h]=v.stage.size,c=v.stage.camera,top=document.getElementById('dock').getBoundingClientRect().top;c.updateMatrixWorld();c.updateProjectionMatrix();
          return ['index','middle'].map(d=>{const p=c.position.clone().set(...f[d].c).project(c),x=(p.x+1)/2*w,y=(1-p.y)/2*h;return [d,x>0&&x<w&&y>0&&y<top,Math.abs(c.position.clone().sub(v.stage.controls.target).normalize().dot(c.position.clone().set(...f[d].n)))]})`)
        check(`${view} view shows the nails in ${pose}`, seen.every(n => n[1]) && (view === 'nails' ? seen.every(n => n[2] > .8) : seen[0][2] < .15), seen.map(n => `${n[0]} ${n[2].toFixed(2)}`).join(', '))
        await shoot(`glove-${pose}-${view}`, pose === 'neutral')
      }
      await run(`await contourViewer.goView('back',0)`); await shoot(`glove-${pose}-back`, false)
    }
    await run(`await contourViewer.goView('three',0)`)
    const hit = await run(`const v=contourViewer,[w,h]=v.stage.size;for(let y=.3;y<.6;y+=.03)for(let x=.4;x<.6;x+=.03){const p=v.pick(x*w,y*h);if(p?.glove)return [x*w,y*h,p.r]}return null`)
    if (hit) for (const type of ['mousePressed', 'mouseReleased']) await page('Input.dispatchMouseEvent', { type, x: hit[0], y: hit[1], button: 'left', clickCount: 1 })
    await wait(300)
    const told = await run(`return document.getElementById('body').textContent`)
    check('clicking the glove says what it is and is not', hit && /meant to come off/.test(told) && /Nobody has made it or tried to put it on/.test(told) && /Shape only/.test(told), hit?.[2])
    await run(`await contourViewer.goHome(0)`)
    for (const pose of ['pinch_index', 'fist']) {
      await tap(`[data-pose=${pose}]`); g = await drawn()
      const off = await run(`return [...document.querySelectorAll('[data-cover=glove],[data-cover=both],.near')].every(b=>b.getAttribute('aria-disabled')==='true')`)
      check(`no glove is drawn or offered in ${pose}`, !g.knit && !g.veil && !g.nail && !g.stray && g.parts === 399 && off && /No glove here\. It is fitted to Neutral, Graceful,? and Rest/.test(g.line) && (pose !== 'pinch_index' || honest(g.line.replace(/\u00a0/g, ' '))), g.line)
      await tap('[data-cover=glove]'); g = await drawn()
      const said = await run(`return document.querySelector('.quiet[aria-live],[role=status]')?.textContent||''`)
      check(`asking for it in ${pose} explains why not`, !g.knit && /No glove in this pose/.test(said), said)
    }
    await shoot('glove-not-in-fist', false)
    await tap('[data-pose=rest]'); g = await drawn()
    check('the glove comes back in a fitted pose', g.knit === 1 && g.nail === 5 && g.cover === 'glove')
    await tap('[data-cover=both]'); g = await drawn()
    check('see-through shows the glove over all 399 parts', !g.knit && g.veil === 1 && g.nail === 5 && g.parts === 399, `${g.parts} parts`)
    await shoot('glove-see-through')
    if (!await run(`return contourViewer.app.panel==='glove'`)) await tap('#tabs [data-panel=glove]')
    const spots = await run(`const v=contourViewer;return [...document.querySelectorAll('[data-spot]')].map(b=>[b.dataset.spot,b.textContent,v.SPEC.glove.poses.rest.touch.find(t=>t.n===b.dataset.spot).mm])`)
    check('names the parts the knit rests on', spots.map(t => `${t[0]} ${t[2]}`).join() === 'c03_little_tension_screw 0.027,thumb_ip_pad 0.064,metal_little_proximal_body 0.091', spots.map(t => t[1].replace(/\u00a0/g, ' ')).join(', '))
    await tap('[data-spot]'); await wait(900); g = await drawn()
    check('a tight spot is marked and shown on its finger', g.spot === spots.length && g.cover === 'both' && await run(`return contourViewer.app.digit`) === 'little')
    await shoot('glove-tight-spot', false)
    await run(`contourViewer.openPanel('');contourViewer.app.marks=false;await contourViewer.goHome(0)`)
    await tap('[data-cover=hand]'); g = await drawn()
    check('back to the bare hand', !g.knit && !g.veil && !g.nail && !g.spot && g.parts === 399)
    // A link can open straight onto the glove, and an unfitted pose still has none.
    for (const [hash, want] of [['#cover=glove&pose=graceful&view=nails', 1], ['#cover=glove&pose=fist&view=nails', 0]]) {
      await page('Page.navigate', { url: 'about:blank' }); await page('Page.navigate', { url: url + hash })
      await until(`document.body?.dataset.ready==='done'&&!!window.contourViewer`, noWebGL ? 45000 : 25000); g = await drawn()
      check(`link ${hash}`, g.knit === want && g.parts === 399 && g.view === (want ? 'nails' : 'three'), `${g.cover}, ${g.view}`)
    }
    await run(`await contourViewer.choosePose('neutral');await contourViewer.chooseCover('glove')`)
  }

  // Mobile viewport
  await size(390, 844, true, 2)
  await wait(400)
  await run(`await contourViewer.goHome(0)`)
  await shoot('phone-neutral')
  if (gloved.length) { await run(`await contourViewer.goView('nails',0)`); await shoot('phone-nails') }
  for (const name of [...(gloved.length ? ['glove'] : []), 'layers', 'info']) { await run(`contourViewer.openPanel('${name}')`); await wait(700); await shoot('phone-' + name, name === 'glove') }
  await run(`contourViewer.selectPart(contourViewer.parts.find(p=>p.n==='gear_index_mcp_pinion'))`); await wait(700); await shoot('phone-part', false)
  await run(`contourViewer.openPanel('')`)
  for (const type of ['touchStart', 'touchMove', 'touchEnd']) {
    if (type === 'touchStart') a = await cam()
    await page('Input.dispatchTouchEvent', { type, touchPoints: type === 'touchEnd' ? [] : [{ x: type === 'touchMove' ? 280 : 180, y: 380 }] })
  }
  await wait(500); b = await cam(); check('one finger turns the hand on a phone', far(a, b) > 20)
  for (const [w, h] of [[390, 844], [320, 640], [844, 390], [820, 1180], [1024, 700], [1440, 900]]) {
    await size(w, h, w < 900, 1); await wait(250)
    const over = await run(`const out=[];const seen=[...document.querySelectorAll('#title,#tabs,#views,#dock,#status')].filter(e=>getComputedStyle(e).display!=='none').map(e=>[e.id,e.getBoundingClientRect()]);
      for(const [n,r] of seen)if(r.left<-1||r.right>innerWidth+1||r.top<-1||r.bottom>innerHeight+1)out.push(n+' off screen');
      seen.forEach(([n,r],i)=>seen.slice(i+1).forEach(([m,s])=>{if(r.left<s.right-1&&s.left<r.right-1&&r.top<s.bottom-1&&s.top<r.bottom-1)out.push(n+' over '+m)}));return out`)
    check(`layout holds at ${w}×${h}`, !over.length, over.join(', '))
  }

  const outside = requests.filter(u => !u.startsWith('file:') && !u.startsWith('data:') && !u.startsWith('blob:') && u !== 'about:blank')
  check('no network requests', !outside.length, outside.join(' '))
  check('no console/page errors', !problems.length, [...new Set(problems)].join(' | ').slice(0, 600))
} catch (error) {
  check('run finished', false, error.stack + ' ' + problems.join(' | ').slice(0, 600))
}
const failed = results.filter(r => !r[0]).length
console.log(failed ? `${failed} failed` : `all ${results.length} checks passed`)
finish(failed ? 1 : 0)
