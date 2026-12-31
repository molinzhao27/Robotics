// Fail closed: in an offline Slim page, only a staged move with a clear, complete audit result can play.
//   node viewer/smoke_motion.mjs dist/viewer/hand20.html [--release]    (needs Chrome and Node 22 or later)
// Works on a draft with no usable audit and on a release. --release also demands an audited page.
import { spawn } from 'node:child_process'
import { copyFileSync, existsSync, mkdtempSync, rmSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join, resolve } from 'node:path'
import { pathToFileURL } from 'node:url'

const args = process.argv.slice(2), release = args.includes('--release'), file = args.find(a => !a.startsWith('--'))
const chrome = [process.env.CHROME, '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(p => p && existsSync(p))
if (!file || !chrome) { console.error(chrome ? 'usage: smoke_motion.mjs PAGE [--release]' : 'Chrome not found'); process.exit(2) }
const work = mkdtempSync(join(tmpdir(), 'hand20-motion-')), page = join(work, 'page.html')
copyFileSync(resolve(file), page)
const child = spawn(chrome, ['--headless=new', '--remote-debugging-port=0', `--user-data-dir=${join(work, 'profile')}`, '--no-first-run',
  '--disable-extensions', '--disable-background-networking', '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE localhost',
  ...(process.platform === 'darwin' ? ['--use-angle=metal'] : []), 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] })
const finish = code => { child.kill(); setTimeout(() => { rmSync(work, { recursive: true, force: true, maxRetries: 5 }); process.exit(code) }, 400) }
setTimeout(() => { console.error('timed out after 80 s'); finish(1) }, 80_000).unref()
const endpoint = await new Promise(r => { let t = ''; child.stderr.on('data', d => { t += d; const m = t.match(/ws:\/\/\S+/); if (m) r(m[0]) }) })
const ws = new WebSocket(endpoint)
await new Promise(r => ws.onopen = r)
let id = 0, failed = 0
const waiting = new Map(), problems = []
ws.onmessage = ({ data }) => {
  const m = JSON.parse(data)
  if (m.id) { const w = waiting.get(m.id); waiting.delete(m.id); m.error ? w.no(Error(m.error.message)) : w.yes(m.result) }
  if (m.method === 'Runtime.exceptionThrown') problems.push(m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text)
}
const send = (method, params = {}, sessionId) => new Promise((yes, no) => { waiting.set(++id, { yes, no }); ws.send(JSON.stringify({ id, method, params, sessionId })) })
const { targetId } = await send('Target.createTarget', { url: 'about:blank' })
const { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true })
const run = async code => {
  const r = await send('Runtime.evaluate', { expression: `(async()=>{${code}})()`, awaitPromise: true, returnByValue: true }, sessionId)
  if (r.exceptionDetails) throw Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text)
  return r.result.value
}
const check = (name, ok, detail = '') => { failed += !ok; console.log(ok ? 'ok  ' : 'FAIL', name, detail) }

// Tries every control on one move and reports whether anything could make the hand travel.
const TRY = `const h=hand20,M=h.SPEC.skeleton.motion,$=i=>document.getElementById(i),pose=()=>JSON.stringify(h.hand.q);
  const wait=ms=>new Promise(r=>setTimeout(r,ms));
  const attempt=async(a,b,fan)=>{h.exitReplay(true);await h.setPose('neutral',0);const was=pose();
    const on=!!h.enterReplay(a,b,fan)&&!!h.app.replay,play=!$('motion-play').disabled,scrub=!$('motion-scrub').disabled,step=!$('motion-next').disabled||!$('motion-prev').disabled;
    const label=$('motion-check').textContent,why=$('motion-unsupported').hidden?'':$('motion-unsupported').textContent;
    if(!on){h.toggleReplayPlay();h.stepReplay(1);h.stepReplay(-1);h.setReplayProgress(.5);h.reverseReplay();h.toggleReplayPlay();$('motion-play').click();$('motion-scrub').value=50;$('motion-scrub').dispatchEvent(new Event('input'))}
    const still=pose()===was&&!h.app.replay;h.exitReplay(true);return{on,play,scrub,step,label,why,still}};`
const shut = r => !r.on && !r.play && !r.scrub && !r.step && r.still && r.label !== 'Checked path, nominal geometry' && r.why.length > 20

try {
  for (const d of ['Page', 'Runtime']) await send(d + '.enable', {}, sessionId)
  await send('Emulation.setDeviceMetricsOverride', { width: 1200, height: 800, deviceScaleFactor: 1, mobile: false }, sessionId)
  await send('Page.navigate', { url: pathToFileURL(page).href }, sessionId)
  const end = Date.now() + 30000
  while (!await run(`return !!(window.hand20?.hand?.wireRig&&document.body.dataset.ready!=='false')`).catch(() => false)) {
    if (Date.now() > end) throw Error('page did not open')
    await new Promise(r => setTimeout(r, 80))
  }
  await run(`await hand20.setPose('neutral',0);hand20.openPanel('pose')`)
  const about = await run(`const S=hand20.SPEC;return {moves:S.moves,draft:S.draft,total:S.skeleton.motion.paths.length,problems:S.problems.filter(p=>/motion audit|staged moves/.test(p)),status:document.getElementById('status').textContent}`)
  check('page states whether its moves were audited', ['audited', 'unaudited'].includes(about.moves) && (about.moves === 'audited' || (about.draft && about.problems.length > 0 && /Draft/.test(about.status))), `${about.moves}, ${about.status}`)
  if (release) check('release page is audited', about.moves === 'audited' && !about.draft)

  const all = await run(TRY + `const out=[];for(const p of M.paths)for(const [a,b] of [[p.start,p.end],[p.end,p.start]]){const r=await attempt(a,b,p.fan);out.push({id:a+'>'+b,clear:p.guard?.verdict==='clear',...r})}return out`)
  const clear = all.filter(r => r.clear), rest = all.filter(r => !r.clear)
  check('every clear move plays, both ways', clear.every(r => r.on && r.play && r.label === 'Checked path, nominal geometry'), `${clear.length} of ${all.length}`)
  check('every other move stays still and says why', rest.every(shut), rest.filter(r => !shut(r)).slice(0, 3).map(r => JSON.stringify(r)).join(' ') || `${rest.length} of ${all.length}. ${rest[0]?.why || ''}`)

  // One route, with its result damaged in the page itself.
  const cases = await run(TRY + `const row=M.paths.find(p=>p.start==='open'&&p.end==='pinch_index'&&p.fan==='slim'),was=row.guard,good={verdict:'clear',waypoints_sha256:'test'},out={};
    const t=async g=>{if(g===undefined)delete row.guard;else row.guard=g;return attempt('open','pinch_index','slim')};
    out.good=await t(good);
    out.none=await t(undefined);out.null=await t(null);out.empty=await t({});out.unsigned=await t({verdict:'clear'});out.unknown=await t({verdict:'probably',waypoints_sha256:'test'});out.blocked=await t({verdict:'blocked',cause:'contact',waypoints_sha256:'test'});
    const rig=h.SPEC.wireRig;h.SPEC.wireRig=undefined;out.noWires=await t(good);h.SPEC.wireRig=rig;
    if(was)row.guard=was;else delete row.guard;return out`)
  check('a clear result plays', cases.good.on && cases.good.play)
  for (const k of ['none', 'null', 'empty', 'unsigned', 'unknown', 'blocked', 'noWires']) check(`${k} result does not play`, shut(cases[k]), `${cases[k].label}. ${cases[k].why.slice(0, 90)}`)

  // A move under way stops as soon as a wire has no solved shape, and does not start again.
  const cut = await run(TRY + `const row=M.paths.find(p=>p.start==='open'&&p.end==='pinch_index'&&p.fan==='slim'),was=row.guard;row.guard={verdict:'clear',waypoints_sha256:'test'};
    await h.setPose('neutral',0);const home=pose();h.enterReplay('open','pinch_index','slim');h.toggleReplayPlay();await wait(300);const s=h.app.replay.s;
    const b=h.hand.wireRig.bundles[0],real=b.valid;Object.defineProperty(b,'valid',{configurable:true,get:()=>false,set(){}});await wait(300);
    const stopped=!h.app.replay&&pose()===home;Object.defineProperty(b,'valid',{configurable:true,writable:true,value:real});
    const again=await attempt('open','pinch_index','slim');if(was)row.guard=was;else delete row.guard;return{s,stopped,again}`)
  check('a lost wire shape stops a move under way for good', cut.s > 0 && cut.stopped && shut(cut.again), cut.again.why)
  check('no page errors', !problems.length, problems.join(' | ').slice(0, 400))
} catch (error) { check('run finished', false, error.stack) }
console.log(failed ? `${failed} failed` : 'all passed')
finish(failed ? 1 : 0)
