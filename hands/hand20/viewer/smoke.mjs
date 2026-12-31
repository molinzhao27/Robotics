// Opens the built page from file:// in installed Chrome and drives it.
//   node viewer/smoke.mjs viewer/hand20.html [screenshot folder] [--no-webgl]
// No packages. Exits nonzero on any page error, network request or wrong result.
import { spawn } from 'node:child_process'
import { mkdtempSync, rmSync, mkdirSync, writeFileSync, existsSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join, resolve } from 'node:path'
import { pathToFileURL } from 'node:url'

const rawArgs = process.argv.slice(2)
const noWebGL = rawArgs.includes('--no-webgl')
const [file, shots] = rawArgs.filter(a => a !== '--no-webgl')
const chrome = [process.env.CHROME, '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(p => p && existsSync(p))
if (!file || !chrome) { console.error(chrome ? 'usage: smoke.mjs PAGE [FOLDER] [--no-webgl]' : 'Chrome not found, set CHROME'); process.exit(2) }
if (shots) mkdirSync(shots, { recursive: true })
const profile = mkdtempSync(join(tmpdir(), 'hand20-'))
const flags = ['--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run', '--disable-extensions', '--disable-background-networking', '--hide-scrollbars', '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE localhost', ...(noWebGL ? ['--disable-webgl', '--disable-webgl2'] : process.platform === 'darwin' ? ['--use-angle=metal'] : []), 'about:blank']
const child = spawn(chrome, flags, { stdio: ['ignore', 'ignore', 'pipe'] })
const finish = code => { child.kill(); setTimeout(() => { rmSync(profile, { recursive: true, force: true, maxRetries: 5 }); process.exit(code) }, 400) }
const budgetMs = noWebGL ? 260_000 : 160_000
setTimeout(() => { console.error(`timed out after ${budgetMs / 1000} s`); finish(1) }, budgetMs).unref()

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
const until = async (code, ms = 20000) => { const end = Date.now() + ms; while (Date.now() < end) { if (await run(`return ${code}`)) return; await wait(60) } throw Error('never true: ' + code) }
const size = (width, height, mobile = false, scale = 1) => page('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: scale, mobile })
const shoot = async name => {
  if (!shots) return
  await until('hand20.stage.settled', noWebGL ? 45000 : 25000)
  const { data } = await page('Page.captureScreenshot', { format: 'png' })
  writeFileSync(join(shots, name + '.png'), Buffer.from(data, 'base64'))
}
const results = []
const check = (name, ok, detail = '') => { results.push([ok, name, detail]); console.log(ok ? 'ok  ' : 'FAIL', name, detail) }

try {
  for (const d of ['Page', 'Runtime', 'Network', 'Log']) await page(d + '.enable')
  await size(1440, 900)
  const began = Date.now(), url = pathToFileURL(resolve(file)).href
  await page('Page.navigate', { url })
  await until(`document.body?.dataset.ready && document.body.dataset.ready!=='false'`)
  check('opens from file://', url.startsWith('file:'), `${((Date.now() - began) / 1000).toFixed(1)} s to first view`)
  const drawMode = await run(`return [document.body.dataset.draw, !!hand20.stage.soft, !document.getElementById('plain').hidden]`)
  check(noWebGL ? 'blocked WebGL falls back to CPU renderer' : 'WebGL2 renderer active', noWebGL ? drawMode[0] === 'plain' && drawMode[1] && drawMode[2] : drawMode[0] === 'full' && !drawMode[1] && !drawMode[2], drawMode.join(', '))
  await until(`document.body.dataset.loaded==='true'`, noWebGL ? 40000 : 20000)
  const total = await run(`const s=hand20.SPEC;return {parts:s.parts.length,placed:hand20.hand.parts.filter(p=>p.slot).length,drives:s.parts.filter(p=>p.n.endsWith('_stator')).length,joints:s.skeleton.joints.length,draft:s.draft,covers:Object.keys(s.covers)}`)
  check('every packed part is in the scene', total.parts === total.placed, `${total.placed} of ${total.parts}`)
  check('20 joints, 20 drives', total.joints === 20 && (total.drives === 20), `${total.joints}, ${total.drives}`)
  check('all covers present', total.covers.length === 3 || total.draft, total.covers.join(', ') || 'none')
  const fk = await run(`const S=hand20.SPEC.skeleton;let w=0;for(const p in S.poses){const t=hand20.fingertips(hand20.wholePose(p));for(const d in t)t[d].forEach((x,i)=>w=Math.max(w,Math.abs(x-S.tips[p][d][i])))}return w`)
  const names = await run(`return Object.keys(hand20.SPEC.skeleton.poses)`)
  check('fingertips match Python in every pose', fk < 1e-3, `${names.length} poses, worst ${fk.toExponential(1)} mm`)
  const links = await run(`const S=hand20.SPEC.skeleton;let w=0,n=0;for(const p in S.poses){const F=hand20.solve(hand20.wholePose(p));S.links.forEach((l,k)=>{const e=F[l].elements;[0,1,2,4,5,6,8,9,10,12,13,14].forEach((i,m)=>{n++;w=Math.max(w,Math.abs(e[i]-S.frames[p][k][m]))})})}return [w,n]`)
  check('every link frame matches Python', links[0] < 1e-4, `${links[1]} numbers, worst ${links[0].toExponential(1)}`)
  const ruled = await run(`return !!hand20.SPEC.skeleton.rules`)
  if (ruled) {
    const r = await run(`const S=hand20.SPEC.skeleton,k=S.joints.map(j=>j.name);let gap=0,box=0,fit=0,wrong=0,none=0,moved=0;
      for(const [v,g,d,f,c,bad] of S.tests){const q=Object.fromEntries(k.map((n,i)=>[n,v[i]]));
        hand20.fingerGaps(q).forEach((x,i)=>gap=Math.max(gap,Math.abs(x.gap-g[i])));
        box=Math.max(box,Math.abs(Math.min(...hand20.driveGaps(q).map(x=>x.gap))-d));
        Object.keys(hand20.rules.fingers).forEach((x,i)=>gap=Math.max(gap,Math.abs(hand20.curlGap(x,q)-c[i])));if(!hand20.conflicts(q,hand20.rules.curl_gap).length===bad)wrong++;
        const mine=hand20.fitted(q,hand20.rules.curl_gap);if(!mine!==!f)wrong++;else if(!f)none++;else{k.forEach((n,i)=>fit=Math.max(fit,Math.abs(mine[n]-f[i])));if(k.some((n,i)=>Math.abs(f[i]-v[i])>1e-6))moved++}}
      return {gap,box,fit,wrong,none,moved,count:S.tests.length,clean:Object.keys(S.poses).filter(p=>hand20.conflicts(hand20.wholePose(p)).length)}`)
    check('pose rules match Python', r.gap < 1e-4 && r.box < 1e-4 && r.fit < 1e-4 && !r.wrong && r.moved > 5 && r.none > 0, `${r.count} poses, ${r.moved} adjusted, ${r.none} refused, worst ${Math.max(r.gap, r.box, r.fit).toExponential(1)}`)
    check('named poses break no rule', !r.clean.length, r.clean.join(' '))
    const cc = await run(`const S=hand20.SPEC.skeleton,C=S.curl_corners;if(!C)return null;
      const base=hand20.wholePose('neutral'),bad=[];let worst=0;
      for(const f of Object.keys(C)){
        const lim=Object.fromEntries(S.joints.filter(j=>j.digit===f).map(j=>[j.name,j.limits[1]]));
        const q={...base,[f+'_mcp']:lim[f+'_mcp'],[f+'_pip']:lim[f+'_pip'],[f+'_dip']:lim[f+'_dip']};
        const gap=hand20.curlGap(f,q),fit=hand20.fitted(q,hand20.rules.curl_gap),warns=hand20.conflicts(q,hand20.rules.curl_gap).filter(c=>c.kind==='bend'&&c.digit===f);
        worst=Math.max(worst,Math.abs(gap-C[f].raw_curl_gap_mm));
        if(fit){worst=Math.max(worst,Math.abs(fit[f+'_pip']-C[f].repaired_pip_deg),Math.abs(fit[f+'_dip']-C[f].repaired_dip_deg))}
        const need=C[f].raw_curl_gap_mm<hand20.rules.curl_gap;
        if(need!==(warns.length>0)||!fit)bad.push(f);
      }
      return {digits:Object.keys(C).length,bad,worst}`)
    const pc = await run(`const S=hand20.SPEC.skeleton,q=hand20.wholePose('neutral'),was=hand20.app.look,out={};
      Object.assign(q,S.plate_curl.pose);
      for(const look of ['bare','mechanical']){hand20.app.look=look;out[look]=hand20.conflicts(q).filter(c=>c.kind==='bend').length}
      hand20.app.look=was;return out`)
    check('Plate asks for more curl room than the bare hand', pc.bare === 0 && pc.mechanical === 1, `${pc.bare} bare, ${pc.mechanical} with Plate`)
    if (cc) check('coupled curl guard matches Python on all 4 limit-cube corners', cc.digits === 4 && !cc.bad.length && cc.worst < 1e-3, `${cc.digits} fingers, worst ${cc.worst.toExponential(1)}${cc.bad.length ? ' bad=' + cc.bad.join(',') : ''}`)
  }
  const secCheck = await run(`const s=hand20.SPEC.section;if(!s)return {present:false};
    if(s.digits){
      const bad=[];
      for(const [d,row] of Object.entries(s.digits)){
        const ys=row.y_mm,exp=hand20.SPEC.skeleton.lengths[d]?.[2];
        const hasGap=row.dorsal_z_mm[0]===null&&row.palmar_z_mm[0]===null;
        const fin=ys.every(Number.isFinite)&&row.dorsal_z_mm.every(v=>v===null||Number.isFinite(v))&&row.palmar_z_mm.every(v=>v===null||Number.isFinite(v));
        if(!fin||!hasGap||Math.abs(ys[0])>.05||Math.abs(ys[ys.length-1]-exp)>.05)bad.push(d);
      }
      return {present:true,kind:s.kind,units:s.units,digits:Object.keys(s.digits).length,ok:s.units==='mm'&&s.kind==='option_c_design_target'&&!bad.length,bad};
    }
    const ys=s.line.map(p=>p[0]),minY=Math.min(...ys),maxY=Math.max(...ys),exp=hand20.SPEC.skeleton.lengths.middle[2];
    return {present:true,kind:s.kind||'legacy',minY,maxY,exp,ok:Math.abs(maxY-exp)<=.05&&Math.abs(minY)<=.05}`)
  if (secCheck.present) check('fingertip reference section matches active L3 and units', secCheck.ok, secCheck.digits ? `${secCheck.kind} (${secCheck.units}), ${secCheck.digits} digits${secCheck.bad.length ? ' bad=' + secCheck.bad.join(',') : ''}` : `${secCheck.minY.toFixed(3)}..${secCheck.maxY.toFixed(3)} vs L3=${secCheck.exp.toFixed(3)} mm`)
  const hasMotion = await run(`return !!hand20.SPEC.skeleton.motion`)
  if (hasMotion) {
    const m = await run(`const M=hand20.SPEC.skeleton.motion,k=hand20.SPEC.skeleton.joints.map(j=>j.name);
      let dq=0,dt=0,missing=0;
      for(const row of M.samples){
        const p=hand20.motionPath(row.start,row.end,row.fan);
        if(!p){missing++;continue}
        const got=hand20.sampleMotion(p,row.s);
        k.forEach((n,i)=>dq=Math.max(dq,Math.abs(got.q[n]-row.q[i])));
        const tips=hand20.fingertips(got.q);
        for(const d in tips)tips[d].forEach((x,i)=>dt=Math.max(dt,Math.abs(x-row.tips[d][i])));
      }
      return {paths:M.paths.length,samples:M.samples.length,missing,dq,dt,autoplay:!!hand20.app.replay,directFail:M.summary?.direct_fail}`)
    check('44 staged paths match Python FK', m.paths === 44 && !m.missing && m.dq < 1e-4 && m.dt < 1e-3 && !m.autoplay && m.directFail > 0, `${m.paths} paths, ${m.samples} samples, worst ${m.dt.toExponential(1)} mm`)
  }
  const hasWireRig = await run(`return !!hand20.SPEC.wireRig`)
  if (hasWireRig) {
    const w = await run(`const R=hand20.SPEC.wireRig,k=hand20.SPEC.skeleton.joints.map(j=>j.name);
      let worst=0,worstLabel='',worstBundle='',ptsChecked=0;
      for(const row of R.checks){
        const q=Object.fromEntries(k.map((n,i)=>[n,row.q[i]]));
        const got=hand20.hand.wireRig.worldCenterlines(q);
        for(const b of R.bundles){
          const g=got[b.name],ref=row.pts[b.name];
          if(!g||!ref){worst=999;continue}
          for(let c=0;c<4;c++)for(let j=0;j<row.nodes.length;j++){
            const m=row.nodes[j],gp=g[c][m],rp=ref[c][j];
            const d=Math.hypot(gp[0]-rp[0],gp[1]-rp[1],gp[2]-rp[2]);
            ptsChecked++;
            if(d>worst){worst=d;worstLabel=row.label;worstBundle=b.name}
          }
        }
      }
      hand20.hand.place();
      return {bundles:R.bundles.length,poses:R.checks.length,ptsChecked,worst,worstLabel,worstBundle,od:R.od}`)
    check('15-bundle live LUT wires match Python world (<0.05 mm)', w.bundles === 15 && w.od === 0.63 && w.worst < 0.05, `${w.bundles} bundles × ${w.poses} poses (${w.ptsChecked} pts), worst ${w.worst.toFixed(4)} mm at ${w.worstLabel} ${w.worstBundle}`)
  }
  await until('hand20.stage.settled', noWebGL ? 45000 : 25000)
  await shoot('desk-first')

  for (const look of [...total.covers, 'bare']) {
    await run(`await hand20.chooseLook('${look}')`)
    const views = noWebGL ? (look === 'bare' ? ['three', 'nails'] : ['three', 'nails']) : (look === 'bare' ? ['three', 'palm', 'back', 'nails', 'screws', 'wires'] : ['three', 'palm', 'nails'])
    for (const view of views) {
      await run(`await hand20.goView('${view}')`)
      await shoot(`desk-${look}-${view}`)
    }
    const seen = await run(`return hand20.hand.parts.filter(p=>p.cover&&p.mode==='show').every(p=>p.look==='${look}')&&${look !== 'bare'}===hand20.hand.parts.some(p=>p.cover&&p.mode==='show')`)
    check(`${look} shows only its own cover`, seen)
  }
  const nailCover = await run(`return Object.keys(hand20.SPEC.covers).find(k=>hand20.SPEC.nails?.[k])||''`)
  if (nailCover) {
    const nc = await run(`const raf2=()=>new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(r)));
      await hand20.chooseLook('${nailCover}');await hand20.goView('nails',0);await raf2();
      const allN=hand20.nailSet('nails').length,shown=!document.getElementById('fingers').hidden&&document.body.classList.contains('nailed');
      await hand20.goView('profile',0);await raf2();
      const oneP=hand20.nailSet('profile').length,defD=hand20.nailSet('profile')[0]?.d;
      const aloneOn=document.body.classList.contains('alone')&&hand20.hand.state.alone?.joint==='middle_dip';
      const camZ=hand20.stage.camera.getWorldDirection(new THREE.Vector3()).z;
      const outBtn=document.getElementById('outline'),sec=document.getElementById('section'),secHid=()=>sec.hasAttribute('hidden');
      const hasSec=!!hand20.SPEC.section, multiDigit=!!hand20.SPEC.section?.digits;
      const midOut=!hasSec||(!outBtn.hidden&&!secHid());
      const pathD=sec.querySelector('path')?.getAttribute('d')||'';
      const subpaths=(pathD.match(/M/g)||[]).length;
      const pathOk=!hasSec||(multiDigit?subpaths>=2:!pathD.includes('NaN')&&subpaths>=1);
      let toggled=true;
      if(hasSec){outBtn.click();await raf2();const off=outBtn.getAttribute('aria-pressed')==='false'&&secHid();outBtn.click();await raf2();toggled=off&&outBtn.getAttribute('aria-pressed')==='true'&&!secHid()}
      await hand20.showNail('index');await raf2();
      const idxSecOk=multiDigit?(!outBtn.hidden&&!secHid()&&(sec.querySelector('path')?.getAttribute('d')||'').includes('M')):(outBtn.hidden&&secHid());
      await hand20.showNail('thumb');await raf2();
      const thumbD=hand20.nailSet('profile')[0]?.d,thumbAlone=hand20.hand.state.alone?.joint==='thumb_ip',thumbNoOut=outBtn.hidden&&secHid();
      await hand20.showNail('all');
      await hand20.goView('three',0);await raf2();
      const hid=document.getElementById('fingers').hidden&&!document.body.classList.contains('nailed')&&!document.body.classList.contains('alone')&&!hand20.hand.state.alone;
      return {allN,shown,oneP,defD,aloneOn,camZ,midOut,pathOk,subpaths,toggled,idxSecOk,thumbD,thumbAlone,thumbNoOut,hid}`)
    const ncOk = nc.allN >= 4 && nc.shown && nc.oneP === 1 && nc.defD === 'middle' && nc.aloneOn && nc.camZ < -0.999 && nc.midOut && nc.pathOk && nc.toggled && nc.idxSecOk && nc.thumbD === 'thumb' && nc.thumbAlone && nc.thumbNoOut && nc.hid
    check('nail close-up and profile views isolate single digit with reference section', ncOk, ncOk ? `${nailCover}: nails=${nc.allN}, def=${nc.defD}, subpaths=${nc.subpaths}, thumb=${nc.thumbD}, camZ=${nc.camZ.toFixed(4)}` : JSON.stringify(nc))
    if (!noWebGL) {
      await run(`await hand20.goView('profile',0)`)
      await shoot(`desk-${nailCover}-profile`)
      await run(`await hand20.goView('three',0)`)
    }
  }
  const softCovers = total.covers.filter(k => k === 'balanced' || k === 'organic')
  if (softCovers.length && await run(`return 'fist' in hand20.SPEC.skeleton.poses`)) {
    for (const look of softCovers) {
      const sets = await run(`return Object.keys(hand20.SPEC.covers['${look}'].sets).sort()`)
      const hasRest = sets.includes('rest')
      if (sets.length === 4) check(`${look} has all 4 modeled named poses`, sets.join(',') === 'hero,neutral,open,rest', sets.join(', '))
      else console.log(`note ${look} missing Rest/Open exports (supplied: ${sets.join(', ')}; provide ${look}_rest & ${look}_open for 4-pose coverage)`)
      const sw = await run(`await hand20.chooseLook('bare');await hand20.setPose('fist',0);await hand20.chooseLook('${look}');
        const pose=hand20.app.pose,cov=hand20.coverSet(),el=document.getElementById('shown'),text=el.textContent,vis=!el.hidden,btn=el.querySelector('button');
        const hasPlate=!!hand20.SPEC.covers.mechanical;
        let plateOk=!hasPlate;
        if(hasPlate&&btn){btn.click();const end=Date.now()+4000;while(Date.now()<end&&(hand20.app.busy||hand20.app.look!=='mechanical'))await new Promise(r=>setTimeout(r,40));plateOk=hand20.app.look==='mechanical'&&hand20.app.pose==='fist'&&document.getElementById('shown').hidden}
        return {pose,cov,vis,text,btnText:btn?.textContent||'',plateOk}`)
      const wantPose = hasRest ? 'rest' : (sets.includes('hero') ? 'hero' : 'neutral')
      const wantCov = wantPose === 'neutral' ? look : `${look}@${wantPose}`
      const wantWord = new RegExp(wantPose === 'neutral' ? 'Flat' : wantPose, 'i')
      check(`switching from Fist to ${look} shows ${wantPose === 'rest' ? 'Rest' : wantPose} with honest note and See Fist on Plate`, sw.pose === wantPose && sw.cov === wantCov && sw.vis && wantWord.test(sw.text) && /Fist/i.test(sw.text) && sw.plateOk, `${sw.pose} (${sw.cov}), button=${sw.btnText}`)
    }
  }
  for (const look of total.covers) {
    await run(`await hand20.chooseLook('${look}');await hand20.goView('three');hand20.setReveal(.52);hand20.refresh()`)
    await shoot(`desk-${look}-reveal`)
    await run(`hand20.setReveal(1);hand20.refresh();hand20.openPanel('pose')`)
    const n = await run(`return [document.querySelectorAll('#body [data-pose]').length,hand20.SPEC.covers['${look}'].poseable]`)
    check(`${look} pose controls ${n[1] ? 'shown' : 'withheld'}`, n[1] ? n[0] === (await run(`return hand20.presetNames().length`)) : n[0] !== 1)
    if (!n[1]) {
      for (const p of await run(`return Object.keys(hand20.SPEC.covers['${look}'].sets).filter(p=>p!=='neutral')`)) {
        await run(`await hand20.choosePose('${p}');await hand20.goView('three')`)
        const ok = await run(`return hand20.hand.parts.some(q=>q.cover&&q.mode==='show')&&hand20.hand.parts.filter(q=>q.cover&&q.mode==='show').every(q=>q.y==='${look}@${p}')`)
        check(`${look} wears its ${p} shape`, ok)
        await shoot(`desk-${look}-${p}`)
      }
      await run(`await hand20.choosePose('neutral')`)
    }
    else if (await run(`return 'rest' in hand20.SPEC.skeleton.poses`)) { await run(`await hand20.setPose('rest');await hand20.goView('three')`); await shoot(`desk-${look}-rest`) }
    await run(`hand20.openPanel('')`)
  }

  await run(`await hand20.chooseLook('bare');await hand20.setPose('neutral',0);await hand20.goView('three');hand20.openPanel('pose')`)
  let moved = 0
  for (const d of ['Thumb', 'Index', 'Middle', 'Ring', 'Little']) moved += await run(`
    [...document.querySelectorAll('#body [data-digit]')].find(b=>b.textContent==='${d}').click();let n=0;
    for(const row of document.querySelectorAll('#body [data-joint]')){const i=row.querySelector('input'),before=hand20.fingertips(hand20.hand.q)['${d.toLowerCase()}'].join();
      i.value=+i.max;i.dispatchEvent(new Event('input'));if(hand20.fingertips(hand20.hand.q)['${d.toLowerCase()}'].join()!==before&&hand20.hand.q[row.dataset.joint]===+i.max)n++}return n`)
  check('20 sliders each move their own finger', moved === 20, String(moved))
  const gaps = {}
  for (const p of await run(`return Object.keys(hand20.SPEC.skeleton.poses)`)) { await run(`await hand20.setPose('${p}',0)`); gaps[p] = await run(`return +hand20.nearestGap().mm.toFixed(2)`) }
  check('flat pose gap is as studied', await run(`const g=hand20.SPEC.notes.stack.flat_gap_mm;return g===undefined?${gaps.neutral}>.4:Math.abs(${gaps.neutral}-g)<.011`), JSON.stringify(gaps))
  const warn = async spread => run(`await hand20.setPose({...hand20.wholePose('neutral'),index_spread:${spread}},0);return [!!document.querySelector('.gap.alert'),document.getElementById('clash').textContent]`)
  if (ruled) {
    const set = async q => run(`await hand20.setPose({...hand20.wholePose('neutral'),...${JSON.stringify(q)}},0);return [!document.getElementById('fit').hidden,document.getElementById('clash').textContent,[...document.querySelectorAll('.joint.off')].map(e=>e.dataset.joint).join()]`)
    await run(`[...document.querySelectorAll('#body [data-digit]')].find(b=>b.textContent==='Little').click()`)
    const ok = await set({}), fold = await set({ little_mcp: 95, little_pip: 110, little_dip: 80 })
    await shoot('desk-rule-little')
    await run(`document.getElementById('fit').click()`); await wait(700)
    const after = await run(`return [hand20.hand.q.little_pip,hand20.hand.q.little_dip,document.getElementById('fit').hidden]`)
    check('little finger over-bend is flagged, then fitted', !ok[0] && !ok[2] && fold[0] && fold[1].startsWith('Little finger folds') && fold[2] === 'little_mcp,little_pip,little_dip' && after[0] < 90 && after[1] < 72 && fold[1].includes(`${Math.round(after[0])}° and ${Math.round(after[1])}°`) && after[2], `${fold[1]} Then ${after[0].toFixed(1)}° and ${after[1].toFixed(1)}°`)
    const cross = await set({ index_spread: 2, middle_spread: -7 })
    await run(`document.getElementById('fit').click()`); await wait(700)
    const eased = await run(`return [hand20.hand.q.index_spread,hand20.hand.q.middle_spread,hand20.conflicts(hand20.hand.q).length]`)
    check('crossing spread is flagged, then fitted', cross[0] && cross[1].startsWith('Index and middle') && eased[0] > 0 && eased[0] < 2 && !eased[2], `${cross[1]} Then ${eased[0].toFixed(2)}° and ${eased[1].toFixed(2)}°`)
  }
  const wires = await run(`await hand20.setPose('neutral',0);const h=hand20.hand,seen=()=>h.parts.filter(p=>p.w&&p.mode==='show').map(p=>p.n),all=h.parts.filter(p=>p.w&&p.y==='mechanism');
    if(!all.length)return null;const flat=seen(),bad=[];for(const j of hand20.SPEC.skeleton.joints){await hand20.setPose({...hand20.wholePose('neutral'),[j.name]:j.limits[1]},0);const now=seen();
      if(all.some(p=>now.includes(p.n)===p.w.includes(j.name)))bad.push(j.name)}
    const text=document.getElementById('wires').textContent;await hand20.setPose('neutral',0);return {flat:flat.length,all:all.length,bad,text,back:document.getElementById('wires').textContent}`)
  if (wires) check('bent wires are hidden, not faked', wires.flat === wires.all && !wires.bad.length && !wires.back, `${wires.all} wire runs, ${wires.bad.join(' ')}`)
  const steps = await run(`await hand20.setPose('neutral',0);const seen=new Set(),q=hand20.hand.q,end=performance.now()+600;hand20.setPose('fist');while(performance.now()<end){seen.add(Object.values(q).join());await new Promise(requestAnimationFrame)}return seen.size`)
  check('no pose is drawn between two targets', steps === 1, String(steps))
  if (!ruled) {
  const none = await warn(0), slight = await warn(1), hard = await warn(12)
  check('converging fingers raise the warning', !none[0] && !none[1] && slight[1].startsWith('Index turns toward middle') && hard[0] && hard[1].includes('same space'), `${slight[1]} / ${hard[1]}`)
  }
  await run(`await hand20.setPose('fist' in hand20.SPEC.skeleton.poses?'fist':'neutral');await hand20.goView('three')`)
  await shoot('desk-pose-fist')

  if (hasMotion) {
    await run(`await hand20.setPose('neutral',0);hand20.openPanel('pose')`)
    const bad = await run(`const r=hand20.enterReplay('neutral','fist','slim');return {ok:r===null&&!hand20.app.replay&&!document.getElementById('motion-unsupported').hidden&&document.getElementById('motion-play').disabled,text:document.getElementById('motion-unsupported').textContent}`)
    check('unsupported transition is blocked and explained', bad.ok, bad.text.slice(0, 80))
    // Without a current audit nothing may play. The drawing of a replay is then tested with stand-in results, in this window only.
    const shut = await run(`const M=hand20.SPEC.skeleton.motion;const row=(b)=>M.paths.find(p=>p.start==='open'&&p.end===b&&p.fan==='slim');window.kept={};
      const out=[];for(const b of ['pinch_little','pinch_index']){const p=row(b);kept[b]=p.guard;if(p.guard?.verdict==='clear')continue;
        out.push(hand20.enterReplay('open',b,'slim')===null&&!hand20.app.replay&&document.getElementById('motion-play').disabled);p.guard={verdict:'clear',waypoints_sha256:'stand-in'}}
      return out`)
    check('moves without an audit result do not play', shut.every(Boolean), `${shut.length} tried`)
    const rep = await run(`
      hand20.enterReplay('open','pinch_little','slim');
      hand20.setReplayProgress(0.5);
      const badge=document.getElementById('replay-badge');
      const wired=!!(hand20.hand.wireRig&&hand20.hand.wireRig.allValid);
      const expectedBadge=wired?'Wired mechanism · covers hidden':'Rigid hand · wiring and covers hidden';
      const coversHidden=hand20.hand.parts.filter(p=>p.cover).every(p=>p.mode==='hide');
      const baseElec=hand20.hand.parts.filter(p=>p.g==='electronics'&&p.y==='mechanism');
      const posedElec=hand20.hand.parts.filter(p=>p.g==='electronics'&&p.y!=='mechanism');
      const baseElecOk=wired?baseElec.every(p=>p.mode==='show'):baseElec.every(p=>p.mode==='hide');
      const posedLeaked=posedElec.filter(p=>p.mode==='show').length;
      const elecOk=baseElecOk&&posedLeaked===0;
      const rigidShown=hand20.hand.parts.some(p=>!p.cover&&p.g!=='electronics'&&p.mode==='show');
      const stageText=document.getElementById('motion-stage').textContent;
      const before=hand20.fingertips(hand20.hand.q);
      hand20.reverseReplay();
      const after=hand20.fingertips(hand20.hand.q);
      let revErr=0;for(const d in before)before[d].forEach((x,i)=>revErr=Math.max(revErr,Math.abs(x-after[d][i])));
      hand20.reverseReplay();
      return {wired,badge:!badge.hidden&&badge.textContent===expectedBadge,coversHidden,elecOk,baseElecOk,elecCount:baseElec.length,posedLeaked,rigidShown,stageText,revErr}`)
    check('motion replay renders live wires or rigid fallback, labels honestly and reverses continuously', rep.badge && rep.coversHidden && rep.elecOk && rep.rigidShown && rep.stageText.includes('Stage') && rep.revErr < 1e-3, `${rep.wired ? 'wired ' + rep.elecCount + ' base elec' : 'rigid fallback'}${rep.posedLeaked ? ` (${rep.posedLeaked} posed-wire parts leaked!)` : ''} · ${rep.stageText} (rev err ${rep.revErr.toExponential(1)} mm)`)
    await shoot('desk-motion-replay')
    // Clearance wording. Only an audited list may certify, and only with every wire in place.
    const words = await run(`const h=hand20,M=h.SPEC.skeleton.motion,t=id=>document.getElementById(id).textContent;
      const row=M.paths.find(p=>p.start==='open'&&p.end==='pinch_index'&&p.fan==='slim'),was=window.kept.pinch_index;
      const label=g=>{if(g)row.guard=g;else delete row.guard;h.enterReplay('open','pinch_index','slim');return t('motion-check')};
      const none=label(null),open=label({verdict:'clear'}),blocked=label({verdict:'blocked',waypoints_sha256:'x'}),clear=label({verdict:'clear',waypoints_sha256:'x'});
      const real=label(was||null);
      return {none,open,blocked,clear,real,listed:!!(was?.verdict==='clear'&&was?.waypoints_sha256),rig:!!h.SPEC.wireRig,replayPose:t('pose-check')}`)
    const yes = 'Checked path, nominal geometry', no = 'Not checked'
    check('only an audited move is called checked', words.none === no && words.open === no && words.blocked === no && words.clear === (words.rig ? yes : no)
      && words.real === (words.listed && words.rig ? yes : no) && (words.replayPose === '' || !words.listed), JSON.stringify(words))
    await run(`const r=hand20.SPEC.skeleton.motion.paths.find(p=>p.start==='open'&&p.end==='pinch_index'&&p.fan==='slim');if(!(${words.listed}))r.guard={verdict:'clear',waypoints_sha256:'stand-in'};hand20.enterReplay('open','pinch_index','slim')`)
    const said = await run(`return document.getElementById('body').textContent.match(/\\b(safe|feasible|cleared)\\b/gi)`)
    check('nothing in the pose panel promises clearance', !said, String(said))
    const played = await run(`hand20.setReplayProgress(0.2);const s0=hand20.app.replay.s;hand20.toggleReplayPlay();await new Promise(r=>setTimeout(r,350));const s1=hand20.app.replay.s;hand20.toggleReplayPlay();return [s0,s1,hand20.app.replay.playing]`)
    check('play advances timeline and pause stops it', played[1] > played[0] && !played[2], `${played[0].toFixed(2)} -> ${played[1].toFixed(2)}`)
    const restored = await run(`hand20.exitReplay(true);const q=hand20.hand.q,n=hand20.wholePose('neutral');const exact=Object.keys(n).every(k=>Math.abs(q[k]-n[k])<1e-6);const badgeOff=document.getElementById('replay-badge').hidden;
      const baseElec=hand20.hand.parts.filter(p=>p.g==='electronics'&&p.y==='mechanism');
      const posedElec=hand20.hand.parts.filter(p=>p.g==='electronics'&&p.y!=='mechanism');
      const baseShown=baseElec.filter(p=>p.mode==='show').length,posedLeaked=posedElec.filter(p=>p.mode==='show').length;
      const names=hand20.hand.parts.filter(p=>p.g==='electronics'&&p.mode==='show').map(p=>p.n);
      const dups=names.length-new Set(names).size;
      return {exact,badgeOff,baseTotal:baseElec.length,baseShown,posedLeaked,dups}`)
    check('exiting replay restores exact named pose and wiring', restored.exact && restored.badgeOff && restored.baseShown === restored.baseTotal && restored.posedLeaked === 0 && restored.dups === 0, `base ${restored.baseShown}/${restored.baseTotal}, posed leaked ${restored.posedLeaked}, duplicate names ${restored.dups}`)
    const extraWirePoses = await run(`return Object.keys(hand20.SPEC.wires)`)
    for (const wp of extraWirePoses) {
      const probe = await run(`const checkState=async(look,pose)=>{await hand20.chooseLook(look);if(look==='bare')await hand20.setPose(pose,0);else await hand20.choosePose(pose);
        const shown=hand20.hand.parts.filter(p=>p.g==='electronics'&&p.mode==='show');
        const names=shown.map(p=>p.n),dups=names.length-new Set(names).size;
        const byY={};for(const p of shown)byY[p.y]=(byY[p.y]||0)+1;
        return {shown:shown.length,unique:new Set(names).size,dups,byY}};
        const bare=await checkState('bare','${wp}');
        const covLook=Object.keys(hand20.SPEC.covers).find(k=>hand20.SPEC.covers[k].sets['${wp}']);
        const covered=covLook?await checkState(covLook,'${wp}'):null;
        await hand20.chooseLook('bare');await hand20.setPose('neutral',0);
        return {bare,covered,covLook}`)
      check(`posed mechanism@${wp} shows no duplicate electronics (bare)`, probe.bare.dups === 0, `shown=${probe.bare.shown}, unique=${probe.bare.unique}, dups=${probe.bare.dups}, byY=${JSON.stringify(probe.bare.byY)}`)
      if (probe.covered) check(`posed mechanism@${wp} shows no duplicate electronics (${probe.covLook})`, probe.covered.dups === 0, `shown=${probe.covered.shown}, unique=${probe.covered.unique}, dups=${probe.covered.dups}, byY=${JSON.stringify(probe.covered.byY)}`)
    }
    if (total.covers.length) {
      const nextLook = total.covers[0]
      const cleanMove = await run(`await hand20.setPose('neutral',0);hand20.enterReplay('open','pinch_index','slim');hand20.setReplayProgress(0.5);
        await hand20.chooseLook('${nextLook}');
        const q=hand20.hand.q,n=hand20.wholePose('neutral'),exact=Object.keys(n).every(k=>Math.abs(q[k]-n[k])<1e-6);
        const res={replay:!!hand20.app.replay,pose:hand20.app.pose,cov:hand20.coverSet(),exact};
        await hand20.chooseLook('bare');await hand20.setPose('neutral',0);return res`)
      check('leaving a staged move for a cover keeps no stale pose', !cleanMove.replay && cleanMove.pose === 'neutral' && cleanMove.cov === nextLook && cleanMove.exact, `${nextLook}: pose=${cleanMove.pose}, cov=${cleanMove.cov}`)
    }
  }

  await run(`await hand20.setPose('neutral',0);hand20.openPanel('joint')`); await wait(1100)
  await shoot('desk-joint')
  await run(`hand20.app.joint='index_spread';hand20.openPanel('joint')`); await wait(1100)
  await shoot('desk-joint-spread')
  await run(`hand20.openPanel('parts')`); await wait(900)
  await run(`document.querySelector('[data-system=drive]').click()`)
  await shoot('desk-parts-drives')
  await run(`hand20.openPanel('notes')`); await wait(300); await shoot('desk-notes')
  await run(`hand20.openPanel('');const s=document.getElementById('layer');s.value=100;s.dispatchEvent(new Event('input'))`); await wait(1000)
  await shoot('desk-separate')
  await run(`hand20.setLayers(0);await hand20.goView('three')`)

  const spot = await run(`const h=hand20.hand,c=hand20.stage.camera,[w,H]=hand20.stage.size;for(let y=.3;y<.8;y+=.02)for(let x=.35;x<.65;x+=.02){const p=h.pick(x*w,y*H);if(p&&p.s.length)return [x*w,y*H,p.n]}return null`)
  if (!spot) throw Error('nothing to click')
  for (const type of ['mousePressed', 'mouseReleased']) await page('Input.dispatchMouseEvent', { type, x: spot[0], y: spot[1], button: 'left', clickCount: 1 })
  await wait(600)
  check('clicking a part opens it', await run(`return hand20.app.picked?.n===${JSON.stringify(spot[2])}&&!document.getElementById('panel').hidden`), spot[2])
  await shoot('desk-part')
  await page('Input.dispatchKeyEvent', { type: 'keyDown', key: 'Escape' })
  check('Escape closes the panel', await run(`return document.getElementById('panel').hidden`))
  const camera = () => run(`return hand20.stage.camera.position.toArray()`)
  const far = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]))
  let a = await camera()
  await page('Input.dispatchMouseEvent', { type: 'mousePressed', x: 700, y: 400, button: 'left', clickCount: 1 })
  for (let i = 1; i < 8; i++) await page('Input.dispatchMouseEvent', { type: 'mouseMoved', x: 700 + 20 * i, y: 400, button: 'left', buttons: 1 })
  await page('Input.dispatchMouseEvent', { type: 'mouseReleased', x: 840, y: 400, button: 'left', clickCount: 1 })
  await wait(400); let b = await camera(); check('drag turns the hand', far(a, b) > 30)
  await page('Input.dispatchMouseEvent', { type: 'mouseWheel', x: 700, y: 400, deltaX: 0, deltaY: -400 })
  await wait(400); a = await camera(); check('scroll zooms', far(a, b) > 10)
  await run(`document.getElementById('view').focus()`)
  await page('Input.dispatchKeyEvent', { type: 'keyDown', key: 'ArrowLeft' })
  await wait(200); b = await camera(); check('arrow keys turn the hand', far(a, b) > 5)

  if (noWebGL) {
    const softPerf = await run(`const end=performance.now()+20000;while(performance.now()<end){if(hand20.stage.samples>=1)return [hand20.stage.samples,hand20.stage.cost];await new Promise(r=>setTimeout(r,60))}return [hand20.stage.samples,hand20.stage.cost]`)
    check('CPU fallback refines and stays responsive', softPerf[0] >= 1 && softPerf[1] < 250, `samples=${softPerf[0]}, motion cost=${softPerf[1].toFixed(1)} ms`)
  } else {
    const pace = await run(`await hand20.goView('three');const t=[];let last=performance.now();hand20.stage.hold(1500);
      for(let i=0;i<70;i++){await new Promise(requestAnimationFrame);hand20.stage.touch();const n=performance.now();t.push(n-last);last=n}t.sort((a,b)=>a-b);return t[35]`)
    check('turning stays smooth', pace < 34, `median ${pace.toFixed(1)} ms per frame at 1440×900`)
  }

  await size(390, 844, true, 3)
  await page('Emulation.setTouchEmulationEnabled', { enabled: true, maxTouchPoints: 5 })
  await wait(400)
  const phoneLook = total.covers[0] || 'bare'
  await run(`await hand20.chooseLook('${phoneLook}');await hand20.goView('three')`); await shoot('phone-cover')
  await run(`await hand20.chooseLook('bare');hand20.openPanel('pose')`); await wait(900); await shoot('phone-pose')
  if (hasMotion) {
    await run(`hand20.enterReplay('open','pinch_index','slim');hand20.setReplayProgress(0.6)`); await wait(400); await shoot('phone-motion')
    await run(`hand20.exitReplay(true)`)
  }
  await run(`hand20.openPanel('joint')`); await wait(1100); await shoot('phone-joint')
  await run(`hand20.openPanel('')`); await wait(900)
  a = await camera()
  const pinch = d => [{ x: 195 - d, y: 380 }, { x: 195 + d, y: 380 }]
  await page('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: pinch(40) })
  for (const d of [55, 70, 90]) await page('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: pinch(d) })
  await page('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] })
  await wait(400); b = await camera(); check('pinch zooms', far(a, b) > 20)
  for (const [w, h] of [[390, 844], [320, 640], [844, 390], [820, 1180], [1024, 700], [1440, 900]]) {
    await size(w, h, w < 900, 1); await wait(250)
    const over = await run(`const out=[];const seen=[...document.querySelectorAll('#title,#tabs,#views,#dock,#status')].filter(e=>getComputedStyle(e).display!=='none').map(e=>[e.id,e.getBoundingClientRect()]);
      for(const [n,r] of seen)if(r.left<-1||r.right>innerWidth+1||r.top<-1||r.bottom>innerHeight+1)out.push(n+' off screen');
      seen.forEach(([n,r],i)=>seen.slice(i+1).forEach(([m,s])=>{if(r.left<s.right-1&&s.left<r.right-1&&r.top<s.bottom-1&&s.top<r.bottom-1)out.push(n+' over '+m)}));return out`)
    check(`layout holds at ${w}×${h}`, !over.length, over.join(', '))
  }
  await size(844, 390, true, 2); await wait(400); await shoot('phone-wide')
  const outside = requests.filter(u => !u.startsWith('file:') && !u.startsWith('data:') && !u.startsWith('blob:') && u !== 'about:blank')
  check('no network requests', !outside.length, outside.join(' '))
  check('no page errors', !problems.length, [...new Set(problems)].join(' | ').slice(0, 900))
} catch (error) {
  check('run finished', false, error.stack + ' ' + problems.join(' | ').slice(0, 900))
}
const failed = results.filter(r => !r[0]).length
console.log(failed ? `${failed} failed` : `all ${results.length} checks passed`)
finish(failed ? 1 : 0)
