// Offline Chrome, Node 22+. One supervised process and one inherited CDP pipe, no server.
import {spawn,execFileSync} from 'node:child_process'
import {readFileSync,writeFileSync,mkdirSync,mkdtempSync,rmSync,copyFileSync} from 'node:fs'
import {join,resolve} from 'node:path'
import {tmpdir} from 'node:os'
import {pathToFileURL} from 'node:url'
import {createHash} from 'node:crypto'
import {once} from 'node:events'
import assert from 'node:assert/strict'

const [file,folder,mode,preview]=process.argv.slice(2)
if(!process.env.CHROME || !file || !folder) throw Error('Usage: CHROME=... node smoke_working.mjs PAGE FOLDER [quick|plain|reject|frames|frames-desktop|frames-replay|frames-phone|frames-layout|frames-wide|frames-small|frames-warn|frames-warnphone]')
const url=pathToFileURL(resolve(file)).href
const quick=mode==='quick'
const controlled=mode==='frames'||mode?.startsWith('frames-')
const stage=mode?.match(/^frames-(desktop|replay|phone|layout|wide|small|warn|warnphone)$/)?.[1]
const touchStart=['phone','layout','small','warnphone'].includes(stage)
const enabled=which=>!stage||stage===which||
  (stage==='wide'&&['desktop','replay'].includes(which))||
  (stage==='small'&&['phone','layout'].includes(which))
mkdirSync(folder,{recursive:true})
const hash=d=>createHash('sha256').update(d).digest('hex')
const profile=mkdtempSync(join(tmpdir(),'inspection-'))
const browser=spawn(process.env.CHROME,[
  ...(controlled?['--run-all-compositor-stages-before-draw','--disable-threaded-animation','--disable-threaded-scrolling']:[]),
  '--headless=new','--remote-debugging-pipe','--user-data-dir='+profile,
  '--disable-background-networking','--disable-component-update','--no-first-run',
  '--disable-sync','--disable-extensions','--no-default-browser-check','--disable-crash-reporter',
  '--disable-breakpad','--disable-dev-shm-usage','--metrics-recording-only','--mute-audio',
  '--host-resolver-rules=MAP * ~NOTFOUND','--use-angle=swiftshader','--enable-unsafe-swiftshader',
  '--renderer-process-limit=1','--num-raster-threads=1','--disable-features=OptimizationHints,MediaRouter',
  '--hide-scrollbars','about:blank'],{stdio:['ignore','ignore','pipe','pipe','pipe']})
let err='',seq=0,sessionId,cache=''
const pending=new Map(),errors=[],requests=[],results=[]
const ended=once(browser,'exit')
const stop=setTimeout(()=>{console.error('Browser stage exceeded its time limit',mode,results.at(-1));browser.kill('SIGKILL')},320000)
browser.stderr.on('data',d=>{err=(err+String(d)).slice(-2000)})
browser.on('exit',()=>{for(const w of pending.values()) w.reject(Error('Chrome stopped. '+err))})
browser.stdio[4].setEncoding('utf8')
browser.stdio[4].on('data',msg=>{
  const parts=(cache+msg).split('\0');cache=parts.pop()
  for(const line of parts){
    const p=JSON.parse(line),d=p.params
    if(p.id){
      const m=pending.get(p.id)
      pending.delete(p.id)
      if(p.error)m.reject(Error(p.error.message))
      else m.resolve(p.result)
    }else if(p.method==='Runtime.exceptionThrown') errors.push(d.exceptionDetails.exception?.description || d.exceptionDetails.text)
    else if(p.method==='Runtime.consoleAPICalled'&&d.type==='error') errors.push(d.args.map(a=>a.value??a.description).join(' '))
    else if(p.method==='Log.entryAdded'&&d.entry.level==='error') errors.push(d.entry.text)
    else if(p.method==='Network.requestWillBeSent') requests.push(d.request.url)
  }
})
const send=(method,params={})=>new Promise((resolve,reject)=>{
  pending.set(++seq,{resolve,reject})
  browser.stdio[3].write(JSON.stringify({id:seq,method,params,sessionId})+'\0')
})
const run=async expression=>{
  const out=await send('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true})
  if(out.exceptionDetails)throw Error(out.exceptionDetails.exception?.description||out.exceptionDetails.text)
  return out.result.value
}
// Headless Shell can issue one real WebGL frame per test step. This avoids queueing
// background refinement frames on software rasterizers. No scene or renderer edits.
const begin=png=>send('HeadlessExperimental.beginFrame',png?{screenshot:{format:'png'}}:{})
const frame=()=>controlled ? begin(false) : run('new Promise(done=>requestAnimationFrame(()=>requestAnimationFrame(()=>done(true))))')
const size=async(width,height,mobile=false,deviceScaleFactor=1)=>{
  await send('Emulation.setDeviceMetricsOverride',{width,height,mobile,deviceScaleFactor})
  await send('Emulation.setTouchEmulationEnabled',{enabled:mobile,maxTouchPoints:5})
}
const input=async(method,params)=>{
  const event=send(method,params)
  if(controlled){
    const flushed=await Promise.race([event.then(()=>true),new Promise(r=>setTimeout(()=>r(false),120))])
    if(!flushed)await begin(false)
  }
  return event
}
const click=async(sel,touch=false)=>{
  const [x,y]=await run("(()=>{const r=document.querySelector("+JSON.stringify(sel)+").getBoundingClientRect();if(!r.width||!r.height)throw Error('Invisible button');return [r.x+r.width/2,r.y+r.height/2]})()")
  if(touch){
    await input('Input.dispatchTouchEvent',{type:'touchStart',touchPoints:[{x,y}]})
    await input('Input.dispatchTouchEvent',{type:'touchEnd',touchPoints:[]})
  }else for(const type of ['mousePressed','mouseReleased']) await input('Input.dispatchMouseEvent',{type,x,y,button:'left',clickCount:1})
  // The input dispatch itself delivers the event. Only an animation needs
  // an extra frame before its playback time can be inspected.
  if(!controlled||sel==='#motion-play')await frame()
}
const ok=(name,test)=>{assert(test,name);results.push(name);console.log('OK',name)}
const evaluate=fn=>run("("+fn.toString()+")()")
const cameraState=()=>evaluate(()=>{
  const {camera,controls}=hand20.stage
  return {p:camera.position.toArray(),center:controls.target.toArray(),distance:camera.position.distanceTo(controls.target)}
})
const distance=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]))
async function gestures(mobile){
  const base=await cameraState(), label=mobile?'phone':'desktop'
  if(!mobile){
    const drag=async(button,buttons)=>{
      for(const [type,x,y] of [['mousePressed',660,410],['mouseMoved',723,364],['mouseReleased',723,364]])
        await input('Input.dispatchMouseEvent',{type,x,y,button,buttons:type==='mouseReleased'?0:buttons,clickCount:1})
      if(!controlled)await frame()
    }
    await drag('left',1)
    ok('drag orbits',distance((await cameraState()).p,base.p)>1)
    await drag('right',2)
    ok('right drag pans',distance((await cameraState()).center,base.center)>.01)
    await input('Input.dispatchMouseEvent',{type:'mouseWheel',x:690,y:399,deltaX:0,deltaY:-179})
    if(!controlled)await frame()
    ok('wheel zooms',(await cameraState()).distance<base.distance)
  }else{
    const touch=(type,pts)=>input('Input.dispatchTouchEvent',{type,touchPoints:pts.map(([x,y],id)=>({id,x,y}))})
    await touch('touchStart',[[170,399]])
    await touch('touchMove',[[209,449]])
    await touch('touchEnd',[])
    if(!controlled)await frame()
    ok('one finger orbits',distance((await cameraState()).p,base.p)>1)
    await touch('touchStart',[[150,350],[245,399]])
    await touch('touchMove',[[114,357],[274,433]])
    await touch('touchEnd',[])
    if(!controlled)await frame()
    const end=await cameraState()
    ok('pinch zooms',end.distance<base.distance)
    ok('two fingers pan',distance(end.center,base.center)>.01)
  }
  await click('[data-view="three"]',mobile)
  const reset=await cameraState()
  ok(label+' resets orbit, pan and zoom',distance(reset.p,base.p)<1e-4&&distance(reset.center,base.center)<1e-4)
}
const proof={html_sha256:hash(readFileSync(file)),screens:[],checks:results,frame_control:!!controlled,stage:stage||'all'}
const inspect=()=>evaluate(()=>{
  const h=hand20,[width,height]=h.stage.size,cam=h.stage.camera
  cam.updateMatrixWorld()
  const project=cam.projectionMatrix.clone().multiply(cam.matrixWorldInverse)
  const areas=[...document.querySelectorAll('#title>*,#views,#dock,#panel,#tabs,#status')]
    .filter(el=>!el.hidden&&getComputedStyle(el).visibility==='visible'&&el.getClientRects().length>0)
    .map(el=>{
      if(el.parentElement.id!=='title'||el.id==='replay-badge')return [el.id,el.getBoundingClientRect()]
      const text=document.createRange();text.selectNodeContents(el);return [el.id,text.getBoundingClientRect()]
    })
  let X=1e6,Y=1e6,U=-1e6,V=-1e6
  const hits=new Set(),live=h.hand.parts.filter(p=>p.slot&&p.mode==='show')
  for(const p of live){
    const {batch,id}=p.slot
    const range=batch.getGeometryRangeAt(batch.getGeometryIdAt(id))
    const a=batch.geometry.attributes.position,m=project.clone().multiply(p.matrix).elements
    for(let i=range.vertexStart;i<range.vertexStart+range.vertexCount;i++){
      const x=a.getX(i),y=a.getY(i),z=a.getZ(i),k=m[3]*x+m[7]*y+m[11]*z+m[15]
      const u=((m[0]*x+m[4]*y+m[8]*z+m[12])/k+1)*width/2,v=(1-(m[1]*x+m[5]*y+m[9]*z+m[13])/k)*height/2
      X=Math.min(X,u);Y=Math.min(Y,v);U=Math.max(U,u);V=Math.max(V,v)
      for(const [name,b] of areas)if(u>b.left&&u<b.right&&v>b.top&&v<b.bottom)hits.add(name)
    }
  }
  const gl=h.stage.renderer?.getContext?.()
  return {width,height,bounds:[X,Y,U,V].map(Math.round),overlap:[...hits],visible:live.length,pose:h.app.pose,
    page:document.body.dataset.draw,gl2:!!gl&&gl instanceof WebGL2RenderingContext,
    replay:h.app.replay?.path?.id,progress:h.app.replay?.s,scroll:document.documentElement.scrollWidth>innerWidth,
    wireReady:h.hand.wireRig.allValid&&!h.hand.missingWires()}
})
async function screenshot(name) {
  let encoded
  if(controlled)encoded=(await begin(true)).screenshotData
  else await frame()
  const stats=await inspect()
  const png=Buffer.from(encoded || (await send('Page.captureScreenshot',{format:'png',fromSurface:true})).data,'base64')
  writeFileSync(join(folder,name+'.png'),png)
  proof.screens.push({...stats,png:name+'.png',sha256:hash(png)})
  console.log(name,stats)
  ok(name+' renderer',mode==='plain'?stats.page==='plain':stats.gl2&&stats.page==='full')
  ok(name+' all parts and wires',stats.visible===416 && stats.wireReady)
  const [x,y,X,Y]=stats.bounds
  ok(name+' within viewport',!stats.scroll&&x>=0&&y>=0&&X<=stats.width&&Y<=stats.height&&!stats.overlap.length)
}
try{
  proof.chrome=(await send('Browser.getVersion')).product
  const {targetId}=await send('Target.createTarget',{url:'about:blank',enableBeginFrameControl:controlled})
  sessionId=(await send('Target.attachToTarget',{targetId,flatten:true})).sessionId
  for(const name of ['Page','Runtime','Log','Network'])await send(name+'.enable')
  await send('Network.emulateNetworkConditions',{offline:true,latency:0,downloadThroughput:0,uploadThroughput:0})
  await send('Emulation.setEmulatedMedia',{features:[{name:'prefers-reduced-motion',value:'reduce'}]})
  if(touchStart)await size(390,844,true)
  else await size(quick?1100:1360,quick?720:860)
  if (controlled) {
    await begin(false)
    console.log('Using native Chrome frame control')
  }
  await send('Page.navigate',{url:url+(mode==='plain'?'#draw=plain':'')})
  const deadline=Date.now()+80000
  let ready
  while(Date.now()<deadline){
    ready=await run('document.body?.dataset.ready')
    if(ready==='done'||ready==='error')break
    if(errors.length&&mode!=='reject')throw Error(errors.join('\n'))
    if(controlled)await begin(false)
    await new Promise(r=>setTimeout(r,160))
  }
  if(mode==='reject'){
    ok('stale data fails closed',ready==='error'&&!!errors.length&&errors.some(s=>s.includes('Changed data')))
    ok('no replay on rejected data',await run('!hand20.app.replay && !hand20.hand?.loaded?.mechanism'))
    proof.external_requests=requests.filter(u => /^https?:/.test(u)).length
    ok('no external request on rejection',proof.external_requests===0)
    writeFileSync(join(folder,'rejection.json'),JSON.stringify(proof,null,2)+'\n')
    console.log('Rejected damaged file')
  }else{
    ok('ready offline',ready==='done'&&await run('!navigator.onLine'))
    // On a Linux runner SwiftShader can override the inherited CPU affinity.
    // Reapply just the runner's own one-CPU mask to this browser's GPU process.
    if (process.env.HAND20_SOFTWARE_CPU && process.platform==='linux'){
      const mask=process.env.HAND20_SOFTWARE_CPU
      const pageSession=sessionId
      sessionId=undefined
      const info=await send('SystemInfo.getProcessInfo')
      sessionId=pageSession
      assert(info.processInfo.some(p=>p.type==='GPU'))
      const status=pid=>readFileSync('/proc/'+pid+'/status','utf8')
      assert.equal(status(process.pid).match(/^Cpus_allowed_list:\s*(.*)$/m)[1],mask)
      for(const p of info?.processInfo||[]){
        if(p.type!=='GPU')continue
        assert.equal(readFileSync('/proc/'+p.id+'/cgroup','utf8'),readFileSync('/proc/self/cgroup','utf8'))
        execFileSync('taskset',['-apc',mask,String(p.id)],{timeout:2000})
      }
    }
    proof.source=await run('hand20.SPEC.source')
    const math=proof.parity=await evaluate(()=>{
      const h=hand20,S=h.SPEC.skeleton,k=S.joints.map(j=>j.name),far=(a,b)=>Math.max(...a.map((x,i)=>Math.abs(x-b[i])))
      let tip=0,frame=0,path=0,wire=0,points=0,knots=0,held=0,folds=0
      for(const p in S.poses){
        const q=h.wholePose(p),t=h.fingertips(q),F=h.solve(q)
        for(const d in t)tip=Math.max(tip,far(t[d],S.tips[p][d]))
        S.links.forEach((l,i)=>{
          const e=F[l].elements
          frame=Math.max(frame,far([0,1,2,4,5,6,8,9,10,12,13,14].map(n=>e[n]),S.frames[p][i]))
        })
      }
      for(const r of S.motion.samples){
        const g=h.sampleMotion(h.motionPath(r.start,r.end,r.fan),r.s)
        path=Math.max(path,far(k.map(n=>g.q[n]),r.q))
      }
      for(const r of S.motion.paths){
        for(const [a,b] of [[r.start,r.end],[r.end,r.start]]){
          const route=h.motionPath(a,b,r.fan)
          if(!route||!Object.isFrozen(route)||!Object.isFrozen(route.waypoints))throw Error('missing or mutable route '+r.id)
          if(route.waypoints.some(p=>p.name==='near_ok'))throw Error('unverified timing')
          if(r.end==='round_ok'){
            const [x,y]=route.reversed ? [0,route.waypoints[1].s] : [route.waypoints[1].s,1]
            if(route.waypoints[1].name!=='ready_ok')throw Error('missing hold')
            for(const u of [0,.23,.5,.87,1]){
              const q=h.sampleMotion(route,x+u*(y-x)).q
              if(!k.slice(16).every(n=>q[n]===S.poses.round_ok[n]))throw Error('thumb moved during closure')
              held++
            }
          }
          if(r.end.split('+')[0]==='fist'){
            const w=route.reversed ? route.waypoints[1] : route.waypoints.at(-2)
            if(!/^(via_)?fold(\+fan)?$/.test(w.name))throw Error('unverified direct close')
            folds++
          }
          for(const knot of route.waypoints) {
            const q=h.sampleMotion(route,knot.s).q
            if(!k.every((name,i)=>q[name]===knot.q[i]))throw Error('changed endpoint '+knot.name)
            knots++
          }
        }
      }
      const R=h.SPEC.wireRig
      for(const row of R.checks){
        const g=h.hand.wireRig.worldCenterlines(Object.fromEntries(k.map((n,i)=>[n,row.q[i]])))
        for(const b of R.bundles)for(let c=0;c<4;c++)row.nodes.forEach((m,j)=>{
          points++
          wire=Math.max(wire,Math.hypot(...g[b.name][c][m].map((x,i)=>x-row.pts[b.name][c][j][i])))
        })
      }
      h.hand.place()
      return {tip,frame,path,wire,points,knots,held,folds,poses:Object.keys(S.poses),samples:S.motion.samples.length,
        paths:S.motion.paths.length,bundles:R.bundles.length}
    })
    console.log('link, tip, angle, centerline parity',math)
    ok('all recorded poses and link transforms',math.tip<1e-4&&math.frame<1e-4)
    ok('exact stage endpoints and interior samples both ways',math.path<1e-10&&math.knots>=12)
    ok('all 56 paths and 112 directions',math.paths===56&&math.samples>760)
    ok('the thumb holds on closing and reopening',math.held===40)
    ok('every fist path uses its intermediate fold',math.folds===22)
    ok('all moving bundles agree with reference to 0.002 mm',math.bundles===15&&math.points>=420&&math.wire<.002)
    const colors=proof.colors=await evaluate(()=>{
      const s=hand20.hand.parts,white=p=>p.base.getHexString()==='e6e5e0'
      const ws=s.filter(p=>p.ws),pads=s.filter(p=>p.n==='thumb_ip_pad'||p.n.endsWith('_dip_cup'))
      const dark=s.filter(p=>p.n.startsWith('loom_')&&p.c==='#223438')
      const full=document.body.dataset.draw==='full'
      const material=(p,f,r,m)=>{
        if(p.f!==f)return false
        if(!full)return true
        const mat=p.slot?.batch.material
        return !!mat&&mat.roughness===r&&mat.metalness===m&&mat.color.toArray().every(v=>v===1)
      }
      const rest=()=>JSON.stringify(s.filter(p=>!p.ws).map(p=>[p.f,p.base.getHexString()]))
      const before=rest(),initial=ws.filter(p=>material(p,'present',.8,0)).length
      hand20.setFinish('engineering')
      const metal=ws.filter(p=>material(p,'metal',.33,.92)).length
      const plastic=ws.filter(p=>material(p,'plastic',.5,0)).length
      const unchanged=before===rest()
      hand20.setFinish('white')
      const restored=ws.filter(p=>material(p,'present',.8,0)).length
      return {initial,metal,plastic,restored,unchanged:unchanged&&before===rest(),
        structures:ws.filter(white).length,pads:pads.filter(white).length,dark:dark.length,
        cans:s.filter(p=>p.n.endsWith('_stator')&&!p.ws&&!white(p)).length}
    })
    console.log('material readback',colors)
    ok('engineering preserves metal and polymer, white restores all 40',colors.initial===40&&colors.metal===25&&colors.plastic===15&&colors.restored===40&&colors.unchanged)
    ok('white structure, pads, dark harness and distinct hardware',colors.structures===40&&colors.pads===5&&colors.dark===25&&colors.cans===20)
    ok('exactly one model and default Round OK',await run("hand20.app.pose==='round_ok'&&hand20.app.finish==='white'&&hand20.app.look==='bare'&&!Object.keys(hand20.SPEC.covers).length"))
    if(enabled('desktop'))await screenshot('desktop-round-ok')
    if(mode==='full' && !errors.length && requests.every(u=>u.split('#')[0]===url || /^(data:|blob:)/.test(u))){
      const snap=proof.screens[0],
        partial={...proof,external_requests:0,stage:'Desktop WebGL 2 startup and route readback'}
      writeFileSync(join(folder,'desktop.json'),JSON.stringify(partial,null,2)+'\n')
      if(preview){
        const shots=join(preview,'motion-proof'), dest=join(preview,'working-hand.html')
        mkdirSync(shots,{recursive:true})
        copyFileSync(join(folder,snap.png),join(shots,snap.png))
        copyFileSync(join(folder,'desktop.json'),join(shots,'desktop.json'))
        copyFileSync(file,dest)
        assert(hash(readFileSync(dest))===proof.html_sha256)
      }
      console.log('Desktop WebGL passed',proof.html_sha256,snap.sha256)
    }
    if (enabled('desktop') && !quick && mode!=='plain') await gestures(false)
    if (enabled('replay')) {
      await click('[data-panel="pose"]')
      ok('separate pose and path checks',await run("document.getElementById('pose-check').textContent.includes('Visual only')&&document.getElementById('motion-study').textContent.includes('No powered certification')"))
      const checks=proof.paths=await evaluate(()=>{
        const h=hand20,state=h.app,q=()=>Object.values(h.hand.q)
        const tested=[]
        for(const path of h.SPEC.skeleton.motion.paths){
          const {start:a,end:b,fan}=path
          let r=h.enterReplay(a,b,fan)
          if(!r||!h.setReplayProgress(.43))throw Error('route unavailable '+path.id)
          const at=q()
          h.reverseReplay()
          if(!state.replay||state.replay.path.start!==b||q().some((x,i)=>Math.abs(at[i]-x)>1e-10))throw Error('reverse '+path.id)
          if(!h.setReplayProgress(1)||!h.hand.wireRig.allValid||h.hand.missingWires())throw Error('reverse wire '+path.id)
          h.exitReplay(true)
          tested.push(path.id)
        }
        const r=h.enterReplay('open','round_ok','slim')
        const copy=structuredClone(r.path);copy.waypoints.at(-1).q[0]+=.01;r.path=copy
        if(h.setReplayProgress(.5)||state.replay)throw Error('forged path accepted')
        if(h.enterReplay('neutral','unknown','slim')||state.replay)throw Error('unknown endpoint')
        h.enterReplay('open','round_ok','slim')
        if(h.setReplayProgress(NaN)||state.replay)throw Error('invalid time')
        if(h.enterReplay('near_ok','round_ok','slim')||state.replay||h.motionPath('round_ok','fist'))throw Error('failed approach exposed')
        if(!h.enterRoundOkPath('open')||!h.setReplayProgress(state.replay.path.waypoints[1].s))throw Error('Round OK route')
        return tested
      })
      ok('every route played forward, reversed and restored',checks.length===math.paths)
      ok('changed waypoints, missing route and invalid time refused',true)
      await screenshot('desktop-staged')
      ok('reverse control starts with the same hand',await evaluate(()=>{
        const h=hand20,q={...h.hand.q}
        document.getElementById('motion-rev').click()
        return h.app.replay?.path.id==='round_ok>open'&&Object.keys(q).every(k=>Math.abs(q[k]-h.hand.q[k])<1e-10)
      }))
      await run("hand20.setReplayProgress(0);document.getElementById('motion-play').click()")
      await frame()
      ok('Round OK animated rewind',await run("hand20.app.replay.path.id==='round_ok>open' && hand20.app.replay.playing && hand20.app.replay.s>0"))
      await run("hand20.toggleReplayPlay();hand20.setReplayProgress(.54)")
      await screenshot('desktop-reverse')
      await run("hand20.enterRoundOkPath('open')")
      await run('hand20.exitReplay(true);hand20.openPanel("",false);hand20.goView("three",0)')
    }
    if (enabled('phone')) {
      if(!touchStart){
        await size(390,844,true,quick||controlled?1:2)
        await frame()
        await run('hand20.goView("three",0)')
      }
      await screenshot('phone-round-ok')
      if (!quick && mode!=='plain') await gestures(true)
      if(!quick){
        await click('[data-panel="pose"]',true)
        const pose=math.poses.includes('pinch_index')?'pinch_index':'open'
        await run("document.querySelector('[data-pose="+pose+"]').scrollIntoView({block:'center'})")
        await click('[data-pose="'+pose+'"]',true)
        ok('phone preset selects exact stored endpoint',await run("hand20.app.pose==='"+pose+"'&&Object.entries(hand20.wholePose('"+pose+"')).every(([n,v])=>v===hand20.hand.q[n])"))
        await screenshot('phone-preset')
        await run('document.getElementById("motion-play").scrollIntoView({block:"center"})')
        await click('#motion-play',true)
        ok('phone play starts',await run("hand20.app.replay?.s>0&&hand20.app.replay.playing"))
        await click('#motion-play',true)
        ok('phone play pauses',await run('!hand20.app.replay.playing'))
        ok('phone plays the approved approach',await run("hand20.app.replay.path.id==='open>round_ok'&&hand20.app.replay.path.waypoints[1].name==='ready_ok'"))
        await run('hand20.setReplayProgress(.5+hand20.app.replay.path.waypoints[1].s/2)')
        await screenshot('phone-stage')
        await run('hand20.exitReplay(true);hand20.openPanel("",false);hand20.chooseRoundOk()')
      }
    }
    if(enabled('layout')&&!quick){
      await size(320,568,true)
      await frame()
      await run('hand20.goView("three",0)')
      await screenshot('small-phone')
      await size(844,390,true)
      await frame()
      await run('hand20.goView("three",0)')
      await screenshot('landscape')
    }
    if (stage==='warn' || stage==='warnphone') {
      const mobile=stage==='warnphone', label=mobile?'phone':'desktop'
      const focus=sel=>run("document.querySelector("+JSON.stringify(sel)+").scrollIntoView({block:'center',behavior:'instant'})")
      const press=async sel=>{await focus(sel);await click(sel,mobile)}
      const key=async(id,key,n)=>{
        await focus('#q-thumb_'+id)
        await run("document.getElementById('q-thumb_"+id+"').focus({preventScroll:true})")
        for(const type of ['keyDown','keyUp'])await input('Input.dispatchKeyEvent',{type,key,code:key,windowsVirtualKeyCode:n,nativeVirtualKeyCode:n})
      }
      proof.manual=[]
      const setBaseByTouch=async angle=>{
        await focus('#q-thumb_cmc')
        const [x,y]=await run("(()=>{const el=document.getElementById('q-thumb_cmc'),r=el.getBoundingClientRect();return [r.left+9+("+angle+"-el.min)/(el.max-el.min)*(r.width-18),r.top+r.height/2]})()")
        await input('Input.dispatchTouchEvent',{type:'touchStart',touchPoints:[{x,y}]})
        await input('Input.dispatchTouchEvent',{type:'touchEnd',touchPoints:[]})
      }
      proof.thumbFrames=[]
      const check=async(c,m,expected)=>{
        const state=await evaluate(()=>{
          const h=hand20,n=document.getElementById('thumb-wire'),r=n?.getBoundingClientRect(),s=n&&getComputedStyle(n)
          const q=h.hand.q,custom=h.app.pose==='custom'&&!h.app.replay
          const visible=r&&r.width>0&&r.height>0&&r.left>=0&&r.top>=0&&r.right<=innerWidth&&r.bottom<=innerHeight
            &&s.display!=='none'&&s.visibility==='visible'&&s.opacity!=='0'&&s.color==='rgb(255, 171, 87)'
          return {cmc:q.thumb_cmc,mcp:q.thumb_mcp,custom,otherZero:Object.keys(q).every(k=>['thumb_mcp','thumb_cmc'].includes(k)||q[k]===0),
            label:n?.textContent,code:n?.dataset.risk||'',visible:!!visible,broad:h.conflicts(q).length,
            driveMessage:document.getElementById('clash').textContent,allValid:h.hand.wireRig.allValid,
            bounds:r&&[r.left,r.top,r.right,r.bottom].map(Math.round)}
        })
        console.log('Thumb input',state)
        proof.manual.push(state)
        if ((m===0&&[-15,-11,-8.5].includes(c))||(m===75&&[1,3.15234375].includes(c))) {
          proof.thumbFrames.push(await evaluate(()=>{
            const h=hand20,q=h.hand.q,F=h.solve(q),j=h.SPEC.skeleton.joints.find(v=>v.name==='thumb_cmc')
            const drive=F[j.parent].clone().multiply(F[j.parent].clone().fromArray(j.drive))
            const nodes=h.hand.wireRig.worldCenterlines(q).loom_thumb_mcp
            return {cmc:q.thumb_cmc,mcp:q.thumb_mcp,drive:drive.elements,link:F.thumb_mcp.elements,nodes}
          }))
        }
        ok('manual '+c+' / '+m,state.cmc===c&&state.mcp===m&&state.custom&&state.otherZero&&state.allValid&&state.code===expected
          &&(expected ? state.visible&&state.label.includes('Thumb wire')&&state.label.includes('Use Staged moves') : !state.visible))
        if(c===-11&&m===0)ok('catches a silent broad screen',state.broad===0)
        if(c===1&&m===75)ok('independent drive warning retained',state.broad>0&&state.driveMessage.length>0)
      }
      await click('[data-panel="pose"]',mobile)
      await press('[data-pose="neutral"]')
      await press('[data-digit="thumb"]')
      ok('neutral and unchanged slider limits',await evaluate(()=>{
        const x=document.getElementById('q-thumb_cmc'),y=document.getElementById('q-thumb_mcp')
        return hand20.app.pose==='neutral'&&Object.values(hand20.hand.q).every(v=>v===0)&&x.min==='-15'&&x.max==='65'&&y.max==='75'
      }))
      if(mobile)await setBaseByTouch(-15)
      else await key('cmc','Home',36)
      await check(-15,0,'3')
      await screenshot(label+'-screw')
      if(mobile)await setBaseByTouch(-11)
      else for(let i=0;i<4;i++)await key('cmc','ArrowRight',39)
      await check(-11,0,'y')
      await screenshot(label+'-yoke')
      const pose=(c,m)=>run('hand20.setPose({...hand20.wholePose("neutral"),thumb_cmc:'+c+',thumb_mcp:'+m+'})')
      for(const [c,m,kind] of [[-8.5,0,'y'],[-8,0,'!'],[-7.5,0,''],[-8.43,0,'?'],[2,75,'y'],[3,75,'y'],[3.15234375,75,'y'],[5,75,'!'],[6,75,''],[26,75,''],[6.000000000000001,75,'?'],[0,5.000000000000001,'?']]){
        await pose(c,m)
        await check(c,m,kind)
      }
      await press('[data-pose="neutral"]')
      await key('cmc','ArrowRight',39)
      await key('mcp','End',35)
      await check(1,75,'y')
      await screenshot(label+'-positive')
      await press('[data-route="open>round_ok"]')
      ok('registered play removes custom caution',await run("hand20.app.replay?.path.id==='open>round_ok'&&document.getElementById('thumb-wire').hidden"))
      await run('hand20.setReplayProgress(.95);hand20.reverseReplay()')
      ok('reverse holds the correct pose',await run("hand20.app.replay?.path.id==='round_ok>open'&&document.getElementById('thumb-wire').hidden"))
      await press('[data-pose="neutral"]')
      ok('named pose restores header',await run("!hand20.app.replay&&hand20.app.pose==='neutral'&&document.getElementById('thumb-wire').hidden&&!document.getElementById('line').hidden"))
      await pose(-11,0)
      await run("hand20.openPanel('',false)")
      ok('warning outside Pose panel',await run("document.getElementById('thumb-wire').getBoundingClientRect().height>0"))
      await run("hand20.setPose('open')")
      ok('named pose outside panel clears warning',await run("document.getElementById('thumb-wire').hidden"))
    }
    ok('no browser errors',!errors.length)
    ok('single local file and zero network requests',requests.filter(x=>!x.startsWith('data:')&&!x.startsWith('blob:')).length===1&&requests.some(x=>x.split('#')[0]===url))
    proof.external_requests=0
    writeFileSync(join(folder,'browser.json'),JSON.stringify(proof,null,2)+'\n')
    console.log('Passed',results.length,'checks')
  }
}catch(e){
  console.error(e.stack,errors,err.slice(-400))
  process.exitCode=1
}finally{
  sessionId=undefined
  if(browser.exitCode===null) {
    await send('Browser.close').catch(()=>{})
    await ended
  }
  clearTimeout(stop)
  rmSync(profile,{recursive:true,force:true,maxRetries:4})
}
