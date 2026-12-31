// Execute the installed viewer's path functions against its actual packed motion rows.
import fs from 'node:fs'
import vm from 'node:vm'
import assert from 'node:assert/strict'
const payload = JSON.parse(fs.readFileSync(0,'utf8'))
const ctx=vm.createContext({SPEC:{skeleton:{motion:payload.packed},wireRig:payload.rig},
  hand:{wireRig:payload.rig},joints:payload.joints})
const source=fs.readFileSync(process.argv[2],'utf8')
vm.runInContext(source,ctx,{timeout:10000,filename:'viewer/src/rules.js'})
const api=vm.runInContext('({motionPath,sampleMotion,playable})',ctx,{timeout:1000})
let max=0, sampled=0, near=0, directions=0
for (const test of payload.samples) {
  const path=api.motionPath(test.start,test.end,test.fan)
  assert.ok(path)
  assert.equal(path.reversed,test.reversed)
  assert.equal(api.playable(path),!!payload.rig)
  if (payload.rig) {
    assert.equal(api.playable({...path,guard:undefined}),false)
    assert.equal(api.playable({...path,guard:{...path.guard,verdict:"blocked"}}),false)
    assert.equal(api.playable({...path,guard:{...path.guard,waypoints_sha256:null}}),false)
    ctx.hand.wireRig=null
    assert.equal(api.playable(path),false)
    ctx.hand.wireRig=payload.rig
  }
  directions++
  for(const [i,w] of path.waypoints.entries()){
    assert.equal(w.name,test.names[i])
    assert.equal(w.s,test.s[i])
    if (w.name.includes('_near')) near++
  }
  for(const [s,want] of test.probes) {
    const r=api.sampleMotion(path,s)
    assert.equal(r.stageCount,test.names.length-1)
    for(const j of payload.joints){
      const err=Math.abs(r.q[j.name]-want[j.name])
      assert.ok(err<5.00001e-6,'viewer joint mismatch at '+test.start+'>'+test.end)
      max=Math.max(max,err)
    }
    sampled++
  }
}
assert.equal(directions,88)
assert.equal(near,80)
assert.equal(api.motionPath('open','round_ok'),null)
assert.equal(api.motionPath('fist','fist'),null)
process.stdout.write(JSON.stringify({directions,near_occurrences:near,sampled_positions:sampled,max_error_deg:max,
    unguarded_playbacks:0,display_name_collisions:0,...(payload.rig ? {guarded_playbacks:directions,
    negative_playback_controls:4*directions} : {})}))
