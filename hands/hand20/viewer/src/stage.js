// ---- Studio: lighting, materials and a renderer that refines while still.
//
// Moving frames use one soft key and one fill. Once the view rests, up to 72
// frames are averaged while the lights and the pixel grid shift, which gives
// area shadows, contact darkening and clean edges without a post chain.

const { Vector2, Vector3, Vector4, Matrix4, Quaternion, Color } = THREE
const calm = matchMedia('(prefers-reduced-motion: reduce)')
const coarse = matchMedia('(pointer: coarse)').matches
const shared = {
  envDiffuse: { value: 1 },
  relief: { value: 1 },   // 0 hides the drawn yarn and dots, and opens the shadows, to judge a bare shape
  cutColor: { value: new Color('#c9a878') },
}

THREE.ShaderChunk.lights_fragment_maps = THREE.ShaderChunk.lights_fragment_maps.replace(
  'iblIrradiance += getIBLIrradiance( geometryNormal );',
  'iblIrradiance += getIBLIrradiance( geometryNormal ) * STUDIO_DIFFUSE;')

const FINISHES = {
  metal: { roughness: .33, metalness: .92, envMapIntensity: 1.2 },
  bronze: { roughness: .34, metalness: .9, envMapIntensity: 1.6 },
  dark: { roughness: .42, metalness: .3, envMapIntensity: 5 },
  structure: { roughness: .5, metalness: .1, envMapIntensity: 5 },
  flex: { roughness: .42, metalness: 0, clearcoat: .25, clearcoatRoughness: .4 },
  plastic: { roughness: .5, metalness: 0 },
  soft: { roughness: .8, metalness: 0 },
  present: { roughness: .8, metalness: 0, envMapIntensity: 1 },
  knit: { roughness: .9, metalness: 0, sheen: .25, sheenRoughness: .45, sheenColor: '#ffffff' },
  twill: { roughness: .86, metalness: 0, sheen: .2, sheenRoughness: .45, sheenColor: '#ffffff' },
  dip: { roughness: .5, metalness: 0, clearcoat: .08, clearcoatRoughness: .5, sheen: .15, sheenRoughness: .6, sheenColor: '#fff4ec' },
  grip: { roughness: .7, metalness: 0, sheen: .15, sheenRoughness: .5, sheenColor: '#ffffff' },
  skin: { roughness: .42, metalness: 0, clearcoat: .22, clearcoatRoughness: .34, sheen: .2, sheenRoughness: .8, sheenColor: '#fff4ec' },
  shell: { roughness: .42, metalness: 0, clearcoat: .15, clearcoatRoughness: .32 },
  nail: { roughness: .24, metalness: 0, clearcoat: .58, clearcoatRoughness: .18, sheen: .22, sheenRoughness: .35, sheenColor: '#fff9f5', envMapIntensity: 1.35 },
}
// Slim Pearl is a fine matte silicone, as in render/materials.py. The earlier hand keeps the values above.
if (SPEC.profile === 'slim') Object.assign(FINISHES.skin, { roughness: .53, clearcoat: .1, clearcoatRoughness: .42 })
// The nails of Slim Seam and Pearl. A soft sheen shows the whole plate, where the glossier nail above shows glints.
FINISHES.satin = { ...FINISHES.nail, roughness: .36, clearcoat: .25, clearcoatRoughness: .35 }

// Surface relief in millimetres. Wales run along the finger 0.6 mm apart, dots
// sit 0.95 mm apart on a hexagonal grid. Both fade out before they can shimmer.
// Returns the yarn and the dots. Display finish only, the outline never changes.
const WEAVE = `
  vec2 relief(vec2 p, float zone){
    vec2 s = p * vec2(GAUGE, GAUGE * 1.25);
    float keep = 1. - smoothstep(.9, 2.6, max(length(dFdx(s)), length(dFdy(s))));
    float wale = abs(cos(s.x * .5));
    float loop = .5 + .5 * sin(s.y + 2.6 * abs(sin(s.x * .5)));
    vec2 g = p / vec2(.95, .823), c = vec2(g.x + .5 * mod(floor(g.y), 2.), g.y);
    vec2 d = (fract(c) - .5) * vec2(.95, .823);
    float far = 1. - smoothstep(.2, .6, max(length(dFdx(g)), length(dFdy(g))));
    float dot = mix(.42, smoothstep(.33, .15, length(d)), far);
    return vec2(mix(.5, wale * .55 + loop * .45, keep), dot * zone);
  }`
const RELIEF = `
  vec3 kn = pow(abs(normalize(vKnitNormal)), vec3(6.));
  kn /= kn.x + kn.y + kn.z;
  float zone = smoothstep(.42, .62, ZONE);
  vec2 cloth = relief(vKnit.zy, zone) * kn.x + relief(vKnit.xz, zone) * kn.y + relief(vKnit.xy, zone) * kn.z;
  cloth *= uRelief;
  cloth.x *= YARN;
  float height = mix(cloth.x, YARN + .7, cloth.y);`

function applyPresentMaterial(m, mode, engineeringFinish) {
  const finish = mode === 'engineering' ? engineeringFinish : 'present'
  const values = FINISHES[finish]
  if (!values) throw Error('Unknown structural material')
  m.color.setScalar(finish === 'structure' || finish === 'dark' ? 2.3 : 1)
  m.roughness = values.roughness
  m.metalness = values.metalness
  m.envMapIntensity = values.envMapIntensity ?? 1
  m.needsUpdate = true
}

function studioMaterial(finish, cover) {
  const m = new THREE.MeshPhysicalMaterial({ color: 0xffffff, ...FINISHES[finish] })
  // Graphite parts get twice the light, or they would vanish into a dark room.
  if (finish === 'structure' || finish === 'dark') m.color.setScalar(2.3)
  if (cover) {
    m.side = THREE.DoubleSide
    m.clippingPlanes = [cover]
    m.clipShadows = true
  }
  m.onBeforeCompile = s => {
    s.uniforms.uEnvDiffuse = shared.envDiffuse
    s.uniforms.uCut = shared.cutColor
    s.uniforms.uRelief = shared.relief
    s.fragmentShader = 'uniform float uEnvDiffuse, uRelief; uniform vec3 uCut;\n#define STUDIO_DIFFUSE uEnvDiffuse\n' + s.fragmentShader
    if (cover) {
      // Closed solids show their back faces only where the reveal cuts them.
      s.fragmentShader = s.fragmentShader.replace('#include <opaque_fragment>',
        '#include <opaque_fragment>\n if (!gl_FrontFacing) gl_FragColor = vec4(uCut * .75, 1.);')
    }
    if (['knit', 'dip', 'twill', 'grip'].includes(finish)) {
      const zoned = finish === 'knit' || finish === 'dip'
      s.vertexShader = `${zoned ? 'attribute float zone; varying float vZone;' : ''} varying vec3 vKnit; varying vec3 vKnitNormal;\n` + s.vertexShader.replace('#include <begin_vertex>',
        `#include <begin_vertex>\n vKnit = position; vKnitNormal = normal;${zoned ? ' vZone = zone;' : ''}`)
      s.fragmentShader = `#define GAUGE ${finish === 'twill' ? '15.7' : '10.47'}\n#define YARN ${finish === 'dip' ? '.35' : '1.'}\n#define ZONE ${zoned ? 'vZone' : finish === 'grip' ? '1.' : '0.'}\n${zoned ? 'varying float vZone;' : ''} varying vec3 vKnit; varying vec3 vKnitNormal;\n${WEAVE}\n` + s.fragmentShader
        .replace('#include <color_fragment>', `#include <color_fragment>\n${RELIEF}\n diffuseColor.rgb *= mix(1. - .09 * YARN + .09 * cloth.x, 1., cloth.y);`)
        .replace('#include <roughnessmap_fragment>', '#include <roughnessmap_fragment>\n roughnessFactor = mix(roughnessFactor, .5, cloth.y);')
        .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
          vec3 kx = dFdx(-vViewPosition), ky = dFdy(-vViewPosition);
          vec3 r1 = cross(ky, normal), r2 = cross(normal, kx);
          float kd = dot(kx, r1) * faceDirection;
          vec3 kg = sign(kd) * (dFdx(height) * r1 + dFdy(height) * r2) * .055;
          normal = normalize(abs(kd) * normal - kg);`)
    }
  }
  m.customProgramCacheKey = () => `${finish}${cover ? 'cover' : ''}`
  return m
}

// Width, height, brightness, place and tint of each panel around the hand.
const SOFTBOXES = [
  [9, 22, 5.2, -19, 9, 5, '#fffdf9'],        // tall raking key on the thumb side
  [2.6, 30, 9, 17, 3, -12, '#eff4fb'],       // narrow cool rim on the far side
  [5, 26, 1.9, -20, 5, -8.5, '#f3f7ff'],     // meets the drive backs in the first view
  [4.5, 24, 1.9, 17, 7, 11, '#fbfcff'],      // meets the screw faces from the screw side
  [15, 4, 2.2, 3, 21, -3],
  [1.4, 18, 1.5, 11, 2, 17, '#f4f8ff'],      // thin catch light for metal
]
// The main light, where it comes from in the camera's own turn and how strong. The side one draws form on
// hard parts. On a one-piece white skin it burns out the nail edges and one fingertip shades the next.
const KEY_LIGHTS = {
  side: { from: [-.74, .55, .78], power: 3.7 },
  front: { from: [-.3, .75, .85], power: 2.2 },
}
shared.key = KEY_LIGHTS.side

function softboxes(renderer) {
  const room = new THREE.Scene()
  const add = (geometry, level, place, tint = '#ffffff') => {
    const o = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({ color: new Color(tint).multiplyScalar(level), side: THREE.DoubleSide }))
    place(o)
    room.add(o)
  }
  const sky = new THREE.Mesh(new THREE.SphereGeometry(40, 32, 24), new THREE.ShaderMaterial({
    side: THREE.BackSide,
    vertexShader: 'varying vec3 d; void main(){ d = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.); }',
    fragmentShader: `varying vec3 d; void main(){ vec3 n = normalize(d);
      vec3 c = mix(vec3(.016, .018, .020), vec3(.088, .096, .104), smoothstep(-.7, .8, n.y));
      gl_FragColor = vec4(c * (.9 + .3 * n.z), 1.); }`,
  }))
  room.add(sky)
  for (const [w, h, level, x, y, z, tint] of SOFTBOXES) add(new THREE.PlaneGeometry(w, h), level, o => { o.position.set(x, y, z); o.lookAt(0, 0, 0) }, tint)
  const maker = new THREE.PMREMGenerator(renderer)
  const texture = maker.fromScene(room, .035, .1, 100).texture
  maker.dispose()
  return texture
}

function createStage(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: false, alpha: false, powerPreference: 'high-performance', preserveDrawingBuffer: false })
  renderer.localClippingEnabled = true
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFShadowMap
  renderer.shadowMap.autoUpdate = false
  renderer.setClearColor(0, 0)
  const scene = new THREE.Scene()
  scene.environment = softboxes(renderer)

  const camera = new THREE.PerspectiveCamera(24, 1, 10, 4000)
  const controls = new THREE.OrbitControls(camera, canvas)
  Object.assign(controls, { enableDamping: true, dampingFactor: .09, rotateSpeed: .75, zoomSpeed: .9, minDistance: 70, maxDistance: 1600, zoomToCursor: !coarse })

  const lamp = (size, intensity, radius) => {
    const l = new THREE.DirectionalLight('#ffffff', intensity)
    l.castShadow = true
    l.shadow.mapSize.setScalar(size)
    l.shadow.bias = -.0004
    l.shadow.normalBias = .32
    l.shadow.radius = radius
    Object.assign(l.shadow.camera, { left: -190, right: 190, top: 190, bottom: -190, near: 60, far: 1100 })
    scene.add(l, l.target)
    return l
  }
  const key = lamp(coarse ? 1536 : 2560, KEY_LIGHTS.side.power, 3.2), dome = lamp(coarse ? 1024 : 1536, 1, 5)
  key.color.set('#fffdfa')
  dome.color.set('#e9f1fa')

  // The ground only exists where the light pools.
  const ground = new THREE.MeshStandardMaterial({ color: '#1f2325', roughness: .8, metalness: 0, transparent: true, envMapIntensity: .5 })
  ground.onBeforeCompile = s => {
    s.vertexShader = 'varying vec2 vGround;\n' + s.vertexShader.replace('#include <begin_vertex>', '#include <begin_vertex>\n vGround = position.xy;')
    s.fragmentShader = '#define STUDIO_DIFFUSE 1.\nvarying vec2 vGround;\n' + s.fragmentShader.replace('#include <color_fragment>',
      '#include <color_fragment>\n float away = length(vGround) / 430.; diffuseColor.a *= .8 * pow(max(0., 1. - away * away), 2.4);')
  }
  const floor = new THREE.Mesh(new THREE.CircleGeometry(430, 96), ground)
  floor.rotation.x = -Math.PI / 2
  floor.receiveShadow = true
  floor.renderOrder = -1
  scene.add(floor)

  // ---- Targets
  const target = (type, samples) => new THREE.WebGLRenderTarget(4, 4, { type, samples, depthBuffer: samples > 0, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter, generateMipmaps: false })
  const live = target(THREE.HalfFloatType, 4), base = target(THREE.HalfFloatType, 0), held = target(THREE.HalfFloatType, 0)
  let sum = target(THREE.HalfFloatType, 0), spare = target(THREE.HalfFloatType, 0)
  const quadCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1)
  const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2))
  const quadScene = new THREE.Scene()
  quad.frustumCulled = false
  quadScene.add(quad)
  const vertexShader = 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = vec4(position.xy, 0., 1.); }'
  const plain = extra => new THREE.ShaderMaterial({ vertexShader, depthTest: false, depthWrite: false, blending: THREE.NoBlending, ...extra })
  // One sample that is not a finite number would stay in the average for good, as a black dot that not even
  // turning the hand clears. It is left out instead. Read from the bits, since a fast compiler may drop isnan().
  const JOIN = `
    bool sound(vec4 c){ return all(notEqual(floatBitsToUint(c) & 0x7f800000u, uvec4(0x7f800000u))); }
    vec4 join(vec4 p, vec4 n, float w){ return !sound(n) ? p : sound(p) ? mix(p, n, w) : n; }`
  const blend = plain({
    uniforms: { a: { value: null }, b: { value: null }, w: { value: 1 } },
    // At full weight the old picture is not read at all.
    fragmentShader: `varying vec2 vUv; uniform sampler2D a, b; uniform float w; ${JOIN}
      void main(){ vec4 n = texture2D(b, vUv); gl_FragColor = w < 1. ? join(texture2D(a, vUv), n, w) : n; }`,
  })
  const present = plain({
    uniforms: { a: { value: null }, b: { value: null }, w: { value: 0 }, focus: { value: new Vector2(.5, .56) }, aspect: { value: 1 }, glow: { value: 0 } },
    fragmentShader: `varying vec2 vUv; uniform sampler2D a, b; uniform float w, aspect, glow; uniform vec2 focus; ${JOIN}
      vec3 neutral(vec3 c){
        c *= .95;
        float x = min(c.r, min(c.g, c.b)), o = x < .08 ? x - 6.25 * x * x : .04;
        c -= o;
        float p = max(c.r, max(c.g, c.b)), s = .74;
        if (p < s) return c;
        float d = 1. - s, q = 1. - d * d / (p + d - s);
        c *= q / p;
        float g = 1. - 1. / (.12 * (p - q) + 1.);
        return mix(c, vec3(q), g);
      }
      float hash(vec2 p){ return fract(sin(dot(p, vec2(12.9898, 78.233))) * 43758.5453); }
      void main(){
        vec4 t = join(texture2D(a, vUv), texture2D(b, vUv), w);
        if (!sound(t)) t = vec4(0.);
        vec2 e = (vUv - focus) * vec2(min(aspect, 1.7), 1.);
        float d = length(e * vec2(.95, 1.));
        vec3 back = mix(vec3(.0125, .0142, .0155), vec3(.0045, .0052, .0058), smoothstep(0., .95, d));
        vec3 slate = mix(vec3(.050, .057, .062), vec3(.0060, .0069, .0077), smoothstep(0., .72, d));
        back = mix(back, slate, glow);
        vec3 c = t.a > 0. ? neutral(t.rgb / t.a * mix(1., 1.22, glow)) * t.a : vec3(0.);
        c += back * (1. - t.a);
        c = mix(c * 12.92, 1.055 * pow(max(c, vec3(1e-5)), vec3(1. / 2.4)) - .055, step(.0031308, c));
        gl_FragColor = vec4(c + (hash(gl_FragCoord.xy) - .5) / 255., 1.);
      }`,
  })
  const fullscreen = (material, to) => {
    quad.material = material
    renderer.setRenderTarget(to)
    renderer.render(quadScene, quadCamera)
  }

  // ---- Light rig turns with the camera, like a hand on a turntable.
  const focus = new Vector3(0, 90, 0), direction = new Vector3(), yaw = new Quaternion(), up = new Vector3(0, 1, 0)
  let lift = 0, spanSize = 190
  const aim = (l, x, y, z) => {
    direction.set(x, y, z).normalize().applyQuaternion(yaw)
    l.position.copy(focus).addScaledVector(direction, 560)
    l.target.position.copy(focus)
    l.updateMatrixWorld()
    l.target.updateMatrixWorld()
  }
  const halton = (i, b) => { let f = 1, r = 0; while (i) { f /= b; r += f * (i % b); i = Math.floor(i / b) } return r }
  const still = coarse ? 40 : 72
  let count = 0, dirty = true, busyUntil = 0, pixel = 1, width = 1, height = 1, speed = 0, last = 0, quality = 1, wanted = 1
  const listeners = []

  function light(sample) {
    const { from, power } = shared.key
    key.intensity = power
    const angle = Math.atan2(camera.position.x - controls.target.x, camera.position.z - controls.target.z)
    yaw.setFromAxisAngle(up, angle)
    scene.environmentRotation.set(0, angle, 0)
    if (sample < 0) {
      aim(key, ...from)
      aim(dome, .5, .55, .9)
      dome.intensity = .34
      shared.envDiffuse.value = .9
    } else {
      const u = halton(sample + 1, 2), v = halton(sample + 1, 3), r = .13 * Math.sqrt(u), t = 6.2832 * v
      aim(key, from[0] + r * Math.cos(t), from[1] + r * Math.sin(t), from[2] - r * Math.cos(t))
      const y = 1 - (shared.relief.value ? 1.42 : 2) * halton(sample + 1, 5), h = Math.sqrt(1 - y * y), a = 6.2832 * halton(sample + 1, 7)
      aim(dome, h * Math.cos(a), y, h * Math.sin(a) + .16)
      dome.intensity = shared.relief.value ? 1.05 : 1.7
      shared.envDiffuse.value = .35
    }
    renderer.shadowMap.needsUpdate = true
  }

  function setQuality(q) {
    quality = q
    live.setSize(Math.round(width * pixel * q), Math.round(height * pixel * q))
  }

  function draw(sample) {
    light(sample)
    camera.updateProjectionMatrix()
    if (sample >= 0) {
      const e = camera.projectionMatrix.elements
      e[8] += (halton(sample + 1, 2) - .5) * 2 / live.width
      e[9] += (halton(sample + 1, 3) - .5) * 2 / live.height
      camera.projectionMatrixInverse.copy(camera.projectionMatrix).invert()
    }
    floor.visible = camera.position.y > floor.position.y + 1
    renderer.setRenderTarget(live)
    renderer.clear()
    renderer.render(scene, camera)
  }

  /** Fade from the picture on screen to the next one. Nothing in between is drawn. */
  let fade = null
  function dissolve(ms) {
    if (calm.matches || !width) return
    if (!count) draw(-1)
    blend.uniforms.a.value = count ? present.uniforms.a.value : live.texture
    blend.uniforms.b.value = count ? present.uniforms.b.value : live.texture
    blend.uniforms.w.value = count ? present.uniforms.w.value : 0
    fullscreen(blend, held)
    fade = { from: performance.now(), ms }
    dirty = true
  }

  function frame(now) {
    requestAnimationFrame(frame)
    const gap = now - last
    last = now
    let moving = now < busyUntil
    for (const f of listeners) moving = f(now, Math.min(gap, 50)) || moving
    moving = controls.update() || moving
    if (document.hidden) return
    const mixed = fade ? Math.min(1, Math.max(0, (now - fade.from) / fade.ms)) : 1
    if (mixed >= 1) fade = null
    if (moving || dirty || fade) {
      if (moving && gap < 200) {
        speed = speed * .9 + gap * .1
        if (speed > 27 && wanted > .5) { wanted -= .25; speed = 17 }
      }
      const q = moving ? wanted : 1
      if (q !== quality) setQuality(q)
      draw(-1)
      present.uniforms.a.value = fade ? held.texture : live.texture
      present.uniforms.b.value = live.texture
      present.uniforms.w.value = fade ? mixed * mixed * (3 - 2 * mixed) : 0
      fullscreen(present, null)
      count = 0
      dirty = !!fade
      return
    }
    if (count >= still) return
    if (!count) {
      if (quality !== 1) setQuality(1)
      draw(-1)
      blend.uniforms.w.value = 1
      blend.uniforms.b.value = live.texture
      fullscreen(blend, base)
    }
    draw(count)
    blend.uniforms.a.value = sum.texture
    blend.uniforms.b.value = live.texture
    blend.uniforms.w.value = 1 / (count + 1)
    fullscreen(blend, spare)
    ;[sum, spare] = [spare, sum]
    count++
    const w = Math.min(1, count / 20)
    present.uniforms.a.value = base.texture
    present.uniforms.b.value = sum.texture
    present.uniforms.w.value = w * w * (3 - 2 * w)
    fullscreen(present, null)
  }

  function resize() {
    width = canvas.clientWidth
    height = canvas.clientHeight
    pixel = Math.min(devicePixelRatio || 1, 2)
    while (width * height * pixel * pixel > 9e6) pixel *= .9
    renderer.setPixelRatio(pixel)
    renderer.setSize(width, height, false)
    fade = null
    for (const t of [base, sum, spare, held]) t.setSize(Math.round(width * pixel), Math.round(height * pixel))
    setQuality(quality)
    camera.aspect = width / height
    present.uniforms.aspect.value = camera.aspect
    dirty = true
  }

  return {
    renderer, scene, camera, controls, canvas, resize, floor,
    get size() { return [width, height] },
    get settled() { return !dirty && count >= still },
    get samples() { return count },
    start() { resize(); addEventListener('resize', resize); requestAnimationFrame(frame) },
    each(f) { listeners.push(f) },
    touch() { dirty = true },
    dissolve,
    /** Plain skin and open shadows, for one shape seen alone. */
    study(on) { shared.relief.value = on ? 0 : 1; dirty = true },
    keyLight(name) { if (shared.key !== KEY_LIGHTS[name]) { shared.key = KEY_LIGHTS[name]; dirty = true } },
    hold(ms) { busyUntil = Math.max(busyUntil, performance.now() + ms) },
    backdrop(x, y) { present.uniforms.focus.value.set(x, y) },
    glow(v) { present.uniforms.glow.value = v; dirty = true },
    get glowing() { return present.uniforms.glow.value },
    ground(y) { floor.position.y = y },
    /** Fit shadow maps to what is on screen. */
    bounds(center, radius) {
      focus.copy(center)
      if (Math.abs(radius - spanSize) < 2) return
      spanSize = radius
      for (const l of [key, dome]) {
        Object.assign(l.shadow.camera, { left: -radius, right: radius, top: radius, bottom: -radius })
        l.shadow.camera.updateProjectionMatrix()
        l.shadow.normalBias = .32 * radius / 190
      }
    },
  }
}
