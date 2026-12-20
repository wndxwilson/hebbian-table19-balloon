import * as T from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { loadArm } from './arm.js'

const stage = document.querySelector('#stage')
const canvas = stage.querySelector('canvas')
const message = stage.querySelector('#load-text')
const indicator = stage.querySelector('#feed')

function feed(text, state='') {
  if (indicator.textContent !== text) indicator.textContent = text
  indicator.className = 'chip ' + state
}

function makeScene(layout) {
  const scene = new T.Scene()
  const sun = new T.DirectionalLight(0xfff4e6, 2.45)
  sun.position.set(.45, -.29, 1)
  sun.castShadow = true
  sun.shadow.mapSize.set(1024, 1024)
  Object.assign(sun.shadow.camera, {left:-.47,right:.47,top:.47,bottom:-.47,near:.2,far:2})
  sun.shadow.normalBias = .0005
  sun.shadow.bias = -.00018
  const rim = new T.DirectionalLight(0xe5eeff, 2)
  rim.position.set(-.5,.8,.42)
  scene.add(sun, rim, new T.HemisphereLight(0xe5edff, 0xc8c1b8, 1.65))

  const floor = new T.Mesh(new T.PlaneGeometry(6,6), new T.ShadowMaterial({opacity:.48,depthWrite:false}))
  floor.receiveShadow = true
  scene.add(floor)
  const grid = new T.Mesh(new T.PlaneGeometry(2,2), new T.ShaderMaterial({
    transparent:true, depthWrite:false,
    vertexShader:`
      varying vec2 point;
      void main() {
        point = position.xy;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.);
      }`,
    fragmentShader:`
      varying vec2 point;
      void main() {
        vec2 grid = point * 20.;
        vec2 dist = abs(fract(grid-.5)-.5) / fwidth(grid);
        float line = 1. - smoothstep(.0,1.,min(dist.x,dist.y));
        float fade = 1. - smoothstep(.19,.71,length(point-vec2(.10,0.)));
        gl_FragColor = vec4(.61,.66,.76,.18*line*fade);
      }`
  }))
  scene.add(grid)

  function solid(size, color) {
    const mesh = new T.Mesh(new T.BoxGeometry(...size), new T.MeshStandardMaterial({color,roughness:.58}))
    mesh.castShadow = mesh.receiveShadow = true
    scene.add(mesh)
    return mesh
  }
  const wall = solid(layout.wall, 0x272b33)
  wall.position.set(layout.wallX, 0, layout.wall[2]/2)
  wall.add(new T.LineSegments(new T.EdgesGeometry(wall.geometry), new T.LineBasicMaterial({color:0x777d88})))
  const block = solid(Array(3).fill(layout.size), 0xee252a)
  block.material.emissive.setHex(0x620506)
  const s = layout.goalSize, g = s / 2
  const target = new T.Mesh(new T.PlaneGeometry(s,s),
    new T.MeshBasicMaterial({color:0x2bec89,transparent:true,opacity:.24}))
  target.position.set(...layout.goal, .0002)
  scene.add(target)
  for (const i of [-1,1]) {
    for (const vertical of [true,false]) {
      const line = new T.Mesh(new T.BoxGeometry(s+.004,.004,.0012),
        new T.MeshBasicMaterial({color:0x49ef95}))
      line.rotation.z = vertical ? Math.PI/2 : 0
      line.position.set(vertical ? i*g : 0, vertical ? 0 : i*g, .0001)
      target.add(line)
    }
  }
  return {scene, block}
}

function setCamera(camera, draw, renderer) {
  const orbit = new OrbitControls(camera, canvas)
  orbit.minDistance = .12
  orbit.maxDistance = 1.65
  orbit.maxPolarAngle = Math.PI/2 - .025
  orbit.enablePan = false
  const angles = stage.querySelectorAll('[data-angle]')
  let preset = 'overview'
  function position(name) {
    preset = name
    const top = name === 'top', close = name === 'close'
    orbit.target.set(top || close ? .16 : .116, 0, top ? .05 : close ? .062 : .125)
    const direction = top ? [-.001,0,1] : close ? [1,-.18,.8] : [1,-.75,.82]
    const distance = top ? .82 : close ? .485 : .9
    camera.position.set(...direction).normalize()
      .multiplyScalar(distance * Math.max(1, .94/camera.aspect)).add(orbit.target)
    orbit.update()
    angles.forEach(b => b.setAttribute('aria-pressed', b.dataset.angle === name))
  }
  orbit.addEventListener('change', draw)
  orbit.addEventListener('start', () => {
    preset = null
    angles.forEach(b => b.setAttribute('aria-pressed', false))
  })
  angles.forEach(b => b.onclick = () => position(b.dataset.angle))
  const expand = stage.querySelector('#expand')
  expand.onclick = () => {
    const expanded = stage.classList.toggle('expanded')
    expand.title = expanded ? 'Collapse viewer' : 'Expand viewer'
    expand.setAttribute('aria-label', expand.title)
    expand.querySelector('path').setAttribute('d', expanded ?
      'M4 9h5V4m11 5h-5V4M9 20v-5H4m11 5v-5h5' : 'M9 4H4v5m11-5h5v5M4 15v5h5m11-5v5h-5')
  }
  window.addEventListener('keydown', event => {
    if (event.key === 'Escape' && stage.classList.contains('expanded')) expand.click()
  })
  new ResizeObserver(() => {
    camera.aspect = canvas.clientWidth / canvas.clientHeight
    camera.updateProjectionMatrix()
    renderer.setSize(canvas.clientWidth,canvas.clientHeight,false)
    if (preset) position(preset)
    draw()
  }).observe(canvas)
}

// Keep a small buffer of actual simulation samples so camera motion and pose
// updates stay smooth between requests. Never extrapolate past the last sample.
function follow(preview, place) {
  let run, phase, timer, frame, lastUpdate, clock
  let samples = []
  function animate(now) {
    const t = (now - clock)/1000
    while (samples.length > 1 && samples[1].t <= t) samples.shift()
    const [a,b] = samples
    if (b) {
      place(a, b, Math.max(0, (t-a.t)/(b.t-a.t)))
      frame = requestAnimationFrame(animate)
    } else {
      place(a)
      frame = null
    }
  }
  async function poll(id) {
    const done = ['finished','error'].includes(phase)
    const after = samples.at(-1)?.t ?? -1
    const start = performance.now()
    try {
      const response = await fetch('/api/poses?run=' + encodeURIComponent(id) + '&after=' + after,
        {cache:'no-store',signal:AbortSignal.timeout(2500)})
      if (!response.ok) throw Error()
      const batch = await response.json()
      if (run !== id) return
      if (batch.length) {
        lastUpdate = performance.now()
        samples.push(...batch)
        const end = samples.at(-1).t
        const offset = lastUpdate - end*1000
        // Re-sync on page load, tab resume, or a long stall.
        if (clock == null || Math.abs(clock-offset) > 300 || clock < offset) clock = offset + 125
        if (!frame) frame = requestAnimationFrame(animate)
      }
      if (done) {
        feed(samples.length ? 'Final pose' : 'No data')
        return
      }
      if (lastUpdate && performance.now()-lastUpdate < 1500) feed('Live','live')
      else if (phase === 'starting') feed('Starting','working')
      else feed('Waiting','working')
    } catch {
      if (run !== id) return
      feed('Reconnecting','working')
    }
    timer = setTimeout(() => poll(id), phase === 'starting' ? 240 : Math.max(10, 88-(performance.now()-start)))
  }
  return state => {
    phase = state?.phase
    const id = state?.run_id ?? null
    if (id === run) return
    run = id
    clearTimeout(timer)
    cancelAnimationFrame(frame)
    samples = []
    frame = clock = lastUpdate = null
    place(preview)
    if (id) {
      feed('Starting','working')
      poll(id)
    } else feed('Ready')
  }
}

// Software WebGL can be slow with the small manufacturing details in the STL
// meshes. Cluster nearby vertices for display only, keeping all joint origins.
function lightweightGeometry(geometry, density) {
  const positions = geometry.getAttribute('position')
  const groups = new Map(), points = [], ids = []
  for (let i=0; i<positions.count; i++) {
    const x = positions.getX(i), y = positions.getY(i), z = positions.getZ(i)
    const key = Math.round(x*density)*1000000 + Math.round(y*density)*1000 + Math.round(z*density)
    if (!groups.has(key)) {
      groups.set(key,points.length)
      points.push([0,0,0,0])
    }
    const j = groups.get(key), p = points[j]
    p[0] += x
    p[1] += y
    p[2] += z
    p[3]++
    ids.push(j)
  }
  const triangles = []
  for (let i=0; i<ids.length; i+=3) {
    const a = ids[i], b = ids[i+1], c = ids[i+2]
    if (a !== b && a !== c && b !== c) triangles.push(a,b,c)
  }
  const shape = new T.BufferGeometry()
  shape.setAttribute('position', new T.Float32BufferAttribute(points.flatMap(([x,y,z,n])=>[x/n,y/n,z/n]),3))
  shape.setIndex(triangles)
  shape.computeVertexNormals()
  return shape
}

export async function startViewer(state) {
  const gl = canvas.getContext('webgl2', {alpha:true,antialias:true})
  const info = gl?.getExtension('WEBGL_debug_renderer_info')
  const software = info && /swiftshader|llvmpipe|software/i.test(gl.getParameter(info.UNMASKED_RENDERER_WEBGL))
  let renderer
  if (gl) {
    renderer = new T.WebGLRenderer({canvas,context:gl,alpha:true,antialias:true})
    renderer.setPixelRatio(software ? 1 : Math.min(devicePixelRatio, 2))
    renderer.shadowMap.enabled = true
    renderer.shadowMap.type = software ? T.BasicShadowMap : T.PCFShadowMap
  } else {
    const {canvasViewer} = await import('./canvas-view.js')
    renderer = canvasViewer(canvas)
  }
  const layout = await (await fetch('/api/scene')).json()
  const {scene,block} = makeScene(layout)
  const camera = new T.PerspectiveCamera(34,1,.01,8)
  camera.up.set(0,0,1)
  const joints = []
  await loadArm(scene,joints,0xffbd1e)
  if (!gl || software) {
    const reduced = new Map()
    scene.traverse(node => {
      if (!node.isMesh || node.geometry.getAttribute('position').count < 1000) return
      if (!reduced.has(node.geometry)) reduced.set(node.geometry,lightweightGeometry(node.geometry,gl ? 550 : 250))
      node.geometry = reduced.get(node.geometry)
    })
  }
  let pending
  function draw() {
    if (!pending) pending = requestAnimationFrame(() => {
      pending = null
      renderer.render(scene, camera)
    })
  }
  const pos = new T.Vector3(), rot = new T.Quaternion()
  const quaternion = (q,[w,x,y,z]) => q.set(x,y,z,w).normalize()
  function place(a, b=a, f=0) {
    joints.forEach(({child,axis}, i) => {
      child.quaternion.setFromAxisAngle(axis, T.MathUtils.lerp(a.joints[i],b.joints[i],f))
    })
    block.position.fromArray(a.position).lerp(pos.fromArray(b.position),f)
    quaternion(block.quaternion,a.quat).slerp(quaternion(rot,b.quat),f)
    draw()
  }
  setCamera(camera,draw,renderer)
  const update = follow(layout.preview, place)
  window.addEventListener('console-state', event => update(event.detail))
  update(state)
  message.hidden = true
}
