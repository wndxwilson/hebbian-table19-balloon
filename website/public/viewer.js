import * as T from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'

const $ = selector => document.querySelector(selector)
const canvas = $('canvas')
const status = $('#status')
const scene = new T.Scene()
const camera = new T.PerspectiveCamera(34, 1, .01, 10)
camera.up.set(0, 0, 1)
canvas.addEventListener('webglcontextcreationerror', () => setStatus('WebGL unavailable · Enable hardware acceleration',''))
const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: true })
renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
renderer.shadowMap.enabled = true
renderer.shadowMap.type = T.PCFShadowMap
const render = () => renderer.render(scene, camera)
const orbit = new OrbitControls(camera, canvas)
orbit.minDistance = .15
orbit.maxDistance = 2
orbit.maxPolarAngle = Math.PI / 2
orbit.addEventListener('change', render)
function view(x, y, z) {
  orbit.target.set(.13, 0, .19)
  camera.position.copy(orbit.target).add(new T.Vector3(x,y,z).normalize()
    .multiplyScalar(Math.max(1.04, .89 / camera.aspect)))
  orbit.update()
}
$('#reset').onclick = () => view(.44,-1,.38)
$('#side').onclick = () => view(0,-1,.005)
$('#top').onclick = () => view(0,-.001,1)
new ResizeObserver(() => {
  camera.aspect = canvas.clientWidth / canvas.clientHeight
  camera.updateProjectionMatrix()
  renderer.setSize(canvas.clientWidth, canvas.clientHeight, false)
  $('#reset').click()
  render()
}).observe(canvas)

scene.add(new T.HemisphereLight(0xffffff,0xbac2d0,1.7))
const sun = new T.DirectionalLight(0xfff8ed,2.3)
sun.position.set(.5,-.6,1)
sun.castShadow = true
sun.shadow.mapSize.set(2048,2048)
Object.assign(sun.shadow.camera, {left:-.6,right:.6,top:.6,bottom:-.6,near:.1,far:3})
sun.shadow.normalBias = .0006
scene.add(sun)
const rim = new T.DirectionalLight(0xffffff,1.5)
rim.position.set(-1,1,.6)
scene.add(rim)
const floor = new T.Mesh(new T.PlaneGeometry(5,5), new T.ShadowMaterial({opacity:.17}))
floor.receiveShadow = true
scene.add(floor)
const grid = new T.GridHelper(6,120,0x90989e,0xb0b7bf)
grid.rotation.x = Math.PI / 2
grid.material.transparent = true
grid.material.opacity = .42
scene.add(grid)
scene.fog = new T.Fog(0xf9f9f8,1.2,2.6)

const names = ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper']
const joints = []
const vector = value => value.split(/\s+/).map(Number)
function place(object, element) {
  const origin = element.querySelector('origin')
  if (origin) {
    object.position.fromArray(vector(origin.getAttribute('xyz')))
    object.rotation.set(...vector(origin.getAttribute('rpy')), 'ZYX')
  }
  return object
}

async function loadArm() {
  const xml = await (await fetch('/assets/robot-soft-gripper-camera.urdf')).text()
  const robot = new DOMParser().parseFromString(xml, 'application/xml')
  const links = new Map()
  const loader = new STLLoader()
  const meshes = new Map()
  const pending = []
  for (const link of robot.querySelectorAll('robot > link')) {
    const group = new T.Group()
    links.set(link.getAttribute('name'), group)
    for (const v of link.querySelectorAll('visual')) {
      const file = v.querySelector('mesh')?.getAttribute('filename')
      if (file && !meshes.has(file)) meshes.set(file, loader.loadAsync('/assets/' + file))
      const dark = !file || /sts3215|finger|camera_mount/.test(file)
      const geometry = file ? meshes.get(file) : new T.BoxGeometry(...vector(v.querySelector('box').getAttribute('size')))
      pending.push(Promise.resolve(geometry).then(shape => {
        const part = new T.Mesh(shape,new T.MeshStandardMaterial({color:dark ? 0x30343b : 0xff6018, roughness:.56}))
        part.castShadow = part.receiveShadow = true
        group.add(place(part,v))
      }))
    }
  }
  for (const joint of robot.querySelectorAll('robot > joint')) {
    const link = tag => links.get(joint.querySelector(tag).getAttribute('link'))
    const mount = place(new T.Group(),joint)
    link('parent').add(mount)
    const child = link('child')
    mount.add(child)
    if (joint.getAttribute('type') === 'fixed') continue
    const limit = joint.querySelector('limit')
    joints[names.indexOf(joint.getAttribute('name'))] = {
      child, axis:new T.Vector3(...vector(joint.querySelector('axis').getAttribute('xyz'))),
      min:Number(limit.getAttribute('lower')), max:Number(limit.getAttribute('upper'))
    }
  }
  await Promise.all(pending)
  scene.add(links.get('base_link'))
  return links.get('gripper_frame_link')
}

let simulation = false
let lastLive = false
let span = 1.5
let pose = [0, .0755, -1.275, 1.17, 2.936, .276]
let locked = false
function requestJaw(target) {
  if (!simulation) return
  if (!locked) pose[5] = target
  const percent = value => (100*value).toFixed(1)+'%'
  $('#result').textContent = 'Requested '+percent(target)+' · Actual '+percent(pose[5])+
    (locked ? ' — Locked' : ' — Free')
  draw()
}
function setLock(value) {
  locked = value
  $('#lockJaw').textContent = locked ? 'Unlock' : 'Lock'
  $('#lockJaw').setAttribute('aria-pressed',locked)
  $('#result').textContent = locked ? 'Locked at '+(100*pose[5]).toFixed(1)+'%. Try Close or Open.' :
    'Try Open → Lock → Close. Unlock to move again.'
}
let tool
function draw(tip) {
  joints.forEach(({child,axis,input,output}, i) => {
    const value = pose[i]
    child.quaternion.setFromAxisAngle(axis, i === 5 ? value * span : value)
    if (i !== 5) {
      input.min = Math.min(joints[i].min,value)
      input.max = Math.max(joints[i].max,value)
    }
    input.value = value
    input.style.setProperty('--pct', 100*(input.valueAsNumber-input.min)/(input.max-input.min)+'%')
    output.textContent = i === 5 ? (100*value).toFixed(1)+'%' : T.MathUtils.radToDeg(value).toFixed(1)+'°'
  })
  const xyz = tool.getWorldPosition(new T.Vector3()).toArray()
  if (tip) console.assert(xyz.every((n,i) => Math.abs(n-tip[i]) < .001), 'Model differs from RUA tool pose by over 1 mm')
  $('#xyz').innerHTML = (tip ?? xyz).map((n,i) => '<div><b>'+'XYZ'[i]+'</b>'+(1000*n).toFixed(1)+'</div>').join('')
  render()
}
function setStatus(text,mode) {
  if (status.textContent === text) return
  status.textContent = text
  status.dataset.mode = mode
}
function mode(local) {
  if (local !== simulation) setLock(false)
  simulation = local
  $('#demo').hidden = !local
  $('#wrist').hidden = local
  clearFeed()
  lastLive = false
  $('#sim').setAttribute('aria-pressed',local)
  $('#live').setAttribute('aria-pressed',!local)
  for (const {input} of joints) input.disabled = !local
  $('#source').textContent = local ? 'Local simulation · No robot commands' : 'RUA Cloud · Read only'
  setStatus(local ? 'Simulated' : 'Connecting…', local ? 'sim' : '')
  draw()
}
const feed = $('#feed')
const image = $('#feed img')
function clearFeed() {
  image.hidden = feed.disabled = true
  $('#feedStatus').textContent = 'Connecting…'
  URL.revokeObjectURL(image.src)
  image.removeAttribute('src')
}
feed.onclick = () => document.fullscreenElement ? document.exitFullscreen() : feed.requestFullscreen()
document.addEventListener('visibilitychange', clearFeed)

async function cameraLoop() {
  if (!simulation && !document.hidden) {
    try {
      const response = await fetch('/camera.jpg',{signal:AbortSignal.timeout(2500)})
      if (response.status !== 200) throw new Error('No frame')
      const blob = await response.blob()
      if (!simulation && !document.hidden) {
        const last = image.src
        image.src = URL.createObjectURL(blob)
        URL.revokeObjectURL(last)
        image.hidden = feed.disabled = false
        $('#feedStatus').textContent = 'Live'
      }
    } catch {
      clearFeed()
      $('#feedStatus').textContent = 'Waiting for camera'
    }
  }
  setTimeout(cameraLoop, 220)
}

async function poll() {
  if (!simulation) {
    let data
    try {
      const response = await fetch('/state',{signal:AbortSignal.timeout(2000)})
      if (response.ok) data = await response.json()
    } catch { /* Retry after a local server restart. */ }
    if (!simulation) {
      if (data) {
        setStatus('Live · '+data.mode,'live')
        $('#source').textContent = data.arm+' · Read only'
        span = data.span
        const next = [...data.angles,data.opening]
        if (next.some((angle,i) => angle !== pose[i]) || !lastLive) {
          pose = next
          draw(data.tip)
        }
        lastLive = true
      } else setStatus('Offline · Frozen','')
    }
  }
  setTimeout(poll,150)
}

try {
  tool = await loadArm()
  joints.forEach((joint,i) => {
    const label = document.createElement('label')
    label.textContent = ['Shoulder pan','Shoulder lift','Elbow flex','Wrist flex','Wrist roll','Gripper'][i]
    const input = joint.input = document.createElement('input')
    const output = joint.output = document.createElement('output')
    Object.assign(input,{type:'range',min:i===5?0:joint.min,max:i===5?1:joint.max,step:.001})
    input.oninput = () => {
      if (i === 5) return requestJaw(input.valueAsNumber)
      pose[i] = input.valueAsNumber
      draw()
    }
    label.append(output,input)
    $('#joints').append(label)
  })
  $('#sim').onclick = () => mode(true)
  $('#openJaw').onclick = () => requestJaw(1)
  $('#closeJaw').onclick = () => requestJaw(0)
  $('#lockJaw').onclick = () => setLock(!locked)
  $('#live').onclick = () => mode(false)
  mode(false)
  cameraLoop()
  poll()
} catch (error) {
  setStatus('Model unavailable','')
  console.error(error)
}
