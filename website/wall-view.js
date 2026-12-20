import * as T from 'three'
import { loadArm } from './arm.js'

const feed = document.querySelector('#feed')
const ctx = feed.getContext('2d')
const robot = document.querySelector('#robot')
const button = document.querySelector('#break')
const cameraState = document.querySelector('#camera .state')
const cameraMessage = document.querySelector('#camera .waiting span')
const armState = document.querySelector('#arm .state')
const armMessage = document.querySelector('#arm .waiting')
const timeout = 2000

function label(element, text, mode='') {
  if (element.textContent !== text) element.textContent = text
  if (element.dataset.mode !== mode) element.dataset.mode = mode
}

function current(run, stream) {
  return performance.now() - run[stream] < timeout
}

function finished(state) {
  return state.phase === 'finished' || state.phase === 'error'
}

function showStream(element, stream, run, state) {
  if (state?.offline) return label(element, 'Reconnecting', 'waiting')
  if (!state) return label(element, 'Connecting')
  if (!run) return label(element, 'Standby')
  if (finished(state)) return label(element, 'Ended')
  if (current(run,stream)) return label(element, 'Live', 'live')
  const starting = !run[stream] && (state.phase === 'starting' || performance.now() - run.liveAt < timeout)
  label(element, starting ? 'Starting' : 'Reconnecting', 'waiting')
}

async function readImage(run) {
  const response = await fetch('/api/feed.jpg?run=' + run.id, run.options())
  if (response.status === 204) return
  if (!response.ok) throw Error()
  const id = response.headers.get('X-Frame-Id')
  if (!id || id === run.imageId) return
  const age = Number(response.headers.get('X-Frame-Age-Ms'))
  const received = performance.now()
  const image = await createImageBitmap(await response.blob())
  try {
    if (run.signal.aborted) return
    ctx.drawImage(image, 0, 0, feed.width, feed.height)
    feed.hidden = false
    run.imageId = id
    run.image = received - age
  } finally {
    image.close()
  }
}

async function readPose(run, place) {
  const response = await fetch('/api/poses?run=' + run.id + '&after=' + run.t, run.options())
  if (!response.ok) throw Error()
  const frames = await response.json()
  if (run.signal.aborted) return
  const frame = frames.at(-1)
  if (!frame || frame.t <= run.t || frame.joints.length !== 6 || !frame.joints.every(Number.isFinite)) return
  place(frame.joints)
  robot.hidden = false
  armMessage.hidden = true
  run.t = frame.t
  run.pose = performance.now()
}

// Each stream has one in-flight request. A new run aborts both, including any
// outstanding decodes. Neither repeated file reads nor old poses renew freshness.
function follow(run, stream, read, state, render) {
  async function tick() {
    if (run.signal.aborted) return
    const final = finished(state())
    try {
      await read(run)
    } catch {
      run[stream] = -Infinity
    }
    if (run.signal.aborted) return
    render()
    if (!final) setTimeout(tick, state().phase === 'starting' ? 210 : 85)
  }
  tick()
}

export function startViewer(initialView, poll) {
  let state, run, place, pending, uncertain, confirmed
  const launch = document.querySelector('#launch')
  const message = launch.querySelector('span')
  const starts = launch.querySelectorAll('button')
  launch.onclick = async event => {
    const mode = event.target.value
    if (!mode || launch.hidden) return
    for (const start of starts) start.disabled = true
    message.textContent = 'Starting simulation…'
    try {
      const response = await fetch('/api/start', {
        method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({mode}),
        signal:AbortSignal.timeout(5000)
      })
      if (!response.ok) throw Error()
    } catch {
      message.textContent = 'Start unconfirmed. Check run status.'
    } finally {
      for (const start of starts) start.disabled = false
      poll()
    }
  }
  function render() {
    showStream(cameraState, 'image', run, state)
    showStream(armState, 'pose', run, state)
    if (feed.hidden) label(cameraMessage, state?.offline ? 'Reconnecting' : !run ? 'Waiting for run' :
      finished(state) ? 'No frame available' : cameraState.textContent === 'Starting' ? 'Starting camera…' : 'Reconnecting')
    if (robot.hidden && place) label(armMessage, finished(state) ? 'No pose available' : 'Waiting for pose…')
    const sent = confirmed || state?.break_state === 'confirmed'
    const sending = pending || state?.break_state === 'pending'
    const unknown = uncertain || state?.break_state === 'unknown'
    button.disabled = !run || sent || sending || unknown || state.offline || !state.can_break ||
      state.phase !== 'live' || !current(run,'image') || !current(run,'pose')
    button.classList.toggle('confirmed', !!sent)
    label(button.querySelector('span'), sent ? 'Gripper disabled' : unknown ? 'Unconfirmed' :
      sending ? 'Sending…' : state?.mode === 'control' ? 'Control run' : 'SABOTAGE GRIPPER')
  }
  function connectPose() {
    if (run) follow(run, 'pose', r => readPose(r, place), () => state, render)
    else {
      place.preview()
      robot.hidden = false
      armMessage.hidden = true
    }
  }
  function update(next) {
    launch.hidden = !next || next.offline || !(next.phase === 'idle' || finished(next))
    button.hidden = !launch.hidden
    if (next?.phase !== state?.phase || next?.run_id !== state?.run_id) {
      message.textContent = next?.phase === 'error' ? 'Simulation failed' :
        next?.verdict ? 'Result: ' + next.verdict : 'Choose a simulation'
    }
    state = next
    if (state?.run_id !== run?.id && (state?.run_id || run)) {
      run?.controller.abort()
      pending = uncertain = confirmed = false
      feed.hidden = robot.hidden = true
      ctx.clearRect(0, 0, feed.width, feed.height)
      run = null
      if (state.run_id) {
        const controller = new AbortController()
        const signal = controller.signal
        run = {
          controller, signal, id:state.run_id, t:-1,
          options:() => ({cache:'no-store',signal:AbortSignal.any([signal,AbortSignal.timeout(timeout)])})
        }
        follow(run, 'image', readImage, () => state, render)
      }
      armMessage.hidden = false
      if (place) connectPose()
    }
    if (run && state.phase === 'live') run.liveAt ??= performance.now()
    render()
  }

  button.onclick = async () => {
    render()
    if (button.disabled) return
    const target = run
    pending = true
    render()
    try {
      const response = await fetch('/api/break', {
        method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({run_id:target.id}),
        signal:AbortSignal.timeout(6500)
      })
      const reply = await response.json()
      if (target !== run) return
      confirmed = response.ok && reply.break_state === 'confirmed'
      uncertain = !confirmed && (response.ok || response.status >= 500)
    } catch {
      if (target === run) uncertain = true
    } finally {
      if (target === run) {
        pending = false
        // A rejected command can be a race with another tab. Recheck the
        // server before re-enabling anything. Never retry the command.
        state = {...state, can_break:false}
        render()
        poll()
      }
    }
  }
  window.addEventListener('console-state', event => update(event.detail))
  update(initialView)
  setInterval(render, 150) // Expire stalled streams even while requests are still pending.
  async function load() {
    try {
      place = await createArm()
      connectPose()
    } catch (error) {
      console.error(error)
      label(armMessage, 'Reconnecting')
      setTimeout(load, 2500)
    }
  }
  load()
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

export async function createArm() {
  const scene = new T.Scene()
  const joints = []
  const [layout] = await Promise.all([
    fetch('/api/scene').then(r => r.json()),
    loadArm(scene, joints)
  ])
  const gl = robot.getContext('webgl2', {alpha:true, antialias:true})
  const info = gl?.getExtension('WEBGL_debug_renderer_info')
  const software = info && /swiftshader|llvmpipe|software/i.test(gl.getParameter(info.UNMASKED_RENDERER_WEBGL))
  let renderer
  if (gl) {
    renderer = new T.WebGLRenderer({canvas:robot, context:gl, alpha:true, antialias:true})
    renderer.setPixelRatio(software ? 1 : Math.min(devicePixelRatio, 2))
  } else {
    const {canvasViewer} = await import('./canvas-view.js')
    renderer = canvasViewer(robot)
  }
  if (!gl || software) {
    const reduced = new Map()
    scene.traverse(node => {
      if (!node.isMesh || node.geometry.getAttribute('position').count < 1000) return
      if (!reduced.has(node.geometry)) reduced.set(node.geometry, lightweightGeometry(node.geometry,gl ? 550 : 250))
      node.geometry = reduced.get(node.geometry)
    })
  }

  const key = new T.DirectionalLight(0xfff4df, 2.5)
  key.position.set(.4,-.5,.95)
  const rim = new T.DirectionalLight(0xe0eeff, 2.4)
  rim.position.set(-.5,.65,.5)
  scene.add(key, rim, new T.HemisphereLight(0xf1f6ff, 0xc3c8d0, 1.85))

  const camera = new T.OrthographicCamera(-1,1,1,-1,.01,6)
  camera.up.set(0,0,1)
  camera.position.set(.83,-.95,.705)
  camera.lookAt(.09,.015,.201)
  const draw = () => renderer.render(scene, camera)
  new ResizeObserver(() => {
    const {clientWidth:w,clientHeight:h} = robot
    if (!w || !h) return
    const aspect = w / h
    const half = Math.max(.253, .25/aspect)
    Object.assign(camera, {top:half,bottom:-half,left:-half*aspect,right:half*aspect})
    camera.updateProjectionMatrix()
    renderer.setSize(w,h,false)
    draw()
  }).observe(robot)

  let last
  function place(angles) {
    // Avoid rerendering subpixel servo jitter on software graphics.
    if ((software || !gl) && last && angles.every((v,i) => Math.abs(v-last[i]) < .001)) return
    last = angles
    joints.forEach(({child,axis}, i) => child.quaternion.setFromAxisAngle(axis,angles[i]))
    draw()
  }
  place.preview = () => place(layout.preview.joints)
  return place
}
