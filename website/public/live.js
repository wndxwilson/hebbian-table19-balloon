const $ = selector => document.querySelector(selector)
const feed = $('#feed'), robot = $('#robot')
let place, lastFrame = '', armUntil = 0, wristUntil = 0, current, timer, reading = false
function text(selector, value) {
  const element = $(selector)
  if (element.textContent !== value) element.textContent = value
}
function label(selector, value, mode='') {
  text(selector, value)
  if ($(selector).dataset.mode !== mode) $(selector).dataset.mode = mode
}
function render() {
  const now = performance.now()
  const arm = armUntil > now && current?.arm
  const wrist = wristUntil > now && current?.wrist
  const login = current?.status === 'auth'
  const ready = !!(arm && wrist)
  if (!wrist) {
    if (!feed.hidden) feed.getContext('2d').clearRect(0,0,feed.width,feed.height)
    feed.hidden = true
    lastFrame = ''
    text('#message',login?'Sign in to RUA Cloud':current?.missing?'Wrist camera unavailable':'Waiting for camera')
    text('#detail',login?'The feed will appear here after sign-in.':current?.missing?'Check the configured camera name.':'Waiting for a fresh frame.')
  }
  label('#camera .state',wrist?'Live':login?'Sign-in required':'Waiting',wrist?'live':'waiting')
  text('#frame',wrist?'Frame · '+new Date(wrist.at*1000).toLocaleTimeString():'No frame')
  if (place) {
    if (arm) place([...arm.angles,arm.opening * arm.span])
    else if (robot.classList.contains('measured')) place.preview()
    robot.classList.toggle('measured',!!arm)
    robot.setAttribute('aria-label',arm?'SO-101 measured joint positions':'SO-101 reference model')
    label('#arm .state',arm?'Live':'Reference model',arm?'live':'')
  }
  text('#mode',arm?arm.arm+' · '+arm.mode:'Awaiting joint feedback')
  text('#grip',arm?'Gripper '+(arm.opening*100).toFixed(0)+'% open':'Gripper  —')
  $('#notice').dataset.ready = String(ready)
  text('#notice span',login?'Run pixi run rua auth login on this computer. The monitor reconnects automatically.':
    ready?'Receiving joint readings and wrist images from RUA Cloud.':
    current?.missing?'The configured wrist camera is absent from the robot’s active feeds.':
    current?.status==='unavailable'?'RUA Cloud unavailable. Retrying…':
    arm?'Joint readings are live. Waiting for wrist images.':
    wrist?'Wrist camera is live. Waiting for joint readings.':
    'Waiting for RUA Cloud. The reference model does not show the physical pose.')
}
async function poll() {
  clearTimeout(timer)
  if (reading || document.hidden) return
  reading = true
  const start = performance.now()
  try {
    const r = await fetch('/live/sample',{cache:'no-store',headers:{'X-Table19':'live','X-Wrist-Frame':lastFrame},signal:AbortSignal.timeout(2600)})
    if (!r.ok) throw Error()
    const data = await r.json()
    text('#host',data.robot)
    text('#name',data.camera)
    if (data.wrist?.image) {
      const img = new Image()
      img.src = data.wrist.image
      await img.decode()
      if (feed.width!==img.width || feed.height!==img.height) {
        feed.width = img.width
        feed.height = img.height
      }
      feed.getContext('2d').drawImage(img,0,0)
      lastFrame = String(Math.round(data.wrist.at*1000))
    }
    if (document.hidden) return
    current = data
    wristUntil = data.wrist && lastFrame && lastFrame===String(Math.round(data.wrist.at*1000)) ?
      start+2000-Math.abs((data.time-data.wrist.at)*1000) : 0
    feed.hidden = wristUntil <= performance.now()
    armUntil = data.arm ? start+2000-Math.abs(data.time*1000-data.arm.sampled) : 0
  } catch {
    current = {status:'unavailable'}
    armUntil = wristUntil = 0
  } finally {
    reading = false
    render()
    timer = setTimeout(poll,current?.status==='auth'?2200:180)
  }
}
setInterval(render,300)
document.addEventListener('visibilitychange',()=>{
  if (document.hidden) {
    armUntil = wristUntil = 0
    render()
  } else poll()
})
poll()
import('/wall-view.js').then(m=>m.createArm()).then(model=>{
  place=model
  place.preview()
  $('#arm .waiting').hidden=true
  render()
}).catch(()=>{
  label('#arm .state','Unavailable','waiting')
  text('#arm .waiting','Unable to load the 3D model')
})
