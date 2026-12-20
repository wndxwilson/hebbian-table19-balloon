import { $, live, current, record, inputs, pending, rememberAgentViews, stopAstra, streaming } from './cameras.js'

const pageMode = new URLSearchParams(location.search).get('mode')
const recordingPage = ['sequence','arm2'].includes(pageMode)
const tab = crypto.randomUUID()
const panel = document.createElement('div')
panel.id = 'controls'
panel.innerHTML = `
  <div class="bar">
    <div class="actions">
      <label>Task
        <select id="task">
          <option value="pick-and-place">Arm 1 · Pick &amp; place</option>
          <option value="push">Arm 1 · Locked gripper push</option>
          <option value="sequence">Record &amp; replay · Both arms</option>
          <option value="arm2">Arm 2 · Wrist only</option>
          <option value="dual">Two arms · Pick &amp; place</option>
          <option value="custom" disabled>Custom simulation</option>
        </select>
      </label>
      <button id="startRun" disabled>Start</button>
      <button id="playAll" hidden disabled>Run sequence</button>
      <button id="homeArm" hidden disabled>Home</button>
      <button id="setHome" hidden disabled title="Save the current Arm 1 pose until main restarts">Set home</button>
      <button id="checkWrist" hidden disabled>Check wrist · 3°</button>
      <button id="stopRun">Stop</button>
    </div>
    <strong id="phase" role="status">Connecting…</strong>
  </div>
  <p id="event" role="status"></p>
  <p id="controlError" role="alert"></p>
  <section id="recorder" hidden>
    <div class="fields" id="sequenceLibrary">
      <label>Saved sequence <select id="sequenceSlot">
        <option value="1">Sequence 1 · Fail push</option><option value="2">Sequence 2 · Pick and place</option>
        <option value="3">Sequence 3</option><option value="4">Sequence 4</option>
      </select></label>
      <button id="saveSequence" type="button">Save sequence</button>
      <button id="resetSequence" type="button">Reset sequence</button>
      <span id="sequenceStatus"></span>
    </div>
    <div id="recordArms"></div>
    <fieldset id="poseEditor">
      <div class="fields">
        <span id="recordNote">Record either arm or both for this step. Edit angles in degrees.</span>
        <span id="savedCount"></span>
        <strong id="currentStep"></strong>
        <label>Pause before next step (seconds)
          <input id="pauseSeconds" type="number" min="0" max="300" step="0.1" value="0">
        </label>
        <button id="setPause" type="button">Set pause</button>
        <button id="nextStep" type="button">Next step</button>
      </div>
      <div id="limitReport" role="status"></div>
      <div id="poseRows"></div>
    </fieldset>
    <p>Record Arm 1, Arm 2, or both for the current step, then press Next step. Both actions in a step run simultaneously. Hold each arm for playback. Keep both paths clear and the cutoff in reach.</p>
  </section>
  <fieldset id="simulation">
    <p id="dualHint" hidden>Both grippers start closed. The arms lift the cube together over an empty table.</p>
    <div class="fields">
      <label>Working arm<select id="active"><option value="1">Arm 1</option><option value="2">Arm 2</option></select></label>
      <label>Failed motor<select id="fault"><option value="">None · normal pick</option></select></label>
      <label>Failure on<select id="affected"><option value="">Working arm</option><option value="1">Arm 1</option><option value="2">Arm 2</option></select></label>
      <label><input type="checkbox" id="window" checked> MuJoCo window</label>
    </div>
    <details><summary>Scene and starting joints · mm, g, degrees</summary>
      <div id="dimensions"></div><button id="resetScene">Reset to config.toml</button>
    </details>
  </fieldset>
  <div id="physical" hidden>
    <p><strong>Start moves real Arm 1.</strong> <span id="taskHint"></span> Verify camera alignment first. Keep a hand on the power switch.</p>
    <details><summary>Arm 1 setup</summary><p id="target"></p></details>
    <div id="review" hidden>
      <div><p id="reviewHint"></p><button id="moveArm"></button>
        <button id="cancelReview">Cancel</button></div>
    </div>
  </div>`
$('#preflight').before(panel)
document.title = 'Table 19 · Control'
$('h1 span').textContent = 'Control'
$('#analyze').dataset.label = 'Analyze only'
$('#live').textContent = 'Real'
if (pageMode !== 'arm2') $('#notice').textContent = 'Live Astra sends repeated wrist and overhead images to OpenAI. It uses API credits and does not move the arm. Stop or Escape interrupts the run.'
$('#summary').parentElement.style.minWidth = '0'
let state, defaults, lastEvent = 0, busy = false, version = 0, seen
let realTask = recordingPage ? pageMode : 'pick-and-place'
let dual = false
const fields = []
function simulationTask() {
  if (dual) return 'dual'
  if ($('#active').value !== '1') return 'custom'
  if (!$('#fault').value) return 'pick-and-place'
  return $('#fault').value === 'gripper' && $('#affected').value !== '2' ? 'push' : 'custom'
}
function showTask() {
  $('#task option[value="sequence"]').hidden = !live
  $('#task option[value="arm2"]').hidden = !live
  $('#task option[value="dual"]').hidden = live
  $('#task option[value="dual"]').disabled = live
  $('#dualHint').hidden = !dual
  for (const id of ['#active','#fault','#affected']) $(id).parentElement.hidden = dual
  for (const group of document.querySelectorAll('#dimensions .fields'))
    group.hidden = dual !== (group.dataset.section === 'collaboration')
  $('#task option[value="custom"]').hidden = live
  $('#task').value = live ? realTask : simulationTask()
  $('#analyze').dataset.task = realTask
  $('#taskHint').textContent = realTask === 'push'
    ? 'Start with empty, closed jaws. The arm pushes around the wall without moving the jaws.'
    : 'Start with empty jaws. The gripper opens automatically before approaching the cube.'
}
$('#task').onchange = () => {
  const task = $('#task').value
  if (live && ['arm2','sequence'].includes(task)) return location.assign('/cameras?mode=' + task)
  if (recordingPage) return location.assign('/cameras?mode=live')
  if (live) realTask = task
  else if (task !== 'custom') {
    dual = task === 'dual'
    $('#active').value = '1'
    $('#affected').value = '1'
    $('#fault').value = task === 'push' ? 'gripper' : ''
  }
  showTask()
  draw()
}
for (const id of ['#active','#fault','#affected']) $(id).onchange = showTask
async function send(action, body={}) {
  const response = await fetch('/control/' + action, {
    method:'POST', headers:{'Content-Type':'application/json','X-Table19':'control'},
    body:JSON.stringify({tab, ...body}), signal:AbortSignal.timeout(action === 'limits' ? 10000 : 3000)
  })
  const result = await response.json()
  if (!response.ok) throw Error(result.error || 'Request failed')
  return result
}
function reset() {
  $('#active').value = defaults.robot.active_arm
  $('#fault').value = ''
  $('#affected').value = defaults.failure.arm || ''
  showTask()
  for (const [section,key,input] of fields) input.value = defaults[section][key]
}
function settings() {
  const values = structuredClone(defaults)
  if (dual) {
    values.failure.arm = 1
    for (const [section,key,input] of fields) if (section === 'collaboration') values[section][key] = input.valueAsNumber
    return values
  }
  values.robot.active_arm = Number($('#active').value)
  values.failure.arm = Number($('#affected').value) || values.robot.active_arm
  values.failure.motor = $('#fault').value || defaults.failure.motor
  for (const [section,key,input] of fields) if (section !== 'collaboration') values[section][key] = input.valueAsNumber
  return values
}
function setup(info) {
  defaults = info.defaults
  for (const motor of info.motors) $('#fault').add(new Option(motor.replaceAll('_',' '), motor))
  for (const section of ['cube','wall','goal','home_degrees','collaboration']) {
    const group = document.createElement('div')
    group.className = 'fields'
    group.dataset.section = section
    for (const key of Object.keys(defaults[section])) {
      const label = document.createElement('label')
      label.textContent = (section === 'home_degrees' ? 'home' : section) + ' ' + key.replaceAll('_',' ')
      const input = document.createElement('input')
      input.type = 'number'
      input.step = 'any'
      fields.push([section,key,input])
      label.append(input)
      group.append(label)
    }
    $('#dimensions').append(group)
  }
  $('#target').title = info.robotId
  $('#target').textContent = 'Cloud target ' + info.location + ' · ' + info.wrist + ' · Recorded RUA session · ' + defaults.cube.size_mm +
    ' mm cube · Wall ' + [defaults.wall.length_mm, defaults.wall.thickness_mm, defaults.wall.height_mm].join(' × ') +
    ' mm · Near end ' + info.nearMM + ' mm ahead of the rotating base centre, offset ' +
    defaults.wall.y_mm + ' mm left. Long edge points away from the arm.'
  reset()
}
function draw() {
  const mode = state?.mode
  const idle = mode === 'idle'
  const active = mode === 'moving' || mode === 'planning' || mode === 'review' || mode === 'power'
  $('#simulation').hidden = live
  $('#simulation').disabled = !idle || busy
  $('#physical').hidden = !live || recordingPage
  $('#startRun').hidden = recordingPage
  $('#sim').disabled = active
  $('#live').disabled = mode === 'sim'
  const holding = current?.checks?.arm?.detail === 'Holding'
  const feeds = ['cloud','arm','wrist','usb','pair'].every(key => current?.checks?.[key]?.ok)
  const blocked = busy || (pending && !streaming) || inputs || !holding || !feeds || state?.locked || state?.stopping
  $('#analyze').style.display = active ? 'none' : ''
  $('#astra').style.display = active ? 'none' : ''
  if (active && streaming) stopAstra()
  if (recordingPage && active) $('#live').disabled = true
  $('#task').disabled = !defaults || !idle || busy || !!state?.stopping || (live && ((pending && !streaming) || inputs))
  $('#startRun').disabled = !defaults || busy || !idle || !state?.startKey || (live && (blocked || !current?.ready))
  $('#checkWrist').hidden = recordingPage || !live || active || realTask === 'push'
  $('#checkWrist').disabled = !idle || blocked || !state?.startKey
  for (const id of ['#homeArm','#setHome']) {
    $(id).hidden = recordingPage || !live || active
    $(id).disabled = !idle || blocked || !state?.startKey || state?.homeSaved === undefined
  }
  $('#homeArm').title = state?.homeSaved ? 'Review saved dashboard pose' : 'Review the RUA enable pose'
  $('#stopRun').textContent = live || active
    ? state?.stopsBoth ? 'Stop both arms' : state ? 'Stop Arm 1' : 'Request Stop'
    : 'Stop simulation'
  $('#review').hidden = !(live && mode === 'review' && (state.wristCheck || state.homeReview) && state.confirm)
  $('#reviewHint').textContent = state?.homeReview
    ? 'Home moves Arm 1 with unchanged jaws. Clear the tabletop and return path. The saved pose may be low.'
    : 'Check the empty gripper, camera and cable have space to rotate.'
  $('#moveArm').textContent = state?.homeReview ? 'Confirm Home' : 'Confirm & rotate wrist 3°'
  $('#moveArm').disabled = blocked || !state?.confirm
  $('#phase').textContent = state?.stopping ? 'Stopping…' : ({
    sim:'MuJoCo running', power:'Changing torque…', planning:'Checking scene and route…', review:'Review plan · expires in 20 s',
    moving:'Physical motion · stay here', idle:live ? (state?.locked ? 'Arm 1 · start locked' : 'Arm 1 · waiting for operator') : 'Simulation · ready'
  })[mode] || 'Controls offline'
  if (recordingPage) drawRecorder(idle)
  $('#event').textContent = state?.events.at(-1)?.[1] || ''
  panel.classList.toggle('moving', mode === 'moving' || mode === 'planning')
  panel.classList.toggle('real', live)
  if (live) for (const [at,text] of state?.events || []) {
    if (at > lastEvent) { record(text); lastEvent = at }
  }
}
async function command(action, data) {
  const id = ++version
  busy = true
  $('#controlError').textContent = action === 'stop' ? 'Requesting stop…' : ''
  draw()
  try {
    const result = await send(action, data)
    if (version === id) {
      state = result
      $('#controlError').textContent = ''
    }
  } catch (e) {
    if (id === version) $('#controlError').textContent = action === 'stop' && data.physical
      ? 'Stop unconfirmed. If moving, use the power switch.' : e.message
  } finally {
    if (version === id) { busy = false; draw() }
  }
}
async function poll() {
  const id = version
  try {
    const info = await send(defaults ? 'state' : 'settings', {watching:live && !document.hidden, simulation:!live, recorder:pageMode === 'sequence', seen})
    if (!recordingPage && live && info.agentViews && id === version) {
      rememberAgentViews(info.agentViews)
      seen = info.agentViews.at
    }
    if (!defaults) setup(info)
    if (!state) $('#controlError').textContent = ''
    if (id === version && !busy) state = info
  } catch {
    state = null
    $('#controlError').textContent = 'Connection lost. If the arm is moving use the power switch.'
  }
  draw()
  setTimeout(poll, 300)
}
$('#resetScene').onclick = reset
$('#startRun').onclick = event => {
  if (recordingPage) return
  if (!live) return command('sim', {startKey:state.startKey, settings:settings(), dual, failed:!dual && !!$('#fault').value, window:$('#window').checked})
  if (streaming) stopAstra()
  if (event.isTrusted && !document.hidden && state?.startKey && current?.ready && !pending && !inputs &&
      ['pick-and-place','push'].includes(realTask) && $('#task').value === realTask)
    command(realTask, {startKey:state.startKey})
}
for (const [id, action] of [['#checkWrist','wrist'],['#homeArm','home'],['#setHome','set-home']]) {
  $(id).onclick = e => {
    if (!e.isTrusted || !live || document.hidden || !state?.startKey) return
    if (streaming) stopAstra()
    return command(action, {startKey:state.startKey})
  }
}
$('#moveArm').onclick = e => {
  if (e.isTrusted && live && !document.hidden && state?.confirm)
    command(state.homeReview ? 'return-home' : 'roll', {confirm:state.confirm})
}
$('#cancelReview').onclick = () => command('cancel', {confirm:state.confirm})
function stopRun() {
  if (streaming) stopAstra()
  const request = command('stop', {physical:live || ['planning','review','moving'].includes(state?.mode)})
  if (document.fullscreenElement) document.exitFullscreen().catch(() => {})
  return request
}
$('#stopRun').onclick = stopRun
// Keep Stop outside the camera button so a lost frame cannot disable it.
for (const screen of document.querySelectorAll('article .screen')) {
  screen.onclick = () => document.fullscreenElement ? document.exitFullscreen() : screen.closest('article').requestFullscreen()
}
document.addEventListener('fullscreenchange', () => {
  const tile = document.fullscreenElement
  const destination = tile?.matches('article') ? tile : $('#controls .actions')
  destination.append($('#stopRun'))
})
document.addEventListener('keydown', e => { if (e.key === 'Escape' && !e.repeat) stopRun() })
document.addEventListener('visibilitychange', () => {
  if (document.hidden && live && (busy || ['planning','moving'].includes(state?.mode))) stopRun()
})
for (const id of ['#sim','#live']) $(id).addEventListener('click', () => { showTask(); draw() })
const poseLabels = ['Pan','Lift','Elbow','Wrist flex','Roll']
const armNumbers = pageMode === 'arm2' ? [2] : [1,2]
const storageKey = 'table19-sequence-v2'
let steps = [], bindings = {}, loaded = false, awaitingLegacy = false, currentStep = 1
let openStage = 0
let activeSlot = '1'
let diskRequest = 0, draftVersion = 0
try {
  const slot = localStorage.getItem(storageKey + '-active')
  if (['1','2','3','4'].includes(slot)) activeSlot = slot
} catch {}
$('#sequenceSlot').value = activeSlot
function slotKey() { return storageKey + '-slot-' + activeSlot }
const bounds = {}, fetching = new Set(), retryAt = {}
async function readLimits(n, sample) {
  fetching.add(n)
  try {
    const {limits} = await send('limits', {arm:n})
    if (limits.length !== 5 || !limits.every(([lo,hi]) => Number.isFinite(lo) && Number.isFinite(hi) && lo < hi))
      throw Error('Invalid joint limits')
    bounds[n] = {id:sample.id, limits, grip:[0, sample.span*180/Math.PI]}
    if (loaded && clampSteps()) renderSteps()
  } catch {
    retryAt[n] = Date.now()+5000
    record('Arm ' + n + ' · retrying calibrated limits in 5 seconds.')
  } finally {
    fetching.delete(n)
  }
  draw()
}
function clampSteps() {
  const changes = []
  steps.forEach((step, i) => {
    const b = bounds[step.arm]
    if (!b || b.id !== bindings[step.arm]) return
    const move = step.kind === 'move'
    const ranges = move ? b.limits : [b.grip]
    ranges.forEach(([lo, hi], j) => {
      const value = move ? step.joints[j] : step.angle
      if (!Number.isFinite(value) || (value >= lo && value <= hi)) return
      // Round toward the inside of the range so degree conversions cannot overshoot.
      const fixed = value < lo ? Math.ceil(lo*10000)/10000 : Math.floor(hi*10000)/10000
      if (move) step.joints[j] = fixed
      else step.angle = fixed
      changes.push('Step ' + (i+1) + ' · Arm ' + step.arm + ' · ' + (move ? poseLabels[j] : 'Gripper') +
        ' ' + value + '° → ' + fixed + '°')
    })
  })
  if (!changes.length) return false
  saveSteps()
  $('#limitReport').textContent = 'Auto-clamped · ' + changes.join(' | ')
  for (const change of changes) record('Auto-clamped · ' + change)
  return true
}
function sampleFor(n) {
  const s = pageMode === 'arm2' ? current?.sample : state?.samples?.[n]
  if (!armNumbers.includes(n) || !s || !['holding','disabled'].includes(s.mode) ||
      !Number.isFinite(s.sampled) || Math.abs(Date.now()-s.sampled) >= 1000 ||
      s.issue || s.command_active || s.angles?.length !== 5 || !s.angles.every(Number.isFinite) ||
      !Number.isFinite(s.opening) || !(s.span > 0)) return null
  const id = n === 1 ? state?.robotId : s.calibration
  if (!id) return null
  return {...s, id, joints:s.angles.map(x => +(x*180/Math.PI).toFixed(4))}
}
function canPlay(n) {
  const s = sampleFor(n)
  return !!state && s?.mode === 'holding' && bounds[n]?.id === s.id && bindings[n] === s.id && !(n === 1 ? state.locked : state.localLocked)
}
function saveSteps() {
  draftVersion++
  $('#savedCount').textContent = steps.length + ' / 64 steps'
  try {
    localStorage.setItem(slotKey(), JSON.stringify({steps, bindings, currentStep}))
    $('#sequenceStatus').textContent = 'Browser draft · press Save sequence to write the file'
  } catch {
    $('#savedCount').textContent = 'Browser storage unavailable · unsaved'
  }
}
async function loadDiskSlot() {
  const slot = activeSlot, request = ++diskRequest, version = draftVersion
  try {
    const result = await send('sequence-load', {slot:Number(slot)})
    if (request !== diskRequest || slot !== activeSlot || version !== draftVersion) return
    if (result.saved) {
      steps = result.saved.steps
      bindings = result.saved.bindings
      currentStep = steps.length ? result.saved.currentStep : 1
      loaded = true
      clampSteps()
      renderSteps()
      draw()
      $('#sequenceStatus').textContent = 'Loaded ' + result.file
    } else {
      $('#sequenceStatus').textContent = 'No file yet · Save sequence writes ' + result.file
    }
  } catch (error) {
    if (request === diskRequest) $('#sequenceStatus').textContent = 'Could not load sequence file · ' + error.message
  }
}
function loadSteps() {
  awaitingLegacy = false
  let saved
  try {
    saved = JSON.parse(localStorage.getItem(slotKey()))
    if (!saved && activeSlot === '1') saved = JSON.parse(localStorage.getItem(storageKey))
  } catch {}
  if (saved && Array.isArray(saved.steps) && saved.bindings) {
    steps = saved.steps
    bindings = saved.bindings
    currentStep = steps.length ? saved.currentStep || Math.max(1, ...steps.map(s => (s.stage || 0)+1)) : 1
  } else {
    const local = sampleFor(2)
    awaitingLegacy = !local
    let legacy
    try { if (local && activeSlot === '1') legacy = JSON.parse(localStorage.getItem('arm2-poses-' + local.id)) } catch {}
    if (Array.isArray(legacy?.poses) && legacy.poses.length) {
      steps = legacy.poses.map((p,i) => ({arm:2,kind:'move',joints:p.slice(0,5),stage:i+1}))
      currentStep = steps.length+1
      bindings[2] = local.id
      $('#recordNote').textContent = 'Imported Arm 2 joint poses. Add Open and Close separately. Original jaw readings are backed up.'
      saveSteps()
    }
  }
  loaded = true
  if (steps.some(s => !s.stage)) {
    steps.forEach((s,i) => { s.stage = i+1; delete s.together })
    currentStep = steps.length+1
    saveSteps()
  }
  clampSteps()
  renderSteps()
  $('#sequenceStatus').textContent = 'Sequence ' + activeSlot + (steps.length ? ' · ' + steps.length + ' actions' : ' · empty')
  loadDiskSlot()
}
function renderSteps() {
  const rows = $('#poseRows')
  rows.replaceChildren()
  const moved = new Set()
  let shownStage = 0
  let stageGrid
  steps.forEach((step, i) => {
    if (step.stage !== shownStage) {
      shownStage = step.stage
      const stageBlock = document.createElement('details')
      stageBlock.className = 'stageBlock'
      stageBlock.dataset.stage = shownStage
      stageBlock.open = openStage === shownStage
      const header = document.createElement('summary')
      header.className = 'stageTitle'
      header.draggable = true
      header.title = 'Drag to reorder this whole step'
      header.ondragstart = e => {
        if (state?.mode !== 'idle' || busy) { e.preventDefault(); return }
        e.dataTransfer.setData('text/plain', String(step.stage))
        e.dataTransfer.effectAllowed = 'move'
      }
      stageBlock.ondragover = e => {
        if (state?.mode !== 'idle' || busy) return
        e.preventDefault()
        e.dataTransfer.dropEffect = 'move'
        stageBlock.classList.add('dropTarget')
      }
      stageBlock.ondragleave = e => {
        if (!stageBlock.contains(e.relatedTarget)) stageBlock.classList.remove('dropTarget')
      }
      stageBlock.ondrop = e => {
        e.preventDefault()
        stageBlock.classList.remove('dropTarget')
        const from = Number(e.dataTransfer.getData('text/plain'))
        if (Number.isInteger(from)) moveStage(from, Number(stageBlock.dataset.stage))
      }
      const pause = Math.max(0, ...steps.filter(s => s.stage === shownStage).map(s => s.pauseAfter || 0))
      header.textContent = 'Step ' + shownStage
      stageBlock.append(header)
      const visual = document.createElement('div')
      visual.className = 'poseVisual'
      stageBlock.append(visual)
      if (pause) {
        const note = document.createElement('p')
        note.textContent = 'Wait ' + pause + ' seconds before the next step'
        stageBlock.append(note)
      }
      stageGrid = document.createElement('div')
      stageGrid.className = 'stageActions'
      stageBlock.append(stageGrid)
      rows.append(stageBlock)
      stageBlock.ontoggle = () => {
        if (!stageBlock.open) {
          if (openStage === Number(stageBlock.dataset.stage)) openStage = 0
          return
        }
        openStage = Number(stageBlock.dataset.stage)
        for (const other of rows.querySelectorAll('.stageBlock'))
          if (other !== stageBlock) other.open = false
        showPose(openStage, visual)
      }
    }
    const row = document.createElement('div')
    row.className = 'poseRow arm' + step.arm
    const move = step.kind === 'move'
    const title = document.createElement('strong')
    const action = move ? moved.has(step.arm) ? 'Move' : 'Initial pose' : step.kind === 'open' ? 'Open' : 'Close'
    if (move) moved.add(step.arm)
    title.textContent = 'Step ' + step.stage + ' · Arm ' + step.arm + ' · ' + action
    row.append(title)
    const labels = move ? poseLabels : ['Gripper']
    labels.forEach((name,j) => {
      const label = document.createElement('label')
      label.textContent = name + ' °'
      const field = document.createElement('input')
      field.type = 'number'
      field.step = 'any'
      field.required = true
      field.min = move ? -360 : 0
      field.max = 360
      field.value = (move ? step.joints[j] : step.angle) ?? ''
      field.oninput = () => {
        const value = Number.isFinite(field.valueAsNumber) ? field.valueAsNumber : null
        if (move) step.joints[j] = value
        else step.angle = value
        saveSteps()
      }
      field.onchange = () => {
        if (clampSteps()) field.value = move ? step.joints[j] : step.angle
      }
      label.append(field)
      row.append(label)
    })
    function button(text, click) {
      const b = document.createElement('button')
      b.textContent = text
      b.onclick = click
      row.append(b)
      return b
    }
    const go = button(move ? 'Move here' : 'Run step', e => play(e, [{...step, together:false}]))
    go.className = 'goPose'
    go.dataset.arm = step.arm
    button('Remove', () => { steps.splice(i, 1); edited() })
    stageGrid.append(row)
  })
  $('#savedCount').textContent = steps.length + ' / 64 steps'
  $('#currentStep').textContent = 'Recording step ' + currentStep
  $('#pauseSeconds').value = Math.max(0, ...steps.filter(s => s.stage === currentStep).map(s => s.pauseAfter || 0))
}
function drawArm(points, label) {
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg')
  svg.setAttribute('viewBox', '0 0 320 220')
  svg.setAttribute('role', 'img')
  svg.setAttribute('aria-label', label + ' recorded arm pose')
  const projected = points.map(([x,y,z]) => [x-y*.65, z+(x+y)*.24])
  const xs=projected.map(p=>p[0]), ys=projected.map(p=>p[1])
  const minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys)
  const scale=Math.min(255/Math.max(.1,maxX-minX),155/Math.max(.1,maxY-minY))
  const coords=projected.map(([x,y])=>[160+(x-(minX+maxX)/2)*scale,110-(y-(minY+maxY)/2)*scale])
  const create=(name,attrs)=>{
    const item=document.createElementNS('http://www.w3.org/2000/svg',name)
    for(const [key,value] of Object.entries(attrs))item.setAttribute(key,String(value))
    svg.append(item)
  }
  create('line',{x1:20,y1:192,x2:300,y2:192,stroke:'#a0adb5','stroke-width':3})
  for(let i=1;i<coords.length;i++) {
    const [x1,y1]=coords[i-1],[x2,y2]=coords[i]
    create('line',{x1,y1,x2,y2,stroke:'#e95420','stroke-width':i===coords.length-1?10:15,'stroke-linecap':'round'})
  }
  for(const [x,y] of coords)create('circle',{cx:x,cy:y,r:5,fill:'#253544'})
  return svg
}
async function showPose(stage, visual) {
  const poses={}
  for(const step of steps) {
    if(step.stage>stage)break
    if(step.kind==='move')poses[step.arm]=step.joints
  }
  visual.replaceChildren()
  if(!Object.keys(poses).length){visual.textContent='No recorded arm pose yet';return}
  visual.textContent='Drawing recorded arm poses…'
  try {
    const result=await send('preview',{poses})
    if(openStage!==stage || !visual.isConnected)return
    visual.replaceChildren()
    for(const n of armNumbers)if(result.points[n]){
      const card=document.createElement('div')
      const title=document.createElement('strong')
      title.textContent='Arm '+n
      card.append(title,drawArm(result.points[n],'Arm '+n))
      visual.append(card)
    }
  }catch{
    visual.textContent='Preview unavailable. Recorded steps are still saved.'
  }
}
function moveStage(from, to) {
  if (from === to || state?.mode !== 'idle' || busy) return
  const order = [...new Set(steps.map(step => step.stage))]
  const start = order.indexOf(from), end = order.indexOf(to)
  if (start < 0 || end < 0) return
  order.splice(start, 1)
  order.splice(end, 0, from)
  const oldCurrent = currentStep
  const next = order.flatMap((stage, i) => steps.filter(step => step.stage === stage)
    .sort((a,b) => a.arm-b.arm).map(step => ({...step, stage:i+1})))
  steps = next
  openStage = order.includes(openStage) ? order.indexOf(openStage)+1 : 0
  currentStep = order.includes(oldCurrent) ? order.indexOf(oldCurrent)+1 : order.length+1
  edited()
}
function edited() {
  if (!clampSteps()) saveSteps()
  renderSteps()
  draw()
}
function appendStep(n, kind) {
  const s = sampleFor(n)
  if (!s || !loaded || steps.length >= 64 || state?.mode !== 'idle' || busy) return
  if (steps.some(step => step.arm === n) && bindings[n] !== s.id) {
    $('#controlError').textContent = 'Arm ' + n + ' changed. Remove its old steps before recording new ones.'
    return
  }
  bindings[n] = s.id
  const existing = steps.findIndex(step => step.stage === currentStep && step.arm === n)
  if (existing >= 0) {
    $('#controlError').textContent = 'Step ' + currentStep + ' already has Arm ' + n + '. Remove that action first.'
    return
  }
  const entry = kind === 'move' ? {arm:n, kind, joints:s.joints, stage:currentStep}
    : {arm:n, kind, angle:kind === 'open' ? state.openDegrees : state.closeDegrees, stage:currentStep}
  const next = steps.findIndex(step => step.stage > currentStep)
  steps.splice(next < 0 ? steps.length : next, 0, entry)
  edited()
  $('#poseRows').scrollTop = $('#poseRows').scrollHeight
  record('Step ' + currentStep + ' · Arm ' + n + ' · ' + kind + ' saved.')
}
function play(e, selection) {
  if (!e.isTrusted || document.hidden || !state?.startKey || !selection.length ||
      state.mode !== 'idle' || busy || inputs || !selection.every(step => canPlay(step.arm))) return
  if (clampSteps()) renderSteps()
  for (const step of selection) {
    if (step.kind === 'move' ? step.joints.length !== 5 || !step.joints.every(Number.isFinite)
      : !Number.isFinite(step.angle) || step.angle < 0 || step.angle > sampleFor(step.arm).span*180/Math.PI) {
      $('#controlError').textContent = 'Fill in each angle and check the gripper range.'
      return
    }
  }
  if (streaming) stopAstra()
  return command('sequence', {steps:selection, calibrations:bindings, startKey:state.startKey})
}
function drawRecorder(idle) {
  if ((!loaded && state && (sampleFor(2) || sampleFor(1))) ||
      (awaitingLegacy && !steps.length && sampleFor(2))) loadSteps()
  const blocked = !idle || busy || state?.stopping || !state?.startKey || inputs || pending && !streaming
  $('#sequenceSlot').disabled = !idle || busy
  $('#saveSequence').disabled = !idle || busy
  $('#resetSequence').disabled = !idle || busy
  $('#nextStep').disabled = blocked || !steps.some(step => step.stage === currentStep) || currentStep >= 64
  $('#setPause').disabled = blocked || !steps.some(step => step.stage === currentStep)
  $('#pauseSeconds').disabled = blocked || !steps.some(step => step.stage === currentStep)
  $('#poseEditor').disabled = blocked || !loaded
  for (const n of armNumbers) {
    const s = sampleFor(n)
    if (s && idle && bounds[n]?.id !== s.id && !fetching.has(n) && Date.now() >= (retryAt[n] || 0))
      readLimits(n, s)
    const free = s?.mode === 'disabled'
    const locked = n === 1 ? state?.locked : state?.localLocked
    $('#power'+n).disabled = blocked || !s || locked
    $('#power'+n).textContent = free ? 'Hold for playback' : 'Record mode · torque off'
    $('#sample'+n).textContent = locked ? 'Inspect arm · locked' : !s ? 'Waiting for feedback'
      : (free ? 'Torque off' : 'Holding') + ' · ' + s.joints.map(v => v.toFixed(1)+'°').join(' / ') +
        ' · Grip ' + (s.opening*s.span*180/Math.PI).toFixed(1) + '°'
    $('#open'+n).textContent = '+ Open ' + (state?.openDegrees ?? '') + '°'
    $('#close'+n).textContent = '+ Close ' + (state?.closeDegrees ?? '') + '°'
    for (const kind of ['move','open','close'])
      $('#'+kind+n).disabled = blocked || !s || steps.length >= 64 ||
        steps.some(step => step.stage === currentStep && step.arm === n)
  }
  const ready = steps.length && steps.every(step => canPlay(step.arm))
  $('#playAll').disabled = blocked || !ready
  for (const b of document.querySelectorAll('.goPose'))
    b.disabled = blocked || !canPlay(Number(b.dataset.arm))
  if (idle) $('#phase').textContent = !steps.length ? 'Record an initial pose' : ready ? 'Ready for playback'
    : steps.some(step => !sampleFor(step.arm)) ? 'Waiting for recorded arms'
    : steps.some(step => sampleFor(step.arm).id !== bindings[step.arm]) ? 'Recorded arm configuration changed'
    : steps.some(step => bounds[step.arm]?.id !== bindings[step.arm]) ? 'Reading calibrated limits…'
    : 'Hold each recorded arm for playback'
}
if (recordingPage) {
  $('#recorder').hidden = $('#playAll').hidden = false
  $('#sequenceSlot').onchange = () => {
    if (busy || state?.mode !== 'idle') return
    activeSlot = $('#sequenceSlot').value
    try { localStorage.setItem(storageKey + '-active', activeSlot) } catch {}
    steps = []; bindings = {}; currentStep = 1; loaded = false
    loadSteps()
    draw()
  }
  $('#saveSequence').onclick = async () => {
    if (busy || state?.mode !== 'idle') return
    if (clampSteps()) renderSteps()
    const slot = activeSlot
    const saved = {steps, bindings, currentStep}
    try {
      const result = await send('sequence-save', {slot:Number(slot), saved})
      if (slot !== activeSlot) return
      saveSteps()
      $('#sequenceStatus').textContent = 'Saved ' + result.file
      record('Sequence ' + slot + ' saved to ' + result.file)
    } catch (error) {
      $('#sequenceStatus').textContent = 'Save failed · ' + error.message
    }
  }
  $('#setPause').onclick = () => {
    if (busy || state?.mode !== 'idle') return
    const seconds = $('#pauseSeconds').valueAsNumber
    const row = steps.find(step => step.stage === currentStep)
    if (!row || !Number.isFinite(seconds) || seconds < 0 || seconds > 300) {
      $('#controlError').textContent = 'Enter 0 to 300 seconds.'
      return
    }
    for (const step of steps) if (step.stage === currentStep) delete step.pauseAfter
    if (seconds) row.pauseAfter = seconds
    edited()
    record('Step ' + currentStep + ' · pause ' + seconds + ' seconds before the next step.')
  }
  $('#resetSequence').onclick = async () => {
    if (busy || state?.mode !== 'idle') return
    const slot = activeSlot
    try { await send('sequence-reset', {slot:Number(slot)}) }
    catch (error) { $('#sequenceStatus').textContent = 'Reset failed · ' + error.message; return }
    if (slot !== activeSlot) return
    steps = []; bindings = {}; currentStep = 1; awaitingLegacy = false
    saveSteps(); renderSteps(); draw()
    $('#sequenceStatus').textContent = 'Sequence ' + slot + ' file removed · recording Step 1'
    record('Sequence ' + slot + ' reset.')
  }
  for (const n of armNumbers) {
    const bar = document.createElement('div')
    bar.className = 'fields'
    bar.innerHTML = '<strong>Arm '+n+'</strong><button id="power'+n+'" disabled></button>' +
      '<button id="move'+n+'" class="capture" disabled>Record Arm '+n+'</button>' +
      '<button id="open'+n+'" disabled></button><button id="close'+n+'" disabled></button>' +
      '<span id="sample'+n+'"></span>'
    $('#recordArms').append(bar)
    for (const kind of ['move','open','close']) $('#'+kind+n).onclick = () => appendStep(n,kind)
    $('#power'+n).onclick = e => {
      const s = sampleFor(n)
      if (!e.isTrusted || document.hidden || !state?.startKey || !s || busy || state.mode !== 'idle') return
      const release = s.mode === 'holding'
      if (!window.confirm(release
        ? 'Support Arm '+n+' with empty jaws. Release its torque in place now?'
        : 'Keep Arm '+n+' still and fingers clear. Enable torque to hold this pose?')) return
      if (streaming) stopAstra()
      return command('power', {arm:n, release, supported:true, calibration:s.id, startKey:state.startKey})
    }
  }
  $('#playAll').onclick = e => play(e, steps)
  $('#nextStep').onclick = () => {
    if (!loaded || busy || state?.mode !== 'idle' || currentStep >= 64 ||
        !steps.some(step => step.stage === currentStep)) return
    currentStep++
    saveSteps()
    renderSteps()
  }
  window.addEventListener('storage', e => {
    if (e.key === slotKey() && !busy) loaded = false
  })
}

showTask()
draw()
poll()
