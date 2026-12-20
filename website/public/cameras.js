const $ = selector => document.querySelector(selector)
const query = new URLSearchParams(location.search)
const port = Number(query.get('port')) || 8792
const labels = {arm1:'Arm 1 · Wrist', arm2:'Arm 2 · Wrist', overhead:'Overhead'}
const tiles = {}
const wristOnly = query.get('mode') === 'arm2'
const sequenceView = query.get('mode') === 'sequence'
let live = wristOnly || sequenceView || query.get('mode') === 'live'
if (wristOnly) {
  $('#analyze').dataset.task = 'arm2'
  $('#analyze').dataset.label = 'Analyze only'
  $('#notice').textContent = 'Only the Arm 2 wrist image goes to Astra. Live Astra uses API credits. Preview does not move either arm.'
  $('#grid').classList.toggle('wristOnly', true)
}
let inputs = false
let current = null
let generation = 0
let timer
let analysis = null
let pending = false
let streaming = false
let streamTimer, analysisRequest
let message = ''
const checks = {}
for (const [key, label] of Object.entries({cloud:'RUA Cloud',arm:'Arm 1',wrist:'Wrist camera',
    usb:'USB overhead',pair:'Frame timing',openai:'OpenAI model'})) {
  if (wristOnly && !['wrist','openai'].includes(key)) continue
  const row = document.createElement('div')
  const title = document.createElement('b')
  title.textContent = label
  const detail = document.createElement('span')
  row.append(title, detail)
  $('#checks').append(row)
  checks[key] = {row, detail, label}
}

// Live history stays in this tab. Keep only events, never camera frames.
const liveLog = $('#liveLog')
let connected
let wasReady
function record(text, kind='info') {
  const entry = document.createElement('li')
  const time = document.createElement('time')
  const now = new Date()
  time.dateTime = now.toISOString()
  time.textContent = now.toTimeString().slice(0,8)
  entry.dataset.kind = kind
  entry.append(time, document.createTextNode(text))
  const following = liveLog.scrollTop === 0
  liveLog.prepend(entry)
  if (liveLog.children.length > 100) liveLog.lastElementChild.remove()
  if (following) liveLog.scrollTop = 0
}

function trackReadiness(data, offline) {
  if (offline) {
    if (connected !== false) record('Viewer disconnected. Reconnecting…', 'error')
    connected = false
    wasReady = false
    return
  }
  if (!data) return
  if (connected === false) record('Viewer reconnected.')
  connected = true
  for (const [key, field] of Object.entries(checks)) {
    const check = data.checks[key]
    // The measured frame gap changes every poll. Log only changes in readiness.
    const state = check.ok ? 'ready' : check.issue || check.detail
    if (field.previous === state) continue
    record(field.label + ' · ' + check.detail + (check.issue ? ' · ' + check.issue : ''),
           check.issue || (!check.ok && field.previous === 'ready') ? 'error' : 'info')
    field.previous = state
  }
  if (data.ready && !wasReady) record('Camera and service checks passed. Vision available.', 'result')
  wasReady = data.ready
}

for (const [slot, label] of Object.entries(labels)) {
  if (wristOnly && slot !== 'arm2') continue
  const tile = $('#tile').content.firstElementChild.cloneNode(true)
  tile.querySelector('h3 span').textContent = label
  const button = tile.querySelector('button')
  const img = tile.querySelector('img')
  img.alt = label
  button.setAttribute('aria-label', 'Expand ' + label)
  button.onclick = () => document.fullscreenElement ? document.exitFullscreen() : button.requestFullscreen()
  $('#details').before(tile)
  tiles[slot] = {tile, button, img, badge:tile.querySelector('small'), note:tile.querySelector('p'),
                 empty:button.querySelector('span')}
}

function draw(data, offline=false) {
  current = data
  const now = Date.now()/1000
  const stale = data && now - data.updated > 4
  const active = live ? 'arm1' : 'arm' + data?.arm
  const pair = live ? analysis?.inputs : data?.inputs
  if (!pair) inputs = false
  $('#inputs').disabled = !pair
  $('#analyze').disabled = streaming || pending || !data?.ready || inputs
  $('#astra').disabled = !streaming && (pending || !data?.ready || inputs)
  $('#astra').textContent = streaming ? 'Pause Astra' : 'Live Astra'
  $('#astra').setAttribute('aria-pressed', String(streaming))
  $('#analyze').textContent = pending && !streaming ? 'Analyzing…' : $('#analyze').dataset.label || (analysis ? 'Start again' : 'Start')
  if (live) {
    trackReadiness(data, offline)
    const issue = data?.checks?.arm?.issue
    $('#armIssue').hidden = !issue
    $('#armIssue').textContent = issue ? 'Arm 1 · ' + issue : ''
    for (const [key, {row,detail}] of Object.entries(checks)) {
      const check = data?.checks?.[key]
      row.dataset.ready = String(!!check?.ok)
      detail.textContent = check?.detail || (offline ? 'Offline' : 'Checking…')
    }
  }
  if (wristOnly) {
    $('#armIssue').hidden = false
    $('#armIssue').textContent = 'Motor controller · ' + (data?.arm2Status || 'Connecting…')
  }
  $('#message').hidden = !live || !message
  $('#message').textContent = message
  $('#inputs').setAttribute('aria-pressed', inputs)
  $('#inputs').textContent = inputs ? 'Back to all cameras' : 'Show OpenAI inputs'
  $('#title').textContent = live ? 'Live cameras' : 'MuJoCo cameras'
  $('#summary').textContent = offline ? 'Viewer disconnected · Reconnecting…'
    : live ? streaming ? data?.ready ? 'Live Astra · sampling both cameras' : 'Live Astra · waiting for both feeds and services'
      : pending ? 'OpenAI is reviewing both images…' : inputs ? 'Showing the last analyzed pair'
      : data?.ready ? 'Ready for vision' : 'Waiting for all six checks'
    : !data ? 'Waiting for pixi run normal or pixi run failed'
    : [data.finished ? 'Run finished' : stale ? 'Waiting for simulator' : 'Simulation running',
       data.dual ? 'Both arms active' : 'Arm ' + data.arm + ' active', inputs ? 'OpenAI inputs #' + data.observation : 'RUA · ' + port].join(' · ')

  if (wristOnly) {
    $('#title').textContent = 'Arm 2 · Wrist only'
    $('#summary').textContent = offline ? 'Viewer disconnected' : pending ? 'Reviewing wrist image…'
      : streaming ? 'Live Astra · wrist only' : inputs ? 'Last wrist image sent' : data?.ready ? 'Wrist preview ready' : 'Connecting…'
  }
  for (const [slot, tile] of Object.entries(tiles)) {
    const frame = data?.cameras[slot]
    const image = inputs ? pair[slot === active && !data?.dual ? 'wrist' : slot] : frame?.image
    const old = stale || now - frame?.at > 3
    const ready = !!image && !inputs && !old && !data.finished
    tile.badge.dataset.mode = inputs && image ? 'input' : ready ? 'ready' : ''
    tile.badge.textContent = inputs ? image ? 'AI input' : 'Idle'
      : !image ? 'Offline' : data.finished ? 'Last frame' : old ? 'Stale' : 'Live'
    tile.empty.textContent = inputs ? 'Outside the input pair' : live ? 'Camera unavailable' : 'Waiting for camera'
    tile.note.textContent = live ? inputs ? 'Analyzed at ' + analysis.when :
      frame?.name || (slot === 'overhead' ? data?.usb || 'Waiting for USB camera' : 'Waiting for the RUA wrist camera')
      : inputs ? image ? 'Decision image · ' + data.observation : 'Only the active wrist goes to OpenAI'
      : slot === 'overhead' ? 'Table overview' : !data ? 'Wrist camera' : data.dual || slot === active ? 'Working arm' : 'Idle arm'
    if (live && !inputs && slot === 'arm2')
      tile.note.textContent = [frame?.name || data?.arm2Camera, data?.arm2Status].filter(Boolean).join(' · ')
    tile.button.disabled = tile.img.hidden = !image
    tile.empty.hidden = !!image
    if (!image) tile.img.removeAttribute('src')
    else if (tile.img.getAttribute('src') !== image) tile.img.src = image
  }

  $('#model').textContent = live ? data?.model || '' : data?.source === 'OpenAI' ? data.model : data?.source || ''
  if (live) return
  const lines = data?.log?.length ? [...data.log].reverse() : [$('#summary').textContent]
  const signature = JSON.stringify(lines)
  if (signature === lastSimulationLog) return
  lastSimulationLog = signature
  $('#log').replaceChildren(...lines.map(line => {
    const item = document.createElement('li')
    const match = line.trim().match(/^(\d+\.\d+s)\s+(.*)$/s)
    if (match) {
      const time = document.createElement('time')
      time.textContent = match[1]
      item.append(time)
      item.dataset.choice = String(match[2].startsWith('OpenAI chose'))
    }
    item.append(document.createTextNode(match ? match[2] : line))
    return item
  }))
}

let lastSimulationLog
async function poll() {
  const id = generation
  if (!document.hidden) {
    try {
      const response = await fetch('/monitor/' + (wristOnly ? 'arm2' : live ? 'live' : port),
        {cache:'no-store', headers:{'X-Table19':'live'}, signal:AbortSignal.timeout(2300)})
      if (!response.ok) throw Error('Unavailable')
      const data = await response.json()
      if (id === generation) draw(data)
    } catch {
      if (id === generation) draw(null, true)
    }
  }
  if (id === generation) timer = setTimeout(poll, 320)
}

function select(cloud) {
  if (streaming || pending) stopAstra()
  live = cloud
  generation++
  clearTimeout(timer)
  inputs = false
  $('#live').setAttribute('aria-pressed', live)
  $('#sim').setAttribute('aria-pressed', !live)
  $('#astra').hidden = $('#analyze').hidden = $('#preflight').hidden = !live
  liveLog.hidden = !live
  $('#log').hidden = live
  if (live && !wristOnly && !liveLog.children.length) record('Checking Arm 1, cameras and OpenAI access…')
  $('#grid').classList.toggle('live', live)
  tiles.arm2.tile.hidden = false
  $('#arm').href = '/index.html?mode=' + (live ? 'live' : 'sim')
  draw(null)
  poll()
}
function stopAstra() {
  if (streaming) record('Live Astra paused.')
  streaming = pending = false
  clearTimeout(streamTimer)
  analysisRequest?.abort()
  analysisRequest = null
  draw(current)
}

async function analyze() {
  if (!live || document.hidden || pending || inputs) return
  if (!current?.ready) {
    if (streaming) streamTimer = setTimeout(analyze, 1000)
    return
  }
  const request = analysisRequest = new AbortController()
  pending = true
  message = ''
  const started = performance.now()
  liveLog.scrollTop = 0
  if (!streaming) record(wristOnly ? 'Requested Arm 2 wrist analysis.' : 'Requested a fresh wrist and overhead pair for ' + current.model + '.')
  draw(current)
  try {
    const headers = {'X-Table19':'live', 'X-Table19-Task':$('#analyze').dataset.task || 'pick-and-place'}
    const response = await fetch('/analyze', {method:'POST', headers, signal:request.signal})
    const body = await response.json()
    if (request !== analysisRequest) return
    if (response.ok) {
      analysis = {...body, when:new Date().toLocaleTimeString()}
      const elapsed = ((performance.now() - started) / 1000).toFixed(1)
      const result = body.result
      record('OpenAI responded in ' + elapsed + ' s' + (wristOnly ? '' : ' · Estimated frame gap ' + body.gap + ' ms'))
      record('Wrist · ' + result.wrist)
      if (!wristOnly) record('Overhead · ' + result.overhead)
      record('Preview · ' + result.skill.replaceAll('_', ' ') + ' · ' + result.reason, 'result')
    } else message = body.error || 'Analysis failed.'
  } catch {
    if (request === analysisRequest) message = 'Could not reach the viewer. Check the terminal.'
  } finally {
    if (request !== analysisRequest) return
    analysisRequest = null
    if (message) record(message, 'error')
    pending = false
    if (streaming && message) stopAstra()
    if (streaming) streamTimer = setTimeout(analyze, 1000)
    draw(current)
  }
}
$('#analyze').onclick = analyze
$('#astra').onclick = () => {
  if (streaming) return stopAstra()
  streaming = true
  record(wristOnly ? 'Live Astra · Arm 2 wrist only. No motion.' : 'Live Astra · sending fresh wrist and overhead pairs to OpenAI. No motion.')
  return analyze()
}
document.addEventListener('visibilitychange', () => { if (document.hidden && streaming) stopAstra() })
document.addEventListener('keydown', e => { if (e.key === 'Escape' && streaming) stopAstra() })
window.addEventListener('pagehide', () => { if (streaming) stopAstra() })
$('#inputs').onclick = () => { if (streaming) stopAstra(); inputs = !inputs; draw(current) }
$('#live').onclick = () => wristOnly || sequenceView ? location.assign('/cameras?mode=live') : select(true)
$('#sim').onclick = () => wristOnly || sequenceView ? location.assign('/cameras') : select(false)
select(live)

function rememberAgentViews(capture) {
  analysis = {inputs:capture.inputs, when:new Date(capture.at*1000).toLocaleTimeString()}
}

export { $, live, current, record, pending, inputs, rememberAgentViews, streaming, stopAstra }
