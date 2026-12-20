const $ = selector => document.querySelector(selector)
const query = new URLSearchParams(location.search)
const port = Number(query.get('port')) || 8792
const labels = {arm1:'Arm 1 · Wrist', arm2:'Arm 2 · Wrist', overhead:'Overhead'}
const tiles = {}
let live = query.get('mode') === 'live'
let inputs = false
let current = null
let generation = 0
let timer
let analysis = null
let pending = false
let message = ''
const checks = {}
for (const [key, label] of Object.entries({cloud:'RUA Cloud',arm:'Arm 1',wrist:'Wrist camera',
    usb:'USB overhead',pair:'Frame timing',openai:'OpenAI model'})) {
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
    const state = check.ok ? 'ready' : check.detail
    if (field.previous === state) continue
    record(field.label + ' · ' + check.detail, !check.ok && field.previous === 'ready' ? 'error' : 'info')
    field.previous = state
  }
  if (data.ready && !wasReady) record('All six checks passed. Ready for vision.', 'result')
  wasReady = data.ready
}

for (const [slot, label] of Object.entries(labels)) {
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
  $('#analyze').disabled = pending || !data?.ready || inputs
  $('#analyze').textContent = pending ? 'Analyzing…' : analysis ? 'Start again' : 'Start'
  if (live) {
    trackReadiness(data, offline)
    for (const [key, {row,detail}] of Object.entries(checks)) {
      const check = data?.checks?.[key]
      row.dataset.ready = String(!!check?.ok)
      detail.textContent = check?.detail || (offline ? 'Offline' : 'Checking…')
    }
  }
  $('#message').hidden = !live || !message
  $('#message').textContent = message
  $('#inputs').setAttribute('aria-pressed', inputs)
  $('#inputs').textContent = inputs ? 'Back to all cameras' : 'Show OpenAI inputs'
  $('#title').textContent = live ? 'Arm 1 · Live vision' : 'MuJoCo cameras'
  $('#summary').textContent = offline ? 'Viewer disconnected · Reconnecting…'
    : live ? pending ? 'OpenAI is reviewing both images…' : inputs ? 'Showing the last analyzed pair'
      : data?.ready ? 'Ready for vision · Read only' : 'Waiting for all six checks'
    : !data ? 'Waiting for pixi run normal or pixi run failed'
    : [data.finished ? 'Run finished' : stale ? 'Waiting for simulator' : 'Simulation running',
       'Arm ' + data.arm + ' active', inputs ? 'OpenAI input pair #' + data.observation : 'RUA · ' + port].join(' · ')

  for (const [slot, tile] of Object.entries(tiles)) {
    const frame = data?.cameras[slot]
    const image = inputs ? pair[slot === active ? 'wrist' : slot] : frame?.image
    const old = stale || now - frame?.at > 3
    const ready = !!image && !inputs && !old && !data.finished
    tile.badge.dataset.mode = inputs && image ? 'input' : ready ? 'ready' : ''
    tile.badge.textContent = inputs ? image ? 'AI input' : 'Idle'
      : !image ? 'Offline' : data.finished ? 'Last frame' : old ? 'Stale' : 'Live'
    tile.empty.textContent = inputs ? 'Outside the input pair' : live ? 'Camera unavailable' : 'Waiting for camera'
    tile.note.textContent = live ? inputs ? 'Analyzed at ' + analysis.when :
      frame?.name || (slot === 'overhead' ? data?.usb || 'Waiting for USB camera' : 'Waiting for the RUA wrist camera')
      : inputs ? image ? 'Decision image · ' + data.observation : 'Only the active wrist goes to OpenAI'
      : slot === 'overhead' ? 'Table overview' : !data ? 'Wrist camera' : slot === active ? 'Working arm' : 'Idle arm'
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
      const response = await fetch('/monitor/' + (live ? 'live' : port),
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
  live = cloud
  generation++
  clearTimeout(timer)
  inputs = false
  $('#live').setAttribute('aria-pressed', live)
  $('#sim').setAttribute('aria-pressed', !live)
  $('#analyze').hidden = $('#preflight').hidden = !live
  liveLog.hidden = !live
  $('#log').hidden = live
  if (live && !liveLog.children.length) record('Checking Arm 1, cameras and OpenAI access…')
  $('#grid').classList.toggle('live', live)
  tiles.arm2.tile.hidden = live
  $('#arm').href = '/index.html?mode=' + (live ? 'live' : 'sim')
  draw(null)
  poll()
}
$('#analyze').onclick = async () => {
  if (!live || pending || !current?.ready || inputs) return
  pending = true
  message = ''
  analysis = null
  const started = performance.now()
  liveLog.scrollTop = 0
  record('Requested a fresh wrist and overhead pair for ' + current.model + '.')
  draw(current)
  try {
    const response = await fetch('/analyze', {method:'POST', headers:{'X-Table19':'live'}})
    const body = await response.json()
    if (response.ok) {
      analysis = {...body, when:new Date().toLocaleTimeString()}
      const elapsed = ((performance.now() - started) / 1000).toFixed(1)
      const result = body.result
      record('OpenAI responded in ' + elapsed + ' s · Estimated frame gap ' + body.gap + ' ms')
      record('Wrist · ' + result.wrist)
      record('Overhead · ' + result.overhead)
      record('Suggested ' + result.suggestion.replaceAll('_', ' ') + ' · ' + result.reason, 'result')
    } else message = body.error || 'Analysis failed.'
  } catch {
    message = 'Could not reach the viewer. Check the terminal.'
  } finally {
    if (message) record(message, 'error')
    pending = false
    draw(current)
  }
}
$('#inputs').onclick = () => { inputs = !inputs; draw(current) }
$('#live').onclick = () => select(true)
$('#sim').onclick = () => select(false)
select(live)
