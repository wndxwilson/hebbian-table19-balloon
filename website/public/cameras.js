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
  checks[key] = {row, detail}
}

for (const [slot, label] of Object.entries(labels)) {
  const tile = $('#tile').content.firstElementChild.cloneNode(true)
  tile.querySelector('h3 span').textContent = label
  const button = tile.querySelector('button')
  const img = tile.querySelector('img')
  img.alt = label
  button.setAttribute('aria-label', 'Expand ' + label)
  button.onclick = () => document.fullscreenElement ? document.exitFullscreen() : button.requestFullscreen()
  $('#grid').append(tile)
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

  $('#heading').textContent = live ? 'Scene assessment' : 'Agent activity'
  $('#model').textContent = live ? data?.model || '' : data?.source === 'OpenAI' ? data.model : data?.source || ''
  const result = analysis?.result
  const lines = live ? result ? [
    'Suggested skill · ' + result.suggestion.replaceAll('_', ' ') + ' · ' + result.reason,
    'Overhead · ' + result.overhead, 'Wrist · ' + result.wrist,
    'Analyzed at ' + analysis.when + ' · Estimated frame gap ' + analysis.gap + ' ms'
  ] : [data?.available?.length ? 'RUA Cloud · ' + data.available.join(', ')
    : 'Waiting for the wrist feed. Check RUA Cloud sign-in and robot selection.',
    data?.usb || 'Waiting for the USB camera']
    : [...(data?.log || [])].reverse().slice(0,7)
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
  draw(current)
  try {
    const response = await fetch('/analyze', {method:'POST', headers:{'X-Table19':'live'}})
    const body = await response.json()
    if (response.ok) analysis = {...body, when:new Date().toLocaleTimeString()}
    else message = body.error
  } catch {
    message = 'Could not reach the viewer. Check the terminal.'
  } finally {
    pending = false
    draw(current)
  }
}
$('#inputs').onclick = () => { inputs = !inputs; draw(current) }
$('#live').onclick = () => select(true)
$('#sim').onclick = () => select(false)
select(live)
