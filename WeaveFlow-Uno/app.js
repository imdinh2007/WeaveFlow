const $ = (id) => document.getElementById(id)
const get = (key, fallback) =>
  JSON.parse(localStorage.getItem(key) || 'null') || fallback
const put = (key, obj) => localStorage.setItem(key, JSON.stringify(obj))
const fmt = (t) =>
  [Math.floor(t / 600), Math.floor(t / 10) % 60]
    .map((n) => String(n).padStart(2, '0'))
    .join(':')
const badge = (id) =>
  `<span class="car" style="background:${colors[id[0]][0]};color:${colors[id[0]][1]}">${id}</span>`
const late = (l) => l.jobs.filter((j) => j.due && j.end > j.due).length
const carTypes = ['A', 'B', 'C', 'D']
function loadCarUids() {
  const saved = get('carUids', null)
  if (saved && typeof saved === 'object') {
    const out = {}
    for (const c of carTypes) out[c] = saved[c] || ''
    return out
  }
  const legacy = get('uids', {})
  const migrated = {}
  for (const c of carTypes) migrated[c] = legacy[c + '1'] || legacy[c + '2'] || ''
  return migrated
}
let due = get('deadlines', sample),
  carUids = loadCarUids(),
  rule = 'FIFO',
  line = new Line(rule, due),
  running = false,
  live = false,
  page = 'line',
  fault = false
function warn(msg = '') {
  $('alert').textContent = msg
  $('alert').hidden = !msg
}
function download(name, text) {
  const a = document.createElement('a')
  a.href = URL.createObjectURL(new Blob([text]))
  a.download = name
  a.click()
  setTimeout(() => URL.revokeObjectURL(a.href), 1000)
}
function compare() {
  $('compare').innerHTML = ['FIFO', 'EDD']
    .map((r) => {
      const l = new Line(r, due)
      while (!l.done && l.time < 10000) l.tick()
      return `<div><div class="row"><b>${r} · ${r === 'FIFO' ? 'First in, first out' : 'Earliest due date'}</b><span class="badge ${late(l) ? '' : 'green'}">${late(l)} late</span></div><p>${(l.time / 10).toFixed(1)} s to collection · ${l.moves.length} transfers</p>${l.jobs.map((j) => badge(j.id)).join(' ')}</div>`
    })
    .join('')
}
function reset(r = rule) {
  if (typeof setGate === 'function' && !running && !busy) setGate('')
  if (running || busy) return
  rule = r
  line = new Line(rule, due)
  fault = false
  warn()
  compare()
  render()
}
function render() {
  const l = line,
    m = l.move,
    finished = l.jobs.filter((j) => j.end).length
  $('mode').textContent = live ? 'UNO R3 · USB' : 'SIMULATION'
  $('speed').hidden = live
  for (const r of ['FIFO', 'EDD']) {
    $(r).classList.toggle('active', rule === r)
    $(r).disabled = running || !!l.time || busy
  }
  $('reset').disabled = running || busy
  $('start').textContent = running
    ? live
      ? 'Hold motion'
      : 'Ⅱ Pause'
    : l.done
      ? 'Run again'
      : l.time
        ? '▶ Resume'
        : '▶ Start run'
  $('start').disabled = fault || (busy && !running)
  $('status').textContent = fault
    ? 'Check hardware'
    : l.done
      ? 'Complete'
      : running
        ? 'Running'
        : l.time
          ? 'Paused'
          : 'Ready'
  $('status').className = running ? 'green' : ''
  $('rule').textContent =
    rule === 'FIFO' ? 'First in, first out' : 'Earliest due date'
  const icons = [
    'M12 7v5l4 2 M12 2a10 10 0 1 1-.01 0',
    'M3 6l9-4 9 4v12l-9 4-9-4z M3 6l9 5 9-5M12 11v11',
    'M2 12h5l3-8 4 16 3-8h5',
    'M12 3L2 21h20zM12 9v5m0 2v2',
  ]
  $('metrics').innerHTML = [
    ['Run time', fmt(l.time)],
    ['Delivered', finished + ' / 8'],
    ['In process', l.wip + ' / 2'],
    ['Late deliveries', late(l)],
  ]
    .map(
      ([k, v], i) =>
        `<div class="metric"><small>${k}</small><b>${v}</b><svg viewBox="0 0 24 24" fill="none" stroke-width="1.8" stroke-linejoin="round"><path d="${icons[i]}"/></svg></div>`,
    )
    .join('')
  $('map').innerHTML = cell(l)
  $('activity').textContent = m
    ? m.job.id + '   ·   ' + stations[m.from] + ' → ' + stations[m.to]
    : l.done
      ? 'All eight cars collected'
      : running
        ? 'Waiting for an available transfer'
        : live
          ? 'Check RFID tags and taught poses before starting.'
          : 'Start a simulated run to follow the arm and cars.'
  $('queue').innerHTML = l.jobs
    .map(
      (j) =>
        `<tr><td>${badge(j.id)}</td><td>${j.at < 0 ? 'Queued' : j.at === 7 ? 'On arm' : j.at === 6 ? 'Collected' : stations[j.at]}</td><td>${j.due ? fmt(j.due) : '—'}</td><td class="${j.due && j.end > j.due ? 'late' : ''}">${j.end ? fmt(j.end) : '—'}</td></tr>`,
    )
    .join('')
  $('next').textContent = l.next
    ? 'Next at Inbound   ·   ' + l.next.id
    : 'All jobs loaded'
  $('logtitle').textContent = rule + ' · ' + l.log.length + ' events'
  if (page === 'history')
    $('events').innerHTML = l.log
      .slice()
      .reverse()
      .map(
        ([t, id, s]) =>
          `<p>${(t / 10).toFixed(1)} s &nbsp; ${badge(id)} &nbsp; ${s}</p>`,
      )
      .join('')
  $('apply').disabled = running || busy
  if ($('saveCarTags')) $('saveCarTags').disabled = running || busy
  $('usb').disabled = running || busy
}
const carForTag = (uid) =>
  validUID(uid) ? carTypes.find((c) => carUids[c] === uid) || '' : ''
const uidForJob = (id) => (id ? carUids[id[0]] || '' : '')
function settings() {
  if ($('carTags')) {
    $('carTags').innerHTML = carTypes
      .map(
        (c) =>
          `<tr><td>${badge('Car ' + c)}</td><td>${routes[c].map(([s, t]) => stations[s] + ' ' + t).join(' → ')}</td><td><input id="cu${c}" maxlength="20" placeholder="UID" value="${carUids[c] || ''}"></td><td><button id="cscan${c}">Use scan</button></td></tr>`,
      )
      .join('')
    for (const c of carTypes)
      $('cscan' + c).onclick = () =>
        validUID(tags[0])
          ? ($('cu' + c).value = tags[0])
          : warn('Scan a tag on the RFID reader first.')
  }
  $('jobs').innerHTML = Object.keys(sample)
    .map(
      (id) =>
        `<tr><td>${badge(id)}</td><td>${routes[id[0]].map(([s, t]) => stations[s] + ' ' + t).join(' → ')}</td><td><input id="d${id}" type="number" min="0" max="65534" value="${due[id]}"></td></tr>`,
    )
    .join('')
}
const validUID = (s) => /^(?:[0-9A-F]{8}|[0-9A-F]{14}|[0-9A-F]{20})$/.test(s)
function readCarTagsFromForm() {
  const u = {}
  for (const c of carTypes) {
    const tag = ($('cu' + c)?.value || '').trim().toUpperCase()
    if (tag && (!validUID(tag) || Object.values(u).includes(tag))) {
      warn(
        'Check Car ' +
          c +
          ' UID: must be unique and 8, 14 or 20 hex digits.',
      )
      return null
    }
    u[c] = tag
  }
  return u
}
if ($('saveCarTags'))
  $('saveCarTags').onclick = () => {
    const u = readCarTagsFromForm()
    if (!u) return
    carUids = u
    put('carUids', u)
    settings()
    if (typeof monitor === 'function') monitor()
    warn('Car RFID tags saved.')
  }
$('apply').onclick = () => {
  const u = readCarTagsFromForm()
  if (!u) return
  const d = {}
  for (let id in sample) {
    d[id] = $('d' + id).valueAsNumber
    if (!Number.isInteger(d[id]) || d[id] < 0 || d[id] > 65534)
      return warn('Check ' + id + ' deadline (0–65534 s).')
  }
  due = d
  carUids = u
  put('deadlines', d)
  put('carUids', u)
  reset()
  settings()
  if (typeof monitor === 'function') monitor()
  warn('Batch and car tags saved.')
}
$('defaults').onclick = () => {
  for (let id in sample) $('d' + id).value = sample[id]
}
$('export').onclick = () =>
  download(
    'WeaveFlow-' + rule + '.csv',
    'seconds,job,event,due_seconds,rule,mode\n' +
      line.log
        .map(([t, id, s]) =>
          [t / 10, id, s, due[id], rule, live ? 'USB' : 'simulation'].join(','),
        )
        .join('\n'),
  )
document.querySelectorAll('nav button').forEach(
  (b) =>
    (b.onclick = () => {
      $(page).hidden = true
      page = b.dataset.page
      $(page).hidden = false
      document.querySelector('nav .active').classList.remove('active')
      b.classList.add('active')
      if (!fault) warn()
      render()
      teach()
    }),
)
for (let r of ['FIFO', 'EDD']) $(r).onclick = () => reset(r)
$('reset').onclick = () => reset()
$('start').onclick = () => {
  if (live) return running ? hold() : startLive()
  if (line.done) reset()
  running = !running
  render()
}
setInterval(() => {
  if (!running || live) return
  for (let i = 0; i < parseInt($('speed').value) && !line.done; i++) line.tick()
  if (line.done) running = false
  render()
}, 100)
