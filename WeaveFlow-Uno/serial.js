// Native confirm pauses timers, including the Uno heartbeat.
function ask(message) {
  const dialog = document.createElement('dialog')
  dialog.innerHTML =
    '<form method="dialog"><p></p><button value="cancel">Cancel</button> <button class="primary" value="yes">Confirm</button></form>'
  dialog.querySelector('p').textContent = message
  document.body.append(dialog)
  const token = epoch
  return new Promise((resolve) => {
    dialog.onclose = () => {
      resolve(dialog.returnValue === 'yes' && epoch === token)
      dialog.remove()
    }
    dialog.showModal()
  })
}
let needsOff = false
let port,
  reader,
  writer,
  pending,
  heartbeat,
  lastPong,
  armed = false,
  busy = false,
  connected = false
// Default center pose (µs), matching SERVO_ARM_US in WeaveFlowUno.ino:
// [Base, Shoulder, Elbow, Gripper]
const armPose = [1500, 1500, 1500, 1500]
// Speed cap (µs/s) matching the 60 µs hold-jog pace (~60 µs / 130 ms ≈ 460 µs/s).
const MAX_SERVO_US_PER_SEC = 460
const MAX_GRIP_US_PER_SEC = 900
function moveDuration(from, to, minMs = 1000) {
  const armDelta = Math.max(
    Math.abs(to[0] - from[0]),
    Math.abs(to[1] - from[1]),
    Math.abs(to[2] - from[2]),
  )
  const gripDelta = Math.abs(to[3] - from[3])
  if (armDelta === 0 && gripDelta === 0)
    return Math.min(10000, Math.max(40, minMs))
  const armMs = Math.ceil((armDelta / MAX_SERVO_US_PER_SEC) * 1000)
  const gripMs = Math.ceil((gripDelta / MAX_GRIP_US_PER_SEC) * 1000)
  return Math.min(10000, Math.max(minMs, armMs, gripMs))
}
const noRfid = () => !!$('noRfid')?.checked
let tags = ['?'],
  lastAutoTag = '',
  pos = armPose.slice(),
  poses = {},
  epoch = 0
const poseNames = [
  'Home',
  'Grip open',
  'Grip closed',
  ...stations.flatMap((s) => [s + ' · Above', s + ' · Contact']),
]
const poseKey = () => (live ? 'unoPoses' : 'practicePoses')
function loadPoses() {
  const raw = get(poseKey(), {})
  const migrated = {}
  let changed = false
  for (const [k, v] of Object.entries(raw)) {
    if (k.startsWith('Buffer · ')) {
      migrated[k.replace('Buffer · ', 'Waiting slot · ')] = v
      changed = true
    } else {
      migrated[k] = v
    }
  }
  // Auto-remap saved hardware poses from old left-to-right order
  // (Inbound..Wheels) to the new PDF mat order (Wheels..Inbound).
  if (
    live &&
    migrated['Inbound · Above']?.[0] === 350 &&
    migrated['Wheels · Above']?.[0] === 1910
  ) {
    const remap = [
      ['Inbound', 'Wheels'],
      ['Paint', 'Doors & glass'],
      ['Doors & glass', 'Paint'],
      ['Wheels', 'Inbound'],
    ]
    const next = { ...migrated }
    for (const [oldName, newName] of remap) {
      for (const suffix of [' · Above', ' · Contact']) {
        if (migrated[oldName + suffix])
          next[newName + suffix] = migrated[oldName + suffix]
      }
    }
    put(poseKey(), next)
    return next
  }
  if (changed) put(poseKey(), migrated)
  return migrated
}
// Per-channel pulse bounds (µs), matching WeaveFlowUno.ino:
// [Base, Shoulder, Elbow, Gripper]
const servoLimits = [
  [350, 2850],
  [500, 2500],
  [500, 2500],
  [700, 2300],
]
const validPose = (p) =>
  Array.isArray(p) &&
  p.length === 4 &&
  p.every(
    (v, i) =>
      Number.isInteger(v) && v >= servoLimits[i][0] && v <= servoLimits[i][1],
  )
const keys = ['a', 'd', 'w', 's', 'ArrowUp', 'ArrowDown', 'q', 'e']
$('pose').innerHTML = poseNames
  .map((s) => '<option>' + s + '</option>')
  .join('')
let holding = null
const HOLD_DELAY_MS = 180
const HOLD_STEP_MS = 130
function setHoldHighlight() {
  document
    .querySelectorAll('[data-k]')
    .forEach((b) =>
      b.classList.toggle('holding', !!holding && holding.k === +b.dataset.k),
    )
}
function stopHold(source, id) {
  if (!holding) return
  if (source && holding.source !== source) return
  if (id !== undefined && holding.id !== id) return
  clearTimeout(holding.timer)
  holding = null
  setHoldHighlight()
}
function nextPos(k, fine) {
  const p = pos.slice(),
    i = k >> 1,
    [minUs, maxUs] = servoLimits[i]
  p[i] = Math.min(
    maxUs,
    Math.max(
      minUs,
      p[i] + (k % 2 ? 1 : -1) * (fine ? 5 : parseInt($('step').value)),
    ),
  )
  return p
}
function continueHold() {
  if (!holding || !holding.repeating) return
  if (
    page !== 'teach' ||
    running ||
    (live && !armed) ||
    document.querySelector('dialog[open]')
  )
    return stopHold()
  if (busy) return
  const { k, fine } = holding
  const p = nextPos(k, fine)
  if (p[k >> 1] === pos[k >> 1]) return stopHold()
  action(() => go(p, HOLD_STEP_MS))
}
function startHold(k, fine = false, source = 'pointer', id = 0) {
  if (
    page !== 'teach' ||
    running ||
    document.querySelector('dialog[open]')
  )
    return
  if (live && !armed) {
    if (needsOff) {
      if ($('alert').hidden)
        warn('Motion held. Click Disable PWM, then Enable at center.')
      return
    }
    return warn('Enable PWM first.')
  }
  stopHold()
  const p = nextPos(k, fine)
  if (p[k >> 1] === pos[k >> 1]) return
  holding = { k, fine, source, id, timer: null, repeating: false }
  setHoldHighlight()
  action(() => go(p, 150))
  holding.timer = setTimeout(() => {
    if (!holding) return
    holding.repeating = true
    continueHold()
  }, HOLD_DELAY_MS)
}
function teach() {
  if (page !== 'teach') stopHold()
  $('teachHint').textContent = live
    ? 'USB hardware · Support the arm before enabling. Start with horns detached to verify center.'
    : 'Practice mode · Simulated positions are stored separately from Uno calibration.'
  if (!$('axes').children.length) {
    $('axes').innerHTML = ['Base', 'Shoulder', 'Elbow', 'Gripper']
      .map(
        (s, i) =>
          `<div class="row axis"><b>${s}</b><button type="button" data-k="${2 * i}">${['A', 'W', '↑', 'Q'][i]} −</button><meter min="${servoLimits[i][0]}" max="${servoLimits[i][1]}" value="${pos[i]}" title="${servoLimits[i][0]}–${servoLimits[i][1]} µs"></meter><span class="val">${pos[i]} µs</span><button type="button" data-k="${2 * i + 1}">${['D', 'S', '↓', 'E'][i]} +</button></div>`,
      )
      .join('')
    document.querySelectorAll('[data-k]').forEach((b) => {
      const k = +b.dataset.k
      b.onpointerdown = (e) => {
        if (e.pointerType === 'mouse' && e.button !== 0) return
        e.preventDefault()
        try {
          b.setPointerCapture(e.pointerId)
        } catch {}
        startHold(k, e.shiftKey, 'pointer', e.pointerId)
      }
      b.onpointerup = (e) => stopHold('pointer', e.pointerId)
      b.onpointercancel = (e) => stopHold('pointer', e.pointerId)
      b.onlostpointercapture = (e) => stopHold('pointer', e.pointerId)
      b.oncontextmenu = (e) => e.preventDefault()
      b.onclick = (e) => {
        if (e.detail === 0) jog(k, e.shiftKey)
      }
    })
  } else {
    $('axes')
      .querySelectorAll('.axis')
      .forEach((row, i) => {
        row.querySelector('meter').value = pos[i]
        row.querySelector('.val').textContent = pos[i] + ' µs'
      })
  }
  setHoldHighlight()
  const saved = poses[$('pose').value]
  $('stored').textContent = saved
    ? saved.join(' / ') + ' µs'
    : 'No command saved yet'
  $('count').textContent =
    poseNames.filter((k) => poses[k]).length + ' / 15 poses saved'
  $('arm').disabled = needsOff || !connected || armed || running || busy
  $('center').disabled = running || busy || (live && !armed)
  $('off').disabled = !connected || running || busy
  $('save').disabled = running || busy || (live && !armed)
  $('recall').disabled = $('save').disabled || !saved
  $('import').disabled = running || busy
  if ($('loadPdfPoses')) $('loadPdfPoses').disabled = running || busy
  document.querySelectorAll('[data-car]').forEach((b) => {
    b.disabled = running || busy || (live && !armed)
  })
  if ($('routeDwell')) $('routeDwell').disabled = running || busy
  if ($('autoRfid')) $('autoRfid').disabled = running || busy
  if ($('noRfidWrap')) $('noRfidWrap').hidden = !live
  if ($('noRfid')) $('noRfid').disabled = running || busy
  $('safety').hidden = !live
  $('hardware').textContent = needsOff
    ? 'Hold · PWM may remain active. Support arm and disable PWM.'
    : armed
      ? 'PWM enabled · Keep clear'
      : 'USB · Verify arm position before enabling'
  $('usb').textContent = live ? 'Disconnect Uno' : 'Connect Uno'
  monitor()
}
function monitor() {
  const raw = tags[0]
  const car = carForTag(raw)
  $('readers').textContent = live
    ? 'Inbound RFID  ' +
      raw +
      (car
        ? '  →  Car ' + car
        : raw === '-'
          ? '  (empty)'
          : raw === '!'
            ? '  (reader fault)'
            : raw === '?'
              ? '  (waiting)'
              : '  (unregistered tag)')
    : 'Connect the Uno to monitor the Inbound RFID reader.'
  if ($('routeRfid')) {
    $('routeRfid').textContent = live
      ? car
        ? `Inbound RFID: ${raw} → Car ${car} detected`
        : validUID(raw)
          ? `Inbound RFID: ${raw} (unregistered — assign to Car A–D in Jobs & RFID)`
          : raw === '!'
            ? 'Inbound RFID: fault (!) — check SPI & 3.3V wiring'
            : 'Inbound RFID: empty — place a car box (A–D) at Inbound'
      : 'Connect the Uno to scan a car box (A–D) at Inbound or click a route below to simulate.'
  }
  if ($('runScanned')) {
    $('runScanned').disabled = running || busy || (live && !armed) || !car
    $('runScanned').textContent = car
      ? `▶ Run scanned · Car ${car}`
      : '▶ Run scanned car'
  }
}
function maybeAutoRunRfid() {
  if (
    !$('autoRfid')?.checked ||
    page !== 'teach' ||
    !live ||
    !connected ||
    !armed ||
    running ||
    busy ||
    document.querySelector('dialog[open]')
  )
    return
  const tag = tags[0]
  const car = carForTag(tag)
  if (car && tag !== lastAutoTag) {
    lastAutoTag = tag
    runCarRoute(car, { fromRfid: true })
  }
}
$('pose').onchange = () => {
  $('pose').blur()
  teach()
}
$('step').onchange = () => $('step').blur()
if ($('routeDwell')) $('routeDwell').onchange = () => $('routeDwell').blur()
if ($('noRfid'))
  $('noRfid').onchange = () => {
    warn()
    teach()
  }
async function send(s) {
  if (!writer) throw Error('USB disconnected')
  await writer.write(new TextEncoder().encode(s + '\n'))
}
function command(s, response = 'DONE', timeout = 4000) {
  if (pending) return Promise.reject(Error('Command in progress'))
  return new Promise((resolve, reject) => {
    const timer = setTimeout(
      () => reject(Error('No response to ' + s)),
      timeout,
    )
    pending = { response, resolve, reject, timer }
    send(s).catch(reject)
  }).finally(() => {
    clearTimeout(pending?.timer)
    pending = null
  })
}
function hold(
  reason = 'Motion held. Support the arm, disable PWM and verify the cell before resetting.',
) {
  stopHold()
  epoch++
  running = false
  document.querySelector('dialog[open]')?.close()
  setGate('')
  if (live) {
    fault = true
    needsOff = true
    armed = false
    pending?.reject(Error(reason))
    send('STOP').catch(() => {})
    warn(reason)
  }
  render()
  teach()
}
$('stop').onclick = () => hold()
function receive(s) {
  const [op, i, tag] = s.split(' ')
  if (
    op === 'TAG' &&
    i === '0' &&
    (validUID(tag) || ['-', '!'].includes(tag))
  ) {
    tags[0] = tag
    if (tag === '-') lastAutoTag = ''
    monitor()
    maybeAutoRunRfid()
  }
  if (op === 'PONG') lastPong = Date.now()
  if (s === pending?.response) {
    pending.resolve()
    return
  }
  if (
    op === 'ERR' ||
    (op === 'READY' && connected) ||
    (op === 'STOPPED' && armed)
  )
    hold('Controller: ' + s + '. Inspect and reset.')
}
async function disconnect() {
  clearInterval(heartbeat)
  if (live) {
    hold('USB disconnected. Check arm support.')
    await reader?.cancel().catch(() => {})
  }
  writer?.releaseLock()
  writer = null
  await port?.close().catch(() => {})
  port = null
  needsOff = connected = live = armed = busy = false
  tags.fill('?')
  lastAutoTag = ''
  pos = armPose.slice()
  poses = loadPoses()
  reset()
  teach()
}
$('usb').onclick = async () => {
  if (live) {
    if (!connected) return disconnect()
    if (
      await ask('Support the arm first. Disconnect and return to simulation?')
    ) {
      try {
        await command('DISARM', 'OFF')
      } catch (e) {
        warn(e.message)
        return
      }
      await disconnect()
    }
    return
  }
  if (!navigator.serial)
    return warn('Use Chrome or Edge on localhost with Web Serial enabled.')
  try {
    port = await navigator.serial.requestPort()
    await port.open({ baudRate: 115200 })
    live = true
    busy = true
    running = false
    poses = loadPoses()
    pos = armPose.slice()
    line = new Line(rule, due)
    render()
    teach()
    writer = port.writable.getWriter()
    reader = port.readable.getReader()
    const stream = reader
    ;(async () => {
      let rest = ''
      try {
        while (true) {
          const { value, done } = await stream.read()
          if (done) break
          const rows = (rest + new TextDecoder().decode(value)).split('\n')
          rest = rows.pop().slice(-128)
          for (const row of rows) receive(row.trim())
        }
      } catch (e) {
        warn(e.message)
      } finally {
        stream.releaseLock()
        if (connected && reader === stream) {
          connected = false
          hold('USB lost. Support arm, then reload and reconnect.')
        }
      }
    })()
    await new Promise((resolve) => setTimeout(resolve, 2400))
    await command('HELLO', 'READY 1')
    await command('DISARM', 'OFF')
    needsOff = false
    connected = true
    lastPong = Date.now()
    heartbeat = setInterval(() => {
      if (!connected) return
      if (Date.now() - lastPong > 1600 && (!fault || armed || running))
        hold('Heartbeat lost. Reconnect the Uno.')
      send('PING').catch(() => {
        connected = false
        hold('Serial link lost')
      })
    }, 400)
    await send('SCAN')
    busy = false
    reset()
    teach()
  } catch (e) {
    await disconnect()
    warn(e.message)
  }
}
async function action(fn) {
  if (busy || running) return
  busy = true
  render()
  teach()
  try {
    await fn()
  } catch (e) {
    stopHold()
    hold(e.message)
  } finally {
    busy = false
    render()
    teach()
    if (holding && holding.repeating) {
      clearTimeout(holding.timer)
      holding.timer = setTimeout(continueHold, live ? 0 : HOLD_STEP_MS)
    }
  }
}
$('arm').onclick = () =>
  action(async () => {
    if (
      !(await ask(
        `Arm will enable at the default center pose (${armPose.join(' / ')} µs). Is the arm supported and clear?`,
      ))
    )
      return
    await command('ARM', 'DONE', 10000)
    pos = armPose.slice()
    armed = true
    warn()
  })
$('center').onclick = () =>
  action(async () => {
    if (
      live &&
      !(await ask(
        `Slowly move to the default center pose (${armPose.join(' / ')} µs). Is the path clear?`,
      ))
    )
      return
    await go(armPose, moveDuration(pos, armPose, 1200))
  })
$('off').onclick = () =>
  action(async () => {
    if (!(await ask('Disabling torque may drop the arm. Is it supported?')))
      return
    await command('DISARM', 'OFF')
    armed = false
    needsOff = false
    warn('PWM disabled. Reset the batch before restarting.')
  })
async function go(p, ms = 150) {
  if (!validPose(p)) throw Error('Invalid pulse command')
  if (live) {
    if (!armed) throw Error('Enable PWM first')
    await command('MOVE ' + p.join(' ') + ' ' + ms, 'DONE', ms + 1200)
  }
  pos = p.slice()
}
function jog(k, fine = false) {
  if (live && !armed) {
    if (needsOff) {
      if ($('alert').hidden)
        warn('Motion held. Click Disable PWM, then Enable at center.')
      return
    }
    return warn('Enable PWM first.')
  }
  const p = nextPos(k, fine)
  if (p[k >> 1] === pos[k >> 1]) return
  action(() => go(p, 150))
}
$('save').onclick = async () => {
  const k = $('pose').value
  if (poses[k] && !(await ask('Replace ' + k + '?'))) return
  poses[k] = pos.slice()
  put(poseKey(), poses)
  teach()
  warn()
}
$('recall').onclick = () =>
  action(async () => {
    const target = poses[$('pose').value]
    if (
      live &&
      !(await ask('Slow direct move to saved commands. Is the entire path clear?'))
    )
      return
    await go(target, moveDuration(pos, target, 1200))
  })
$('backup').onclick = () =>
  download(
    poseKey() + '.json',
    JSON.stringify({ mode: poseKey(), poses }, null, 2),
  )
$('import').onchange = async (e) => {
  try {
    const data = JSON.parse(await e.target.files[0].text())
    if (data.mode !== poseKey())
      throw Error(
        data.mode === 'unoPoses'
          ? 'Connect Uno first before importing Uno poses.'
          : 'Wrong mode: this file is for ' + (data.mode || 'unknown') + '.',
      )
    if (!data.poses || typeof data.poses !== 'object')
      throw Error('Invalid pose file (missing poses).')
    const migrated = {}
    for (const [rawKey, val] of Object.entries(data.poses)) {
      const k = rawKey.startsWith('Buffer · ')
        ? rawKey.replace('Buffer · ', 'Waiting slot · ')
        : rawKey
      if (!poseNames.includes(k)) throw Error('Unknown pose name: ' + rawKey)
      if (!validPose(val)) throw Error('Pulse value out of range in: ' + rawKey)
      migrated[k] = val
    }
    if (!running && !busy && (await ask('Replace saved poses?'))) {
      poses = migrated
      put(poseKey(), poses)
      teach()
      warn()
    }
  } catch (err) {
    warn(err.message)
  }
  e.target.value = ''
}
if ($('loadPdfPoses'))
  $('loadPdfPoses').onclick = async () => {
    try {
      const res = await fetch('unoPoses.json?v=2', { cache: 'no-store' })
      if (!res.ok) throw Error('Could not load unoPoses.json')
      const data = await res.json()
      if (!data.poses) throw Error('Invalid unoPoses.json')
      if (!running && !busy && (await ask('Load the remapped PDF poses now?'))) {
        poses = data.poses
        put(poseKey(), poses)
        teach()
        warn()
      }
    } catch (err) {
      warn(err.message)
    }
  }
document.addEventListener('keydown', (e) => {
  if (e.key === 'Shift' && holding) {
    holding.fine = true
    return
  }
  if (e.code === 'Space' && (live || running || busy)) {
    e.preventDefault()
    if (!e.repeat) hold()
    return
  }
  if (
    document.querySelector('dialog[open]') ||
    page !== 'teach' ||
    running ||
    e.ctrlKey ||
    e.metaKey ||
    e.altKey
  )
    return
  const k = keys.indexOf(e.key.length === 1 ? e.key.toLowerCase() : e.key)
  if (e.target.matches('select,input')) {
    if (e.key === 'Escape') {
      e.target.blur()
      return
    }
    if (e.target === $('step') && k >= 0 && e.key.length === 1) {
      e.target.blur()
    } else return
  }
  if (k < 0 && e.key !== 'Enter') return
  e.preventDefault()
  if (k < 0) {
    if (!e.repeat) $('save').click()
  } else if (!e.repeat) {
    startHold(k, e.shiftKey, 'key', k)
  } else if (holding && holding.source === 'key' && holding.k === k) {
    holding.fine = e.shiftKey
  }
})
document.addEventListener('keyup', (e) => {
  if (e.key === 'Shift' && holding) {
    holding.fine = false
    return
  }
  const k = keys.indexOf(e.key.length === 1 ? e.key.toLowerCase() : e.key)
  if (k >= 0) stopHold('key', k)
})
window.addEventListener('blur', () => stopHold())
window.addEventListener('pointerup', (e) => stopHold('pointer', e.pointerId))
window.addEventListener('pointercancel', (e) => stopHold('pointer', e.pointerId))

// Hardware time advances independently of the simulation speed selector.
// Operators get a stationary window for each load and collection.
let gate = '',
  clockStart = 0
const proceed = document.createElement('button')
proceed.className = 'primary'
proceed.hidden = true
$('activity').after(proceed)
function setGate(s) {
  gate = s
  proceed.hidden = !s
  proceed.textContent =
    s === 'load'
      ? 'Confirm ' + line.next?.id + ' loaded · area clear'
      : 'Confirm collection · area clear'
}
function inspect() {
  if (noRfid()) return ''
  if (['!', '?'].includes(tags[0])) return 'RFID reader unavailable'
  return ''
}
async function startLive() {
  if (line.done) reset()
  if (!connected || !armed)
    return warn('Connect and enable the arm in Teach arm first.')
  if (
    !poseNames.every((k) => validPose(poses[k])) ||
    poses['Grip open'][3] === poses['Grip closed'][3]
  )
    return warn('Teach all 15 poses with distinct grip settings.')
  if (!noRfid() && !carTypes.every((c) => validUID(carUids[c])))
    return warn('Register all four unique car tags (A–D) under Jobs & RFID.')
  if (!noRfid() && ['!', '?'].includes(tags[0]))
    return warn('Connect the RFID reader before starting.')
  if (
    new Set(stations.map((s) => poses[s + ' · Contact'].slice(0, 3).join()))
      .size !== 6 ||
    stations.some((s) =>
      poses[s + ' · Above']
        .slice(0, 3)
        .every((v, i) => v === poses[s + ' · Contact'][i]),
    )
  )
    return warn('Check for duplicate contacts or missing approach clearance.')
  if (!poses.Home.every((x, i) => pos[i] === x))
    return warn('Move to the saved Home pose first.')
  if (
    !(await ask(
      noRfid()
        ? 'RFID check bypassed. Is Waiting slot empty, every path tested and the cell clear?'
        : 'Is Waiting slot empty, every path tested and the cell clear?',
    ))
  )
    return
  if (!noRfid() && ['!', '?'].includes(tags[0]))
    return warn('RFID reader unavailable. Check wiring before starting.')
  if (!armed || !connected || Date.now() - lastPong > 1500)
    return warn('Wait for USB heartbeat and start again.')
  warn()
  running = true
  clockStart = performance.now()
  render()
  teach()
}
proceed.onclick = () => {
  if (!running || busy || !gate) return
  const error = inspect()
  if (error) return hold(error)
  if (gate === 'load') {
    if (!noRfid() && tags[0] !== uidForJob(line.next.id))
      return warn(
        'Scan Car ' +
          line.next.id[0] +
          ' (' +
          line.next.id +
          ') on the RFID reader first.',
      )
    if (!line.time) clockStart = performance.now() - 5000
    line.time = Math.max(50, line.time)
    line.load()
  } else {
    line.remove()
  }
  setGate('')
  warn()
}
async function transfer(m) {
  busy = true
  render()
  teach()
  const token = epoch
  const a = stations[m.from],
    b = stations[m.to]
  const up = (s) => poses[s + ' · Above'],
    down = (s) => poses[s + ' · Contact']
  const grip = (p, closed = false) => [
    ...p.slice(0, 3),
    poses[closed ? 'Grip closed' : 'Grip open'][3],
  ]
  const seq = [
    grip(pos),
    grip(pos),
    grip(up(a)),
    grip(down(a)),
    grip(down(a), true),
    grip(down(a), true),
    grip(up(a), true),
    grip(up(b), true),
    grip(down(b), true),
    grip(down(b)),
    grip(down(b)),
    grip(up(b)),
  ]
  try {
    for (let i = 0; i < seq.length; i++) {
      if (token !== epoch) return
      m.phase = i
      const baseMs = phases[i] * 100
      const changed = seq[i].some((v, ch) => v !== pos[ch])
      const ms = changed ? moveDuration(pos, seq[i], baseMs) : baseMs
      await go(seq[i], ms)
      if (token !== epoch) return
      if (i === 6) line.pick()
      if (i === 10) line.place()
    }
    await new Promise((resolve) => setTimeout(resolve, 1300))
    if (token !== epoch) return
    line.finish()
    line.free -= 13
    const err = inspect()
    if (err) hold(err)
  } catch (e) {
    if (token === epoch) hold(e.message)
  } finally {
    busy = false
    render()
    teach()
  }
}
setInterval(() => {
  if (!live || !running) return
  if (line.time) line.time = Math.floor((performance.now() - clockStart) / 100)
  const err = inspect()
  if (err) return hold(err)
  if (line.done) {
    running = false
    render()
    teach()
    return
  }
  if (!busy && !gate) {
    if (line.slot(5)) setGate('collect')
    else if (
      line.next &&
      !line.slot(0) &&
      (line.time >= line.loadAt || !line.time)
    )
      setGate('load')
    else {
      const m = line.dispatch()
      if (m) transfer(m)
    }
  }
  render()
  if (gate)
    $('activity').textContent =
      gate === 'load'
        ? 'Arm stationary. Load ' + line.next.id + ' at Inbound and step clear.'
        : 'Arm stationary. Remove the car from Outbound and step clear.'
}, 100)
async function waitCancelable(ms, token) {
  const end = Date.now() + ms
  while (Date.now() < end) {
    if (token !== epoch) return false
    await new Promise((r) => setTimeout(r, Math.min(100, end - Date.now())))
  }
  return token === epoch
}
function gripPose(p, closed = false) {
  return [...p.slice(0, 3), poses[closed ? 'Grip closed' : 'Grip open'][3]]
}
function setRouteStatus(text) {
  if ($('routeStatus')) $('routeStatus').textContent = text
}
function runCarRoute(car, opts = {}) {
  const legs = routes[car]
  if (!legs) return
  const neededStations = [0, ...legs.map(([s]) => s), 5]
  const neededPoses = [
    'Home',
    'Grip open',
    'Grip closed',
    ...neededStations.flatMap((s) => [
      stations[s] + ' · Above',
      stations[s] + ' · Contact',
    ]),
  ]
  if (
    !neededPoses.every((k) => validPose(poses[k])) ||
    poses['Grip open'][3] === poses['Grip closed'][3]
  )
    return warn(
      'Save or import Home, Grip open/closed, and all station poses for Car ' +
        car +
        ' first.',
    )
  if (live && (!connected || !armed))
    return warn('Connect and enable PWM first.')
  action(async () => {
    const pathLabel = [
      'Inbound',
      ...legs.map(([s]) => stations[s]),
      'Outbound',
    ].join(' → ')
    if (
      live &&
      !opts.fromRfid &&
      !(await ask(
        `Run Car ${car} automatically (${pathLabel})? Place the car at Inbound and keep the path clear.`,
      ))
    )
      return
    warn()
    const token = epoch
    const quick = $('routeDwell')?.value === 'quick'
    const above = (s) => poses[stations[s] + ' · Above']
    const contact = (s) => poses[stations[s] + ' · Contact']
    const step = async (label, target, minMs = 900) => {
      if (token !== epoch) return false
      setRouteStatus(`Car ${car} · ${label}`)
      const ms = moveDuration(pos, target, minMs)
      await go(target, ms)
      teach()
      if (!live) {
        if (!(await waitCancelable(Math.min(400, ms), token))) return false
      }
      return token === epoch
    }
    try {
      // 1. Center / current -> Home (open gripper)
      if (
        !(await step(
          'Moving to Home (open gripper)',
          gripPose(poses.Home, false),
          1200,
        ))
      )
        return
      // 2. Pick up at Inbound
      if (
        !(await step(
          'Inbound · Moving above (open)',
          gripPose(above(0), false),
          900,
        ))
      )
        return
      if (
        !(await step(
          'Inbound · Lowering to contact',
          gripPose(contact(0), false),
          900,
        ))
      )
        return
      if (
        !(await step(
          'Inbound · Closing gripper',
          gripPose(contact(0), true),
          600,
        ))
      )
        return
      if (!(await waitCancelable(live ? 300 : 100, token))) return
      if (
        !(await step(
          'Inbound · Lifting up',
          gripPose(above(0), true),
          900,
        ))
      )
        return
      // 3. Visit each station along the route:
      // Above -> Contact -> Open -> wait -> Close -> Lift up to Above
      for (const [st, sec] of legs) {
        const name = stations[st]
        if (
          !(await step(
            `${name} · Moving above`,
            gripPose(above(st), true),
            1000,
          ))
        )
          return
        if (
          !(await step(
            `${name} · Lowering to contact`,
            gripPose(contact(st), true),
            900,
          ))
        )
          return
        if (
          !(await step(
            `${name} · Opening gripper`,
            gripPose(contact(st), false),
            600,
          ))
        )
          return
        const waitSec = quick ? 2 : sec
        setRouteStatus(`Car ${car} · Processing at ${name} (${waitSec} s)...`)
        if (!(await waitCancelable(live ? waitSec * 1000 : 250, token))) return
        if (
          !(await step(
            `${name} · Closing gripper`,
            gripPose(contact(st), true),
            600,
          ))
        )
          return
        if (!(await waitCancelable(live ? 300 : 100, token))) return
        if (
          !(await step(
            `${name} · Lifting up`,
            gripPose(above(st), true),
            900,
          ))
        )
          return
      }
      // 4. Deliver to Outbound
      if (
        !(await step(
          'Outbound · Moving above',
          gripPose(above(5), true),
          1000,
        ))
      )
        return
      if (
        !(await step(
          'Outbound · Lowering to contact',
          gripPose(contact(5), true),
          900,
        ))
      )
        return
      if (
        !(await step(
          'Outbound · Opening gripper',
          gripPose(contact(5), false),
          600,
        ))
      )
        return
      if (!(await waitCancelable(live ? 300 : 100, token))) return
      if (
        !(await step(
          'Outbound · Lifting up',
          gripPose(above(5), false),
          900,
        ))
      )
        return
      // 5. Return to Home (open gripper)
      if (
        !(await step(
          'Returning to Home (open)',
          gripPose(poses.Home, false),
          1200,
        ))
      )
        return
      setRouteStatus(`Car ${car} route complete (${pathLabel}).`)
    } finally {
      if (token !== epoch) setRouteStatus(`Car ${car} route stopped.`)
    }
  })
}
document.querySelectorAll('[data-car]').forEach((b) => {
  b.onclick = () => runCarRoute(b.dataset.car)
})
if ($('runScanned'))
  $('runScanned').onclick = () => {
    const car = carForTag(tags[0])
    if (!car)
      return warn('Scan a registered Car A–D tag on the RFID reader first.')
    runCarRoute(car)
  }
if ($('autoRfid'))
  $('autoRfid').onchange = () => {
    if ($('autoRfid').checked) maybeAutoRunRfid()
  }
document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    stopHold()
    if (live && (armed || running))
      hold('Dashboard hidden. Check the cell before restarting.')
  }
})
poses = loadPoses()
settings()
compare()
render()
teach()
