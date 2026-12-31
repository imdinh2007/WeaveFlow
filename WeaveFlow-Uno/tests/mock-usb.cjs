const assert = require('node:assert/strict')
const { chromium } = require('playwright')
;(async () => {
  const b = await chromium.launch()
  try {
    const p = await b.newPage()
    p.on('pageerror', console.error)
    p.on('dialog', (d) => d.accept())
    await p.addInitScript(() => {
      let ctl
      const reply = (s) => ctl.enqueue(new TextEncoder().encode(s + '\n'))
      const fake = {
        open: async () => {},
        close: async () => {},
        readable: new ReadableStream({
          start(c) {
            ctl = c
          },
        }),
        writable: new WritableStream({
          write(bytes) {
            const cmd = new TextDecoder().decode(bytes).trim().split(' ')[0]
            if (cmd === 'SCAN') {
              for (let i = 0; i < 5; i++) reply('TAG ' + i + ' -')
              return
            }
            if (cmd === 'MOVE' && window.stall) return
            if (cmd === 'MOVE' && line.move) {
              const m = line.move
              if (m.phase === 6 && m.from !== 4)
                reply('TAG ' + inputs.indexOf(m.from) + ' -')
              if (m.phase === 9 && m.to !== 4)
                reply('TAG ' + inputs.indexOf(m.to) + ' ' + uids[m.job.id])
            }
            reply(
              {
                HELLO: 'READY 1',
                DISARM: 'OFF',
                STOP: 'STOPPED',
                PING: 'PONG',
                ARM: 'DONE',
                MOVE: 'DONE',
              }[cmd],
            )
          },
        }),
      }
      Object.defineProperty(navigator, 'serial', {
        value: { requestPort: async () => fake },
      })
      window.reply = reply
    })
    await p.goto('http://127.0.0.1:8765/')
    await p.click('#usb')
    await p.waitForFunction(() => connected && !busy)
    await p.click('[data-page=teach]')
    await p.click('#arm')
    await p.click('dialog .primary')
    await p.waitForFunction(() => armed)
    await p.evaluate(() => {
      poseNames.forEach(
        (s, i) =>
          (poses[s] = [armPose[0] + i * 10, armPose[1], armPose[2], armPose[3] + i]),
      )
      Object.keys(sample).forEach((s, i) => (uids[s] = 'AAAAAAAA'.slice(1) + i))
    })
    await p.click('[data-page=line]')
    await p.click('#start')
    await p.click('dialog .primary')
    await p.waitForFunction(() => gate === 'load')
    await p.evaluate(() => reply('TAG 0 ' + uids.A1))
    await p.click('#activity + button')
    await p.waitForFunction(() => fault || (line.slot(1) && !busy))
    assert.equal(
      await p.evaluate(() => !fault && line.slot(1)?.id === 'A1'),
      true,
    )
    await p.evaluate(() => reply('TAG 1 FFFFFFFF'))
    await p.waitForFunction(() => fault)
    assert.deepEqual(
      await p.evaluate(() => [needsOff, running, $('alert').textContent]),
      [true, false, 'Unexpected or missing tag at Paint'],
    )
    await p.click('[data-page=teach]')
    await p.click('#off')
    await p.click('dialog .primary')
    await p.waitForFunction(() => !needsOff && !busy)
    await p.click('#arm')
    await p.click('dialog .primary')
    await p.waitForFunction(() => armed && !busy)
    await p.evaluate(() => (window.stall = true))
    await p.keyboard.press('d')
    await p.waitForFunction(() => !!pending)
    await p.keyboard.press('Space')
    await p.waitForFunction(() => !busy && needsOff)
    assert.equal(await p.evaluate(() => armed), false)
  } finally {
    await b.close()
  }
})()
