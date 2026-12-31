const assert = require('node:assert/strict')
const { chromium } = require('playwright')
;(async () => {
  const b = await chromium.launch()
  try {
    const p = await b.newPage({ viewport: { width: 1380, height: 990 } })
    p.on('pageerror', console.error)
    p.on('dialog', (d) => d.accept())
    await p.goto('http://127.0.0.1:8765/')
    await p.selectOption('#speed', '60×')
    for (const r of ['FIFO', 'EDD']) {
      await p.click('#reset')
      await p.click('#' + r)
      await p.click('#start')
      await p.waitForFunction(() => line.done, null, { timeout: 10000 })
      assert.deepEqual(
        await p.evaluate(() => [rule, line.time, late(line)]),
        r === 'FIFO' ? [r, 3505, 3] : [r, 3465, 0],
      )
    }
    await p.click('[data-page=teach]')
    await p.keyboard.press('d')
    await p.keyboard.press('Enter')
    assert.match(await p.innerText('#stored'), /^1515/)
    await p.reload()
    await p.click('[data-page=teach]')
    assert.match(await p.innerText('#stored'), /^1515/)
  } finally {
    await b.close()
  }
})()
