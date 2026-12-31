const assert = require('node:assert/strict')
const { Line, sample, phases } = require('./engine')
assert.equal(
  phases.reduce((a, b) => a + b),
  80,
)
for (const [rule, time, moves, late] of [
  ['FIFO', 3505, 33, 3],
  ['EDD', 3465, 32, 0],
]) {
  const l = new Line(rule)
  while (!l.done && l.time < 5000) {
    l.tick()
    assert(l.wip <= 2)
    for (let i = 0; i < 6; i++)
      assert(l.jobs.filter((j) => j.at === i).length <= 1)
    if (l.move) assert([l.move.job, undefined].includes(l.slot(l.move.to)))
  }
  assert(l.done)
  assert.equal(l.time, time)
  assert.equal(l.moves.length, moves)
  assert.equal(l.jobs.filter((j) => j.end > j.due).length, late)
  assert(l.jobs.every((j) => j.step === j.route.length))
}
assert.deepEqual(
  new Line('EDD', { ...sample, A1: 0, B1: 1, C1: 1 }).jobs.map((j) => j.id),
  ['B1', 'C1', 'A2', 'D2', 'D1', 'C2', 'B2', 'A1'],
)
console.log('Schedule regression tests passed')
