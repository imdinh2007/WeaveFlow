const stations = [
  'Inbound',
  'Paint',
  'Doors & glass',
  'Wheels',
  'Waiting slot',
  'Outbound',
]
const routes = {
  A: [
    [1, 8],
    [2, 6],
    [3, 4],
  ],
  B: [
    [2, 6],
    [3, 4],
    [1, 12],
  ],
  C: [
    [3, 8],
    [1, 10],
    [2, 6],
  ],
  D: [
    [1, 6],
    [3, 4],
  ],
}
const sample = {
  A1: 330,
  B1: 210,
  C1: 300,
  D1: 240,
  A2: 150,
  B2: 360,
  C2: 270,
  D2: 180,
}
const phases = [3, 5, 12, 7, 4, 2, 7, 15, 8, 3, 7, 7]
class Line {
  constructor(rule, deadlines = sample) {
    this.rule = rule
    this.jobs = Object.entries(deadlines).map(([id, due], index) => ({
      id,
      index,
      due: due * 10,
      route: routes[id[0]],
      step: 0,
      at: -1,
      ready: 0,
    }))
    this.jobs.sort((a, b) => this.rank(a, b))
    this.time = 0
    this.loadAt = 50
    this.free = 0
    this.moves = []
    this.log = []
  }
  rank(a, b) {
    return (
      (this.rule === 'EDD' && (a.due || Infinity) - (b.due || Infinity)) ||
      a.index - b.index
    )
  }
  get next() {
    return this.jobs.find((j) => j.at === -1)
  }
  get done() {
    return this.jobs.every((j) => j.at === 6)
  }
  get wip() {
    return this.jobs.filter((j) => (j.at > 0 && j.at < 5) || j.at === 7).length
  }
  slot(i) {
    return this.jobs.find((j) => j.at === i)
  }
  event(j, description) {
    this.log.push([this.time, j.id, description])
  }
  load() {
    const j = this.next
    if (!j || this.slot(0) || this.time < this.loadAt) return
    j.at = 0
    j.enter = this.time
    this.event(j, 'Loaded')
  }
  remove() {
    const j = this.slot(5)
    if (j) {
      j.at = 6
      this.event(j, 'Collected')
    }
  }
  pick() {
    const m = this.move
    if (!m.from) this.loadAt = this.time + 50
    m.job.at = 7
    this.event(m.job, 'Picked up at ' + stations[m.from])
  }
  place() {
    const { job: j, to } = this.move
    j.at = to
    j.ready = this.time
    if (to === 5) j.end = this.time
    else if (to !== 4) j.ready += 10 * j.route[j.step++][1]
    this.event(j, 'Delivered to ' + stations[to])
  }
  finish() {
    this.move = null
    this.free = this.time + 20
  }
  dispatch() {
    if (this.move || this.time < this.free) return
    const eligible = this.jobs.filter(
      (j) =>
        j.at >= 0 && j.at < 5 && j.ready <= this.time && (j.at || this.wip < 2),
    )
    const target = (j) => j.route[j.step]?.[0] ?? 5
    let job = eligible.find((j) => !this.slot(target(j))),
      to
    if (job) to = target(job)
    else if (!this.slot(4)) {
      job = eligible.find((j) => j.at > 0 && j.at < 4)
      to = 4
    }
    if (!job) return
    this.move = { job, from: job.at, to, start: this.time }
    this.moves.push(this.move)
    this.event(job, stations[job.at] + ' → ' + stations[to])
    return this.move
  }
  tick() {
    this.time++
    if (this.move) {
      const age = this.time - this.move.start
      if (age === 40) this.pick()
      if (age === 73) this.place()
      if (age === 80) this.finish()
    }
    if (this.slot(5) && this.time >= this.slot(5).end + 50) this.remove()
    this.load()
    this.dispatch()
  }
}
if (typeof module !== 'undefined') module.exports = { Line, sample, phases }
