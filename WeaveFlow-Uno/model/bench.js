import { strip } from './pins.js'
import * as T from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { GLTFExporter } from 'three/addons/exporters/GLTFExporter.js'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'
const $ = (id) => document.getElementById(id),
  view = $('view')
const scene = new T.Scene(),
  camera = new T.OrthographicCamera(-1, 1, 1, -1, 1, 3000)
const renderer = new T.WebGLRenderer({ alpha: true, antialias: true })
renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
view.prepend(renderer.domElement)
const controls = new OrbitControls(camera, renderer.domElement)
controls.maxPolarAngle = Math.PI * 0.485
controls.minZoom = 0.28
controls.maxZoom = 12
scene.add(new T.HemisphereLight(0xffffff, 0xc4d0eb, 1.85))
const light = new T.DirectionalLight(0xfff7ed, 2.05)
light.position.set(-120, 240, 96)
scene.add(light)
const grid = new T.GridHelper(1600, 160, 0xb9c9de, 0xb9c9de)
grid.material.transparent = true
grid.material.opacity = 0.36
grid.position.y = -3
scene.add(grid)
const V = (x, y, z) => new T.Vector3(x, y, z)
const black = 0x202635,
  steel = 0xaeb7c7,
  gold = 0xe2a646,
  blue = 0x0068c0,
  white = 0xeaf1fc
const red = '#df2d43',
  gnd = '#283449',
  sda = '#009681',
  scl = '#ecaf0b',
  sig = '#ff7d19'
const joints = ['Base', 'Shoulder', 'Elbow', 'Gripper']
const stations = ['Inbound', 'Paint', 'Doors & glass', 'Wheels', 'Outbound']
const readerKeys = ['SDA', 'SCK', 'MOSI', 'MISO', 'IRQ', 'GND', 'RST', '3V3']
function buildScene(starter) {
  const world = new T.Group()
  const materials = new Map(),
    boards = {},
    pin = {},
    shadow = []
  let g, paper, ctx
  function material(c) {
    if (c.isMaterial) return c
    if (!materials.has(c))
      materials.set(
        c,
        new T.MeshStandardMaterial({
          color: c,
          roughness: 0.55,
          metalness: c === steel || c === gold ? 0.45 : 0.05,
        }),
      )
    return materials.get(c)
  }
  function add(geo, c, x, y, z) {
    const obj = new T.Mesh(geo, material(c))
    obj.position.set(x, y, z)
    g.add(obj)
    return obj
  }
  function box(x, y, z, w, h, d, c) {
    return add(new T.BoxGeometry(w, h, d), c, x, y, z)
  }
  function cyl(x, y, z, r, h, c) {
    return add(new T.CylinderGeometry(r, r, h, 32), c, x, y, z)
  }
  function label(s, x, z, size = 2, color = 'white', a = 0) {
    ctx.save()
    ctx.translate(x, z)
    ctx.rotate(a)
    ctx.fillStyle = color
    ctx.font = 'bold ' + size * 12 + 'px Arial,sans-serif'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'middle'
    ctx.scale(1 / 12, 1 / 12)
    ctx.fillText(s, 0, 0)
    ctx.restore()
  }
  function trace(x, z, u, v, width = 0.25, c = '#ffffff45') {
    ctx.strokeStyle = c
    ctx.lineWidth = width
    ctx.beginPath()
    ctx.moveTo(x, z)
    ctx.lineTo(u, v)
    ctx.stroke()
  }
  function board(id, name, x, z, w, d, color, h = 2) {
    if (id === 'uno') x = -90
    if (id === 'pca') x = 92
    g = new T.Group()
    g.name = name
    boards[id] = g
    world.add(g)
    g.position.set(x, 0, z)
    g.userData = { id, w, d, h }

    box(0, h / 2, 0, w, h, d, color)
    paper = document.createElement('canvas')
    paper.width = w * 10
    paper.height = d * 10
    ctx = paper.getContext('2d')
    ctx.scale(10, 10)
    ctx.translate(w / 2, d / 2)
    ctx.fillStyle = '#' + color.toString(16).padStart(6, '0')
    ctx.fillRect(-w / 2, -d / 2, w, d)
    const tex = new T.CanvasTexture(paper)
    tex.colorSpace = T.SRGBColorSpace
    tex.anisotropy = 4
    add(
      new T.PlaneGeometry(w, d),
      new T.MeshBasicMaterial({ map: tex, side: T.DoubleSide }),
      0,
      h + 0.025,
      0,
    ).rotation.x = -Math.PI / 2
    const sh = new T.Mesh(
      new T.PlaneGeometry(w + 5, d + 5),
      new T.MeshBasicMaterial({
        color: 0x4b5f7a,
        transparent: true,
        opacity: 0.12,
      }),
    )
    sh.rotation.x = -Math.PI / 2
    sh.position.set(x + 1, -2.5, z + 1)
    shadow.push([sh, g])
  }
  function terminal(key, x, z, y = 7) {
    const p = g.position.clone().add(V(x, y, z))
    pin[g.userData.id + '.' + key] = { p, g, key }
  }
  function socket(k, x, z, c = black, y = 2) {
    box(x, y + 2.5, z, 3, 5, 3, c)
    box(x, y + 5.04, z, 1.68, 0.1, 1.68, 0x090c18)
    terminal(k, x, z, y + 5)
  }
  function post(k, x, z, c) {
    box(x, 3, z, 2.8, 2, 2.8, c)
    box(x, 6, z, 0.8, 5, 0.8, gold)
    terminal(k, x, z, 8.5)
  }
  function chip(x, z, w, d, count = 9) {
    box(x, 3.2, z, w, 2.2, d, black)
    for (let a of [-1, 1])
      for (let i = 0; i < count; i++)
        box(
          x + a * (w / 2 + 0.6),
          2.45,
          z + ((i - (count - 1) / 2) * d) / count,
          1.6,
          0.7,
          0.45,
          steel,
        )
    cyl(x - w / 2 + 1, 4.32, z - d / 2 + 1, 0.36, 0.08, steel)
  }
  function cap(x, z, r = 3) {
    cyl(x, 6, z, r, 8, black)
    cyl(x, 10.1, z, r * 0.92, 0.25, steel)
    box(x, 10.24, z, r * 1.45, 0.1, 0.25, black)
  }
  function hole(x, z) {
    cyl(x, 2.1, z, 2, 0.14, steel)
    cyl(x, 2.2, z, 1.38, 0.1, 0x141d33)
  }
  function smd(x, z) {
    box(x, 2.5, z, 2.6, 0.8, 1.1, steel)
    box(x, 2.55, z, 1.5, 1, 1.12, black)
  }
  function screw(k, x, z, c = 0x168460, h = 2) {
    box(x, h + 3, z, 5.7, 6, 6, c)
    cyl(x, h + 6.1, z, 1.95, 0.4, steel)
    box(x, h + 6.35, z, 2.75, 0.1, 0.45, black)
    terminal(k, x, z, h + 6.5)
  }
  board('uno', 'Uno R3', -59, 30, 91, 68, blue)
  for (let i = 0; i < 18; i++) {
    const x = 40 - i * 3.38 - (i >= 8 ? 2 : 0),
      k = i < 14 ? 'D' + i : ['GND', 'AREF', 'SDA', 'SCL'][i - 14]
    socket(k, x, -30)
    label(k, x, -24, 1.85, 'white', -Math.PI / 2)
    if (i < 14) trace(x, -21, x * 0.38, -6)
  }
  for (let [j, k] of [
    'NC',
    'IOREF',
    'RST',
    '3V3',
    '5V',
    'GND1',
    'GND2',
    'VIN',
    'A0',
    'A1',
    'A2',
    'A3',
    'A4',
    'A5',
  ].entries()) {
    const x = 40 - (13 - j) * 3.4 - (j < 8 ? 3 : 0)
    socket(k, x, 30)
    label(k.startsWith('GND') ? 'GND' : k, x, 24, 1.82, 'white', -Math.PI / 2)
  }
  label('POWER', -1, 18.5, 2)
  label('ANALOG IN', 31, 18.5, 2)
  label('UNO R3', 23, -11, 5)
  label('DIGITAL', 24, -17, 2)
  for (const [x, z] of [
    [-27, -30],
    [40, -17],
    [-28, 30],
    [41, 21],
  ])
    hole(x, z)
  box(-40, 9, -14, 19, 14, 16, steel)
  box(-49.6, 9, -14, 0.5, 10, 12, black)
  box(-50, 9, -14, 0.8, 4, 7, white)
  terminal('USB', -50, -14, 9)
  box(-39, 8, 21, 17, 12, 11, black)
  cyl(-46, 8, 21, 5.6, 6, black).rotation.z = Math.PI / 2
  cyl(-49.1, 8, 21, 3.6, 0.2, 0x090b10).rotation.z = Math.PI / 2
  chip(9, 4, 12, 12, 14)
  chip(-18, -2, 7, 11, 8)
  cap(-24, 20, 4)
  cap(-14, 20, 4)
  box(-24, 4, -14, 11, 4, 4, steel)
  box(26, 4, 5, 10, 4, 4, steel)
  box(-37, 4, -29, 7, 4, 7, steel)
  cyl(-37, 7, -29, 2.5, 2, 0xdf2a3a)
  for (let i = 0; i < 6; i++)
    post('ICSP' + i, 36 + (i % 2) * 3, 3 + Math.floor(i / 2) * 3, black)
  for (let i = 0; i < 6; i++) {
    smd(-8, -18 + i * 4)
    smd(-31, 1 + i * 2)
  }
  board('pca', 'PCA9685', 53, 30, 94, 42, 0x075370)
  for (let x of [-43, 43]) for (let z of [-17, 17]) hole(x, z)
  for (let [i, k] of ['GND', 'OE', 'SCL', 'SDA', 'VCC', 'V+'].entries()) {
    const z = -10 + i * 4
    box(-45, 4, z, 3, 4, 3, black)
    box(-50, 4, z, 8, 0.9, 0.9, gold)
    terminal(k, -54, z, 4)
    label(k, -40, z, 1.85)
    label(k, 39, z, 1.72)
    cyl(44, 2.18, z, 1.35, 0.2, gold)
    cyl(44, 2.32, z, 0.83, 0.2, black)
    terminal('R' + k, 44, z, 2.4)
  }
  chip(0, -0.5, 8, 17, 14)
  cap(-29, -12, 5)
  label('V1246', -18, -18, 1.7)
  label('POWER', -15, -14.8, 1.7)
  box(-15, 2.65, -12, 3.6, 1.2, 1.8, 0xf1dfac)
  label('V+', -8.4, -16, 2.2)
  label('GND', 9.6, -16, 2.05)
  for (const [x, role] of [
    [-3, 'DC positive'],
    [3, 'DC return'],
  ]) {
    screw(role, x, -17)
    box(x, 5, -20, 3.9, 3.7, 0.22, black)
    terminal(role, x, -20, 5)
  }
  terminal('DC pair', 0, -17, 8.5)
  label('PCA9685', -20, -2, 3.1)
  label('16 × PWM', -20, 2, 1.9)
  for (let i = 0; i < 16; i++) {
    const x = -35 + i * 4.05 + Math.floor(i / 4) * 3
    for (let [j, c] of [0xf2c30e, 0xc72c38, black].entries())
      post(['PWM', 'V+', 'GND'][j] + i, x, 10 + j * 3.85, c)
    label(i, x, 6.3, 2)
    if (i > 9) {
      smd(x, -10)
      smd(x, -6)
    }
  }
  label('PWM', 0, 10, 1.55)
  label('V+', 0, 14, 1.6)
  label('GND', 0, 18, 1.5)
  label('A0   A1   A2   A3   A4   A5', 26, -15, 1.52)
  if (!starter) {
    joints.forEach((s, i) => {
      const mini = i === 3,
        w = mini ? 25 : 36,
        h = mini ? 17 : 24
      board(
        's' + i,
        s,
        [-45, 12, 69, 125][i],
        123,
        w,
        22,
        mini ? 0x1958c5 : 0x242838,
        h,
      )
      box(0, h - 4, 0, w + 10, 2, 13, mini ? 0x2467d2 : black)
      for (const a of [-1, 1])
        cyl(a * (w / 2 + 3), h - 2.9, 0, 1.35, 0.4, steel)
      cyl(-w / 2 + 9, h + 2, 0, 8, 4, mini ? 0x3881d3 : black)
      cyl(-w / 2 + 9, h + 5, 0, 4, 3, gold)
      box(-w / 2 + 12, h + 7, 0, 5, 2, 28, white).rotation.y = 0.27
      label(s, w / 2 - 7, 4, mini ? 2 : 2.6)
      label(mini ? 'SG90' : 'MG946R', w / 2 - 7, 7, 2, '#ffc35a')
      for (let j = 0; j < 3; j++) {
        box(-4 + j * 4, 6, -12, 3.9, 4, 3, black)
        terminal(['PWM', '+', '−'][j], -4 + j * 4, -13.5, 6)
      }
    })
    board('ps', '5 V supply', 188, 34, 39, 62, 0x191e28, 16)
    ctx.fillStyle = '#354151'
    ctx.fillRect(-15, -20, 30, 40)
    label('AC ADAPTER', 0, -14, 3.5)
    label('OUTPUT', 0, -5, 2.7)
    label('5 V DC', 0, 2, 5)
    label('6 A', 0, 10, 4)
    box(0, 8, -32, 7, 7, 4, black)
    for (let i = 0; i < 4; i++) box(0, 8, -34 - i * 1.1, 6, 6, 0.7, black)
    terminal('DC pair', 0, -37, 8)
    stations.forEach((name, i) => {
      board('r' + i, name, -144 + 72 * i, -72, 55, 74, 0x103e83)
      for (const x of [-23, 23]) for (const z of [-32, 5]) hole(x, z)
      for (let j = 0; j < 5; j++)
        ctx.strokeRect(
          -26 + j * 0.85,
          -35 + j * 0.85,
          52 - j * 1.7,
          38 - j * 1.7,
        )
      label('RFID-RC522', 0, -28, 3.3, 'white', Math.PI)
      for (let r = 4; r <= 16; r += 3)
        for (let a of [0, Math.PI]) {
          ctx.strokeStyle = '#e2eff9'
          ctx.lineWidth = 0.42
          ctx.beginPath()
          ctx.arc(0, -14, r, a - 0.81, a + 0.81)
          ctx.stroke()
        }
      cyl(0, 2.13, -14, 0.75, 0.12, white)
      chip(0, 16, 7, 7, 8)
      box(-19, 3.4, 23, 4, 3, 12, steel)
      for (let j = -3; j <= 3; j++) {
        smd(j * 4, 6)
        smd(j * 4, 24)
      }
      readerKeys.forEach((k, j) => {
        const x = -15.75 + j * 4.5
        post(k, x, 34, black)
        label(k === '3V3' ? '3.3V' : k, x, 29, 1.47)
      })
    })
    board('pc', 'Laptop USB', -183, 16, 39, 22, 0x8392a9, 4)
    label('USB', -4, 0, 4)
    box(17, 6, 0, 9, 7, 14, steel)
    terminal('USB', 22, 0, 6)
  }
  {
    board('bb', 'Breadboard', 0, 30, 57, 70, 0xf5f6f8, 4)
    ctx.fillStyle = '#ced4df'
    ctx.fillRect(-1.6, -35, 3.2, 70)
    const colors = { 2: '#bec7d8', 4: '#ffd467', 6: '#75e5ca', 8: '#ffa7a8' }
    for (let row = 1; row <= 12; row++) {
      const z = -26 + 4.8 * (row - 1)
      const fill = colors[row]
      if (fill) {
        ctx.fillStyle = fill
        ctx.fillRect(-23, z - 2, 20, 4)
      }
      label(String(row), -26, z, 2.6, '#16314e')
      for (const [i, k] of [...'ABCDEFGHIJ'].entries()) {
        const x = i < 5 ? -21 + i * 4 : 5 + 4 * (i - 5)
        if (row === 1) label(k, x, -31, 2.5, '#183249')
        ctx.fillStyle = '#959fb2'
        ctx.fillRect(x - 1.36, z - 1.36, 2.72, 2.72)
        ctx.fillStyle = '#202f42'
        ctx.fillRect(x - 0.98, z - 0.98, 1.96, 1.96)
        terminal(k + row, x, z, 4.1)
      }
    }
  }
  // Merge small parts by material to reduce draw calls on laptop GPUs.
  for (const b of Object.values(boards)) {
    const groups = new Map()
    for (const m of b.children) {
      if (m.material.map) continue
      m.updateMatrix()
      if (!groups.has(m.material)) groups.set(m.material, [])
      groups.get(m.material).push(m)
    }
    for (const [mat, list] of groups) {
      const geo = mergeGeometries(
        list.map((m) => m.geometry.applyMatrix4(m.matrix)),
      )
      b.remove(...list)
      b.add(new T.Mesh(geo, mat))
    }
  }
  const chapters = [],
    wireList = []
  function chapter(title, intro, note, ids = []) {
    chapters.push({ title, intro, note, ids, wires: [] })
  }
  function lead(path, color, radius) {
    return new T.Mesh(
      new T.TubeGeometry(new T.CatmullRomCurve3(path), 64, radius, 10),
      new T.MeshStandardMaterial({ color, roughness: 0.48 }),
    )
  }
  function cable(a, b, tube, c, desc, group = 0) {
    const ch = chapters.at(-1)
    tube.name = [a, b].map(({ g, key }) => g.name + ' ' + key).join(' to ')
    world.add(tube)
    const w = { a, b, tube, desc, group, c, chapter: chapters.length - 1 }
    wireList.push(w)
    ch.wires.push(w)
  }
  function wire(from, to, c, desc, group = 0, r = 0.78) {
    const a = pin[from],
      b = pin[to],
      ch = chapters.at(-1),
      idx = ch.wires.length
    const h = 12 + Math.min(29, a.p.distanceTo(b.p) * 0.15) + (idx % 4) * 2.1
    const start = a.p.clone(),
      end = b.p.clone(),
      d = end.clone().sub(start)
    const lift = (p, t) => p.clone().add(V(0, t, 0))
    const mid = start.clone().lerp(end, 0.5)
    mid.y = h + 5
    let path = [
      start,
      lift(start, 4),
      lift(start, 8).addScaledVector(d, 0.12),
      mid,
      lift(end, 8).addScaledVector(d, -0.12),
      lift(end, 4),
      end,
    ]
    if (a.key === 'USB')
      path = [
        start,
        start.clone().add(V(9, 0, 0)),
        end.clone().add(V(-9, 0, 0)),
        end,
      ]
    if (b.g === boards.pca && b.key[0] !== 'R')
      path.splice(-2, 2, end.clone().add(V(-5, 0, 0)), end)
    cable(a, b, lead(path, c, r), c, desc, group)
  }
  function servoPlug(i) {
    const plug = new T.Group()
    const channel = pin['pca.V+' + i]
    const motor = pin['s' + i + '.+']
    const shell = new T.Mesh(new T.BoxGeometry(3.4, 5, 10.8), material(black))
    shell.position.copy(channel.p)
    shell.position.y = 7.2
    plug.add(shell)
    for (let j = 0; j < 3; j++) {
      const signal = ['PWM', 'V+', 'GND'][j]
      const p = pin['pca.' + signal + i].p
      const q = pin['s' + i + '.' + ['PWM', '+', '−'][j]].p
      const lane = j - 1
      const h = 18 + (3 - i) * 3
      const path = [
        p.clone().add(V(0, 1, 0)),
        V(p.x, h - 3, p.z),
        V(p.x + lane * 1.3, h, 54 + lane * 2),
        V(p.x * 0.68 + q.x * 0.32, h + 1, 69 + lane * 1.6),
        V(p.x * 0.28 + q.x * 0.72, h - 3, 84 + lane * 1.2),
        V(q.x, 8, 100),
        q,
      ]
      const core = lead(path, [sig, red, '#54362d'][j], 0.88)
      core.name = 'CH ' + i + ' ' + signal
      plug.add(core)
    }
    cable(
      { ...motor, key: 'plug' },
      { ...channel, key: 'CH ' + i },
      plug,
      sig,
      'Fit the ' +
        joints[i].toLowerCase() +
        ' ' +
        (i === 3 ? 'SG90' : 'MG946R') +
        ' plug over all three pins of channel ' +
        i +
        '. Count from CH 0 on the left. Check the servo pinout before fitting.',
    )
  }
  function powerCable() {
    const pair = new T.Group()
    const end = pin['pca.DC pair']
    const split = V(112, 12, -11)
    const sleeve = lead(
      [
        pin['ps.DC pair'].p,
        V(185, 9, -12),
        V(172, 12, -13),
        V(144, 12, -12),
        split,
      ],
      '#222b3a',
      2.05,
    )
    sleeve.name = 'Adapter DC output lead'
    pair.add(sleeve)
    for (const [x, r, len] of [
      [153, 3.7, 10],
      [142, 4.1, 11],
      [161, 2.8, 5],
      [134, 2.8, 5],
    ]) {
      const barrel = new T.Mesh(
        new T.CylinderGeometry(r, r, len, 24),
        material(black),
      )
      barrel.rotation.z = Math.PI / 2
      barrel.position.set(x, 12, -12)
      pair.add(barrel)
    }
    // Cable colours denote electrical functions. Only measurement identifies the actual leads.
    for (const [lane, color, key, name] of [
      [-1, red, 'DC positive', 'Verified positive (+5 V) • left V+'],
      [1, '#202431', 'DC return', 'Verified negative (0 V) • right GND'],
    ]) {
      const tip = pin['pca.' + key].p
      const core = lead(
        [
          split.clone().add(V(0, 0, lane)),
          V(101, 11, -10 + lane * 2.8),
          V(tip.x + 1.2, 8, -3 + lane * 1.4),
          V(tip.x, 5, 4),
          tip,
        ],
        color,
        1.16,
      )
      core.name = name
      pair.add(core)
    }
    cable(
      pin['ps.DC pair'],
      end,
      pair,
      '#405375',
      'Unplug USB and the adapter. Insert each verified wire into its own opening on the outer face of the green block. Tighten the screws from above. Check for loose strands. Stop if you cannot confirm polarity.',
    )
  }
  {
    const ids = ['uno', 'bb', 'pca']
    chapter(
      'Plain breadboard',
      'Use four male-to-male jumpers from the Uno to column A and four male-to-female jumpers from column E to the driver. The colored strips mark connected holes on a standard breadboard.',
      'Unplug USB before wiring. Leave the external supply, servos, readers and green terminal disconnected.',
      ids,
    )
    const links = [
      [
        'GND',
        'GND',
        2,
        gnd,
        'Use the GND beside D13.',
        'Use the top pin of the six-pin left header.',
      ],
      [
        '5V',
        'VCC',
        8,
        red,
        'Use the Uno POWER row, not VIN.',
        'Use VCC, fifth from the top. Leave V+ empty.',
      ],
      [
        'A4',
        'SDA',
        6,
        sda,
        'Use the next-to-last ANALOG IN socket.',
        'SDA is fourth from the top.',
      ],
      [
        'A5',
        'SCL',
        4,
        scl,
        'Use the last ANALOG IN socket.',
        'SCL is third from the top.',
      ],
    ]
    for (const [a, b, row, color, left, right] of links) {
      wire(
        'uno.' + a,
        'bb.A' + row,
        color,
        left + ' Insert the other end in A' + row + '.',
        0,
        0.68,
      )
      wire(
        'bb.E' + row,
        'pca.' + b,
        color,
        'E' + row + ' shares a metal strip with A' + row + '. ' + right,
        0,
        0.68,
      )
    }
    if (starter)
      chapter(
        'Check before USB',
        'Check all four rows against your printed pin labels. A through E must connect within each numbered row. Never cross the center gap. The colored shading is a guide only.',
        'This only powers the driver logic. After checking for shorts, connect USB to the Uno. With the project firmware installed, use Connect Uno. Leave PWM disabled. Reader faults are expected with no readers.',
        ids,
      )
  }
  if (!starter) {
    chapter(
      'USB logic test',
      'Check the four breadboard rows before plugging in the laptop. The Uno supplies the PCA9685 logic through VCC.',
      'Disconnect the 5 V servo supply, all servo plugs and all five readers. Keep PWM disabled.',
      ['uno', 'bb', 'pca', 'pc'],
    )
    wire(
      'pc.USB',
      'uno.USB',
      '#405375',
      'After checking for shorts, plug a USB data cable into the Uno. With the firmware installed, select Connect Uno in the dashboard. Reader faults are expected while readers are unplugged.',
      0,
      2,
    )
    chapter(
      'Four servo plugs',
      'Unplug USB and the 5 V supply. Each motor has one three-wire plug. Fit it vertically across the yellow, red and black rows of one numbered channel.',
      'Signal goes toward the chip, red to the middle V+ row, brown or black to GND at the board edge. Verify the markings on your parts. Leave servo power off.',
      ['pca', 's0', 's1', 's2', 's3'],
    )
    joints.forEach((_, i) => servoPlug(i))
    chapter(
      'Servo power · check first',
      'Face the board as pictured, with the servo pins at the bottom. The left terminal beside POWER is V+ (positive). The right terminal is GND (negative).',
      'The model uses red for positive and black for negative. Have your teacher verify the 5 V output and both wires with a meter. Keep the bare tips apart and unplug all power before wiring.',
      ['ps', 'pca'],
    )
    powerCable()
    chapter(
      'RFID · leave unplugged',
      'The Uno sends 5 V signals. The RC522 uses 3.3 V. A plain breadboard only joins wires. It cannot lower the voltage, and the Uno’s 3.3 V pin is limited to 50 mA.',
      'Keep all five readers disconnected until you have adequate regulated 3.3 V power and SPI level conversion. Manual teaching works without RFID. Automatic operation requires all five readers.',
      ['r0', 'r1', 'r2', 'r3', 'r4'],
    )
    chapter(
      'Arm wiring plan',
      'The Uno controls the PCA9685 through the breadboard. Four plugs carry signals and power to the arm. The adapter feeds the green block directly. See step 4 for the V1246 terminal photo.',
      'Keep power off until you verify adapter wire polarity with a meter and check the load ratings. The five RFID readers stay unplugged because they need 3.3 V power and signal conversion.',
      Object.keys(boards),
    )
  }
  return { world, boards, shadow, wireList, chapters }
}
const scenes = new Map(),
  progress = new Map()
let starter, world, boards, shadow, wireList, chapters, last
let ch = 0,
  group = 0,
  selected = null,
  visible = [],
  current = [],
  labels = [],
  hide = false,
  dirty = true

const partTitles = {
  ps: 'Adapter · 5 V DC · 6 A',
  pc: 'Laptop USB',
  pca: 'PCA9685',
}
const partTitle = (b) => partTitles[b.userData.id] || b.name
function endName(p) {
  const { g, key: k } = p,
    id = g.userData.id
  if (id === 'bb') return 'Hole ' + k
  if (k === 'DC pair') return id === 'ps' ? 'Adapter lead' : 'Green terminal'
  if (id === 'pca')
    return 'PCA ' + k.replace('RVCC', 'right VCC').replace('PWM', 'CH ')
  if (id === 'pc') return 'Laptop'
  if (id === 'ps' || id === 'reg')
    return (id === 'ps' ? 'Servo' : 'RFID') + ' supply ' + k
  if (id.startsWith('s'))
    return joints[+id[1]] + ' ' + k.replace('PWM', 'signal')
  return partTitle(g) + ' ' + k.replace(/GND[12]/, 'GND').replace('3V3', '3.3V')
}
function button(el, title, fn, active = false) {
  const b = document.createElement('button')
  b.textContent = title
  b.onclick = fn
  if (active) b.className = 'on'
  $(el).append(b)
  return b
}
function switchMode(useBreadboard) {
  if (useBreadboard === starter) return
  if (world) {
    progress.set(starter, [ch, group, selected])
    scene.remove(world, ...shadow.map(([mesh]) => mesh))
  }
  starter = useBreadboard
  if (!scenes.has(starter)) scenes.set(starter, buildScene(starter))
  ;({ world, boards, shadow, wireList, chapters } = scenes.get(starter))
  scene.add(world, ...shadow.map(([mesh]) => mesh))
  last = chapters.length - 1
  $('parts').textContent = starter ? 'What you need' : 'Parts & pins'
  $('parts').onclick = starter ? starterParts : parts
  $('all').textContent = starter ? 'All wires' : 'Overview'
  $('breadMode').setAttribute('aria-pressed', String(starter))
  $('fullMode').setAttribute('aria-pressed', String(!starter))
  $('chap').innerHTML = chapters
    .map(
      (s, i) =>
        '<option value="' +
        i +
        '">' +
        (i === last ? '' : i + 1 + '. ') +
        s.title +
        '</option>',
    )
    .join('')
  show(...(progress.get(starter) || [starter ? 0 : last]))
}
$('chap').onchange = (e) => show(+e.target.value)
function show(n, j = 0, w = null) {
  ch = n
  group = j
  selected = w
  const section = chapters[n],
    full = n === last
  current = section.wires.filter((t) => t.group === group)
  visible = full ? wireList : current
  const pieces = new Set([
    ...section.ids.map((id) => boards[id]),
    ...visible.flatMap((t) => [t.a.g, t.b.g]),
  ])
  for (const b of Object.values(boards))
    b.visible = w ? b === w.a.g || b === w.b.g : pieces.has(b)
  for (const [s, b] of shadow) s.visible = b.visible
  for (const t of wireList) {
    t.tube.visible = visible.includes(t) && (!w || w === t)
  }
  $('chap').value = n
  $('progress').textContent = full
    ? starter
      ? 'USB CHECK  ·  8 JUMPERS'
      : 'ARM PLAN  ·  5 READERS OFFLINE'
    : 'CHAPTER ' + (n + 1) + ' OF ' + last
  $('title').textContent = section.title
  $('intro').textContent = section.intro
  $('note').textContent = section.note
  for (const id of ['tabs', 'wires', 'detail', 'focus', 'help', 'strips'])
    $(id).replaceChildren()
  const choices = []
  choices.forEach((name, i) =>
    button('tabs', name, () => show(n, i), i === group),
  )
  for (const t of current) {
    const el = button('wires', '', () =>
      show(ch, group, t === selected ? null : t),
    )
    el.className = t === w ? 'active' : ''
    el.innerHTML =
      '<i style="background:' +
      t.c +
      '"></i><span>' +
      endName(t.a) +
      '</span><em>↔</em><span>' +
      endName(t.b) +
      '</span>'
  }
  if (w) {
    $('detail').innerHTML =
      '<h2>' +
      endName(w.a) +
      ' ↔ ' +
      endName(w.b) +
      '</h2><p>' +
      w.desc +
      '</p>'
    $('strips').innerHTML = strip(w.a, 'A', w.c) + strip(w.b, 'B', w.c)
    button('focus', 'Zoom A', () => frame([w.a.g], w.a.p))
    button('focus', 'Zoom B', () => frame([w.b.g], w.b.p))
    if (!starter && n === 3)
      button('focus', 'Top close-up', () =>
        frame([boards.pca], V(92, 6, 9), true),
      )
    button('focus', 'Both ends', () => frame([w.a.g, w.b.g, w.tube]))
  } else if (!full && current.length)
    $('detail').innerHTML =
      '<p>Choose a wire to isolate it and zoom in on either pin.</p>'
  if (!starter && n === 2) {
    $('strips').innerHTML =
      '<h2>First four channels</h2><div class="headers">' +
      ['PWM', 'V+', 'GND']
        .map(
          (key, j) =>
            '<strong>' +
            key +
            '</strong>' +
            joints
              .map(
                (name, i) =>
                  '<button aria-label="' +
                  name +
                  ' ' +
                  key +
                  '" data-channel="' +
                  i +
                  '" class="row' +
                  j +
                  (w === current[i] ? ' chosen' : '') +
                  '">CH ' +
                  i +
                  '</button>',
              )
              .join(''),
        )
        .join('') +
      '</div><p class="edge">Outer edge of PCA9685</p>'
    $('strips')
      .querySelectorAll('button')
      .forEach(
        (el) => (el.onclick = () => show(n, 0, current[+el.dataset.channel])),
      )
  }
  if (!starter && n === 3) {
    $('tabs').innerHTML = terminalPhoto()
    $('strips').innerHTML =
      '<table><tr><th>Verified DC output</th><th>Green block</th></tr><tr><td>Positive (+5 V)</td><td>Left · V+</td></tr><tr><td>Negative (0 V)</td><td>Right · GND</td></tr></table><p>Keep the Uno ground jumper. Keep motor current off the breadboard and Uno. Verify peak load, board, cable and terminal ratings, overload protection and a reachable disconnect before power-up.</p><a href="https://www.nznelectronics.co.nz/apps/nzn/doc/pca9685-16-channel-servo-driver/46287731228768" target="_blank" rel="noopener">V1246 pinout and power guide</a>'
  }
  if (!starter && n === 4) {
    $('help').innerHTML =
      '<h2>Firmware reference only</h2><p>SDA on each reader is its SPI select pin. Buffer has no reader.</p>'
    stations.forEach((name, i) => {
      const b = button('wires', name + ' · RC522 · select D' + (i + 2), () =>
        frame([boards['r' + i]]),
      )
      b.title = 'Zoom in'
    })
  }
  if (full && starter)
    $('wires').innerHTML =
      '<table><tr><th>Uno</th><th>Row</th><th>PCA9685</th></tr><tr><td>GND</td><td>A2 ↔ E2</td><td>GND</td></tr><tr><td>5V</td><td>A8 ↔ E8</td><td>VCC</td></tr><tr><td>A4</td><td>A6 ↔ E6</td><td>SDA</td></tr><tr><td>A5</td><td>A4 ↔ E4</td><td>SCL</td></tr></table>'
  if (full)
    for (let i = 0; i < last; i++)
      button('wires', i + 1 + '. ' + chapters[i].title, () => show(i))
  $('prev').disabled = n === 0 && !w
  $('prev').onclick = () => {
    if (w) {
      const idx = current.indexOf(w)
      show(ch, group, current[idx - 1])
    } else if (group) show(ch, group - 1)
    else show(n - 1)
  }
  $('next').textContent = full
    ? 'Begin guide →'
    : !w && current.length
      ? 'First wire →'
      : w && w !== current.at(-1)
        ? 'Next wire →'
        : n + 1 === last
          ? starter
            ? 'Check wiring →'
            : 'Overview →'
          : 'Next chapter →'
  $('next').onclick = () => {
    if (full) show(0)
    else if (!current.length) show(n + 1)
    else if (!w) show(ch, group, current[0])
    else if (w !== current.at(-1))
      show(ch, group, current[current.indexOf(w) + 1])
    else if (group + 1 < choices.length) show(ch, group + 1)
    else show(n + 1)
  }
  $('panel').scrollTop = 0
  if (innerWidth <= 880 && scrollY > 0) window.scrollTo(0, view.offsetTop)
  labels = []
  if (w)
    labels = [w.a, w.b].map((p, i) => ({
      p: p.p,
      text: (i ? 'B · ' : 'A · ') + endName(p),
      fn: () => frame([p.g], p.p),
    }))
  else
    for (const b of pieces) {
      const { id, d, h } = b.userData
      const dest =
        id === 'ps'
          ? 3
          : /^s[0-3]$/.test(id)
            ? 2
            : /^r[0-4]$/.test(id)
              ? 4
              : id === 'pc'
                ? 1
                : 0
      const below = dest === 2 || dest === 3
      labels.push({
        p: b.position
          .clone()
          .add(
            V(
              id === 'pca' && !starter ? (n === 3 ? -26 : 26) : 0,
              h,
              (below ? 1 : -1) * d * 0.5,
            ),
          ),
        text:
          partTitle(b) +
          (dest === 4 ? ' · off' : dest === 2 ? ' · CH ' + id[1] : ''),
        offline: dest === 4,
        fn: () => (full ? show(dest) : frame([b])),
        down: below,
      })
    }
  $('labels').replaceChildren()
  for (const l of labels) {
    l.el = button('labels', l.text, l.fn)
    l.el.className = 'pin' + (w ? ' point' : l.offline ? ' offline' : '')
  }
  if (w) frame([w.a.g, w.b.g, w.tube])
  else frame()
}
let centered
function frame(items, point, top = false) {
  const width = view.clientWidth,
    height = view.clientHeight
  centered = { items, point, top }
  const bounds = new T.Box3()
  if (point) bounds.setFromCenterAndSize(point, V(51, 28, 40))
  else {
    for (const b of items || Object.values(boards).filter((b) => b.visible))
      bounds.expandByObject(b)
    if (!items)
      for (const t of visible) if (t.tube.visible) bounds.expandByObject(t.tube)
  }
  const size = bounds.getSize(new T.Vector3()),
    center = bounds.getCenter(new T.Vector3())
  const extent = Math.max(
    (((size.x + size.z * 0.095 + 16) * height) / width) * 1.1,
    ((size.z + size.y * 0.52 + 18) * height) / Math.max(100, height - 118),
  )
  const aspect = width / height
  camera.left = (-extent * aspect) / 2
  camera.right = -camera.left
  camera.top = extent / 2
  camera.bottom = -camera.top
  camera.zoom = 1
  camera.updateProjectionMatrix()
  controls.target.copy(center)
  camera.position.copy(center).add(top ? V(0, 650, 0.01) : V(31, 630, 266))
  controls.update()
  dirty = true
}
function project() {
  $('labels').hidden = hide
  $('leaders').style.display = hide ? 'none' : 'block'
  if (hide) return
  const W = view.clientWidth,
    H = view.clientHeight,
    spots = []
  let svg = ''
  for (const l of labels) {
    const v = l.p.clone().project(camera),
      x = ((v.x + 1) * W) / 2,
      y = ((1 - v.y) * H) / 2
    l.el.hidden = x < 0 || x > W || y < 0 || y > H
    if (l.el.hidden) continue
    const w = l.el.offsetWidth,
      h = l.el.offsetHeight
    const left = Math.min(W - w - 4, Math.max(4, x - w / 2))
    let top
    const delta = selected ? 69 : ch === last ? 17 : 30
    for (const a of [0, -1, 1, -2, 2, -3, 3]) {
      top = Math.min(
        H - h - 8,
        Math.max(56, y - h / 2 + (l.down ? delta : -delta) + a * (h + 4)),
      )
      if (
        !spots.some(
          (s) =>
            s.left < left + w + 3 &&
            s.left + s.w > left - 3 &&
            Math.abs(top - s.top) < h + 3,
        )
      )
        break
    }
    spots.push({ left, top, w })
    Object.assign(l.el.style, { left: left + 'px', top: top + 'px' })
    if (selected)
      svg +=
        '<path d="M' +
        x +
        ' ' +
        y +
        ' L' +
        (left + w / 2) +
        ' ' +
        (top + h / 2) +
        '" stroke="#425374" stroke-width="1.4"/><circle cx="' +
        x +
        '" cy="' +
        y +
        '" r="' +
        (selected ? 6 : 3.5) +
        '" stroke="white" stroke-width="2" fill="' +
        (selected ? selected.c : '#384369') +
        '"/>'
  }
  $('leaders').innerHTML = svg
}
$('toggle').onclick = () => {
  hide = !hide
  $('toggle').textContent = hide ? 'Show labels' : 'Hide labels'
  dirty = true
}
$('all').onclick = () => show(last)
$('fit').onclick = () => frame()
$('top').onclick = () => frame(centered.items, centered.point, true)
for (const [id, z] of [
  ['plus', 1.3],
  ['minus', 1 / 1.3],
])
  $(id).onclick = () => {
    camera.zoom = T.MathUtils.clamp(camera.zoom * z, 0.28, 12)
    camera.updateProjectionMatrix()
    dirty = true
  }
let down
renderer.domElement.addEventListener(
  'pointerdown',
  (e) => (down = [e.clientX, e.clientY]),
)
renderer.domElement.addEventListener('pointerup', (e) => {
  if (
    !down ||
    Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4 ||
    e.button
  )
    return
  const ray = new T.Raycaster(),
    r = view.getBoundingClientRect()
  ray.setFromCamera(
    {
      x: ((e.clientX - r.left) / r.width) * 2 - 1,
      y: 1 - ((e.clientY - r.top) / r.height) * 2,
    },
    camera,
  )
  const hit = ray.intersectObjects(
    visible.map((t) => t.tube).filter((t) => t.visible),
    true,
  )[0]
  if (hit) {
    const t = visible.find(
      (t) => t.tube === hit.object || t.tube === hit.object.parent,
    )
    show(t.chapter, t.group, t)
  }
})
controls.addEventListener('change', () => (dirty = true))
new ResizeObserver(() => {
  renderer.setSize(view.clientWidth, view.clientHeight)
  frame()
}).observe(view)
function draw() {
  if (dirty) {
    renderer.render(scene, camera)
    project()
    dirty = false
  }
  requestAnimationFrame(draw)
}
$('glb').onclick = async () => {
  const exportStarter = starter
  const el = $('glb')
  el.disabled = true
  el.textContent = 'Saving…'
  try {
    const data = await new GLTFExporter().parseAsync(world, {
      binary: true,
      onlyVisible: false,
    })
    const a = document.createElement('a')
    a.href = URL.createObjectURL(
      new Blob([data], { type: 'model/gltf-binary' }),
    )
    a.download = exportStarter ? 'Uno-breadboard.glb' : 'WeaveFlow-wiring.glb'
    a.click()
    setTimeout(() => URL.revokeObjectURL(a.href), 5000)
  } catch (e) {
    alert(e.message)
  } finally {
    el.textContent = 'Save GLB'
    el.disabled = false
  }
}
function popup(html) {
  $('content').innerHTML = html
  $('popup').showModal()
  $('popup').scrollTop = 0
}
function terminalPhoto() {
  return `<div class="powerPhoto"><img src="data:image/jpeg;base64,PHOTO_v1246" alt="V1246 seen from above with POWER on the left of the green block and the servo headers along the bottom">
  <svg viewBox="0 0 1280 800" aria-hidden="true">
    <g fill="none" stroke-width="10" stroke-linecap="round">
      <path stroke="#ff626e" d="M475 196H590L670 314"/><circle stroke="#ff626e" cx="688" cy="345" r="31"/>
      <path stroke="#fff" d="M965 196H846L772 314"/><circle stroke="white" cx="754" cy="345" r="31"/>
    </g>
    <g font-family="Arial,sans-serif" font-weight="bold" font-size="52" text-anchor="middle" fill="white">
      <rect fill="#b41f37" x="110" y="146" width="390" height="100" rx="23"/>
      <text x="305" y="214">Left · V+</text>
      <rect fill="#15243b" x="913" y="146" width="350" height="100" rx="23"/>
      <text x="1088" y="214">Right · GND</text>
    </g>
  </svg></div>`
}
$('pics').onclick = () =>
  popup(`<h1>Match your boards</h1><p>Use printed pin names if your revision differs. The models enlarge small features for clarity.</p>
<h2>Uno R3</h2><img src="data:image/png;base64,PHOTO_uno"><p>USB on the left. A4 and A5 are the two analog sockets furthest right.</p>
<h2>PCA9685 · V1246</h2>${terminalPhoto()}<p>Yellow is PWM, red is V+, black is GND. For the USB test leave the green block and servo headers empty. For the arm plan verify the terminal markings on your actual board.</p>
<h2>RC522</h2><img src="data:image/png;base64,PHOTO_rc"><p>Left to right with header below the antenna: SDA, SCK, MOSI, MISO, IRQ, GND, RST, 3.3V.</p>`)
function parts() {
  popup(
    `<h1>Parts on your bench</h1><h2>Connect for the USB test</h2><p>Uno R3, a plain breadboard, PCA9685, four male-to-male jumpers, four male-to-female jumpers and a USB data cable.</p><table><tr><th>Uno</th><th>Breadboard</th><th>PCA9685</th></tr><tr><td>GND</td><td>A2 to E2</td><td>GND</td></tr><tr><td>5V</td><td>A8 to E8</td><td>VCC</td></tr><tr><td>A4</td><td>A6 to E6</td><td>SDA</td></tr><tr><td>A5</td><td>A4 to E4</td><td>SCL</td></tr></table><h2>Check before connecting</h2><table><tr><th>Hardware</th><th>Before connecting</th></tr><tr><td>3 MG946R, 1 SG90 and 5 V / 6 A supply</td><td>CH 0 base, CH 1 shoulder, CH 2 elbow, CH 3 gripper. Check the green terminal polarity and verify a protected power path rated for the load. Never route motor current through the breadboard.</td></tr><tr><td>5 RC522 readers</td><td>Provide adequate 3.3 V power and compatible signal levels first.</td></tr></table>`,
  )
}
const starterParts = () =>
  popup(
    '<h1>USB logic check</h1><p>Uno R3, PCA9685 with a soldered side header, plain breadboard, USB data cable and eight jumpers. No breadboard supply module is needed.</p><p>The model shows the first twelve rows. Verify your own board has five linked holes A–E per row. Leave the long side rails unused.</p><p>With four male-to-female leads you can also skip the breadboard entirely. Connect GND to GND, 5V to VCC, A4 to SDA and A5 to SCL.</p><p>Keep servo power disconnected. The breadboard cannot provide 3.3 V or translate reader signals.</p>',
  )
function syncMode() {
  switchMode(
    location.hash === '#breadboard' ||
      (!location.hash && document.body.hasAttribute('data-starter')),
  )
  if (location.hash === '#power') show(3)
}
$('breadMode').onclick = () => {
  location.hash = 'breadboard'
}
$('fullMode').onclick = () => {
  if (!starter) show(last)
  location.hash = 'project'
}
window.addEventListener('hashchange', syncMode)
syncMode()
$('loading').remove()
draw()
