const colors = {
  A: ['#e1eeff', '#2863bb'],
  B: ['#ffe6e7', '#c0414b'],
  C: ['#fff2ca', '#916000'],
  D: ['#dcf6eb', '#14785b'],
}
// Physical left-to-right arc order on the mat:
// Wheels -> Doors & glass -> Paint -> Inbound -> Waiting slot (Buffer) -> Outbound
const arcOrder = [3, 2, 1, 0, 4, 5]
const points = [
  [458, 68], // 0: Inbound
  [302, 68], // 1: Paint
  [156, 104], // 2: Doors & glass
  [84, 221], // 3: Wheels
  [593, 107], // 4: Buffer (Waiting slot)
  [669, 221], // 5: Outbound
]
function cell(line) {
  const m = line.move,
    target = m ? (m.job.at === m.from ? m.from : m.to) : -1
  const [x, y] = points[target] || [463, 174]
  const path = arcOrder.map((i) => points[i].join(',')).join(' ')
  const pads = points
    .map(([a, b], i) => {
      const j = line.slot(i),
        active = i === target,
        c = active ? '#6352dc' : '#cbd1e4'
      const detail = j
        ? j.id +
          ' · ' +
          (j.ready > line.time
            ? Math.ceil((j.ready - line.time) / 10) + 's'
            : 'Ready')
        : active
          ? 'Moving'
          : i === 4
            ? 'Standby'
            : 'Empty'
      return `<g transform="translate(${a},${b})">
   <rect x="-57" y="-31" width="114" height="76" rx="13" fill="#dbe0ee"/>
   <rect x="-57" y="-37" width="114" height="76" rx="13" fill="${j ? colors[j.id[0]][0] : 'white'}" stroke="${c}" stroke-width="${active ? 3 : 1.4}"${i === 4 && !j && !active ? ' stroke-dasharray="6 4"' : ''}/>
   <text y="-10" font-weight="650">${stations[i]}</text>
   <text y="13" font-size="13" fill="${j ? colors[j.id[0]][1] : '#717994'}">${detail}</text>
   <rect x="-13" y="29" width="26" height="4" rx="2" fill="${j ? '#2eb990' : c}"/></g>`
    })
    .join('')
  const joint = (a, b, r) =>
    `<circle cx="${a}" cy="${b}" r="${r}" fill="#f7f8ff" stroke="#37375a" stroke-width="4"/><circle cx="${a}" cy="${b}" r="${r * 0.59}" fill="url(#metal)" stroke="#a2a7c4" stroke-width="2"/><circle cx="${a}" cy="${b}" r="4" fill="#5344c7"/>`
  const link = (a, b, u, v, w) =>
    [
      [w + 5, '#343552'],
      [w, 'url(#metal)'],
      [w * 0.46, '#6754e5'],
    ]
      .map(
        ([width, color]) =>
          `<path d="M${a} ${b}L${u} ${v}" stroke="${color}" stroke-width="${width}" stroke-linecap="round"/>`,
      )
      .join('')
  const elbow = 375 + (x < 375 ? 1 : -1) * 49,
    tipX = 375 + (x - 375) * 0.68,
    tipY = 239 + (y - 239) * 0.68
  const angle = (Math.atan2(tipY - 166, tipX - elbow) * 180) / Math.PI
  return `<svg viewBox="0 0 750 350" text-anchor="middle" font-size="15" fill="#232945" role="img" aria-label="Schematic of six stations and arm transfer">
 <defs><linearGradient id="metal" x2="0" y2="1"><stop stop-color="white"/><stop offset="1" stop-color="#bbc4de"/></linearGradient></defs>
 <polyline points="${path}" stroke="#c7c8e1" fill="none" stroke-width="3" stroke-dasharray="6 6"/>
 ${m ? `<path d="M${points[m.from]} Q375 340 ${points[m.to]}" stroke="#705ae6" fill="none" stroke-width="3" stroke-dasharray="6 5"/>` : ''}
 ${pads}
 <ellipse cx="377" cy="300" rx="87" ry="20" fill="#e3e5f3"/>
 <path d="M308 270v20a67 21 0 0 0 134 0v-20" fill="#393854"/>
 <ellipse cx="375" cy="270" rx="67" ry="21" fill="url(#metal)" stroke="#363552" stroke-width="3"/>
 <rect x="339" y="230" width="72" height="46" rx="14" fill="#5950c8" stroke="#363552" stroke-width="4"/>
 ${link(375, 241, elbow, 166, 34)}${joint(375, 240, 23)}
 ${link(elbow, 166, tipX, tipY, 22)}${joint(elbow, 166, 19)}
 <g transform="translate(${tipX},${tipY}) rotate(${angle})"><path d="M0 0l19 -13h15m-34 13l19 13h15" stroke="#333653" stroke-width="6" stroke-linecap="round" fill="none"/></g>
 ${joint(tipX, tipY, 11)}
 <text x="375" y="338" font-size="12" fill="#676e86" letter-spacing="2">ARM 01</text></svg>`
}
