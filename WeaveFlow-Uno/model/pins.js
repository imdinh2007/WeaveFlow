// Strip order follows the photographed boards viewed from the component side.
export function strip(p, letter, color) {
  const { g, key } = p,
    id = g.userData.id
  let keys = [],
    title = '',
    vertical = false,
    k = key
  if (id === 'bb') {
    title = 'Row ' + k.slice(1) + ' · stay left of the center gap'
    keys = [...'ABCDE'].map((letter) => letter + k.slice(1))
  } else if (id === 'uno') {
    if (k === 'USB') return ''
    if (k.startsWith('A')) {
      title = 'Analog row · left to right'
      keys = ['A0', 'A1', 'A2', 'A3', 'A4', 'A5']
    } else if (['5V', 'GND1', 'GND2'].includes(k)) {
      title = 'Power row · left to right'
      keys = ['NC', 'IOREF', 'RST', '3V3', '5V', 'GND1', 'GND2', 'VIN']
    } else if (/^D[0-7]$/.test(k)) {
      title = 'Top right · after gap'
      keys = ['D7', 'D6', 'D5', 'D4', 'D3', 'D2', 'D1', 'D0']
    } else {
      title = 'Top left · before gap'
      keys = [
        'SCL',
        'SDA',
        'AREF',
        'GND',
        'D13',
        'D12',
        'D11',
        'D10',
        'D9',
        'D8',
      ]
    }
  } else if (id === 'pca') {
    if (k.startsWith('CH ') || k === 'DC pair') return ''
    if (k.startsWith('PWM')) {
      title = 'Yellow row · first group on left'
      keys = ['PWM0', 'PWM1', 'PWM2', 'PWM3']
    } else {
      title = (k === 'RVCC' ? 'Right' : 'Left') + ' edge · count from top ↓'
      keys = ['GND', 'OE', 'SCL', 'SDA', 'VCC', 'V+']
      k = k.replace(/^R/, '')
      vertical = true
    }
  } else if (/^r[0-4]$/.test(id)) {
    title = 'Header below antenna · left to right'
    keys = ['SDA', 'SCK', 'MOSI', 'MISO', 'IRQ', 'GND', 'RST', '3V3']
  } else return ''
  return (
    '<div class="strip"><b>' +
    letter +
    ' · ' +
    g.name +
    '</b>   ' +
    title +
    '<div class="slots ' +
    (vertical ? 'vertical' : '') +
    '">' +
    keys
      .map(
        (s, i) =>
          '<div class="' +
          (s === k ? 'chosen' : '') +
          '">' +
          (vertical ? i + 1 + ' · ' : '') +
          s.replace(/GND[12]/, 'GND').replace('PWM', 'CH ') +
          (s === k ? ' ◀'.slice(vertical ? 0 : 2) : '') +
          '</div>',
      )
      .join('') +
    '</div></div>'
  )
}
