// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW. The generated images are CC BY-NC-SA 4.0 (see NOTICE.md).
// Wiring diagrams for the README and the wiki: own stylized drawing of the
// modules connected by colored wires (not manufacturer photos).
//   docs/img/wiring.svg/.png     stabilizer wiring (receiver, GY-86, GPS, servos, ESC)
//   docs/img/flashing.svg/.png   first flashing via ST-Link, cable updates via USB-UART
//
//   cd tools/diagram && npm install && node wiring.mjs
// Needs Microsoft Edge or Google Chrome for the PNG export (playwright-core).
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const OUT = path.resolve(HERE, '../../docs/img');

const C = {
  v5: '#e0262b', v45: '#f28c28', v33: '#c9a227', gnd: '#222', inp: '#f2c200', out: '#2a7de1',
  scl: '#27a845', sda: '#9b4dca', pad: '#d9a520', text: '#222', board: '#1f4fa0', boardEdge: '#163a75',
};

function svgDoc(W, H, body) {
  return `<svg xmlns="http://www.w3.org/2000/svg" width="${W}" height="${H}" viewBox="0 0 ${W} ${H}" font-family="Segoe UI, Arial, sans-serif">${body}</svg>`;
}

function kit() {
  const out = [];
  const add = s => out.push(s);
  const txt = (x, y, s, o = {}) => add(`<text x="${x}" y="${y}" font-size="${o.size || 13}" fill="${o.fill || C.text}" text-anchor="${o.anchor || 'start'}"${o.bold ? ' font-weight="700"' : ''}${o.italic ? ' font-style="italic"' : ''}${o.rot ? ` transform="rotate(${o.rot} ${x} ${y})"` : ''}>${s}</text>`);
  const pts = p => p.map(q => q.join(',')).join(' ');
  // wire with a white outline so crossings stay readable
  const wire = (p, color, o = {}) => {
    add(`<polyline points="${pts(p)}" fill="none" stroke="#fff" stroke-width="${(o.w || 5) + 5}" stroke-linejoin="round" stroke-linecap="round"/>`);
    add(`<polyline points="${pts(p)}" fill="none" stroke="${color}" stroke-width="${o.w || 5}" stroke-linejoin="round" stroke-linecap="round"${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}/>`);
  };
  const dot = (x, y, color) => add(`<circle cx="${x}" cy="${y}" r="6" fill="${color}" stroke="#fff" stroke-width="2"/>`);
  const pad = (x, y, r = 7, dim = false) => add(`<circle cx="${x}" cy="${y}" r="${r}" fill="${dim ? '#7f8fb0' : C.pad}" stroke="${dim ? '#5a6a8a' : '#8a6a10'}" stroke-width="1.5"/>`);
  const box = (x, y, w, h, fill, o = {}) => add(`<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="${o.rx ?? 8}" fill="${fill}" stroke="${o.stroke || '#555'}" stroke-width="2"${o.dash ? ' stroke-dasharray="7 5"' : ''}/>`);
  const cable = (p, colors, o = {}) => colors.forEach((c, i) => {
    const q = p.map(([x, y]) => [x, y + (i - 1) * 5]);
    add(`<polyline points="${pts(q)}" fill="none" stroke="${c}" stroke-width="4" stroke-linejoin="round"${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}/>`);
  });
  const legend = (x, y, rows) => {
    box(x, y, 280, 34 + rows.length * 28, '#f6f7f9', { stroke: '#ccc' });
    txt(x + 20, y + 26, 'Wire colors', { size: 15, bold: true });
    rows.forEach(([c, label, dash], i) => {
      const yy = y + 56 + i * 28;
      add(`<line x1="${x + 20}" y1="${yy - 5}" x2="${x + 80}" y2="${yy - 5}" stroke="${c}" stroke-width="6"${dash ? ' stroke-dasharray="10 6"' : ''}/>`);
      txt(x + 95, yy, label, { size: 14 });
    });
  };
  return { out, add, txt, wire, dot, pad, box, cable, legend };
}

// ---------------------------------------------------------------- wiring
function wiring() {
  const W = 1300, H = 1180;
  const k = kit();
  const { add, txt, wire, dot, pad, box, cable } = k;
  add(`<rect width="${W}" height="${H}" fill="#fff"/>`);
  txt(40, 42, 'CRSF-PWM Stabilizer – wiring (Matek CRSF-PWM-6 with own firmware)', { size: 20, bold: true });
  txt(40, 66, 'Stylized drawing, not to scale. Pad names as printed on the board.', { size: 13, fill: '#666' });

  // ---- board, front side (headers on the left, pad columns on the right) ----
  const B = { x: 330, y: 190, w: 330, h: 500 };
  box(B.x, B.y, B.w, B.h, C.board, { stroke: C.boardEdge, rx: 10 });
  txt(B.x + B.w / 2, B.y - 14, 'Matek CRSF-PWM-6 (front side)', { anchor: 'middle', size: 15, bold: true });
  const chY = i => 230 + i * 50;
  const USE = ['CH1  aileron L', 'CH2  elevator', 'CH3  throttle (ESC)', 'CH4  rudder', 'CH5  aileron R', 'CH6  pass-through'];
  USE.forEach((u, i) => {
    [345, 365, 385].forEach(x => pad(x, chY(i), 5));
    txt(398, chY(i) + 5, u, { fill: i === 5 ? '#c4d4f4' : '#fff', size: 12 });
  });
  txt(365, chY(5) + 30, 'S  +  −', { fill: '#cfe0ff', size: 11, anchor: 'middle' });
  add(`<rect x="470" y="560" width="60" height="60" rx="4" fill="#111"/>`);
  txt(500, 595, 'G031', { fill: '#888', size: 11, anchor: 'middle' });
  const P = {
    Tx1: [575, 240], Rx1: [575, 280], '4V5a': [575, 320], Ga: [575, 360],
    Vbat: [640, 430], Curr: [640, 470], Tx2: [640, 510], Rx2: [640, 550], '4V5b': [640, 590], Gb: [640, 630],
  };
  const padLabel = n => n.replace(/[ab]$/, '').replace(/^G$/, 'G');
  Object.entries(P).forEach(([n, [x, y]]) => { pad(x, y); txt(x - 12, y + 4, padLabel(n), { anchor: 'end', fill: '#fff', size: 12 }); });

  // ---- left: servos, ESC, motor, battery ----
  const SERVO = ['#e07b00', '#d22', '#5a3a1a'], ESCW = ['#fff', '#d22', '#222'];
  const servo = (i, dash) => {
    const y = chY(i);
    box(180, y - 16, 60, 32, '#2b3a55', { stroke: '#1b2a45', rx: 4, dash });
    add(`<rect x="186" y="${y - 22}" width="10" height="44" rx="3" fill="#eee"${dash ? ' opacity=".5"' : ''}/>`);
    cable([[240, y], [338, y]], SERVO, { dash: dash ? '6 4' : '' });
  };
  [0, 1, 3, 4].forEach(i => servo(i));
  servo(5, true);
  txt(176, chY(5) + 34, 'optional', { size: 11, fill: '#666', anchor: 'end' });
  // ESC + motor + battery
  add(`<circle cx="95" cy="190" r="38" fill="#b9bec4" stroke="#666" stroke-width="3"/><circle cx="95" cy="190" r="12" fill="#777"/>`);
  txt(140, 160, 'motor', { size: 13 });
  [-8, 0, 8].forEach(o => add(`<line x1="${95 + o}" y1="228" x2="${95 + o}" y2="300" stroke="#222" stroke-width="4"/>`));
  box(45, 300, 120, 70, '#8d949b');
  txt(105, 343, 'ESC', { anchor: 'middle', size: 22, bold: true, fill: '#fff' });
  cable([[165, chY(2)], [338, chY(2)]], ESCW);
  wire([[80, 370], [80, 560]], C.gnd, { w: 8 });
  wire([[130, 370], [130, 560]], C.v5, { w: 8 });
  box(40, 560, 170, 90, '#f5d000', { stroke: '#8a7400', rx: 6 });
  txt(125, 612, 'BATTERY', { anchor: 'middle', size: 18, bold: true });
  // Vbat sensing (optional)
  wire([[190, 650], [190, 735], [700, 735], [700, 430], P.Vbat], C.v5, { w: 3, dash: '8 6' });
  txt(220, 755, 'Vbat – battery voltage sensing (optional, up to 36 V)', { size: 12 });
  // current sensor (optional)
  wire([P.Curr, [690, 470], [690, 715], [600, 715]], C.inp, { w: 3, dash: '8 6' });
  txt(595, 712, 'Curr: current sensor 0–3.3 V (optional)', { size: 12, anchor: 'end' });

  // ---- receiver ----
  const R = { x: 1060, y: 160, w: 150, h: 125 };
  box(R.x, R.y, R.w, R.h, '#16306a', { stroke: '#0e2250' });
  txt(R.x + R.w, R.y - 12, 'ELRS receiver (CRSF)', { anchor: 'end', size: 15, bold: true });
  const RP = { GND: [1072, 180], VCC: [1072, 208], RX: [1072, 236], TX: [1072, 264] };
  add(`<rect x="1150" y="190" width="38" height="38" fill="#111"/>`);
  // ---- GPS ----
  const S = { x: 1060, y: 560, w: 150, h: 130 };
  box(S.x, S.y, S.w, S.h, '#2a2a2a', { stroke: '#111' });
  add(`<rect x="1120" y="575" width="80" height="80" rx="4" fill="#d8c070"/>`);
  txt(S.x + S.w, S.y + S.h + 22, 'GPS (optional)', { anchor: 'end', size: 15, bold: true });
  const SP = { VCC: [1072, 580], GND: [1072, 608], TX: [1072, 636], RX: [1072, 664] };
  // ---- GY-86 (pads on the top edge, turned so that SDA/SCL face the board) ----
  const G = { x: 700, y: 880, w: 280, h: 110 };
  const GPADS = ['DRDY', 'INTA', 'FSYNC', 'SDA', 'SCL', 'GND', '3.3V', 'VCC_IN'];
  const MAIN = ['VCC_IN', 'GND', 'SCL', 'SDA'];
  const gPad = n => [G.x + 24 + GPADS.indexOf(n) * 33, G.y + 18];
  box(G.x, G.y, G.w, G.h, C.board, { stroke: C.boardEdge });
  txt(G.x + G.w / 2, G.y + G.h + 22, 'GY-86 (MPU-6050, HMC5883L, MS5611)', { anchor: 'middle', size: 15, bold: true });
  add(`<rect x="${G.x + 44}" y="${G.y + 64}" width="26" height="26" fill="#111"/><rect x="${G.x + 116}" y="${G.y + 62}" width="44" height="30" rx="3" fill="#ccc"/><rect x="${G.x + 202}" y="${G.y + 58}" width="38" height="38" fill="#111"/>`);
  GPADS.forEach(n => txt(gPad(n)[0], gPad(n)[1] + 24, n, { anchor: 'middle', size: 10, fill: MAIN.includes(n) ? '#fff' : '#9fb4e0', bold: MAIN.includes(n) }));
  // ---- same board, back side: below the front side, same width ----
  const K = { x: B.x, y: 800, w: B.w, h: 260 };
  box(K.x, K.y, K.w, K.h, C.board, { stroke: C.boardEdge, rx: 10 });
  txt(K.x + K.w / 2, K.y + K.h + 24, 'Matek CRSF-PWM-6 (back side)', { anchor: 'middle', size: 15, bold: true });
  const KP = { CL: [K.x + K.w - 20, K.y + 30], DA: [K.x + K.w - 20, K.y + 60] };
  Object.entries(KP).forEach(([n, [x, y]]) => txt(x - 14, y + 5, n, { anchor: 'end', fill: '#fff', size: 13, bold: true }));
  txt(K.x + K.w - 14, K.y + 90, 'I2C (no pull-ups)', { anchor: 'end', fill: '#c4d4f4', size: 11 });
  ['C', 'G', 'D', '3', 'Bt', 'Rst'].forEach((n, i) => {
    const x = K.x + 50 + i * 46, y = K.y + K.h - 40;
    pad(x, y, 7, true);
    txt(x, y - 16, n, { anchor: 'middle', fill: '#c4d4f4', size: 12 });
  });
  txt(K.x + K.w / 2, K.y + K.h - 80, 'SWD pads (ST-Link, first flashing only)', { anchor: 'middle', fill: '#c4d4f4', size: 11 });

  // ---- wires: receiver ----
  wire([P.Ga, [1000, 360], [1000, RP.GND[1]], RP.GND], C.gnd);
  wire([P['4V5a'], [975, 320], [975, RP.VCC[1]], RP.VCC], C.v45);
  wire([P.Tx1, [950, 240], [950, RP.RX[1]], RP.RX], C.out);
  wire([RP.TX, [1025, 264], [1025, 280], P.Rx1], C.inp);
  txt(700, 232, 'CRSF: channels, telemetry, parameters', { size: 11 });
  // ---- wires: GY-86 power from the 4V5 / G wires of UART2 ----
  wire([[gPad('VCC_IN')[0], 590], gPad('VCC_IN')], C.v45);
  wire([[gPad('GND')[0], 630], gPad('GND')], C.gnd);
  // ---- wires: I2C to the back side ----
  wire([gPad('SCL'), [gPad('SCL')[0], KP.CL[1]], KP.CL], C.scl);
  wire([gPad('SDA'), [gPad('SDA')[0], KP.DA[1]], KP.DA], C.sda);
  // ---- wires: GPS ----
  wire([P.Gb, [1000, 630], [1000, SP.GND[1]], SP.GND], C.gnd);
  wire([P['4V5b'], [980, 590], [980, SP.VCC[1]], SP.VCC], C.v45);
  wire([P.Tx2, [1030, 510], [1030, SP.RX[1]], SP.RX], C.out, { dash: '' });
  wire([SP.TX, [1015, 636], [1015, 550], P.Rx2], C.inp);
  // ---- device pads on top of the wires ----
  dot(gPad('VCC_IN')[0], 590, C.v45);
  dot(gPad('GND')[0], 630, C.gnd);
  Object.entries(RP).forEach(([n, [x, y]]) => { pad(x, y); txt(x + 14, y + 4, n, { fill: '#fff', size: 12 }); });
  Object.entries(SP).forEach(([n, [x, y]]) => { pad(x, y); txt(x + 14, y + 4, n, { fill: '#fff', size: 12 }); });
  GPADS.forEach(n => pad(...gPad(n), 6, !MAIN.includes(n)));
  [...Object.values(P), ...Object.values(KP)].forEach(([x, y]) => pad(x, y));

  k.legend(30, 800, [[C.v5, '5 V (BEC of the ESC)'], [C.v45, '4V5 pad (5 V − 0.3 V)'], [C.gnd, 'GND (common ground)'],
    [C.inp, 'signal into the board'], [C.out, 'signal out of the board'], [C.scl, 'I2C SCL'], [C.sda, 'I2C SDA']]);
  const notes = [
    'Power: the board has no regulator. 5 V comes from the BEC of the ESC through the CH3 connector (middle pins = 5 V rail).',
    'Receiver, GY-86 (VCC_IN, own 3.3 V regulator) and GPS are powered from the 4V5 pads – check their rated voltage.',
    'GPS and the USB-UART adapter share UART2 (Tx2/Rx2): connect only one of them. Without GPS, UART2 is the debug/flash port.',
  ];
  notes.forEach((n, i) => txt(40, 1120 + i * 20, n, { size: 12.5 }));
  return { W, H, svg: svgDoc(W, H, k.out.join('')) };
}

// ---------------------------------------------------------------- flashing
function flashing() {
  const W = 1300, H = 640;
  const k = kit();
  const { add, txt, wire, pad, box } = k;
  add(`<rect width="${W}" height="${H}" fill="#fff"/>`);
  txt(40, 42, 'Flashing – first time via ST-Link (SWD), updates via USB-UART or from the transmitter', { size: 20, bold: true });

  // ---- left: ST-Link to the back side ----
  txt(40, 90, 'A) First flashing: ST-Link V2 → SWD pads on the back side', { size: 15, bold: true });
  const K = { x: 360, y: 150, w: 220, h: 300 };
  box(K.x, K.y, K.w, K.h, C.board, { stroke: C.boardEdge, rx: 10 });
  txt(K.x + K.w / 2, K.y + K.h + 24, 'Matek CRSF-PWM-6 (back side)', { anchor: 'middle', size: 14, bold: true });
  const SW = {};
  ['C', 'G', 'D', '3', 'Bt', 'Rst'].forEach((n, i) => {
    SW[n] = [K.x + 26, K.y + 40 + i * 34];
    txt(K.x + 44, K.y + 45 + i * 34, n, { fill: ['Bt', 'Rst'].includes(n) ? '#9fb4e0' : '#fff', size: 14, bold: !['Bt', 'Rst'].includes(n) });
  });
  [['DA', K.x + 140], ['CL', K.x + 180]].forEach(([n, x]) => { pad(x, K.y + 120, 6, true); txt(x, K.y + 145, n, { anchor: 'middle', fill: '#9fb4e0', size: 12 }); });
  const T = { x: 60, y: 160, w: 170, h: 200 };
  box(T.x, T.y, T.w, T.h, '#d8d8d8', { stroke: '#777' });
  txt(T.x + T.w / 2, T.y - 12, 'ST-Link V2', { anchor: 'middle', size: 15, bold: true });
  const TP = { SWCLK: [T.x + T.w - 16, 200], GND: [T.x + T.w - 16, 240], SWDIO: [T.x + T.w - 16, 280], '3.3V': [T.x + T.w - 16, 320] };
  wire([TP.SWCLK, [300, 200], [300, SW.C[1]], SW.C], C.out);
  wire([TP.GND, [290, 240], [290, SW.G[1]], SW.G], C.gnd);
  wire([TP.SWDIO, [280, 280], [280, SW.D[1]], SW.D], C.sda);
  wire([TP['3.3V'], [270, 320], [270, SW['3'][1]], SW['3']], C.v33);
  Object.entries(TP).forEach(([n, [x, y]]) => { pad(x, y); txt(x - 14, y + 5, n, { anchor: 'end', size: 13, bold: true }); });
  Object.entries(SW).forEach(([n, [x, y]]) => pad(x, y, 7, ['Bt', 'Rst'].includes(n)));
  const a = [
    'C = SWCLK, D = SWDIO, G = GND, 3 = 3.3 V from the ST-Link',
    '(nothing else connected). Bt and Rst stay free.',
    'Unlocking (RDP 1 → 0) erases the whole flash, including',
    'the original Matek bootloader and firmware – no way back.',
    'Then write mstab-X.Y.Z-stlink.bin at 0x08000000',
    'and power-cycle the board.',
  ];
  a.forEach((s, i) => txt(40, 520 + i * 19, s, { size: 13, fill: i >= 2 && i <= 3 ? '#b02020' : C.text, bold: i >= 2 && i <= 3 }));

  // ---- right: USB-UART to Tx2/Rx2 ----
  txt(680, 90, 'B) Updates over the cable: USB-UART adapter → UART2', { size: 15, bold: true });
  const F = { x: 980, y: 150, w: 220, h: 300 };
  box(F.x, F.y, F.w, F.h, C.board, { stroke: C.boardEdge, rx: 10 });
  txt(F.x + F.w / 2, F.y + F.h + 24, 'Matek CRSF-PWM-6 (front side)', { anchor: 'middle', size: 14, bold: true });
  const FP = {};
  ['G', '4V5', 'Rx2', 'Tx2', 'Curr', 'Vbat'].forEach((n, i) => {
    FP[n] = [F.x + 26, F.y + 60 + i * 36];
    txt(F.x + 44, F.y + 65 + i * 36, n, { fill: ['G', 'Rx2', 'Tx2'].includes(n) ? '#fff' : '#9fb4e0', size: 14, bold: ['G', 'Rx2', 'Tx2'].includes(n) });
  });
  const U = { x: 690, y: 170, w: 170, h: 150 };
  box(U.x, U.y, U.w, U.h, '#c0392b', { stroke: '#7b241c' });
  txt(U.x + U.w / 2, U.y - 12, 'USB-UART (3.3 V levels)', { anchor: 'middle', size: 15, bold: true });
  const UP = { GND: [U.x + U.w - 16, 210], TX: [U.x + U.w - 16, 250], RX: [U.x + U.w - 16, 290] };
  wire([UP.GND, [930, 210], [930, FP.G[1]], FP.G], C.gnd);
  wire([UP.TX, [915, 250], [915, FP.Rx2[1]], FP.Rx2], C.inp);
  wire([UP.RX, [900, 290], [900, FP.Tx2[1]], FP.Tx2], C.out);
  Object.entries(UP).forEach(([n, [x, y]]) => { pad(x, y); txt(x - 14, y + 5, n, { anchor: 'end', size: 13, bold: true, fill: '#fff' }); });
  Object.entries(FP).forEach(([n, [x, y]]) => pad(x, y, 7, !['G', 'Rx2', 'Tx2'].includes(n)));
  const b = [
    'Board powered as usual (5 V via the servo rail). Disconnect the GPS:',
    'it uses the same UART2. Then:  python tools/iobl.py --port COMx',
    '--enter flash mstab-X.Y.Z.bin --go',
    'C) Without any cable: copy mstab-X.Y.Z.bin to /FIRMWARE on the',
    'SD card of the transmitter and run the Tools script msfw (ELRS link).',
  ];
  b.forEach((s, i) => txt(680, 520 + i * 19, s, { size: 13, bold: i === 3 }));
  return { W, H, svg: svgDoc(W, H, k.out.join('')) };
}

fs.mkdirSync(OUT, { recursive: true });
const { chromium } = await import('playwright-core');
let br;
for (const channel of ['msedge', 'chrome']) { try { br = await chromium.launch({ channel }); break; } catch { /* next */ } }
if (!br) throw new Error('Microsoft Edge or Google Chrome is needed for the PNG export');
for (const [name, d] of [['wiring', wiring()], ['flashing', flashing()]]) {
  fs.writeFileSync(path.join(OUT, name + '.svg'), d.svg);
  const p = await br.newPage({ viewport: { width: d.W, height: d.H }, deviceScaleFactor: 1.5 });
  await p.setContent(`<html><body style="margin:0">${d.svg}</body></html>`);
  await p.screenshot({ path: path.join(OUT, name + '.png'), clip: { x: 0, y: 0, width: d.W, height: d.H } });
  await p.close();
  console.log(`docs/img/${name}.svg, docs/img/${name}.png`);
}
await br.close();
