// node --test scripts/tests/*.test.js  — the wiring workspace's Bill of Materials helpers.
const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');

const W = require(path.join(__dirname, '../../web/assets/js/wiring-bom.js'));

const pins = n => [{ edge: 'left', pins: Array.from({ length: n }, (_, i) => ({ name: 'P' + i, type: 'io' })) }];
const pico = { id: 'pico', name: 'Pico', family: 'Microcontroller', headers: pins(4) };
const led = { id: 'led', name: 'LED', headers: pins(2) };
const motor = { id: 'tt-motor', name: 'TT Motor', headers: [] };

test('placeholder ids come from the row name', () => {
  assert.equal(W.placeholderId('M3 Screws (x4)'), 'row-m3-screws-x4');
  assert.equal(W.placeholderId('Café Résumé'), 'row-cafe-resume');
  assert.equal(W.placeholderId('***'), 'row-part');
});

test('a placeholder part has no pins and draws its name', () => {
  const p = W.placeholderPart('Big <red> button');
  assert.equal(p.id, 'row-big-red-button');
  assert.equal(W.hasPins(p), false);
  const svg = decodeURIComponent(p.imageData.replace(/^data:image\/svg\+xml;charset=utf-8,/, ''));
  assert.match(svg, /Big &lt;red&gt; button/);
  assert.match(svg, /Not linked/);
});

test('a catalog part with no pins and no photo gets the card', () => {
  const m = W.withFallbackImage(motor);
  assert.notEqual(m, motor);
  assert.match(decodeURIComponent(m.imageData), /No pins in the catalog yet/);
  assert.equal(W.withFallbackImage(led), led);
  const photo = { ...motor, imageData: 'https://x/y.png' };
  assert.equal(W.withFallbackImage(photo), photo);
});

test('entries: every row once, with its state', () => {
  const rows = [
    { name: 'Pico', slug: 'pico' },
    { name: 'LED', slug: 'led' },
    { name: 'LED again', slug: 'led' },
    { name: 'TT Motor', slug: 'tt-motor' },
    { name: 'Gaffer tape', slug: null },
    { name: 'Gone', slug: 'not-in-catalog' },
  ];
  const robot = { board: 'pico', parts: [{ id: 'led', lib: 'kevsrobots', part: 'led' }, { id: 'row-gaffer-tape', lib: W.BOM_LIB, part: 'row-gaffer-tape' }], connections: [] };
  const defs = new Map([['pico', pico], ['led', led], ['tt-motor', motor]]);
  const e = W.entries(rows, robot, defs);
  assert.deepEqual(e.map(x => x.name), ['Pico', 'LED', 'TT Motor', 'Gaffer tape', 'Gone']);
  assert.equal(e[0].isTheBoard, true);
  assert.equal(e[0].onCanvas, true);
  // Two rows for the LED: two wanted, one placed.
  assert.deepEqual([e[1].qty, e[1].placed, e[1].left, e[1].onCanvas], [2, 1, 1, false]);
  assert.equal(e[2].pins, false);
  assert.equal(e[2].onCanvas, false);
  assert.equal(e[3].linked, false);
  assert.equal(e[3].lib, W.BOM_LIB);
  assert.equal(e[3].onCanvas, true);
  assert.equal(e[4].def, null);
});

test('relink swaps a placeholder in place and drops its wires', () => {
  const robot = {
    parts: [
      { id: 'row-motor', lib: W.BOM_LIB, part: 'row-motor', label: 'Motor', x: 10, y: 20 },
      { id: 'led', lib: 'kevsrobots', part: 'led' },
    ],
    connections: [{ id: 'w1', from: 'led.P0#0', to: 'row-motor.X#0' }, { id: 'w2', from: 'led.P1#1', to: 'board.GND#3' }],
  };
  const next = W.relink(robot, W.BOM_LIB, 'row-motor', 'kevsrobots', 'tt-motor', 'TT Motor');
  assert.deepEqual(next.parts[0], { id: 'row-motor', lib: 'kevsrobots', part: 'tt-motor', label: 'TT Motor', x: 10, y: 20 });
  assert.equal(next.parts[1], robot.parts[1]);
  assert.deepEqual(next.connections.map(c => c.id), ['w2']);
  assert.equal(W.relink(robot, W.BOM_LIB, 'row-nothing', 'kevsrobots', 'x'), robot);
});

test('entries count copies against the Qty', () => {
  const servo = { id: 'sg90', name: 'SG90', headers: pins(3) };
  const rows = [
    { name: 'SG90', slug: 'sg90', qty: 4 },
    { name: 'TT Motor', slug: 'tt-motor', qty: 2 },
    { name: 'Wheels', slug: null, qty: 4 },
    { name: 'LED', slug: 'led', qty: 1 },
  ];
  const at = (id, lib, part) => ({ id, lib, part });
  const robot = { parts: [
    at('sg90', 'kevsrobots', 'sg90'), at('sg902', 'kevsrobots', 'sg90'),
    at('tt-motor', 'kevsrobots', 'tt-motor'),
    at('row-wheels', W.BOM_LIB, 'row-wheels'),
    at('led', 'kevsrobots', 'led'), at('led2', 'kevsrobots', 'led'),
  ], connections: [] };
  const e = W.entries(rows, robot, new Map([['sg90', servo], ['tt-motor', motor], ['led', led]]));
  const pick = x => [x.qty, x.placed, x.left, x.onCanvas];
  assert.deepEqual(pick(e[0]), [4, 2, 2, false]);
  // Cards: one is enough to be done, but the Qty still allows more.
  assert.deepEqual(pick(e[1]), [2, 1, 1, true]);
  assert.deepEqual(pick(e[2]), [4, 1, 3, true]);
  // More than the Qty.
  assert.deepEqual(pick(e[3]), [1, 2, 0, true]);
  assert.deepEqual(W.overQty(e), [{ slug: 'led', name: 'LED', qty: 1, placed: 2 }]);
  // No Qty (or nonsense) is one.
  assert.equal(W.entries([{ name: 'LED', slug: 'led', qty: 'x' }], { parts: [] }, new Map())[0].qty, 1);
  // The board counts as one placed.
  const b = W.entries([{ name: 'Pico', slug: 'pico', qty: 2 }], { board: 'pico', parts: [] }, new Map([['pico', pico]]))[0];
  assert.deepEqual(pick(b), [2, 1, 1, false]);
});

test('copyLabels numbers copies of a part', () => {
  const empty = { parts: [], connections: [] };
  assert.deepEqual(W.copyLabels(empty, 'kevsrobots', 'sg90', 'SG90', 1), { robot: empty, labels: ['SG90'] });
  assert.deepEqual(W.copyLabels(empty, 'kevsrobots', 'sg90', 'SG90', 3).labels, ['SG90 1', 'SG90 2', 'SG90 3']);
  // The plain first copy becomes "SG90 1".
  const one = { parts: [{ id: 'sg90', lib: 'kevsrobots', part: 'sg90', label: 'SG90' }, { id: 'led', lib: 'kevsrobots', part: 'led', label: 'LED' }] };
  const r = W.copyLabels(one, 'kevsrobots', 'sg90', 'SG90', 2);
  assert.deepEqual(r.labels, ['SG90 2', 'SG90 3']);
  assert.equal(r.robot.parts[0].label, 'SG90 1');
  assert.equal(r.robot.parts[1], one.parts[1]);
  assert.equal(one.parts[0].label, 'SG90');
  // Gaps are filled; renamed copies are left alone; odd characters in names.
  const gaps = { parts: [
    { id: 'a', lib: 'l', part: 'p', label: 'M (x) 1' },
    { id: 'b', lib: 'l', part: 'p', label: 'M (x) 3' },
    { id: 'c', lib: 'l', part: 'p', label: 'Left wheel' },
  ] };
  const g = W.copyLabels(gaps, 'l', 'p', 'M (x)', 2);
  assert.equal(g.robot, gaps);
  assert.deepEqual(g.labels, ['M (x) 2', 'M (x) 4']);
});

test('relink numbers several copies', () => {
  const robot = { parts: [
    { id: 'a', lib: W.BOM_LIB, part: 'row-servo', label: 'Servo 1' },
    { id: 'b', lib: W.BOM_LIB, part: 'row-servo', label: 'Servo 2' },
  ], connections: [] };
  const next = W.relink(robot, W.BOM_LIB, 'row-servo', 'kevsrobots', 'sg90', 'SG90');
  assert.deepEqual(next.parts.map(p => p.label), ['SG90 1', 'SG90 2']);
});

test('linkedSince finds placeholders whose row is linked now', () => {
  const robot = { parts: [
    { id: 'a', lib: W.BOM_LIB, part: 'row-tt-motor' },
    { id: 'b', lib: W.BOM_LIB, part: 'row-tt-motor' },
    { id: 'c', lib: W.BOM_LIB, part: 'row-tape' },
  ], connections: [] };
  const rows = [{ name: 'TT motor', slug: 'tt-motor' }, { name: 'Tape', slug: null }];
  assert.deepEqual(W.linkedSince(robot, rows), [{ from: 'row-tt-motor', slug: 'tt-motor', name: 'TT motor' }]);
});

test('a pin-less part takes its photo’s shape', () => {
  const holder = { id: 'holder', name: '18650 holder', headers: [], imageData: 'x.jpg' };
  const wide = W.fitToPhoto(holder, 800, 400);
  assert.equal(wide.aspect, 2);
  assert.equal(wide.dimensions, undefined);
  // A real width is kept, the height follows the photo.
  const sized = W.fitToPhoto(Object.assign({}, holder, { dimensions: { width: 77, height: 77 } }), 800, 400);
  assert.deepEqual(sized.dimensions, { width: 77, height: 38.5 });
  assert.equal(sized.aspect, 2);
  // No size read, or pins placed already: unchanged.
  assert.equal(W.fitToPhoto(holder, 0, 0), holder);
  const led = { id: 'led', headers: pins(2), aspect: 0.6 };
  assert.equal(W.fitToPhoto(led, 800, 400), led);
});

test('switchPart keeps the wires whose pins the new part has', () => {
  const homeMade = { id: 'sg90-servo', name: 'SG90 Servo', headers: [{ edge: 'left', pins: [{ name: 'PWM' }, { name: 'VCC' }, { name: 'GND' }] }] };
  const towerPro = { id: 'tower-pro-sg90', name: 'Tower Pro SG90', headers: [{ edge: 'left', pins: [{ name: 'GND', label: 'Brown' }, { name: '5V' }, { name: 'Signal' }] }] };
  const robot = {
    board: 'pico',
    parts: [
      { id: 's1', lib: 'kevsrobots', part: 'sg90-servo', label: 'SG90 Servo 1', x: 5 },
      { id: 's2', lib: 'kevsrobots', part: 'sg90-servo', label: 'SG90 Servo 2' },
      { id: 'led', lib: 'kevsrobots', part: 'led' },
    ],
    connections: [
      { id: 'w1', from: 'board.GP0#0', to: 's1.PWM#0', net: 'signal' },
      { id: 'w2', from: 's1.VCC#1', to: 'board.VBUS#3' },
      { id: 'w3', from: 's2.GND#2', to: 'board.GND#2' },
      { id: 'w4', from: 'led.P0#0', to: 'board.GP1#1' },
    ],
  };
  const out = W.switchPart(robot, 'kevsrobots', 'sg90-servo', 'kevsrobots', 'tower-pro-sg90', homeMade, towerPro, 'Tower Pro SG90');
  assert.deepEqual(out.robot.parts.map(p => [p.id, p.part, p.label, p.x]), [
    ['s1', 'tower-pro-sg90', 'Tower Pro SG90 1', 5], ['s2', 'tower-pro-sg90', 'Tower Pro SG90 2', undefined], ['led', 'led', undefined, undefined],
  ]);
  assert.deepEqual(out.robot.connections.map(c => [c.id, c.from, c.to]), [
    ['w1', 'board.GP0#0', 's1.Signal#2'], ['w2', 's1.5V#1', 'board.VBUS#3'], ['w3', 's2.GND#0', 'board.GND#2'], ['w4', 'led.P0#0', 'board.GP1#1'],
  ]);
  assert.equal(out.robot.connections[0].net, 'signal');
  assert.equal(out.robot.connections[3], robot.connections[3]);
  assert.deepEqual([out.kept, out.dropped], [3, 0]);
  assert.equal(out.robot.board, 'pico');
});

test('switchPart drops wires with no matching pin, and swaps the board', () => {
  const picoDef = { id: 'pico', name: 'Pico', headers: [{ edge: 'left', pins: [{ name: 'GP0' }, { name: 'GP1' }, { name: 'GND' }] }] };
  const pico2 = { id: 'pico2', name: 'Pico 2', headers: [{ edge: 'left', pins: [{ name: 'GND' }, { name: 'GP0' }] }] };
  const robot = {
    board: 'pico', parts: [{ id: 'led', lib: 'kevsrobots', part: 'led' }],
    connections: [{ id: 'a', from: 'board.GP0#0', to: 'led.P0#0' }, { id: 'b', from: 'board.GP1#1', to: 'led.P1#1' }, { id: 'c', from: 'led.P1#1', to: 'board.GND#2' }],
  };
  const out = W.switchPart(robot, 'kevsrobots', 'pico', 'kevsrobots', 'pico2', picoDef, pico2, 'Pico 2');
  assert.equal(out.robot.board, 'pico2');
  assert.deepEqual(out.robot.connections.map(c => [c.id, c.from, c.to]), [['a', 'board.GP0#1', 'led.P0#0'], ['c', 'led.P1#1', 'board.GND#0']]);
  assert.deepEqual([out.kept, out.dropped], [2, 1]);
  // A new part with no pins yet: every wire on it goes.
  const bare = W.switchPart(robot, 'kevsrobots', 'pico', 'kevsrobots', 'x', picoDef, null);
  assert.deepEqual([bare.kept, bare.dropped, bare.robot.connections.length], [0, 3, 0]);
  // Nothing placed: the same robot back.
  assert.equal(W.switchPart(robot, 'kevsrobots', 'nope', 'kevsrobots', 'x', null, null).robot, robot);
});

test('matchPin: by name, then label, then the only pin of that kind', () => {
  const pins = [{ name: 'GND' }, { name: 'GND' }, { name: 'VCC' }, { name: 'S', label: 'Signal' }];
  assert.equal(W.matchPin({ name: 'gnd' }, 1, pins), 1);
  assert.equal(W.matchPin({ name: 'GND' }, 7, pins), 0);
  assert.equal(W.matchPin({ name: 'Signal' }, 0, pins), 3);
  assert.equal(W.matchPin({ name: '+' }, 0, pins), 2);
  assert.equal(W.matchPin({ name: 'Ground (brown)' }, 0, [{ name: 'V-' }, { name: 'V+' }]), 0);
  assert.equal(W.matchPin({ name: 'SDA' }, 0, pins), -1);
});

test('screws add up the joints of each kind and find their rows', () => {
  const robot = { jointFixings: {
    shoulder: { count: 2, d: 2, length: 8, head: 'pan' },
    elbow: { count: 2, d: 2, length: 8, head: 'pan' },
    lid: { count: 4, d: 3, length: 10, head: 'socket' },
    foot: { count: 4, d: 3, length: 5, head: 'insert' },
    bad: { count: 0, d: 3, length: 5, head: 'pan' },
    odd: { count: 1, d: 3, length: 5, head: 'constructor' },
  } };
  const rows = [{ name: 'M3x10mm bolts', qty: 10 }, { name: 'M2 × 8 mm pan head screw', qty: 2 }, { name: 'M3 x 5 screw', qty: 4 }];
  assert.deepEqual(W.screws(robot, rows), [
    { name: 'M2 × 8 mm pan head screw', count: 4, joints: 2, row: 'M2 × 8 mm pan head screw', qty: 2 },
    { name: 'M3 × 5 mm heat-set insert', count: 4, joints: 1, row: null, qty: 0 },
    { name: 'M3 × 10 mm socket head screw', count: 4, joints: 1, row: 'M3x10mm bolts', qty: 10 },
  ]);
  assert.deepEqual(W.screws({ parts: [] }, rows), []);
  assert.deepEqual(W.screws(null, []), []);
});

test('two heads of one size keep their own rows', () => {
  const robot = { jointFixings: { a: { count: 1, d: 3, length: 8, head: 'button' }, b: { count: 2, d: 3, length: 8, head: 'socket' } } };
  const got = W.screws(robot, [{ name: 'M3 x 8 bolt', qty: 5 }, { name: 'M3 x 8 button head', qty: 1 }]);
  assert.deepEqual(got.map(s => s.row), ['M3 x 8 button head', 'M3 x 8 bolt']);
});
