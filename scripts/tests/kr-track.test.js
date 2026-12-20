// node --test scripts/tests/*.test.js  — kr-track: feature usage events sent to Chatter.
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

// The suite folder is an ES module package, so load the plain script the way a page would, with a module object.
function loadKrTrack() {
  const source = fs.readFileSync(path.join(__dirname, '../../web/assets/suite/kr-track.js'), 'utf8');
  const sandbox = { module: { exports: {} } };
  vm.runInNewContext(source, sandbox);
  return sandbox.module.exports;
}
const { createTracker, listenForClicks, isValid, ENDPOINT } = loadKrTrack();

function memoryStorage() {
  const data = {};
  return { getItem: (k) => (k in data ? data[k] : null), setItem: (k, v) => { data[k] = String(v); }, removeItem: (k) => { delete data[k]; } };
}

function fakeWindow(nav = {}) {
  const listeners = {};
  const docListeners = {};
  const beacons = [];
  const fetches = [];
  const win = {
    beacons, fetches, listeners, docListeners,
    location: { pathname: '/learn/x/01_a.html' },
    localStorage: memoryStorage(),
    sessionStorage: memoryStorage(),
    navigator: Object.assign({ sendBeacon: (url, body) => { beacons.push({ url, body: JSON.parse(body) }); return true; } }, nav),
    fetch: (url, init) => { fetches.push({ url, init, body: JSON.parse(init.body) }); return Promise.resolve({ ok: true }); },
    setTimeout: () => 1,
    clearTimeout: () => {},
    addEventListener: (name, fn) => { listeners[name] = fn; },
    document: { visibilityState: 'visible', addEventListener: (name, fn, capture) => { docListeners[name] = fn; } },
  };
  return win;
}

test('batches events and sends them as one beacon to Chatter', () => {
  const win = fakeWindow();
  const track = createTracker({ window: win });

  assert.equal(track('snakie', 'code.run', { board: 'pico' }), true);
  assert.equal(track('learn', 'course.complete'), true);
  assert.equal(win.beacons.length, 0);
  track.flush();

  assert.equal(win.beacons.length, 1);
  const { url, body } = win.beacons[0];
  assert.equal(url, ENDPOINT);
  assert.deepEqual(JSON.parse(JSON.stringify(body.events)), [
    { app: 'snakie', event: 'code.run', path: '/learn/x/01_a.html', props: { board: 'pico' } },
    { app: 'learn', event: 'course.complete', path: '/learn/x/01_a.html' },
  ]);
  assert.ok(body.visitor_id && body.session_id);
});

test('keeps the same visitor id between batches', () => {
  const win = fakeWindow();
  const track = createTracker({ window: win });
  track('learn', 'a.b'); track.flush();
  track('learn', 'c.d'); track.flush();
  assert.equal(win.beacons[0].body.visitor_id, win.beacons[1].body.visitor_id);
});

test('sends when the page is hidden or closed', () => {
  const win = fakeWindow();
  const track = createTracker({ window: win });
  track('bettercad', 'app.open');
  win.listeners.pagehide();
  assert.equal(win.beacons.length, 1);
});

test('with a token it uses fetch and a bearer header (Snakie app sign-in)', () => {
  const win = fakeWindow();
  const track = createTracker({ window: win });
  track.configure({ token: () => 'abc' });
  track('snakie', 'code.run');
  track.flush();
  assert.equal(win.beacons.length, 0);
  assert.equal(win.fetches[0].init.headers.Authorization, 'Bearer abc');
  assert.equal(win.fetches[0].init.credentials, 'omit');
});

test('splits more than 25 events into several batches', () => {
  const win = fakeWindow();
  const track = createTracker({ window: win });
  for (let i = 0; i < 30; i++) track('learn', 'x.y');
  track.flush();
  assert.deepEqual(win.beacons.map((b) => b.body.events.length), [25, 5]);
});

test('ignores unknown apps and badly named events', () => {
  assert.equal(isValid('minecraft', 'a.b'), false);
  assert.equal(isValid('learn', 'Has Spaces'), false);
  assert.equal(isValid('learn', ''), false);
  assert.equal(isValid('projects', 'project.created'), true);
});

test('sends nothing when the browser asks not to be tracked, or after opting out', () => {
  const gpc = fakeWindow({ globalPrivacyControl: true });
  assert.equal(createTracker({ window: gpc })('learn', 'a.b'), false);

  const win = fakeWindow();
  const track = createTracker({ window: win });
  track.optOut();
  assert.equal(track('learn', 'a.b'), false);
  track.optIn();
  assert.equal(track('learn', 'a.b'), true);
});

test('data-kr-track clicks are tracked under the nearest data-kr-app', () => {
  const win = fakeWindow();
  const calls = [];
  listenForClicks(win, (...args) => calls.push(args));
  const holder = { getAttribute: (n) => (n === 'data-kr-app' ? 'snakie' : null) };
  const button = {
    getAttribute: (n) => ({ 'data-kr-track': 'open.from_lesson', 'data-kr-props': '{"n":1}' })[n] || null,
    closest: (sel) => (sel === '[data-kr-track]' ? button : holder),
  };
  win.docListeners.click({ target: button });
  assert.equal(JSON.stringify(calls), JSON.stringify([['snakie', 'open.from_lesson', { n: 1 }]]));
});
