// node --test scripts/tests/*.test.js  (the GitHub card on the account page)
const test = require('node:test');
const assert = require('node:assert/strict');
const { start, connectUrl, historyLine } = require('../../web/assets/js/github-card.js');

function element() {
  const classes = new Set();
  return {
    listeners: {}, textContent: '', href: '', checked: false,
    classList: {
      add: (c) => classes.add(c), remove: (c) => classes.delete(c), contains: (c) => classes.has(c),
      toggle: (c, on) => (on ? classes.add(c) : classes.delete(c)),
    },
    addEventListener(name, fn) { this.listeners[name] = fn; },
    scrollIntoView() {},
  };
}

function page(link, search = '', ok = true) {
  const els = {};
  const doc = { getElementById: (id) => (els[id] ||= element()) };
  doc.getElementById('github-card').classList.add('d-none');
  const calls = [];
  const win = {
    URLSearchParams, calls, location: { search, pathname: '/account', hash: '' },
    history: { replaceState: (a, b, url) => { win.url = url; } },
    confirm: () => true,
    fetch: (url, init) => { calls.push(init); return Promise.resolve({ ok: win.ok ?? ok, json: () => Promise.resolve(init.method === 'DELETE' ? { available: true, connected: false } : link) }); },
  };
  return { doc, win, els, hidden: (id) => els[id].classList.contains('d-none') };
}

const LINK = { available: true, connected: true, login: 'sam-makes', avatar: 'a.png', connected_at: '2026-12-22T10:00:00Z', last_used_at: null, show_on_profile: false };
const settle = () => new Promise((r) => setTimeout(r, 5));

test('stays hidden while Chatter has it switched off, or does not know it', async () => {
  let p = page({ available: false, connected: false });
  await start(p.doc, p.win);
  assert.ok(p.hidden('github-card'));
  p = page({}, '', false);
  await start(p.doc, p.win);
  assert.ok(p.hidden('github-card'));
});

test('offers to connect, then shows the connected account', async () => {
  let p = page({ available: true, connected: false });
  await start(p.doc, p.win);
  assert.ok(!p.hidden('github-card') && !p.hidden('github-off') && p.hidden('github-on'));
  p = page(LINK, '?github=connected&x=1');
  await start(p.doc, p.win);
  assert.ok(p.hidden('github-off') && !p.hidden('github-on'));
  assert.equal(p.els['github-login'].textContent, 'sam-makes');
  assert.match(p.els['github-message'].textContent, /is connected/);
  assert.equal(p.win.url, '/account?x=1');
});

test('a GitHub account that belongs to someone else leads to picking another', async () => {
  const p = page({ available: true, connected: false }, '?github=taken');
  await start(p.doc, p.win);
  assert.match(p.els['github-message'].textContent, /another kevsrobots account/);
  assert.equal(p.els['github-connect'].href, connectUrl(true));
});

test('the profile tick goes back when it did not save; disconnect empties the card', async () => {
  const p = page(LINK);
  await start(p.doc, p.win);
  const box = p.els['github-public'];
  p.win.ok = false;
  box.checked = true;
  box.listeners.change({ target: box });
  await settle();
  assert.equal(box.checked, false);
  p.win.ok = true;
  p.els['github-disconnect'].listeners.click();
  await settle();
  assert.ok(p.hidden('github-on') && !p.hidden('github-off'));
});

test('history line', () => {
  const now = new Date('2026-12-22T12:00:00Z');
  assert.match(historyLine({ connected_at: '2026-12-22T10:00:00Z', last_used_at: '2026-12-22T11:00:00Z' }, now), /Snakie today\.$/);
  assert.match(historyLine(LINK, now), /Not used by Snakie yet\.$/);
});
