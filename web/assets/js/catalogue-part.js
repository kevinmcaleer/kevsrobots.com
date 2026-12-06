// A part page from the shared parts catalogue (Snakie epic #1445).
//
// The page is written at build time from the catalogue's index.json
// (_plugins/snakie_parts.rb). Here we add what the index doesn't carry:
// the part's pins and how-to notes from its parts.yml in snakie-parts, and the
// buy links and prices kevsrobots keeps for the same id.
(function () {
  'use strict';

  const root = document.querySelector('.cpart');
  if (!root) return;
  const id = root.dataset.partId;
  const raw = root.dataset.raw;
  const API = 'https://projects.kevsrobots.com';

  function esc(t) {
    const d = document.createElement('div');
    d.textContent = t == null ? '' : String(t);
    return d.innerHTML;
  }

  function allPins(def) {
    const out = [];
    (def.headers || []).forEach(h => (h.pins || []).forEach(p => out.push(p)));
    (def.connectors || []).forEach(c => (c.pins || []).forEach(p => out.push(p)));
    return out;
  }

  async function pins() {
    let text;
    try {
      const resp = await fetch(raw + 'parts.yml');
      if (!resp.ok) return;
      text = await resp.text();
    } catch (_) {
      return; // the page still has everything the index says
    }
    let SP;
    try {
      SP = await SnakieHost.load();
    } catch (_) {
      return;
    }
    const def = SP.partFromYaml(text);
    const list = allPins(def).sort((a, b) => (Number(a.number) || 0) - (Number(b.number) || 0));
    if (list.length) {
      document.getElementById('cpart-pinrows').innerHTML = list.map(p => `<tr>
        <td>${esc(p.number != null ? p.number : '')}</td>
        <td><code>${esc(p.name)}</code></td>
        <td>${esc(p.type || '')}</td></tr>`).join('');
      document.getElementById('cpart-pins').hidden = false;
      const view = document.getElementById('cpart-pinview');
      const photo = def.image;
      delete def.image;
      delete def.imageData;
      if (photo) def.imageData = raw + photo;
      try {
        SP.mountPartView(view, { part: def });
      } catch (_) {
        view.hidden = true; // the table says it all
      }
    }
    help(def);
  }

  async function help(def) {
    let md = def.help && !/\.md$/i.test(def.help) ? def.help : '';
    if (!md && def.help) {
      try {
        const resp = await fetch(raw + def.help);
        if (resp.ok) md = await resp.text();
      } catch (_) { /* no notes */ }
    }
    if (!md || !window.marked) return;
    // The notes start at # for Snakie's help panel; under this page's own
    // headings they move down two levels.
    let fenced = false;
    md = md.split('\n').map(line => {
      if (/^\s*(```|~~~)/.test(line)) fenced = !fenced;
      return fenced ? line : line.replace(/^(#{1,4}) /, (m, h) => '##' + h + ' ');
    }).join('\n');
    document.getElementById('cpart-help-body').innerHTML = marked.parse(md);
    document.getElementById('cpart-help').hidden = false;
  }

  // Shops and prices kevsrobots keeps for this id, when it has any.
  async function prices() {
    if (!window.PartPrices) return;
    try {
      const resp = await fetch(API + '/api/parts/' + encodeURIComponent(id));
      if (!resp.ok) return;
      const part = await resp.json();
      PartPrices.render(part, { api: API, signedIn: false });
    } catch (_) { /* no shops yet */ }
  }

  pins();
  prices();
})();
