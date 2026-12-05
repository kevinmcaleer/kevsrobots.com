/*
 * The project editor's Parts tab (Kev's design pass, 2026-11-29): every
 * part in the project in one list, the same list the Bill of Materials
 * table in the write-up holds. One search box finds catalog parts and
 * always offers "Add it as your own part". Each part is a card: closed, it
 * shows its picture, name, where it's from, how many, and chips for what it
 * has; open, it asks for one thing at a time, in the order that helps most
 * (a photo from above, then a 3D model, then its pins), like the 3D model's
 * Steps panel. Only a name is ever needed.
 *
 * A part someone adds is their own, for their projects. "Share with
 * everyone" sends it to review, earns points, and more once it's in the
 * catalog (projects-api points.py).
 *
 * PartsWorkspace.create(el, ctx). ctx:
 *   api, apiFetch(url, opts)
 *   markdown()                  the write-up
 *   onDocChange(fn)             called on each change to the write-up
 *   searchParts(q)              catalog parts [{name, slug, url, thumb, detail}]
 *   addBomRows([{name, slug}])  adds rows to the Bill of Materials
 *   linkBomRow(name, part)      links the row named `name` to part {slug}
 *   setBomQty(slug, qty)
 *   username()                  who's signed in
 *   toast(message)
 */
(function (root) {
  'use strict';

  const esc = s => String(s == null ? '' : s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]);
  const SYMBOLS = { GBP: '£', USD: '$', EUR: '€', AUD: 'A$', CAD: 'C$', JPY: '¥', INR: '₹', CHF: 'CHF ' };
  const money = (n, cur) => (SYMBOLS[cur] || (cur ? cur + ' ' : '')) + (Math.round(n * 100) / 100).toFixed(cur === 'JPY' ? 0 : 2);
  const OWN = new Set(['private', 'pending', 'rejected']);
  // What sharing earns (projects-api points.py POINTS).
  const SHARE_POINTS = 10;
  const APPROVED_POINTS = 40;

  function pinCount(def) {
    if (!def) return 0;
    let n = 0;
    (def.headers || []).forEach(h => { n += (h.pins || []).length; });
    (def.pins || []).forEach(() => { n += 1; });
    return n;
  }

  function create(el, ctx) {
    const details = new Map(); // slug -> part detail | Promise | Error
    const open = new Set(); // keys of the open cards
    let shown = false;
    let searchGen = 0;
    let searchTimer = 0;
    let drawTimer = 0;

    el.classList.add('kr-parts');
    el.innerHTML =
      '<div class="kr-parts-main">' +
        '<div class="kr-parts-head">' +
          '<h2 class="kr-parts-title">Parts</h2>' +
          '<p class="kr-parts-lede">Everything that goes into the robot. Find a part in the catalog, or add your own: only its name is needed, and the card says what would help next.</p>' +
        '</div>' +
        '<div class="kr-parts-finder">' +
          '<i class="fas fa-magnifying-glass" aria-hidden="true"></i>' +
          '<label class="visually-hidden" for="kr-parts-q">Find a part, or add your own</label>' +
          '<input type="search" id="kr-parts-q" autocomplete="off" placeholder="Find a part, or add your own: SG90 servo, Pico, M3 screw…">' +
        '</div>' +
        '<div class="kr-parts-results" role="listbox" aria-label="Parts found" hidden></div>' +
        '<div class="kr-parts-group" data-el="group"></div>' +
        '<div class="kr-parts-list" data-el="list"></div>' +
      '</div>' +
      '<aside class="kr-parts-side" data-el="side" aria-label="How complete your parts are"></aside>';
    const $ = s => el.querySelector(s);
    const input = $('#kr-parts-q');
    const results = $('.kr-parts-results');
    const list = $('[data-el=list]');
    const side = $('[data-el=side]');
    const group = $('[data-el=group]');

    // ------------------------------------------------------------ data

    function rows() {
      const parsed = BomSync.parse(ctx.markdown());
      return parsed ? parsed.rows.filter(r => r.name && !/^\**total/i.test(r.name)) : [];
    }

    function detail(slug, fresh) {
      const have = details.get(slug);
      if (have && !fresh) return have;
      const p = ctx.apiFetch(ctx.api + '/api/parts/' + encodeURIComponent(slug), { credentials: 'include' })
        .then(r => (r.ok ? r.json() : Promise.reject(new Error('HTTP ' + r.status))))
        .then(d => { details.set(slug, d); scheduleDraw(); return d; })
        .catch(e => { details.set(slug, e); scheduleDraw(); return e; });
      if (!have || fresh) details.set(slug, have && !(have instanceof Promise) && !(have instanceof Error) ? have : p);
      return p;
    }
    const known = slug => {
      const d = details.get(slug);
      return d && !(d instanceof Promise) && !(d instanceof Error) ? d : null;
    };
    const photoUrl = d => {
      const p = d && d.photos && d.photos[0];
      if (!p) return '';
      return p.url && p.url.startsWith('/') ? ctx.api + p.url : p.url;
    };

    /** What a part has and still needs. */
    function facts(row) {
      const d = row.part_slug ? known(row.part_slug) : null;
      const me = ctx.username();
      const own = !!d && OWN.has(d.status) && (!me || d.created_by === me);
      return {
        d,
        kind: !row.part_slug ? 'unlinked' : !d ? 'loading' : own ? 'own' : 'catalog',
        photo: !!(d && d.photos && d.photos.length),
        model: !!(d && d.has_mesh),
        pins: pinCount(d && d.definition),
        shop: !!(row.unit_cost != null || (d && d.suppliers && d.suppliers.length)),
      };
    }

    // ------------------------------------------------------------ drawing

    const keyOf = row => (row.part_slug ? 'slug:' + row.part_slug : 'name:' + row.name);

    function chip(on, label, title) {
      return '<span class="kr-chip' + (on ? ' is-ok' : '') + '"' + (title ? ' title="' + esc(title) + '"' : '') + '>' + (on ? '<i class="fas fa-check" aria-hidden="true"></i>' : '') + esc(label) + '</span>';
    }

    function facet(state, n, title, sub, action, extra) {
      return '<div class="kr-facet is-' + state + '">' +
        '<span class="kr-facet-dot" aria-hidden="true">' + (state === 'done' ? '<i class="fas fa-check"></i>' : esc(n)) + '</span>' +
        '<div class="kr-facet-text"><strong>' + esc(title) + '</strong><small>' + sub + '</small>' + (extra || '') + '</div>' +
        '<div class="kr-facet-act">' + (action || '') + '</div>' +
      '</div>';
    }

    function bodyFor(row, f) {
      const slug = row.part_slug;
      if (f.kind === 'unlinked') {
        return facet('next', 1, 'Find it, or make it your own', 'This row isn’t linked to a part yet, so it has no picture, model or pins.',
          '<button type="button" class="btn btn-sm btn-outline-secondary" data-find="' + esc(row.name) + '">Find in the catalog</button>' +
          '<button type="button" class="btn btn-sm kr-btn-publish" data-own="' + esc(row.name) + '">Add as my own part</button>');
      }
      if (f.kind === 'loading') return '<div class="kr-facet-loading">Loading…</div>';
      const page = '/parts/view.html?slug=' + encodeURIComponent(slug);
      if (f.kind === 'catalog') {
        const missing = [!f.photo && 'a photo', !f.model && 'a 3D model', !f.pins && 'pins'].filter(Boolean);
        return facet(missing.length ? 'later' : 'done', 'i',
          missing.length ? 'From the catalog' : 'Everything’s here',
          missing.length ? 'The catalog part has no ' + esc(missing.join(' or ')) + ' yet. Anyone can add them on its page.' : 'Its photo, 3D model and pins come from the catalog and stay up to date.',
          '<a class="btn btn-sm btn-outline-secondary" href="' + page + '" target="_blank" rel="noopener">Open part page</a>');
      }
      // Your own part: the next useful thing is ready to fill in.
      const next = !f.photo ? 'photo' : !f.model ? 'model' : !f.pins ? 'pins' : '';
      const state = what => (f[what] ? 'done' : next === what ? 'next' : 'later');
      const thumb = photoUrl(f.d);
      const out = [];
      out.push(facet(f.shop ? 'done' : 'later', 1, 'Name, shop and price',
        f.shop ? 'Shown in the Bill of Materials.' : 'Add a shop link and price on the part’s page, or in the table.',
        '<a class="btn btn-sm btn-link" href="/parts/edit.html?slug=' + encodeURIComponent(slug) + '" target="_blank" rel="noopener">Edit details</a>'));
      out.push(facet(state('photo'), 2, 'A photo from straight above',
        f.photo ? 'On the project page, and draws the part in the wiring diagram.' : 'Shows on the project page and draws the part in the wiring diagram.',
        f.photo ? '<label class="btn btn-sm btn-link mb-0">Add another<input type="file" accept="image/png,image/jpeg,image/webp,image/gif" data-photo="' + esc(slug) + '" hidden></label>' : '',
        f.photo ? '<img class="kr-facet-thumb" src="' + esc(thumb) + '" alt="">'
          : '<label class="kr-drop' + (next === 'photo' ? ' is-next' : '') + '" data-drop="' + esc(slug) + '">' +
              '<span class="kr-drop-slot" aria-hidden="true"><i class="fas fa-camera"></i></span>' +
              '<span><strong>Drop a photo here, or choose one</strong><small>Flat on a plain background, taken from straight above.</small></span>' +
              '<input type="file" accept="image/png,image/jpeg,image/webp,image/gif" data-photo="' + esc(slug) + '" hidden>' +
            '</label>'));
      out.push(facet(state('model'), 3, '3D model',
        f.model ? 'In the parts you can add to the robot’s model.' : 'An STL, GLB or OBJ file, so it can go in the robot’s 3D model.',
        '<label class="btn btn-sm ' + (next === 'model' ? 'kr-btn-publish' : 'btn-link') + ' mb-0">' + (f.model ? 'Replace' : 'Add file') + '<input type="file" accept=".stl,.glb,.obj" data-mesh="' + esc(slug) + '" hidden></label>'));
      out.push(facet(state('pins'), 4, 'Pins',
        f.pins ? f.pins + (f.pins === 1 ? ' pin, so wires connect to it.' : ' pins, so wires connect to them.') : 'Name each pin on its photo, so wires connect to it.',
        '<button type="button" class="btn btn-sm ' + (next === 'pins' ? 'kr-btn-publish' : 'btn-link') + '" data-pins="' + esc(slug) + '">' + (f.pins ? 'Edit pins' : 'Mark pins') + '</button>'));
      const status = f.d.status;
      out.push(status === 'private'
        ? facet('share', '★', 'Share it with everyone',
            'Other makers can use it in their projects. You get ' + SHARE_POINTS + ' points now and ' + APPROVED_POINTS + ' more once it’s checked and in the catalog.',
            '<button type="button" class="btn btn-sm kr-btn-share" data-share="' + esc(slug) + '"><i class="fas fa-share-nodes me-1" aria-hidden="true"></i>Share</button>')
        : status === 'pending'
          ? facet('done', '★', 'Shared with everyone', 'Waiting to be checked. It joins the catalog then, and you get ' + APPROVED_POINTS + ' more points.', '')
          : facet('later', '★', 'Not in the catalog', 'It was checked and kept out of the catalog. It still works in your projects.', ''));
      return out.join('');
    }

    function cardFor(row) {
      const key = keyOf(row);
      const f = facts(row);
      const isOpen = open.has(key);
      const thumb = photoUrl(f.d);
      const badge = f.kind === 'unlinked' ? '<span class="kr-badge is-todo">Not set up</span>'
        : f.kind === 'own' ? '<span class="kr-badge is-own">' + (f.d.status === 'pending' ? 'Your part · shared' : 'Your part') + '</span>'
        : f.kind === 'catalog' ? '<span class="kr-badge is-cat">Catalog</span>' : '';
      const chips = f.kind === 'unlinked' || f.kind === 'loading' ? ''
        : chip(f.photo, 'Photo') + chip(f.model, '3D model') + chip(f.pins > 0, f.pins ? f.pins + ' pins' : 'Pins') +
          (row.unit_cost != null ? '<span class="kr-chip is-ok">' + esc(money(row.unit_cost, row.currency_code)) + '</span>' : '');
      const qty = row.part_slug
        ? '<span class="kr-qty" role="group" aria-label="How many">' +
            '<button type="button" data-qty="-1" data-slug="' + esc(row.part_slug) + '" aria-label="One fewer"' + ((row.quantity || 1) <= 1 ? ' disabled' : '') + '>−</button>' +
            '<span>' + esc(row.quantity || 1) + '</span>' +
            '<button type="button" data-qty="1" data-slug="' + esc(row.part_slug) + '" aria-label="One more">+</button>' +
          '</span>'
        : '<span class="kr-qty is-plain">×' + esc(row.quantity || 1) + '</span>';
      return '<article class="kr-part' + (isOpen ? ' is-open' : '') + '" data-key="' + esc(key) + '">' +
        '<div class="kr-part-row">' +
          '<button type="button" class="kr-part-toggle" data-toggle="' + esc(key) + '" aria-expanded="' + isOpen + '">' +
            '<span class="kr-part-thumb">' + (thumb ? '<img src="' + esc(thumb) + '" alt="" loading="lazy">' : '<i class="fas ' + (f.kind === 'unlinked' ? 'fa-question' : 'fa-microchip') + '" aria-hidden="true"></i>') + '</span>' +
            '<span class="kr-part-name"><strong>' + esc(row.name) + '</strong>' + badge + '<span class="kr-chips">' + chips + '</span></span>' +
          '</button>' +
          qty +
          '<i class="fas fa-chevron-right kr-part-chev" aria-hidden="true"></i>' +
        '</div>' +
        (isOpen ? '<div class="kr-part-body">' + bodyFor(row, f) + '</div>' : '') +
      '</article>';
    }

    function drawSide(all) {
      const linked = all.filter(r => r.part_slug);
      const f = all.map(facts);
      const noPhoto = f.filter(x => x.kind !== 'unlinked' && x.d && !x.photo).length;
      const noModel = f.filter(x => x.kind !== 'unlinked' && x.d && !x.model).length;
      const noPins = f.filter(x => x.kind !== 'unlinked' && x.d && !x.pins).length;
      const unlinked = all.length - linked.length;
      const done = f.filter(x => x.d && x.photo && x.model && x.pins).length;
      const pct = all.length ? Math.round((done / all.length) * 100) : 0;
      const cur = {};
      all.forEach(r => { if (r.unit_cost != null) cur[r.currency_code || 'GBP'] = (cur[r.currency_code || 'GBP'] || 0) + r.unit_cost * (r.quantity || 1); });
      const totals = Object.keys(cur).map(c => money(cur[c], c)).join(' + ');
      const todo = [
        unlinked && (unlinked === 1 ? '1 part isn’t set up yet' : unlinked + ' parts aren’t set up yet'),
        noPhoto && (noPhoto === 1 ? '1 part has no photo' : noPhoto + ' parts have no photo'),
        noModel && (noModel === 1 ? '1 part has no 3D model, so it can’t go in the model' : noModel + ' parts have no 3D model, so they can’t go in the model'),
        noPins && (noPins === 1 ? '1 part has no pins, so it can’t be wired' : noPins + ' parts have no pins, so they can’t be wired'),
      ].filter(Boolean);
      side.innerHTML =
        '<h3 class="kr-parts-side-title">How complete your parts are</h3>' +
        '<div class="kr-meter" role="progressbar" aria-valuemin="0" aria-valuemax="100" aria-valuenow="' + pct + '"><i style="width:' + pct + '%"></i></div>' +
        '<p class="kr-parts-side-sub">' + done + ' of ' + all.length + ' have a photo, a 3D model and pins.</p>' +
        (todo.length ? '<ul>' + todo.map(t => '<li>' + esc(t) + '</li>').join('') + '</ul>' : all.length ? '<p class="kr-parts-side-sub">Every part is ready.</p>' : '') +
        (totals ? '<div class="kr-parts-total"><span>Parts cost</span><span>' + esc(totals) + '</span></div>' : '') +
        '<p class="kr-parts-side-note">The Bill of Materials in your write-up is this list: change one and the other follows.</p>';
    }

    function draw() {
      if (!shown) return;
      const all = rows();
      all.forEach(r => { if (r.part_slug && !details.has(r.part_slug)) detail(r.part_slug); });
      group.textContent = all.length ? 'In this project · ' + all.length : '';
      list.innerHTML = all.length ? all.map(cardFor).join('')
        : '<div class="kr-parts-empty"><i class="fas fa-box-open" aria-hidden="true"></i><p>No parts yet. Search above for the first one, or type its name and add it as your own.</p></div>';
      drawSide(all);
    }
    function scheduleDraw() {
      clearTimeout(drawTimer);
      drawTimer = setTimeout(draw, 60);
    }
    ctx.onDocChange(() => { if (shown) scheduleDraw(); });

    // ------------------------------------------------------------ search

    function drawResults(q, found) {
      const have = new Set(rows().map(r => r.part_slug).filter(Boolean));
      const items = found.map(p =>
        '<div class="kr-result" role="option">' +
          '<span class="kr-result-thumb">' + (p.thumb ? '<img src="' + esc(p.thumb) + '" alt="" loading="lazy">' : '<i class="fas fa-microchip" aria-hidden="true"></i>') + '</span>' +
          '<span class="kr-result-what"><strong>' + esc(p.name) + '</strong><small>Catalog' + (p.detail ? ' · ' + esc(p.detail) : '') + '</small></span>' +
          (have.has(p.slug) ? '<span class="kr-result-have">In this project</span>'
            : '<button type="button" class="btn btn-sm btn-outline-secondary" data-add="' + esc(p.slug) + '" data-name="' + esc(p.name) + '">Add</button>') +
        '</div>');
      items.push(
        '<div class="kr-result is-own" role="option">' +
          '<span class="kr-result-thumb"><i class="fas fa-plus" aria-hidden="true"></i></span>' +
          '<span class="kr-result-what"><strong>Add “' + esc(q) + '” as your own part</strong><small>Just the name to start. Add a photo, 3D model and pins when you have them.</small></span>' +
          '<button type="button" class="btn btn-sm kr-btn-publish" data-own="' + esc(q) + '">Add mine</button>' +
        '</div>');
      results.innerHTML = items.join('');
      results.hidden = false;
    }

    input.addEventListener('input', () => {
      clearTimeout(searchTimer);
      const q = input.value.trim();
      if (q.length < 2) { results.hidden = true; results.innerHTML = ''; return; }
      searchTimer = setTimeout(async () => {
        const gen = ++searchGen;
        let found = [];
        try { found = await ctx.searchParts(q); } catch (e) { found = []; }
        if (gen === searchGen && input.value.trim() === q) drawResults(q, found);
      }, 220);
    });
    input.addEventListener('keydown', e => {
      if (e.key === 'Escape') { input.value = ''; results.hidden = true; }
    });

    function clearSearch() {
      input.value = '';
      results.hidden = true;
      results.innerHTML = '';
    }

    // ------------------------------------------------------------ actions

    async function addOwn(name, existingRow) {
      name = String(name || '').trim();
      if (name.length < 2) return;
      const resp = await ctx.apiFetch(ctx.api + '/api/parts/submit', {
        method: 'POST', credentials: 'include',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ name }),
      });
      if (!resp.ok) {
        let msg = 'Couldn’t add the part (HTTP ' + resp.status + ').';
        try { const j = await resp.json(); if (j && typeof j.detail === 'string') msg = j.detail; } catch (e) { /* keep the status */ }
        ctx.toast(msg);
        return;
      }
      const part = await resp.json();
      details.set(part.slug, part);
      if (existingRow) ctx.linkBomRow(existingRow, { slug: part.slug, name: part.name });
      else ctx.addBomRows([{ name: part.name, slug: part.slug }]);
      open.add('slug:' + part.slug);
      clearSearch();
      ctx.toast('“' + part.name + '” is your part now. Its card says what would help next.');
      scheduleDraw();
    }

    async function upload(slug, url, file, extra) {
      const fd = new FormData();
      fd.append('file', file, file.name || 'file');
      Object.keys(extra || {}).forEach(k => fd.append(k, extra[k]));
      const resp = await ctx.apiFetch(ctx.api + '/api/parts/' + encodeURIComponent(slug) + url, { method: 'POST', credentials: 'include', body: fd });
      if (!resp.ok) {
        let msg = 'The upload didn’t work (HTTP ' + resp.status + ').';
        try { const j = await resp.json(); if (j && typeof j.detail === 'string') msg = j.detail; } catch (e) { /* keep the status */ }
        throw new Error(msg);
      }
      await detail(slug, true);
    }

    async function photo(slug, file) {
      if (!file || !/^image\//.test(file.type)) return ctx.toast('That isn’t a picture: try a PNG or JPEG.');
      ctx.toast('Adding the photo…');
      try {
        await upload(slug, '/photos', file, { licence: 'own' });
        ctx.toast('Photo added.');
      } catch (e) { ctx.toast(e.message); }
    }

    async function mesh(slug, file) {
      if (!file) return;
      ctx.toast('Adding the 3D model…');
      try {
        await upload(slug, '/mesh', file);
        ctx.toast('3D model added. It’s in the parts you can add to the robot’s model.');
      } catch (e) { ctx.toast(e.message); }
    }

    async function share(slug, btn) {
      if (btn) btn.disabled = true;
      try {
        const resp = await ctx.apiFetch(ctx.api + '/api/parts/' + encodeURIComponent(slug) + '/share', { method: 'POST', credentials: 'include' });
        const body = await resp.json().catch(() => ({}));
        if (!resp.ok) throw new Error(typeof body.detail === 'string' ? body.detail : 'Couldn’t share it (HTTP ' + resp.status + ').');
        details.set(slug, body.part);
        if (body.points_awarded && root.KrCorner) {
          root.KrCorner.points(body.points_awarded, body.points_total, 'Thanks for sharing. ' + APPROVED_POINTS + ' more once it’s in the catalog.');
        } else {
          ctx.toast(body.points_awarded
            ? 'Shared, thank you! +' + body.points_awarded + ' points (' + body.points_total + ' in all). ' + APPROVED_POINTS + ' more once it’s in the catalog.'
            : 'Shared with everyone. It joins the catalog once it’s been checked.');
        }
        scheduleDraw();
      } catch (e) {
        if (btn) btn.disabled = false;
        ctx.toast(e.message);
      }
    }

    // Pins: the Snakie part editor (part-electronics.js) in a dialog over the page.
    let pinDialog = null;
    async function pins(slug) {
      if (pinDialog || !root.PartElectronics) return;
      const d = known(slug);
      const dlg = document.createElement('div');
      dlg.className = 'project-wiring-part-dialog';
      dlg.setAttribute('role', 'dialog');
      dlg.setAttribute('aria-label', 'Pins of ' + (d ? d.name : slug));
      dlg.innerHTML =
        '<div class="pwp-box">' +
          '<div class="pwp-head"><strong>' + esc(d ? d.name : slug) + '</strong>' +
          '<span class="small text-muted ms-2">Place each pin on the photo and name it.</span>' +
          '<button type="button" class="btn-close ms-auto" aria-label="Close" data-pwp-close></button></div>' +
          '<div class="pwp-body"><div class="text-center py-5"><div class="spinner-border text-primary" role="status"></div></div></div>' +
        '</div>';
      document.body.appendChild(dlg);
      let editor = null;
      pinDialog = {
        close() {
          if (editor) editor.unmount();
          dlg.remove();
          pinDialog = null;
          void detail(slug, true);
        },
      };
      dlg.querySelector('[data-pwp-close]').addEventListener('click', () => pinDialog && pinDialog.close());
      try {
        const part = await detail(slug, true);
        if (part instanceof Error) throw part;
        if (!pinDialog) return;
        editor = root.PartElectronics.create(dlg.querySelector('.pwp-body'), part, {
          onSaved: () => { void detail(slug, true); },
          onClose: () => pinDialog && pinDialog.close(),
        });
      } catch (err) {
        dlg.querySelector('.pwp-body').innerHTML = '<div class="alert alert-danger m-3">' + esc(err.message || err) + '</div>';
      }
    }

    el.addEventListener('click', e => {
      const t = e.target.closest('button, [data-toggle]');
      if (!t || t.disabled) return;
      const d = t.dataset;
      if (d.toggle) {
        if (open.has(d.toggle)) open.delete(d.toggle); else open.add(d.toggle);
        draw();
        const card = list.querySelector('[data-key="' + CSS.escape(d.toggle) + '"] .kr-part-toggle');
        if (card) card.focus();
      } else if (d.add) {
        ctx.addBomRows([{ name: d.name, slug: d.add }]);
        open.add('slug:' + d.add);
        clearSearch();
        ctx.toast('“' + d.name + '” added.');
      } else if (d.own) {
        const row = rows().find(r => !r.part_slug && r.name === d.own);
        void addOwn(d.own, row ? row.name : null);
      } else if (d.find) {
        input.value = d.find;
        input.dispatchEvent(new Event('input'));
        input.focus();
        input.scrollIntoView({ block: 'center', behavior: 'smooth' });
      } else if (d.qty) {
        const row = rows().find(r => r.part_slug === d.slug);
        if (row) ctx.setBomQty(d.slug, Math.max(1, (row.quantity || 1) + Number(d.qty)));
      } else if (d.pins) void pins(d.pins);
      else if (d.share) void share(d.share, t);
    });
    el.addEventListener('change', e => {
      const t = e.target;
      if (!(t instanceof HTMLInputElement) || !t.files || !t.files[0]) return;
      if (t.dataset.photo) void photo(t.dataset.photo, t.files[0]);
      else if (t.dataset.mesh) void mesh(t.dataset.mesh, t.files[0]);
      t.value = '';
    });
    // A photo dropped on its slot.
    el.addEventListener('dragover', e => {
      const drop = e.target.closest('[data-drop]');
      if (!drop) return;
      e.preventDefault();
      e.stopPropagation();
      drop.classList.add('is-over');
    });
    el.addEventListener('dragleave', e => {
      const drop = e.target.closest('[data-drop]');
      if (drop) drop.classList.remove('is-over');
    });
    el.addEventListener('drop', e => {
      const drop = e.target.closest('[data-drop]');
      if (!drop) return;
      e.preventDefault();
      e.stopPropagation();
      drop.classList.remove('is-over');
      const file = e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0];
      if (file) void photo(drop.dataset.drop, file);
    });

    return {
      show() { shown = true; draw(); },
      hide() { shown = false; },
      count: () => rows().length,
    };
  }

  root.PartsWorkspace = { create, pinCount };
})(typeof window !== 'undefined' ? window : globalThis);
