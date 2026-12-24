// The project's electronics workspace (issue #268): Snakie's wiring canvas,
// full screen over the project editor.
//
// Its parts come from the Bill of Materials. A new wiring starts with the
// BOM's catalog parts that have pins, and its microcontroller as the board
// (no board at all when the BOM has none). The Bill of Materials panel
// lists every row: unlinked rows and parts with no pins yet go on the
// canvas as placeholder cards (wiring-bom.js), and a row can be linked to
// a catalog part from there. A part added here (from the catalog) gets a
// row in the table. Saving stores the wiring (PUT /api/projects/{id}/wiring,
// a Snakie RobotDefinition) with an SVG of the canvas, which the document
// shows as an image under its Wiring heading. The link carries ?v= so the
// image refreshes after each save; the Markdown stays portable.
(function () {
  const API = 'https://projects.kevsrobots.com';
  const LIB = 'kevsrobots';

  function esc(s) { const d = document.createElement('div'); d.textContent = s == null ? '' : String(s); return d.innerHTML; }

  function svgUrl(projectId) {
    return API + '/api/projects/' + projectId + '/wiring.svg';
  }

  // The wiring image's link in `markdown`, as { index, length, url }.
  const IMAGE_RE = /!\[([^\]]*)\]\((https:\/\/projects\.kevsrobots\.com\/api\/projects\/(\d+)\/wiring\.svg(?:\?v=\d+)?)\)/;
  function findImage(markdown) {
    const m = IMAGE_RE.exec(markdown);
    return m ? { index: m.index, length: m[0].length, alt: m[1], url: m[2] } : null;
  }

  function isWiringSrc(src) {
    return /\/api\/projects\/\d+\/wiring\.svg/.test(src || '');
  }

  // A picture's size in pixels, { w, h } (0 × 0 when it won't load).
  function photoSize(src) {
    return new Promise(resolve => {
      const img = new Image();
      img.onload = () => resolve({ w: img.naturalWidth, h: img.naturalHeight });
      img.onerror = () => resolve({ w: 0, h: 0 });
      img.src = src;
    });
  }

  // A catalog part as the workspace's PartDefinition, or null. One with
  // no pins yet is drawn at its photo's shape (WiringBom.fitToPhoto).
  const defs = new Map(); // slug -> Promise<PartDefinition|null>
  function definition(slug) {
    if (!defs.has(slug)) {
      defs.set(slug, (async () => {
        const resp = await fetch(API + '/api/parts/' + encodeURIComponent(slug));
        if (!resp.ok) return null;
        const def = await SnakieHost.partFor(await resp.json());
        if (hasPins(def) || !def.imageData) return def;
        const size = await photoSize(def.imageData);
        return WiringBom.fitToPhoto(def, size.w, size.h);
      })().catch(() => null));
    }
    return defs.get(slug);
  }

  const { BOM_LIB, hasPins, isBoard } = WiringBom;

  // The server keeps only PNG/JPEG/GIF/WebP pictures in a saved diagram
  // (svg_safety.clean_svg), so the placeholder cards, which are SVG, are
  // drawn into PNGs first.
  const pngs = new Map();
  function svgToPng(src) {
    if (!pngs.has(src)) {
      pngs.set(src, new Promise(resolve => {
        const img = new Image();
        img.onload = () => {
          const c = document.createElement('canvas');
          c.width = (img.naturalWidth || 300) * 2;
          c.height = (img.naturalHeight || 200) * 2;
          c.getContext('2d').drawImage(img, 0, 0, c.width, c.height);
          try { resolve(c.toDataURL('image/png')); } catch (_) { resolve(null); }
        };
        img.onerror = () => resolve(null);
        img.src = src;
      }));
    }
    return pngs.get(src);
  }
  async function rasterizeSvgImages(svgText) {
    const re = /(href=")(data:image\/svg\+xml[^"]*)"/g;
    const srcs = [...new Set([...svgText.matchAll(re)].map(m => m[2].replace(/&amp;/g, '&')))];
    if (!srcs.length) return svgText;
    const out = new Map();
    await Promise.all(srcs.map(async src => out.set(src, await svgToPng(src))));
    return svgText.replace(re, (all, pre, src) => {
      const png = out.get(src.replace(/&amp;/g, '&'));
      return png ? pre + png + '"' : all;
    });
  }

  function download(name, blob) {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }

  // The bundle, the saved wiring ({ data } or null) and the library: the
  // BOM's catalog parts, pins or not (one without pins is drawn as a card
  // until it has some), plus any placed part the BOM no longer links.
  async function partsOf(slugs) {
    const out = [];
    for (const slug of slugs) {
      const def = await definition(slug);
      if (def) out.push(WiringBom.withFallbackImage(def));
    }
    return out;
  }
  async function loadSaved(ctx, projectId) {
    const SP = await SnakieHost.load();
    const [saved, parts] = await Promise.all([
      ctx.apiFetch(API + '/api/projects/' + projectId + '/wiring').then(r => (r.ok ? r.json() : null)).catch(() => null),
      partsOf(ctx.bomSlugs()),
    ]);
    const robotParts = saved && saved.data && Array.isArray(saved.data.parts) ? saved.data.parts : [];
    const extra = robotParts.filter(p => p.lib !== BOM_LIB).map(p => p.part).filter(slug => !parts.some(d => d.id === slug));
    parts.push(...await partsOf([...new Set(extra)]));
    return { SP, saved, library: { id: LIB, name: 'This project', parts } };
  }

  // The pinout table the saved wiring makes now (PinoutSync.fromGenerated),
  // without opening the workspace: the canvas is mounted out of sight just
  // long enough to ask it. '' when nothing is wired, null with no wiring.
  // ctx: { projectId, bomSlugs(), apiFetch() }.
  async function pinoutFor(ctx) {
    const { SP, saved, library } = await loadSaved(ctx, ctx.projectId);
    if (!saved || !saved.data) return null;
    const box = document.createElement('div');
    box.setAttribute('aria-hidden', 'true');
    box.style.cssText = 'position:fixed;left:-10000px;top:0;width:800px;height:600px;visibility:hidden;pointer-events:none';
    document.body.appendChild(box);
    try {
      const handle = SP.mountWiring(box, { robot: saved.data, libraries: [library], onChange: () => {} });
      try { return PinoutSync.fromGenerated(handle.pinoutMarkdown()); } finally { handle.unmount(); }
    } finally {
      box.remove();
    }
  }

  // Opens the workspace. ctx:
  //   projectId()           the project's id, saving it first if it's new
  //   markdown()            the document's text
  //   bomSlugs()            the catalog slugs the BOM table links, in order
  //   bomRows()             every BOM row as [{ name, slug|null, qty }], in order
  //   setBomQty(slug, qty, name)  sets the Qty of the row linking `slug` (or, with
  //                         no slug, the row called `name`); false when
  //                         the table has no such row or no Qty column
  //   linkBomRow(name, part) links the unlinked row `name` to part { name, slug } in the
  //                         BOM table; false when the table was left alone
  //   switchBomRows(slug, part)  relinks every row linking `slug` to part
  //                         { name, slug }, named after it; how many rows changed
  //   createPart(name, origin)  opens the "New part" dialog for the row `name`;
  //                         resolves to the part { name, slug, existing }, or null
  //   addBomRows(parts)     adds rows for [{ name, slug, qty }] (one with no slug is
  //                         a plain name; qty defaults to 1)
  //   removeBomRows(slugs)  removes the rows linking these slugs
  //   placeImage(url)       puts (or refreshes) the wiring image in the text
  //   insertPinout(block)   puts the pinout table in the text (after the
  //                         wiring image), or refreshes the one there; false
  //                         when the writer said no to losing their edits
  //   hasPinout()           whether the text has a pinout table
  //   wiringSaved(block)    the pinout table the just-saved wiring makes;
  //                         returns { stale } for the table in the text
  //   apiFetch(url, opts)   fetch with the signed-in user's token
  //   onDocChange(fn)       (optional) calls fn on each change to the text;
  //                         returns a function that stops it
  // where: where it opens. { block, onForcedClose(fn) }: in the document,
  // in the editor's host block (MarkdownEditor openBlock: { element,
  // close() }), with a button to go full screen and back; the host calls
  // the fn onForcedClose gives it when the editor closes the block itself.
  // Without a block it opens full screen, as it used to. onClose() (either
  // way) is called once it has closed (a 3D scene shows itself again).
  async function open(ctx, where) {
    const block = where && where.block ? where.block : null;
    const projectId = await ctx.projectId();
    if (!projectId) { if (block) block.close(); if (where && where.onClose) where.onClose(); return; }
    // The workspace. In the page it sits in the block; full screen, it
    // moves into an overlay on the body (the same element, so the canvas
    // keeps everything), and back.
    const overlay = document.createElement('div');
    overlay.className = 'project-wiring';
    overlay.setAttribute('aria-label', 'Wiring');
    let fullOverlay = null;
    let mode = block ? 'inline' : 'full';
    overlay.innerHTML = `
      <div class="project-wiring-bar">
        <strong class="me-2"><i class="fas fa-plug me-1"></i> Wiring</strong>
        <div class="btn-group btn-group-sm" role="group" aria-label="View">
          <button type="button" class="btn btn-outline-secondary active" data-view="lifelike">Life-like</button>
          <button type="button" class="btn btn-outline-secondary" data-view="schematic">Schematic</button>
        </div>
        <button type="button" class="btn btn-sm btn-outline-primary" data-act="add"><i class="fas fa-plus me-1"></i>Add parts</button>
        <button type="button" class="btn btn-sm btn-outline-secondary" data-act="bom" aria-pressed="false"><i class="fas fa-list me-1"></i><span class="pw-full-label">Bill of Materials</span><span class="pw-inline-label">BOM</span> <span class="badge text-bg-light" data-bom-count></span></button>
        <button type="button" class="btn btn-sm btn-outline-secondary" data-act="pinout"><i class="fas fa-table me-1"></i>Insert pinout table</button>
        <div class="dropdown">
          <button type="button" class="btn btn-sm btn-outline-secondary dropdown-toggle" data-bs-toggle="dropdown" data-bs-popper-config='{"strategy":"fixed"}' aria-expanded="false">Export</button>
          <ul class="dropdown-menu">
            <li><button type="button" class="dropdown-item" data-act="svg">SVG</button></li>
            <li><button type="button" class="dropdown-item" data-act="png">PNG</button></li>
          </ul>
        </div>
        <span class="project-wiring-status small text-muted ms-2" role="status"></span>
        <span class="ms-auto"></span>
        <button type="button" class="btn btn-sm btn-outline-secondary" data-act="mode"${block ? '' : ' hidden'}></button>
        <button type="button" class="btn btn-sm btn-primary" data-act="save"><i class="fas fa-save me-1"></i>Save</button>
        <button type="button" class="btn btn-sm btn-outline-secondary" data-act="close">Close</button>
      </div>
      <div class="project-wiring-body">
        <div class="project-wiring-canvas"><div class="text-center py-5"><div class="spinner-border text-primary" role="status"></div></div></div>
        <aside class="project-wiring-bom" aria-label="Bill of Materials"></aside>
      </div>`;
    // The Bill of Materials panel: shown full screen, hidden in the page
    // (the column is narrow), until the writer says otherwise in that mode.
    const bomShown = { inline: false, full: true };
    function applyBom() {
      const on = bomShown[mode];
      overlay.classList.toggle('bom-hidden', !on);
      const b = overlay.querySelector('[data-act=bom]');
      b.classList.toggle('active', on);
      b.setAttribute('aria-pressed', String(on));
    }
    function setMode(next) {
      if (!block) next = 'full';
      mode = next;
      overlay.classList.toggle('is-inline', mode === 'inline');
      overlay.classList.toggle('is-full', mode === 'full');
      const btn = overlay.querySelector('[data-act=mode]');
      btn.innerHTML = mode === 'full'
        ? '<i class="fas fa-compress me-1"></i>Back to page'
        : '<i class="fas fa-expand me-1"></i>Full screen';
      btn.title = mode === 'full' ? 'Back to the page (Esc)' : 'Full screen';
      if (mode === 'full') {
        if (!fullOverlay) {
          fullOverlay = document.createElement('div');
          fullOverlay.className = 'project-wiring-overlay';
          fullOverlay.setAttribute('role', 'dialog');
          fullOverlay.setAttribute('aria-modal', 'true');
          fullOverlay.setAttribute('aria-label', 'Wiring');
        }
        fullOverlay.appendChild(overlay);
        document.body.appendChild(fullOverlay);
        document.body.classList.add('project-wiring-open');
      } else {
        block.element.appendChild(overlay);
        if (fullOverlay) fullOverlay.remove();
        document.body.classList.remove('project-wiring-open');
      }
      applyBom();
    }
    setMode(mode);
    const $ = sel => overlay.querySelector(sel);
    const status = (text, bad) => {
      const s = $('.project-wiring-status');
      s.textContent = text || '';
      s.className = 'project-wiring-status small ms-2 ' + (bad ? 'text-danger' : 'text-muted');
    };

    let handle = null;
    let dirty = false;
    let closed = false;
    let unwatchDoc = null;
    let bomEditTimer = null;
    let bomKey = null;
    let library = { id: LIB, name: 'This project', parts: [] };
    let bomLibrary = { id: BOM_LIB, name: 'Bill of Materials', parts: [] };
    let startSlugs = new Set();
    const libraries = () => [library, bomLibrary];
    // The parts catalog's list (GET /api/parts/_catalog), for each row's
    // quality marks and "a more complete part" suggestions; [] until it
    // loads. Suggestions the writer said no to stay away while it's open.
    let catalog = [];
    const dismissed = new Set();

    // Takes the workspace away, with no asking: also what happens when the
    // editor closes the block itself (another one opened, or it went).
    function teardown() {
      if (closed) return;
      closed = true;
      if (partDialog) partDialog.close();
      if (handle) handle.unmount();
      overlay.remove();
      if (fullOverlay) fullOverlay.remove();
      document.body.classList.remove('project-wiring-open');
      document.removeEventListener('keydown', onKey, true);
      window.removeEventListener('focus', onFocus);
      if (unwatchDoc) unwatchDoc();
      clearTimeout(bomEditTimer);
      if (block) block.close();
      if (where && where.onClose) where.onClose();
    }
    function close() {
      if (closed) return;
      if (dirty && !window.confirm('Close without saving the wiring?')) return;
      teardown();
    }
    if (where && where.onForcedClose) where.onForcedClose(teardown);
    // Esc goes back to the page from full screen (or closes the full
    // screen only workspace). In the page, Esc is the editor's.
    function onKey(e) {
      if (partDialog) return; // Esc is the Part Editor's while it's open.
      if (e.key !== 'Escape' || mode !== 'full' || document.querySelector('.parts-catalog-overlay')) return;
      if (overlay.querySelector('.dropdown-menu.show')) return;
      e.stopPropagation();
      if (block) setMode('inline'); else close();
    }
    document.addEventListener('keydown', onKey, true);
    $('[data-act=close]').addEventListener('click', close);
    $('[data-act=mode]').addEventListener('click', () => setMode(mode === 'full' ? 'inline' : 'full'));

    const defOf = slug => library.parts.find(d => d.id === slug) || null;

    // Placeholders: one per unlinked row, and one for each placed
    // placeholder whose row has gone (it keeps its label).
    function syncPlaceholders(robot) {
      const want = new Map();
      ctx.bomRows().filter(r => !r.slug).forEach(r => want.set(WiringBom.placeholderId(r.name), r.name));
      (robot.parts || []).filter(p => p.lib === BOM_LIB && !want.has(p.part)).forEach(p => want.set(p.part, p.label || p.part));
      bomLibrary = { id: BOM_LIB, name: 'Bill of Materials', parts: [...want].map(([id, name]) => Object.assign(WiringBom.placeholderPart(name), { id })) };
    }

    function markDirty(text) { dirty = true; status(text || 'Not saved'); drawBom(); }

    try {
      const loaded = await loadSaved(ctx, projectId);
      const SP = loaded.SP;
      const saved = loaded.saved;
      library = loaded.library;
      const parts = library.parts;

      let robot = saved && saved.data;
      const fresh = !robot;
      if (fresh) {
        // The board is the BOM's microcontroller. None in the BOM, no board.
        const board = parts.find(d => isBoard(d) && hasPins(d));
        robot = { parts: [], connections: [] };
        if (board) robot.board = board.id;
      }
      // Placeholders whose rows were linked since: the real part, in place.
      let relinked = 0;
      for (const l of WiringBom.linkedSince(robot, ctx.bomRows())) {
        if (!defOf(l.slug)) { const d = await definition(l.slug); if (d) library.parts.push(WiringBom.withFallbackImage(d)); }
        robot = WiringBom.relink(robot, BOM_LIB, l.from, LIB, l.slug, (defOf(l.slug) || {}).name);
        relinked++;
      }
      syncPlaceholders(robot);
      startSlugs = new Set((robot.parts || []).map(p => p.part));
      const canvas = $('.project-wiring-canvas');
      canvas.innerHTML = '';
      handle = SP.mountWiring(canvas, {
        robot,
        libraries: libraries(),
        emptyHint: 'Add parts from the Bill of Materials list, or with Add parts.',
        onChange: () => markDirty(),
      });
      // A new wiring starts with the BOM's parts that have pins, as many
      // of each as its Qty says.
      if (fresh) {
        const list = WiringBom.entries(ctx.bomRows(), robot, new Map(parts.map(d => [d.id, d])));
        addCopies(list.filter(e => e.linked && e.pins && e.left > 0 && e.def).map(e => ({ e, n: e.left })));
        dirty = false;
        status(ctx.bomRows().length ? '' : 'Add parts here, and they go in the Bill of Materials too.');
      }
      if (relinked) markDirty(relinked + (relinked === 1 ? ' placeholder was' : ' placeholders were') + ' swapped for the part linked in the Bill of Materials. Not saved');
      drawBom();
      loadCatalog();
      window.addEventListener('focus', onFocus);
      bomKey = JSON.stringify(ctx.bomRows());
      if (ctx.onDocChange) unwatchDoc = ctx.onDocChange(onDocEdited);
    } catch (e) {
      $('.project-wiring-canvas').innerHTML = '<div class="alert alert-danger m-3">' + esc(e.message || e) + '</div>';
      return;
    }

    // --- The Bill of Materials panel ---

    function addToLibrary(defsIn) {
      const fresh = defsIn.filter(d => d && !library.parts.some(x => x.id === d.id));
      const changed = defsIn.filter(d => d && library.parts.some(x => x.id === d.id && x !== d));
      if (!fresh.length && !changed.length) return;
      library = { ...library, parts: library.parts.map(x => changed.find(d => d.id === x.id) || x).concat(fresh) };
      handle.setLibraries(libraries());
    }

    // Puts parts on the canvas. A microcontroller with pins becomes the
    // board when there isn't one.
    function place(items) {
      const robot = handle.robot();
      let boardFree = !robot.board;
      const parts = [];
      for (const { lib, def } of items) {
        if (boardFree && lib === LIB && isBoard(def) && hasPins(def)) { handle.setBoard(def.id); boardFree = false; continue; }
        parts.push({ lib, def });
      }
      if (!parts.length) return;
      // Copies of one part are numbered ("Servo 1", "Servo 2"…), so the
      // canvas and the pinout table can tell them apart.
      let next = handle.robot();
      const out = [];
      const groups = new Map();
      parts.forEach(p => { const k = p.lib + '/' + p.def.id; if (!groups.has(k)) groups.set(k, []); groups.get(k).push(p); });
      for (const group of groups.values()) {
        const { lib, def } = group[0];
        const named = WiringBom.copyLabels(next, lib, def.id, def.name, group.length);
        next = named.robot;
        named.labels.forEach(label => out.push({ libraryId: lib, part: label === def.name ? def : Object.assign({}, def, { name: label }) }));
      }
      if (next !== handle.robot()) handle.setRobot(next);
      handle.addParts(out);
    }

    function entryDef(e) {
      return e.lib === BOM_LIB ? bomLibrary.parts.find(d => d.id === e.part) : defOf(e.slug);
    }

    // [{ e, n }]: n more copies of each BOM entry e on the canvas.
    function addCopies(list) {
      const items = [];
      for (const { e, n } of list) {
        const def = entryDef(e);
        for (let i = 0; def && i < n; i++) items.push({ lib: e.lib, def });
      }
      if (items.length) place(items);
    }

    // Links the unlinked row `e` to a catalog part, and swaps its
    // placeholder for that part where it stands.
    async function linkEntry(e, part) {
      if (!part || !part.slug) return;
      status('Linking…');
      const inTable = ctx.linkBomRow(e.name, part);
      const def = await definition(part.slug);
      if (def) addToLibrary([WiringBom.withFallbackImage(def)]);
      const before = handle.robot();
      let robot = WiringBom.relink(before, BOM_LIB, e.part, LIB, part.slug, def ? def.name : part.name);
      if (robot !== before && def && isBoard(def) && hasPins(def) && !robot.board) {
        // The board isn't a placed part: the placeholder makes way for it.
        robot = { ...robot, parts: robot.parts.filter(p => !(p.lib === LIB && p.part === part.slug)) };
        handle.setRobot(robot);
        handle.setBoard(def.id);
      } else if (robot !== before) {
        handle.setRobot(robot);
      }
      syncPlaceholders(handle.robot());
      handle.setLibraries(libraries());
      const pins = def && hasPins(def);
      markDirty('Linked “' + e.name + '” to ' + (def ? def.name : part.name) + '.' +
        (inTable ? ' The Bill of Materials table links it too.' : ' The Bill of Materials table was left as it is: its row links a shop page and has no Notes column to move that link to. Link the row in the table by hand.') +
        (pins ? '' : ' It has no pins in the catalog yet: use Edit part.') + ' Not saved');
    }

    async function loadCatalog() {
      try {
        const resp = await fetch(API + '/api/parts/_catalog');
        if (!resp.ok) return;
        const list = await resp.json();
        if (closed || !Array.isArray(list)) return;
        catalog = list;
        drawBom();
      } catch (_) { /* no marks or suggestions, nothing else lost */ }
    }

    // Switches the linked row `e`'s part for another catalog part: every
    // Bill of Materials row linking it links the new part (named after
    // it), and each copy on the canvas becomes the new part where it
    // stands, keeping the wires whose pins the new part has too.
    async function switchEntry(e, part) {
      if (!e || !e.slug || !part || !part.slug || part.slug === e.slug) return;
      status('Switching…');
      const fromDef = defOf(e.slug);
      const fetched = await definition(part.slug);
      const toDef = fetched ? WiringBom.withFallbackImage(fetched) : null;
      if (toDef) addToLibrary([toDef]);
      const name = (toDef && toDef.name) || part.name;
      const before = handle.robot();
      const out = WiringBom.switchPart(before, LIB, e.slug, LIB, part.slug, fromDef, toDef && hasPins(toDef) ? toDef : null, name);
      if (out.dropped && !window.confirm(out.dropped + (out.dropped === 1 ? ' wire is' : ' wires are') + ' on pins ' + name +
          ' doesn’t have, so ' + (out.dropped === 1 ? 'it comes' : 'they come') + ' off' + (out.kept ? ' (' + out.kept + ' stay on matching pins)' : '') + '. Switch anyway?')) {
        status('');
        return;
      }
      const rows = ctx.switchBomRows ? ctx.switchBomRows(e.slug, { slug: part.slug, name }) : 0;
      let robot = out.robot;
      // A board needs pins: one without goes on as a card instead.
      const boardless = before.board === e.slug && !(toDef && hasPins(toDef));
      if (boardless) robot = Object.assign({}, robot, { board: undefined });
      if (robot !== before) handle.setRobot(robot);
      if (boardless && toDef) place([{ lib: LIB, def: toDef }]);
      syncPlaceholders(handle.robot());
      handle.setLibraries(libraries());
      const wires = out.kept + out.dropped;
      markDirty('Switched “' + e.name + '” for ' + name + '.' +
        (rows ? ' The Bill of Materials links it too.' : ' The Bill of Materials table was left as it is.') +
        (wires ? ' ' + (out.dropped
          ? out.kept + ' of ' + wires + ' wires kept; ' + out.dropped + ' had no matching pin and came off.'
          : (wires === 1 ? 'Its wire is' : 'All ' + wires + ' wires are') + ' on the matching pins.') : '') +
        (toDef && !hasPins(toDef) ? ' It has no pins in the catalog yet: use Edit part.' : '') + ' Not saved');
    }

    async function pickSwitch(e, origin) {
      const picked = await PartsCatalog.open({
        api: API, query: PartQuality.searchQuery(e.name), origin,
        title: 'Switch “' + e.name + '” for another catalog part', addLabel: 'Switch',
        single: true, exclude: [e.slug], chooseText: 'Choose the part to switch to. Complete parts come first.',
      });
      if (picked.length) await switchEntry(e, picked[0]);
    }

    async function pickLink(e, origin) {
      const picked = await PartsCatalog.open({
        api: API, query: e.name, origin,
        title: 'Link “' + e.name + '” to a catalog part', addLabel: 'Link',
      });
      if (picked.length) await linkEntry(e, picked[0]);
    }

    async function newPart(e, origin) {
      try {
        const part = await ctx.createPart(e.name, origin);
        if (!part) return;
        await linkEntry(e, part);
        if (!part.existing) status('“' + part.name + '” is linked to its new catalog part. Use Edit part to give it pins.');
      } catch (err) {
        status(err.message || String(err), true);
      }
    }

    // Snakie's Part Editor over the workspace, for a catalog part: pins and
    // their labels, the size in millimetres, the photo (remove its
    // background, crop, swap it). Each save is a revision of the part, the
    // same as the part's own Electronics tab, and the canvas redraws it.
    let partDialog = null;
    async function editPart(entry) {
      if (!entry || !entry.slug || partDialog) return;
      const slug = entry.slug;
      const dlg = document.createElement('div');
      dlg.className = 'project-wiring-part-dialog';
      dlg.setAttribute('role', 'dialog');
      dlg.setAttribute('aria-label', 'Edit ' + entry.name);
      dlg.innerHTML =
        '<div class="pwp-box">' +
          '<div class="pwp-head"><strong>' + esc(entry.name) + '</strong>' +
          '<span class="small text-muted ms-2">Changes are saved to the catalog part, for every project that uses it.</span>' +
          '<a class="btn btn-sm btn-link ms-auto" target="_blank" rel="noopener" href="/parts/edit.html?slug=' + encodeURIComponent(slug) + '&tab=electronics">Open part page</a>' +
          '<button type="button" class="btn-close" aria-label="Close" data-pwp-close></button></div>' +
          '<div class="pwp-body"><div class="text-center py-5"><div class="spinner-border text-primary" role="status"></div></div></div>' +
        '</div>';
      document.body.appendChild(dlg);
      let editor = null;
      let saved = false;
      partDialog = {
        close() {
          if (editor) editor.unmount();
          dlg.remove();
          partDialog = null;
          // The editor shares the bundle's parts backend: hand it back.
          if (handle) handle.setLibraries(libraries());
          if (saved) status('“' + entry.name + '” is updated. Not saved');
        },
      };
      dlg.querySelector('[data-pwp-close]').addEventListener('click', () => partDialog && partDialog.close());
      try {
        const resp = await ctx.apiFetch(API + '/api/parts/' + encodeURIComponent(slug));
        if (!resp.ok) throw new Error('Could not read the part (HTTP ' + resp.status + ')');
        const part = await resp.json();
        if (!partDialog) return;
        editor = PartElectronics.create(dlg.querySelector('.pwp-body'), part, {
          onSaved: async () => {
            saved = true;
            defs.delete(slug);
            const def = await definition(slug);
            if (def) { addToLibrary([WiringBom.withFallbackImage(def)]); dirty = true; drawBom(); }
          },
          onClose: () => partDialog && partDialog.close(),
        });
      } catch (err) {
        dlg.querySelector('.pwp-body').innerHTML = '<div class="alert alert-danger m-3">' + esc(err.message || err) + '</div>';
      }
    }

    // The Bill of Materials edited while the workspace is open (a Qty
    // stepped up, a row added or renamed): the list follows it, so "1 of 2
    // on the canvas" and Add another show up without closing the wiring.
    function onDocEdited() {
      clearTimeout(bomEditTimer);
      bomEditTimer = setTimeout(() => {
        if (closed || !handle) return;
        const key = JSON.stringify(ctx.bomRows());
        if (key === bomKey) return;
        bomKey = key;
        const before = bomLibrary.parts.map(d => d.id).join('\n');
        syncPlaceholders(handle.robot());
        if (bomLibrary.parts.map(d => d.id).join('\n') !== before) handle.setLibraries(libraries());
        drawBom();
        // A row linked in the table since: its part, so it can go on.
        const missing = [...new Set(ctx.bomRows().map(r => r.slug).filter(s => s && !defOf(s)))];
        if (missing.length) {
          Promise.all(missing.map(s => definition(s))).then(found => {
            if (closed || !handle) return;
            const got = found.filter(Boolean).map(d => WiringBom.withFallbackImage(d));
            if (got.length) { addToLibrary(got); drawBom(); }
          });
        }
      }, 250);
    }

    // Back from editing a part in another tab (its part page): read the
    // pin-less parts again, and redraw the ones that have pins now.
    let refreshing = false;
    async function onFocus() {
      if (refreshing || closed || !handle) return;
      const stale = library.parts.filter(d => !hasPins(d)).map(d => d.id);
      if (!stale.length) return;
      refreshing = true;
      try {
        stale.forEach(slug => defs.delete(slug));
        const fresh = (await partsOf(stale)).filter(hasPins);
        if (fresh.length) {
          addToLibrary(fresh);
          drawBom();
          status(fresh.map(d => d.name).join(', ') + (fresh.length > 1 ? ' have' : ' has') + ' pins now.');
        }
      } finally {
        refreshing = false;
      }
    }

    function drawBom() {
      const box = $('.project-wiring-bom');
      if (!box || !handle) return;
      const robot = handle.robot();
      // The screws holding the robot together are listed on their own, not
      // offered for the canvas: there's nothing on them to wire.
      const screws = WiringBom.screws(robot, ctx.bomRows());
      const screwRows = new Set(screws.map(s => s.row).filter(Boolean));
      const rows = ctx.bomRows().filter(r => !screwRows.has(r.name));
      const list = WiringBom.entries(rows, robot, new Map(library.parts.map(d => [d.id, d])));
      const count = overlay.querySelector('[data-bom-count]');
      if (count) count.textContent = list.length ? list.filter(e => e.onCanvas).length + '/' + list.length : '';
      // What "Add all" puts on: every copy the Qty asks for of a part with
      // pins, one card for a row with nothing on the canvas yet.
      const waiting = list.filter(e => !e.onCanvas && (e.def || !e.linked)).map(e => ({ e, n: e.pins ? e.left : 1 }));
      const waitingCount = waiting.reduce((n, w) => n + w.n, 0);
      const thumb = e => {
        const d = entryDef(e);
        const src = d && d.imageData && (e.linked || e.lib === BOM_LIB) ? d.imageData : '';
        return src ? '<img src="' + esc(src) + '" alt="">' : '<i class="fas fa-microchip" aria-hidden="true"></i>';
      };
      const state = e => {
        if (e.isTheBoard && e.qty === 1) return '<span class="wb-state is-board"><i class="fas fa-check"></i> The board</span>';
        // With a Qty over 1 (or more on the canvas than the Qty), the count.
        const counted = e.qty > 1 || e.placed > e.qty;
        const tick = e.onCanvas ? '<i class="fas fa-check"></i> ' : '';
        const placed = !e.placed ? ''
          : !counted ? tick + 'On the canvas'
          : e.placed > e.qty ? '<i class="fas fa-triangle-exclamation"></i> ' + e.placed + ' on the canvas, Qty ' + e.qty
          : tick + e.placed + ' of ' + e.qty + ' on the canvas' + (e.isTheBoard ? ' (one is the board)' : '');
        if (e.placed > e.qty && e.pins) return '<span class="wb-state is-nopins">' + placed + '</span>';
        if (!e.placed && counted && e.pins) return '<span class="wb-state">Qty ' + e.qty + '</span>';
        const why = !e.linked ? 'not linked' : !e.def ? 'not in the catalog' : !e.pins ? 'no pins yet' : '';
        if (!why) return placed ? '<span class="wb-state is-placed">' + placed + '</span>' : '';
        const cls = e.linked && e.def ? 'is-nopins' : 'is-unlinked';
        return '<span class="wb-state ' + cls + '">' + (placed ? placed + ', ' + why : why.charAt(0).toUpperCase() + why.slice(1)) + '</span>';
      };
      const acts = (e, i) => {
        const out = [];
        if (e.left > 0 && (e.def || !e.linked)) {
          const asBoard = e.board && e.pins && !robot.board;
          const label = asBoard ? 'Add as board' : e.placed ? 'Add another' : 'Add';
          const title = e.qty > 1 ? ' title="Puts one more on the canvas: ' + e.left + ' of ' + e.qty + ' to go"' : '';
          out.push('<button type="button" class="btn btn-sm btn-outline-primary" data-bom-add="' + i + '"' + title + '>' + label + '</button>');
          if (e.pins && e.left > 1 && !asBoard) {
            out.push('<button type="button" class="btn btn-sm btn-outline-primary" data-bom-addall="' + i + '" title="Puts all ' + e.left + ' on the canvas">+' + e.left + '</button>');
          }
        }
        if (!e.linked) {
          out.push('<button type="button" class="btn btn-sm btn-outline-secondary" data-bom-link="' + i + '"><i class="fas fa-link me-1"></i>Link…</button>');
          out.push('<button type="button" class="btn btn-sm btn-outline-secondary" data-bom-new="' + i + '" title="Not in the catalog? Add it as a new part, with pictures and links" aria-label="Add “' + esc(e.name) + '” to the catalog as a new part"><i class="fas fa-plus"></i></button>');
        } else if (e.def && !e.pins) {
          out.push('<button type="button" class="btn btn-sm btn-outline-secondary" data-bom-edit="' + i + '" title="Add pins and labels, set the size, or remove the photo’s background"><i class="fas fa-pen-ruler me-1"></i>Edit part</button>');
        } else if (e.def) {
          out.push('<button type="button" class="btn btn-sm btn-outline-secondary" data-bom-edit="' + i + '" title="Edit the part: pins, labels, size, picture" aria-label="Edit “' + esc(e.name) + '”"><i class="fas fa-pen-ruler"></i></button>');
        }
        if (e.linked) {
          out.push('<button type="button" class="btn btn-sm btn-outline-secondary" data-bom-switch="' + i + '" title="Switch to another catalog part: the Bill of Materials links it, and wires stay on matching pins" aria-label="Switch “' + esc(e.name) + '” for another part"><i class="fas fa-right-left"></i></button>');
        }
        return out.join('');
      };
      // How complete the row's catalog part is: 3D model, pins, picture.
      const marks = e => {
        const p = e.linked && catalog.find(x => x.slug === e.slug);
        if (!p) return '';
        const q = PartQuality.quality(p);
        return '<span class="wb-quality' + (q.complete ? ' is-complete' : '') + '" title="' + esc(p.name + ' has ' + PartQuality.describe(p)) + '">' +
          PartQuality.marks(p).map(m => '<i class="fas ' + ({ model: 'fa-cube', pins: 'fa-plug', photo: 'fa-image' })[m.key] + (m.on ? ' is-on' : '') + '" aria-label="' + esc(m.label) + '"></i>').join('') +
          (q.complete ? '<span class="wb-complete">Complete</span>' : '') + '</span>';
      };
      // A more complete catalog part with a matching name: Switch (or Link)
      // in one press, or × to say no.
      const suggestions = new Map();
      if (catalog.length) {
        list.forEach((e, i) => {
          const key = (e.slug || '') + '|' + e.name;
          if (dismissed.has(key)) return;
          const s = PartQuality.suggest({ name: e.name, slug: e.slug }, catalog);
          if (s) suggestions.set(i, Object.assign(s, { key }));
        });
      }
      const suggest = (e, i) => {
        const s = suggestions.get(i);
        if (!s) return '';
        const verb = e.linked ? 'Switch' : 'Link';
        return '<div class="wb-suggest"><i class="fas fa-lightbulb" aria-hidden="true"></i>' +
          '<span><a href="/parts/view.html?slug=' + encodeURIComponent(s.part.slug) + '" target="_blank" rel="noopener">' + esc(s.part.name) + '</a> ' +
          (s.quality.complete ? 'is a complete part' : 'has more') + ': ' + esc(PartQuality.describe(s.part)) + '.</span>' +
          '<span class="wb-suggest-acts"><button type="button" class="btn btn-sm btn-outline-primary" data-bom-suggest="' + i + '">' + verb + '</button>' +
          '<button type="button" class="btn btn-sm btn-link" data-bom-dismiss="' + i + '" aria-label="Not this part" title="Not this part">×</button></span></div>';
      };
      // The board, when it isn't one of the BOM's parts (an old wiring's
      // Pico, say): it can be taken away.
      const strayBoard = robot.board && !list.some(e => e.isTheBoard)
        ? '<li class="wb-row"><span class="wb-thumb"><i class="fas fa-microchip" aria-hidden="true"></i></span>' +
          '<span class="wb-text"><span class="wb-name">' + esc((defOf(robot.board) || {}).name || (robot.board === 'pico2w' ? 'Raspberry Pi Pico 2 W' : robot.board)) + '</span>' +
          '<span class="wb-state is-nopins">The board, but not in the Bill of Materials</span></span>' +
          '<span class="wb-acts"><button type="button" class="btn btn-sm btn-outline-danger" data-bom-unboard>Remove board</button></span></li>'
        : '';
      const unlinked = list.filter(e => !e.linked).length;
      const toBuy = screws.filter(s => s.qty < s.count).length;
      const screwList = screws.length
        ? '<div class="wb-head wb-screws"><strong>Screws from Build</strong>' +
          (toBuy > 1 ? '<button type="button" class="btn btn-sm btn-link p-0 ms-auto" data-bom-screws>Add all ' + toBuy + '</button>' : '') + '</div>' +
          '<ul class="wb-list">' + screws.map((s, i) =>
            '<li class="wb-row' + (s.qty >= s.count ? ' is-placed' : '') + '"><span class="wb-thumb"><i class="fas fa-screwdriver" aria-hidden="true"></i></span>' +
            '<span class="wb-text"><span class="wb-name">' + esc(s.count + ' × ' + s.name) + '</span>' +
            '<span class="wb-state' + (s.qty >= s.count ? ' is-placed"><i class="fas fa-check"></i> In the Bill of Materials' : s.row ? ' is-nopins">The Bill of Materials has ' + s.qty : '">Hold' + (s.joints === 1 ? 's one joint' : ' ' + s.joints + ' joints')) + '</span></span>' +
            '<span class="wb-acts">' + (s.qty >= s.count ? '' : '<button type="button" class="btn btn-sm btn-outline-primary" data-bom-screw="' + i + '">' + (s.row ? 'Change Qty to ' + s.count : 'Add to Bill of Materials') + '</button>') + '</span></li>').join('') + '</ul>'
        : '';
      box.innerHTML =
        '<div class="wb-head"><strong>Bill of Materials</strong>' +
        (waitingCount > 1 ? '<button type="button" class="btn btn-sm btn-link p-0 ms-auto" data-bom-all>Add all ' + waitingCount + '</button>' : '') +
        '</div>' +
        (list.length || strayBoard
          ? '<ul class="wb-list">' + strayBoard + list.map((e, i) =>
              '<li class="wb-row' + (e.onCanvas ? ' is-placed' : '') + '"><span class="wb-thumb">' + thumb(e) + '</span>' +
              '<span class="wb-text"><span class="wb-name">' + esc(e.name) + '</span>' + state(e) + marks(e) + '</span>' +
              '<span class="wb-acts">' + acts(e, i) + '</span>' + suggest(e, i) + '</li>').join('') + '</ul>'
          : '<p class="wb-empty">The Bill of Materials is empty. Parts you add here go into it.</p>') +
        (unlinked ? '<p class="wb-foot"><strong>Link…</strong> a row to its part in the catalog to give it pins and a photo. Not in the catalog? <i class="fas fa-plus"></i> adds it as a new part, for everyone to use.</p>' : '') + screwList;
      // Screws into the Bill of Materials: a new row each, or the Qty of
      // the row there is.
      const addScrews = some => {
        const stuck = some.filter(s => s.row && !ctx.setBomQty(null, s.count, s.row));
        const fresh = some.filter(s => !s.row);
        if (fresh.length) ctx.addBomRows(fresh.map(s => ({ name: s.name, slug: null, qty: s.count })));
        drawBom();
        status(stuck.length ? 'The Bill of Materials table has no Qty column to change. Add one, or put the count in the row’s name.' : 'The screws are in the Bill of Materials.', stuck.length > 0);
      };
      box.querySelectorAll('[data-bom-screw]').forEach(b => b.addEventListener('click', () => addScrews([screws[+b.dataset.bomScrew]])));
      const allScrews = box.querySelector('[data-bom-screws]');
      if (allScrews) allScrews.addEventListener('click', () => addScrews(screws.filter(s => s.qty < s.count)));
      box.querySelectorAll('[data-bom-add]').forEach(b => b.addEventListener('click', () => addCopies([{ e: list[+b.dataset.bomAdd], n: 1 }])));
      box.querySelectorAll('[data-bom-addall]').forEach(b => b.addEventListener('click', () => { const e = list[+b.dataset.bomAddall]; addCopies([{ e, n: e.left }]); }));
      box.querySelectorAll('[data-bom-link]').forEach(b => b.addEventListener('click', ev => pickLink(list[+b.dataset.bomLink], ev.currentTarget)));
      const all = box.querySelector('[data-bom-all]');
      if (all) all.addEventListener('click', () => addCopies(waiting));
      const unboard = box.querySelector('[data-bom-unboard]');
      if (unboard) unboard.addEventListener('click', () => {
        if (window.confirm('Take the board off the wiring? Its wires go too.')) handle.setBoard(null);
      });
      box.querySelectorAll('[data-bom-new]').forEach(b => b.addEventListener('click', ev => newPart(list[+b.dataset.bomNew], ev.currentTarget)));
      box.querySelectorAll('[data-bom-edit]').forEach(b => b.addEventListener('click', () => editPart(list[+b.dataset.bomEdit])));
      box.querySelectorAll('[data-bom-switch]').forEach(b => b.addEventListener('click', ev => pickSwitch(list[+b.dataset.bomSwitch], ev.currentTarget)));
      box.querySelectorAll('[data-bom-suggest]').forEach(b => b.addEventListener('click', () => {
        const e = list[+b.dataset.bomSuggest];
        const s = suggestions.get(+b.dataset.bomSuggest);
        if (!s) return;
        const part = { slug: s.part.slug, name: s.part.name };
        if (e.linked) switchEntry(e, part); else linkEntry(e, part);
      }));
      box.querySelectorAll('[data-bom-dismiss]').forEach(b => b.addEventListener('click', () => {
        const s = suggestions.get(+b.dataset.bomDismiss);
        if (s) { dismissed.add(s.key); drawBom(); }
      }));
    }

    overlay.querySelectorAll('[data-view]').forEach(b => b.addEventListener('click', () => {
      overlay.querySelectorAll('[data-view]').forEach(x => x.classList.toggle('active', x === b));
      handle.setView(b.dataset.view);
    }));

    $('[data-act=bom]').addEventListener('click', () => {
      bomShown[mode] = !bomShown[mode];
      applyBom();
    });

    $('[data-act=add]').addEventListener('click', async e => {
      const picked = await PartsCatalog.open({
        api: API, title: 'Add parts to the wiring', addLabel: 'Add to wiring', origin: e.currentTarget,
      });
      if (!picked.length) return;
      const defsPicked = [];
      const noPins = [];
      for (const p of picked) {
        const def = await definition(p.slug);
        if (!def) continue;
        defsPicked.push(WiringBom.withFallbackImage(def));
        if (!hasPins(def)) noPins.push(p.name);
      }
      // Into the Bill of Materials too.
      ctx.addBomRows(picked.map(p => ({ name: p.name, slug: p.slug })));
      if (defsPicked.length) {
        addToLibrary(defsPicked);
        place(defsPicked.map(def => ({ lib: LIB, def })));
      }
      status(noPins.length ? noPins.join(', ') + (noPins.length > 1 ? ' have' : ' has') + ' no pins in the catalog yet, so ' + (noPins.length > 1 ? 'they are cards' : 'it is a card') + ' you can\u2019t wire. Not saved' : 'Added. Not saved');
    });

    const pinoutBtn = $('[data-act=pinout]');
    const pinoutLabel = () => {
      const verb = ctx.hasPinout() ? 'Update' : 'Insert';
      pinoutBtn.innerHTML = '<i class="fas fa-table me-1"></i><span class="pw-full-label">' + verb + ' pinout table</span><span class="pw-inline-label">Pinout</span>';
      pinoutBtn.title = verb + ' pinout table';
    };
    pinoutLabel();
    pinoutBtn.addEventListener('click', () => {
      // Just the table: it goes under the document's own Wiring heading.
      const block = PinoutSync.fromGenerated(handle.pinoutMarkdown());
      if (!block) { status('Wire something first: the pinout table lists the board pins in use.', true); return; }
      const had = ctx.hasPinout();
      if (ctx.insertPinout(block) === false) return;
      status(had ? 'Pinout table updated in the document.' : 'Pinout table inserted into the document.');
      pinoutLabel();
    });

    $('[data-act=svg]').addEventListener('click', async () => {
      download('wiring.svg', new Blob([await handle.exportSvg()], { type: 'image/svg+xml' }));
    });
    $('[data-act=png]').addEventListener('click', async () => {
      try { download('wiring.png', await handle.exportPng(2)); } catch (err) { status(err.message || String(err), true); }
    });

    $('[data-act=save]').addEventListener('click', async () => {
      const btn = $('[data-act=save]');
      btn.disabled = true;
      status('Saving…');
      try {
        const data = handle.robot();
        const svg = await rasterizeSvgImages(await handle.exportSvg());
        const resp = await ctx.apiFetch(API + '/api/projects/' + projectId + '/wiring', {
          method: 'PUT',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ data, svg }),
        });
        if (!resp.ok) {
          let detail = 'Could not save (HTTP ' + resp.status + ').';
          try { const j = await resp.json(); if (j.detail) detail = typeof j.detail === 'string' ? j.detail : detail; } catch (_) {}
          status(detail, true);
          return;
        }
        dirty = false;
        ctx.placeImage(svgUrl(projectId) + '?v=' + Date.now());
        // Parts taken out of the wiring: offer to take them off the BOM.
        const now = new Set((data.parts || []).map(p => p.part));
        const gone = [...startSlugs].filter(s => !now.has(s) && ctx.bomSlugs().includes(s));
        if (gone.length) {
          const names = gone.map(s => (library.parts.find(d => d.id === s) || { name: s }).name);
          if (window.confirm('Remove ' + names.join(', ') + ' from the Bill of Materials too?')) ctx.removeBomRows(gone);
        }
        startSlugs = now;
        // More of a part on the canvas than its Qty: offer to raise it.
        const over = WiringBom.overQty(WiringBom.entries(ctx.bomRows(), data, new Map(library.parts.map(d => [d.id, d]))));
        if (over.length && window.confirm('The wiring has more than the Bill of Materials lists:\n' +
            over.map(o => '\u2022 ' + o.name + ': ' + o.placed + ' on the canvas, Qty ' + o.qty).join('\n') +
            '\n\nRaise the Qty in the table to match?')) {
          over.forEach(o => ctx.setBomQty(o.slug, o.placed));
        }
        drawBom();
        const pin = ctx.hasPinout() ? ctx.wiringSaved(PinoutSync.fromGenerated(handle.pinoutMarkdown())) : null;
        status(pin && pin.stale
          ? 'Saved. The pinout table in the document no longer matches: Update pinout table to refresh it.'
          : 'Saved. The diagram in the document is up to date.', pin && pin.stale);
      } catch (err) {
        status(err.message || String(err), true);
      } finally {
        btn.disabled = false;
      }
    });
  }

  // --- For 3D scenes (Layers' scene/wiring2d.ts) ---
  //
  // A graphic's 3D scenes link their wires to this diagram: each placed
  // part with its ports (a header group's pins, an STS3215's "bus-1": D1 V1
  // G1, or a connector's), the connections, and the 3D sockets a catalog
  // part keeps for its model (its definition's `sockets3d`).

  // A catalog part's JSON (for the sockets it keeps), or null.
  const raws = new Map(); // slug -> Promise<object|null>
  function rawPart(slug, ctx) {
    if (!raws.has(slug)) {
      raws.set(slug, ctx.apiFetch(API + '/api/parts/' + encodeURIComponent(slug))
        .then(r => (r.ok ? r.json() : null)).catch(() => null));
    }
    return raws.get(slug);
  }

  // A part definition's ports: each pin group (in the definition's order),
  // each header with no groups, and each connector, its pins in order.
  function portsOf(def) {
    if (!def) return [];
    // A pin, with where it is on the part's picture (fractions across and
    // down), so a 3D scene can find it on the part's model.
    const pinOf = p => {
      const out = { name: String(p.name) };
      if (p.label) out.label = String(p.label);
      if (Number.isFinite(p.x) && Number.isFinite(p.y)) { out.x = p.x; out.y = p.y; }
      return out;
    };
    const grouped = new Map();
    const headers = [];
    (def.headers || []).forEach((h, i) => {
      const pins = (h.pins || []).filter(p => p && p.name);
      pins.filter(p => p.group).forEach(p => {
        if (!grouped.has(p.group)) grouped.set(p.group, []);
        grouped.get(p.group).push(pinOf(p));
      });
      const loose = pins.filter(p => !p.group);
      if (loose.length) headers.push({ id: 'header-' + (i + 1), name: h.label || ('Header ' + (i + 1)), pins: loose.map(pinOf) });
    });
    const names = new Map((def.groups || []).map(g => [g.id, g.name || g.id]));
    const order = [...new Set([...(def.groups || []).map(g => g.id), ...grouped.keys()])].filter(id => grouped.has(id));
    const groups = order.map(id => ({ id: String(id), name: String(names.get(id) || id), pins: grouped.get(id) }));
    const connectors = (def.connectors || []).map((c, i) => ({
      id: 'connector-' + (i + 1),
      name: c.label || String(c.kind || 'Connector').toUpperCase(),
      pins: (c.pins || []).filter(p => p && p.name).map(pinOf),
    })).filter(c => c.pins.length);
    return [...groups, ...headers, ...connectors];
  }

  // A catalog part's 3-D model as a 3D scene takes it ({ url, file }), or
  // null: STL or STEP only (a STEP one's link says so, as Layers reads it by
  // its name).
  function meshOf(slug, raw) {
    const fmt = raw && raw.has_mesh ? String(raw.mesh_format || 'stl').toLowerCase() : '';
    if (!/^(stl|step|stp)$/.test(fmt)) return null;
    const url = API + '/api/parts/' + encodeURIComponent(slug) + '/mesh';
    return { url: fmt === 'stl' ? url : url + '?as=' + encodeURIComponent(slug + '.' + fmt), file: slug + '.' + fmt };
  }

  // The parts list's catalog parts that have a 3-D model, for a 3D scene's
  // "From the parts list" (a battery, a board, motors): Layers SceneModels.
  async function bomModels(ctx) {
    const slugs = ctx.bomSlugs();
    const got = await Promise.all(slugs.map(async slug => {
      const raw = await rawPart(slug, ctx);
      const model = meshOf(slug, raw);
      if (!model) return null;
      return { url: model.url, file: model.file, title: (raw && raw.name) || slug, group: 'parts', slug };
    }));
    return got.filter(Boolean);
  }

  // The saved diagram as 3D scenes see it ({ parts, connections }), or null
  // when there isn't one. ctx: { projectId, bomSlugs(), apiFetch() }.
  async function diagram(ctx) {
    const { saved } = await loadSaved(ctx, ctx.projectId);
    const robot = saved && saved.data;
    if (!robot || !Array.isArray(robot.parts)) return null;
    const entry = async (id, slug, label) => {
      const [def, raw] = slug ? await Promise.all([definition(slug), rawPart(slug, ctx)]) : [null, null];
      const sockets = raw && raw.definition && raw.definition.sockets3d;
      const out = { id, name: label || (def && def.name) || (raw && raw.name) || id, ports: portsOf(def) };
      if (slug && raw) out.slug = slug;
      if (sockets && Array.isArray(sockets.sockets)) out.sockets = sockets;
      // The footprint (mm) and picture, for finding its pins on its model
      // and showing them on the picture in "Pins on the model".
      const dims = def && def.dimensions;
      if (dims && dims.width > 0 && dims.height > 0) out.size = [Number(dims.width), Number(dims.height)];
      if (def && typeof def.imageData === 'string' && def.imageData) out.image = def.imageData;
      // The catalog part's 3-D model, so a 3D scene can add it (STL or STEP;
      // a STEP one's link says so, as Layers reads it by its name).
      const model = slug ? meshOf(slug, raw) : null;
      if (model) out.model = model;
      return out;
    };
    const parts = await Promise.all(robot.parts.map(p => entry(p.id, p.lib === BOM_LIB || p.lib === LIB ? p.part : null, p.label)));
    if (robot.board) parts.unshift(await entry('board', robot.board, null));
    const connections = (robot.connections || []).map(c => {
      const out = { id: c.id, from: c.from, to: c.to };
      if (c.net) out.net = c.net;
      if (c.color) out.color = c.color;
      if (c.cable) out.cable = c.cable;
      return out;
    });
    return { parts, connections };
  }

  // Saves a changed diagram (`change(robot)` alters a copy of the saved one
  // and returns what to resolve with), with its picture drawn again. ctx: as
  // diagram's, plus placeImage(url) to refresh the picture's link in the document.
  async function saveChanged(ctx, change) {
    const { SP, saved, library } = await loadSaved(ctx, ctx.projectId);
    if (!saved || !saved.data) throw new Error('The project has no wiring diagram yet: open Wiring to start one.');
    const robot = JSON.parse(JSON.stringify(saved.data));
    robot.connections = robot.connections || [];
    const result = change(robot);
    // Drawn out of sight, for the saved picture.
    const box = document.createElement('div');
    box.setAttribute('aria-hidden', 'true');
    box.style.cssText = 'position:fixed;left:-10000px;top:0;width:1200px;height:800px;visibility:hidden;pointer-events:none';
    document.body.appendChild(box);
    let svg;
    try {
      const handle = SP.mountWiring(box, { robot, libraries: [library], onChange: () => {} });
      try { svg = await rasterizeSvgImages(await handle.exportSvg()); } finally { handle.unmount(); }
    } finally {
      box.remove();
    }
    const resp = await ctx.apiFetch(API + '/api/projects/' + ctx.projectId + '/wiring', {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ data: robot, svg }),
    });
    if (!resp.ok) throw new Error('Could not save the wiring diagram (HTTP ' + resp.status + ').');
    if (ctx.placeImage) ctx.placeImage(svgUrl(ctx.projectId) + '?v=' + Date.now());
    return result;
  }

  // Adds connections (from a 3D wire) to the saved diagram and saves it;
  // resolves with them, ids given.
  function addConnections(ctx, add) {
    return saveChanged(ctx, robot => {
      const used = new Set(robot.connections.map(c => c.id));
      const made = add.map(c => {
        let id;
        do { id = 'w' + Math.random().toString(36).slice(2, 8); } while (used.has(id));
        used.add(id);
        const out = { id, from: c.from, to: c.to };
        if (c.net) out.net = c.net;
        if (c.color) out.color = c.color;
        if (c.cable) out.cable = c.cable;
        return out;
      });
      robot.connections.push(...made);
      return made;
    });
  }

  // Moves connections' ends to other pins (a 3D wire's end moved): changes
  // are [{ id, from?, to? }] ("part.pin"); resolves with them as saved.
  function updateConnections(ctx, changes) {
    return saveChanged(ctx, robot => {
      const out = [];
      for (const ch of changes) {
        const c = robot.connections.find(x => x.id === ch.id);
        if (!c) throw new Error('The wiring diagram has no connection ' + ch.id + ' now: open Wiring to check it.');
        if (typeof ch.from === 'string' && ch.from) c.from = ch.from;
        if (typeof ch.to === 'string' && ch.to) c.to = ch.to;
        out.push({ ...c });
      }
      return out;
    });
  }

  // Keeps a model's 3D sockets on a catalog part (its definition's
  // `sockets3d`), as a new revision, so every project using it gets them.
  async function saveSockets(ctx, slug, sockets) {
    raws.delete(slug);
    const resp = await ctx.apiFetch(API + '/api/parts/' + encodeURIComponent(slug));
    if (!resp.ok) throw new Error('Could not read the catalog part (HTTP ' + resp.status + ').');
    const part = await resp.json();
    if (!part.definition) throw new Error('The catalog part has no pins yet: add them on its page first.');
    const definition = Object.assign({}, part.definition, { sockets3d: sockets });
    // An admin checks pin maps saved from projects (Admin > Parts > Pin maps to check).
    const put = await ctx.apiFetch(API + '/api/parts/' + encodeURIComponent(slug) + '/definition?change_summary=' + encodeURIComponent('3D pin map for its model'), {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(definition),
    });
    if (!put.ok) {
      let detail = 'HTTP ' + put.status;
      try { const j = await put.json(); if (typeof j.detail === 'string') detail = j.detail; } catch (_) {}
      throw new Error(detail);
    }
  }

  window.ProjectWiring = { open, pinoutFor, findImage, isWiringSrc, svgUrl, diagram, bomModels, addConnections, updateConnections, saveSockets, portsOf };
})();
