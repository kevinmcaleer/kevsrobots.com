/*
 * The project editor's four tabs: Write, Model, Parts and Wiring
 * (Kev's design pass, 2026-11-29). A project is a robot: its write-up, its
 * 3D model, its parts and how they're wired. Each gets a named tab across
 * the top, so the model isn't hidden behind an unlabelled cube any more.
 *
 * - Write: the Markdown editor, with a model card under the title (a
 *   picture of the model, what's in it, and a button to open it).
 * - Model: the project's 3D model (markdown-studio's openModel), full
 *   screen below the tabs. Done or Cancel comes back to the tab before.
 * - Parts: the parts workspace (parts-workspace.js).
 * - Wiring: the wiring diagram, full screen below the tabs.
 *
 * ProjectTabs.init(ctx), once the editor is mounted. ctx:
 *   mde            the mounted editor (openModel, closeModel, modelPicture)
 *   bar            where the tabs go (the top bar)
 *   writeEl        what Write shows (the editor's row)
 *   partsEl        what Parts shows (an empty element; filled on first visit)
 *   cardBefore     the model card goes before this element
 *   projectKey()   the project's id (for the cached picture), or null
 *   loadModel()    the project's model JSON, or null
 *   openWiring(onClose)  opens the wiring full screen
 *   parts()        the PartsWorkspace (created on first visit), with .show()
 *   partsCount()   how many parts the Bill of Materials lists
 *   onDocChange(fn)
 */
(function (root) {
  'use strict';

  const TABS = [
    { id: 'write', label: 'Write', icon: 'fa-pen-nib', title: 'The write-up' },
    { id: 'model', label: 'Model', icon: 'fa-cube', title: 'The 3D model: parts, joints and build steps' },
    { id: 'parts', label: 'Parts', icon: 'fa-microchip', title: 'Every part in the project, and what each one still needs' },
    { id: 'wiring', label: 'Wiring', icon: 'fa-plug', title: 'How the parts are wired' },
  ];

  const esc = s => String(s == null ? '' : s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]);
  const plural = (n, one, many) => n + ' ' + (n === 1 ? one : (many || one + 's'));

  function init(ctx) {
    const html = document.documentElement;
    let tab = 'write';
    // The tab to come back to when the Model or Wiring closes.
    let base = 'write';
    let overlayOpen = null; // 'model' | 'wiring' while one is open

    const nav = document.createElement('nav');
    nav.className = 'kr-tabs';
    nav.setAttribute('role', 'tablist');
    nav.setAttribute('aria-label', 'Project');
    nav.innerHTML = TABS.map(t =>
      '<button type="button" class="kr-tab' + (t.id === tab ? ' is-on' : '') + '" role="tab" data-tab="' + t.id + '" aria-selected="' + (t.id === tab) + '" title="' + esc(t.title) + '">' +
        '<i class="fas ' + t.icon + '" aria-hidden="true"></i><span>' + t.label + '</span><span class="kr-tab-count" data-count="' + t.id + '" hidden></span>' +
      '</button>').join('');
    ctx.bar.prepend(nav);

    function mark(id) {
      nav.querySelectorAll('.kr-tab').forEach(b => {
        const on = b.dataset.tab === id;
        b.classList.toggle('is-on', on);
        b.setAttribute('aria-selected', String(on));
      });
    }

    function setCount(id, n) {
      const el = nav.querySelector('[data-count="' + id + '"]');
      if (!el) return;
      el.hidden = !(n > 0);
      el.textContent = n > 0 ? String(n) : '';
    }

    // Model and Wiring sit below the tabs: the page goes to the top first,
    // and the overlay starts where the tabs end.
    function underTabs() {
      window.scrollTo(0, 0);
      html.style.setProperty('--kr-tabs-bottom', Math.max(0, Math.round(nav.getBoundingClientRect().bottom + 8)) + 'px');
    }

    function showPage(id) {
      ctx.writeEl.classList.toggle('d-none', id !== 'write');
      ctx.partsEl.hidden = id !== 'parts';
      // The Parts tab has its own completeness panel: the floating one folds to its header.
      html.classList.toggle('kr-on-parts', id === 'parts');
      if (id === 'parts') {
        const p = ctx.parts();
        if (p) p.show();
      }
      if (id === 'write' && ctx.mde && ctx.mde.view) ctx.mde.view.requestMeasure();
    }

    async function closeOverlay() {
      if (overlayOpen === 'model') await ctx.mde.closeModel();
      else if (overlayOpen === 'wiring') {
        const close = document.querySelector('.project-wiring-overlay [data-act=close]');
        if (close) close.click();
      }
    }

    async function go(id) {
      if (id === tab && !overlayOpen) return;
      if (overlayOpen) {
        if (overlayOpen === id) return;
        await closeOverlay();
        // Still open: the wiring asked whether to close without saving, and they said no.
        if (overlayOpen) return;
      }
      tab = id;
      mark(id);
      if (id === 'model') return openModel();
      if (id === 'wiring') return openWiring();
      base = id;
      showPage(id);
    }

    async function openModel() {
      underTabs();
      html.classList.add('kr-tab-overlay');
      overlayOpen = 'model';
      let saved = false;
      try {
        saved = await ctx.mde.openModel();
      } finally {
        overlayOpen = null;
        html.classList.remove('kr-tab-overlay');
        if (tab === 'model') { tab = base; mark(base); showPage(base); }
      }
      if (saved) card.refresh(true);
    }

    function openWiring() {
      underTabs();
      html.classList.add('kr-tab-overlay');
      overlayOpen = 'wiring';
      const done = () => {
        if (overlayOpen !== 'wiring') return;
        overlayOpen = null;
        html.classList.remove('kr-tab-overlay');
        if (tab === 'wiring') { tab = base; mark(base); showPage(base); }
      };
      try {
        Promise.resolve(ctx.openWiring(done)).catch(done);
      } catch (e) {
        done();
      }
    }

    nav.addEventListener('click', e => {
      const b = e.target.closest('[data-tab]');
      if (b) void go(b.dataset.tab);
    });
    // Arrow keys move between tabs.
    nav.addEventListener('keydown', e => {
      if (e.key !== 'ArrowRight' && e.key !== 'ArrowLeft') return;
      const all = [...nav.querySelectorAll('.kr-tab')];
      const at = all.indexOf(document.activeElement);
      if (at < 0) return;
      const next = all[(at + (e.key === 'ArrowRight' ? 1 : all.length - 1)) % all.length];
      next.focus();
      e.preventDefault();
    });

    const card = modelCard(ctx, () => go('model'), n => setCount('model', n));
    const countParts = () => setCount('parts', ctx.partsCount());
    countParts();
    let countTimer = 0;
    ctx.onDocChange(() => { clearTimeout(countTimer); countTimer = setTimeout(countParts, 400); });

    return { go, current: () => tab, refreshModel: () => card.refresh(true) };
  }

  // ---------------------------------------------------------------- model card

  const PIC_W = 480;
  const PIC_H = 300;

  function modelCard(ctx, open, setCount) {
    const el = document.createElement('section');
    el.className = 'kr-model-card';
    el.setAttribute('aria-label', '3D model');
    el.hidden = true;
    ctx.cardBefore.parentNode.insertBefore(el, ctx.cardBefore);
    el.addEventListener('click', e => { if (e.target.closest('[data-open-model]')) open(); });
    let drawing = 0;

    function empty() {
      el.hidden = false;
      el.classList.add('is-empty');
      el.innerHTML =
        '<div class="kr-model-card-pic kr-model-card-pic--empty" aria-hidden="true"><i class="fas fa-cube"></i></div>' +
        '<div class="kr-model-card-text">' +
          '<h2 class="kr-model-card-title">Add your robot’s 3D model</h2>' +
          '<p class="kr-model-card-meta">Add its STL or STEP files and join the parts. The assembly guide, the parts list and the animations are drawn from it.</p>' +
          '<div><button type="button" class="btn btn-sm kr-btn-publish" data-open-model><i class="fas fa-cube me-1" aria-hidden="true"></i>Start the model</button></div>' +
        '</div>';
    }

    function show(src, info) {
      el.hidden = false;
      el.classList.remove('is-empty');
      const bits = [plural(info.parts, 'part'), info.joints ? plural(info.joints, 'joint') : '', info.wires ? plural(info.wires, 'wire') : '', info.steps ? plural(info.steps, 'build step') : ''].filter(Boolean);
      el.innerHTML =
        '<button type="button" class="kr-model-card-pic" data-open-model title="Open the model">' +
          (src ? '<img src="' + esc(src) + '" alt="The project’s 3D model" width="' + PIC_W + '" height="' + PIC_H + '">' : '<span class="kr-model-card-wait"><i class="fas fa-cube"></i></span>') +
        '</button>' +
        '<div class="kr-model-card-text">' +
          '<h2 class="kr-model-card-title">3D model</h2>' +
          '<p class="kr-model-card-meta">' + esc(bits.join(' · ')) + '</p>' +
          (info.steps ? '' : '<p class="kr-model-card-hint">No build steps yet. Open the model and pick Steps to put the parts in the order they go together.</p>') +
          '<div><button type="button" class="btn btn-sm kr-btn-publish" data-open-model><i class="fas fa-cube me-1" aria-hidden="true"></i>Open the model</button></div>' +
        '</div>';
    }

    // Counts from the model's JSON, without drawing it.
    function countsOf(model) {
      const parts = (model && model.parts) || [];
      return {
        parts: parts.filter(p => !p.wire && !p.screw && !p.plug).length,
        joints: parts.filter(p => p.parent && p.joint && !p.wire).length,
        wires: parts.filter(p => p.wire).length,
        steps: ((model && model.steps) || []).filter(s => s.parts && s.parts.length).length,
      };
    }

    const cacheKey = (key, stamp) => 'kr-model-pic:' + key + ':' + stamp;
    function cached(key, stamp) {
      try { return sessionStorage.getItem(cacheKey(key, stamp)); } catch (e) { return null; }
    }
    function remember(key, stamp, url) {
      try { sessionStorage.setItem(cacheKey(key, stamp), url); } catch (e) { /* full or blocked: draw it again next time */ }
    }

    async function refresh(force) {
      const gen = ++drawing;
      const key = ctx.projectKey();
      if (!key) return empty();
      let model = null;
      try { model = await ctx.loadModel(); } catch (e) { model = null; }
      if (gen !== drawing) return;
      const info = countsOf(model);
      setCount(info.parts);
      if (!info.parts) return empty();
      const stamp = model.stamp || 0;
      const have = !force && cached(key, stamp);
      show(have || '', info);
      if (have) return;
      // Drawing it loads the 3D tools and every part's model: wait till the page is idle.
      await new Promise(r => (window.requestIdleCallback ? requestIdleCallback(r, { timeout: 2500 }) : setTimeout(r, 600)));
      if (gen !== drawing) return;
      try {
        const pic = await ctx.mde.modelPicture({ width: PIC_W, height: PIC_H });
        if (gen !== drawing || !pic) return;
        const url = await new Promise((resolve, reject) => {
          const r = new FileReader();
          r.onload = () => resolve(r.result);
          r.onerror = reject;
          r.readAsDataURL(pic.blob);
        });
        remember(key, pic.stamp, url);
        show(url, pic);
      } catch (e) {
        // No picture: the card keeps its counts and the button.
        const wait = el.querySelector('.kr-model-card-wait');
        if (wait) wait.title = 'The picture couldn’t be drawn';
      }
    }

    void refresh(false);
    return { refresh };
  }

  root.ProjectTabs = { init };
})(typeof window !== 'undefined' ? window : globalThis);
