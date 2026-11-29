/*
 * One corner for everything that floats in the project editor (Kev,
 * 2026-11-29: "points, project completeness and notifications shouldn't
 * fight for space").
 *
 * Bottom right, one column:
 *   notes        notifications, newest at the bottom: saved, shared, points
 *                earned, badges (badge-toast.js's container lives here too)
 *                and the upload progress card (#drop-progress)
 *   completeness the Project Completeness panel, always last
 *
 * While a note is showing, the completeness panel folds to its header
 * (CSS, project-tabs.css), so the column never grows past the window. At
 * most three notes show (two on a phone).
 *
 * KrCorner.note({ text, html, tone, icon, action, timeout, key })
 *   tone     'ok' | 'warn' | 'points'
 *   action   { label, href } or { label, onClick }
 *   key      a note with the same key replaces the last one
 * KrCorner.points(n, total, more)  "+10 points" note
 * KrCorner.mount(el)               puts a panel (completeness) at the bottom
 */
(function (root) {
  'use strict';

  // Three notes at most (two on a phone); an older one goes when another arrives.
  const max = () => (window.matchMedia && matchMedia('(max-width: 575.98px)').matches ? 2 : 3);
  let corner = null;
  let notes = null;

  function ensure() {
    if (corner && corner.isConnected) return corner;
    corner = document.createElement('div');
    corner.id = 'kr-corner';
    notes = document.createElement('div');
    notes.className = 'kr-corner-notes';
    notes.setAttribute('role', 'status');
    notes.setAttribute('aria-live', 'polite');
    corner.appendChild(notes);
    // Badges earned while editing join the same stack.
    let badges = document.getElementById('kr-badge-toast-container');
    if (!badges) {
      badges = document.createElement('div');
      badges.id = 'kr-badge-toast-container';
    }
    notes.appendChild(badges);
    // The upload progress card (dropping files on the editor) too.
    const drop = document.getElementById('drop-progress');
    if (drop) notes.appendChild(drop);
    document.body.appendChild(corner);
    return corner;
  }

  function mount(el) {
    ensure();
    corner.appendChild(el);
  }

  const ICONS = { ok: 'fa-circle-check', warn: 'fa-clock', points: 'fa-star' };

  function note(opts) {
    ensure();
    const o = typeof opts === 'string' ? { text: opts } : (opts || {});
    const tone = o.tone || 'ok';
    if (o.key) {
      const old = notes.querySelector('.kr-note[data-key="' + CSS.escape(o.key) + '"]');
      if (old) old.remove();
    }
    const el = document.createElement('div');
    el.className = 'kr-note kr-note--' + tone;
    if (o.key) el.dataset.key = o.key;
    const icon = document.createElement('i');
    icon.className = 'fas ' + (o.icon || ICONS[tone] || ICONS.ok) + ' kr-note-icon';
    icon.setAttribute('aria-hidden', 'true');
    const body = document.createElement('div');
    body.className = 'kr-note-body';
    if (o.html) body.innerHTML = o.html;
    else body.textContent = o.text || '';
    if (o.action && o.action.label) {
      const a = document.createElement(o.action.href ? 'a' : 'button');
      a.className = 'kr-note-action';
      a.textContent = o.action.label;
      if (o.action.href) { a.href = o.action.href; a.target = '_blank'; a.rel = 'noopener'; }
      else {
        a.type = 'button';
        a.addEventListener('click', () => { close(); o.action.onClick(); });
      }
      body.appendChild(document.createTextNode(' '));
      body.appendChild(a);
    }
    const x = document.createElement('button');
    x.type = 'button';
    x.className = 'kr-note-close';
    x.setAttribute('aria-label', 'Close');
    x.innerHTML = '<i class="fas fa-xmark" aria-hidden="true"></i>';
    x.addEventListener('click', () => close());
    el.append(icon, body, x);
    notes.appendChild(el);
    const all = notes.querySelectorAll('.kr-note');
    for (let i = 0; i < all.length - max(); i++) all[i].remove();

    let timer = 0;
    function close() {
      clearTimeout(timer);
      if (!el.isConnected) return;
      el.classList.add('is-leaving');
      setTimeout(() => el.remove(), 180);
    }
    const life = o.timeout === 0 ? 0 : (o.timeout || 7000);
    // Hovering keeps a note to read it.
    const arm = () => { if (life) timer = setTimeout(close, life); };
    el.addEventListener('mouseenter', () => clearTimeout(timer));
    el.addEventListener('mouseleave', arm);
    arm();
    return { el, close };
  }

  function points(n, total, more) {
    const s = n === 1 ? '' : 's';
    let html = '<strong>+' + n + ' point' + s + '</strong>';
    if (total != null) html += ' <span class="kr-note-sub">' + total + ' in all</span>';
    if (more) html += '<div class="kr-note-sub">' + String(more).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]) + '</div>';
    return note({ html, tone: 'points', key: 'points' });
  }

  root.KrCorner = { note, points, mount, ensure };
})(typeof window !== 'undefined' ? window : globalThis);
