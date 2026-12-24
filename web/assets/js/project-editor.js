/**
 * Project Editor — vanilla JS for creating/editing projects.
 * Talks to the Projects API at projects.kevsrobots.com.
 */
(function () {
  const API = 'https://projects.kevsrobots.com';
  // This script's own ?v= (the site build time). The vendored modules loaded
  // with import() carry it too, so a re-vendored Layers or mermaid-tools isn't
  // served from a stale browser cache (their URLs never change otherwise).
  const STAMP = (() => {
    try {
      const v = new URL(document.currentScript.src).searchParams.get('v');
      return v ? '?v=' + encodeURIComponent(v) : '';
    } catch (_) {
      return '';
    }
  })();
  // Grammar, Look Up and Synonyms (stacks/language-tools). Spelling works without it.
  const LANGUAGE_API = 'https://language.kevsrobots.com';
  const params = new URLSearchParams(window.location.search);
  const projectId = params.get('id');
  let currentProject = null;
  // Feature usage (kr-track.js, Chatter feature_events): what people do in Projects.
  const track = (event, props) => { if (window.krTrack) window.krTrack('projects', event, props); };
  let autoSaveTimer = null;

  // DOM elements
  const editorContainer = document.getElementById('editor-container');
  const authRequired = document.getElementById('auth-required');
  const titleInput = document.getElementById('project-title');
  const titleWarningEl = document.getElementById('title-needs-attention');
  const descInput = document.getElementById('project-description');

  // Issue: early-adopter projects all defaulted to "Untitled Project".
  // Show the warning banner + flag the input whenever the title is empty
  // or still the literal default. Called on load + every input change so
  // the nudge disappears the moment they start typing a real name.
  function updateTitleWarning() {
    if (!titleInput || !titleWarningEl) return;
    const v = (titleInput.value || '').trim();
    const needsWork = !v || v.toLowerCase() === 'untitled project';
    titleWarningEl.classList.toggle('d-none', !needsWork);
    titleInput.classList.toggle('border-warning', needsWork);
    titleInput.classList.toggle('border-2', needsWork);
    if (needsWork) {
      titleInput.setAttribute('aria-invalid', 'true');
    } else {
      titleInput.removeAttribute('aria-invalid');
    }
  }
  if (titleInput) {
    titleInput.addEventListener('input', updateTitleWarning);
  }

  const contentEditor = document.getElementById('content-editor');
  const difficultySelect = document.getElementById('project-difficulty');
  const timeInput = document.getElementById('project-time');
  const tagsContainer = document.getElementById('tags-container');
  const tagInput = document.getElementById('tag-input');
  const saveIndicator = document.getElementById('save-indicator');
  // --- Auth ---
  const IS_LOCAL = location.hostname === 'localhost'
    || location.hostname === '0.0.0.0'
    || location.hostname === 'local.kevsrobots.com';

  function apiFetch(url, opts) {
    return ProjectAuth.apiFetch(url, opts || {});
  }

  // A bar over the text when a code box uses a pin the wiring doesn't (#590).
  // The author's own request reads the working copy's wiring.
  (function watchCodeAndWiring() {
    const bar = document.getElementById('code-wiring-bar');
    if (!bar || !window.ProjectLive || !projectId) return;
    ProjectLive.watchWarnings(bar, () =>
      apiFetch(API + '/api/projects/' + projectId + '/wiring', { credentials: 'include' })
        .then(r => (r.ok ? r.json() : null))
        .then(body => (body && body.data) || null));
  })();

  async function checkAuth() {
    try {
      const resp = await apiFetch(API + '/api/projects/my/list');
      if (resp.status === 401) {
        if (IS_LOCAL) {
          showDevLogin();
        } else {
          authRequired.classList.remove('d-none');
        }
        return false;
      }
      editorContainer.classList.remove('d-none');
      return true;
    } catch (e) {
      if (IS_LOCAL) {
        showDevLogin();
      } else {
        authRequired.classList.remove('d-none');
      }
      return false;
    }
  }

  function showDevLogin() {
    authRequired.innerHTML = `
      <div class="kr-dev-login">
        <h5>Local Dev Login</h5>
        <p class="small text-muted">Secure cookies don't work over HTTP. Generate a token on the server.</p>
        <p class="small text-muted mb-1"><strong>Long-lived token (recommended — 30 days, survives Jekyll rebuilds):</strong><br>
          <code>docker exec chatter-chatter-1 python -c "from datetime import timedelta; from app.utils import create_access_token; print(create_access_token({'sub': 'kev'}, expires_delta=timedelta(days=30)))"</code>
        </p>
        <p class="small text-muted mb-1"><strong>Short-lived (default expiry):</strong><br>
          <code>docker exec chatter-chatter-1 python -c "from app.utils import create_access_token; print(create_access_token({'sub': 'kev'}))"</code>
        </p>
        <p class="small text-muted">Paste the token below.</p>
        <div class="input-group mb-2">
          <input type="text" id="dev-token-input" class="form-control form-control-sm" placeholder="Paste JWT token...">
          <button class="btn btn-sm btn-primary" onclick="(function(){ var t=document.getElementById('dev-token-input').value.trim(); if(t){localStorage.setItem('dev_jwt_token',t);location.reload();} })()">Set Token</button>
        </div>
        <small class="text-muted">Token is saved in localStorage and persists across reloads (and Jekyll hot-rebuilds).</small>
      </div>
    `;
    authRequired.classList.remove('d-none');
  }

  // --- Load existing project ---
  async function loadProject() {
    if (!projectId) return;
    try {
      const resp = await apiFetch(API + '/api/projects/' + projectId, { credentials: 'include' });
      if (!resp.ok) return;
      currentProject = await resp.json();
      titleInput.value = currentProject.title || '';
      updateTitleWarning();
      descInput.value = currentProject.short_description || '';
      projectVideos = await fetchVideos();
      setEditorValue(withVideosSection(
        withRepoSection(currentProject.content_md, currentProject.code_repo_url), projectVideos));
      difficultySelect.value = currentProject.difficulty || '';
      timeInput.value = currentProject.estimated_minutes || '';
      updateVersionBar();
      refreshVersions();
      renderTags(currentProject.tags || []);
      loadFiles();
      loadImages();
      loadLegacySchematic();
    } catch (e) {
      console.error('Failed to load project:', e);
    }
  }

  // A schematic from the old schematic editor (issue #273): offer it until
  // the owner redraws it in the electronics workspace.
  async function loadLegacySchematic() {
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/schematic', { credentials: 'include' }).catch(() => null);
    if (!resp || !resp.ok) return;
    const schematic = await resp.json();
    if (!schematic.schematic_data) return;
    // Redrawn in the electronics workspace: the wiring replaces it.
    const wiring = await apiFetch(API + '/api/projects/' + currentProject.id + '/wiring', { credentials: 'include' }).catch(() => null);
    if (wiring && wiring.ok) return;
    const link = document.getElementById('legacy-schematic-link');
    link.href = '/projects/schematic/edit.html?id=' + encodeURIComponent(currentProject.id);
    document.getElementById('legacy-schematic').classList.remove('d-none');
  }

  // --- Code repository section ---
  // The repository link is a `/` section of the document ("Code
  // repository", project-sections.js). The project's code_repo_url is
  // kept in step with the first link in that section, so the view page's
  // View Code button and the README export still have it.
  const REPO_SECTION = 'code-repository';
  const URL_RE = /https?:\/\/[^\s<>()\[\]]+/;

  // The section's first link, '' when the section has none yet, or null
  // when there's no section.
  function repoUrlFromMarkdown(markdown) {
    let found = null, inSection = false, level = 0, fence = null;
    for (const line of String(markdown || '').split('\n')) {
      const f = line.match(/^ {0,3}(`{3,}|~{3,})/);
      if (f) {
        if (fence === null) fence = f[1];
        else if (f[1][0] === fence[0] && f[1].length >= fence.length) fence = null;
        continue;
      }
      if (fence !== null) continue;
      const h = line.match(/^ {0,3}(#{1,6})\s+(.+?)\s*#*\s*$/);
      if (h) {
        const section = window.ProjectSections && ProjectSections.match(h[2]);
        if (inSection && h[1].length <= level) inSection = false;
        if (section && section.id === REPO_SECTION) { inSection = true; level = h[1].length; found = ''; }
        continue;
      }
      if (inSection) {
        const m = line.match(URL_RE);
        if (m) return m[0].replace(/[.,;:!?'"]+$/, '');
      }
    }
    return found;
  }

  // A project saved before the section existed has only code_repo_url:
  // give it the section, so the link stays editable. It's saved with the
  // next edit.
  function withRepoSection(markdown, url) {
    const md = markdown || '';
    if (!url || repoUrlFromMarkdown(md) !== null) return md;
    const heading = ProjectSections.get(REPO_SECTION).heading;
    return md.replace(/\s*$/, '') + (md.trim() ? '\n\n' : '') + '# ' + heading + '\n\n' + url + '\n';
  }

  // --- Save ---
  // The save state is a cloud at the right end of the editor's toolbar,
  // which stays on screen deep in a long write-up: a plain cloud when saved,
  // turning arrows while saving (or about to), a cross when it couldn't save.
  // ``msg`` is its tooltip. The top bar's text is only for when the editor
  // isn't up (or is an older bundle without setSaveStatus).
  function showSaveStatus(status, msg) {
    if (mde && mde.setSaveStatus) {
      saveIndicator.textContent = '';
      mde.setSaveStatus(status, msg);
      return;
    }
    saveIndicator.className = 'save-' + status;
    saveIndicator.textContent = msg || { saving: 'Saving...', saved: 'Saved', error: 'Save failed' }[status];
    if (status === 'saved') setTimeout(() => { saveIndicator.textContent = ''; }, 2000);
  }

  // After a failed save, try again on its own (the text is kept on this
  // device by the editor's draft meanwhile), and as soon as we're back online.
  const SAVE_RETRY_MS = 15000;
  let lastSaveFailed = false;
  function saveFailed(what) {
    lastSaveFailed = true;
    const why = navigator.onLine === false ? "you're offline" : "the server didn't answer";
    showSaveStatus('error', what + ' (' + why + '). Trying again shortly; your text is kept on this device meanwhile.');
    if (!autoSaveTimer) autoSaveTimer = setTimeout(saveProject, SAVE_RETRY_MS);
  }
  window.addEventListener('online', () => {
    if (lastSaveFailed) scheduleAutoSave();
  });

  async function saveProject() {
    const content = getEditorValue();
    const data = {
      title: titleInput.value || 'Untitled Project',
      short_description: descInput.value || null,
      content_md: content || null,
      difficulty: difficultySelect.value || null,
      estimated_minutes: timeInput.value ? parseInt(timeInput.value) : null,
      code_repo_url: repoUrlFromMarkdown(content) || null,
      tags: getCurrentTags(),
    };
    // The first gallery picture is the cover (see coverUrl).
    const cover = coverUrl(content);
    if (cover) data.cover_image = cover;

    // Saving now, so a pending autosave (or retry) isn't needed.
    if (autoSaveTimer) { clearTimeout(autoSaveTimer); autoSaveTimer = null; }
    // Another tab or a restore changed the project: never overwrite it.
    if (staleTab) return;
    showSaveStatus('saving');
    try {
      let resp;
      if (currentProject) {
        // Issue #437: the server refuses (409 stale) if the project changed
        // since this tab last saw it.
        if (currentProject.updated_at) data.expected_updated_at = currentProject.updated_at;
        resp = await apiFetch(API + '/api/projects/' + currentProject.id, {
          method: 'PUT', credentials: 'include',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(data),
        });
        if (resp.status === 409) {
          markStale();
          return;
        }
      } else {
        // Issue #260: a new project is a private draft until published.
        resp = await apiFetch(API + '/api/projects', {
          method: 'POST', credentials: 'include',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(Object.assign({ status: 'draft' }, data)),
        });
      }
      if (!resp.ok) throw new Error(await resp.text());
      const wasNew = !currentProject;
      currentProject = await resp.json();
      if (wasNew) track('project.created', { project: currentProject.id });
      if (!projectId) {
        history.replaceState(null, '', '?id=' + currentProject.id);
      }
      if (projectVideos === null && !projectId) projectVideos = [];
      // The Publish button, the "Unpublished changes" pill and the View
      // link follow what the server says about the working copy now.
      updateVersionBar();
      lastSaveFailed = false;
      // More was typed while this save was in flight: that's still to save.
      showSaveStatus(autoSaveTimer ? 'saving' : 'saved');
      syncVideos(content);
      syncBom(content);
      // The server has this text now, so the editor's local draft of it
      // can go (unless more was typed while the save was in flight).
      if (mde && mde.getDoc() === (data.content_md || '')) mde.clearDraft();
      // Issue #106: surface any badges awarded by this save (typically
      // only on the initial create, but the API may award one on a PUT
      // too if e.g. setting status -> completed crosses a threshold).
      if (window.BadgeToast && currentProject) {
        BadgeToast.fromResponse(currentProject);
      }
    } catch (e) {
      console.error('Save failed:', e);
      saveFailed("Couldn't save your changes");
    }
  }

  function scheduleAutoSave() {
    if (staleTab) return;
    if (autoSaveTimer) clearTimeout(autoSaveTimer);
    autoSaveTimer = setTimeout(saveProject, 3000);
    // The cloud turns from the first change: it isn't saved yet.
    showSaveStatus('saving', 'Saving your changes in a moment…');
  }

  // --- Versions (epic #433) ---
  // The row the editor saves into is the WORKING COPY; readers see the live
  // version. Publish makes the working copy the next version and puts it
  // live; the drop-down lists the versions and restores one as the working
  // copy (after saving the working copy as an unpublished version).
  const V = window.ProjectVersions;
  const publishBtn = document.getElementById('publish-btn');
  const publishBtnLabel = document.getElementById('publish-btn-label');
  const versionsBtn = document.getElementById('versions-btn');
  const versionsLabel = document.getElementById('versions-label');
  const versionsMenu = document.getElementById('versions-menu');
  const unpublishedPill = document.getElementById('unpublished-pill');
  const archiveBtn = document.getElementById('archive-btn');
  const unpublishBtn = document.getElementById('unpublish-btn');
  const compareLiveBtn = document.getElementById('compare-live-btn');
  let versionList = null; // the last GET /versions
  let staleTab = false;
  let publishing = false;

  function isLive() { return !!(currentProject && currentProject.live_number); }

  function liveUrl() {
    // Issue #152: the canonical /projects/<owner>/<slug> URL, or ?id= for a
    // row without a slug.
    return (currentProject.slug && currentProject.author_username)
      ? '/projects/' + encodeURIComponent(currentProject.author_username) + '/' + encodeURIComponent(currentProject.slug)
      : '/projects/view.html?id=' + currentProject.id;
  }

  function previewUrl(version) {
    return '/projects/view.html?id=' + currentProject.id + '&version=' + encodeURIComponent(version);
  }

  // The top bar from currentProject: Publish's three states, the drop-down
  // label, the pill, View (or Preview before the first publish) and the
  // ⋯ menu's Archive / Unpublish.
  function updateVersionBar() {
    if (!currentProject) {
      if (publishBtn) publishBtn.disabled = true;
      return;
    }
    const live = currentProject.live_number;
    const changed = !!currentProject.has_unpublished_changes;
    if (publishBtn) {
      publishBtn.disabled = publishing || staleTab || (live != null && !changed);
      publishBtnLabel.textContent = live == null ? 'Publish' : (changed ? 'Publish changes' : 'Published · up to date');
      publishBtn.title = live == null
        ? 'Make this project public, as version 1'
        : (changed ? 'Readers see v' + live + '. Publish your working copy as the next version.' : 'Readers see your working copy as it is now.');
    }
    if (versionsLabel) versionsLabel.textContent = live == null ? 'v0 · not published yet' : 'Working copy · v' + live + ' live';
    if (unpublishedPill) unpublishedPill.classList.toggle('d-none', !(live != null && changed));
    const viewToggle = document.getElementById('view-toggle-btn');
    if (viewToggle) {
      viewToggle.classList.remove('d-none');
      // Issue #438: View is the live page; before the first publish it's a
      // preview of the working copy. Both open in a new tab so autosave
      // keeps running here.
      viewToggle.href = live == null ? previewUrl('working') : liveUrl();
      document.getElementById('view-toggle-label').textContent = live == null ? 'Preview' : 'View';
      viewToggle.title = live == null ? 'See the page as readers will, once published' : 'The live page readers see';
    }
    const archived = currentProject.status === 'archived';
    if (archiveBtn) document.getElementById('archive-btn-label').textContent = archived ? 'Unarchive' : 'Archive project';
    if (archiveBtn) archiveBtn.title = archived
      ? 'Back on the hub, search and your profile'
      : 'Hide it from the hub, search and your profile without deleting it. The live page still works by link.';
    if (unpublishBtn) unpublishBtn.classList.toggle('d-none', live == null);
    if (compareLiveBtn) compareLiveBtn.classList.toggle('d-none', !(live != null && changed));
  }

  async function refreshVersions() {
    if (!currentProject) { renderVersionsMenu(); return null; }
    try {
      const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/versions', { credentials: 'include' });
      if (!resp.ok) return null;
      versionList = await resp.json();
      currentProject.live_number = versionList.live_number;
      currentProject.has_unpublished_changes = versionList.has_unpublished_changes;
      updateVersionBar();
      renderVersionsMenu();
      return versionList;
    } catch (e) {
      console.error('Could not load the versions', e);
      return null;
    }
  }

  function renderVersionsMenu() {
    if (!versionsMenu) return;
    const rows = (versionList && versionList.versions) || [];
    const changed = currentProject && currentProject.has_unpublished_changes;
    let html = '<div class="kr-version-row is-current"><span class="kr-version-name"><i class="fas fa-check me-1" aria-hidden="true"></i>Working copy (editing)</span>' +
      (currentProject && currentProject.live_number != null
        ? '<span class="kr-version-when">' + (changed ? 'Has changes that aren’t live yet' : 'The same as the live version') + '</span>'
        : '') + '</div>';
    if (!rows.length) {
      html += '<div class="kr-versions-empty">v0 — nothing published yet. Press <strong>Publish</strong> when the write-up is ready; that becomes version 1.</div>';
    }
    rows.forEach(v => {
      const when = v.published_at || v.created_at;
      const actions = ['<a href="' + V.esc(previewUrl(v.number)) + '" target="_blank" rel="noopener">View</a>'];
      if (v.is_live) {
        if (changed) actions.push('<button type="button" data-restore="' + v.number + '">Discard unpublished changes</button>');
      } else {
        actions.push('<button type="button" data-restore="' + v.number + '">Restore</button>');
      }
      actions.push('<button type="button" data-compare="' + v.number + '">Compare</button>');
      if (!v.is_live) actions.push('<button type="button" class="kr-version-delete" data-delete="' + v.number + '">Delete</button>');
      html += '<div class="kr-version-row">' +
        '<span class="kr-version-name' + (v.is_live ? ' kr-version-live' : '') + '">' + V.esc(V.label(v)) + '</span>' +
        '<span class="kr-version-when">' + V.esc(V.date(when, true)) + (v.title ? ' · ' + V.esc(v.title) : '') + '</span>' +
        (v.note && v.kind === 'published' ? '<span class="kr-version-note">“' + V.esc(v.note) + '”</span>' : '') +
        '<div class="kr-version-actions">' + actions.join('') + '</div></div>';
    });
    versionsMenu.innerHTML = html;
  }

  if (versionsBtn) versionsBtn.addEventListener('show.bs.dropdown', () => { renderVersionsMenu(); refreshVersions(); });
  if (versionsMenu) versionsMenu.addEventListener('click', e => {
    const restore = e.target.closest('[data-restore]');
    const compareBtn = e.target.closest('[data-compare]');
    const del = e.target.closest('[data-delete]');
    if (restore) restoreVersion(Number(restore.dataset.restore));
    else if (compareBtn) compareVersion(Number(compareBtn.dataset.compare));
    else if (del) deleteVersion(Number(del.dataset.delete));
  });

  // Everything this tab has typed is on the server: the pending autosave
  // runs now, and the Bill of Materials / video rows it rewrites have
  // finished. False when the save failed (nothing more should happen).
  async function flushSave() {
    if (staleTab) return false;
    if (autoSaveTimer || !currentProject || getEditorValue() !== (currentProject.content_md || '')) {
      await saveProject();
    }
    if (lastSaveFailed || staleTab || !currentProject) return false;
    await Promise.all([bomSync, videoSync]).catch(() => {});
    return true;
  }

  function closeVersionsMenu() {
    if (versionsBtn && window.bootstrap && bootstrap.Dropdown) {
      const dd = bootstrap.Dropdown.getInstance(versionsBtn);
      if (dd) dd.hide();
    }
  }

  async function publishProject() {
    if (publishing) return;
    if (!currentProject) { await saveProject(); if (!currentProject) return; }
    const first = currentProject.live_number == null;
    const numbers = ((versionList && versionList.versions) || []).map(v => v.number);
    const next = (numbers.length ? Math.max.apply(null, numbers) : 0) + 1;
    const live = currentProject.live_number;
    const answer = await V.dialog({
      title: first ? 'Publish this project?' : 'Publish your changes?',
      body: first
        ? 'It becomes visible to everyone on kevsrobots.com as version 1. You can keep editing afterwards: readers only see new changes when you publish again.'
        : 'v' + next + ' goes live now, and readers see this version. v' + live + ' stays in your version list.',
      confirm: first ? 'Publish' : 'Publish v' + next,
      // #441: an optional note, shown in the version list (never to readers).
      input: { label: 'What changed? (optional, only you see this)', maxlength: 200, placeholder: first ? 'First version' : 'e.g. Added the battery wiring' },
    });
    if (!answer.ok) return;
    publishing = true;
    updateVersionBar();
    try {
      if (!(await flushSave())) {
        showSaveStatus('error', "Couldn't publish: your latest changes aren't saved yet. Try again in a moment.");
        return;
      }
      const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/publish', {
        method: 'POST', credentials: 'include',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ note: answer.value || null }),
      });
      if (resp.status === 409) {
        // Nothing to publish: the working copy is the live version.
        currentProject.has_unpublished_changes = false;
        return;
      }
      if (!resp.ok) throw new Error('HTTP ' + resp.status);
      const result = await resp.json();
      currentProject = result.project;
      track('project.published', { project: currentProject.id, version: result.version.number });
      showToast('v' + result.version.number + ' is live.', { href: liveUrl(), label: 'View' });
      if (window.BadgeToast) BadgeToast.fromResponse(currentProject);
    } catch (e) {
      console.error('Publish failed:', e);
      showSaveStatus('error', "Couldn't publish. Your work is saved.");
    } finally {
      publishing = false;
      updateVersionBar();
      refreshVersions();
    }
  }
  if (publishBtn) publishBtn.addEventListener('click', publishProject);

  // Issue #437: restore version n as the working copy. The working copy is
  // saved first as an unpublished version, so there is always a way back.
  // The page then reloads from the server (the same path as opening the
  // editor), after the editor's local draft is cleared so stale text isn't
  // offered back.
  async function restoreVersion(number, opts) {
    opts = opts || {};
    closeVersionsMenu();
    const target = ((versionList && versionList.versions) || []).find(v => v.number === number);
    const discard = target && target.is_live;
    if (!opts.skipConfirm) {
      const answer = await V.dialog({
        title: discard ? 'Discard your unpublished changes?' : 'Restore ' + (target ? V.name(target) : 'v' + number) + ' as your working copy?',
        body: (discard
          ? 'Your working copy goes back to the live version (v' + number + '). '
          : '') +
          'Your current work is saved first as an unpublished version, so you can always get back to it. Nothing changes on the live page until you publish.',
        confirm: discard ? 'Discard changes' : 'Restore',
      });
      if (!answer.ok) return;
    }
    if (!(await flushSave())) {
      showSaveStatus('error', "Couldn't restore: your latest changes aren't saved yet, so nothing was changed. Try again in a moment.");
      return;
    }
    try {
      const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/versions/' + number + '/restore', {
        method: 'POST', credentials: 'include',
      });
      if (!resp.ok) throw new Error('HTTP ' + resp.status);
      const result = await resp.json();
      if (mde) mde.clearDraft();
      try {
        sessionStorage.setItem('projects.restored.' + currentProject.id, JSON.stringify({
          restored: result.restored, saved_as: result.saved_as, discard: !!discard,
        }));
      } catch (_) {}
      // Nothing may save over the restored copy on the way out.
      staleTab = true;
      window.location.reload();
    } catch (e) {
      console.error('Restore failed:', e);
      showSaveStatus('error', "Couldn't restore that version. Your working copy is unchanged.");
    }
  }

  // After the reload a restore does: say what happened, with Undo.
  function showRestoredToast() {
    if (!projectId) return;
    let info = null;
    try {
      const key = 'projects.restored.' + projectId;
      info = JSON.parse(sessionStorage.getItem(key) || 'null');
      sessionStorage.removeItem(key);
    } catch (_) {}
    if (!info) return;
    const what = info.discard ? 'Discarded your unpublished changes.' : 'Restored v' + info.restored + '.';
    if (info.saved_as) {
      showToast(what + ' Your previous work is saved as Unpublished (v' + info.saved_as + ').', {
        label: 'Undo', onClick: () => restoreVersion(info.saved_as, { skipConfirm: true }),
      });
    } else {
      showToast(what);
    }
  }

  async function snapshotOf(number) {
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/versions/' + number, { credentials: 'include' });
    if (!resp.ok) throw new Error('HTTP ' + resp.status);
    return resp.json();
  }

  // The working copy, shaped like a version's snapshot (for Compare).
  async function workingSnapshot() {
    await flushSave();
    const get = async path => {
      const resp = await apiFetch(API + '/api/projects/' + currentProject.id + path, { credentials: 'include' });
      return resp.ok ? resp.json() : null;
    };
    const [bom, images, files, wiring, diagrams] = await Promise.all([
      get('/bom'), get('/images'), get('/files'), get('/wiring'), get('/diagrams'),
    ]);
    const full = diagrams ? await Promise.all(diagrams.map(d => get('/diagrams/' + d.id))) : [];
    return {
      title: currentProject.title,
      short_description: currentProject.short_description,
      content_md: getEditorValue(),
      difficulty: currentProject.difficulty,
      estimated_minutes: currentProject.estimated_minutes,
      tags: currentProject.tags || [],
      bom: bom || [],
      images: (images || []).map(i => ({ id: i.id })),
      files: (files || []).map(f => ({ id: f.id })),
      wiring: wiring ? { data: wiring.data } : null,
      diagrams: Object.fromEntries(full.filter(Boolean).map(d => [String(d.id), { data: d.data }])),
    };
  }

  // #441: the working copy (or the next version up) against version n.
  async function compareVersion(number) {
    closeVersionsMenu();
    try {
      const older = await snapshotOf(number);
      const mine = await workingSnapshot();
      await V.compare(
        { label: older.kind === 'unpublished' ? 'Unpublished v' + number : 'v' + number + (older.is_live ? ' (live)' : ''), snapshot: older.snapshot },
        { label: 'Working copy', snapshot: mine },
      );
    } catch (e) {
      console.error('Compare failed:', e);
      showToast("Couldn't load that version to compare.");
    }
  }
  if (compareLiveBtn) compareLiveBtn.addEventListener('click', () => {
    if (currentProject && currentProject.live_number) compareVersion(currentProject.live_number);
  });

  // Issue #440: delete a version that isn't live. Its number is never reused.
  async function deleteVersion(number) {
    closeVersionsMenu();
    const target = ((versionList && versionList.versions) || []).find(v => v.number === number);
    const when = target ? V.date(target.published_at || target.created_at, true) : '';
    const answer = await V.dialog({
      title: 'Delete ' + (target ? V.name(target) : 'v' + number) + '?',
      body: 'The version from ' + when + ' is deleted for good, with any pictures only it used. The live page and your working copy don’t change.',
      confirm: 'Delete version', danger: true,
    });
    if (!answer.ok) return;
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/versions/' + number, {
      method: 'DELETE', credentials: 'include',
    });
    if (!resp.ok) showToast("Couldn't delete that version.");
    refreshVersions();
  }

  // Issue #440: Unpublish takes the page off the site and keeps the versions.
  if (unpublishBtn) unpublishBtn.addEventListener('click', async () => {
    if (!currentProject) return;
    const answer = await V.dialog({
      title: 'Take this project off kevsrobots.com?',
      body: 'Readers won’t find it any more. Your versions are kept, and you can publish again any time.',
      confirm: 'Unpublish', danger: true,
    });
    if (!answer.ok) return;
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/unpublish', {
      method: 'POST', credentials: 'include',
    });
    if (!resp.ok) { showToast("Couldn't unpublish the project."); return; }
    currentProject = await resp.json();
    updateVersionBar();
    refreshVersions();
    showToast('Unpublished. Only you can see this project now.');
  });

  // Archive keeps the live version live, but off the hub, search and profile.
  if (archiveBtn) archiveBtn.addEventListener('click', async () => {
    if (!currentProject) { await saveProject(); if (!currentProject) return; }
    const archived = currentProject.status === 'archived';
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + (archived ? '/unarchive' : '/archive'), {
      method: 'POST', credentials: 'include',
    });
    if (!resp.ok) { showToast("Couldn't change that. Try again."); return; }
    currentProject = await resp.json();
    updateVersionBar();
    showToast(archived ? 'Back on the hub and your profile.' : 'Archived: hidden from the hub, search and your profile. The page still works by link.');
  });

  // Issue #437: another tab saved (or restored) after this one loaded.
  function markStale() {
    staleTab = true;
    if (autoSaveTimer) { clearTimeout(autoSaveTimer); autoSaveTimer = null; }
    document.getElementById('stale-notice').classList.remove('d-none');
    showSaveStatus('error', 'Not saved: this project was changed in another tab. Reload to carry on.');
    updateVersionBar();
  }
  const staleReload = document.getElementById('stale-reload-btn');
  if (staleReload) staleReload.addEventListener('click', () => window.location.reload());

  // The editor's own ?restore=N link (the project page's "Restore as
  // working copy" goes through the same dialog as the drop-down).
  async function restoreFromLink() {
    const n = Number(params.get('restore'));
    if (!n || !currentProject) return;
    history.replaceState(null, '', '?id=' + currentProject.id);
    if (!versionList) await refreshVersions();
    restoreVersion(n);
  }

  // Where page n starts in the Markdown: the first line with text after
  // the (n-1)th top-level <!-- page --> line (not in a code block), with
  // the marker's start for the scroll. Pages with no text are skipped, as
  // project-pages.js drops them. Null for page 1 or past the last page.
  function pageStart(markdown, n) {
    const lines = markdown.split('\n');
    const pages = [{ marker: 0, text: null }];
    let pos = 0;
    let fence = null;
    for (const line of lines) {
      const f = line.match(/^ {0,3}(`{3,}|~{3,})/);
      if (fence) { if (f && f[1][0] === fence[0] && f[1].length >= fence.length) fence = null; }
      else if (f) fence = f[1];
      const page = pages[pages.length - 1];
      if (!fence && !f && /^ {0,3}<!--\s*page(?:\s*break)?\s*-->\s*$/i.test(line)) {
        pages.push({ marker: pos, text: null });
      } else if (page.text === null && line.trim()) {
        page.text = pos;
      }
      pos += line.length + 1;
    }
    const filled = pages.filter(p => p.text !== null);
    return n > 1 && n <= filled.length ? filled[n - 1] : null;
  }

  // The project page's Edit link says which page the author was reading
  // (?page=N): put the cursor at that page's start, with its "Page N" rule
  // just below the sticky toolbar. Scroll again once pictures above have
  // taken their height, unless the author has scrolled by then.
  function openAtPageFromLink() {
    const n = Number(params.get('page'));
    if (!n || !mde || !mde.view) return;
    if (currentProject) history.replaceState(null, '', '?id=' + currentProject.id);
    const view = mde.view;
    const start = pageStart(view.state.doc.toString(), n);
    if (!start) return;
    view.dispatch({ selection: { anchor: start.text } });
    try { view.contentDOM.focus({ preventScroll: true }); } catch (e) { /* older browsers */ }
    let moved = false;
    const stop = () => { moved = true; };
    ['wheel', 'touchmove', 'keydown', 'mousedown'].forEach(ev =>
      window.addEventListener(ev, stop, { once: true, passive: true }));
    const scroll = () => {
      if (moved) return;
      const bar = document.querySelector('#content-markdown-pane .mde-toolbar');
      const below = bar ? Math.max(0, bar.getBoundingClientRect().bottom) : 120;
      const top = view.lineBlockAt(start.marker).top + view.documentTop;
      window.scrollTo({ top: Math.max(0, top + window.scrollY - below - 12) });
    };
    requestAnimationFrame(scroll);
    [150, 600, 1500].forEach(ms => setTimeout(scroll, ms));
  }

  const deleteBtn = document.getElementById('delete-btn');
  if (deleteBtn) deleteBtn.addEventListener('click', async () => {
    if (!currentProject) return;
    if (!confirm('Delete this project? This cannot be undone.')) return;
    try {
      await apiFetch(API + '/api/projects/' + currentProject.id, {
        method: 'DELETE', credentials: 'include',
      });
      window.location.href = '/projects/hub';
    } catch (e) { console.error(e); }
  });

  // --- Tags ---
  // Keyword -> tag map for auto-detection. Keys are matched case-insensitively
  // as whole words/phrases against the markdown content (with fenced/inline
  // code blocks and URLs stripped). Extend this map as new maker topics emerge.
  const AUTO_TAG_KEYWORDS = {
    'arduino': 'arduino',
    'raspberry pi': 'raspberry-pi',
    'raspi': 'raspberry-pi',
    'rpi': 'raspberry-pi',
    '3d print': '3d-printing',
    '3d-print': '3d-printing',
    '3d printing': '3d-printing',
    '3d printed': '3d-printing',
    'laser cut': 'laser-cutting',
    'laser-cut': 'laser-cutting',
    'laser cutting': 'laser-cutting',
    'laser cutter': 'laser-cutting',
    'micropython': 'micropython',
    'circuitpython': 'circuitpython',
    'esp32': 'esp32',
    'esp8266': 'esp8266',
    'pico': 'raspberry-pi-pico',
    'rp2040': 'raspberry-pi-pico',
    'rp2350': 'raspberry-pi-pico',
    'cnc': 'cnc',
    'servo': 'servo',
    'stepper': 'stepper-motor',
    'stepper motor': 'stepper-motor',
    'motor': 'motors',
    'python': 'python',
    'c++': 'cpp',
    'cpp': 'cpp',
    'robot': 'robotics',
    'robotics': 'robotics',
    'pcb': 'electronics',
    'kicad': 'electronics',
    'circuit': 'electronics',
    'openscad': 'cad',
    'fusion 360': 'cad',
    'freecad': 'cad',
    'oled': 'display',
    'ssd1306': 'display',
    'lcd': 'display',
    'bluetooth': 'bluetooth',
    'ble': 'bluetooth',
    'wifi': 'wifi',
    'wi-fi': 'wifi',
    'i2c': 'i2c',
    'spi': 'spi',
    'uart': 'uart',
    'sensor': 'sensors',
    'lidar': 'lidar',
    'camera': 'camera',
    'led': 'leds',
    'neopixel': 'neopixel',
    'machine learning': 'machine-learning',
    'tensorflow': 'machine-learning',
    'opencv': 'computer-vision',
    'computer vision': 'computer-vision',
    'mqtt': 'mqtt',
    'home assistant': 'home-assistant',
    'docker': 'docker',
    'linux': 'linux',
    'gpio': 'gpio',
  };

  function escapeRegex(str) {
    return str.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
  }

  // Pre-compile keyword regexes once. We use lookarounds rather than \b so
  // multi-word phrases and terms with non-word chars (c++, wi-fi, 3d print)
  // still get whole-word semantics. "scarduino" must not match "arduino".
  const AUTO_TAG_PATTERNS = Object.entries(AUTO_TAG_KEYWORDS).map(([keyword, tag]) => ({
    tag,
    regex: new RegExp('(?:^|[^A-Za-z0-9])' + escapeRegex(keyword) + '(?=$|[^A-Za-z0-9])', 'i'),
  }));

  function stripCodeAndUrls(markdown) {
    if (!markdown) return '';
    return markdown
      // Fenced code blocks (```...``` or ~~~...~~~)
      .replace(/```[\s\S]*?```/g, ' ')
      .replace(/~~~[\s\S]*?~~~/g, ' ')
      // Inline code
      .replace(/`[^`\n]*`/g, ' ')
      // Markdown links [text](url) - keep text, drop URL
      .replace(/\[([^\]]*)\]\(([^)]*)\)/g, '$1 ')
      // Bare URLs
      .replace(/https?:\/\/\S+/g, ' ')
      .replace(/www\.\S+/g, ' ');
  }

  function detectTagsFromMarkdown(markdown) {
    const cleaned = stripCodeAndUrls(markdown);
    const found = new Set();
    for (const { tag, regex } of AUTO_TAG_PATTERNS) {
      if (regex.test(cleaned)) found.add(tag);
    }
    return found;
  }

  function getCurrentTags() {
    return Array.from(tagsContainer.querySelectorAll('.tag-badge'))
      .map(el => el.dataset.tag);
  }

  function getManualTags() {
    return Array.from(tagsContainer.querySelectorAll('.tag-badge'))
      .filter(el => el.dataset.auto !== 'true')
      .map(el => el.dataset.tag);
  }

  function getAutoTagElements() {
    return Array.from(tagsContainer.querySelectorAll('.tag-badge[data-auto="true"]'));
  }

  function renderTags(tags) {
    tagsContainer.innerHTML = '';
    // Existing project tags loaded from storage are treated as manual — we
    // don't know which ones were originally auto-detected.
    tags.forEach(tag => addTagBadge(tag, false));
  }

  function addTagBadge(tag, isAuto = false) {
    const el = document.createElement('span');
    el.className = 'tag-badge' + (isAuto ? ' tag-badge-auto' : '');
    el.dataset.tag = tag;
    if (isAuto) el.dataset.auto = 'true';
    const autoBadge = isAuto ? ' <span class="auto-indicator" title="Auto-detected from content">auto</span>' : '';
    el.innerHTML = tag + autoBadge + ' <span class="remove-tag">&times;</span>';
    el.querySelector('.remove-tag').addEventListener('click', () => {
      el.remove();
      scheduleAutoSave();
    });
    tagsContainer.appendChild(el);
    return el;
  }

  // Reconcile auto-detected tags with current content:
  //  - add new auto-tags that don't already exist (manual or auto)
  //  - remove auto-tags whose keyword is no longer present
  //  - never touch manual tags
  function applyAutoDetectedTags(markdown) {
    const detected = detectTagsFromMarkdown(markdown);
    const manual = new Set(getManualTags());
    let changed = false;

    // Remove stale auto-tags
    for (const el of getAutoTagElements()) {
      if (!detected.has(el.dataset.tag)) {
        el.remove();
        changed = true;
      }
    }

    // Add new auto-tags (skip ones already added manually or already auto)
    const currentAuto = new Set(getAutoTagElements().map(el => el.dataset.tag));
    for (const tag of detected) {
      if (manual.has(tag) || currentAuto.has(tag)) continue;
      addTagBadge(tag, true);
      changed = true;
    }

    if (changed) scheduleAutoSave();
  }

  // Debounced trigger fired from the editor's change handler.
  let autoTagTimer = null;
  function scheduleAutoTagDetection() {
    if (autoTagTimer) clearTimeout(autoTagTimer);
    autoTagTimer = setTimeout(() => {
      autoTagTimer = null;
      if (mde) applyAutoDetectedTags(mde.getDoc());
    }, 1000);
  }

  // Tags are typed straight into the row under the description: Enter or
  // a comma adds one, and Backspace in the empty box removes the last.
  function addTagFromInput() {
    const tag = tagInput.value.trim().replace(/,+$/, '').trim().toLowerCase();
    if (!tag) { tagInput.value = ''; return; }
    // If the same tag was previously auto-added, "promote" it to manual so
    // it isn't removed when the keyword disappears from the content.
    const existing = tagsContainer.querySelector(`.tag-badge[data-tag="${CSS.escape(tag)}"]`);
    if (existing) {
      if (existing.dataset.auto === 'true') {
        existing.remove();
        addTagBadge(tag, false);
        tagInput.value = '';
        scheduleAutoSave();
      } else {
        tagInput.value = '';
      }
      return;
    }
    const added = addTagBadge(tag, false);
    added.scrollIntoView({ block: 'nearest', inline: 'nearest' });
    tagInput.value = '';
    scheduleAutoSave();
  }

  // The tag chips scroll sideways on one line; let a mouse wheel scroll them.
  tagsContainer.addEventListener('wheel', (e) => {
    if (!e.deltaY || Math.abs(e.deltaX) > Math.abs(e.deltaY)) return;
    if (tagsContainer.scrollWidth <= tagsContainer.clientWidth) return;
    e.preventDefault();
    tagsContainer.scrollLeft += e.deltaY;
  }, { passive: false });

  // Mark which ends of the chip strip have tags scrolled out of view.
  function updateTagFades() {
    const { scrollLeft, scrollWidth, clientWidth } = tagsContainer;
    tagsContainer.classList.toggle('more-before', scrollLeft > 1);
    tagsContainer.classList.toggle('more-after', scrollLeft + clientWidth < scrollWidth - 1);
  }
  tagsContainer.addEventListener('scroll', updateTagFades, { passive: true });
  new MutationObserver(updateTagFades).observe(tagsContainer, { childList: true });
  if (window.ResizeObserver) new ResizeObserver(updateTagFades).observe(tagsContainer);

  tagInput.addEventListener('keydown', (e) => {
    if (e.key === 'Enter' || e.key === ',') {
      e.preventDefault();
      addTagFromInput();
    } else if (e.key === 'Backspace' && !tagInput.value) {
      const last = tagsContainer.querySelector('.tag-badge:last-child');
      if (last) { last.remove(); scheduleAutoSave(); }
    }
  });
  tagInput.addEventListener('blur', addTagFromInput);

  // --- Markdown editor ---
  // markdown-studio's editor bundle (assets/js/markdown-editor/, issue #255),
  // in place of EasyMDE. The live view, selection toolbar, find & replace,
  // spelling, image picker, drafts and status bar come with it; this wires
  // it to the Projects API and draws ```mermaid blocks as diagrams (and edits
  // them in Mermaid Factory's split code + diagram editor). There's
  // no separate Preview: the live view is the preview, with Raw for source.
  const MAX_IMAGE_BYTES = 10 * 1024 * 1024; // the API's max_image_size
  // Mermaid Factory's mermaid-tools (scripts/update-mermaid-tools.sh).
  const MERMAID_TOOLS_URL = '/assets/js/mermaid-tools/mermaid-tools.js' + STAMP;
  // Layers, the graphic editor behind /Graphic (scripts/update-layers.sh).
  const LAYERS_URL = '/assets/js/layers/layers.js' + STAMP;
  // Where a diagram block's "Open in Mermaid Factory" link goes.
  const MERMAID_FACTORY_URL = 'https://mermaid.kevspowertools.com';
  // The starters if mermaid-tools won't load; normally they come from its gallery.
  const DIAGRAM_TEMPLATES = [
    { label: 'Flowchart', md: '\n```mermaid\ngraph TD\n    A[Start] --> B[Step 1]\n    B --> C[Step 2]\n    C --> D[End]\n```\n' },
    { label: 'Sequence Diagram', md: '\n```mermaid\nsequenceDiagram\n    participant A\n    participant B\n    A->>B: Hello\n    B-->>A: Hi back\n```\n' },
    { label: 'State Diagram', md: '\n```mermaid\nstateDiagram-v2\n    [*] --> Idle\n    Idle --> Running\n    Running --> Idle\n    Running --> [*]\n```\n' },
  ];
  let mde = null;
  let mermaidTools = null;
  let diagramStarters = null;

  function imageViewUrl(img) {
    return API + '/api/projects/' + currentProject.id + '/images/' + img.id + '/view';
  }

  // An animated model saved as an MP4 (markdown-studio's /Animated model) is
  // kept with the images but is a video: it's left out of picture pickers and
  // never the cover.
  function isVideoImage(img) {
    return /\.mp4$/i.test((img && img.filename) || '');
  }
  function pictureImages(imgs) {
    return (imgs || []).filter(img => !isVideoImage(img));
  }

  async function fetchProjectImages() {
    if (!currentProject) return [];
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/images', { credentials: 'include' });
    return resp.ok ? resp.json() : [];
  }

  // Pasted, dropped and picked images go into the project's gallery.
  // A graphic's new render says which picture it replaces (options.replaces,
  // its old link): projects-api keeps the old one only while the text or a
  // version shows it, so saving a graphic again doesn't add a picture.
  async function uploadEditorImage(file, options) {
    if (!currentProject) {
      await saveProject();
      if (!currentProject) throw new Error('Add a title and save before adding images');
    }
    const m = options && options.replaces && /\/projects\/(\d+)\/images\/(\d+)\/view/.exec(options.replaces);
    const replaces = m && String(currentProject.id) === m[1] ? m[2] : null;
    const img = await uploadSingleImage(file, replaces);
    loadImages();
    return imageViewUrl(img);
  }

  // A graphic's History button: its earlier renders that versions keep,
  // from /images/history ({ "<picture id>": [{ id, uploaded_at, versions }] }).
  let graphicHistories = null;
  function loadGraphicHistories() {
    if (!graphicHistories) {
      graphicHistories = currentProject
        ? apiFetch(API + '/api/projects/' + currentProject.id + '/images/history', { credentials: 'include' })
          .then(resp => (resp.ok ? resp.json() : {}), () => ({}))
        : Promise.resolve({});
    }
    return graphicHistories;
  }
  function historyDate(iso) {
    if (!iso) return '';
    const d = new Date(/Z|[+-]\d\d:?\d\d$/.test(iso) ? iso : iso + 'Z');
    return isNaN(d) ? '' : d.toLocaleDateString(undefined, { day: 'numeric', month: 'short', year: 'numeric' });
  }
  async function graphicHistory(url) {
    const m = /\/images\/(\d+)\/view/.exec(url || '');
    if (!m || !currentProject) return [];
    const entries = (await loadGraphicHistories())[m[1]] || [];
    return entries.map(e => {
      const published = (e.versions || []).filter(v => v.kind === 'published');
      const numbers = published.map(v => v.number);
      const live = (e.versions || []).some(v => v.live);
      const last = published[published.length - 1];
      return {
        url: imageViewUrl({ id: e.id }),
        label: numbers.length
          ? (numbers.length === 1 ? 'Version ' : 'Versions ') + numbers.join(', ') + (live ? ' \u00b7 live' : '')
          : 'Saved before a restore',
        detail: last && last.published_at ? 'Published ' + historyDate(last.published_at) : 'Saved ' + historyDate(e.uploaded_at),
      };
    });
  }

  function loadMermaidTools() {
    if (!mermaidTools) mermaidTools = import(MERMAID_TOOLS_URL);
    return mermaidTools;
  }

  // Mermaid Factory's gallery of starters (flowchart first, then sequence,
  // class, state, ER, journey, Gantt, pie…) as [{ label, detail, md }].
  function loadDiagramStarters() {
    if (!diagramStarters) {
      diagramStarters = loadMermaidTools().then(tools => tools.templates.map(t => ({
        label: t.name,
        detail: t.description,
        md: '\n```mermaid\n' + t.source.trim() + '\n```\n',
      })), () => DIAGRAM_TEMPLATES);
    }
    return diagramStarters;
  }

  // A ```mermaid block in the live view: its diagram, until the cursor goes in.
  async function renderMermaid(source, element) {
    const tools = await loadMermaidTools();
    const result = await tools.renderMermaid(source, window.ProjectMermaidTheme);
    if (result.error) throw new Error(result.error);
    element.innerHTML = result.svg;
  }

  function projectTitle() {
    return (titleInput && titleInput.value.trim()) || undefined;
  }

  // "Open in Mermaid Factory" opens the diagram there in a new tab, where
  // "Save to your project" puts the edited code back in its block here.
  function openInMermaidFactory(tools, code) {
    let current = code;
    tools.openInFactory(code, {
      base: MERMAID_FACTORY_URL,
      title: projectTitle(),
      label: 'your project',
      onSave: next => {
        if (!mde || !replaceMermaidBlock(current, next)) {
          return 'The diagram was changed or removed in the project since you opened it, so it wasn\'t replaced. Copy the code across instead.';
        }
        current = next;
        return true;
      },
    });
  }

  // Swaps the code of the first ```mermaid block whose code is `oldCode` for `newCode`.
  function replaceMermaidBlock(oldCode, newCode) {
    const doc = mde.view.state.doc;
    const want = oldCode.replace(/\s+$/, '');
    for (let n = 1; n <= doc.lines; n++) {
      const fence = /^ {0,3}(`{3,}|~{3,})\s*mermaid\b/i.exec(doc.line(n).text);
      if (!fence) continue;
      const close = new RegExp('^ {0,3}' + fence[1][0] + '{' + fence[1].length + ',}\\s*$');
      let end = n + 1;
      while (end <= doc.lines && !close.test(doc.line(end).text)) end++;
      if (end > doc.lines) return false; // an unclosed fence runs to the end
      const empty = end === n + 1;
      const from = empty ? doc.line(end).from : doc.line(n + 1).from;
      const to = empty ? from : doc.line(end - 1).to;
      if (doc.sliceString(from, to).replace(/\s+$/, '') === want) {
        const insert = newCode.replace(/\s+$/, '') + (empty ? '\n' : '');
        mde.view.dispatch({ changes: { from, to, insert }, userEvent: 'input' });
        return true;
      }
      n = end;
    }
    return false;
  }

  // ...and with the cursor in it: the code beside its live diagram, where
  // clicking a flowchart shape edits its text and shape or adds a shape joined to it.
  function editMermaid(context) {
    let editor = null;
    let gone = false;
    let source = context.source;
    loadMermaidTools().then(tools => {
      if (gone) return;
      editor = tools.mountEditor(context.element, {
        ...window.ProjectMermaidTheme,
        source: source,
        onChange: context.onChange,
        onExit: context.onExit,
        autofocus: context.focus,
        factoryUrl: MERMAID_FACTORY_URL,
        title: projectTitle(),
        onOpenInFactory: code => openInMermaidFactory(tools, code),
      });
    }, err => {
      context.element.textContent = 'Couldn\'t load the diagram editor: ' + err.message;
    });
    return {
      setSource: next => { source = next; if (editor) editor.setSource(next); },
      focus: () => editor && editor.focus(),
      destroy: () => { gone = true; if (editor) editor.destroy(); },
    };
  }

  // The editor's toolbar sticks to the top of the viewport as the page
  // scrolls; stop it below the site's sticky top bar instead of under it.
  // The bar wraps onto more lines on a narrow screen, so follow its height.
  function pinToolbarBelowTopBar() {
    const bar = document.querySelector('.navbar.sticky-top');
    if (!bar) return;
    const root = document.documentElement;
    const update = () => root.style.setProperty('--kr-top-bar-height', bar.offsetHeight + 'px');
    update();
    if (window.ResizeObserver) new ResizeObserver(update).observe(bar);
  }

  // Called on every change to the text, for open tools that follow it (the
  // wiring workspace's Bill of Materials list follows the table's Qty).
  const docWatchers = new Set();

  function initEditor() {
    if (mde) return;
    // The default toolbar, with Raw (which has line numbers) in place of Preview and Side by side.
    // The 3D model has its own tab (project-tabs.js), so no cube in the toolbar.
    const toolbar = MarkdownEditor.DEFAULT_TOOLBAR
      .filter(item => item !== 'preview' && item !== 'side-by-side' && item !== 'model');
    toolbar.splice(toolbar.indexOf('fullscreen'), 0, 'raw');
    toolbar.splice(toolbar.indexOf('table') + 1, 0, {
      id: 'diagram',
      label: 'Insert Mermaid diagram',
      icon: 'M2 2.5h5v4H2zM9 9.5h5v4H9zM4.5 6.5v5H9',
      run: (editor, button) => showDiagramMenu(editor, button),
    });

    mde = MarkdownEditor.mount(contentEditor, {
      placeholder: 'Write your project content in Markdown...\n\n# Background\nDescribe what this project is about...\n\n## How to Build\n- Step 1: ...',
      minHeight: 350,
      theme: 'light',
      toolbar: toolbar,
      draft: { key: 'projects.' + (projectId || 'new') },
      // The cloud at the toolbar's right end (showSaveStatus).
      saveStatus: currentProject ? 'saved' : null,
      uploadImage: uploadEditorImage,
      // Several images dropped on the text at once go to the end of the gallery.
      addImages: files => processDroppedFiles(files),
      imageLibrary: async () => pictureImages(await fetchProjectImages()).map(img => ({
        url: imageViewUrl(img), alt: img.caption || img.filename,
      })),
      deleteLibraryImage: deleteLibraryImage,
      images: { maxBytes: MAX_IMAGE_BYTES, libraryName: 'the gallery' },
      preview: false,
      // "/Graphic": text, shapes, arrows and pictures drawn in Layers, in the
      // page or full screen. It's saved as a gallery picture whose PNG holds
      // its layers (its link ends in #layers), so "Edit graphic" opens it again.
      layers: {
        load: () => import(LAYERS_URL),
        fetchImage: async url => {
          const resp = await apiFetch(url, { credentials: 'include' });
          if (!resp.ok) throw new Error('Could not load the picture (HTTP ' + resp.status + ')');
          return resp.blob();
        },
        // A graphic's 3D scenes offer the project's STL and STEP files (Files & Models).
        listModels: async () => {
          if (!currentProject) return [];
          if (!projectFiles.length) await loadFiles();
          // The parts list's catalog parts with 3-D models come first, as
          // "From the parts list" (they link to the wiring diagram's parts).
          const parts = await ProjectWiring.bomModels(sceneWiringCtx()).catch(() => []);
          return parts.concat(projectFiles
            .filter(f => /\.(stl|step|stp)$/i.test(f.filename || ''))
            .map(f => ({
              url: fileDownloadUrl(f) + '?preview=1',
              title: f.filename,
              // The saved STL thumbnail, if there is one; without it Layers draws the model.
              thumbnail: f.thumbnail_version ? async () => {
                const resp = await apiFetch(fileThumbUrl(f), { credentials: 'include' });
                return resp.ok ? resp.blob() : null;
              } : undefined,
            })));
        },
        fetchModel: async url => {
          const resp = await apiFetch(url, { credentials: 'include' });
          if (!resp.ok) throw new Error('Could not load the model (HTTP ' + resp.status + ')');
          return resp.arrayBuffer();
        },
        // The project's 3D model of joined parts, which every 3D scene picks
        // its parts from: a <project>.model.json in Files & Models.
        loadModel: loadProjectModel,
        saveModel: saveProjectModel,
        // The Wiring section's diagram, which 3D scenes' wires link to: they
        // take its colours, "Add missing wires" routes its cables between
        // sockets, a wire drawn in 3D first can be added to it, and a part's
        // sockets can be kept on its catalog part.
        wiring: {
          load: () => (currentProject ? ProjectWiring.diagram(sceneWiringCtx()) : Promise.resolve(null)),
          addConnections: list => ProjectWiring.addConnections(sceneWiringCtx(), list),
          updateConnections: changes => ProjectWiring.updateConnections(sceneWiringCtx(), changes),
          // Over the 3D scene (which hides meanwhile); the scene reads the
          // diagram again once it's closed.
          open: () => openWiringOverScene(),
          saveSockets: (slug, sockets) => ProjectWiring.saveSockets(sceneWiringCtx(), slug, sockets),
        },
        // Earlier versions of a graphic, kept because a version shows them.
        history: graphicHistory,
      },
      // ```snakie: a gist / GitHub file (or code) as a runnable Snakie box.
      codeRenderers: {
        mermaid: renderMermaid,
        snakie: (source, el) => ProjectEmbeds.renderSnakieBlock(source, el, {
          edit: next => replaceFencedBlock(el, 'snakie', source, next),
          remove: () => replaceFencedBlock(el, 'snakie', source, null),
        }),
      },
      codeEditors: { mermaid: editMermaid },
      // Mermaid Factory's highlighter for ```mermaid fences in Raw.
      codeLanguages: { mermaid: () => loadMermaidTools().then(tools => tools.mermaidStreamParser) },
      // A `::: videos` block, and an older project's Videos table, as the
      // view page's cards until they're clicked.
      videoRenderer: videos => (videos.length ? ProjectEmbeds.videoCards(videos) : null),
      tableRenderer: ({ rows, heading }) => {
        const section = heading && ProjectSections.match(heading);
        if (!section || section.id !== 'videos') return null;
        const items = ProjectEmbeds.videoTableItems(rows);
        return items.length ? ProjectEmbeds.videoCards(items) : null;
      },
      // A tip on Qty, Price and the automatic totals above the Bill of Materials table.
      // Above the pinout table: a note with Refresh when it's out of date.
      tableNote: ({ rows, heading }) => bomTableTip(rows, heading) || pinoutTableNote(rows),
      // Up and down buttons on the Bill of Materials' Qty cells.
      tableStepper: bomQtyStepper,
      // A Currency list in the Bill of Materials' Price column menu.
      tableColumnAction: bomCurrencyAction,
      // "New part" on a Bill of Materials row not linked to a catalog part.
      tableCellAction: bomNewPartAction,
      // The pinout table's marker line (pinout-sync.js) stays out of sight.
      hiddenComments: comment => PinoutSync.isMarker(comment),
      // <!-- page --> lines split the published write-up into pages
      // (project-pages.js); drawn here as a dashed "Page 2" rule, with a
      // Page break / command.
      pageBreaks: true,
      slashCommands: ProjectSlashCommands.create(slashContext()),
      // Project topics in the ? Markdown guide, after the editor's own.
      guide: projectGuideTopics(),
      proofing: { languageApiBase: LANGUAGE_API, languageApi: languageRequest },
      // Canonical sections (Bill of Materials, Wiring…) are # headings, so a
      // project has several H1s on purpose: no "More than one H1" hint.
      lintSkip: ['multiple-h1'],
      // A bin on each canonical section's heading (shown on hover): it takes
      // out the heading and everything under it, with an Undo note.
      sectionRemove: heading => {
        const section = ProjectSections.match(heading);
        return section ? heading : null;
      },
    });

    // Leaving a price writes it in the table's currency ("4" -> "£4.00").
    contentEditor.addEventListener('focusout', scheduleBomTotals);
    contentEditor.addEventListener('click', scheduleBomTotals);

    mde.on('change', () => {
      scheduleAutoSave();
      scheduleAutoTagDetection();
      scheduleBomTotals();
      scheduleBomLinks();
      scheduleBomPrices();
      scheduleGalleryAddBar();
      schedulePinout();
      scheduleFilesPlacement();
      docWatchers.forEach(fn => { try { fn(); } catch (_) {} });
    });
    schedulePinout();
    scheduleFilesPlacement();
    // Hints set before the editor was mounted (a closed completeness panel).
    if (editorHints.size) mde.setHints(Array.from(editorHints.values()));
    setupImageAutocomplete(mde);
    setupPartLinks(mde);
    setupImageEditButtons(mde);
    pinToolbarBelowTopBar();
    setupTabs();
    // For the TOC in editor.html and other page scripts.
    window.projectMarkdownEditor = mde;
    document.dispatchEvent(new CustomEvent('project-markdown-editor:ready', { detail: mde }));
  }

  // The Write / Model / Parts / Wiring tabs (project-tabs.js) and the
  // Parts tab's workspace (parts-workspace.js).
  let projectTabs = null;
  let partsWorkspace = null;
  function setupTabs() {
    const bar = document.getElementById('editor-topbar');
    const partsEl = document.getElementById('parts-workspace');
    if (projectTabs || !bar || !partsEl || !window.ProjectTabs || typeof mde.openModel !== 'function') return;
    const view = mde.view;
    const bomRowCount = () => {
      const parsed = BomSync.parse(view.state.doc.toString());
      return parsed ? parsed.rows.filter(r => r.name && !/^\**total/i.test(r.name)).length : 0;
    };
    projectTabs = ProjectTabs.init({
      mde,
      bar,
      writeEl: document.getElementById('editor-container'),
      partsEl,
      cardBefore: document.getElementById('content-markdown-pane'),
      projectKey: () => (currentProject ? String(currentProject.id) : null),
      loadModel: loadProjectModel,
      openWiring: onClose => openWiring({ full: true, onClose }),
      partsCount: bomRowCount,
      onDocChange: fn => { docWatchers.add(fn); return () => docWatchers.delete(fn); },
      parts: () => {
        if (!partsWorkspace && window.PartsWorkspace) {
          partsWorkspace = PartsWorkspace.create(partsEl, {
            api: API,
            apiFetch: (url, opts) => apiFetch(url, Object.assign({ credentials: 'include' }, opts || {})),
            markdown: () => view.state.doc.toString(),
            onDocChange: fn => { docWatchers.add(fn); return () => docWatchers.delete(fn); },
            searchParts: searchCatalogParts,
            addBomRows: parts => { addBomRows(view, parts); scheduleBomLinks(); },
            linkBomRow: (name, part) => linkBomRow(view, name, part),
            setBomQty: (slug, qty) => {
              const edit = BomSync.setRowQty(view.state.doc.toString(), slug, qty);
              if (!edit) return false;
              const line = view.state.doc.line(edit.line + 1);
              if (line.text !== edit.text) view.dispatch({ changes: { from: line.from, to: line.to, insert: edit.text }, userEvent: 'input' });
              scheduleBomTotals();
              return true;
            },
            username: () => (currentProject && currentProject.author_username) || null,
            toast: msg => showToast(msg),
          });
        }
        return partsWorkspace;
      },
    });
  }

  // The ? guide's project topics: the sections a project page knows, and
  // what the Bill of Materials, Videos and diagram blocks do with them.
  function projectGuideTopics() {
    const heading = id => '## ' + ProjectSections.get(id).heading;
    return [
      {
        title: 'Project sections',
        rows: [
          ['/', 'Type / on a new line to add a section, a part, videos, a file or a diagram'],
          [heading('bill-of-materials'), 'The parts list, as a table'],
          [heading('assembly-instructions'), 'How to build it, step by step'],
          [heading('wiring'), 'The wiring diagram, drawn in the wiring workspace'],
          [heading('code-repository'), 'A link to your code repository'],
          [heading('files-and-models'), 'Your files and 3D models go under this heading on the page, wherever you put it, as a filmstrip or a table with Qty, Colour and Filament. Without it they go at the end'],
          [heading('videos'), 'Your YouTube videos, as a group of cards: / then Videos, then add, delete or move link lines'],
          [heading('gallery'), 'Your pictures as a gallery: / then Gallery and pick a layout. Add pictures in its bar; hover a picture to move or remove it, or drag it'],
        ],
        note: 'These headings fill the page navigation and the completeness check.',
        link: { label: 'First project? Read the step-by-step getting started guide', href: '/projects/getting-started/' },
      },
      {
        title: 'Publishing and versions',
        rows: [
          ['Working copy', 'What you edit here. It saves as you type, and only you can see it'],
          ['Publish', 'Makes your working copy the live page readers see. The first publish is version 1; before that the project is v0 and private'],
          ['Publish changes', 'Shows when your working copy differs from the live page. Each publish adds the next version (v2, v3 \u2026); the live page doesn\u2019t change until you press it'],
          ['Versions \u25be', 'Every version you published, newest first. View one, Compare it with your working copy, or Restore it'],
          ['Restore', 'Copies that version into your working copy. Your current work is saved first as an unpublished version, so you can always get back'],
          ['Discard unpublished changes', 'On the live version: go back to what readers see'],
          ['\u22ef \u2192 Unpublish', 'Takes the page off the site. Your versions are kept'],
        ],
        note: 'Readers never see your working copy or version numbers, only the date you first published and the date of the latest version.',
      },
      {
        title: 'Bill of Materials',
        rows: [
          ['| Part | Qty | Price |', 'Add Qty and Price columns: a Total column and a Total row are filled in for you'],
          ['4.99', 'Write prices with a dot'],
          ['Price (£)', 'Pick a currency from the Price column\u2019s menu: every price and total is shown in it, so 4 becomes £4.00'],
          ['[Pico](/parts/view.html?slug=pico)', 'A link to a catalog part shows its picture and details (type / then Part)'],
        ],
      },
      {
        title: 'Pictures and the gallery',
        rows: [
          ['::: gallery filmstrip', 'The gallery: its first picture is the project\u2019s cover'],
          ['Add pictures', 'In the gallery\u2019s bar: pick from your uploads or upload more (several at once)'],
          ['Markdown', 'Shows the gallery\u2019s picture lines; Show gallery goes back'],
          ['Drop pictures on the page', 'They\u2019re uploaded and added to the end of the gallery (a Gallery section is made if there isn\u2019t one)'],
        ],
        note: 'Delete an upload from the image picker (toolbar picture button): hover it and click the bin.',
      },
      {
        title: 'Project videos',
        rows: [
          ['/ then Videos', 'Adds a ::: videos block: paste YouTube links, or pick this project\u2019s videos'],
          ['| Video | Title |', 'An older Videos table still shows as cards'],
        ],
        note: 'On the project page the cards play in place. The videos are listed with your project too.',
      },
      {
        title: 'Graphics',
        rows: [
          ['/Graphic', 'Draw a graphic of text, shapes, arrows, step numbers and pictures, right there in the page; Full screen for more room'],
          ['Edit graphic', 'Hover a graphic (or double-click it) to change it again: every layer is kept inside the picture'],
          ['Draw on it', 'Click any picture, then Draw on it, to add labels and arrows over a photo'],
        ],
        note: 'A graphic is saved as a picture in your gallery, so sizes, captions and galleries work on it as they do on photos.',
      },
      {
        title: 'Diagrams',
        rows: [
          ['```mermaid', 'A Mermaid diagram: code and drawing side by side while you edit it, just the drawing otherwise'],
          ['Open in Mermaid Factory', 'Edit it by clicking the shapes, then Save to bring it back'],
        ],
        note: 'The diagram button on the toolbar, or / then Mermaid diagram, starts one from 28 templates.',
      },
      {
        title: 'Pages',
        rows: [
          ['<!-- page -->', 'Starts a new page: a long write-up reads as shorter pages, with Previous, page numbers and Next at the bottom of each'],
          ['/ then Page break', 'Adds one where the cursor is; it shows here as a dashed Page 2 line. Hover it and click \u00d7 to remove it'],
        ],
        note: 'Break between sections, not in the middle of one. The On this page list still shows every section and opens the right page, and readers can still pick View as one page.',
      },
    ];
  }

  // The editor's language requests, through apiFetch so the dev token goes too.
  async function languageRequest(path, options) {
    const body = options && options.body;
    const resp = await apiFetch(LANGUAGE_API + path, body === undefined
      ? { headers: { Accept: 'application/json' } }
      : { method: 'POST', headers: { Accept: 'application/json', 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    if (!resp.ok) throw Object.assign(new Error(String(resp.status)), { status: resp.status });
    return resp.json();
  }

  // What the Project `/` commands (issue #257) read from and upload to.
  function fileDownloadUrl(f) {
    return API + '/api/projects/' + currentProject.id + '/files/' + f.id + '/download';
  }

  // --- The project's 3D model (Layers 3D scenes) ---
  // One file per project in Files & Models, <project>.model.json: the parts
  // and joints that every assembly graphic's 3D scenes pick from. A save
  // uploads the new file, then removes the old one.
  const MODEL_FILE = /\.model\.json$/i;
  function modelFileName() {
    const slug = String((currentProject && (currentProject.slug || currentProject.title)) || 'robot')
      .toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-+|-+$/g, '').slice(0, 60);
    return (slug || 'robot') + '.model.json';
  }
  async function loadProjectModel() {
    if (!currentProject) return null;
    await loadFiles();
    const f = projectFiles.find(x => MODEL_FILE.test(x.filename || ''));
    if (!f) return null;
    const resp = await apiFetch(fileDownloadUrl(f) + '?preview=1', { credentials: 'include' });
    if (!resp.ok) throw new Error('Could not load the 3D model (HTTP ' + resp.status + ')');
    return resp.json();
  }
  async function saveProjectModel(model) {
    if (!currentProject) throw new Error('Save the project first.');
    const old = projectFiles.filter(x => MODEL_FILE.test(x.filename || ''));
    const file = new File([JSON.stringify(model)], modelFileName(), { type: 'application/json' });
    // `replaces`: the old model file isn't counted against the storage limit
    // while the new one goes up (it is deleted just after).
    const saved = await uploadSingleFile(file, old.length ? { replaces: old[0].id } : undefined);
    for (const f of old) {
      await apiFetch(API + '/api/projects/' + currentProject.id + '/files/' + f.id, { method: 'DELETE', credentials: 'include' }).catch(() => {});
    }
    if (saved && saved.id) {
      await saveFileFields(saved.id, { description: "The project's 3D model: the parts and joints its assembly pictures are drawn from (made in a graphic's 3D scene)." }).catch(() => {});
    }
    await loadFiles();
  }

  function slashContext() {
    const getJson = async path => {
      if (!currentProject) return [];
      const resp = await apiFetch(API + '/api/projects/' + currentProject.id + path, { credentials: 'include' });
      return resp.ok ? resp.json() : [];
    };
    return {
      listFiles: async () => (await getJson('/files')).map(f => ({
        name: f.filename, description: f.description, url: fileDownloadUrl(f),
      })),
      modelFiles: () => currentProject ? projectFiles.map(f => ({ name: f.filename, url: fileDownloadUrl(f), qty: f.print_qty })) : [],
      uploadFile: () => new Promise(resolve => {
        const input = document.createElement('input');
        input.type = 'file';
        input.addEventListener('cancel', () => resolve(null));
        input.addEventListener('change', async () => {
          const file = input.files && input.files[0];
          if (!file) { resolve(null); return; }
          try {
            if (!currentProject) await saveProject();
            if (!currentProject) throw new Error('Add a title and save before adding files');
            const uploaded = await uploadProjectFile(file);
            loadFiles();
            resolve({ name: uploaded.filename || file.name, url: fileDownloadUrl(uploaded) });
          } catch (e) {
            alert(file.name + ' could not be uploaded: ' + e.message);
            resolve(null);
          }
        });
        input.click();
      }),
      listVideos: async () => (await getJson('/videos')).map(v => ({ id: v.youtube_id, title: v.title })),
      // The gallery's pictures, in its order, for a new `::: gallery` block.
      listImages: async () => pictureImages(await fetchProjectImages()).map(img => ({
        url: imageViewUrl(img), name: img.filename, caption: img.caption || '',
      })),
      listParts: async () => (await getJson('/bom')).filter(item => item.name).map(item => ({
        name: item.name,
        url: item.part_slug ? '/parts/view.html?slug=' + encodeURIComponent(item.part_slug) : null,
        detail: item.quantity + ' ' + (item.unit === 'qty' ? '\u00d7' : item.unit) + (item.part_slug ? ' \u00b7 in the parts catalog' : ''),
      })),
      diagrams: loadDiagramStarters,
      openWiring: () => openWiring(),
      diagramTemplates: DiagramEditor.TEMPLATES,
      newDiagram: (view, template) => newDiagram(view, template),
      listDiagrams: async () => (await getJson('/diagrams')),
      diagramMarkdown: d => diagramMarkdown(d),
      searchParts: searchCatalogParts,
      createPart: createCatalogPart,
      browseCatalog: async (view, q) => {
        const parts = await PartsCatalog.open({
          api: API, query: q, title: 'Add parts to the Bill of Materials', addLabel: 'Add to Bill of Materials',
          origin: view.coordsAtPos(view.state.selection.main.head) || view.dom,
        });
        if (parts.length) addBomRows(view, parts);
        else view.focus();
      },
    };
  }

  // What the wiring module needs to read and add to the saved diagram for a 3D scene.
  function sceneWiringCtx() {
    return {
      projectId: currentProject && currentProject.id,
      bomSlugs: () => {
        const parsed = BomSync.parse(mde.view.state.doc.toString());
        return parsed ? [...new Set(parsed.rows.map(r => r.part_slug).filter(Boolean))] : [];
      },
      apiFetch: (url, opts) => apiFetch(url, Object.assign({ credentials: 'include' }, opts || {})),
      // The diagram's picture in the document shows the new connections.
      placeImage: url => {
        if (ProjectWiring.findImage(mde.view.state.doc.toString())) placeWiringImage(mde.view, url, null);
      },
    };
  }

  // --- Wiring (issue #268) ---
  //
  // Snakie's electronics workspace (project-wiring.js), opened from the
  // Wiring `/` command or the "Edit wiring" button on the diagram. The
  // diagram is an image under the Wiring heading. It opens in the
  // document, in place of the diagram (the editor's openBlock), with a
  // Full screen button; a new wiring opens after the cursor's line, and
  // its diagram goes there when it's first saved.
  let wiringBlock = null;
  // The wiring diagram full screen, from a 3D scene: the scene's overlay
  // (Layers, on top of everything) hides while it's open, and comes back
  // when it closes. Resolves then.
  function openWiringOverScene() {
    return new Promise(resolve => {
      const scenes = [...document.querySelectorAll('.lyr-overlay')];
      scenes.forEach(el => { el.style.visibility = 'hidden'; });
      const back = () => {
        scenes.forEach(el => { el.style.visibility = ''; });
        resolve();
      };
      Promise.resolve(openWiring({ full: true, onClose: back })).catch(back);
    });
  }

  function openWiring(over) {
    const view = mde.view;
    if (!over && wiringBlock && wiringBlock.isOpen()) {
      wiringBlock.element.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
      return;
    }
    let block = null;
    let forced = null;
    if (!over && typeof mde.openBlock === 'function') {
      const found = ProjectWiring.findImage(view.state.doc.toString());
      block = mde.openBlock(found ? found.index : view.state.selection.main.head, {
        estimatedHeight: 560,
        onClose: () => { if (wiringBlock === block) wiringBlock = null; if (forced) forced(); },
      });
      wiringBlock = block;
    }
    return ProjectWiring.open({
      projectId: async () => {
        if (!currentProject) await saveProject();
        if (!currentProject) { alert('Add a title and save before wiring the project.'); return null; }
        return currentProject.id;
      },
      markdown: () => view.state.doc.toString(),
      bomSlugs: () => {
        const parsed = BomSync.parse(view.state.doc.toString());
        return parsed ? [...new Set(parsed.rows.map(r => r.part_slug).filter(Boolean))] : [];
      },
      bomRows: () => {
        const parsed = BomSync.parse(view.state.doc.toString());
        return parsed ? parsed.rows.map(r => ({ name: r.name, slug: r.part_slug, qty: r.quantity })) : [];
      },
      onDocChange: fn => { docWatchers.add(fn); return () => docWatchers.delete(fn); },
      setBomQty: (slug, qty, name) => {
        const edit = BomSync.setRowQty(view.state.doc.toString(), slug, qty, name);
        if (!edit) return false;
        const line = view.state.doc.line(edit.line + 1);
        if (line.text !== edit.text) view.dispatch({ changes: { from: line.from, to: line.to, insert: edit.text }, userEvent: 'input' });
        scheduleBomTotals();
        return true;
      },
      linkBomRow: (name, part) => linkBomRow(view, name, part),
      switchBomRows: (slug, part) => switchBomRows(view, slug, part),
      createPart: createCatalogPart,
      addBomRows: parts => addBomRows(view, parts),
      removeBomRows: slugs => removeBomRows(view, slugs),
      placeImage: url => placeWiringImage(view, url, block),
      insertPinout: block => putPinout(block),
      hasPinout: () => !!PinoutSync.find(view.state.doc.toString()),
      wiringSaved: block => {
        pinoutFresh = { key: wiringKey(view.state.doc.toString()), block };
        return checkPinout();
      },
      apiFetch: (url, opts) => apiFetch(url, Object.assign({ credentials: 'include' }, opts || {})),
    }, block ? { block, onForcedClose: fn => { forced = fn; } } : over ? { onClose: over.onClose } : null);
  }

  // The wiring diagram in the text: its link refreshed when it's there,
  // else put where the open workspace is (and the workspace moved onto
  // it), else under the Wiring heading (added at the end when missing).
  function placeWiringImage(view, url, block) {
    const markdown = view.state.doc.toString();
    const found = ProjectWiring.findImage(markdown);
    if (found) {
      const from = found.index + found.alt.length + 4; // past "![alt]("
      view.dispatch({ changes: { from, to: from + found.url.length, insert: url }, userEvent: 'input' });
      return;
    }
    const image = '![Wiring diagram](' + url + ')';
    const at = block && block.isOpen() ? block.pos() : -1;
    if (at >= 0) {
      const line = view.state.doc.lineAt(Math.min(at, view.state.doc.length));
      const last = line.number === view.state.doc.lines;
      const nextText = last ? '' : view.state.doc.line(line.number + 1).text;
      const blank = !line.text.trim();
      const from = blank ? line.from : line.to;
      // A line of its own, with a blank line before and after it.
      const after = last ? '\n' : nextText.trim() ? '\n' : '';
      view.dispatch({ changes: { from, to: line.to, insert: (blank ? '' : '\n\n') + image + after }, userEvent: 'input' });
      block.moveTo(from + (blank ? 0 : 2));
      return;
    }
    const heading = ProjectSections.headings(markdown).find(h => ProjectSections.match(h.text) === ProjectSections.get('wiring'));
    if (heading) {
      const line = view.state.doc.line(heading.line + 1);
      const last = line.number === view.state.doc.lines;
      view.dispatch({ changes: { from: line.to, insert: '\n\n' + image + (last ? '\n' : '') }, userEvent: 'input' });
    } else {
      const tail = !markdown ? '' : markdown.endsWith('\n\n') ? '' : markdown.endsWith('\n') ? '\n' : '\n\n';
      view.dispatch({ changes: { from: markdown.length, insert: tail + '# ' + ProjectSections.get('wiring').heading + '\n\n' + image + '\n' }, userEvent: 'input' });
    }
  }

  // Markdown put after the wiring diagram (the pinout table), else at the
  // end, with a blank line on each side: a table straight after it would
  // otherwise run on as part of the same table.
  function insertAfterWiring(view, md) {
    const markdown = view.state.doc.toString();
    const found = ProjectWiring.findImage(markdown);
    const at = found ? view.state.doc.lineAt(found.index).to : markdown.length;
    const rest = markdown.slice(at);
    const end = !rest ? '\n' : rest.startsWith('\n\n') ? '' : rest.startsWith('\n') ? '\n' : '\n\n';
    view.dispatch({ changes: { from: at, insert: '\n\n' + md.trim() + end }, userEvent: 'input' });
  }

  // --- Pinout table ---
  //
  // "Insert pinout table" in the wiring workspace writes the table with a
  // hidden marker (pinout-sync.js) recording what it was made from. The
  // editor makes the table again from the saved wiring (out of sight, see
  // ProjectWiring.pinoutFor) and, when it differs, puts a note above the
  // table and a hint in the hints panel, both with Refresh. Refreshing a
  // table the writer has edited asks first, since their changes are lost.
  let pinoutFresh = null; // { key, block }: the table the wiring makes, for the image link `key`
  let pinoutState = null; // { stale, edited } for the table in the text, null when unknown
  let pinoutLoading = null;
  let pinoutTimer = null;

  // The wiring image's link (its ?v= changes on each save), '' without one.
  function wiringKey(markdown) {
    const img = ProjectWiring.findImage(markdown);
    return img ? img.url : '';
  }

  // The table the saved wiring makes now ('' when nothing's wired, null
  // without wiring), worked out once per save of the wiring.
  async function freshPinout() {
    const key = wiringKey(mde.view.state.doc.toString());
    if (pinoutFresh && pinoutFresh.key === key) return pinoutFresh.block;
    if (!currentProject) return null;
    if (!pinoutLoading) {
      pinoutLoading = ProjectWiring.pinoutFor({
        projectId: currentProject.id,
        bomSlugs: () => {
          const parsed = BomSync.parse(mde.view.state.doc.toString());
          return parsed ? [...new Set(parsed.rows.map(r => r.part_slug).filter(Boolean))] : [];
        },
        apiFetch: (url, opts) => apiFetch(url, Object.assign({ credentials: 'include' }, opts || {})),
      }).then(block => { pinoutFresh = { key, block }; return block; })
        .finally(() => { pinoutLoading = null; });
    }
    return pinoutLoading;
  }

  // The editor's box: mount() puts it after the #content-editor textarea, so
  // their parent holds both.
  function editorBox() {
    return contentEditor.parentElement;
  }
  editorBox().addEventListener('click', e => {
    if (!e.target.closest('.pinout-refresh')) return;
    e.preventDefault();
    e.stopPropagation();
    refreshPinout();
  });

  function schedulePinout() {
    clearTimeout(pinoutTimer);
    pinoutTimer = setTimeout(() => {
      if (!mde || !PinoutSync.find(mde.view.state.doc.toString())) { checkPinout(); return; }
      if (pinoutFresh && pinoutFresh.key === wiringKey(mde.view.state.doc.toString())) { checkPinout(); return; }
      freshPinout().then(checkPinout).catch(e => console.warn('Pinout check failed:', e));
    }, 1500);
  }

  // Compares the table in the text with the last table the wiring made,
  // and shows the result. Returns { stale, edited } or null.
  function checkPinout() {
    const markdown = mde ? mde.view.state.doc.toString() : '';
    const found = PinoutSync.find(markdown);
    const fresh = pinoutFresh && pinoutFresh.key === wiringKey(markdown) ? pinoutFresh.block : null;
    pinoutState = found && fresh ? PinoutSync.compare(found, fresh) : null;
    const stale = !!(pinoutState && pinoutState.stale);
    setEditorHint('pinout', stale ? {
      title: 'The pinout table is out of date',
      detail: 'The wiring diagram has changed since the pinout table was made.' +
        (pinoutState.edited === false ? '' : ' Refreshing it replaces any changes you made to the table.'),
      actions: [
        { label: 'Refresh the table', run: () => refreshPinout() },
        { label: 'Show me', run: () => {
          const note = editorBox().querySelector('.pinout-table-note:not([hidden])');
          if (note) note.scrollIntoView({ block: 'center', behavior: 'smooth' });
        } },
      ],
    } : null);
    editorBox().querySelectorAll('.pinout-table-note').forEach(fillPinoutNote);
    return pinoutState;
  }

  // The note above the pinout table: shown only while it's out of date.
  // Every table that could be one gets a (hidden) note, because the editor
  // only redraws its tables when the text changes and the check finishes
  // later: checkPinout() fills in the notes already on screen.
  const PINOUT_HEADERS = [PinoutSync.MCU_HEADER.join('|'), 'from|to|net'];
  function pinoutTableNote(rows) {
    const header = (rows[0] || []).map(c => c.replace(/[*_`]/g, '').trim().toLowerCase()).join('|');
    if (!PINOUT_HEADERS.includes(header)) return null;
    const note = document.createElement('div');
    note.className = 'kr-notice pinout-table-note';
    note.setAttribute('role', 'note');
    note.dataset.header = header;
    fillPinoutNote(note);
    return note;
  }

  function fillPinoutNote(note) {
    const found = mde ? PinoutSync.find(mde.view.state.doc.toString()) : null;
    const mine = found && found.header.map(c => c.replace(/[*_`]/g, '').trim().toLowerCase()).join('|') === note.dataset.header;
    const stale = !!(mine && pinoutState && pinoutState.stale);
    note.hidden = !stale;
    if (!stale) { note.innerHTML = ''; return; }
    note.innerHTML =
      '<i class="fas fa-triangle-exclamation" aria-hidden="true"></i>' +
      '<span>This pinout table doesn\u2019t match the wiring diagram any more.' +
      (pinoutState.edited === false ? '' : ' Refreshing it replaces any changes you made to the table.') + '</span>' +
      '<button type="button" class="btn btn-sm btn-outline-secondary pinout-refresh"><i class="fas fa-rotate me-1"></i>Refresh</button>';
  }

  // Puts `block` in the text as the pinout table: replacing the one there
  // (asking first when the writer's changes would be lost) or after the
  // wiring image. Returns false when the writer said no.
  function putPinout(block) {
    const view = mde.view;
    const markdown = view.state.doc.toString();
    const found = PinoutSync.find(markdown);
    const text = PinoutSync.withMarker(block);
    if (!found) {
      insertAfterWiring(view, text);
    } else {
      const same = PinoutSync.normalize(found.block) === PinoutSync.normalize(block);
      const edited = found.hash ? PinoutSync.hash(found.block) !== found.hash : true;
      if (!same && edited && !window.confirm(found.hash
        ? 'You\u2019ve edited the pinout table since it was made. Refreshing it from the wiring diagram replaces your changes.\n\nRefresh the table anyway?'
        : 'Refreshing the pinout table from the wiring diagram replaces the table as it is now, including any changes you made to it.\n\nRefresh the table anyway?')) return false;
      view.dispatch({ changes: { from: found.from, to: found.to, insert: text }, userEvent: 'input' });
    }
    pinoutFresh = { key: wiringKey(view.state.doc.toString()), block };
    checkPinout();
    return true;
  }

  async function refreshPinout() {
    let block;
    try { block = await freshPinout(); } catch (e) { alert('Could not read the wiring: ' + (e.message || e)); return; }
    if (block == null) { alert('This project has no saved wiring to make the table from.'); return; }
    if (!block) { alert('Nothing is wired yet, so there is no pinout table to make.'); return; }
    putPinout(block);
  }

  // Links the first Bill of Materials row named `name` that isn't linked
  // to a part yet to the catalog part { slug }, keeping the row's own
  // wording as the link text (BomSync.linkRow). False when the table was
  // left alone: no such row, or one whose shop link has nowhere to go.
  function linkBomRow(view, name, part, opts) {
    if (!part || !part.slug) return false;
    const edit = BomSync.linkRow(view.state.doc.toString(), name, part.slug, opts);
    if (!edit) return false;
    const line = view.state.doc.line(edit.line + 1);
    view.dispatch({ changes: { from: line.from, to: line.to, insert: edit.text }, userEvent: 'input' });
    scheduleBomLinks();
    return true;
  }

  // Every Bill of Materials row linking catalog part `slug` switched to
  // part { slug, name } (BomSync.switchRows), named after it: how many
  // rows changed.
  function switchBomRows(view, slug, part) {
    if (!part || !part.slug) return 0;
    const edits = BomSync.switchRows(view.state.doc.toString(), slug, part.slug, part.name);
    if (!edits.length) return 0;
    const changes = edits.map(e => {
      const line = view.state.doc.line(e.line + 1);
      return { from: line.from, to: line.to, insert: e.text };
    });
    view.dispatch({ changes, userEvent: 'input' });
    scheduleBomLinks();
    return edits.length;
  }

  // The Bill of Materials rows that link any of `slugs`, taken out.
  function removeBomRows(view, slugs) {
    const table = ProjectSections.sectionTable(view.state.doc.toString(), 'bill-of-materials');
    if (!table) return;
    const want = new Set(slugs);
    const changes = [];
    table.rows.forEach((cells, r) => {
      const linked = cells.some(cell => {
        const m = cell.match(/\]\(([^)\s]+)/);
        return m && want.has(PartLinks.slugOf(m[1]));
      });
      if (!linked) return;
      const line = view.state.doc.line(table.lines[r] + 1);
      changes.push({ from: line.from, to: Math.min(line.to + 1, view.state.doc.length) });
    });
    if (changes.length) view.dispatch({ changes, userEvent: 'delete' });
  }

  // --- Diagrams (issue #270) ---
  //
  // The drawing tool (diagram-editor.js). `/diagram` creates one from a
  // template and puts its image at the cursor; "Edit diagram" on the
  // image reopens it. A new diagram closed without saving is taken out.
  const DIAGRAM_RE = /!\[([^\]]*)\]\((https:\/\/projects\.kevsrobots\.com\/api\/projects\/\d+\/diagrams\/(\d+)\.svg(?:\?v=\d+)?)\)/g;
  const diagramSrcId = src => { const m = String(src || '').match(/\/api\/projects\/\d+\/diagrams\/(\d+)\.svg/); return m ? +m[1] : null; };

  function diagramUrl(d) {
    return API + '/api/projects/' + d.project_id + '/diagrams/' + d.id + '.svg';
  }
  function diagramMarkdown(d, version) {
    const alt = String(d.title || 'Diagram').replace(/([\[\]])/g, '\\$1');
    return '![' + alt + '](' + diagramUrl(d) + '?v=' + (version || Date.parse(d.updated_at) || 0) + ')';
  }
  // Every image of diagram `id` in the text, as { from, to }.
  function diagramLinks(markdown, id) {
    const out = [];
    for (const m of markdown.matchAll(DIAGRAM_RE)) if (+m[3] === id) out.push({ from: m.index, to: m.index + m[0].length });
    return out;
  }

  async function newDiagram(view, template) {
    if (!currentProject) await saveProject();
    if (!currentProject) { alert('Add a title and save before adding a diagram.'); return; }
    const count = (await (await apiFetch(API + '/api/projects/' + currentProject.id + '/diagrams', { credentials: 'include' })).json().catch(() => [])).length || 0;
    const t = DiagramEditor.TEMPLATES.find(x => x.id === template);
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/diagrams', {
      method: 'POST', credentials: 'include', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ title: (t && t.id !== 'blank' ? t.label : 'Diagram') + (count ? ' ' + (count + 1) : '') }),
    });
    if (!resp.ok) { alert('Could not create the diagram (HTTP ' + resp.status + ').'); return; }
    const d = await resp.json();
    ProjectSlashCommands.insertAtCursor(view, diagramMarkdown(d, 0), true);
    openDiagram(d.id, { template, fresh: true });
  }

  function openDiagram(id, opts) {
    opts = opts || {};
    const view = mde.view;
    return DiagramEditor.open({
      projectId: currentProject.id,
      diagramId: id,
      template: opts.template,
      apiFetch: (url, o) => apiFetch(url, Object.assign({ credentials: 'include' }, o || {})),
      listImages: async () => {
        const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/images', { credentials: 'include' });
        return resp.ok ? pictureImages(await resp.json()).map(img => ({ url: imageViewUrl(img), title: img.caption || (img.filename || '').replace(/\.[^.]+$/, '') })) : [];
      },
      uploadImage: async (blob, name) => {
        const file = blob instanceof File ? blob : new File([blob], name || 'diagram-image.png', { type: blob.type || 'image/png' });
        const img = await uploadSingleImage(file);
        loadImages();
        return { url: imageViewUrl(img) };
      },
      placeImage: d => {
        const md = view.state.doc.toString();
        const changes = diagramLinks(md, d.id).map(r => ({ ...r, insert: diagramMarkdown(d) }));
        if (changes.length) view.dispatch({ changes, userEvent: 'input' });
        else ProjectSlashCommands.insertAtCursor(view, diagramMarkdown(d), true);
      },
      onClose: async saved => {
        if (!opts.fresh || saved) return;
        // Never saved: take the new diagram back out.
        const md = view.state.doc.toString();
        const changes = diagramLinks(md, id).map(r => {
          const after = md.slice(r.to, r.to + 2);
          return { from: r.from, to: r.to + (after === '\n\n' ? 2 : after[0] === '\n' ? 1 : 0) };
        });
        if (changes.length) view.dispatch({ changes, userEvent: 'delete' });
        await apiFetch(API + '/api/projects/' + currentProject.id + '/diagrams/' + id, { method: 'DELETE', credentials: 'include' }).catch(() => {});
      },
    });
  }

  // "Edit wiring" / "Edit diagram" on those images in the live view, and a
  // double-click on the picture does the same. The editor redraws its images
  // at will, so the buttons go back on whenever one appears. (Layers graphics
  // and 3D scenes open on a double-click in the editor bundle itself.)
  function setupImageEditButtons(mde) {
    const root = mde.view.dom;
    const button = (wrap, icon, label, run) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'project-wiring-edit';
      btn.innerHTML = '<i class="fas ' + icon + ' me-1"></i>' + label;
      // Keep the click from moving the cursor into the image's Markdown.
      btn.addEventListener('mousedown', e => { e.preventDefault(); e.stopPropagation(); });
      btn.addEventListener('click', e => { e.preventDefault(); e.stopPropagation(); run(); });
      wrap.appendChild(btn);
    };
    const decorate = () => {
      root.querySelectorAll('.cm-md-image-wrap').forEach(wrap => {
        const img = wrap.querySelector('img.cm-md-image');
        if (!img || wrap.querySelector('.project-wiring-edit')) return;
        const src = img.getAttribute('src');
        const onDoubleClick = (what, run) => {
          img.title = 'Click to change the picture, double-click to edit the ' + what;
          // Tells the editor a double-click opens something, so a single
          // click's popover waits for it (markdown-editor livePreview.ts).
          img.dataset.mdDoubleClick = what;
          img.addEventListener('dblclick', e => { e.preventDefault(); run(); });
        };
        if (ProjectWiring.isWiringSrc(src)) {
          button(wrap, 'fa-plug', 'Edit wiring', openWiring);
          onDoubleClick('wiring', openWiring);
        }
        const id = diagramSrcId(src);
        if (id) {
          const edit = () => currentProject && openDiagram(id);
          button(wrap, 'fa-shapes', 'Edit diagram', edit);
          onDoubleClick('diagram', edit);
        }
      });
    };
    new MutationObserver(decorate).observe(root, { childList: true, subtree: true });
    decorate();
  }

  // Issue #265: a row in the Bill of Materials table for each part, one
  // of each unless it has a `qty`, after its last part. Parts the table
  // already links are left out. One with no slug (a screw, say) is a plain name. A project without the table gets one, under its Bill of
  // Materials heading when it has that.
  function addBomRows(view, parts) {
    const markdown = view.state.doc.toString();
    const parsed = BomSync.parse(markdown);
    const have = new Set(parsed ? parsed.rows.map(r => r.part_slug).filter(Boolean) : []);
    const adding = parts.filter(p => !p.slug || !have.has(p.slug));
    if (!adding.length) { view.focus(); return; }
    const label = p => p.name.replace(/([\[\]])/g, '\\$1').replace(/\|/g, '\\|');
    const link = p => (p.slug ? '[' + label(p) + '](' + PartLinks.href(p.slug) + ')' : label(p));
    const doc = view.state.doc;
    const table = ProjectSections.sectionTable(markdown, 'bill-of-materials');
    let at;
    let insert;
    if (table) {
      let partCol = table.header.findIndex(h => /^(part|parts|item|items|name|component|components)$/.test(h));
      if (partCol < 0) partCol = 0;
      const qtyCol = table.header.findIndex(h => /^(qty|quantity|count)$/.test(h));
      let after = table.headerLine + 1;
      table.rows.forEach((row, r) => { if (!ProjectSlashCommands.isTotalRow(row)) after = table.lines[r]; });
      const rows = adding.map(p => {
        const cells = table.header.map(() => '');
        cells[partCol] = link(p);
        if (qtyCol >= 0) cells[qtyCol] = String(p.qty || 1);
        return '| ' + cells.join(' | ') + ' |';
      });
      at = doc.line(after + 1).to;
      insert = '\n' + rows.join('\n');
    } else {
      const items = adding.map(p => ({ name: p.name, quantity: p.qty || 1, part_slug: p.slug, unit_cost: null }));
      const section = ProjectSections.get('bill-of-materials');
      const lines = markdown.split('\n');
      const headingLine = lines.findIndex(line => {
        const m = line.match(/^ {0,3}#{1,6}\s+(.*?)\s*#*\s*$/);
        return m && ProjectSections.match(m[1]) === section;
      });
      if (headingLine >= 0) {
        at = doc.line(headingLine + 1).to;
        insert = '\n\n' + BomSync.tableFromRows(items).split('\n').slice(2).join('\n').replace(/\n$/, '');
      } else {
        at = doc.length;
        const tail = markdown.endsWith('\n\n') || !markdown ? '' : markdown.endsWith('\n') ? '\n' : '\n\n';
        insert = tail + BomSync.tableFromRows(items, section.heading);
      }
    }
    view.dispatch({ changes: { from: at, insert }, selection: { anchor: at + insert.length }, scrollIntoView: true, userEvent: 'input' });
    view.focus();
  }

  // --- Part links (issue #263) ---
  //
  // A part named in the text links to its catalog page; part-links.js
  // draws those links as chips with the part's photo and a card on hover.
  // Right-clicking one offers Open, Change and Unlink, and a bar over the
  // editor offers to link the Bill of Materials rows that name a catalog
  // part exactly.
  const partApiUrl = url => (url && url.startsWith('/') ? API + url : url);

  async function searchCatalogParts(q) {
    const resp = await fetch(API + '/api/parts?limit=8&q=' + encodeURIComponent(q || ''));
    if (!resp.ok) return [];
    const parts = await resp.json();
    if (q) track('part.search', { results: parts.length });
    return parts.map(p => ({
      name: p.name,
      slug: p.slug,
      url: PartLinks.href(p.slug),
      thumb: partApiUrl(p.cover_url),
      detail: [p.category, 'used in ' + p.usage_count + (p.usage_count === 1 ? ' project' : ' projects')]
        .filter(Boolean).join(' \u00b7 '),
    }));
  }

  // A new catalog part, through the "New part" dialog (part-submit.js),
  // filled in from the Bill of Materials row named `name` when there is
  // one. Resolves to { name, slug, url, existing } (existing: they picked a
  // part already in the catalog), or null when they closed it. `origin`
  // is where the dialog grows from.
  async function createCatalogPart(name, origin) {
    const view = mde && mde.view;
    const row = view ? BomSync.rowDetails(view.state.doc.toString(), name) : null;
    const part = await PartSubmit.open({
      api: API,
      apiFetch: (url, opts) => apiFetch(url, Object.assign({ credentials: 'include' }, opts || {})),
      prefill: Object.assign({ name }, row || {}),
      origin: origin || (view && view.coordsAtPos(view.state.selection.main.head)) || null,
      searchParts: searchCatalogParts,
    });
    if (!part) return null;
    if (!part.existing) {
      showToast(part.status === 'private' || part.status === 'pending'
        ? '“' + part.name + '” is in your project now. Share it with everyone from the Parts tab to earn points.'
        : '“' + part.name + '” was added to the parts catalog.');
    }
    return { name: part.name, slug: part.slug, url: PartLinks.href(part.slug), existing: !!part.existing };
  }

  // The "New part" button on a Bill of Materials row whose part isn't
  // linked to the catalog yet: the dialog, then the row linked to the part.
  const NEW_PART_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M8 3v10M3 8h10"/></svg>';
  function bomNewPartAction({ header, row, col, value, heading }) {
    const section = heading && ProjectSections.match(heading);
    if (!section || section.id !== 'bill-of-materials') return null;
    if (ProjectSlashCommands.isTotalRow(row)) return null;
    const label = header.replace(/[*_`]/g, '').trim().toLowerCase();
    const isPartCol = /^(part|parts|item|items|name|component|components)$/.test(label);
    if (!isPartCol && col !== 0) return null;
    const raw = String(value || '').trim();
    const link = raw.match(/^\[((?:\\.|[^\]\\])*)\]\(([^)\s]+)[^)]*\)$/);
    if (link && PartLinks.slugOf(link[2])) return null;
    const name = (link ? link[1].replace(/\\([\[\]\\])/g, '$1') : raw).replace(/\\\|/g, '|').replace(/[*_`]/g, '').trim();
    if (name.length < 2) return null;
    return {
      label: 'New part',
      title: 'Add “' + name + '” to the parts catalog, with pictures and links',
      icon: NEW_PART_ICON,
      run: async (_cell, button) => {
        try {
          const part = await createCatalogPart(name, button);
          if (part && !linkBomRow(mde.view, name, part, { dropShopLink: !part.existing })) {
            showToast('The part was added, but this row could not be linked to it. Use /part in the row to link it.');
          }
        } catch (err) {
          showToast(err.message || String(err));
        }
      },
    };
  }

  // The [text](url) of the link to `slug` nearest where `link` was
  // clicked (x, y) in the text.
  function partLinkRange(view, link, slug, x, y) {
    let pos = view.posAtCoords({ x, y });
    if (pos == null) {
      try { pos = view.posAtDOM(link); } catch (_) { pos = 0; }
    }
    const doc = view.state.doc.toString();
    let best = null;
    for (const m of doc.matchAll(/\[((?:\\.|[^\]\\])*)\]\(([^)\s]+)\)/g)) {
      if (doc[m.index - 1] === '!' || PartLinks.slugOf(m[2]) !== slug) continue;
      const from = m.index;
      const to = from + m[0].length;
      const d = pos < from ? from - pos : pos > to ? pos - to : 0;
      if (!best || d < best.d) best = { from, to, d, text: m[1].replace(/\\([\[\]\\])/g, '$1') };
    }
    return best;
  }

  let partMenu = null;
  function closePartMenu() {
    if (partMenu) partMenu.remove();
    partMenu = null;
  }

  function showPartMenu(view, link, x, y) {
    closePartMenu();
    const range = partLinkRange(view, link.el, link.slug, x, y);
    if (!range) return;
    // The link as it was when the menu opened. The text under it is
    // redrawn as the cursor moves, so `link.el` may be gone by now.
    const source = view.state.sliceDoc(range.from, range.to);
    const replace = insert => {
      if (view.state.sliceDoc(range.from, range.to) !== source) return;
      view.dispatch({ changes: { from: range.from, to: range.to, insert }, selection: { anchor: range.from + insert.length }, userEvent: 'input' });
      view.focus();
    };
    const actions = [
      ['Open part page', () => PartLinks.openPart(link.slug)],
      ['Change part\u2026', () => {
        view.dispatch({ selection: { anchor: range.to } });
        ProjectSlashCommands.partPicker(view, slashContext(), part => {
          replace(ProjectSlashCommands.partLink(part));
        }, { placeholder: 'Change to\u2026' });
      }],
      ['Unlink', () => replace(range.text)],
    ];
    partMenu = document.createElement('div');
    partMenu.className = 'part-link-menu';
    partMenu.setAttribute('role', 'menu');
    actions.forEach(([label, run]) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.setAttribute('role', 'menuitem');
      b.textContent = label;
      b.addEventListener('click', () => { closePartMenu(); run(); });
      partMenu.appendChild(b);
    });
    partMenu.addEventListener('keydown', e => {
      const items = [...partMenu.querySelectorAll('button')];
      const i = items.indexOf(document.activeElement);
      if (e.key === 'Escape') { e.preventDefault(); closePartMenu(); view.focus(); }
      else if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
        e.preventDefault();
        items[(i + (e.key === 'ArrowDown' ? 1 : -1) + items.length) % items.length].focus();
      }
    });
    document.body.appendChild(partMenu);
    partMenu.style.left = Math.min(x, window.innerWidth - partMenu.offsetWidth - 8) + 'px';
    partMenu.style.top = Math.min(y, window.innerHeight - partMenu.offsetHeight - 8) + 'px';
    partMenu.querySelector('button').focus();
  }

  // Swaps the code of the ```lang block drawn in `el` (its text was `source`)
  // for `next`, or removes the whole block (fences too) when `next` is null.
  // Several blocks can hold the same code, so it takes the one nearest the
  // drawing.
  function replaceFencedBlock(el, lang, source, next) {
    if (!mde || !mde.view) return;
    const view = mde.view;
    let at = 0;
    try { at = view.posAtDOM(el); } catch (e) { /* not in the editor any more */ return; }
    const doc = view.state.doc.toString();
    const fence = new RegExp('^(`{3,}|~{3,})' + lang + '[^\\n]*\\n([\\s\\S]*?)^\\1[ \\t]*$', 'gim');
    let best = null;
    let m;
    while ((m = fence.exec(doc))) {
      if (m[2].trim() !== String(source).trim()) continue;
      const from = m.index + m[0].indexOf('\n') + 1;
      const to = from + m[2].length;
      if (!best || Math.abs(from - at) < Math.abs(best.from - at)) {
        best = { from, to, start: m.index, end: m.index + m[0].length };
      }
    }
    if (!best) return;
    if (next === null) {
      // The editor's own removal: the block and a blank line next to it,
      // then a "Code box removed · Undo" note, like its other bins.
      if (typeof mde.removeBlock === 'function') {
        mde.removeBlock(best.start, Math.max(best.start, best.end - 1), 'Code box');
        return;
      }
      // The block, plus one blank line around it so no gap is left behind.
      let start = best.start;
      let end = best.end;
      if (doc[end] === '\n') end++;
      if (doc.slice(end, end + 1) === '\n') end++;
      else if (start > 0 && doc[start - 1] === '\n' && doc[start - 2] === '\n') start--;
      view.dispatch({ changes: { from: start, to: end, insert: '' } });
      return;
    }
    view.dispatch({ changes: { from: best.from, to: best.to, insert: next.replace(/\n*$/, '\n') } });
  }

  function setupPartLinks(editor) {
    const view = editor.view;
    PartLinks.attachHover(view.contentDOM);
    PartLinks.thumbsFor(view.state.doc.toString());
    view.contentDOM.addEventListener('contextmenu', e => {
      const link = PartLinks.linkAt(e.target);
      if (!link) return;
      e.preventDefault();
      PartLinks.hideCard();
      showPartMenu(view, link, e.clientX, e.clientY);
    });
    // Cmd/Ctrl-click a part link (also in a table cell) opens its page in a
    // new tab; a plain click still edits the text.
    view.contentDOM.addEventListener('mousedown', e => {
      if (!(e.metaKey || e.ctrlKey) || e.button !== 0) return;
      const link = PartLinks.linkAt(e.target);
      if (!link) return;
      e.preventDefault();
      e.stopPropagation();
      PartLinks.hideCard();
      PartLinks.openPart(link.slug);
    }, true);
    document.addEventListener('mousedown', e => {
      if (partMenu && !partMenu.contains(e.target)) closePartMenu();
    }, true);
    const bar = document.getElementById('bom-link-bar');
    if (bar) {
      bar.addEventListener('click', e => {
        const action = e.target.closest('[data-action]');
        if (!action) return;
        if (action.dataset.action === 'link-all') linkAllBomParts();
        else if (action.dataset.action === 'review') reviewBomPart();
        else if (action.dataset.action === 'insert-bom') insertBomTable();
        else if (action.dataset.action === 'dismiss') { bomLinkBarDismissed = true; bar.hidden = true; updateBomLinkBar(); }
      });
    }
    scheduleBomLinks();
  }

  // The Bill of Materials table's rows whose part isn't a link:
  // [{ name, text, line, start, end }], line counted from 0 and start/end
  // the columns of the cell's text.
  function unlinkedBomRows(markdown) {
    const table = ProjectSections.sectionTable(markdown, 'bill-of-materials');
    if (!table) return [];
    let col = table.header.findIndex(h => /^(part|parts|item|name|component)s?$/.test(h));
    if (col < 0) col = 0;
    const lines = markdown.split('\n');
    const out = [];
    table.lines.forEach((line, r) => {
      if (ProjectSlashCommands.isTotalRow(table.rows[r])) return;
      const text = lines[line];
      const pipes = [...text.matchAll(/(?<!\\)\|/g)].map(m => m.index);
      if (pipes[col] === undefined) return;
      let start = pipes[col] + 1;
      let end = pipes[col + 1] === undefined ? text.length : pipes[col + 1];
      while (start < end && /\s/.test(text[start])) start++;
      while (end > start && /\s/.test(text[end - 1])) end--;
      const cell = text.slice(start, end);
      if (/\]\(/.test(cell)) return; // already a link
      const name = cell.replace(/[*_`]/g, '').replace(/\\\|/g, '|').trim();
      if (name) out.push({ name, text: cell, line, start, end });
    });
    return out;
  }

  const resolvedParts = new Map(); // lower-cased name -> { slug } or null
  let bomLinkBarDismissed = false;

  async function resolvePartNames(names) {
    const missing = [...new Set(names.map(n => n.toLowerCase()))].filter(n => !resolvedParts.has(n));
    if (missing.length) {
      const qs = missing.slice(0, 100).map(n => 'names=' + encodeURIComponent(n)).join('&');
      const resp = await fetch(API + '/api/parts/_resolve?' + qs).catch(() => null);
      if (resp && resp.ok) {
        for (const r of await resp.json()) resolvedParts.set(r.name.toLowerCase(), r.slug ? r : null);
      }
    }
    return names.map(n => resolvedParts.get(n.toLowerCase()) || null);
  }

  async function updateBomLinkBar() {
    if (!mde || !mde.view) return;
    const markdown = mde.view.state.doc.toString();
    PartLinks.thumbsFor(markdown);
    const bar = document.getElementById('bom-link-bar');
    if (!bar) return;
    // A project saved before the table lived in the text (issue #264).
    if (storedBom && storedBom.length && !BomSync.parse(markdown)) {
      const n = storedBom.length;
      setBomHint({
        title: n + ' Bill of Materials ' + (n === 1 ? 'row isn\u2019t' : 'rows aren\u2019t') + ' in the text yet',
        actions: [{ label: 'Insert BOM table', run: insertBomTable }],
      });
      bar.innerHTML =
        '<i class="fas fa-list" aria-hidden="true"></i>' +
        '<span>This project has ' + n + ' Bill of Materials ' + (n === 1 ? 'row' : 'rows') +
        ' that ' + (n === 1 ? 'isn\u2019t' : 'aren\u2019t') + ' in the text yet.</span>' +
        '<button type="button" class="btn btn-sm btn-success" data-action="insert-bom">Insert BOM table</button>';
      bar.hidden = false;
      return;
    }
    const rows = unlinkedBomRows(markdown);
    if (!rows.length) { setBomHint(null); bar.hidden = true; return; }
    const matches = (await resolvePartNames(rows.map(r => r.name))).filter(Boolean).length;
    const n = rows.length;
    const linkLabel = 'Link ' + (matches === n ? (n === 1 ? 'it' : 'all ' + n) : matches + ' exact ' + (matches === 1 ? 'match' : 'matches'));
    // Listed in the hints panel even once the bar is closed, which is
    // how the bar comes back.
    setBomHint({
      title: n + (n === 1 ? ' part in the Bill of Materials isn\u2019t' : ' parts in the Bill of Materials aren\u2019t') + ' linked',
      detail: 'Link them to the parts catalog so their photos and details show.',
      actions: [
        ...(bomLinkBarDismissed ? [{ label: 'Show the bar', run: showBomLinkBar }] : []),
        ...(matches ? [{ label: linkLabel, run: linkAllBomParts }] : []),
        { label: 'Review', run: reviewBomPart },
      ],
    });
    if (bomLinkBarDismissed) { bar.hidden = true; return; }
    bar.innerHTML =
      '<i class="fas fa-link" aria-hidden="true"></i>' +
      '<span>' + n + (n === 1 ? ' part in the Bill of Materials isn\u2019t' : ' parts in the Bill of Materials aren\u2019t') +
      ' linked to the parts catalog.</span>' +
      (matches ? '<button type="button" class="btn btn-sm btn-success" data-action="link-all">' + linkLabel + '</button>' : '') +
      '<button type="button" class="btn btn-sm btn-outline-secondary" data-action="review">Review</button>' +
      '<button type="button" class="btn-close ms-auto" data-action="dismiss" aria-label="Hide"></button>';
    bar.hidden = false;
  }

  // The Bill of Materials hint in the editor's hints panel (the status
  // bar's "N hints"), or none.
  function setBomHint(hint) {
    setEditorHint('bom-links', hint);
  }

  // setHints replaces the whole list, so each of the page's hints is kept
  // here by id and the list is sent again whenever one changes.
  const editorHints = new Map();
  function setEditorHint(id, hint) {
    if (hint) editorHints.set(id, Object.assign({ id: id }, hint));
    else editorHints.delete(id);
    if (!mde || typeof mde.setHints !== 'function') return;
    mde.setHints(Array.from(editorHints.values()));
  }

  function showBomLinkBar() {
    bomLinkBarDismissed = false;
    updateBomLinkBar().then(() => {
      const bar = document.getElementById('bom-link-bar');
      if (bar && !bar.hidden) bar.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    });
  }

  let bomLinksTimer = null;
  let galleryAddTimer = null;
  function scheduleGalleryAddBar() {
    clearTimeout(galleryAddTimer);
    galleryAddTimer = setTimeout(updateGalleryAddBar, 1000);
  }

  function scheduleBomLinks() {
    clearTimeout(bomLinksTimer);
    bomLinksTimer = setTimeout(updateBomLinkBar, 1000);
  }

  // --- Bill of Materials tip ---
  //
  // Above the Bill of Materials table in the editor: what the Qty and Price
  // columns do (BomSync.totalsChanges keeps the Total column and row). It
  // can be closed (remembered on this device); the hints panel brings it
  // back. Closing hides it with a class rather than redrawing, because the
  // editor only redraws its tables when the text changes.
  const BOM_TIP_CLOSED_KEY = 'projectEditor.bomTipClosed';
  let bomTipClosed = false;
  try { bomTipClosed = localStorage.getItem(BOM_TIP_CLOSED_KEY) === '1'; } catch (e) {}

  function bomTableTip(rows, heading) {
    const section = heading && ProjectSections.match(heading);
    if (!section || section.id !== 'bill-of-materials') return null;
    const header = (rows[0] || []).map(h => h.replace(/[*_`]/g, '').trim().toLowerCase());
    const priced = header.some(h => /^(qty|quantity|count)$/.test(h)) &&
      header.some(h => BomSync.isPriceHeader(h));
    const tip = document.createElement('div');
    tip.className = 'kr-notice bom-table-tip';
    tip.setAttribute('role', 'note');
    tip.innerHTML =
      '<i class="fas fa-calculator" aria-hidden="true"></i>' +
      '<span>' + (priced
        ? 'Each row\u2019s <strong>Total</strong> is Qty \u00d7 Price, and the <strong>Total</strong> row adds them up. The editor fills both in for you. Write prices with a dot, like 4.99, and pick a currency from the <strong>Price</strong> column\u2019s menu. A part from the parts catalog brings its price with it.'
        : 'Add a <strong>Qty</strong> column and a <strong>Price</strong> column, and the editor adds a <strong>Total</strong> column and a <strong>Total</strong> row for you.') +
      '</span>' +
      '<button type="button" class="btn-close" aria-label="Hide this tip"></button>';
    tip.querySelector('.btn-close').addEventListener('click', () => setBomTipClosed(true));
    return tip;
  }

  // The Bill of Materials' Qty (Quantity, Count) cells get up and down
  // buttons in the editor, and Alt+Up / Alt+Down. Each step writes the plain
  // number into the Markdown, so the totals are worked out again as when
  // it's typed. Not the Total row, whose Qty cell stays empty.
  function bomQtyStepper({ header, row, heading }) {
    const section = heading && ProjectSections.match(heading);
    if (!section || section.id !== 'bill-of-materials') return null;
    if (!/^(qty|quantity|count)$/.test(header.replace(/[*_`]/g, '').trim().toLowerCase())) return null;
    if (ProjectSlashCommands.isTotalRow(row)) return null;
    return { min: 0 };
  }

  // The Bill of Materials' Price column menu offers a currency. Choosing one
  // names it in the header ("Price (£)") and writes every price and total
  // in it with its decimals, so "4" shows as "£4.00"; prices typed later
  // follow it (BomSync.totalsChanges).
  const COIN_ICON = 'M8 2.5a5.5 5.5 0 1 0 0 11 5.5 5.5 0 0 0 0-11zM10 6.2A1.9 1.9 0 0 0 6.5 7v3.8M5.5 8.5h3M5.5 10.8h4.8';
  function bomCurrencyAction({ header, rows, heading }) {
    const section = heading && ProjectSections.match(heading);
    if (!section || section.id !== 'bill-of-materials') return null;
    if (!BomSync.isPriceHeader(header)) return null;
    const current = BomSync.tableCurrency(rows);
    const option = (code, label) => ({ label, checked: current === code, apply: r => BomSync.withCurrency(r, code) });
    return {
      label: 'Currency' + (current ? ' (' + current + ')' : ''),
      icon: COIN_ICON,
      options: BomSync.CURRENCIES.map(c => option(c.code, c.name + ' (' + BomSync.formatPrice(0, c.code).replace(/[\d.\s]/g, '') + ')'))
        .concat([option(null, 'No currency')]),
    };
  }

  function setBomTipClosed(closed) {
    bomTipClosed = closed;
    try {
      if (closed) localStorage.setItem(BOM_TIP_CLOSED_KEY, '1');
      else localStorage.removeItem(BOM_TIP_CLOSED_KEY);
    } catch (e) {}
    contentEditor.parentElement.classList.toggle('bom-tip-closed', closed);
    setEditorHint('bom-tip', closed ? {
      title: 'Bill of Materials totals',
      detail: 'Add Qty and Price columns to the Bill of Materials table, and a Total column and row are added for you.',
      actions: [{ label: 'Show the tip', run: () => {
        setBomTipClosed(false);
        const tip = contentEditor.parentElement.querySelector('.bom-table-tip');
        if (tip) tip.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
      } }],
    } : null);
  }
  if (bomTipClosed) setBomTipClosed(true);

  // --- Bill of Materials sync (issue #264) ---
  //
  // The stored BOM rows (cost estimates, the parts catalog's "used in
  // projects") follow the Bill of Materials table after each save. Without
  // a table nothing changes, so a project saved before the table lived in
  // the text keeps its rows, and the bar above offers to write them out.
  let storedBom = null; // the API's rows as last seen; null until loaded
  let lastBomSync = null; // the rows last sent
  let bomSync = Promise.resolve();

  async function loadStoredBom() {
    if (!currentProject) { storedBom = []; return; }
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/bom', { credentials: 'include' });
    storedBom = resp.ok ? await resp.json() : null;
    scheduleBomLinks();
  }

  function syncBom(markdown) {
    bomSync = bomSync.then(() => syncBomNow(markdown)).catch(e => console.error('BOM sync failed:', e));
    return bomSync;
  }

  async function syncBomNow(markdown) {
    if (!currentProject) return;
    const parsed = BomSync.parse(markdown);
    if (!parsed) return;
    const body = JSON.stringify({ rows: parsed.rows });
    if (body === lastBomSync) return;
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/bom/sync', {
      method: 'PUT', credentials: 'include',
      headers: { 'Content-Type': 'application/json' },
      body,
    });
    if (!resp.ok) throw new Error(await resp.text());
    lastBomSync = body;
    storedBom = await resp.json();
  }

  function insertBomTable() {
    if (!storedBom || !storedBom.length) return;
    const view = mde.view;
    const doc = view.state.doc;
    const heading = ProjectSections.get('bill-of-materials').heading;
    const lead = !doc.length ? '' : doc.toString().endsWith('\n\n') ? '' : doc.toString().endsWith('\n') ? '\n' : '\n\n';
    const insert = lead + BomSync.tableFromRows(storedBom, heading);
    view.dispatch({ changes: { from: doc.length, insert }, selection: { anchor: doc.length + insert.length }, scrollIntoView: true, userEvent: 'input' });
    view.focus();
    updateBomLinkBar();
  }

  // Links each unlinked row that names a catalog part exactly, keeping
  // the row's own wording as the link's text.
  async function linkAllBomParts() {
    const view = mde.view;
    const rows = unlinkedBomRows(view.state.doc.toString());
    const found = await resolvePartNames(rows.map(r => r.name));
    const changes = [];
    rows.forEach((r, i) => {
      if (!found[i]) return;
      const line = view.state.doc.line(r.line + 1);
      changes.push({
        from: line.from + r.start,
        to: line.from + r.end,
        insert: '[' + r.text.replace(/([\[\]])/g, '\\$1') + '](' + PartLinks.href(found[i].slug) + ')',
      });
    });
    if (changes.length) view.dispatch({ changes, userEvent: 'input' });
    updateBomLinkBar();
  }

  // Picks the catalog part for the first unlinked row, starting from its name.
  function reviewBomPart() {
    const view = mde.view;
    const row = unlinkedBomRows(view.state.doc.toString())[0];
    if (!row) return;
    const line = view.state.doc.line(row.line + 1);
    const from = line.from + row.start;
    view.dispatch({ selection: { anchor: from, head: line.from + row.end }, scrollIntoView: true });
    view.focus();
    ProjectSlashCommands.partPicker(view, slashContext(), part => {
      if (!part.url) return;
      const cur = unlinkedBomRows(view.state.doc.toString()).find(r => r.line === row.line);
      if (!cur) return;
      const l = view.state.doc.line(cur.line + 1);
      view.dispatch({
        changes: { from: l.from + cur.start, to: l.from + cur.end, insert: '[' + cur.text.replace(/([\[\]])/g, '\\$1') + '](' + part.url + ')' },
        userEvent: 'input',
      });
      view.focus();
      updateBomLinkBar();
    }, { placeholder: 'Link \u201c' + row.name + '\u201d to\u2026', catalogOnly: true, query: row.name });
  }

  // --- Image autocomplete on `![` ---
  function setupImageAutocomplete(editor) {
    const view = editor.view;
    let popup = null;
    let images = [];
    let filteredImages = [];
    let activeIdx = 0;
    let start = null;

    function fetchImages() {
      fetchProjectImages().then(imgs => {
        images = pictureImages(imgs).map(img => ({ url: imageViewUrl(img), name: img.filename }));
        if (start !== null) update();
      }).catch(() => {});
    }
    fetchImages();

    function isOpen() {
      return popup && popup.style.display !== 'none';
    }

    function hidePopup() {
      if (popup) popup.style.display = 'none';
      start = null;
    }

    function renderPopup() {
      if (filteredImages.length === 0) {
        popup.innerHTML = '<div class="p-2 text-muted small">No matching images</div>';
        return;
      }
      popup.innerHTML = filteredImages.map((img, i) => `
        <div class="image-ac-item ${i === activeIdx ? 'active' : ''}" data-idx="${i}">
          <img src="${escapeHtmlAttr(img.url)}" style="width:30px;height:30px;object-fit:cover;border-radius:3px;margin-right:6px">
          <small>${escapeHtmlAttr(img.name)}</small>
        </div>
      `).join('');
      popup.querySelectorAll('.image-ac-item').forEach(item => {
        item.addEventListener('mousedown', e => {
          e.preventDefault();
          selectImage(parseInt(item.dataset.idx));
        });
      });
    }

    function selectImage(idx) {
      const img = filteredImages[idx];
      if (start === null || !img) return;
      const insert = '![' + img.name + '](' + img.url + ')';
      view.dispatch({
        changes: { from: start, to: view.state.selection.main.head, insert: insert },
        selection: { anchor: start + insert.length },
      });
      hidePopup();
      view.focus();
    }

    // Opens, filters or closes the list from the text before the cursor.
    function update() {
      const sel = view.state.selection.main;
      const line = view.state.doc.lineAt(sel.head);
      const match = sel.empty && line.text.slice(0, sel.head - line.from).match(/!\[([^\]]*)$/);
      if (!match) { hidePopup(); return; }
      if (start === null) {
        start = sel.head - match[0].length;
        fetchImages();
      }
      const query = match[1].toLowerCase();
      filteredImages = images.filter(im => im.name.toLowerCase().includes(query));
      activeIdx = 0;
      if (!popup) {
        popup = document.createElement('div');
        popup.className = 'image-autocomplete-popup';
        document.body.appendChild(popup);
      }
      const coords = view.coordsAtPos(sel.head);
      if (!coords) { hidePopup(); return; }
      popup.style.display = 'block';
      popup.style.left = coords.left + 'px';
      popup.style.top = (coords.bottom + 4) + 'px';
      renderPopup();
    }

    editor.on('change', () => {
      if (view.hasFocus) update();
      else hidePopup();
    });
    editor.on('blur', hidePopup);

    // Capturing on the editor's outer element runs before CodeMirror's keys.
    view.dom.addEventListener('keydown', e => {
      if (!isOpen()) return;
      if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
        if (filteredImages.length === 0) return;
        e.preventDefault();
        e.stopPropagation();
        const step = e.key === 'ArrowDown' ? 1 : -1;
        activeIdx = (activeIdx + step + filteredImages.length) % filteredImages.length;
        renderPopup();
      } else if ((e.key === 'Enter' || e.key === 'Tab') && filteredImages.length > 0) {
        e.preventDefault();
        e.stopPropagation();
        selectImage(activeIdx);
      } else if (e.key === 'Escape') {
        e.stopPropagation();
        hidePopup();
      } else if (e.key === 'ArrowLeft' || e.key === 'ArrowRight' || e.key === 'Home' || e.key === 'End') {
        hidePopup();
      }
    }, true);
    view.dom.addEventListener('mousedown', hidePopup);
  }

  function getEditorValue() {
    return mde ? mde.getDoc() : contentEditor.value;
  }

  function setEditorValue(val) {
    if (mde) mde.setDoc(val || '');
    else contentEditor.value = val || '';
    if (mde) schedulePinout();
  }

  // Diagram menu, under the toolbar's diagram button.
  async function showDiagramMenu(editor, btn) {
    const existing = document.querySelector('.diagram-menu-popover');
    if (existing) { existing.remove(); return; }
    const starters = await loadDiagramStarters();

    const rect = btn.getBoundingClientRect();
    const pop = document.createElement('div');
    pop.className = 'diagram-menu-popover';
    pop.style.cssText = 'position:fixed;z-index:10000;background:white;border:1px solid #ddd;border-radius:8px;padding:4px;box-shadow:0 4px 12px rgba(0,0,0,0.15);max-height:60vh;overflow-y:auto;left:' + rect.left + 'px;top:' + (rect.bottom + 4) + 'px;';
    pop.innerHTML = starters.map(() => '<div class="image-picker-item p-2" style="cursor:pointer"><small></small></div>').join('');
    document.body.appendChild(pop);

    pop.querySelectorAll('.image-picker-item').forEach((item, idx) => {
      item.querySelector('small').textContent = starters[idx].label;
      if (starters[idx].detail) item.title = starters[idx].detail;
      item.addEventListener('click', () => {
        editor.replaceSelection(starters[idx].md);
        editor.focus();
        pop.remove();
      });
    });

    setTimeout(() => {
      document.addEventListener('click', function closeMenu(e) {
        if (!pop.contains(e.target) && !btn.contains(e.target)) {
          pop.remove();
          document.removeEventListener('click', closeMenu);
        }
      });
    }, 10);
  }

  // --- File Upload ---
  // The sidebar's old #file-dropzone div was replaced with a click-to-pick
  // button (issue: unify the editor's two drop targets into a single
  // page-wide overlay). All drag-and-drop is now handled by the global
  // overlay further down — see setupGlobalDropzone().
  const fileInput = document.getElementById('file-input');
  fileInput.addEventListener('change', e => {
    // Picked files go through the same sorter as a drop.
    processDroppedFiles(Array.from(e.target.files || []));
    fileInput.value = '';
  });

  const FILE_KINDS = {
    py: 'Python Script', cpp: 'C++ Source', h: 'Header File', ino: 'Arduino Sketch',
    md: 'Markdown', txt: 'Text File', pdf: 'PDF Document', csv: 'Spreadsheet',
    stl: '3D Model (STL)', obj: '3D Model (OBJ)', gcode: 'G-Code', '3mf': '3D Model (3MF)',
    step: 'CAD Model (STEP)', stp: 'CAD Model (STEP)', dxf: 'CAD Drawing (DXF)',
    dwg: 'CAD Drawing (DWG)', scad: 'OpenSCAD', f3d: 'Fusion 360', fcstd: 'FreeCAD',
    kicad_pcb: 'KiCad PCB', kicad_sch: 'KiCad Schematic', brd: 'PCB Board', sch: 'Schematic',
    json: 'JSON Data', xml: 'XML Data', yaml: 'YAML Config', yml: 'YAML Config', toml: 'TOML Config',
    zip: 'ZIP Archive', tar: 'TAR Archive', gz: 'GZIP Archive', '7z': '7-Zip Archive', rar: 'RAR Archive',
    svg: 'SVG Image',
  };

  const FILE_ICONS = {
    py: 'fa-python fab', cpp: 'fa-file-code fas', h: 'fa-file-code fas', ino: 'fa-microchip fas',
    pdf: 'fa-file-pdf fas', md: 'fa-file-alt fas', txt: 'fa-file-alt fas', csv: 'fa-file-csv fas',
    stl: 'fa-cube fas', obj: 'fa-cube fas', gcode: 'fa-cube fas', '3mf': 'fa-cube fas',
    step: 'fa-drafting-compass fas', stp: 'fa-drafting-compass fas', dxf: 'fa-drafting-compass fas',
    dwg: 'fa-drafting-compass fas', scad: 'fa-drafting-compass fas', f3d: 'fa-drafting-compass fas',
    fcstd: 'fa-drafting-compass fas',
    kicad_pcb: 'fa-microchip fas', kicad_sch: 'fa-microchip fas', brd: 'fa-microchip fas', sch: 'fa-microchip fas',
    json: 'fa-file-code fas', xml: 'fa-file-code fas', yaml: 'fa-file-code fas', yml: 'fa-file-code fas',
    zip: 'fa-file-archive fas', tar: 'fa-file-archive fas', gz: 'fa-file-archive fas',
    svg: 'fa-image fas',
  };

  function fileKind(filename) {
    const ext = (filename || '').split('.').pop().toLowerCase();
    return FILE_KINDS[ext] || ext.toUpperCase() + ' File';
  }

  function fileIcon(filename) {
    const ext = (filename || '').split('.').pop().toLowerCase();
    return FILE_ICONS[ext] || 'fa-file fas';
  }

  let projectFiles = []; // the last list loadFiles() fetched
  let modelGallery = null; // ProjectModels handle, to keep the shown model across re-renders
  // The Files & Models panel, even while it's out of the page: under its
  // heading it lives in an editor block, which the editor takes out of the
  // document when it scrolls out of view (or a 3D scene covers it), so
  // getElementById can't find it or anything in it then.
  var filesPanelEl = null;
  function filesPart(id) {
    const el = document.getElementById(id);
    if (el) {
      if (id === 'editor-files-section') filesPanelEl = el;
      else if (!filesPanelEl) filesPanelEl = el.closest('#editor-files-section');
      return el;
    }
    if (!filesPanelEl) return null;
    return filesPanelEl.id === id ? filesPanelEl : filesPanelEl.querySelector('#' + id);
  }

  async function loadFiles() {
    if (!currentProject) return;
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/files', { credentials: 'include' });
    projectFiles = await resp.json();
    renderFiles();
    renderMissingThumbnails();
    loadQuota();
  }

  // The project's storage at the top of Files & Models: how much of its
  // limit its files use (as stored: models are kept gzipped) and what's left.
  async function loadQuota() {
    const box = filesPart('files-quota');
    if (!box || !currentProject) return;
    try {
      const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/files/usage', { credentials: 'include' });
      if (!resp.ok) { box.hidden = true; return; }
      renderQuota(box, await resp.json());
    } catch (e) {
      box.hidden = true;
    }
  }

  function renderQuota(box, q) {
    const mb = n => {
      const v = n / (1024 * 1024);
      return (v >= 10 || v === 0 ? Math.round(v) : v.toFixed(1)) + ' MB';
    };
    const used = Math.max(0, q.used || 0);
    const limit = Math.max(1, q.limit || 1);
    const pct = Math.min(100, used / limit * 100);
    const left = Math.max(0, limit - used);
    box.classList.toggle('is-near', pct >= 80 && pct < 100);
    box.classList.toggle('is-full', pct >= 100 || left < 1024 * 1024);
    box.innerHTML =
      '<div class="kr-files-quota-text"><span><strong>' + mb(used) + '</strong> of ' + mb(limit) + ' used</span>' +
      '<span class="kr-files-quota-left">' + (left ? mb(left) + ' left' : 'Storage full: delete a file to make room') + '</span></div>' +
      '<div class="kr-files-quota-bar" role="progressbar" aria-label="Project storage used" aria-valuemin="0" aria-valuemax="100" aria-valuenow="' +
      Math.round(pct) + '"><span style="width:' + pct.toFixed(1) + '%"></span></div>';
    box.title = '3D models and text files are stored compressed, so they take less than their download size. Pictures don\u2019t count.';
    box.hidden = false;
  }

  // Files & Models: the models as a filmstrip gallery (project-models.js,
  // like Printables: a big picture with a cube badge when it is rendered
  // from the model, a strip of the others under it), then the other files
  // as a compact table, then Download files. Descriptions are edited in
  // place; a model's print settings are an optional second box shown when
  // the description is being edited (issues #187, #261).
  function renderFiles() {
    const section = filesPart('editor-files-section');
    if (section && (section.querySelector('.kr-file-fields.is-editing')
        || (document.activeElement && document.activeElement.closest('.kr-print-inputs, .kr-print-cell')
            && section.contains(document.activeElement)))) {
      section.dataset.renderPending = '1';
      return;
    }
    if (section) delete section.dataset.renderPending;
    const files = projectFiles;
    const models = files.filter(f => f.file_type === 'model');
    const others = files.filter(f => f.file_type !== 'model');
    const view = ProjectModels.normaliseView(currentProject && currentProject.files_view);

    const bar = filesPart('editor-models-viewbar');
    if (bar) bar.innerHTML = models.length ? ProjectModels.viewToggle(view, 'Show models to visitors as') : '';

    const gallery = filesPart('model-gallery');
    const canView = f => !!(window.ModelThumbnails && ModelThumbnails.canRender(f.filename));
    const openViewer = f => ModelThumbnails.openViewer({
      url: fileDownloadUrl(f) + '?preview=1', name: f.filename, downloadUrl: fileDownloadUrl(f),
      colour: ProjectModels.colourHex(f.print_colour),
    });
    const fetchThumb = url => apiFetch(url, { credentials: 'include' });
    const del = f => `<button type="button" class="btn btn-sm text-danger p-0" onclick="deleteFile(${f.id})" title="Delete ${escapeHtmlAttr(f.filename)}" aria-label="Delete ${escapeHtmlAttr(f.filename)}"><i class="fas fa-trash fa-xs"></i></button>`;
    if (!window.ProjectModels) {
      modelGallery = null;
    } else if (view === 'table') {
      ProjectModels.renderTable(gallery, models, {
        thumbUrl: fileThumbUrl, canView, openViewer, fetch: fetchThumb,
        head: '<th data-sort="name">Part</th><th class="kr-col-qty" data-sort="qty">Qty</th><th class="kr-col-colour" data-sort="colour">Colour</th><th class="kr-col-filament" data-sort="filament">Filament</th><th class="kr-col-size" data-sort="size">Size</th><th style="width:30px"></th>',
        cells: f => `
          <td class="file-description">
            <a href="${fileDownloadUrl(f)}" class="fw-semibold">${escapeHtmlAttr(f.filename)}</a>
            ${renderFileFields(f)}
          </td>
          <td class="kr-col-qty kr-print-cell" data-file-id="${f.id}">${printInput(f, 'print_qty')}</td>
          <td class="kr-col-colour kr-print-cell" data-file-id="${f.id}">${printInput(f, 'print_colour')}</td>
          <td class="kr-col-filament kr-print-cell" data-file-id="${f.id}">${printInput(f, 'filament')}</td>
          <td class="kr-col-size">${ProjectModels.formatSize(f.file_size)}</td>
          <td>${del(f)}</td>`,
      });
    } else {
      modelGallery = ProjectModels.render(gallery, models, {
        selectedId: modelGallery && modelGallery.selectedId(),
        thumbUrl: fileThumbUrl, canView, openViewer, fetch: fetchThumb,
        modelUrl: f => fileDownloadUrl(f) + '?preview=1',
        details: f => `
          <div class="kr-models-details-main">
            <div class="kr-models-details-name"><a href="${fileDownloadUrl(f)}">${escapeHtmlAttr(f.filename)}</a></div>
            <div class="kr-models-details-meta">${fileKind(f.filename)} · ${ProjectModels.formatSize(f.file_size)}</div>
            ${renderFileFields(f)}
            <div class="kr-print-inputs" data-file-id="${f.id}">
              <label>Qty ${printInput(f, 'print_qty')}</label>
              <label>Colour ${printInput(f, 'print_colour')}</label>
              <label>Filament ${printInput(f, 'filament')}</label>
            </div>
          </div>
          <div class="kr-models-details-actions">${del(f)}</div>`,
      });
    }

    const list = filesPart('file-list');
    if (list) list.innerHTML = others.length ? `<table class="table table-single table-hover mb-0 files-table">
      <thead>
        <tr>
          <th style="width:36px"></th>
          <th>File</th>
          <th class="w-100">Description</th>
          <th class="text-muted small">Kind</th>
          <th class="text-muted small text-end">Size</th>
          <th style="width:30px"></th>
        </tr>
      </thead>
      <tbody>${others.map(f => `
        <tr data-file-id="${f.id}">
          <td class="text-muted text-center" style="width:36px"><i class="${fileIcon(f.filename)}"></i></td>
          <td><a href="${fileDownloadUrl(f)}">${escapeHtmlAttr(f.filename)}</a></td>
          <td class="file-description">${renderFileFields(f)}</td>
          <td class="text-muted small">${fileKind(f.filename)}</td>
          <td class="text-muted small text-end">${ProjectModels.formatSize(f.file_size)}</td>
          <td style="width:30px"><button class="btn btn-sm text-danger p-0" onclick="deleteFile(${f.id})" aria-label="Delete ${escapeHtmlAttr(f.filename)}"><i class="fas fa-trash fa-xs"></i></button></td>
        </tr>
      `).join('')}</tbody></table>` : '';

    const download = filesPart('download-files');
    if (download) download.hidden = files.length === 0;
    updateFilesPlacement();
  }

  // --- Where Files & Models go on the page ---
  //
  // The page puts the files and models under the write-up's Files & Models
  // heading (or an alias such as "3D printed parts"), wherever it is, and
  // at the end without one. While there are files and no heading, the
  // section says so, the hints panel offers to add it, and so does a drop.
  // The files go under the Files & Models heading, else under 3D printed
  // parts (the same order as view.html): { heading line, the line the
  // panel follows } (1-based), or null.
  const FILES_SECTIONS = ['files-and-models', '3d-printed-parts'];
  function filesSectionLines(markdown) {
    const lines = String(markdown || '').split('\n');
    const headings = [];
    let fence = null;
    lines.forEach((line, i) => {
      const f = /^ {0,3}(`{3,}|~{3,})/.exec(line);
      if (f) { fence = fence ? (f[1][0] === fence ? null : fence) : f[1][0]; return; }
      if (fence) return;
      const m = /^ {0,3}(#{1,6})\s+(.*?)\s*#*\s*$/.exec(line);
      if (m) {
        const section = ProjectSections.match(m[2]);
        headings.push({ index: i, level: m[1].length, id: section && section.id });
      }
    });
    for (const id of FILES_SECTIONS) {
      const k = headings.findIndex(h => h.id === id);
      if (k < 0) continue;
      const h = headings[k];
      // Straight under the heading line, above the section's own text
      // (Kev, 2026-11-02).
      const last = h.index;
      return { heading: h.index + 1, last: last + 1, id };
    }
    return null;
  }
  function hasFilesHeading(markdown) {
    return !!filesSectionLines(markdown);
  }

  // In the editor too, the Files & Models panel sits under that section's
  // text (an editor block), and goes back below the editor without one.
  let filesBlock = null;
  let filesHome = null;
  function placeFilesPanel() {
    const panel = filesPart('editor-files-section');
    if (!panel || !mde || !mde.view || typeof mde.openBlock !== 'function') return false;
    if (!filesHome) filesHome = { parent: panel.parentNode, next: panel.nextSibling };
    const doc = mde.view.state.doc;
    const where = filesSectionLines(doc.toString());
    if (!where) {
      if (filesBlock) { const b = filesBlock; filesBlock = null; b.close(); }
      if (panel.parentNode !== filesHome.parent) filesHome.parent.insertBefore(panel, filesHome.next);
      panel.classList.remove('is-in-text');
      return false;
    }
    const pos = doc.line(Math.min(where.last, doc.lines)).from;
    if (filesBlock && filesBlock.isOpen()) {
      if (doc.lineAt(Math.max(0, filesBlock.pos())).number !== doc.lineAt(pos).number) filesBlock.moveTo(pos);
    } else {
      filesBlock = mde.openBlock(pos, {
        slot: 'files',
        estimatedHeight: 480,
        onClose: () => {
          // Closed by the editor (it went away): put the panel back home.
          if (filesBlock && !filesBlock.isOpen()) filesBlock = null;
          if (panel.parentNode !== filesHome.parent) filesHome.parent.insertBefore(panel, filesHome.next);
          panel.classList.remove('is-in-text');
        },
      });
    }
    if (panel.parentNode !== filesBlock.element) filesBlock.element.appendChild(panel);
    panel.classList.add('is-in-text');
    return true;
  }

  // A # Files & Models heading at the end of the text, then scrolls to it.
  function addFilesSection() {
    if (!mde || !mde.view) return;
    const view = mde.view;
    const doc = view.state.doc;
    const markdown = doc.toString();
    if (hasFilesHeading(markdown)) return;
    const tail = markdown.trim() ? (markdown.endsWith('\n\n') ? '' : markdown.endsWith('\n') ? '\n' : '\n\n') : '';
    const heading = '# ' + ProjectSections.get('files-and-models').heading;
    const insert = tail + heading + '\n\n';
    view.dispatch({
      changes: { from: doc.length, insert },
      selection: { anchor: doc.length + insert.length },
      scrollIntoView: true,
      userEvent: 'input.files-section',
    });
    view.focus();
    showToast('Added a Files & Models section at the end. Move the heading wherever you want your files to show.');
  }

  let filesPlacementTimer = null;
  function scheduleFilesPlacement() {
    clearTimeout(filesPlacementTimer);
    filesPlacementTimer = setTimeout(updateFilesPlacement, 600);
  }

  function updateFilesPlacement() {
    const note = document.getElementById('files-placement');
    const placed = !!(mde && hasFilesHeading(getEditorValue()));
    if (mde) placeFilesPanel();
    const missing = projectFiles.length > 0 && !placed;
    if (note) {
      // In the text, the panel's place says it all.
      note.hidden = !missing;
      note.classList.toggle('is-missing', missing);
      note.innerHTML = missing
        ? '<i class="fas fa-info-circle" aria-hidden="true"></i> <span>Your write-up has no Files &amp; Models section, so these go at the end of the page.</span> ' +
          '<button type="button" class="btn btn-sm btn-outline-secondary" data-action="add-files-section">Add the section</button>'
        : '';
    }
    setEditorHint('files-section', missing ? {
      title: 'Your files have no section yet',
      detail: 'Add a Files & Models (or 3D printed parts) heading where you want your files and 3D models to show. Until then they go at the end of the page.',
      actions: [{ label: 'Add the section', run: addFilesSection }],
    } : null);
  }
  document.addEventListener('click', e => {
    if (e.target.closest('[data-action="add-files-section"]')) addFilesSection();
  });

  function fileThumbUrl(f) {
    return API + '/api/projects/' + currentProject.id + '/files/' + f.id + '/thumbnail?v=' + f.thumbnail_version;
  }

  // Models uploaded before thumbnails existed (or whose render failed)
  // get one now, one at a time in the background, so the gallery fills in
  // without the admin backfill. Each is tried once a page load.
  const thumbnailTried = new Set();
  let thumbnailsRunning = false;
  async function renderMissingThumbnails() {
    if (thumbnailsRunning || !window.ModelThumbnails || !currentProject) return;
    thumbnailsRunning = true;
    try {
      for (;;) {
        const f = projectFiles.find(x => x.file_type === 'model' && !x.thumbnail_version
          && !thumbnailTried.has(x.id) && ModelThumbnails.canRender(x.filename));
        if (!f) break;
        thumbnailTried.add(f.id);
        try {
          const resp = await apiFetch(fileDownloadUrl(f) + '?preview=1', { credentials: 'include' });
          if (!resp.ok) continue;
          const url = API + '/api/projects/' + currentProject.id + '/files/' + f.id + '/thumbnail';
          const saved = await ModelThumbnails.upload(apiFetch, url, await resp.arrayBuffer());
          if (saved && saved.thumbnail_version) {
            f.thumbnail_version = saved.thumbnail_version;
            renderFiles();
          }
        } catch (e) {
          console.warn('No thumbnail for ' + f.filename, e);
        }
      }
    } finally {
      thumbnailsRunning = false;
    }
  }

  // A file's editable text: one line, "Add a description…" when empty.
  // A model's print settings show as a second line only once they are
  // set; otherwise they are offered as an optional box while editing.
  const FILE_FIELDS = {
    description: { add: 'Add a description…', edit: 'Describe this file…' },
    print_settings: { add: 'Add print settings…', edit: 'Print settings (optional): layer height, infill, supports…', label: 'Print settings: ' },
  };

  function fileFieldsFor(f) {
    return f.file_type === 'model' ? ['description', 'print_settings'] : ['description'];
  }

  function renderFileFields(f) {
    const lines = fileFieldsFor(f).map(field => {
      const value = f[field];
      const hasText = value != null && String(value).length > 0;
      if (hasText) {
        const meta = FILE_FIELDS[field];
        return `<span class="kr-file-desc${field === 'description' ? '' : ' small'}" data-field="${field}" tabindex="0" role="button"
          title="Click to edit">${meta.label ? `<span class="text-muted">${meta.label}</span>` : ''}${escapeHtmlAttr(value)}</span>`;
      }
      if (field !== 'description') return '';
      return `<span class="kr-file-desc text-muted fst-italic" data-field="${field}" tabindex="0"
        role="button" title="Click to add" data-empty="1">${FILE_FIELDS[field].add}</span>`;
    }).filter(Boolean);
    return `<div class="kr-file-fields" data-file-id="${f.id}">${lines.join('')}</div>`;
  }

  // A model's print details as quiet inputs (Qty, Colour, Filament), in
  // the table's cells and under the filmstrip. Each saves on change.
  function printInput(f, field) {
    const id = f.id;
    if (field === 'print_qty') {
      return `<input type="number" class="kr-print-input" data-field="print_qty" data-file-id="${id}" min="1" max="999" step="1"
        value="${f.print_qty || ''}" placeholder="1" aria-label="How many to print">`;
    }
    if (field === 'print_colour') {
      const hex = ProjectModels.colourHex(f.print_colour);
      return `<span class="kr-colour-field">
        <span class="kr-colour-pick${hex ? '' : ' is-empty'}" ${hex ? `style="background:${hex}"` : ''} title="Pick a colour">
          <input type="color" data-colour-pick="${id}" value="${hex || '#3d8b5a'}" aria-label="Pick a colour">
        </span>
        <input type="text" class="kr-print-input" data-field="print_colour" data-file-id="${id}" maxlength="40"
          value="${escapeHtmlAttr(f.print_colour || '')}" placeholder="Any" aria-label="Colour, e.g. white or #ff8800">
      </span>`;
    }
    return `<input type="text" class="kr-print-input" data-field="filament" data-file-id="${id}" maxlength="60" list="filament-types"
      value="${escapeHtmlAttr(f.filament || '')}" placeholder="Any" aria-label="Filament type, e.g. PLA">`;
  }

  // The value a print input holds, as the API takes it (null clears).
  function printValue(input) {
    const v = input.value.trim();
    if (input.dataset.field === 'print_qty') {
      const n = parseInt(v, 10);
      return n >= 1 ? Math.min(n, 999) : null;
    }
    if (input.dataset.field === 'print_colour') return v.replace(/[^#A-Za-z0-9 -]/g, '').slice(0, 40) || null;
    return v.slice(0, 60) || null;
  }

  async function savePrintInput(input) {
    const file = projectFiles.find(f => f.id === Number(input.dataset.fileId));
    if (!file) return;
    const field = input.dataset.field;
    const value = printValue(input);
    if ((file[field] || null) === value) return;
    file[field] = value;
    try {
      await saveFileFields(file.id, { [field]: value });
    } catch (_) {
      loadFiles();
      return;
    }
    // A new colour redraws the pictures in it.
    if (field === 'print_colour') renderFilesWhenIdle();
  }

  // Re-render once the focus has left the print inputs (renderFiles waits
  // while one is focused, so typing isn't interrupted).
  function renderFilesWhenIdle() {
    setTimeout(() => {
      const section = filesPart('editor-files-section');
      if (section) section.dataset.renderPending = '1';
      renderFiles();
    }, 0);
  }

  function setupPrintInputs() {
    const section = filesPart('editor-files-section');
    if (!section || section.dataset.printBound === '1') return;
    section.dataset.printBound = '1';
    section.addEventListener('change', e => {
      const input = e.target.closest('.kr-print-input');
      if (input) { savePrintInput(input); return; }
      const pick = e.target.closest('[data-colour-pick]');
      if (pick) {
        const text = section.querySelector(`.kr-print-input[data-field="print_colour"][data-file-id="${pick.dataset.colourPick}"]`);
        if (text) savePrintInput(text);
      }
    });
    // The picker fills in the hex as it moves; the swatch follows the text.
    section.addEventListener('input', e => {
      const pick = e.target.closest('[data-colour-pick]');
      const box = e.target.closest('.kr-colour-field');
      if (!box) return;
      const text = box.querySelector('.kr-print-input');
      if (pick) text.value = pick.value;
      const hex = ProjectModels.colourHex(text.value);
      const dot = box.querySelector('.kr-colour-pick');
      dot.classList.toggle('is-empty', !hex);
      dot.style.background = hex || '';
    });
    section.addEventListener('keydown', e => {
      const input = e.target.closest('.kr-print-input');
      if (input && e.key === 'Enter') { e.preventDefault(); input.blur(); }
    });
    section.addEventListener('focusout', e => {
      if (!section.dataset.renderPending) return;
      const next = e.relatedTarget;
      if (next && next.closest && next.closest('.kr-print-inputs, .kr-print-cell')) return;
      setTimeout(() => { if (section.dataset.renderPending) renderFiles(); }, 0);
    });
    // Filmstrip / Table: the author's choice is the page's first view.
    const bar = filesPart('editor-models-viewbar');
    if (bar) bar.addEventListener('click', async e => {
      const b = e.target.closest('[data-models-view]');
      if (!b || !currentProject) return;
      const view = b.dataset.modelsView;
      if (currentProject.files_view === view) return;
      const before = currentProject.files_view;
      currentProject.files_view = view;
      renderFiles();
      try {
        const resp = await apiFetch(API + '/api/projects/' + currentProject.id, {
          method: 'PUT', credentials: 'include',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ files_view: view, expected_updated_at: currentProject.updated_at }),
        });
        if (resp.status === 409) { markStale(); throw new Error('stale'); }
        if (!resp.ok) throw new Error(await resp.text());
        // Keep the newer updated_at, or the next autosave would look stale.
        const saved = await resp.json();
        currentProject.updated_at = saved.updated_at;
        currentProject.has_unpublished_changes = saved.has_unpublished_changes;
        updateVersionBar();
      } catch (err) {
        console.error('Could not save the Files & Models view', err);
        currentProject.files_view = before;
        renderFiles();
      }
    });
  }
  setupPrintInputs();

  // Track in-flight PUTs per file so a fast typer doesn't fire overlapping
  // requests — serialise per file by chaining onto the previous promise.
  const _fileDescSavePending = {};

  async function saveFileFields(fileId, patch) {
    if (!currentProject) return null;
    const prev = _fileDescSavePending[fileId] || Promise.resolve();
    const next = prev.catch(() => {}).then(async () => {
      const resp = await apiFetch(
        API + '/api/projects/' + currentProject.id + '/files/' + fileId,
        {
          method: 'PUT',
          credentials: 'include',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(patch),
        }
      );
      if (!resp.ok) throw new Error('save failed: ' + resp.status);
      return resp.json();
    });
    _fileDescSavePending[fileId] = next;
    return next;
  }

  // Inline editing, wired by delegation on the section so it survives
  // re-renders of the gallery and the table.
  function setupFileDescriptionEditing() {
    const section = filesPart('editor-files-section');
    if (!section || section.dataset.descBound === '1') return;
    section.dataset.descBound = '1';

    section.addEventListener('click', e => {
      const span = e.target.closest('.kr-file-desc');
      if (span) beginFileFieldsEdit(span);
    });
    section.addEventListener('keydown', e => {
      const span = e.target.closest('.kr-file-desc');
      if (!span) return;
      // Enter / Space activates the editor for keyboard users.
      if (e.key === 'Enter' || e.key === ' ') {
        e.preventDefault();
        beginFileFieldsEdit(span);
      }
    });
    const download = document.getElementById('download-files-btn');
    if (download) download.addEventListener('click', () => {
      if (currentProject) ProjectDownload.zip(currentProject, download, { contentMd: getEditorValue() });
    });
  }

  function beginFileFieldsEdit(span) {
    const box = span.closest('.kr-file-fields');
    if (!box || box.classList.contains('is-editing')) return;
    const fileId = parseInt(box.dataset.fileId, 10);
    const file = projectFiles.find(f => f.id === fileId);
    if (!file) return;
    const fields = fileFieldsFor(file);
    const original = {};
    fields.forEach(field => { original[field] = file[field] || ''; });
    box.classList.add('is-editing');
    box.innerHTML = '';
    const inputs = {};
    fields.forEach(field => {
      const input = document.createElement('input');
      input.type = 'text';
      input.className = 'form-control form-control-sm kr-file-desc-input' + (field === 'description' ? '' : ' mt-1');
      input.value = original[field];
      input.maxLength = 2000;
      input.placeholder = FILE_FIELDS[field].edit;
      input.setAttribute('aria-label', field === 'description' ? 'Description' : 'Print settings (optional)');
      box.appendChild(input);
      inputs[field] = input;
    });
    const first = inputs[span.dataset.field] || inputs.description;
    first.focus();
    first.select();

    let finished = false;
    const finish = async (commit) => {
      if (finished) return;
      finished = true;
      const patch = {};
      if (commit) fields.forEach(field => {
        if (inputs[field].value !== original[field]) patch[field] = inputs[field].value;
      });
      Object.assign(file, patch);
      box.classList.remove('is-editing');
      box.outerHTML = renderFileFields(file);
      const section = filesPart('editor-files-section');
      if (section && section.dataset.renderPending) renderFiles();
      if (!Object.keys(patch).length) return;
      try {
        await saveFileFields(fileId, patch);
      } catch (_) {
        loadFiles();
      }
    };

    box.addEventListener('keydown', e => {
      if (e.key === 'Enter') { e.preventDefault(); finish(true); }
      else if (e.key === 'Escape') { e.preventDefault(); finish(false); }
    });
    // Saved when the focus leaves both boxes, not when it moves between them.
    box.addEventListener('focusout', e => {
      if (!box.contains(e.relatedTarget)) finish(true);
    });
  }

  // Bind the delegated handler once at module init — the section exists
  // from page load even before any files have been uploaded.
  setupFileDescriptionEditing();

  window.deleteFile = async function(fileId) {
    await apiFetch(API + '/api/projects/' + currentProject.id + '/files/' + fileId, {
      method: 'DELETE', credentials: 'include',
    });
    loadFiles();
  };

  // --- Pictures ---
  // Uploaded pictures are the project's image library: the image picker
  // shows them (and can delete them), and the page's `::: gallery` block
  // shows the ones chosen, in its order. The old Images section under the
  // document is retired. The cover is the first gallery picture, else the
  // first picture in the text, else the first upload.
  let projectImages = [];

  async function loadImages() {
    if (!currentProject) return;
    try { projectImages = await fetchProjectImages(); } catch (e) { return; }
    graphicHistories = null;
    updateGalleryAddBar();
    if (window._recomputeCompleteness) window._recomputeCompleteness();
  }

  function escHtml(t) {
    return String(t == null ? '' : t)
      .replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
  }

  const GALLERY_OPEN = /^[ \t]{0,3}:::[ \t]*gallery\b.*$/i;
  const GALLERY_CLOSE = /^[ \t]{0,3}:::[ \t]*$/;
  const PICTURE = /!\[(?:\\.|[^\]\\])*\]\(\s*<?([^\s)>]+)>?/;

  // The first closed `::: gallery` block: { open, close } line numbers from 0.
  function firstGallery(lines) {
    let fence = null;
    for (let i = 0; i < lines.length; i++) {
      const marker = /^[ \t]{0,3}(`{3,}|~{3,})/.exec(lines[i]);
      if (fence) { if (marker && marker[1][0] === fence[0]) fence = null; continue; }
      if (marker) { fence = marker[1]; continue; }
      if (!GALLERY_OPEN.test(lines[i])) continue;
      for (let j = i + 1; j < lines.length; j++) {
        if (GALLERY_CLOSE.test(lines[j])) return { open: i, close: j };
        if (GALLERY_OPEN.test(lines[j])) break;
      }
    }
    return null;
  }

  // The cover: the first gallery picture, else the first picture in the
  // text, else the first upload; null when there's none.
  function coverUrl(markdown) {
    const lines = String(markdown || '').split('\n');
    const gallery = firstGallery(lines);
    const inGallery = gallery && firstPicture(lines.slice(gallery.open + 1, gallery.close).join('\n'));
    if (inGallery) return inGallery;
    const anywhere = firstPicture(markdown || '');
    if (anywhere) return anywhere;
    const first = pictureImages(projectImages)[0];
    return first && currentProject ? imageViewUrl(first) : null;
  }

  // The first picture's URL in this text that isn't an animated model's video.
  function firstPicture(text) {
    const re = new RegExp(PICTURE.source, 'g');
    let m;
    while ((m = re.exec(text))) if (!/#animated-video\b/i.test(m[1])) return m[1];
    return null;
  }

  // Uploads the text doesn't show: pictures from the old Images section, or
  // ones added since and taken out again.
  function unplacedImages(markdown) {
    return projectImages.filter(img => !markdown.includes('/images/' + img.id + '/view'));
  }

  // Adds pictures ({ url, name, caption }) to the end of the page's first
  // gallery, or a new Gallery section at the end when it has none.
  function addPicturesToGallery(pictures) {
    if (!pictures.length || !mde || !mde.view) return;
    const view = mde.view;
    const doc = view.state.doc;
    const lines = doc.toString().split('\n');
    const gallery = firstGallery(lines);
    const block = ProjectSlashCommands.galleryMarkdown('filmstrip', pictures);
    const pictureLines = block.split('\n').slice(1, -1).join('\n');
    if (gallery) {
      const close = doc.line(gallery.close + 1);
      view.dispatch({ changes: { from: close.from, insert: pictureLines + '\n' }, userEvent: 'input.gallery' });
      return;
    }
    const markdown = doc.toString();
    const heading = ProjectSections.get('gallery').heading;
    const hasHeading = markdown.split('\n').some(line => {
      const m = /^#{1,6}\s+(.*?)\s*#*\s*$/.exec(line);
      const section = m && ProjectSections.match(m[1]);
      return section && section.id === 'gallery';
    });
    const tail = markdown.trim() ? (markdown.endsWith('\n\n') ? '' : markdown.endsWith('\n') ? '\n' : '\n\n') : '';
    const insert = tail + (hasHeading ? '' : '# ' + heading + '\n\n') + block + '\n';
    view.dispatch({ changes: { from: doc.length, insert: insert }, userEvent: 'input.gallery' });
  }

  // The notice over the document when uploads aren't on the page, with a
  // button that puts them in the gallery. "Not now" hides it until another
  // picture is left out.
  function galleryAddDismissKey() {
    return 'projects.' + (currentProject ? currentProject.id : 'new') + '.gallery-add-dismissed';
  }
  function updateGalleryAddBar() {
    const bar = document.getElementById('gallery-add-bar');
    if (!bar || !mde || !mde.view) return;
    const unplaced = unplacedImages(mde.view.state.doc.toString());
    let dismissed = [];
    try { dismissed = JSON.parse(localStorage.getItem(galleryAddDismissKey()) || '[]'); } catch (e) {}
    if (!unplaced.length || unplaced.every(img => dismissed.includes(img.id))) { bar.hidden = true; return; }
    const n = unplaced.length;
    bar.innerHTML =
      '<i class="fas fa-images" aria-hidden="true"></i>' +
      '<span>' + n + ' uploaded ' + (n === 1 ? 'picture isn\u2019t' : 'pictures aren\u2019t') +
      ' on your page. The Images section is now the gallery in your text.</span>' +
      '<button type="button" class="btn btn-sm btn-outline-secondary" data-action="show-unplaced">Show ' + (n === 1 ? 'it' : 'them') + '</button>' +
      '<button type="button" class="btn btn-sm btn-success" data-action="add-to-gallery">Add ' + (n === 1 ? 'it' : 'them') + ' to the gallery</button>' +
      '<button type="button" class="btn btn-sm btn-link" data-action="dismiss">Not now</button>';
    bar.hidden = false;
  }
  (function wireGalleryAddBar() {
    const bar = document.getElementById('gallery-add-bar');
    if (!bar) return;
    bar.addEventListener('click', e => {
      const action = e.target.closest('[data-action]');
      if (!action || !mde || !mde.view) return;
      const unplaced = unplacedImages(mde.view.state.doc.toString());
      if (action.dataset.action === 'show-unplaced') { openUnplacedDialog(); return; }
      if (action.dataset.action === 'add-to-gallery') {
        addPicturesToGallery(unplaced.map(img => ({ url: imageViewUrl(img), name: img.filename, caption: img.caption || '' })));
      } else if (action.dataset.action === 'dismiss') {
        try { localStorage.setItem(galleryAddDismissKey(), JSON.stringify(unplaced.map(img => img.id))); } catch (e) {}
      }
      updateGalleryAddBar();
    });
  })();

  // "Show them": a dialog of the uploads that aren't on the page, each with
  // its thumbnail, an Add to gallery button and a Delete button.
  function galleryPicture(img) {
    return { url: imageViewUrl(img), name: img.filename, caption: img.caption || '' };
  }
  function unplacedDialog() {
    let dialog = document.getElementById('unplaced-pictures-dialog');
    if (dialog) return dialog;
    dialog = document.createElement('dialog');
    dialog.id = 'unplaced-pictures-dialog';
    dialog.className = 'unplaced-pictures-dialog';
    dialog.setAttribute('aria-labelledby', 'unplaced-pictures-title');
    document.body.appendChild(dialog);
    dialog.addEventListener('click', async e => {
      if (e.target === dialog) { dialog.close(); return; } // the backdrop
      const action = e.target.closest('[data-action]');
      if (!action || !mde || !mde.view) return;
      const unplaced = unplacedImages(mde.view.state.doc.toString());
      const img = unplaced.find(i => String(i.id) === action.dataset.id);
      switch (action.dataset.action) {
        case 'close':
          dialog.close();
          return;
        case 'add-all':
          addPicturesToGallery(unplaced.map(galleryPicture));
          dialog.close();
          break;
        case 'add':
          if (img) addPicturesToGallery([galleryPicture(img)]);
          break;
        case 'tidy-graphics': {
          const n = unplaced.filter(isGraphicUpload).length;
          if (!n || !confirm('Remove ' + n + ' old graphic ' + (n === 1 ? 'picture' : 'pictures') + ' your text doesn\u2019t show?\n\n' +
            'Any that a published version shows are kept for it (out of your gallery); the rest are deleted for good.')) return;
          action.disabled = true;
          try {
            const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/images/tidy-graphics', {
              method: 'POST', credentials: 'include',
              headers: { 'Content-Type': 'application/json' },
              body: JSON.stringify({ text: mde.view.state.doc.toString() }),
            });
            if (!resp.ok) throw new Error('Couldn\u2019t tidy them (HTTP ' + resp.status + ')');
            const done = await resp.json();
            const gone = new Set([...(done.deleted_ids || []), ...(done.kept_ids || [])]);
            projectImages = projectImages.filter(i => !gone.has(i.id));
            loadImages();
          } catch (err) {
            action.disabled = false;
            alert(err.message || 'Couldn\u2019t tidy them');
            return;
          }
          break;
        }
        case 'delete':
          if (!img || !confirm('Delete \u201c' + (img.filename || 'this picture') + '\u201d? This can\u2019t be undone.')) return;
          action.disabled = true;
          try {
            await deleteLibraryImage({ url: imageViewUrl(img) });
            projectImages = projectImages.filter(i => i.id !== img.id);
          } catch (err) {
            action.disabled = false;
            alert(err.message || 'Couldn\u2019t delete the picture');
            return;
          }
          break;
      }
      updateGalleryAddBar();
      renderUnplacedDialog();
    });
    return dialog;
  }
  function renderUnplacedDialog() {
    const dialog = document.getElementById('unplaced-pictures-dialog');
    if (!dialog || !dialog.open || !mde || !mde.view) return;
    const unplaced = unplacedImages(mde.view.state.doc.toString());
    if (!unplaced.length) { dialog.close(); return; }
    const n = unplaced.length;
    const graphics = unplaced.filter(isGraphicUpload).length;
    dialog.innerHTML =
      '<header class="unplaced-pictures-head">' +
        '<h2 id="unplaced-pictures-title">' + n + ' ' + (n === 1 ? 'picture isn\u2019t' : 'pictures aren\u2019t') + ' on your page</h2>' +
        '<button type="button" class="btn-close" data-action="close" aria-label="Close"></button>' +
      '</header>' +
      '<p class="unplaced-pictures-intro">You uploaded these, but your text doesn\u2019t show them. Add them to the gallery, or delete the ones you don\u2019t need.</p>' +
      (graphics
        ? '<p class="unplaced-pictures-tidy"><span>' + (graphics === 1 ? 'One is an old graphic' : graphics + ' are old graphics') +
          ', saved each time a graphic changed.</span>' +
          '<button type="button" class="btn btn-sm btn-outline-secondary" data-action="tidy-graphics">Tidy ' + (graphics === 1 ? 'it' : 'them') + ' away</button></p>'
        : '') +
      '<ul class="unplaced-pictures-grid">' + unplaced.map(img =>
        '<li class="unplaced-picture">' +
          '<a class="unplaced-picture-thumb" href="' + escapeHtmlAttr(imageViewUrl(img)) + '" target="_blank" rel="noopener" title="Open full size">' +
            '<img src="' + escapeHtmlAttr(imageViewUrl(img)) + '" alt="' + escapeHtmlAttr(img.caption || img.filename || '') + '" loading="lazy">' +
          '</a>' +
          '<span class="unplaced-picture-name" title="' + escapeHtmlAttr(img.filename || '') + '">' + escHtml(img.filename || 'Picture') + '</span>' +
          '<span class="unplaced-picture-actions">' +
            '<button type="button" class="btn btn-sm btn-outline-success" data-action="add" data-id="' + img.id + '">Add to gallery</button>' +
            '<button type="button" class="btn btn-sm btn-outline-danger" data-action="delete" data-id="' + img.id + '" aria-label="Delete ' + escapeHtmlAttr(img.filename || 'picture') + '" title="Delete"><i class="fas fa-trash-alt" aria-hidden="true"></i></button>' +
          '</span>' +
        '</li>').join('') +
      '</ul>' +
      '<footer class="unplaced-pictures-foot">' +
        '<button type="button" class="btn btn-sm btn-link" data-action="close">Close</button>' +
        '<button type="button" class="btn btn-sm btn-success" data-action="add-all">Add ' + (n === 1 ? 'it' : 'all ' + n) + ' to the gallery</button>' +
      '</footer>';
  }
  // A Layers graphic's picture (graphicFileName in the editor names them *.layers.png).
  function isGraphicUpload(img) {
    return /\.layers\.png$/i.test(img.filename || '');
  }
  function openUnplacedDialog() {
    const dialog = unplacedDialog();
    if (!dialog.open) dialog.showModal();
    renderUnplacedDialog();
  }

  // The image picker's delete button (it asks first).
  async function deleteLibraryImage(image) {
    const m = /\/images\/(\d+)\/view/.exec(image.url || '');
    if (!m || !currentProject) throw new Error('Not one of this project\u2019s pictures');
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/images/' + m[1], {
      method: 'DELETE', credentials: 'include',
    });
    if (!resp.ok) throw new Error('Couldn\u2019t delete the picture');
    loadImages();
  }

  function escapeHtmlAttr(s) {
    return String(s == null ? '' : s)
      .replace(/&/g, '&amp;')
      .replace(/"/g, '&quot;')
      .replace(/'/g, '&#39;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;');
  }

  // A short note that goes by itself.
  // ``action`` adds a link ({ href, label }) or a button ({ onClick, label }).
  // Notifications go to the editor's one corner (kr-corner.js), above
  // the Project Completeness panel, so they never sit on top of it.
  function showToast(message, action) {
    if (window.KrCorner) return window.KrCorner.note({ text: message, action, tone: /^(Couldn|Can.t|That isn)/.test(message) ? 'warn' : 'ok' });
    let toast = document.getElementById('editor-toast');
    if (!toast) {
      toast = document.createElement('div');
      toast.id = 'editor-toast';
      toast.className = 'alert alert-success alert-dismissible position-fixed shadow';
      toast.setAttribute('role', 'status');
      toast.style.cssText = 'top: 80px; right: 20px; z-index: 11000; max-width: 380px;';
      document.body.appendChild(toast);
    }
    toast.textContent = message;
    if (action && action.label) {
      const el = document.createElement(action.href ? 'a' : 'button');
      el.className = 'alert-link ms-2';
      el.textContent = action.label;
      if (action.href) { el.href = action.href; el.target = '_blank'; el.rel = 'noopener'; }
      else {
        el.type = 'button';
        el.style.cssText = 'background:none;border:0;padding:0;text-decoration:underline;';
        el.addEventListener('click', () => { toast.remove(); action.onClick(); });
      }
      toast.appendChild(el);
    }
    const close = document.createElement('button');
    close.type = 'button';
    close.className = 'btn-close';
    close.setAttribute('aria-label', 'Close');
    close.addEventListener('click', () => toast.remove());
    toast.appendChild(close);
    clearTimeout(showToast.timer);
    showToast.timer = setTimeout(() => { if (toast.parentNode) toast.remove(); }, 7000);
  }

  // --- Account-age (14-day) friendly error ---
  function showAccountAgeAlert(payload) {
    // Backend may include a date string (e.g. eligible_at) — if so, show it; otherwise generic.
    const eligibleAt = (payload && (payload.eligible_at || payload.eligibleAt || payload.detail?.eligible_at));
    let dateStr = '';
    if (eligibleAt) {
      try { dateStr = new Date(eligibleAt).toLocaleDateString(); } catch (_) {}
    }
    const msg = dateStr
      ? `You need to have had an account for at least 14 days before editing parts. Try again on ${dateStr}.`
      : `You need to have had an account for at least 14 days before editing parts. Please try again later.`;
    if (window.KrCorner) { window.KrCorner.note({ text: msg, tone: 'warn', timeout: 8000, key: 'parts-age' }); return; }
    let toast = document.getElementById('parts-age-alert');
    if (!toast) {
      toast = document.createElement('div');
      toast.id = 'parts-age-alert';
      toast.className = 'alert alert-warning alert-dismissible position-fixed shadow';
      toast.style.cssText = 'top: 80px; right: 20px; z-index: 11000; max-width: 360px;';
      document.body.appendChild(toast);
    }
    toast.innerHTML = `<i class="fas fa-clock me-1"></i> ${msg}
      <button type="button" class="btn-close" aria-label="Close"></button>`;
    toast.querySelector('.btn-close').addEventListener('click', () => toast.remove());
    setTimeout(() => { if (toast.parentNode) toast.remove(); }, 8000);
  }
  window.showAccountAgeAlert = showAccountAgeAlert;

  // --- Bill of Materials totals ---
  //
  // When the Bill of Materials table has Qty and Price columns, the editor
  // keeps a Total column and a "**Total**" row in the Markdown
  // (BomSync.totalsChanges works out which lines change).
  function applyBomTotals() {
    if (!mde || !mde.view) return;
    const view = mde.view;
    const doc = view.state.doc;
    const changes = BomSync.totalsChanges(doc.toString(), { typingLine: bomTypingLine(view) });
    if (!changes.length) return;
    const specs = [];
    changes.forEach(c => {
      const line = doc.line(c.line + 1);
      if (c.append) specs.push({ from: line.to, insert: '\n' + c.append });
      else if (c.text === null) specs.push({ from: line.from, to: Math.min(line.to + 1, doc.length) });
      else specs.push({ from: line.from, to: line.to, insert: c.text });
    });
    view.dispatch({ changes: specs, userEvent: 'input.bomtotals' });
  }

  // The line (from 0) being typed in: a focused table cell's row, or the
  // caret's line in the Markdown. Its price keeps its typed form until the
  // caret leaves (see the focusout below).
  function bomTypingLine(view) {
    const cell = document.activeElement;
    if (cell && cell.closest && cell.closest('.cm-md-table') && cell.dataset && cell.dataset.row != null) {
      try {
        const table = cell.closest('.cm-md-table');
        const header = view.state.doc.lineAt(view.posAtDOM(table)).number - 1;
        return header + 1 + Number(cell.dataset.row);
      } catch (e) { return -1; }
    }
    if (view.hasFocus) return view.state.doc.lineAt(view.state.selection.main.head).number - 1;
    return -1;
  }

  let bomTotalsTimer = null;
  function scheduleBomTotals() {
    clearTimeout(bomTotalsTimer);
    bomTotalsTimer = setTimeout(applyBomTotals, 800);
  }

  // --- Catalog prices in the Bill of Materials ---
  //
  // When a row of the Bill of Materials gets linked to a catalog part (the
  // /part picker, Link…, Browse the catalog, the wiring panel, New part),
  // its Price comes from the part's shops (BomSync.catalogPrice): a shop in
  // the table's currency, the cheapest first. An empty Price cell is filled
  // in; a price already typed is only replaced when they say so. A shop
  // price in another currency is offered converted (CurrencyConvert, the
  // projects API's free daily rates), with the shop's own price shown and
  // kept in the row's Notes. The totals follow (applyBomTotals).
  //
  // Rows are told apart by the part they link: a part not linked when last
  // looked is a new one. What the project opened with is left alone.
  const partDetails = new Map(); // slug -> Promise<PartDetail | null>
  function partDetail(slug) {
    if (!partDetails.has(slug)) {
      partDetails.set(slug, apiFetch(API + '/api/parts/' + encodeURIComponent(slug), { credentials: 'include' })
        .then(resp => (resp && resp.ok ? resp.json() : null))
        .catch(() => null));
    }
    return partDetails.get(slug);
  }

  async function convertPrice(amount, from, to) {
    if (!window.CurrencyConvert) return null;
    const out = await CurrencyConvert.convert(amount, from, to);
    return out && out.amount != null ? out : null;
  }

  let bomPriceSeen = null; // the parts the table linked when last looked
  const priceOffers = new Map(); // slug -> an offer waiting for their say
  let bomPriceTimer = null;
  function scheduleBomPrices() {
    clearTimeout(bomPriceTimer);
    bomPriceTimer = setTimeout(updateBomPrices, 700);
  }

  function linkedBomSlugs() {
    const table = BomSync.linkedRows(mde.view.state.doc.toString());
    return new Set(table ? table.rows.map(r => r.slug) : []);
  }

  function seedBomPrices() {
    if (mde && mde.view) bomPriceSeen = linkedBomSlugs();
  }

  const samePrice = (a, b) => a && b && a.code === b.code && Math.abs(a.amount - b.amount) < 0.005;

  async function updateBomPrices() {
    if (!mde || !mde.view) return;
    const now = linkedBomSlugs();
    if (!bomPriceSeen) { bomPriceSeen = now; return; }
    const added = [...now].filter(slug => !bomPriceSeen.has(slug));
    bomPriceSeen = now;
    for (const slug of [...priceOffers.keys()]) if (!now.has(slug)) priceOffers.delete(slug);
    const filled = [];
    // One after another, in the table's order: the first price can set
    // the currency of a table that had none.
    const details = await Promise.all(added.map(partDetail));
    // For a table with no currency yet: the reader's own, from their profile.
    const preferred = window.CurrencyConvert ? await CurrencyConvert.getPreferredCurrency().catch(() => null) : null;
    for (let i = 0; i < added.length; i++) {
      const slug = added[i];
      const part = details[i];
      if (!part) continue;
      // The text may have moved on while the part loaded.
      const table = BomSync.linkedRows(mde.view.state.doc.toString());
      const row = table && table.hasPrice && table.rows.find(r => r.slug === slug);
      if (!row) continue;
      const want = table.currency;
      const shop = BomSync.catalogPrice(part.suppliers, [want, preferred]);
      if (!shop) continue;
      const offer = { slug, name: row.name || part.name, shop, want, had: row.price, hadText: row.priceText, target: null, rate: null };
      if (!want || shop.code === want) {
        offer.target = { amount: shop.amount, code: shop.code };
      } else {
        const conv = await convertPrice(shop.amount, shop.code, want);
        if (conv) {
          offer.target = { amount: conv.amount, code: want };
          offer.rate = conv;
        }
      }
      if (row.price && samePrice(row.price, offer.target)) continue;
      if (!row.priceText && offer.target && !offer.rate) {
        if (applyPriceOffer(offer)) filled.push(offer);
        continue;
      }
      priceOffers.set(slug, offer);
    }
    if (filled.length) {
      const one = filled[0];
      const message = filled.length === 1
        ? 'Price filled in from the parts catalog: ' + one.name + ', ' + BomSync.formatPrice(one.target.amount, one.target.code) + (one.shop.shop ? ' at ' + one.shop.shop : '') + '.'
        : 'Prices filled in from the parts catalog for ' + filled.length + ' parts.';
      if (priceOffers.size) priceFilledNote = message;
      else showToast(message);
    }
    drawPriceOffers();
  }

  // Writes the offer's price into its row (and, for a converted price, the
  // shop's own price into the row's Notes). False when the row has gone.
  function applyPriceOffer(offer) {
    if (!offer.target) return false;
    const view = mde.view;
    const priceText = BomSync.formatPrice(offer.target.amount, offer.target.code);
    const note = offer.rate ? 'converted from ' + BomSync.formatPrice(offer.shop.amount, offer.shop.code) : null;
    const edit = BomSync.setRowPrice(view.state.doc.toString(), offer.slug, priceText, note);
    if (!edit) return false;
    const line = view.state.doc.line(edit.line + 1);
    if (line.text !== edit.text) {
      view.dispatch({ changes: { from: line.from, to: line.to, insert: edit.text }, userEvent: 'input.bomprice' });
    }
    scheduleBomTotals();
    return true;
  }

  // The card at the top right listing the catalog prices that need their
  // say, one row each, with the hints panel keeping count once it's closed.
  let priceCardClosed = false;
  let priceFilledNote = null; // what was filled in without asking, while the card is up
  function drawPriceOffers() {
    let card = document.getElementById('bom-price-offers');
    const offers = [...priceOffers.values()];
    if (!offers.length) {
      if (card) card.remove();
      priceCardClosed = false;
      priceFilledNote = null;
      setEditorHint('bom-prices', null);
      return;
    }
    const n = offers.length;
    setEditorHint('bom-prices', {
      title: n === 1 ? 'A catalog price to check' : n + ' catalog prices to check',
      detail: 'Parts you added to the Bill of Materials have prices in the parts catalog.',
      actions: [{ label: 'Show', run: () => { priceCardClosed = false; drawPriceOffers(); } }],
    });
    if (priceCardClosed) { if (card) card.remove(); priceFilledNote = null; return; }
    if (!card) {
      card = document.createElement('div');
      card.id = 'bom-price-offers';
      card.className = 'bom-price-offers';
      card.setAttribute('role', 'dialog');
      card.setAttribute('aria-label', 'Catalog prices');
      document.body.appendChild(card);
    }
    card.textContent = '';
    const head = document.createElement('div');
    head.className = 'bom-price-offers__head';
    const title = document.createElement('span');
    title.innerHTML = '<i class="fas fa-tag" aria-hidden="true"></i> ';
    title.appendChild(document.createTextNode(n === 1 ? 'Catalog price' : n + ' catalog prices'));
    const close = document.createElement('button');
    close.type = 'button';
    close.className = 'btn-close';
    close.setAttribute('aria-label', 'Close');
    close.addEventListener('click', () => { priceCardClosed = true; drawPriceOffers(); });
    head.append(title, close);
    card.appendChild(head);
    if (priceFilledNote) {
      const done = document.createElement('p');
      done.className = 'bom-price-offers__done';
      done.textContent = priceFilledNote;
      card.appendChild(done);
    }
    const button = (label, primary, run) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'btn btn-sm ' + (primary ? 'btn-success' : 'btn-outline-secondary');
      b.textContent = label;
      b.addEventListener('click', run);
      return b;
    };
    const settle = slug => { priceOffers.delete(slug); drawPriceOffers(); };
    offers.forEach(offer => {
      const row = document.createElement('div');
      row.className = 'bom-price-offers__row';
      const text = document.createElement('p');
      const shopPrice = BomSync.formatPrice(offer.shop.amount, offer.shop.code);
      const strong = document.createElement('strong');
      strong.textContent = offer.name;
      text.appendChild(strong);
      let words = ' is ' + shopPrice + (offer.shop.shop ? ' at ' + offer.shop.shop : '') + ' in the parts catalog';
      if (offer.rate) {
        words += ', about ' + BomSync.formatPrice(offer.target.amount, offer.target.code) + ' in your table’s currency';
        if (offer.rate.fetched_at) words += ' (rate of ' + new Date(offer.rate.fetched_at).toLocaleDateString() + ')';
      } else if (!offer.target) {
        words += ', but there’s no exchange rate to ' + offer.want + ' right now, so it can’t be converted';
      }
      words += '.';
      if (offer.hadText) words += ' You have ' + offer.hadText + '.';
      text.appendChild(document.createTextNode(words));
      const actions = document.createElement('div');
      actions.className = 'bom-price-offers__actions';
      if (offer.target) {
        const use = BomSync.formatPrice(offer.target.amount, offer.target.code);
        actions.appendChild(button((offer.rate ? 'Convert to ' : 'Use ') + use, true, () => {
          if (!applyPriceOffer(offer)) showToast('That row isn’t in the Bill of Materials any more.');
          settle(offer.slug);
        }));
        actions.appendChild(button(offer.hadText ? 'Keep ' + offer.hadText : 'Leave it empty', false, () => settle(offer.slug)));
      } else {
        actions.appendChild(button('OK', false, () => settle(offer.slug)));
      }
      row.append(text, actions);
      card.appendChild(row);
    });
    const usable = offers.filter(o => o.target);
    if (usable.length > 1) {
      const all = document.createElement('div');
      all.className = 'bom-price-offers__actions bom-price-offers__all';
      all.appendChild(button('Use all ' + usable.length + ' catalog prices', true, () => {
        usable.forEach(o => { applyPriceOffer(o); priceOffers.delete(o.slug); });
        drawPriceOffers();
      }));
      card.appendChild(all);
    }
  }

  // --- Videos section (issue #171) ---
  //
  // Videos live in the document: `::: videos` blocks of YouTube links
  // (ProjectEmbeds.findVideoBlocks), or an older project's "Videos"
  // section table with the YouTube link in its first column and an
  // optional title. The project's video list (the API, which the project
  // page's player and the cards read) follows them after each save. A
  // project saved before the section existed gets one made from its
  // videos when it's opened, the way code_repo_url became a section.
  const extractYouTubeId = ProjectEmbeds.youTubeId;
  let projectVideos = null; // the API's list as last seen; null until it loads

  // [{ youtube_id, title }] in document order (the Videos table first,
  // then the blocks), each video once.
  function videosFromMarkdown(markdown) {
    const seen = new Set();
    const out = [];
    const add = (id, title) => {
      if (!id || seen.has(id)) return;
      seen.add(id);
      out.push({ youtube_id: id, title: title || null });
    };
    const table = ProjectSections.sectionTable(markdown, 'videos');
    if (table) {
      let videoCol = table.header.findIndex(h => /^(video|videos|url|link|youtube)$/.test(h));
      if (videoCol < 0) videoCol = 0;
      const titleCol = table.header.findIndex(h => /^(title|name|caption|description)$/.test(h));
      table.rows.forEach(row => {
        const cell = row[videoCol] || '';
        const link = cell.match(/\]\(([^)\s]+)/);
        const id = extractYouTubeId(link ? link[1] : cell.replace(/^<|>$/g, ''));
        add(id, titleCol >= 0 ? (row[titleCol] || '').replace(/\\\|/g, '|').trim() : '');
      });
    }
    ProjectEmbeds.findVideoBlocks(markdown).forEach(block => block.videos.forEach(v => add(v.id, v.title)));
    return out;
  }

  function withVideosSection(markdown, videos) {
    const md = markdown || '';
    if (!videos || !videos.length || ProjectSections.present(md).has('videos') || ProjectEmbeds.findVideoBlocks(md).length) return md;
    const block = ProjectEmbeds.videoBlock(videos.map(v => ({ id: v.youtube_id, title: v.title })));
    return md.replace(/\s*$/, '') + (md.trim() ? '\n\n' : '') +
      '# ' + ProjectSections.get('videos').heading + '\n\n' + block + '\n';
  }

  async function fetchVideos() {
    try {
      const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/videos', { credentials: 'include' });
      if (!resp.ok) return null;
      const list = await resp.json();
      return Array.isArray(list) ? list.sort((a, b) => a.sort_order - b.sort_order) : null;
    } catch (_) { return null; }
  }

  // Brings the API's list in line with the table. One run at a time; a
  // save during a run queues one more.
  let videoSync = Promise.resolve();
  function syncVideos(markdown) {
    videoSync = videoSync.then(() => syncVideosNow(markdown)).catch(e => console.error('Video sync failed:', e));
    return videoSync;
  }

  async function syncVideosNow(markdown) {
    // Not before the list has loaded: an empty table then would delete them.
    if (!currentProject || projectVideos === null) return;
    const want = videosFromMarkdown(markdown);
    const have = projectVideos;
    const call = (path, method, body) => apiFetch(API + '/api/projects/' + currentProject.id + '/videos' + path, {
      method, credentials: 'include',
      headers: body ? { 'Content-Type': 'application/json' } : undefined,
      body: body ? JSON.stringify(body) : undefined,
    });
    const wanted = new Set(want.map(v => v.youtube_id));
    let changed = false;
    for (const v of have) {
      if (!wanted.has(v.youtube_id)) { await call('/' + v.id, 'DELETE'); changed = true; }
    }
    for (let i = 0; i < want.length; i++) {
      const w = want[i];
      let row = have.find(v => v.youtube_id === w.youtube_id);
      if (!row) {
        const resp = await call('', 'POST', { url_or_id: w.youtube_id, title: w.title });
        if (!resp.ok) continue;
        row = await resp.json();
        changed = true;
      }
      if ((row.title || null) !== w.title || row.sort_order !== i) {
        await call('/' + row.id, 'PUT', { title: w.title || '', sort_order: i });
        changed = true;
      }
    }
    if (changed) projectVideos = (await fetchVideos()) || projectVideos;
  }

  // The Build Journal was retired from the editor (it belongs in the
  // page content now). Existing entries stay stored and the API is
  // unchanged; the editor just no longer reads or writes them.

  // --- Auto-save on input ---
  [titleInput, descInput, difficultySelect, timeInput].forEach(el => {
    if (el) {
      el.addEventListener('input', scheduleAutoSave);
      el.addEventListener('change', scheduleAutoSave);
    }
  });

  // --- Global drop zone (issue #117) ---
  // Smart routing (issue #261): images -> the gallery, README.md -> editor
  // content, 3D printable models -> Files & Models with a rendered
  // thumbnail, everything else -> Files. A dropped folder is walked.
  const ALLOWED_FILE_EXTS = new Set([
    'py', 'cpp', 'h', 'ino', 'md', 'txt', 'pdf',
    'stl', 'obj', 'gcode', '3mf', 'step', 'stp', 'dxf', 'dwg', 'svg',
    'json', 'xml', 'yaml', 'yml', 'csv', 'toml',
    'zip', 'tar', 'gz', '7z', 'rar',
    'scad', 'kicad_pcb', 'kicad_sch', 'brd', 'sch',
    'f3d', 'fcstd',
  ]);
  const IMAGE_EXTS = new Set(['png', 'jpg', 'jpeg', 'gif', 'webp', 'svg', 'heic', 'heif']);
  const HEIC_EXTS = new Set(['heic', 'heif']);
  // What the server files each upload as (storage.file_category).
  const MODEL_EXTS = new Set(['stl', '3mf', 'obj', 'step', 'stp', 'gcode']);

  function getExt(name) {
    const i = (name || '').lastIndexOf('.');
    return i === -1 ? '' : name.substring(i + 1).toLowerCase();
  }

  function isImageFile(file) {
    if (file.type && file.type.startsWith('image/')) return true;
    return IMAGE_EXTS.has(getExt(file.name));
  }

  // Each file found inside a dropped folder, by how deep it sat: only a
  // README at the top of the folder is the project's write-up.
  const dropDepth = new WeakMap();

  function isReadmeFile(file) {
    const n = (file.name || '').toLowerCase();
    return (n === 'readme.md' || n === 'index.md') && (dropDepth.get(file) || 0) <= 1;
  }

  function isModelFile(file) {
    return MODEL_EXTS.has(getExt(file.name));
  }

  // Folder entries the browser offers with a drop. Read them during the
  // drop event: the DataTransfer is emptied once the handler returns.
  function droppedEntries(dataTransfer) {
    const items = Array.from((dataTransfer && dataTransfer.items) || []);
    return items
      .filter(item => item.kind === 'file')
      .map(item => (item.webkitGetAsEntry ? item.webkitGetAsEntry() : null));
  }

  // Not worth filing: hidden files, macOS zip debris and OS thumbnails.
  function isJunkEntry(name) {
    return name.startsWith('.') || name === '__MACOSX' || name === 'Thumbs.db' || name === 'desktop.ini';
  }

  const MAX_FOLDER_FILES = 200;

  // Every file under the dropped entries, depth-first. A directory reader
  // hands back entries in batches until it returns an empty one.
  async function walkEntries(entries) {
    const out = [];
    async function visit(entry, depth) {
      if (!entry || isJunkEntry(entry.name) || out.length >= MAX_FOLDER_FILES) return;
      if (entry.isFile) {
        const file = await new Promise((resolve, reject) => entry.file(resolve, reject));
        dropDepth.set(file, depth);
        out.push(file);
        return;
      }
      if (!entry.isDirectory) return;
      const reader = entry.createReader();
      for (;;) {
        const batch = await new Promise((resolve, reject) => reader.readEntries(resolve, reject));
        if (!batch.length) break;
        for (const child of batch) await visit(child, depth + 1);
      }
    }
    for (const entry of entries) await visit(entry, 0);
    return out;
  }

  // HEIC photos (iPhone) become JPEGs before they go to the gallery, which
  // browsers can't show HEIC in. The converter loads on first use.
  const HEIC2ANY_URL = 'https://cdn.jsdelivr.net/npm/heic2any@0.0.4/dist/heic2any.min.js';
  let heicLoading = null;
  async function heicToJpeg(file) {
    if (!window.heic2any) {
      heicLoading = heicLoading || new Promise((resolve, reject) => {
        const script = document.createElement('script');
        script.src = HEIC2ANY_URL;
        script.onload = resolve;
        script.onerror = () => { heicLoading = null; reject(new Error('could not load the HEIC converter')); };
        document.head.appendChild(script);
      });
      await heicLoading;
    }
    const out = await window.heic2any({ blob: file, toType: 'image/jpeg', quality: 0.9 });
    const blob = Array.isArray(out) ? out[0] : out;
    return new File([blob], file.name.replace(/\.(heic|heif)$/i, '.jpg'), { type: 'image/jpeg' });
  }

  function isAcceptedFile(file) {
    if (isImageFile(file)) return true;
    const ext = getExt(file.name);
    if (ALLOWED_FILE_EXTS.has(ext)) return true;
    // LICENSE without extension
    const bare = (file.name || '').toLowerCase();
    if (bare === 'license' || bare === 'licence') return true;
    return false;
  }

  // Drop progress toast
  const dropProgressEl = document.getElementById('drop-progress');
  const dropProgressBody = dropProgressEl && dropProgressEl.querySelector('.drop-progress__body');
  const dropProgressTitle = dropProgressEl && dropProgressEl.querySelector('.drop-progress__title');
  const dropProgressClose = document.getElementById('drop-progress-close');
  if (dropProgressClose) dropProgressClose.addEventListener('click', () => dropProgressEl.classList.add('d-none'));

  function showProgress() {
    if (!dropProgressEl) return;
    dropProgressBody.innerHTML = '';
    dropProgressTitle.innerHTML = '<i class="fas fa-spinner fa-spin me-1"></i> Processing files...';
    dropProgressEl.classList.remove('d-none');
  }
  function addProgressLine(name, status) {
    if (!dropProgressBody) return null;
    const row = document.createElement('div');
    row.className = 'drop-progress__row';
    row.innerHTML = '<span class="drop-progress__name"></span><span class="drop-progress__status"></span>';
    row.querySelector('.drop-progress__name').textContent = name;
    row.querySelector('.drop-progress__status').innerHTML = status || '<i class="fas fa-spinner fa-spin"></i>';
    dropProgressBody.appendChild(row);
    return row;
  }
  function updateProgressLine(row, html) {
    if (!row) return;
    row.querySelector('.drop-progress__status').innerHTML = html;
  }
  function finishProgress(summary, opts) {
    if (!dropProgressEl) return;
    dropProgressTitle.innerHTML = '<i class="fas fa-check-circle text-success me-1"></i> ' + summary;
    // A question in it stays until answered or closed.
    if (!(opts && opts.stay)) setTimeout(() => { dropProgressEl.classList.add('d-none'); }, 4000);
  }

  // Upload a file and, for a model the browser can draw, its thumbnail
  // (issue #262). A thumbnail that fails leaves the model filed without
  // one; the admin backfill can render it later.
  async function uploadProjectFile(file) {
    const saved = await uploadSingleFile(file);
    if (saved.file_type === 'model' && window.ModelThumbnails && ModelThumbnails.canRender(file.name)) {
      try {
        const url = API + '/api/projects/' + currentProject.id + '/files/' + saved.id + '/thumbnail';
        return await ModelThumbnails.upload(apiFetch, url, await file.arrayBuffer());
      } catch (e) {
        console.warn('No thumbnail for ' + file.name, e);
      }
    }
    return saved;
  }

  // Upload a single file via the files API and return the response JSON.
  async function uploadSingleFile(file, fields) {
    const form = new FormData();
    form.append('file', file);
    for (const [k, v] of Object.entries(fields || {})) form.append(k, String(v));
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/files', {
      method: 'POST', credentials: 'include', body: form,
    });
    if (!resp.ok) {
      let detail = 'upload failed';
      try { const j = await resp.json(); detail = j.detail || detail; } catch (e) {}
      throw new Error(detail);
    }
    return resp.json();
  }

  // Upload a single image via the images API.
  async function uploadSingleImage(file, replaces) {
    const form = new FormData();
    form.append('file', file);
    if (replaces) form.append('replaces', String(replaces));
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/images', {
      method: 'POST', credentials: 'include', body: form,
    });
    if (!resp.ok) {
      let detail = 'upload failed';
      try { const j = await resp.json(); detail = j.detail || detail; } catch (e) {}
      throw new Error(detail);
    }
    return resp.json();
  }

  async function readFileAsText(file) {
    return new Promise((resolve, reject) => {
      const r = new FileReader();
      r.onload = () => resolve(r.result);
      r.onerror = () => reject(r.error);
      r.readAsText(file);
    });
  }

  async function handleReadmeDrop(file, row) {
    const text = await readFileAsText(file);
    const current = getEditorValue() || '';
    if (current.trim().length > 50) {
      if (!confirm('Replace existing editor content with ' + file.name + '? Current content is ' + current.length + ' characters.')) {
        updateProgressLine(row, '<span class="text-muted">skipped</span>');
        return false;
      }
    }
    setEditorValue(text);
    updateProgressLine(row, '<span class="text-success"><i class="fas fa-check"></i> loaded into editor</span>');
    return true;
  }

  async function processDroppedFiles(fileList) {
    const files = Array.from(fileList || []);
    if (files.length === 0) return;

    // Ensure project exists before uploading.
    if (!currentProject) {
      await saveProject();
      if (!currentProject) {
        alert('Please add a title and save before dropping files.');
        return;
      }
    }

    showProgress();

    // Filter unsupported files up-front with a warning row.
    const accepted = [];
    for (const f of files) {
      if (!isAcceptedFile(f)) {
        const r = addProgressLine(f.name, '<span class="text-warning"><i class="fas fa-exclamation-triangle"></i> unsupported type</span>');
        continue;
      }
      accepted.push(f);
    }

    let imageCount = 0;
    let modelCount = 0;
    let fileCount = 0;
    let readmeCount = 0;
    let errorCount = 0;
    let needsImageReload = false;
    const uploadedImages = [];
    let needsFileReload = false;
    const skippedCount = files.length - accepted.length;

    for (const file of accepted) {
      const row = addProgressLine(file.name, '<i class="fas fa-spinner fa-spin"></i>');
      try {
        if (isReadmeFile(file)) {
          const ok = await handleReadmeDrop(file, row);
          if (ok) readmeCount++;
        } else if (isImageFile(file)) {
          const image = HEIC_EXTS.has(getExt(file.name)) ? await heicToJpeg(file) : file;
          const img = await uploadSingleImage(image);
          uploadedImages.push({ url: imageViewUrl(img), name: img.filename || file.name, caption: img.caption || '' });
          updateProgressLine(row, '<span class="text-success"><i class="fas fa-check"></i> added to gallery</span>');
          imageCount++;
          needsImageReload = true;
        } else if (isModelFile(file)) {
          await uploadProjectFile(file);
          updateProgressLine(row, '<span class="text-success"><i class="fas fa-cube"></i> added to Files &amp; Models</span>');
          modelCount++;
          needsFileReload = true;
        } else {
          // Licences included: Related Links is retired, so a licence is just a file.
          await uploadSingleFile(file);
          updateProgressLine(row, '<span class="text-success"><i class="fas fa-check"></i> added to Files</span>');
          fileCount++;
          needsFileReload = true;
        }
      } catch (e) {
        updateProgressLine(row, '<span class="text-danger"><i class="fas fa-times"></i> ' + (e.message || 'failed') + '</span>');
        errorCount++;
      }
    }

    // Into the page's gallery, so they show (a new Gallery section if it has none).
    addPicturesToGallery(uploadedImages);
    if (needsImageReload) loadImages();
    if (needsFileReload) loadFiles();

    scheduleAutoSave();

    // "12 images, 3 models, 4 files added"
    const plural = (n, word) => n + ' ' + word + (n === 1 ? '' : 's');
    const parts = [];
    if (imageCount) parts.push(plural(imageCount, 'image'));
    if (modelCount) parts.push(plural(modelCount, 'model'));
    if (fileCount) parts.push(plural(fileCount, 'file'));
    let summary = parts.length ? parts.join(', ') + ' added' : '';
    if (readmeCount) summary += (summary ? ', ' : '') + 'README loaded';
    if (!summary) summary = 'Nothing added';
    if (errorCount) summary += ' (' + errorCount + ' failed)';
    if (skippedCount) summary += ' (' + skippedCount + ' unsupported)';
    // Files with nowhere to go in the write-up: say so, and offer the section.
    const askForSection = (modelCount || fileCount) && mde && !hasFilesHeading(getEditorValue());
    if (askForSection) {
      const row = document.createElement('div');
      row.className = 'drop-progress__ask';
      row.innerHTML = '<span>Add a Files &amp; Models section to choose where these show on the page. Without one they go at the end.</span>' +
        '<button type="button" class="btn btn-sm btn-success" data-action="add-files-section">Add the section</button>';
      row.querySelector('button').addEventListener('click', () => dropProgressEl.classList.add('d-none'));
      if (dropProgressBody) dropProgressBody.appendChild(row);
    }
    finishProgress(summary, { stay: !!askForSection });
  }

  // Set up global drag overlay using a counter pattern.
  (function setupGlobalDropzone() {
    const overlay = document.getElementById('global-dropzone');
    if (!overlay) return;
    let dragDepth = 0;

    function hasFiles(e) {
      if (!e.dataTransfer) return false;
      const types = e.dataTransfer.types;
      if (!types) return false;
      for (let i = 0; i < types.length; i++) {
        if (types[i] === 'Files' || types[i] === 'application/x-moz-file') return true;
      }
      return false;
    }

    document.addEventListener('dragenter', (e) => {
      if (!hasFiles(e)) return;
      dragDepth++;
      overlay.classList.remove('d-none');
      overlay.classList.add('is-active');
    });

    // Only images, as far as the browser lets on before the drop.
    function onlyImages(e) {
      const items = Array.from((e.dataTransfer && e.dataTransfer.items) || []);
      return items.length > 0 && items.every(item => item.kind === 'file' && (!item.type || item.type.startsWith('image/')));
    }

    document.addEventListener('dragover', (e) => {
      if (!hasFiles(e)) return;
      e.preventDefault();
      if (e.dataTransfer) e.dataTransfer.dropEffect = 'copy';
      // Over the text, images are the editor's: it shows where they'll land,
      // so the overlay steps aside.
      const overText = mde && mde.view && mde.view.dom.contains(e.target) && onlyImages(e);
      overlay.classList.toggle('d-none', !!overText);
    });

    document.addEventListener('dragleave', (e) => {
      if (!hasFiles(e)) return;
      dragDepth = Math.max(0, dragDepth - 1);
      if (dragDepth === 0) {
        overlay.classList.add('d-none');
        overlay.classList.remove('is-active');
      }
    });

    document.addEventListener('drop', (e) => {
      if (!hasFiles(e)) return;
      // Whether the editor took the drop, before this handler takes it too.
      const editorTook = e.defaultPrevented;
      e.preventDefault();
      dragDepth = 0;
      overlay.classList.add('d-none');
      overlay.classList.remove('is-active');
      // The entire editor page is one drop target, and
      // processDroppedFiles() routes by type: images → gallery,
      // README/index.md → markdown editor, models → Files & Models,
      // anything else in ALLOWED_FILE_EXTS → Files.
      // The one exception: images dropped on the text belong to the editor
      // bundle, which places them where they land and files them in the
      // gallery through the uploadImage hook.
      const files = Array.from((e.dataTransfer && e.dataTransfer.files) || []);
      const entries = droppedEntries(e.dataTransfer);
      const onText = mde && mde.element && mde.element.contains(e.target);
      const tookImage = (f) => onText && editorTook && f.type && f.type.startsWith('image/');
      // A folder (issue #261): walk it, leaving out any loose images the
      // editor already took.
      if (entries.some(entry => entry && entry.isDirectory)) {
        const rest = entries.filter((entry, i) => entry && !(files[i] && tookImage(files[i])));
        walkEntries(rest).then(found => {
          if (found.length >= MAX_FOLDER_FILES) {
            alert('Only the first ' + MAX_FOLDER_FILES + ' files in that folder will be added.');
          }
          processDroppedFiles(found);
        }).catch(err => alert('Could not read that folder: ' + (err.message || err)));
        return;
      }
      // The editor took the images (it prevents the default when it does);
      // anything dropped with them still gets routed here.
      if (onText && editorTook) {
        const rest = files.filter(f => !tookImage(f));
        if (rest.length) processDroppedFiles(rest);
        return;
      }
      if (onText && files.length && files.every(isImageFile)) return;
      if (files.length) processDroppedFiles(files);
    });

    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && !overlay.classList.contains('d-none')) {
        dragDepth = 0;
        overlay.classList.add('d-none');
        overlay.classList.remove('is-active');
      }
    });
  })();

  // --- Completeness meter (issue #137) ---
  // Reads in-memory editor state only. No API calls. Updates on a
  // requestAnimationFrame cadence — completely separate from the 3s autosave.
  const COMPLETENESS_ITEMS = [
    { key: 'title',  points: 10, label: 'Add a title',                         target: 'project-title',
      check: () => titleInput && titleInput.value.trim().length >= 3 },
    { key: 'desc',   points: 10, label: 'Write a short description',           target: 'project-description',
      check: () => descInput && descInput.value.trim().length >= 10 },
    // The cover is the gallery's first picture (or the text's, or the first upload).
    { key: 'cover',  points: 15, label: 'Add a cover picture (the first in your gallery)', target: 'content-editor',
      check: () => !!coverUrl(getEditorValue()) },
    // Read from the document on every change, so deleting the section
    // (or emptying it) takes the points away again.
    // Any text under the heading counts, so one step from /assembly does.
    { key: 'body',   points: 20, label: 'Add Assembly instructions with at least one step (type /)',
      target: 'content-editor',
      check: () => /\w/.test(ProjectSections.sectionText(getEditorValue(), 'assembly-instructions') || '') },
    { key: 'diff',   points: 5,  label: 'Set a difficulty level',              target: 'project-difficulty',
      check: () => difficultySelect && difficultySelect.value !== '' },
    { key: 'time',   points: 5,  label: 'Estimate build time',                 target: 'project-time',
      check: () => !!(timeInput && timeInput.value) && Number(timeInput.value) > 0 },
    { key: 'tags',   points: 5,  label: 'Add at least one tag',                target: 'tag-input',
      check: () => tagsContainer && tagsContainer.querySelectorAll('.tag-badge').length > 0 },
    // The Bill of Materials is a table in the document now: a part row
    // under the Bill of Materials heading counts, as /part reads it.
    { key: 'bom',    points: 10, label: 'Add a part to the Bill of Materials', target: 'content-editor',
      check: () => ProjectSlashCommands.bomTableParts(getEditorValue()).length > 0 },
    { key: 'repo',   points: 10, label: 'Add a Code repository section (type /)', target: 'content-editor',
      check: () => !!repoUrlFromMarkdown(getEditorValue()) },
    // Issue #171: a YouTube video counts toward "extra content" too —
    // it's just as much a doc artefact as a file.
    { key: 'extra',  points: 10, label: 'Add a file or video',                 target: 'editor-files-section',
      check: () => projectFiles.length > 0
                || videosFromMarkdown(getEditorValue()).length > 0 },
  ];

  let completenessFrame = null;
  let completenessPct = 0;
  let wasComplete = false;
  // Set by initCompletenessOverlay: collapses the panel without saving that.
  let collapseCompleteness = null;
  // Closed with the panel's ×: listed in the editor's hints instead,
  // which is how it comes back. Remembered per browser.
  const COMPLETENESS_CLOSED_KEY = 'projectEditor.completenessClosed';
  let completenessClosed = false;
  try { completenessClosed = localStorage.getItem(COMPLETENESS_CLOSED_KEY) === '1'; } catch (e) {}
  function recomputeCompleteness() {
    if (completenessFrame) cancelAnimationFrame(completenessFrame);
    completenessFrame = requestAnimationFrame(() => {
      completenessFrame = null;
      _doRecomputeCompleteness();
    });
  }

  function _bandClass(pct) {
    if (pct >= 90) return 'completeness-bar-gold';
    if (pct >= 70) return 'completeness-bar-green';
    if (pct >= 40) return 'completeness-bar-amber';
    return 'completeness-bar-red';
  }

  function _doRecomputeCompleteness() {
    const scoreEl = document.getElementById('completeness-score');
    const pointsEl = document.getElementById('completeness-points');
    const barEl = document.getElementById('completeness-bar');
    const nextEl = document.getElementById('completeness-next');
    const nextLink = document.getElementById('completeness-next-link');
    const listEl = document.getElementById('completeness-checklist');
    const celebrateEl = document.getElementById('completeness-celebration');
    const completeBadge = document.getElementById('completeness-complete-badge');
    if (!scoreEl || !barEl || !listEl) return;

    let earned = 0;
    const results = COMPLETENESS_ITEMS.map(item => {
      let met = false;
      try { met = !!item.check(); } catch (e) { met = false; }
      if (met) earned += item.points;
      return { item, met };
    });
    const pct = Math.round(earned);

    scoreEl.textContent = pct + '%';
    const miniEl = document.getElementById('completeness-mini');
    if (miniEl) miniEl.textContent = pct + '%';
    if (pointsEl) pointsEl.textContent = earned + ' / 100';
    barEl.style.width = pct + '%';
    barEl.setAttribute('aria-valuenow', String(pct));
    barEl.className = 'progress-bar ' + _bandClass(pct);
    completenessPct = pct;
    if (completenessClosed) setCompletenessHint();

    // At 100% the header gets a "Complete" pill in place of the score, and
    // the panel collapses to just its header when it gets there. Expanding
    // it still shows the checklist, all ticked, under the celebration.
    const complete = pct >= 100;
    if (miniEl) miniEl.classList.toggle('d-none', complete);
    if (completeBadge) completeBadge.classList.toggle('d-none', !complete);
    if (celebrateEl) celebrateEl.classList.toggle('d-none', !complete);
    if (complete && !wasComplete && typeof collapseCompleteness === 'function') collapseCompleteness();
    wasComplete = complete;
    listEl.classList.remove('d-none');

    // Resolve target. Items can declare ``target`` as a string OR as
    // a function — the function form lets an item swap its target
    // based on live state (e.g. content_mode = builder vs markdown).
    function resolveTarget(item) {
      var t = item.target;
      return (typeof t === 'function') ? t() : t;
    }

    // Next suggestion: highest-point unmet item — still ordered by point
    // value internally (biggest wins surfaced first) but no "+N" suffix
    // shown in the UI, per design feedback that the numbers cluttered.
    const unmet = results.filter(r => !r.met).sort((a, b) => b.item.points - a.item.points);
    if (unmet.length && nextEl && nextLink) {
      nextLink.textContent = unmet[0].item.label;
      nextLink.dataset.target = resolveTarget(unmet[0].item);
      nextEl.classList.remove('d-none');
    } else if (nextEl) {
      nextEl.classList.add('d-none');
    }

    listEl.innerHTML = results.map(({ item, met }) => {
      if (met) {
        return '<li class="completeness-item completeness-item-met text-muted py-1">'
             + '<i class="fas fa-circle-check me-2"></i>'
             + '<span>' + item.label + '</span>'
             + '</li>';
      }
      return '<li class="completeness-item completeness-item-unmet py-1">'
           + '<i class="far fa-circle me-2"></i>'
           + '<a href="#" class="completeness-link text-decoration-none" data-target="' + resolveTarget(item) + '">' + item.label + '</a>'
           + '</li>';
    }).join('');
  }

  function focusCompletenessTarget(id) {
    const el = document.getElementById(id);
    if (!el) return;
    try {
      el.scrollIntoView({ behavior: 'smooth', block: 'center' });
    } catch (e) {
      el.scrollIntoView();
    }
    // Special-case the markdown editor: focus it, not the hidden textarea.
    if (id === 'content-editor' && mde) {
      try {
        mde.element.scrollIntoView({ behavior: 'smooth', block: 'center' });
      } catch (e) {
        mde.element.scrollIntoView();
      }
      setTimeout(() => mde.focus(), 250);
      return;
    }
    setTimeout(() => { try { el.focus(); } catch (_) {} }, 250);
  }

  document.addEventListener('click', (e) => {
    const link = e.target.closest('.completeness-link, #completeness-next-link');
    if (!link) return;
    const target = link.dataset.target;
    if (!target) return;
    e.preventDefault();
    focusCompletenessTarget(target);
  });

  // Fan-in: same set as autosave, but on a separate (fast) cadence.
  [titleInput, descInput, difficultySelect, timeInput].forEach(el => {
    if (el) {
      el.addEventListener('input', recomputeCompleteness);
      el.addEventListener('change', recomputeCompleteness);
    }
  });

  // Markdown editor body changes (it mounts once auth has been checked)
  function _wireEditorForCompleteness() {
    if (mde) {
      mde.on('change', recomputeCompleteness);
      return true;
    }
    return false;
  }
  if (!_wireEditorForCompleteness()) {
    const _wireTimer = setInterval(() => {
      if (_wireEditorForCompleteness()) clearInterval(_wireTimer);
    }, 200);
  }

  // Watch DOM sections we render imperatively (tags badges, gallery,
  // file list, videos). MutationObserver keeps the meter in sync without
  // touching every render function call site.
  function _observe(id) {
    const el = document.getElementById(id);
    if (!el) return;
    new MutationObserver(recomputeCompleteness).observe(el, { childList: true, subtree: true });
  }
  _observe('tags-container');
  _observe('file-list');
  _observe('model-gallery');

  // Expose so loadProject() / init can trigger explicitly.
  window._recomputeCompleteness = recomputeCompleteness;

  // Initialise Bootstrap popover for the info button (if Bootstrap is present).
  (function initCompletenessPopover() {
    const btn = document.getElementById('completeness-info');
    if (!btn || typeof bootstrap === 'undefined' || !bootstrap.Popover) return;
    new bootstrap.Popover(btn);
  })();

  // Collapse / expand the overlay. Remembered per browser; small screens
  // start collapsed so the overlay doesn't cover the document.
  (function initCompletenessOverlay() {
    const card = document.getElementById('completeness-card');
    const toggle = document.getElementById('completeness-toggle');
    const chevron = document.getElementById('completeness-collapse');
    if (!card || !toggle) return;
    const KEY = 'projectEditor.completenessCollapsed';
    let collapsed = window.matchMedia('(max-width: 991.98px)').matches;
    try {
      const saved = localStorage.getItem(KEY);
      if (saved !== null) collapsed = saved === '1';
    } catch (e) {}
    function apply() {
      card.classList.toggle('is-collapsed', collapsed);
      toggle.setAttribute('aria-expanded', String(!collapsed));
      if (chevron) {
        chevron.setAttribute('aria-label', (collapsed ? 'Expand' : 'Collapse') + ' project completeness');
        chevron.innerHTML = '<i class="fas fa-chevron-' + (collapsed ? 'up' : 'down') + '"></i>';
      }
    }
    function flip() {
      collapsed = !collapsed;
      try { localStorage.setItem(KEY, collapsed ? '1' : '0'); } catch (e) {}
      apply();
    }
    toggle.addEventListener('click', flip);
    if (chevron) chevron.addEventListener('click', flip);
    collapseCompleteness = () => { collapsed = true; apply(); };
    apply();
    const closeBtn = document.getElementById('completeness-close');
    if (closeBtn) closeBtn.addEventListener('click', closeCompleteness);
  })();

  function setCompletenessHint() {
    setEditorHint('completeness', completenessClosed ? {
      title: 'Project completeness: ' + completenessPct + '%',
      detail: completenessPct >= 100 ? 'Everything\u2019s filled in.' : 'See what\u2019s left to fill in.',
      actions: [{ label: 'Show project completeness', run: showCompleteness }],
    } : null);
  }

  // The editor's "N hints" button in its status bar, where the panel goes
  // when it's closed and comes back from.
  function hintsButton() {
    const btn = document.querySelector('.mde .writing-lint .writing-toggle');
    if (!btn) return null;
    const r = btn.getBoundingClientRect();
    return (r.width && r.bottom > 0 && r.top < window.innerHeight) ? r : null;
  }

  // Moves and shrinks the panel onto the hints button (or back from it).
  function flyCompleteness(card, toHints) {
    const target = hintsButton();
    const reduce = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    if (!target || reduce || typeof card.animate !== 'function') return Promise.resolve();
    const from = card.getBoundingClientRect();
    const dx = (target.left + target.width / 2) - (from.left + from.width / 2);
    const dy = (target.top + target.height / 2) - (from.top + from.height / 2);
    const scale = Math.max(target.width / from.width, 0.05);
    const away = { transform: 'translate(' + dx + 'px,' + dy + 'px) scale(' + scale + ')', opacity: 0.1 };
    const home = { transform: 'none', opacity: 1 };
    const anim = card.animate(toHints ? [home, away] : [away, home], {
      duration: 420,
      easing: toHints ? 'cubic-bezier(.5,0,.75,0)' : 'cubic-bezier(.25,1,.5,1)',
    });
    return anim.finished.catch(() => {});
  }

  function pulseHintsButton() {
    const btn = document.querySelector('.mde .writing-lint .writing-toggle');
    if (!btn) return;
    btn.classList.remove('completeness-landed');
    void btn.offsetWidth;
    btn.classList.add('completeness-landed');
    setTimeout(() => btn.classList.remove('completeness-landed'), 700);
  }

  async function closeCompleteness() {
    const card = document.getElementById('completeness-card');
    if (!card || completenessClosed) return;
    completenessClosed = true;
    try { localStorage.setItem(COMPLETENESS_CLOSED_KEY, '1'); } catch (e) {}
    card.style.transformOrigin = 'center';
    await flyCompleteness(card, true);
    card.classList.add('d-none');
    setCompletenessHint();
    pulseHintsButton();
  }

  function showCompleteness() {
    const card = document.getElementById('completeness-card');
    if (!card) return;
    completenessClosed = false;
    try { localStorage.removeItem(COMPLETENESS_CLOSED_KEY); } catch (e) {}
    setCompletenessHint();
    card.classList.remove('d-none');
    flyCompleteness(card, false);
  }

  // First paint so the meter shows 0% (new projects) or actual score (after load).
  recomputeCompleteness();

  // --- Init ---
  // The getting started guide's notice, on a new project until it's closed.
  function showGettingStartedTip() {
    const tip = document.getElementById('getting-started-tip');
    if (!tip || projectId) return;
    const KEY = 'projects.gettingStartedTipClosed';
    try { if (localStorage.getItem(KEY)) return; } catch (_) {}
    tip.classList.remove('d-none');
    document.getElementById('getting-started-tip-close').addEventListener('click', () => {
      tip.classList.add('d-none');
      try { localStorage.setItem(KEY, '1'); } catch (_) {}
    });
  }

  // --- BetterCad imports ---
  // BetterCad sends a model and its build steps to a project; they wait on
  // the server until the author brings them in here. Import (or Update,
  // when an earlier send was imported) puts the pictures in the gallery, the
  // models in Files & Models, and a Build steps section in the text,
  // replacing the last import's section and leaving the author's own words.
  let pendingImport = null;

  async function checkBetterCadImport() {
    if (!currentProject) return;
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/imports/pending', { credentials: 'include' }).catch(() => null);
    pendingImport = resp && resp.ok ? await resp.json().catch(() => null) : null;
    showBetterCadImportBar();
  }

  function showBetterCadImportBar(message) {
    const bar = document.getElementById('bettercad-import-bar');
    if (!bar) return;
    const p = pendingImport;
    if (!p) { bar.hidden = true; return; }
    const steps = p.steps === 1 ? '1 build step' : p.steps + ' build steps';
    const files = p.files === 1 ? '1 model file' : p.files + ' model files';
    const what = p.is_update
      ? 'BetterCad has an update to “' + escapeHtmlAttr(p.title) + '”: ' + steps + ' and ' + files + '.'
      : 'A model and build steps from BetterCad are ready: “' + escapeHtmlAttr(p.title) + '”, ' + steps + ' and ' + files + '.';
    bar.innerHTML =
      '<i class="fas fa-cube" aria-hidden="true"></i>' +
      '<span>' + (message ? escapeHtmlAttr(message) : what) + '</span>' +
      (message ? '' :
        '<button type="button" class="btn btn-sm btn-success" data-action="import">' + (p.is_update ? 'Update' : 'Import') + '</button>' +
        '<button type="button" class="btn btn-sm btn-link" data-action="later">Not now</button>' +
        '<button type="button" class="btn btn-sm btn-link" data-action="discard">Discard</button>');
    bar.hidden = false;
  }

  async function applyBetterCadImport() {
    const p = pendingImport;
    if (!p || !currentProject) return;
    showBetterCadImportBar(p.is_update ? 'Updating the build steps…' : 'Importing the build steps…');
    const resp = await apiFetch(API + '/api/projects/' + currentProject.id + '/imports/' + p.id + '/apply', {
      method: 'POST', credentials: 'include',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ content_md: getEditorValue() }),
    }).catch(() => null);
    if (!resp || !resp.ok) {
      const detail = resp ? (await resp.json().catch(() => ({}))).detail : null;
      pendingImport = null;
      showBetterCadImportBar(detail || 'The build steps didn’t import. Try again from BetterCad.');
      return;
    }
    const done = await resp.json();
    if (mde && mde.view) {
      const doc = mde.view.state.doc;
      mde.view.dispatch({ changes: { from: 0, to: doc.length, insert: done.content_md }, userEvent: 'input' });
    } else {
      setEditorValue(done.content_md);
    }
    pendingImport = null;
    showBetterCadImportBar();
    loadFiles();
    loadImages();
    scheduleAutoSave();
  }

  (function wireBetterCadImportBar() {
    const bar = document.getElementById('bettercad-import-bar');
    if (!bar) return;
    bar.addEventListener('click', async e => {
      const action = e.target.closest('[data-action]');
      if (!action || !pendingImport) return;
      if (action.dataset.action === 'import') applyBetterCadImport();
      else if (action.dataset.action === 'later') bar.hidden = true;
      else if (action.dataset.action === 'discard') {
        await apiFetch(API + '/api/projects/' + currentProject.id + '/imports/' + pendingImport.id + '/dismiss', {
          method: 'POST', credentials: 'include',
        }).catch(() => null);
        pendingImport = null;
        bar.hidden = true;
      }
    });
  })();

  async function init() {
    const authed = await checkAuth();
    if (!authed) return;
    // Load first so the editor opens on the saved text, and only offers
    // its local draft back when that differs.
    if (projectId) await loadProject();
    track('editor.open', { new: !projectId });
    updateVersionBar();
    initEditor();
    checkBetterCadImport();
    seedBomPrices();
    scheduleBomTotals();
    loadStoredBom().catch(() => {});
    editorContainer.classList.remove('d-none');
    showGettingStartedTip();
    showRestoredToast();
    openAtPageFromLink();
    restoreFromLink();
    const completenessCard = document.getElementById('completeness-card');
    if (completenessCard && window.KrCorner) window.KrCorner.mount(completenessCard);
    if (completenessCard && !completenessClosed) completenessCard.classList.remove('d-none');
    recomputeCompleteness();
  }

  init();
})();
