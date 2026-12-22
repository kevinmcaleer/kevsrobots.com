---
layout: content
title: Account
description: Manage your kevsrobots.com account
---

# My Account

<style>
.kr-github-row { display: flex; flex-wrap: wrap; align-items: center; gap: 16px; }
.kr-github-row > div { flex: 1 1 260px; min-width: 0; }
.kr-github-mark, .kr-github-avatar { flex: none; width: 52px; height: 52px; border-radius: 50%; }
.kr-github-mark { display: grid; place-items: center; background: #24292f; color: #fff; }
/* the site sizes every <i> at 16px */
.kr-github-mark i { width: auto !important; height: auto; font-size: 28px; line-height: 1; }
</style>

<div class="container mt-4">
  <div class="row">
    <div class="col-md-8">
      <!-- GitHub (assets/js/github-card.js): hidden until Chatter says it's switched on -->
      <div class="card mb-4 d-none" id="github-card">
        <div class="card-body">
          <h2 class="card-title mb-3">GitHub</h2>
          <div id="github-message" class="d-none" role="status"></div>

          <div id="github-off">
            <div class="kr-github-row">
              <span class="kr-github-mark" aria-hidden="true"><i class="fa-brands fa-github"></i></span>
              <div>
                <strong class="d-block">Send code from Snakie without signing in again</strong>
                <span class="text-muted">Connect GitHub once. After that, signing in to kevsrobots is all you need, on any computer.</span>
              </div>
              <a class="btn btn-dark" id="github-connect" href="https://chatter.kevsrobots.com/github/connect?return_to=https%3A%2F%2Fwww.kevsrobots.com%2Faccount">Connect GitHub</a>
            </div>
            <p class="text-muted small mb-0 mt-3">GitHub will ask you to let Snakie change your public projects. We never see your GitHub password. No GitHub account yet? You can make one on the way.</p>
          </div>

          <div id="github-on" class="d-none">
            <div class="kr-github-row">
              <img class="kr-github-avatar" id="github-avatar" alt="" width="52" height="52">
              <div>
                <a class="fw-bold text-reset" id="github-login" target="_blank" rel="noopener"></a>
                <span class="badge bg-success ms-1">Connected</span>
                <span class="text-muted d-block" id="github-history"></span>
              </div>
              <button type="button" class="btn btn-outline-secondary" id="github-disconnect">Disconnect</button>
            </div>
            <p class="mb-1 mt-3">Snakie uses it when you:</p>
            <ul class="mb-3">
              <li>Send code changes to GitHub projects</li>
              <li>Send part fixes to the parts catalogue</li>
              <li>Share courses with your class</li>
            </ul>
            <div class="form-check pt-3 border-top">
              <input class="form-check-input" type="checkbox" id="github-public">
              <label class="form-check-label" for="github-public">Show my GitHub account on my public profile</label>
              <div class="form-text">Off unless you turn it on. It replaces the GitHub link you type in below.</div>
            </div>
          </div>
        </div>
      </div>

      <div class="card mb-4">
        <div class="card-body">
          <h2 class="card-title mb-4">Account Information</h2>

          <div id="error-message" class="alert alert-danger" style="display: none;" role="alert"></div>
          <div id="success-message" class="alert alert-success" style="display: none;" role="alert"></div>

          <div id="account-info">
            <!-- Profile Picture (Chatter-backed, unchanged) -->
            <div class="mb-4">
              <label class="form-label fw-bold">Profile Picture</label>
              <div class="d-flex align-items-center gap-3">
                <div id="profile-picture-preview">
                  <div class="rounded-circle bg-secondary d-inline-flex align-items-center justify-content-center text-white" style="width: 100px; height: 100px; font-size: 2rem;">
                    ?
                  </div>
                </div>
                <div>
                  <button type="button" class="btn btn-sm btn-primary" onclick="document.getElementById('profile-picture-input').click()">
                    <i class="fas fa-upload me-1"></i>Upload Picture
                  </button>
                  <button type="button" class="btn btn-sm btn-danger" id="remove-picture-btn" style="display: none;" onclick="deleteProfilePicture()">
                    <i class="fas fa-trash me-1"></i>Remove
                  </button>
                  <input type="file" id="profile-picture-input" accept="image/*" style="display: none;" onchange="uploadProfilePicture()">
                  <div id="upload-status" class="mt-2"></div>
                  <small class="text-muted d-block mt-1">Max 5MB. Will be resized to 400x400px.</small>
                </div>
              </div>
            </div>

            <div class="mb-3">
              <label class="form-label fw-bold">Username</label>
              <p class="form-control-plaintext" id="account-username">Loading...</p>
              <div class="input-group" style="max-width: 500px;">
                <input type="text" class="form-control form-control-sm" id="profile-link" readonly>
                <button class="btn btn-sm btn-outline-secondary" type="button" onclick="copyProfileLink()">
                  <i class="fas fa-copy me-1"></i>Copy Link
                </button>
              </div>
              <small class="text-muted">Share your public profile with others</small>
            </div>

            <div class="mb-3">
              <label class="form-label fw-bold">Full Name</label>
              <p class="form-control-plaintext" id="fullname-display">Loading...</p>
            </div>

            <div class="mb-3">
              <label for="email" class="form-label fw-bold">Email Address</label>
              <div class="input-group">
                <input type="email" class="form-control" id="email" name="email" readonly>
                <button class="btn btn-outline-secondary" type="button" id="edit-email-btn">Edit</button>
              </div>
            </div>

            <div id="email-edit-section" style="display: none;">
              <div class="mb-3">
                <label for="new-email" class="form-label fw-bold">New Email Address</label>
                <input type="email" class="form-control" id="new-email" name="new-email" required>
              </div>
              <button class="btn btn-primary me-2" id="save-email-btn">Save Email</button>
              <button class="btn btn-secondary" id="cancel-email-btn">Cancel</button>
            </div>

            <!-- Public profile section (projects-api backed) -->
            <hr>
            <h3 class="h5 mb-3"><i class="fas fa-id-card me-2 text-primary"></i>Public Profile</h3>
            <p class="text-muted small">These fields are shown on your <a id="public-profile-link" href="/profile.html">public profile page</a>.</p>

            <!-- Lazy backfill prompt: appears when projects-api side is empty
                 but Chatter has values. Click the button to sync to projects-api. -->
            <div id="backfill-prompt" class="alert alert-info d-none" role="alert">
              <i class="fas fa-info-circle me-2"></i>
              <strong>Sync your existing bio to your public profile?</strong>
              We found a bio/location on your Chatter account but nothing on your public profile yet.
              The form below has been pre-filled — click <em>Save Public Profile</em> to copy it over.
            </div>

            <div class="mb-3">
              <label for="location" class="form-label fw-bold">Location</label>
              <input type="text" class="form-control" id="location" name="location" maxlength="120" placeholder="e.g., Glasgow, UK">
              <small class="text-muted">Your location helps with timezone/localization</small>
            </div>

            <div class="mb-3">
              <label for="bio" class="form-label fw-bold">Bio</label>
              <textarea class="form-control" id="bio" name="bio" rows="3" maxlength="500" placeholder="Tell us about yourself..."></textarea>
              <div class="form-text d-flex justify-content-between">
                <span>Max 500 characters</span>
                <span><span id="bio-count">0</span>/500</span>
              </div>
            </div>

            <div class="mb-3">
              <label for="website_url" class="form-label fw-bold">Website</label>
              <input type="url" class="form-control" id="website_url" name="website_url" maxlength="200" placeholder="https://example.com">
              <small class="text-muted">Must start with <code>http://</code> or <code>https://</code> (max 200 chars).</small>
            </div>

            <fieldset class="mb-3">
              <legend class="h6 fw-bold">Social Links</legend>
              <div class="mb-2">
                <label for="social_github" class="form-label small mb-1"><i class="fa-brands fa-github me-1"></i> GitHub</label>
                <input id="social_github" type="url" class="form-control" maxlength="200" placeholder="https://github.com/your-handle">
              </div>
              <div class="mb-2">
                <label for="social_twitter" class="form-label small mb-1"><i class="fa-brands fa-x-twitter me-1"></i> Twitter / X</label>
                <input id="social_twitter" type="url" class="form-control" maxlength="200" placeholder="https://x.com/your-handle">
              </div>
              <div class="mb-2">
                <label for="social_youtube" class="form-label small mb-1"><i class="fa-brands fa-youtube me-1"></i> YouTube</label>
                <input id="social_youtube" type="url" class="form-control" maxlength="200" placeholder="https://youtube.com/@your-channel">
              </div>
              <div class="mb-2">
                <label for="social_mastodon" class="form-label small mb-1"><i class="fa-brands fa-mastodon me-1"></i> Mastodon</label>
                <input id="social_mastodon" type="url" class="form-control" maxlength="200" placeholder="https://mastodon.social/@your-handle">
              </div>
            </fieldset>

            <!-- Issue #150: Display currency. ``Auto-detect from browser``
                 saves null on the server, which the parts/projects pages
                 treat as "show native". The supported list matches the
                 SUPPORTED_CURRENCIES allow-list in projects-api/fx.py. -->
            <div class="mb-3">
              <label for="preferred_currency" class="form-label fw-bold">Display currency</label>
              <select class="form-select" id="preferred_currency" name="preferred_currency">
                <option value="">Auto-detect from browser</option>
                <option value="GBP">GBP — British Pound (&pound;)</option>
                <option value="USD">USD — US Dollar ($)</option>
                <option value="EUR">EUR — Euro (&euro;)</option>
                <option value="JPY">JPY — Japanese Yen (&yen;)</option>
                <option value="AUD">AUD — Australian Dollar (A$)</option>
                <option value="CAD">CAD — Canadian Dollar (C$)</option>
              </select>
              <small class="text-muted">Used to show converted prices on parts and projects. Source prices remain in the original currency.</small>
            </div>

            <!-- Featured badges picker. Hidden if the badges endpoint returns
                 nothing — gracefully degrades when #106 is not yet live. -->
            <fieldset class="mb-3 d-none" id="featured-badges-fieldset">
              <legend class="h6 fw-bold">Featured Badges</legend>
              <p class="form-text">Pick up to 3 badges to showcase on your public profile.</p>
              <div id="featured-badges-options" class="d-flex flex-wrap gap-2"></div>
            </fieldset>

            <!-- Pinned projects: up to 3 shown large at the top of the profile. -->
            <fieldset class="mb-3 d-none" id="pinned-projects-fieldset">
              <legend class="h6 fw-bold">Pinned Projects</legend>
              <p class="form-text">Pick up to 3 of your projects to show first on your public profile. With none picked, your three most liked show there.</p>
              <div id="pinned-projects-options" class="d-flex flex-column gap-1"></div>
            </fieldset>

            <div class="form-check mb-3">
              <input class="form-check-input" type="checkbox" id="likes_public">
              <label class="form-check-label" for="likes_public">Show the projects I like on my profile</label>
              <div class="form-text">Adds a Liked tab to your public profile. Off unless you turn it on.</div>
            </div>

            <button class="btn btn-primary mb-3" id="save-profile-btn">
              <i class="fas fa-save me-2"></i>Save Public Profile
            </button>

            <hr>

            <div class="mb-3">
              <label class="form-label fw-bold">Account Status</label>
              <p class="form-control-plaintext">
                <span class="badge bg-success" id="status-badge">Active</span>
              </p>
            </div>

            <div class="mb-3">
              <label class="form-label fw-bold">Member Since</label>
              <p class="form-control-plaintext" id="created-display">Loading...</p>
            </div>

            <div class="mb-3">
              <label class="form-label fw-bold">Last Login</label>
              <p class="form-control-plaintext" id="last-login-display">Loading...</p>
            </div>
          </div>
        </div>
      </div>

      <!-- Change Password Section -->
      <div class="card mb-4">
        <div class="card-body">
          <h3 class="card-title mb-4">Change Password</h3>

          <form id="password-form">
            <div class="mb-3">
              <label for="current-password" class="form-label fw-bold">Current Password</label>
              <input type="password" class="form-control" id="current-password" name="current-password" required>
            </div>

            <div class="mb-3">
              <label for="new-password" class="form-label fw-bold">New Password</label>
              <input type="password" class="form-control" id="new-password" name="new-password" required minlength="8">
              <div class="form-text">Minimum 8 characters</div>
            </div>

            <div class="mb-3">
              <label for="confirm-new-password" class="form-label fw-bold">Confirm New Password</label>
              <input type="password" class="form-control" id="confirm-new-password" name="confirm-new-password" required minlength="8">
            </div>

            <button type="submit" class="btn btn-primary">
              <span id="password-spinner" class="spinner-border spinner-border-sm me-2" style="display: none;" role="status" aria-hidden="true"></span>
              Change Password
            </button>
          </form>
        </div>
      </div>

      <!-- Delete Account Section -->
      <div class="card mb-4 border-danger">
        <div class="card-body">
          <h3 class="card-title text-danger mb-4">Delete Account</h3>
          <p class="text-muted">Once you delete your account, there is no going back. Please be certain.</p>
          <button class="btn btn-danger" id="delete-account-btn">Delete My Account</button>
        </div>
      </div>
    </div>

    <div class="col-md-4">
      <!-- Admin Panel Link (only shown for admins) -->
      <div class="card mb-4" id="admin-card" style="display: none;">
        <div class="card-body">
          <h3 class="card-title">Admin Panel</h3>
          <p class="text-muted">Manage users and system settings</p>
          <a href="/admin" class="btn btn-warning w-100">
            <i class="fa-solid fa-user-shield me-2"></i>Admin Panel
          </a>
        </div>
      </div>

      <!-- Activity Summary -->
      <div class="card mb-4">
        <div class="card-body">
          <h3 class="card-title mb-4">Activity Summary</h3>
          <div id="activity-summary">
            <p class="mb-2"><strong>Comments:</strong> <span id="comments-count">0</span></p>
            <p class="mb-0"><strong>Likes:</strong> <span id="likes-count">0</span></p>
          </div>
        </div>
      </div>

      <!-- Content & Acceptance (terms-gate) -->
      <div class="card mb-4" id="terms-card">
        <div class="card-body">
          <h3 class="card-title mb-3"><i class="fas fa-file-signature me-2 text-primary"></i>Content &amp; Acceptance</h3>
          <p class="text-muted small">
            Uploading projects, images, BOMs, comments, parts edits, or other
            content to the Projects Hub requires accepting our content terms.
          </p>
          <p class="mb-1"><strong>Status:</strong> <span id="terms-status-text" class="text-muted">Loading…</span></p>
          <p class="mb-1"><strong>Accepted version:</strong> <span id="terms-accepted-version" class="font-monospace text-muted">—</span></p>
          <p class="mb-3"><strong>Current version:</strong> <span id="terms-current-version" class="font-monospace text-muted">—</span></p>
          <a href="/projects-hub-terms/" class="btn btn-outline-secondary btn-sm me-1" target="_blank" rel="noopener">
            <i class="fas fa-external-link-alt me-1"></i>View full terms
          </a>
          <button type="button" class="btn btn-primary btn-sm" id="terms-accept-btn" style="display:none;">
            <i class="fas fa-check me-1"></i>Accept terms
          </button>
        </div>
      </div>
    </div>
  </div>
</div>

<script src="/assets/js/chatter-api.js?v={{ site.time | date: '%s' }}"></script>
<script src="/assets/js/project-auth.js?v={{ site.time | date: '%s' }}"></script>
<script src="/assets/js/github-card.js?v={{ site.time | date: '%s' }}"></script>
<script src="/assets/js/terms-gate.js?v={{ site.time | date: '%s' }}"></script>
<script>
  let currentUser = null;
  // Cached projects-api profile (the source of truth for public profile fields).
  let projectsProfile = null;
  // Badge picker state — slugs the user has selected (max 3).
  let pickedSlugs = [];
  let pinnedIds = [];

  const PROJECTS_API = 'https://projects.kevsrobots.com';

  // Check if user is authenticated
  if (!ChatterAPI.isAuthenticated()) {
    window.location.href = '/login?return_to=/account';
  }

  // Bio character counter
  const bioInput = document.getElementById('bio');
  const bioCount = document.getElementById('bio-count');
  function updateBioCount() {
    bioCount.textContent = String((bioInput.value || '').length);
  }
  bioInput.addEventListener('input', updateBioCount);

  // Load user data
  async function loadUserData() {
    try {
      currentUser = await ChatterAPI.getCurrentUser();

      // Display user info
      document.getElementById('account-username').textContent = currentUser.username;
      document.getElementById('profile-link').value = `https://www.kevsrobots.com/@${encodeURIComponent(currentUser.username)}`;
      document.getElementById('public-profile-link').href = `/profile.html?u=${encodeURIComponent(currentUser.username)}`;
      document.getElementById('fullname-display').textContent = `${currentUser.firstname} ${currentUser.lastname}`;
      document.getElementById('email').value = currentUser.email;
      document.getElementById('status-badge').textContent = currentUser.status.charAt(0).toUpperCase() + currentUser.status.slice(1);

      // Format dates
      const createdDate = new Date(currentUser.created_at);
      document.getElementById('created-display').textContent = createdDate.toLocaleDateString('en-US', {
        year: 'numeric', month: 'long', day: 'numeric'
      });

      if (currentUser.last_login) {
        const lastLoginDate = new Date(currentUser.last_login);
        document.getElementById('last-login-display').textContent = lastLoginDate.toLocaleString('en-US', {
          year: 'numeric', month: 'long', day: 'numeric', hour: '2-digit', minute: '2-digit'
        });
      } else {
        document.getElementById('last-login-display').textContent = 'Never';
      }

      // Show admin panel link if user is admin
      if (currentUser.type === 1) {
        document.getElementById('admin-card').style.display = 'block';
      }

      // Load profile picture
      updateProfilePictureDisplay(currentUser.profile_picture);

      // Load projects-api public profile (bio/location/website/socials/badges).
      // This is the source of truth — Chatter values are only used as a
      // lazy-backfill fallback if projects-api is empty.
      await loadPublicProfile();

      // Load activity data
      loadActivity();
    } catch (error) {
      // Check if it's an authentication error (expired or invalid token)
      if (error.status === 401) {
        // Redirect to login with return URL
        window.location.href = `/login?return_to=${encodeURIComponent(window.location.pathname)}`;
        return;
      }
      ChatterAPI.displayError('error-message', 'Failed to load account information');
      console.error('Error loading user data:', error);
    }
  }

  // Fetch the public profile from projects-api and populate the public-profile
  // form fields. Implements the lazy-backfill prompt: if both bio and location
  // on the projects-api side are empty AND Chatter has a non-empty value for
  // either, pre-fill the form with the Chatter value and show the sync banner.
  // The banner short-circuits as soon as either side has content for both
  // fields — no banner is shown if projects-api already has any data.
  async function loadPublicProfile() {
    if (!currentUser || !currentUser.username) return;
    try {
      const r = await fetch(
        `${PROJECTS_API}/api/users/${encodeURIComponent(currentUser.username)}/profile`
      );
      projectsProfile = r.ok ? await r.json() : null;
    } catch (_) {
      projectsProfile = null;
    }

    const apiBio = (projectsProfile && projectsProfile.bio) || '';
    const apiLoc = (projectsProfile && projectsProfile.location) || '';
    const chatterBio = currentUser.bio || '';
    const chatterLoc = currentUser.location || '';

    // Decide what to populate the editable fields with.
    let useBio = apiBio;
    let useLoc = apiLoc;
    let needsBackfill = false;

    if (!apiBio && chatterBio) {
      useBio = chatterBio;
      needsBackfill = true;
    }
    if (!apiLoc && chatterLoc) {
      useLoc = chatterLoc;
      needsBackfill = true;
    }

    document.getElementById('bio').value = useBio;
    document.getElementById('location').value = useLoc;
    updateBioCount();

    document.getElementById('website_url').value =
      (projectsProfile && projectsProfile.website_url) || '';
    const social = (projectsProfile && projectsProfile.social_links) || {};
    document.getElementById('social_github').value = social.github || '';
    document.getElementById('social_twitter').value = social.twitter || '';
    document.getElementById('social_youtube').value = social.youtube || '';
    document.getElementById('social_mastodon').value = social.mastodon || '';

    // Issue #150: preferred display currency. Empty string = "auto-detect".
    const ccyEl = document.getElementById('preferred_currency');
    if (ccyEl) {
      ccyEl.value = (projectsProfile && projectsProfile.preferred_currency) || '';
    }

    if (needsBackfill) {
      document.getElementById('backfill-prompt').classList.remove('d-none');
    }

    loadBadgePicker(currentUser.username, projectsProfile);
    loadPinnedPicker(currentUser.username, projectsProfile);
    loadLikesPrivacy();
  }

  // --- Pinned projects picker ---------------------------------------------
  // Lists the caller's public projects (drafts can't be pinned) as
  // checkboxes, in pinned order first. Hidden when they have none.

  function loadPinnedPicker(username, profile) {
    pinnedIds = ((profile && profile.pinned_project_ids) || []).slice(0, 3);
    fetch(`${PROJECTS_API}/api/projects?author=${encodeURIComponent(username)}&limit=100`)
      .then(function (r) { return r.ok ? r.json() : []; })
      .then(function (projects) {
        projects = (projects || []).filter(function (p) { return p.status !== 'draft'; });
        if (!projects.length) return;
        const fieldset = document.getElementById('pinned-projects-fieldset');
        const wrap = document.getElementById('pinned-projects-options');
        fieldset.classList.remove('d-none');
        wrap.replaceChildren();
        projects.forEach(function (p) {
          const label = document.createElement('label');
          label.className = 'form-check';
          const box = document.createElement('input');
          box.type = 'checkbox';
          box.className = 'form-check-input pin-pick';
          box.value = String(p.id);
          box.checked = pinnedIds.indexOf(p.id) !== -1;
          const text = document.createElement('span');
          text.className = 'form-check-label';
          text.textContent = p.title;
          label.append(box, text);
          wrap.append(label);
        });
        wrap.addEventListener('change', function (e) {
          if (!e.target.classList.contains('pin-pick')) return;
          const id = parseInt(e.target.value, 10);
          if (e.target.checked) {
            if (pinnedIds.length >= 3) {
              e.target.checked = false;
              ChatterAPI.displayError('error-message', 'You can pin 3 projects. Untick one first.');
              return;
            }
            pinnedIds.push(id);
          } else {
            pinnedIds = pinnedIds.filter(function (x) { return x !== id; });
          }
        });
      })
      .catch(function () {});
  }

  // --- "Show the projects I like" (stored in Chatter) ----------------------

  function loadLikesPrivacy() {
    fetch('https://chatter.kevsrobots.com/interact/me/privacy', { credentials: 'include' })
      .then(function (r) { return r.ok ? r.json() : null; })
      .then(function (d) {
        const box = document.getElementById('likes_public');
        if (!d) { box.closest('.form-check').classList.add('d-none'); return; }
        box.checked = !!d.likes_public;
        box.dataset.loaded = '1';
      })
      .catch(function () {
        document.getElementById('likes_public').closest('.form-check').classList.add('d-none');
      });
  }

  function saveLikesPrivacy() {
    const box = document.getElementById('likes_public');
    if (!box.dataset.loaded) return Promise.resolve(true);
    return fetch('https://chatter.kevsrobots.com/interact/me/privacy', {
      method: 'PUT',
      credentials: 'include',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ likes_public: box.checked })
    }).then(function (r) { return r.ok; }).catch(function () { return false; });
  }

  // Load activity data
  async function loadActivity() {
    try {
      const activity = await ChatterAPI.getUserActivity();
      document.getElementById('comments-count').textContent = activity.comments_count || 0;
      document.getElementById('likes-count').textContent = activity.likes_count || 0;
    } catch (error) {
      console.error('Error loading activity:', error);
    }
  }

  // Email editing
  document.getElementById('edit-email-btn').addEventListener('click', () => {
    document.getElementById('email').readOnly = false;
    document.getElementById('edit-email-btn').style.display = 'none';
    document.getElementById('email-edit-section').style.display = 'block';
    document.getElementById('new-email').value = document.getElementById('email').value;
  });

  document.getElementById('cancel-email-btn').addEventListener('click', () => {
    document.getElementById('email').readOnly = true;
    document.getElementById('edit-email-btn').style.display = 'inline-block';
    document.getElementById('email-edit-section').style.display = 'none';
    document.getElementById('email').value = currentUser.email;
    ChatterAPI.hideError('error-message');
    ChatterAPI.hideError('success-message');
  });

  document.getElementById('save-email-btn').addEventListener('click', async () => {
    const newEmail = document.getElementById('new-email').value;

    ChatterAPI.hideError('error-message');
    ChatterAPI.hideError('success-message');

    try {
      await ChatterAPI.updateEmail(newEmail);
      ChatterAPI.displaySuccess('success-message', 'Email updated successfully!');
      document.getElementById('email').value = newEmail;
      document.getElementById('email').readOnly = true;
      document.getElementById('edit-email-btn').style.display = 'inline-block';
      document.getElementById('email-edit-section').style.display = 'none';
      currentUser.email = newEmail;
    } catch (error) {
      if (error.status === 401) {
        window.location.href = `/login?return_to=${encodeURIComponent(window.location.pathname)}`;
        return;
      }
      ChatterAPI.displayError('error-message', error);
    }
  });

  // Change password form
  document.getElementById('password-form').addEventListener('submit', async (e) => {
    e.preventDefault();

    const currentPassword = document.getElementById('current-password').value;
    const newPassword = document.getElementById('new-password').value;
    const confirmPassword = document.getElementById('confirm-new-password').value;

    ChatterAPI.hideError('error-message');
    ChatterAPI.hideError('success-message');

    // Validate passwords match
    if (newPassword !== confirmPassword) {
      ChatterAPI.displayError('error-message', 'New passwords do not match');
      return;
    }

    // Show spinner
    document.getElementById('password-spinner').style.display = 'inline-block';

    try {
      await ChatterAPI.changePassword(currentPassword, newPassword);
      ChatterAPI.displaySuccess('success-message', 'Password changed successfully!');

      // Clear form
      document.getElementById('password-form').reset();
    } catch (error) {
      if (error.status === 401) {
        window.location.href = `/login?return_to=${encodeURIComponent(window.location.pathname)}`;
        return;
      }
      ChatterAPI.displayError('error-message', error);
    } finally {
      document.getElementById('password-spinner').style.display = 'none';
    }
  });

  // Delete account
  document.getElementById('delete-account-btn').addEventListener('click', async () => {
    if (!confirm('Are you absolutely sure you want to delete your account? This action cannot be undone.')) {
      return;
    }

    if (!confirm('This will permanently delete all your data. Are you really sure?')) {
      return;
    }

    try {
      await ChatterAPI.deleteAccount();
      alert('Your account has been deleted.');
      window.location.href = '/';
    } catch (error) {
      if (error.status === 401) {
        window.location.href = `/login?return_to=${encodeURIComponent(window.location.pathname)}`;
        return;
      }
      ChatterAPI.displayError('error-message', error);
    }
  });

  // Copy profile link to clipboard
  function copyProfileLink() {
    const profileLinkInput = document.getElementById('profile-link');
    profileLinkInput.select();
    profileLinkInput.setSelectionRange(0, 99999); // For mobile devices

    try {
      navigator.clipboard.writeText(profileLinkInput.value).then(() => {
        // Visual feedback
        const btn = event.target.closest('button');
        const originalHTML = btn.innerHTML;
        btn.innerHTML = '<i class="fas fa-check me-1"></i>Copied!';
        btn.classList.remove('btn-outline-secondary');
        btn.classList.add('btn-success');

        setTimeout(() => {
          btn.innerHTML = originalHTML;
          btn.classList.remove('btn-success');
          btn.classList.add('btn-outline-secondary');
        }, 2000);
      });
    } catch (err) {
      // Fallback for older browsers
      document.execCommand('copy');
      alert('Profile link copied to clipboard!');
    }
  }

  // Update profile picture display
  function updateProfilePictureDisplay(profilePicture) {
    const preview = document.getElementById('profile-picture-preview');
    const removeBtn = document.getElementById('remove-picture-btn');

    if (profilePicture) {
      preview.innerHTML = `<img src="https://chatter.kevsrobots.com/profile_pictures/${profilePicture}" alt="Profile" class="rounded-circle" style="width: 100px; height: 100px; object-fit: cover;">`;
      removeBtn.style.display = 'inline-block';
    } else {
      const initial = currentUser ? currentUser.username[0].toUpperCase() : '?';
      preview.innerHTML = `<div class="rounded-circle bg-secondary d-inline-flex align-items-center justify-content-center text-white" style="width: 100px; height: 100px; font-size: 2rem;">${initial}</div>`;
      removeBtn.style.display = 'none';
    }
  }

  // Upload profile picture
  async function uploadProfilePicture() {
    const fileInput = document.getElementById('profile-picture-input');
    const statusDiv = document.getElementById('upload-status');
    const file = fileInput.files[0];

    if (!file) return;

    // Validate file size (5MB)
    if (file.size > 5 * 1024 * 1024) {
      statusDiv.innerHTML = '<div class="alert alert-danger alert-sm mt-2">File too large. Max 5MB.</div>';
      return;
    }

    statusDiv.innerHTML = '<div class="text-muted"><i class="fas fa-spinner fa-spin me-2"></i>Uploading...</div>';

    const formData = new FormData();
    formData.append('file', file);

    try {
      const response = await fetch('https://chatter.kevsrobots.com/profile/picture', {
        method: 'POST',
        credentials: 'include',
        body: formData
      });

      const data = await response.json();

      if (response.ok) {
        statusDiv.innerHTML = '<div class="alert alert-success alert-sm mt-2">Picture uploaded successfully!</div>';
        // Update display
        currentUser.profile_picture = data.profile_picture_url.split('/').pop();
        updateProfilePictureDisplay(currentUser.profile_picture);
        setTimeout(() => { statusDiv.innerHTML = ''; }, 3000);
      } else if (response.status === 401) {
        // Authentication error - redirect to login
        window.location.href = `/login?return_to=${encodeURIComponent(window.location.pathname)}`;
        return;
      } else {
        statusDiv.innerHTML = `<div class="alert alert-danger alert-sm mt-2">${data.detail || 'Upload failed'}</div>`;
      }
    } catch (error) {
      console.error('Upload error:', error);
      statusDiv.innerHTML = '<div class="alert alert-danger alert-sm mt-2">Upload failed. Please try again.</div>';
    }
  }

  // Delete profile picture
  async function deleteProfilePicture() {
    if (!confirm('Are you sure you want to remove your profile picture?')) {
      return;
    }

    const statusDiv = document.getElementById('upload-status');
    statusDiv.innerHTML = '<div class="text-muted"><i class="fas fa-spinner fa-spin me-2"></i>Removing...</div>';

    try {
      const response = await fetch('https://chatter.kevsrobots.com/profile/picture', {
        method: 'DELETE',
        credentials: 'include'
      });

      const data = await response.json();

      if (response.ok) {
        statusDiv.innerHTML = '<div class="alert alert-success alert-sm mt-2">Picture removed successfully!</div>';
        currentUser.profile_picture = null;
        updateProfilePictureDisplay(null);
        setTimeout(() => { statusDiv.innerHTML = ''; }, 3000);
      } else if (response.status === 401) {
        // Authentication error - redirect to login
        window.location.href = `/login?return_to=${encodeURIComponent(window.location.pathname)}`;
        return;
      } else {
        statusDiv.innerHTML = `<div class="alert alert-danger alert-sm mt-2">${data.detail || 'Delete failed'}</div>`;
      }
    } catch (error) {
      console.error('Delete error:', error);
      statusDiv.innerHTML = '<div class="alert alert-danger alert-sm mt-2">Delete failed. Please try again.</div>';
    }
  }

  // --- Featured badges picker ---------------------------------------------
  // Defensive: hides itself if the badges endpoint returns nothing (i.e.
  // #106 is not deployed). Mirrors the pattern from the retired profile-edit.js.

  function renderBadgePicker(badges, pinned) {
    const fieldset = document.getElementById('featured-badges-fieldset');
    const wrap = document.getElementById('featured-badges-options');
    if (!badges || badges.length === 0) return;
    fieldset.classList.remove('d-none');
    pickedSlugs = (pinned || []).slice(0, 3);
    wrap.innerHTML = badges.map(function (b) {
      const checked = pickedSlugs.some(function (s) {
        return (s || '').toLowerCase() === (b.key || '').toLowerCase();
      });
      return '<label class="form-check form-check-inline">' +
               '<input class="form-check-input badge-pick" type="checkbox" value="' +
                 (b.key || '') + '"' + (checked ? ' checked' : '') + '>' +
               '<span class="badge bg-' + (b.color || 'primary') + ' p-2 ms-1">' +
                 '<i class="fas ' + (b.icon || 'fa-circle') + ' me-1"></i>' + (b.name || '') +
               '</span>' +
             '</label>';
    }).join('');

    wrap.addEventListener('change', function (e) {
      if (!e.target.classList.contains('badge-pick')) return;
      const slug = e.target.value;
      if (e.target.checked) {
        const checkedNow = wrap.querySelectorAll('.badge-pick:checked');
        if (checkedNow.length > 3) {
          e.target.checked = false;
          alert('You can only pin 3 badges. Uncheck one first.');
          return;
        }
        pickedSlugs.push(slug);
      } else {
        pickedSlugs = pickedSlugs.filter(function (s) {
          return (s || '').toLowerCase() !== (slug || '').toLowerCase();
        });
      }
    });
  }

  function loadBadgePicker(username, profile) {
    if (!username) return;
    fetch(`${PROJECTS_API}/api/users/${encodeURIComponent(username)}/badges`)
      .then(function (r) { return r.ok ? r.json() : null; })
      .then(function (data) {
        if (!data || !data.badges || data.badges.length === 0) return;
        renderBadgePicker(data.badges, (profile && profile.featured_badge_slugs) || []);
      })
      .catch(function () {});
  }

  // --- URL validation helper ------------------------------------------------
  function validateUrl(value, field) {
    if (!value) return '';
    const trimmed = value.trim();
    if (trimmed === '') return '';
    if (!/^https?:\/\/[^\s]+$/i.test(trimmed)) {
      throw new Error(field + ' must start with http:// or https://');
    }
    if (trimmed.length > 200) {
      throw new Error(field + ' is too long (max 200 chars)');
    }
    return trimmed;
  }

  // Save the public profile fields (bio, location, website, socials,
  // featured badges) to projects-api. Email + password + picture stay on
  // Chatter via the other handlers above.
  document.getElementById('save-profile-btn').addEventListener('click', async () => {
    ChatterAPI.hideError('error-message');
    ChatterAPI.hideError('success-message');

    const bio = (document.getElementById('bio').value || '').trim();
    if (bio.length > 500) {
      ChatterAPI.displayError('error-message', 'Bio is too long (max 500 chars).');
      return;
    }

    let payload;
    try {
      // Issue #150: empty string from the "Auto-detect" option becomes
      // null on the wire, which clears the stored preference.
      const ccyRaw = (document.getElementById('preferred_currency').value || '').trim();
      const preferredCurrency = ccyRaw === '' ? null : ccyRaw.toUpperCase();

      payload = {
        bio: bio,
        location: (document.getElementById('location').value || '').trim(),
        website_url: validateUrl(document.getElementById('website_url').value, 'Website'),
        social_links: {
          github: validateUrl(document.getElementById('social_github').value, 'GitHub URL'),
          twitter: validateUrl(document.getElementById('social_twitter').value, 'Twitter URL'),
          youtube: validateUrl(document.getElementById('social_youtube').value, 'YouTube URL'),
          mastodon: validateUrl(document.getElementById('social_mastodon').value, 'Mastodon URL')
        },
        featured_badge_slugs: pickedSlugs.slice(0, 3),
        preferred_currency: preferredCurrency
      };
      if (!document.getElementById('pinned-projects-fieldset').classList.contains('d-none')) {
        payload.pinned_project_ids = pinnedIds.slice(0, 3);
      }
    } catch (err) {
      ChatterAPI.displayError('error-message', err.message);
      return;
    }

    const saveBtn = document.getElementById('save-profile-btn');
    saveBtn.disabled = true;

    try {
      const response = await ProjectAuth.apiFetch(`${PROJECTS_API}/api/users/me/profile`, {
        method: 'PUT',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      });

      if (response.status === 401 || response.status === 403) {
        window.location.href = `/login?return_to=${encodeURIComponent(window.location.pathname)}`;
        return;
      }

      if (response.ok) {
        const data = await response.json().catch(() => null);
        projectsProfile = data || projectsProfile;
        const privacySaved = await saveLikesPrivacy();
        ChatterAPI.displaySuccess('success-message', privacySaved
          ? 'Public profile updated successfully!'
          : 'Public profile updated, but the Liked tab setting could not be saved. Try again in a minute.');
        // Backfill done — hide the prompt if it was visible.
        document.getElementById('backfill-prompt').classList.add('d-none');
      } else {
        const data = await response.json().catch(() => ({}));
        ChatterAPI.displayError('error-message', data.detail || `Failed to update profile (${response.status})`);
      }
    } catch (error) {
      console.error('Update error:', error);
      ChatterAPI.displayError('error-message', 'Failed to update profile. Please try again.');
    } finally {
      saveBtn.disabled = false;
    }
  });

  // --- Terms acceptance card (terms-gate) ---------------------------------
  // Renders the user's current acceptance status next to the Activity card,
  // and exposes an "Accept terms" button when the user hasn't accepted the
  // current version (either never accepted, or accepted an older version).
  async function loadTermsStatus() {
    if (typeof TermsGate === 'undefined') return;
    try {
      const r = await ProjectAuth.apiFetch(`${PROJECTS_API}/api/auth/me`);
      if (!r.ok) return;
      const me = await r.json();
      const statusEl = document.getElementById('terms-status-text');
      const acceptedVersionEl = document.getElementById('terms-accepted-version');
      const currentVersionEl = document.getElementById('terms-current-version');
      const btn = document.getElementById('terms-accept-btn');

      const accepted =
        me.terms_accepted_version &&
        me.terms_accepted_at &&
        me.terms_accepted_version === me.current_terms_version;

      currentVersionEl.textContent = me.current_terms_version || '—';

      if (accepted) {
        const date = new Date(me.terms_accepted_at);
        statusEl.innerHTML = '<span class="badge bg-success">Accepted</span> ' +
          'on ' + date.toLocaleDateString(undefined, { year: 'numeric', month: 'short', day: 'numeric' });
        acceptedVersionEl.textContent = me.terms_accepted_version;
        acceptedVersionEl.classList.remove('text-muted');
        btn.style.display = 'none';
      } else if (me.terms_accepted_version) {
        statusEl.innerHTML = '<span class="badge bg-warning text-dark">Update required</span> ' +
          'Please re-accept the latest version to keep uploading.';
        acceptedVersionEl.textContent = me.terms_accepted_version + ' (outdated)';
        btn.style.display = 'inline-block';
      } else {
        statusEl.innerHTML = '<span class="badge bg-secondary">Not yet accepted</span> ' +
          'Please accept to upload content.';
        acceptedVersionEl.textContent = '—';
        btn.style.display = 'inline-block';
      }
    } catch (_) {
      // Defensive — the card just stays in its loading state.
    }
  }

  const termsBtn = document.getElementById('terms-accept-btn');
  if (termsBtn) {
    termsBtn.addEventListener('click', function () {
      TermsGate.showModal().then(function (ok) {
        if (ok) loadTermsStatus();
      });
    });
  }

  // Load data on page load
  loadUserData();
  loadTermsStatus();
</script>
