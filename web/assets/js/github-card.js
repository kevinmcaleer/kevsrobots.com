/**
 * The GitHub card on the account page: connect GitHub to a kevsrobots account
 * once, and Snakie sends code without a second sign-in.
 *
 * Chatter does the work (app/github_link.py). It sends people back here with
 * ?github=connected|cancelled|taken|failed|expired|unavailable.
 * The card stays hidden until Chatter says Connect GitHub is switched on.
 */
(function (root) {
  'use strict';

  var API = 'https://chatter.kevsrobots.com';
  var RETURN_TO = 'https://www.kevsrobots.com/account';

  var RESULTS = {
    connected: ['success', 'GitHub is connected. Snakie will use it from now on.'],
    cancelled: ['info', 'You cancelled on GitHub, so nothing was connected. Press Connect GitHub to try again.'],
    taken: ['warning', 'That GitHub account is already connected to another kevsrobots account. Pick a different one below, or sign in to that kevsrobots account and disconnect it there first.'],
    failed: ['warning', "GitHub didn't finish connecting. Try again in a moment."],
    expired: ['warning', 'That took too long, so nothing was connected. Press Connect GitHub to try again.'],
    unavailable: ['info', 'Connecting GitHub is switched off just now. Try again later.']
  };

  function connectUrl(pick) {
    return API + '/github/connect?return_to=' + encodeURIComponent(RETURN_TO) + (pick ? '&pick=1' : '');
  }

  function day(iso) {
    return new Date(iso).toLocaleDateString(undefined, { year: 'numeric', month: 'long', day: 'numeric' });
  }

  /** "Since 22 December 2026. Last used by Snakie today." */
  function historyLine(link, now) {
    var line = 'Since ' + day(link.connected_at) + '.';
    if (!link.last_used_at) return line + ' Not used by Snakie yet.';
    var today = new Date(link.last_used_at).toDateString() === (now || new Date()).toDateString();
    return line + ' Last used by Snakie ' + (today ? 'today' : 'on ' + day(link.last_used_at)) + '.';
  }

  function start(doc, win) {
    var card = doc.getElementById('github-card');
    if (!card) return Promise.resolve();
    function $(id) { return doc.getElementById(id); }

    function api(method, body) {
      return win.fetch(API + '/api/me/github', {
        method: method,
        credentials: 'include',
        headers: body ? { 'Content-Type': 'application/json' } : undefined,
        body: body ? JSON.stringify(body) : undefined
      }).then(function (r) {
        if (!r.ok) throw new Error('Chatter answered ' + r.status);
        return r.json();
      });
    }

    function say(kind, text) {
      var box = $('github-message');
      box.className = 'alert py-2 alert-' + kind;
      box.textContent = text;
    }

    function show(link, result) {
      card.classList.toggle('d-none', !link.available && !link.connected);
      $('github-off').classList.toggle('d-none', link.connected);
      $('github-on').classList.toggle('d-none', !link.connected);
      $('github-connect').href = connectUrl(result === 'taken');
      if (!link.connected) return;
      $('github-login').textContent = link.login;
      $('github-login').href = 'https://github.com/' + encodeURIComponent(link.login);
      $('github-avatar').src = link.avatar;
      $('github-history').textContent = historyLine(link);
      $('github-public').checked = !!link.show_on_profile;
    }

    // Read the result once and tidy the address, so a reload doesn't say it again.
    var params = new win.URLSearchParams(win.location.search);
    var result = params.get('github');
    if (result) {
      params.delete('github');
      var rest = params.toString();
      win.history.replaceState(null, '', win.location.pathname + (rest ? '?' + rest : '') + win.location.hash);
    }

    $('github-public').addEventListener('change', function (e) {
      var box = e.target;
      api('PATCH', { show_on_profile: box.checked }).then(function () {
        say('success', box.checked ? 'Your GitHub account now shows on your public profile.' : 'Your GitHub account is no longer on your public profile.');
      }).catch(function () {
        box.checked = !box.checked;
        say('warning', "That didn't save. Try again in a moment.");
      });
    });

    $('github-disconnect').addEventListener('click', function () {
      if (!win.confirm('Disconnect GitHub? Snakie will ask you to sign in to GitHub again next time you send something. Nothing on GitHub is deleted.')) return;
      api('DELETE').then(function (link) {
        show(link);
        say('success', 'GitHub is disconnected.');
      }).catch(function () {
        say('warning', "GitHub didn't disconnect. Try again in a moment.");
      });
    });

    return api('GET').then(function (link) {
      show(link, result);
      if (RESULTS[result]) {
        // Shown even where the card isn't, so nobody comes back to silence.
        card.classList.remove('d-none');
        say(RESULTS[result][0], RESULTS[result][1]);
        if (!link.available && !link.connected) $('github-off').classList.add('d-none');
        card.scrollIntoView({ block: 'nearest' });
      }
    }).catch(function () { /* Chatter hasn't got this yet, or is down: the card stays hidden */ });
  }

  if (typeof module !== 'undefined') {
    module.exports = { start: start, connectUrl: connectUrl, historyLine: historyLine };
  } else {
    start(root.document, root);
  }
})(typeof window === 'undefined' ? null : window);
