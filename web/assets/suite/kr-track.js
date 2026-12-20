/**
 * kr-track: tells Chatter what people do in the kevsrobots suite (Learn, Projects, BetterCAD, Snakie),
 * so Kev can see which features get used. Events land in the kevsrobots_cms `feature_events` table
 * through POST https://chatter.kevsrobots.com/analytics/events; Kev reads them at GET /analytics/features.
 *
 *   krTrack('snakie', 'code.run', { board: 'pico' });
 *   <button data-kr-track="export.stl" data-kr-app="bettercad">Export</button>
 *
 * `app` is learn, projects, bettercad or snakie. Event names are lowercase, dotted: thing.action.
 * Keep `props` small and never put personal details in them.
 *
 * Events are batched and sent at most every few seconds, and when the page is hidden. No IP is kept:
 * a random id in localStorage (`kr-visitor`) counts people who aren't signed in, and the Chatter cookie
 * or krTrack.configure({ token }) says who is. Nothing is sent when the browser asks not to be tracked
 * (Global Privacy Control or Do Not Track) or after krTrack.optOut().
 *
 * A plain script that also works as a module: it sets window.krTrack. Snakie and BetterCAD bundle a copy
 * beside kr-suite.js.
 */
(function (root, factory) {
  var api = factory;
  if (typeof module === 'object' && module.exports) module.exports = api;
  if (typeof window !== 'undefined' && !window.krTrack) {
    window.krTrack = api.createTracker({ window: window });
    api.listenForClicks(window, window.krTrack);
  }
})(this, (function () {
  var ENDPOINT = 'https://chatter.kevsrobots.com/analytics/events';
  var APPS = ['learn', 'projects', 'bettercad', 'snakie'];
  var EVENT_NAME = /^[a-z0-9][a-z0-9_.:-]{0,63}$/;
  var MAX_BATCH = 25;
  var FLUSH_AFTER_MS = 3000;
  var OPT_OUT_KEY = 'kr-track-off';

  function randomId() {
    var c = (typeof crypto !== 'undefined') ? crypto : null;
    if (c && c.randomUUID) return c.randomUUID();
    return 'v-' + Date.now().toString(36) + '-' + Math.random().toString(36).slice(2, 12);
  }

  function storedId(storage, key) {
    try {
      var id = storage.getItem(key);
      if (!id) { id = randomId(); storage.setItem(key, id); }
      return id;
    } catch (e) {
      return null; // storage blocked: still count the event, just not the person
    }
  }

  function askedNotToTrack(win) {
    var nav = win.navigator || {};
    if (nav.globalPrivacyControl === true || nav.doNotTrack === '1' || win.doNotTrack === '1') return true;
    try { return win.localStorage.getItem(OPT_OUT_KEY) === '1'; } catch (e) { return false; }
  }

  function isValid(app, event) {
    return APPS.indexOf(app) !== -1 && EVENT_NAME.test(String(event || ''));
  }

  function createTracker(env) {
    var win = env.window;
    var options = { endpoint: ENDPOINT, token: null };
    var queue = [];
    var timer = null;

    function body(events) {
      return JSON.stringify({
        visitor_id: storedId(win.localStorage, 'kr-visitor'),
        session_id: storedId(win.sessionStorage, 'kr-session'),
        events: events,
      });
    }

    function tokenNow() {
      var t = options.token;
      return typeof t === 'function' ? t() : t;
    }

    // With a bearer token (Snakie's app sign-in) use fetch; otherwise a beacon, which needs no CORS
    // preflight and survives the page closing. Failures are dropped: tracking must never get in the way.
    function send(events, leaving) {
      var token = tokenNow();
      var payload = body(events);
      try {
        if (!token && win.navigator && win.navigator.sendBeacon) {
          if (win.navigator.sendBeacon(options.endpoint, payload)) return;
        }
        if (!win.fetch) return;
        var headers = { 'Content-Type': 'text/plain' };
        if (token) headers.Authorization = 'Bearer ' + token;
        win.fetch(options.endpoint, {
          method: 'POST', body: payload, headers: headers, keepalive: !!leaving,
          credentials: token ? 'omit' : 'include',
        }).catch(function () {});
      } catch (e) { /* ignore */ }
    }

    function flush(leaving) {
      if (timer) { win.clearTimeout(timer); timer = null; }
      while (queue.length) send(queue.splice(0, MAX_BATCH), leaving);
    }

    function track(app, event, props) {
      if (!isValid(app, event) || askedNotToTrack(win)) return false;
      var entry = { app: app, event: event, path: (win.location && win.location.pathname) || null };
      if (props && typeof props === 'object') entry.props = props;
      queue.push(entry);
      if (queue.length >= MAX_BATCH) flush(false);
      else if (!timer) timer = win.setTimeout(function () { timer = null; flush(false); }, FLUSH_AFTER_MS);
      return true;
    }

    track.configure = function (next) {
      Object.keys(next || {}).forEach(function (k) { options[k] = next[k]; });
    };
    track.flush = function () { flush(false); };
    track.optOut = function () { try { win.localStorage.setItem(OPT_OUT_KEY, '1'); } catch (e) {} queue = []; };
    track.optIn = function () { try { win.localStorage.removeItem(OPT_OUT_KEY); } catch (e) {} };

    if (win.addEventListener) {
      win.addEventListener('pagehide', function () { flush(true); });
    }
    if (win.document && win.document.addEventListener) {
      win.document.addEventListener('visibilitychange', function () {
        if (win.document.visibilityState === 'hidden') flush(true);
      });
    }
    return track;
  }

  // <a data-kr-track="open.from_lesson" data-kr-app="snakie" data-kr-props='{"course":"x"}'>.
  // Without data-kr-app, the nearest one up the page or <html data-kr-app>, else learn.
  function listenForClicks(win, track) {
    if (!win.document || !win.document.addEventListener) return;
    win.document.addEventListener('click', function (e) {
      var el = e.target && e.target.closest ? e.target.closest('[data-kr-track]') : null;
      if (!el) return;
      var holder = el.closest('[data-kr-app]');
      var app = (holder && holder.getAttribute('data-kr-app')) || 'learn';
      var props = null;
      try { props = JSON.parse(el.getAttribute('data-kr-props') || 'null'); } catch (err) { props = null; }
      track(app, el.getAttribute('data-kr-track'), props);
    }, true);
  }

  return { createTracker: createTracker, listenForClicks: listenForClicks, isValid: isValid, ENDPOINT: ENDPOINT };
})());
