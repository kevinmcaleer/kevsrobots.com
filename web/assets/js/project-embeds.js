// Embeds in a project's Markdown (issue #257).
//
// A YouTube link on a line of its own plays inline, the way it does in most
// editors. It stays a plain link in the Markdown, so the text still reads
// well anywhere else. `/video` in the editor writes one; the view page and
// the editor's preview both call embedVideos() after rendering. A playlist
// link (youtube.com/playlist?list=…, or a /show/VL… page) on its own line
// plays the same way, in YouTube's playlist player.
//
// Videos are a `::: videos` block of YouTube links, one or several, shown
// as a group of thumbnail cards (videoCards), like the video cards across
// the site, on the view page and in the editor's live view:
//
//   ::: videos
//   https://www.youtube.com/watch?v=dQw4w9WgXcQ Part one
//   [Part two](https://youtu.be/abcdefghijk)
//   :::
//
// A line's title is its link text or the words after its address; without
// one, YouTube's title is looked up. The editor draws the block itself
// (markdown-studio's bundle, with videoCards as its videoRenderer); the view
// page renders with marked, so this file adds a marked extension for it.
// Keep the parsing in step with markdown-studio's
// packages/markdown-editor/src/videos.ts.
//
// Older projects' Videos section `| Video | Title |` table shows as the same
// cards, and the table stays the Markdown.
(function () {
  // Same shape as the backend extractor in projects_api/youtube.py —
  // keep the two in sync. Case is preserved (YouTube ids are
  // case-sensitive).
  const YT_ID_RE = /^[A-Za-z0-9_-]{11}$/;

  function youTubeId(s) {
    if (!s) return null;
    const trimmed = String(s).trim();
    if (!trimmed) return null;
    if (YT_ID_RE.test(trimmed)) return trimmed;
    let url;
    try { url = new URL(trimmed.includes('://') ? trimmed : 'https://' + trimmed); }
    catch (_) { return null; }
    let host = url.hostname.toLowerCase();
    if (host.startsWith('www.')) host = host.slice(4);
    let candidate = null;
    if (host === 'youtu.be') {
      candidate = url.pathname.replace(/^\//, '').split('/', 1)[0];
    } else if (host === 'youtube.com' || host === 'm.youtube.com' || host === 'music.youtube.com') {
      const p = url.pathname || '';
      if (p === '/watch' || p.startsWith('/watch/')) {
        candidate = url.searchParams.get('v');
      } else if (p.startsWith('/embed/')) {
        candidate = p.slice('/embed/'.length).split('/', 1)[0];
        // /embed/videoseries?list=… is a playlist (youTubePlaylistId).
        if (candidate === 'videoseries') candidate = null;
      } else if (p.startsWith('/shorts/')) {
        candidate = p.slice('/shorts/'.length).split('/', 1)[0];
      } else if (p.startsWith('/v/')) {
        candidate = p.slice('/v/'.length).split('/', 1)[0];
      }
    }
    return (candidate && YT_ID_RE.test(candidate)) ? candidate : null;
  }

  // A YouTube playlist's id from a playlist link, else null:
  //   https://www.youtube.com/playlist?list=PL…
  //   https://www.youtube.com/embed/videoseries?list=PL…
  //   https://www.youtube.com/show/VLPL…   (a course / show page: "VL" + the id)
  // A watch link that also has &list= stays a single video (youTubeId).
  const YT_LIST_RE = /^[A-Za-z0-9_-]{10,64}$/;

  function youTubePlaylistId(s) {
    if (!s) return null;
    let url;
    try { url = new URL(String(s).trim()); } catch (_) { return null; }
    let host = url.hostname.toLowerCase();
    if (host.startsWith('www.')) host = host.slice(4);
    if (host !== 'youtube.com' && host !== 'm.youtube.com' && host !== 'music.youtube.com') return null;
    const p = url.pathname.replace(/\/+$/, '');
    let candidate = null;
    if (p === '/playlist' || p === '/embed/videoseries') {
      candidate = url.searchParams.get('list');
    } else if (p.startsWith('/show/')) {
      candidate = p.slice('/show/'.length).split('/', 1)[0].replace(/^VL/, '');
    }
    return (candidate && YT_LIST_RE.test(candidate)) ? candidate : null;
  }

  // The link the editor writes for a playlist, on its own line.
  function playlistMarkdown(listId) {
    return 'https://www.youtube.com/playlist?list=' + listId;
  }

  // The Markdown `/video` inserts: the watch URL, on its own line.
  function videoMarkdown(id) {
    return 'https://www.youtube.com/watch?v=' + id;
  }

  // Swaps each paragraph that is nothing but a YouTube URL (a bare one, or
  // a link whose text is its URL) for a 16:9 player. A playlist link gets
  // YouTube's playlist player: the first video, with the playlist's videos
  // in its menu.
  function embedVideos(root) {
    root.querySelectorAll('p').forEach(p => {
      const text = p.textContent.trim();
      if (!/^https?:\/\/\S+$/.test(text)) return;
      const kids = p.children;
      if (kids.length > 1 || (kids.length === 1 && kids[0].tagName !== 'A')) return;
      if (!/^https?:\/\/(www\.|m\.|music\.)?(youtube\.com|youtu\.be)\//i.test(text)) return;
      const id = youTubeId(text);
      const list = id ? null : youTubePlaylistId(text);
      if (!id && !list) return;
      const box = document.createElement('div');
      box.className = 'ratio ratio-16x9 mb-3 project-video-embed';
      if (list) box.dataset.playlist = list;
      const frame = document.createElement('iframe');
      frame.className = 'rounded-1';
      frame.src = id
        ? 'https://www.youtube.com/embed/' + encodeURIComponent(id)
        : 'https://www.youtube.com/embed/videoseries?list=' + encodeURIComponent(list);
      frame.title = id ? 'YouTube video' : 'YouTube playlist';
      frame.setAttribute('frameborder', '0');
      frame.setAttribute('allowfullscreen', '');
      frame.setAttribute('allow', 'accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture');
      frame.loading = 'lazy';
      box.appendChild(frame);
      p.replaceWith(box);
    });
  }

  // An animated model saved as an MP4 (its link ends in #animated-video=<key>,
  // markdown-studio's /Animated model) plays as a silent loop, as an animated
  // picture would: the <img> becomes a <video>, keeping its classes and size.
  function animatedVideos(root) {
    let count = 0;
    root.querySelectorAll('img').forEach(img => {
      const src = img.getAttribute('src') || '';
      if (!/#animated-video(=[0-9a-z]*)?$/i.test(src)) return;
      const v = document.createElement('video');
      v.src = src;
      v.muted = true;
      v.loop = true;
      v.autoplay = true;
      v.playsInline = true;
      ['muted', 'loop', 'autoplay', 'playsinline'].forEach(a => v.setAttribute(a, ''));
      v.preload = 'auto';
      if (img.className) v.className = img.className;
      v.classList.add('project-animated-model');
      if (img.getAttribute('style')) v.setAttribute('style', img.getAttribute('style'));
      ['width', 'height'].forEach(a => img.hasAttribute(a) && v.setAttribute(a, img.getAttribute(a)));
      const label = img.getAttribute('alt') || img.getAttribute('title') || 'Animated model';
      v.setAttribute('aria-label', label);
      v.title = img.getAttribute('title') || '';
      img.replaceWith(v);
      count++;
    });
    return count;
  }

  // The videos in a table's rows (the header row first, each cell's text or
  // Markdown): the YouTube link in the Video column, and the Title column.
  function videoTableItems(rows) {
    const head = (rows[0] || []).map(h => plainText(h).toLowerCase());
    let videoCol = head.findIndex(h => /^(video|videos|url|link|youtube)$/.test(h));
    if (videoCol < 0) videoCol = 0;
    const titleCol = head.findIndex(h => /^(title|name|caption|description)$/.test(h));
    const items = [];
    rows.slice(1).forEach(cells => {
      const text = cells[videoCol] || '';
      // A Markdown link's target, else the cell's first URL, else the cell.
      const link = text.match(/\]\(\s*<?([^)\s>]+)/) || text.match(/https?:\/\/[^\s)|>\]]+/);
      const id = youTubeId(link ? link[1] || link[0] : text);
      if (!id) return;
      items.push({ id, title: titleCol >= 0 ? plainText(cells[titleCol] || '') : '' });
    });
    return items;
  }

  // A cell's Markdown as text: link labels, without emphasis and code marks.
  function plainText(md) {
    return String(md)
      .replace(/!?\[([^\]]*)\]\([^)]*\)/g, '$1')
      .replace(/[*_`~]+/g, '')
      .replace(/\\\|/g, '|')
      .trim();
  }

  // Titles looked up for videos whose Title cell is empty, by id.
  const titles = new Map();

  function lookUpTitle(id) {
    if (!titles.has(id)) {
      const url = 'https://www.youtube.com/oembed?format=json&url=' +
        encodeURIComponent('https://www.youtube.com/watch?v=' + id);
      titles.set(id, fetch(url)
        .then(r => (r.ok ? r.json() : null))
        .then(data => (data && data.title) || '')
        .catch(() => ''));
    }
    return titles.get(id);
  }

  // ------------------------------------------------------- ::: videos

  const VIDEOS_OPEN = /^[ \t]{0,3}:::[ \t]*videos?[ \t]*$/i;
  const VIDEOS_CLOSE = /^[ \t]{0,3}:::[ \t]*$/;
  const LINK = /\[((?:\\.|[^\]\\])*)\]\(\s*<?([^\s)>]+)>?(?:\s+(?:"[^"]*"|'[^']*'))?\s*\)/;
  const URL_IN_TEXT = /<?(https?:\/\/[^\s<>]+|(?:www\.)?(?:youtube\.com|youtu\.be)\/[^\s<>]+)>?/i;

  function cleanTitle(text) {
    return String(text).replace(/[*_`~]+/g, '')
      .replace(/\\([\\`*_{}[\]()#+\-.!|"'<>~])/g, '$1')
      .replace(/^\s*(?:[-*+]|\d+[.)])\s+/, '')
      .replace(/^[\s\-–—:|]+|[\s\-–—:|]+$/g, '')
      .trim();
  }

  // The video on one line of a block, { id, title }, or null.
  function videoFromLine(line) {
    const link = LINK.exec(line);
    if (link) {
      const id = youTubeId(link[2]);
      if (id) {
        const label = cleanTitle(link[1]);
        const rest = cleanTitle(line.replace(link[0], ' '));
        return { id, title: youTubeId(label) ? rest : (label || rest) };
      }
    }
    const bare = URL_IN_TEXT.exec(line);
    if (!bare) return null;
    const id = youTubeId(bare[1]);
    return id ? { id, title: cleanTitle(line.replace(bare[0], ' ')) } : null;
  }

  // The videos in a block's lines, in order.
  function videoBlockItems(body) {
    return String(body).split('\n').map(videoFromLine).filter(Boolean);
  }

  // A block's line for a video: its address, then its title if it has one.
  function videoLine(v) {
    const title = String(v.title || '').replace(/\s+/g, ' ').trim();
    return videoMarkdown(v.id) + (title ? ' ' + title : '');
  }

  // A `::: videos` block of these videos.
  function videoBlock(videos) {
    return '::: videos\n' + videos.map(videoLine).join('\n') + (videos.length ? '\n' : '') + ':::';
  }

  // Every closed `::: videos` block in some Markdown (outside code), as
  // { open, close, videos } with 0-based line numbers.
  function findVideoBlocks(markdown) {
    const lines = String(markdown || '').split('\n');
    const blocks = [];
    let fence = null;
    for (let i = 0; i < lines.length; i++) {
      const line = lines[i];
      const marker = /^[ \t]{0,3}(`{3,}|~{3,})/.exec(line);
      if (fence) {
        if (marker && marker[1][0] === fence[0] && marker[1].length >= fence.length && !line.slice(marker[0].length).trim()) fence = null;
        continue;
      }
      if (marker) { fence = marker[1]; continue; }
      if (!VIDEOS_OPEN.test(line)) continue;
      let close = -1;
      for (let j = i + 1; j < lines.length; j++) {
        if (VIDEOS_CLOSE.test(lines[j])) { close = j; break; }
        if (/^[ \t]{0,3}:::/.test(lines[j])) break;
      }
      if (close < 0) continue;
      blocks.push({ open: i, close, videos: videoBlockItems(lines.slice(i + 1, close).join('\n')) });
      i = close;
    }
    return blocks;
  }

  function escAttr(text) {
    return String(text).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
  }

  // marked: a closed `::: videos` block at the start of `src` becomes a
  // placeholder that renderVideoBlocks() fills with the cards.
  const markedExtension = {
    name: 'videos',
    level: 'block',
    start(src) {
      const m = /^[ \t]{0,3}:::[ \t]*videos?[ \t]*$/im.exec(src);
      return m ? m.index : undefined;
    },
    tokenizer(src) {
      const lines = src.split('\n');
      if (!VIDEOS_OPEN.test(lines[0])) return undefined;
      for (let i = 1; i < lines.length; i++) {
        if (VIDEOS_CLOSE.test(lines[i])) {
          const raw = lines.slice(0, i + 1).join('\n') + (i + 1 < lines.length ? '\n' : '');
          return { type: 'videos', raw, videos: videoBlockItems(lines.slice(1, i).join('\n')) };
        }
        if (/^[ \t]{0,3}:::/.test(lines[i])) return undefined;
      }
      return undefined;
    },
    renderer(token) {
      return '<div class="project-videos-block" data-videos="' + escAttr(JSON.stringify(token.videos)) + '"></div>\n';
    },
  };
  if (window.marked && typeof window.marked.use === 'function') window.marked.use({ extensions: [markedExtension] });

  // Swaps each `::: videos` placeholder under `root` for its cards, which
  // play in place. Returns how many blocks there were.
  function renderVideoBlocks(root) {
    const blocks = root.querySelectorAll('.project-videos-block');
    blocks.forEach(el => {
      let videos = [];
      try { videos = JSON.parse(el.dataset.videos || '[]'); } catch (_) { /* none */ }
      if (!videos.length) { el.remove(); return; }
      el.replaceWith(videoCards(videos, { play: true }));
    });
    return blocks.length;
  }

  // A video's card swaps its thumbnail for the playing video.
  function playInCard(col, id, title) {
    const thumb = col.querySelector('.project-video-thumb');
    if (!thumb || thumb.querySelector('iframe')) return;
    const frame = document.createElement('iframe');
    frame.src = 'https://www.youtube.com/embed/' + encodeURIComponent(id) + '?autoplay=1';
    frame.title = title || 'YouTube video';
    frame.setAttribute('frameborder', '0');
    frame.setAttribute('allowfullscreen', '');
    frame.setAttribute('allow', 'accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture');
    thumb.replaceChildren(frame);
  }

  // A gallery of cards, one per video: the YouTube thumbnail with the title
  // underneath, linking to the video. A video without a title shows
  // YouTube's title once it's looked up ("YouTube video" until then).
  //
  // With { play: true } (the view page) a click plays the video in its card;
  // otherwise the card links to YouTube.
  function videoCards(items, opts) {
    const play = !!(opts && opts.play);
    const grid = document.createElement('div');
    grid.className = 'row row-cols-1 row-cols-sm-2 row-cols-lg-3 g-3 mb-3 project-video-grid';
    items.forEach(v => {
      const col = document.createElement('div');
      col.className = 'col';
      const link = document.createElement('a');
      link.className = 'text-decoration-none';
      link.href = videoMarkdown(v.id);
      link.target = '_blank';
      link.rel = 'noopener';
      const card = document.createElement('div');
      card.className = 'card h-100 card-hover shadow-hover bg-light rounded-3 border-0 project-video-card';
      const thumb = document.createElement('div');
      thumb.className = 'project-video-thumb';
      const img = document.createElement('img');
      img.className = 'card-img-top';
      img.src = 'https://img.youtube.com/vi/' + encodeURIComponent(v.id) + '/mqdefault.jpg';
      img.loading = 'lazy';
      img.alt = '';
      const play = document.createElement('i');
      play.className = 'fa-brands fa-youtube project-video-play';
      play.setAttribute('aria-hidden', 'true');
      thumb.append(img, play);
      const body = document.createElement('div');
      body.className = 'card-body';
      const title = document.createElement('p');
      title.className = 'black text-truncate-3-lines mb-0';
      title.textContent = v.title || 'YouTube video';
      if (!v.title) {
        lookUpTitle(v.id).then(t => {
          if (t) { title.textContent = t; img.alt = t; }
        });
      } else img.alt = v.title;
      body.appendChild(title);
      card.append(thumb, body);
      link.appendChild(card);
      col.appendChild(link);
      if (play) {
        link.addEventListener('click', e => {
          if (e.button !== 0 || e.metaKey || e.ctrlKey || e.shiftKey) return;
          e.preventDefault();
          playInCard(col, v.id, title.textContent);
        });
      }
      grid.appendChild(col);
    });
    return grid;
  }

  // ------------------------------------------------------- Snakie code
  //
  // A GitHub gist or a file in a GitHub repo, linked on a line of its own,
  // shows as a Snakie code box (kevinmcaleer/Snakie#1285): the code in
  // Snakie's editor, Run and a REPL for Python, and links to GitHub and to
  // the full Snakie app. Like a YouTube link, it stays a plain link in the
  // Markdown. `/Code from GitHub` writes a ```snakie block (below).
  //
  //   https://gist.github.com/kevinmcaleer/87a7e27a3273c30a413b2195927296fe
  //   https://github.com/kevinmcaleer/burgerbot/blob/main/burgerbot.py#L10-L40

  const SNAKIE_ORIGIN = 'https://app.snakie.org';

  // { gist, file? } or { repo, path, ref, lines? } for a gist / repo-file
  // URL, else null.
  function snakieSource(s) {
    let url;
    try { url = new URL(String(s || '').trim()); } catch (_) { return null; }
    const host = url.hostname.toLowerCase();
    const parts = url.pathname.split('/').filter(Boolean).map(decodeURIComponent);
    if (host === 'gist.github.com') {
      const id = parts[parts.length - 1];
      if (!id || !/^[A-Za-z0-9]+$/.test(id) || parts.length > 2) return null;
      // A gist with several files shows a file picker in the box.
      return { gist: parts.length === 2 ? parts[0] + '/' + id : id };
    }
    if (host === 'github.com' && parts.length >= 5 && parts[2] === 'blob') {
      const out = { repo: parts[0] + '/' + parts[1], ref: parts[3], path: parts.slice(4).join('/') };
      const m = /^#L(\d+)(?:-L(\d+))?$/.exec(url.hash);
      if (m) out.lines = m[2] ? m[1] + '-' + m[2] : m[1];
      return out;
    }
    return null;
  }

  // Loads snakie-embed.js once; resolves to window.SnakieEmbed.
  let snakieScript = null;
  function loadSnakieEmbed() {
    if (window.SnakieEmbed) return Promise.resolve(window.SnakieEmbed);
    if (!snakieScript) {
      snakieScript = new Promise((resolve, reject) => {
        const el = document.createElement('script');
        el.src = SNAKIE_ORIGIN + '/snakie-embed.js';
        el.async = true;
        el.onload = () => resolve(window.SnakieEmbed);
        el.onerror = () => { snakieScript = null; reject(new Error('snakie-embed.js failed to load')); };
        document.head.appendChild(el);
      });
    }
    return snakieScript;
  }

  // ```snakie blocks: the form `/Code from GitHub` writes, which the editor's
  // live view can draw too (as a codeRenderer, like ```mermaid). The first
  // line is a gist or GitHub file link; `key: value` lines after it set
  // options (view: split, engine: pyodide, lines: 10-40, run: 0…). A block
  // with no link is the code itself, run in the box.
  //
  //   ```snakie
  //   https://github.com/apirrone/Open_Duck_Mini_Runtime/blob/v2/scripts/configure_motor.py
  //   ```
  const SNAKIE_OPTIONS = ['file', 'path', 'ref', 'lines', 'view', 'views', 'toolbox', 'run', 'autorun', 'theme', 'height', 'width', 'engine', 'packages', 'name'];

  // Box sizes the editor offers (snakie-embed.js knows the same names).
  const SNAKIE_WIDTHS = [['full', 'Full width'], ['wide', 'Wide'], ['medium', 'Medium'], ['narrow', 'Narrow']];
  const SNAKIE_HEIGHTS = [['auto', 'Fit the code'], ['short', 'Short'], ['medium', 'Medium'], ['tall', 'Tall']];
  const SNAKIE_WIDTH_PX = { wide: '860px', medium: '680px', narrow: '520px' };
  const SNAKIE_HEIGHT_PX = { short: 320, medium: 460, tall: 640 };

  // The block's text with its width/height lines set to `sizes` (a default
  // value drops the line).
  function snakieBlockWithSizes(source, sizes) {
    const lines = String(source || '').replace(/\s+$/, '').split('\n')
      .filter(l => !/^\s*(width|height)\s*:/i.test(l));
    if (sizes.width && sizes.width !== 'full') lines.push('width: ' + sizes.width);
    if (sizes.height && sizes.height !== 'auto') lines.push('height: ' + sizes.height);
    return lines.join('\n');
  }

  function sizeSelect(label, choices, value, onPick) {
    const wrap = document.createElement('label');
    wrap.className = 'snakie-size-pick';
    wrap.append(label + ' ');
    const select = document.createElement('select');
    select.className = 'snakie-size-select';
    let known = false;
    choices.forEach(([v, text]) => {
      const o = new Option(text, v);
      if (v === value) { o.selected = true; known = true; }
      select.add(o);
    });
    if (!known && value) select.add(new Option(value, value, true, true));
    select.addEventListener('change', () => onPick(select.value));
    wrap.appendChild(select);
    return wrap;
  }

  // The block's text with a `key: off` line, or without it when `on`.
  function snakieBlockWithFlag(source, key, on) {
    const re = new RegExp('^\\s*' + key + '\\s*[:=]', 'i');
    const lines = String(source || '').replace(/\s+$/, '').split('\n').filter(l => !re.test(l));
    if (!on) lines.push(key + ': off');
    return lines.join('\n');
  }

  // The block's text with its link (first line) set to `url`.
  function snakieBlockWithLink(source, url) {
    const lines = String(source || '').replace(/\s+$/, '').split('\n');
    const first = lines.findIndex(l => l.trim());
    if (first >= 0 && snakieSource(lines[first].trim())) lines[first] = url;
    else if (first < 0) return url;
    else lines.unshift(url);
    return lines.join('\n');
  }

  const TRASH_SVG = '<svg viewBox="0 0 16 16" width="16" height="16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M2.5 4h11M6.5 4V2.5h3V4M4 4l.7 9.5h6.6L12 4M6.75 6.5v4.5M9.25 6.5v4.5"/></svg>';

  // The editor's bar over a box: the link (change it here), Width / Height
  // pickers, and a bin to remove the block. Edits go through
  // `host.edit(newSource)`; the bin through `host.remove()`.
  function snakieEditBar(source, opts, host) {
    const bar = document.createElement('div');
    bar.className = 'snakie-size-bar';
    const isLink = !opts || !opts.code;
    if (isLink) {
      const lines = String(source || '').split('\n');
      const first = lines.find(l => l.trim()) || '';
      const link = document.createElement('input');
      link.type = 'url';
      link.className = 'snakie-link-input';
      link.placeholder = 'Paste a gist or GitHub file link';
      link.setAttribute('aria-label', 'Gist or GitHub file link');
      link.value = snakieSource(first.trim()) ? first.trim() : '';
      const commit = () => {
        const url = link.value.trim();
        if (!url || url === link.defaultValue) return;
        if (!snakieSource(url)) {
          link.classList.add('is-invalid');
          link.title = 'Use a gist link, or a github.com/…/blob/… file link';
          return;
        }
        host.edit(snakieBlockWithLink(source, url));
      };
      link.defaultValue = link.value;
      link.addEventListener('input', () => link.classList.remove('is-invalid'));
      link.addEventListener('change', commit);
      link.addEventListener('keydown', e => {
        if (e.key === 'Enter') { e.preventDefault(); commit(); }
        if (e.key === 'Escape') { link.value = link.defaultValue; link.blur(); }
      });
      bar.appendChild(link);
    }
    if (opts && host.edit) {
      // Run & REPL and the view switch: on unless the block says `off`.
      const isOff = v => /^(0|false|no|off)$/i.test(String(v || '').trim());
      const toggle = (key, label, title) => {
        const wrap = document.createElement('label');
        wrap.className = 'snakie-size-pick snakie-toggle';
        wrap.title = title;
        const box = document.createElement('input');
        box.type = 'checkbox';
        box.checked = !isOff(opts[key]);
        box.addEventListener('change', () => host.edit(snakieBlockWithFlag(source, key, box.checked)));
        wrap.append(box, ' ' + label);
        return wrap;
      };
      if (!opts.code) {
        bar.append(
          toggle('run', 'Run & REPL', 'Off: just the code, with no Run button or REPL'),
          toggle('views', 'View switch', 'Off: hide the Code / Split / Blocks switch'),
        );
      }
      const current = {
        width: (opts.width || 'full').toLowerCase(),
        height: (opts.height || 'auto').toLowerCase(),
      };
      const pick = key => value => host.edit(snakieBlockWithSizes(source, Object.assign({}, current, { [key]: value })));
      bar.append(
        sizeSelect('Width', SNAKIE_WIDTHS, current.width, pick('width')),
        sizeSelect('Height', SNAKIE_HEIGHTS, current.height, pick('height')),
      );
    }
    if (typeof host.remove === 'function') {
      const bin = document.createElement('button');
      bin.type = 'button';
      bin.className = 'snakie-remove';
      // The editor's mark for a drawing's own bin, so it doesn't add a second one.
      bin.dataset.mdRemove = '';
      bin.title = 'Remove this code box';
      bin.setAttribute('aria-label', 'Remove this code box');
      bin.innerHTML = TRASH_SVG;
      bin.addEventListener('click', () => host.remove());
      bar.appendChild(bin);
    }
    // Keep clicks here from opening the block's source.
    ['mousedown', 'click'].forEach(type => bar.addEventListener(type, e => e.stopPropagation()));
    return bar;
  }

  function snakieBlockOptions(source) {
    const text = String(source || '').replace(/\s+$/, '');
    const lines = text.split('\n');
    const first = lines.findIndex(l => l.trim());
    const src = first >= 0 ? snakieSource(lines[first].trim()) : null;
    if (!src) return text.trim() ? { code: text, name: 'main.py' } : null;
    const opts = Object.assign({}, src);
    lines.slice(first + 1).forEach(line => {
      const m = /^\s*([a-z]+)\s*[:=]\s*(.+?)\s*$/i.exec(line);
      if (m && SNAKIE_OPTIONS.includes(m[1].toLowerCase())) opts[m[1].toLowerCase()] = m[2];
    });
    return opts;
  }

  function snakieBlockMarkdown(url) {
    return '```snakie\n' + String(url).trim() + '\n```';
  }

  // The fallback inside a box: the GitHub link, or the code itself.
  function snakieFallback(opts) {
    if (opts.code) {
      const pre = document.createElement('pre');
      const code = document.createElement('code');
      code.textContent = opts.code;
      pre.appendChild(code);
      return pre;
    }
    const link = document.createElement('a');
    link.href = opts.gist ? 'https://gist.github.com/' + opts.gist
      : 'https://github.com/' + opts.repo + '/blob/' + (opts.ref || 'main') + '/' + opts.path;
    link.target = '_blank';
    link.rel = 'noopener';
    link.textContent = 'See the code on GitHub';
    return link;
  }

  // Draws a ```snakie block's box into `element` (the editor's live view
  // and the view page both use it). In the editor, `host.edit(newSource)`
  // rewrites the block, and a Width / Height bar sits over the box.
  // `extra` adds options the Markdown doesn't carry: the view page passes
  // { project: id } so the box can name the parts on each pin (#590).
  function renderSnakieBlock(source, element, host, extra) {
    const parsed = snakieBlockOptions(source);
    const opts = parsed && extra ? Object.assign({}, parsed, extra) : parsed;
    element.replaceChildren();
    const editing = host && typeof host.edit === 'function';
    if (!opts) {
      if (editing) {
        element.appendChild(snakieEditBar(source, null, host));
        const hint = document.createElement('p');
        hint.className = 'snakie-empty-hint';
        hint.textContent = 'Paste a gist or GitHub file link above.';
        element.appendChild(hint);
      } else {
        element.textContent = 'Paste a gist or GitHub file link here.';
      }
      return undefined;
    }
    const box = document.createElement('div');
    box.className = 'project-code-embed snakie-box';
    // The size and the rounded clip are set here, not left to snakie-embed.js,
    // so they hold on any copy of it: the box clips the frame to its rounded
    // corners (no dark corners), a narrower box sits at the left, and a named
    // height becomes pixels for the whole box (Run bar and REPL included).
    box.style.borderRadius = '12px';
    box.style.overflow = 'hidden';
    const w = String(opts.width || '').trim().toLowerCase();
    const width = SNAKIE_WIDTH_PX[w] || (/^\d+(px|%)?$/.test(w) ? (/\D$/.test(w) ? w : w + 'px') : '');
    if (width) box.style.maxWidth = width;
    const h = String(opts.height || '').trim().toLowerCase();
    const mountOpts = SNAKIE_HEIGHT_PX[h] ? Object.assign({}, opts, { height: String(SNAKIE_HEIGHT_PX[h]) }) : opts;
    box.appendChild(snakieFallback(opts));
    if (editing) element.appendChild(snakieEditBar(source, opts, host));
    element.appendChild(box);
    return loadSnakieEmbed()
      .then(api => { if (api && box.isConnected !== false) api.mount(box, mountOpts); })
      .catch(() => { /* the fallback stays */ });
  }

  // Swaps each ```snakie block, and each paragraph that is nothing but a gist
  // or GitHub file URL, for a Snakie code box. The link (or code) stays inside
  // it until the box loads, so a reader without JavaScript still has it.
  // Returns how many.
  function embedCode(root, extra) {
    let count = 0;
    root.querySelectorAll('pre > code.language-snakie').forEach(code => {
      const holder = document.createElement('div');
      holder.className = 'mb-3';
      code.parentElement.replaceWith(holder);
      renderSnakieBlock(code.textContent, holder, undefined, extra);
      count++;
    });
    root.querySelectorAll('p').forEach(p => {
      const text = p.textContent.trim();
      if (!/^https?:\/\/\S+$/.test(text)) return;
      const kids = p.children;
      if (kids.length > 1 || (kids.length === 1 && kids[0].tagName !== 'A')) return;
      if (!snakieSource(text)) return;
      const holder = document.createElement('div');
      holder.className = 'mb-3';
      p.replaceWith(holder);
      renderSnakieBlock(text, holder, undefined, extra);
      count++;
    });
    return count;
  }

  // ------------------------------------------------------- BetterCAD model
  //
  // A BetterCAD share link on a line of its own shows as a 3D frame (#591):
  // the model's picture first, and the live model (orbit, zoom, explode, the
  // joints) once the reader asks for it, so a page of models doesn't start a
  // CAD kernel for each. Like a YouTube link, it stays a plain link in the
  // Markdown. `/3D model from BetterCAD` writes one.
  //
  //   https://bettercad.kevsrobots.com/view/3kq9...

  const BETTERCAD_ORIGIN = 'https://bettercad.kevsrobots.com';

  // The share token in a BetterCAD share link (either form of it), else null.
  function betterCadToken(s) {
    let url;
    try { url = new URL(String(s || '').trim()); } catch (_) { return null; }
    if (url.origin !== BETTERCAD_ORIGIN) return null;
    const m = /^\/view\/([A-Za-z0-9_-]{6,200})\/?$/.exec(url.pathname)
      || (url.pathname === '/' ? /^#\/view\/([A-Za-z0-9_-]{6,200})(?:\?.*)?$/.exec(url.hash) : null);
    return m ? m[1] : null;
  }

  // The Markdown `/3D model from BetterCAD` inserts: the share link, on its own line.
  function betterCadMarkdown(token) {
    return BETTERCAD_ORIGIN + '/view/' + token;
  }

  function modelBox(token) {
    const share = BETTERCAD_ORIGIN + '/view/' + encodeURIComponent(token);
    const box = document.createElement('div');
    box.className = 'project-model-embed mb-3';
    const stage = document.createElement('div');
    stage.className = 'project-model-stage';
    const poster = document.createElement('img');
    poster.className = 'project-model-poster';
    poster.alt = '';
    poster.loading = 'lazy';
    poster.src = BETTERCAD_ORIGIN + '/api/shared/' + encodeURIComponent(token) + '/thumbnail';
    // A model with no picture yet: the button alone, on the stage's own background.
    poster.addEventListener('error', () => poster.remove());
    const start = document.createElement('button');
    start.type = 'button';
    start.className = 'project-model-start';
    start.innerHTML = '<i class="fas fa-cube" aria-hidden="true"></i> View in 3D';
    start.addEventListener('click', () => {
      const frame = document.createElement('iframe');
      frame.src = share + '?frame=1';
      frame.title = '3D model in BetterCAD';
      frame.setAttribute('allow', 'fullscreen; cross-origin-isolated');
      frame.setAttribute('allowfullscreen', '');
      frame.setAttribute('referrerpolicy', 'strict-origin-when-cross-origin');
      stage.replaceChildren(frame);
    });
    stage.appendChild(poster);
    stage.appendChild(start);
    const foot = document.createElement('div');
    foot.className = 'project-model-foot';
    const made = document.createElement('span');
    made.textContent = '3D model from BetterCAD';
    const open = document.createElement('a');
    open.href = share;
    open.target = '_blank';
    open.rel = 'noopener';
    open.textContent = 'Open in BetterCAD';
    foot.appendChild(made);
    foot.appendChild(open);
    box.appendChild(stage);
    box.appendChild(foot);
    return box;
  }

  // Swaps each paragraph that is nothing but a BetterCAD share link for the
  // 3D frame. Returns how many.
  function embedModels(root) {
    let count = 0;
    root.querySelectorAll('p').forEach(p => {
      const text = p.textContent.trim();
      if (!/^https?:\/\/\S+$/.test(text)) return;
      const kids = p.children;
      if (kids.length > 1 || (kids.length === 1 && kids[0].tagName !== 'A')) return;
      const token = betterCadToken(text);
      if (!token) return;
      p.replaceWith(modelBox(token));
      count++;
    });
    return count;
  }

  window.ProjectEmbeds = {
    betterCadToken, betterCadMarkdown, embedModels,
    snakieSource, embedCode, loadSnakieEmbed, snakieBlockOptions, snakieBlockMarkdown, renderSnakieBlock, snakieBlockWithSizes, snakieBlockWithLink, snakieBlockWithFlag,
    youTubeId, youTubePlaylistId, playlistMarkdown, videoMarkdown, embedVideos, animatedVideos, videoTableItems, videoCards,
    videoFromLine, videoBlockItems, videoLine, videoBlock, findVideoBlocks, renderVideoBlocks, markedExtension,
  };
})();
