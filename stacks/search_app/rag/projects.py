"""Projects 2.0 (the projects-api) in site search.

Projects made on kevsrobots.com/projects live in the projects-api database,
not in the Jekyll site: their pages at /projects/<owner>/<slug> are rendered in
the browser, so the built site the indexers walk has no HTML for them. This
module fetches them from the API and turns each one into a Page, so the same
chunker, FTS table and vector index handle them like any other page.

Projects change whenever someone publishes, not when the site is rebuilt, so
they are indexed twice over:

* at image build time, along with the site (``build_index.py``), so a fresh
  container starts with them;
* at runtime, every ``PROJECTS_REFRESH_MINUTES``, by ``refresh_projects()``,
  which swaps the project rows in both indexes for the current set. Only
  projects whose text changed are re-embedded.

A project row is told apart from a Jekyll page by its URL, which has no
``.html``: Jekyll's own project pages (``layout: project``) share the
``project`` page type, and a refresh must never delete those.
"""

from __future__ import annotations

import json
import re
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone

from .config import (
    MIN_CHUNK_SIZE,
    PROJECTS_API_TIMEOUT,
    PROJECTS_API_URL,
    PROJECTS_MAX,
)
from .content import Page, Section, _clean_image_url

PAGE_TYPE = "project"
SOURCE = "projects-api"
URL_PREFIX = "projects/"

# Markdown syntax that adds nothing to search text.
_IMAGE = re.compile(r"!\[([^\]]*)\]\([^)]*\)")
_LINK = re.compile(r"\[([^\]]+)\]\([^)]*\)")
_HTML_TAG = re.compile(r"<[^>]+>")
_EMPHASIS = re.compile(r"(\*\*|__|\*|_|~~|`)")
_HEADING = re.compile(r"^(#{1,6})\s+(.*?)\s*#*\s*$")
_LIST_MARK = re.compile(r"^\s*(?:[-*+]|\d+[.)])\s+(?:\[[ xX]\]\s+)?")


def project_url(owner: str, slug: str) -> str:
    """The site-relative URL of a project page, as the search results link it."""
    return f"{URL_PREFIX}{owner}/{slug}"


def is_project_url(url: str) -> bool:
    """True for a projects-api page, False for any page of the Jekyll site."""
    return url.startswith(URL_PREFIX) and not url.endswith(".html")


# ---------------------------------------------------------------------------
# Fetching
# ---------------------------------------------------------------------------


class ProjectsUnavailable(Exception):
    """The API could not be read. Callers keep what they have rather than
    treating an outage as "there are no projects" and wiping the index."""


def _get_json(path: str, base: str, timeout: float):
    url = base.rstrip("/") + path
    request = urllib.request.Request(
        url, headers={"Accept": "application/json", "User-Agent": "kevsrobots-search"}
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return json.loads(response.read().decode("utf-8"))
    except (urllib.error.URLError, TimeoutError, ValueError, OSError) as error:
        raise ProjectsUnavailable(f"{url}: {error}") from error


def fetch_projects(
    base: str | None = None,
    timeout: float | None = None,
    limit: int | None = None,
) -> list[dict]:
    """Every public project, each with its Markdown body and BOM.

    Uses the same public endpoints the project pages do, anonymously, so drafts
    and blocked projects never come back. Raises ProjectsUnavailable if the
    list cannot be read; a project whose detail fails is skipped with a warning.
    """
    base = PROJECTS_API_URL if base is None else base
    timeout = PROJECTS_API_TIMEOUT if timeout is None else timeout
    limit = PROJECTS_MAX if limit is None else limit
    if not base:
        return []

    listed: list[dict] = []
    offset, page_size = 0, 100
    while len(listed) < limit:
        batch = _get_json(f"/api/projects?limit={page_size}&offset={offset}", base, timeout)
        if not isinstance(batch, list) or not batch:
            break
        listed.extend(batch)
        if len(batch) < page_size:
            break
        offset += page_size

    projects: list[dict] = []
    for item in listed[:limit]:
        owner, slug = item.get("author_username"), item.get("slug")
        if not owner or not slug:
            continue  # a legacy row with no slug has no public URL to link to
        quoted = f"{urllib.parse.quote(owner)}/{urllib.parse.quote(slug)}"
        try:
            detail = _get_json(f"/api/projects/by-slug/{quoted}", base, timeout)
        except ProjectsUnavailable as error:
            print(f"Warning: skipping project {owner}/{slug}: {error}")
            continue
        try:
            bom = _get_json(f"/api/projects/{quoted}/bom", base, timeout)
        except ProjectsUnavailable:
            bom = []
        detail["bom"] = bom if isinstance(bom, list) else []
        # The list item knows the suite apps; the detail does not.
        detail.setdefault("made_with", item.get("made_with") or [])
        projects.append(detail)
    return projects


# ---------------------------------------------------------------------------
# Project -> Page
# ---------------------------------------------------------------------------


def _plain(line: str) -> str:
    line = _IMAGE.sub(r"\1", line)
    line = _LINK.sub(r"\1", line)
    line = _HTML_TAG.sub(" ", line)
    line = _LIST_MARK.sub("", line)
    line = line.lstrip("> ").replace("|", " ")
    line = _EMPHASIS.sub("", line)
    return re.sub(r"\s+", " ", line).strip()


def markdown_sections(markdown: str) -> list[Section]:
    """Split a project's Markdown into heading sections, like a built page.

    Code fences are kept as text (a pin number or a part name in code is
    exactly what someone searches for) but their lines are never read as
    headings.
    """
    sections: list[Section] = []
    trail: list[str] = []
    current: list[str] = []
    in_fence = False

    def flush():
        text = "\n".join(current).strip()
        text = re.sub(r"\n{3,}", "\n\n", text)
        if text:
            sections.append(Section(trail=" > ".join(t for t in trail if t), text=text))
        current.clear()

    for raw in (markdown or "").splitlines():
        stripped = raw.strip()
        if stripped.startswith(("```", "~~~")):
            in_fence = not in_fence
            continue
        if in_fence:
            if stripped:
                current.append(stripped)
            continue
        heading = _HEADING.match(stripped)
        if heading and heading.group(1) and len(heading.group(1)) <= 4:
            flush()
            level = len(heading.group(1))
            del trail[level - 1 :]
            while len(trail) < level - 1:
                trail.append("")
            trail.append(_plain(heading.group(2)))
            continue
        text = _plain(raw)
        # Blank lines end a paragraph; the chunker splits on them.
        current.append(text)

    flush()
    return sections


def _coalesce(sections: list[Section]) -> list[Section]:
    """Fold sections too short to be chunks into their neighbours.

    The chunker folds a short section into the chunk before it, so one at the
    very start has nowhere to go and is dropped. Site pages rarely open that
    way, but a project's one-line description and a "## Parts" heading with
    two bullets under it are typical - and a small project can be nothing but
    short sections, which would leave it with no chunks at all.
    """
    merged: list[Section] = []
    pending: list[str] = []
    for section in sections:
        if len(section.text) < MIN_CHUNK_SIZE:
            label = section.trail.rsplit(" > ", 1)[-1]
            pending.append(f"{label}: {section.text}" if label else section.text)
            continue
        text = section.text
        if pending:
            text = "\n\n".join([*pending, text])
            pending = []
        merged.append(Section(trail=section.trail, text=text))
    if pending:
        if merged:
            last = merged[-1]
            merged[-1] = Section(trail=last.trail, text="\n\n".join([last.text, *pending]))
        else:
            merged.append(Section(trail="", text="\n\n".join(pending)))
    return merged


def _date(project: dict) -> str:
    value = project.get("updated_at") or project.get("created_at") or ""
    try:
        parsed = datetime.fromisoformat(str(value).replace("Z", "+00:00"))
    except ValueError:
        return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S+00:00")
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S+00:00")


def _cover(project: dict, base: str) -> str:
    cover = (project.get("cover_image") or "").strip()
    if not cover:
        return ""
    if cover.startswith("/api/"):
        # Uploaded covers are served by the API, not the site.
        return base.rstrip("/") + cover
    return _clean_image_url(cover)


def project_to_page(project: dict, base: str | None = None) -> Page | None:
    """Turn one projects-api project into a Page, or None if it has no URL."""
    base = PROJECTS_API_URL if base is None else base
    owner, slug = project.get("author_username"), project.get("slug")
    title = (project.get("title") or "").strip()
    if not owner or not slug or not title:
        return None

    description = (project.get("short_description") or "").strip()
    sections: list[Section] = []
    if description:
        sections.append(Section(trail="", text=description))
    sections.extend(markdown_sections(project.get("content_md") or ""))

    parts = [
        str(row.get("name")).strip()
        for row in project.get("bom") or []
        if isinstance(row, dict) and row.get("name")
    ]
    if parts:
        sections.append(Section(trail="Bill of Materials", text="\n".join(parts)))

    details = []
    if project.get("difficulty"):
        details.append(f"Difficulty: {project['difficulty']}")
    made_with = [str(app) for app in project.get("made_with") or []]
    if made_with:
        details.append("Made with " + " and ".join(app.title() for app in made_with))
    if details:
        sections.append(Section(trail="", text="\n".join(details)))

    sections = _coalesce(sections)

    tags = []
    for tag in [*(project.get("tags") or []), *made_with, "project"]:
        tag = str(tag).strip().lower()
        if tag and tag not in tags:
            tags.append(tag)

    page = Page(
        url=project_url(owner, slug),
        title=title,
        description=description,
        page_type=PAGE_TYPE,
        date=_date(project),
        author=owner,
        cover_image=_cover(project, base),
        sections=sections,
        tags=tags,
    )
    return page if page.body_text.strip() else None


def project_pages(projects: list[dict] | None = None) -> list[Page]:
    """Pages for every public project. Fetches them if none are passed in."""
    if projects is None:
        projects = fetch_projects()
    pages = []
    for project in projects:
        page = project_to_page(project)
        if page is not None:
            pages.append(page)
    return pages


# ---------------------------------------------------------------------------
# Writing to the indexes
# ---------------------------------------------------------------------------


def write_fts(pages: list[Page]) -> int:
    """Replace every project row in the SQLite FTS table with ``pages``."""
    from search.database import get_db_connection, initialize_database

    initialize_database()
    conn = get_db_connection()
    try:
        conn.execute(
            "DELETE FROM documents_fts WHERE page_type = ? AND url LIKE ? AND url NOT LIKE ?",
            (PAGE_TYPE, URL_PREFIX + "%", "%.html"),
        )
        conn.executemany(
            """INSERT INTO documents_fts
               (title, content, url, cover_image, page_title, description, date, author, page_type)
               VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)""",
            [
                (
                    page.title,
                    f"{page.title}\n\n{page.body_text}\n\n{' '.join(page.tags)}",
                    page.url,
                    page.cover_image,
                    page.title,
                    page.description or "No description",
                    page.date,
                    page.author,
                    page.page_type,
                )
                for page in pages
            ],
        )
        conn.commit()
    finally:
        conn.close()
    return len(pages)


def write_vectors(pages: list[Page], collection=None) -> dict:
    """Bring the project chunks in the vector index in line with ``pages``.

    Incremental, like the site build: unchanged projects keep their
    embeddings, so an hourly refresh costs nothing when nobody published.
    """
    from .chunker import chunk_page
    from .vector_index import get_collection, write_chunks

    if collection is None:
        collection = get_collection()

    stored = collection.get(where={"source": SOURCE}, include=["metadatas"])
    existing: dict[str, str] = {}
    for metadata in stored.get("metadatas") or []:
        if metadata and metadata.get("url"):
            existing[metadata["url"]] = metadata.get("content_hash", "")

    stats = {"added": 0, "updated": 0, "unchanged": 0, "removed": 0, "chunks": 0}
    seen = set()
    for page in pages:
        seen.add(page.url)
        previous = existing.get(page.url)
        if previous == page.content_hash:
            stats["unchanged"] += 1
            continue
        chunks = chunk_page(page)
        for chunk in chunks:
            chunk.metadata["source"] = SOURCE
        if previous is not None:
            collection.delete(where={"url": page.url})
            stats["updated"] += 1
        else:
            stats["added"] += 1
        stats["chunks"] += write_chunks(collection, chunks)

    for stale in set(existing) - seen:
        collection.delete(where={"url": stale})
        stats["removed"] += 1
    return stats


def refresh_projects(fts: bool = True, vectors: bool = True) -> dict:
    """Fetch the current projects and swap them into both indexes.

    If the API cannot be reached the indexes are left exactly as they are, so a
    projects-api restart never empties the Projects results.
    """
    if not PROJECTS_API_URL:
        return {"status": "disabled"}
    try:
        pages = project_pages()
    except ProjectsUnavailable as error:
        return {"status": "unavailable", "error": str(error)}

    result: dict = {"status": "ok", "projects": len(pages)}
    if fts:
        result["fts"] = write_fts(pages)
    if vectors:
        result["vectors"] = write_vectors(pages)
    return result
