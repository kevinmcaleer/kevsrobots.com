"""Projects 2.0 from the projects-api: fetched, turned into pages, indexed."""

import pytest

from rag import projects
from rag.projects import (
    ProjectsUnavailable,
    is_project_url,
    markdown_sections,
    project_to_page,
)

API = "https://projects.example"

SAMPLE = {
    "id": 7,
    "slug": "pico-plotter",
    "title": "Pico Plotter",
    "short_description": "A pen plotter driven by a Raspberry Pi Pico",
    "content_md": (
        "# Overview\n\n"
        "Draws with a **Sharpie** on A4 paper.\n\n"
        "## Wiring\n\n"
        "Connect the [DRV8825](https://example.com) step pin to GP2.\n\n"
        "```python\n# not a heading\nstep = Pin(2)\n```\n\n"
        "### Limit switch\n\n- Switch on GP15\n"
    ),
    "author_username": "kev",
    "cover_image": "/api/projects/7/cover.jpg",
    "tags": ["Plotter", "pico"],
    "difficulty": "intermediate",
    "created_at": "2026-11-01T10:00:00",
    "updated_at": "2026-12-01T09:30:00Z",
    "bom": [{"name": "NEMA 17 stepper"}, {"name": "DRV8825 driver"}],
    "made_with": ["snakie"],
}


class TestMarkdownSections:
    def test_headings_become_the_trail(self):
        trails = [s.trail for s in markdown_sections(SAMPLE["content_md"])]
        assert "Overview > Wiring > Limit switch" in trails

    def test_markdown_syntax_is_stripped(self):
        text = "\n".join(s.text for s in markdown_sections(SAMPLE["content_md"]))
        assert "**" not in text and "](" not in text
        assert "Connect the DRV8825 step pin to GP2." in text

    def test_code_is_kept_but_never_read_as_a_heading(self):
        sections = markdown_sections(SAMPLE["content_md"])
        assert all("not a heading" not in s.trail for s in sections)
        assert any("step = Pin(2)" in s.text for s in sections)


class TestProjectToPage:
    def test_url_is_the_public_project_page(self):
        page = project_to_page(SAMPLE, base=API)
        assert page.url == "projects/kev/pico-plotter"
        assert is_project_url(page.url)

    def test_jekyll_project_pages_are_not_project_urls(self):
        assert not is_project_url("projects/burgerbot/index.html")
        assert not is_project_url("learn/smars/01_intro.html")

    def test_metadata(self):
        page = project_to_page(SAMPLE, base=API)
        assert page.page_type == "project"
        assert page.author == "kev"
        assert page.title == "Pico Plotter"
        assert page.date == "2026-12-01T09:30:00+00:00"
        assert page.cover_image == f"{API}/api/projects/7/cover.jpg"
        assert {"plotter", "pico", "snakie", "project"} <= set(page.tags)

    def test_body_has_description_content_and_parts(self):
        body = project_to_page(SAMPLE, base=API).body_text
        assert "pen plotter" in body
        assert "GP15" in body
        assert "NEMA 17 stepper" in body
        assert "Made with Snakie" in body

    def test_absolute_cover_is_kept(self):
        page = project_to_page({**SAMPLE, "cover_image": "https://cdn.example/c.jpg"}, base=API)
        assert page.cover_image == "https://cdn.example/c.jpg"

    def test_project_without_slug_is_skipped(self):
        assert project_to_page({**SAMPLE, "slug": None}, base=API) is None


@pytest.fixture
def fake_api(monkeypatch):
    calls = []
    listing = [
        {"slug": "pico-plotter", "author_username": "kev", "made_with": ["snakie"]},
        {"slug": None, "author_username": "old"},
        {"slug": "broken", "author_username": "kev"},
    ]

    def fake_get_json(path, base, timeout):
        calls.append(path)
        if path.startswith("/api/projects?"):
            return listing if "offset=0" in path else []
        if path == "/api/projects/by-slug/kev/pico-plotter":
            detail = {k: v for k, v in SAMPLE.items() if k not in ("bom", "made_with")}
            return detail
        if path == "/api/projects/kev/pico-plotter/bom":
            return SAMPLE["bom"]
        raise ProjectsUnavailable(path)

    monkeypatch.setattr(projects, "_get_json", fake_get_json)
    return calls


class TestFetch:
    def test_reads_details_and_bom_and_skips_bad_rows(self, fake_api):
        fetched = projects.fetch_projects(base=API)
        assert [p["slug"] for p in fetched] == ["pico-plotter"]
        assert fetched[0]["bom"][0]["name"] == "NEMA 17 stepper"
        assert fetched[0]["made_with"] == ["snakie"]

    def test_disabled_when_no_api_url(self):
        assert projects.fetch_projects(base="") == []

    def test_outage_raises_rather_than_returning_nothing(self, monkeypatch):
        def down(path, base, timeout):
            raise ProjectsUnavailable("down")

        monkeypatch.setattr(projects, "_get_json", down)
        with pytest.raises(ProjectsUnavailable):
            projects.fetch_projects(base=API)


@pytest.fixture
def fts_db(tmp_path, monkeypatch):
    from search import database

    monkeypatch.setattr(database, "SEARCH_DB", str(tmp_path / "search.db"))
    database.initialize_database()
    database.insert_document(
        "BurgerBot", "a Jekyll project page", "projects/burgerbot/index.html",
        "", "BurgerBot", "", "2024-12-02", "Kevin McAleer", "project",
    )
    return database


class TestFts:
    def test_projects_are_searchable(self, fts_db):
        projects.write_fts([project_to_page(SAMPLE, base=API)])
        results = fts_db.query_documents("plotter")
        assert [r["url"] for r in results] == ["projects/kev/pico-plotter"]
        assert fts_db.query_documents("NEMA")[0]["page_type"] == "project"

    def test_refresh_replaces_projects_but_keeps_jekyll_pages(self, fts_db):
        page = project_to_page(SAMPLE, base=API)
        projects.write_fts([page])
        projects.write_fts([page])
        assert fts_db.total_results("plotter") == 1
        projects.write_fts([])
        assert fts_db.total_results("plotter") == 0
        assert fts_db.total_results("BurgerBot") == 1


class FakeCollection:
    """Just enough of a Chroma collection to check what gets written."""

    def __init__(self):
        self.rows = {}

    def get(self, where=None, include=None):
        rows = [m for m in self.rows.values() if all(m.get(k) == v for k, v in (where or {}).items())]
        return {"metadatas": rows}

    def upsert(self, ids, documents, metadatas):
        for chunk_id, metadata in zip(ids, metadatas):
            self.rows[chunk_id] = metadata

    def delete(self, where):
        for chunk_id in [i for i, m in self.rows.items() if all(m.get(k) == v for k, v in where.items())]:
            del self.rows[chunk_id]


class TestVectors:
    def test_incremental(self):
        collection = FakeCollection()
        page = project_to_page(SAMPLE, base=API)

        first = projects.write_vectors([page], collection)
        assert first["added"] == 1 and first["chunks"] > 0
        assert all(m["source"] == "projects-api" for m in collection.rows.values())

        again = projects.write_vectors([page], collection)
        assert again["unchanged"] == 1 and again["chunks"] == 0

        edited = project_to_page({**SAMPLE, "short_description": "Now with a servo pen lift"}, base=API)
        assert projects.write_vectors([edited], collection)["updated"] == 1

        assert projects.write_vectors([], collection)["removed"] == 1
        assert collection.rows == {}


class TestRefresh:
    def test_outage_leaves_the_index_alone(self, monkeypatch):
        monkeypatch.setattr(projects, "PROJECTS_API_URL", API)

        def down():
            raise ProjectsUnavailable("down")

        monkeypatch.setattr(projects, "project_pages", down)
        monkeypatch.setattr(projects, "write_fts", lambda pages: pytest.fail("wrote FTS"))
        assert projects.refresh_projects()["status"] == "unavailable"
