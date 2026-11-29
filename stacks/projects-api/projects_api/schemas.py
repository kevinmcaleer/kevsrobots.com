"""Pydantic request/response models."""

from __future__ import annotations

from datetime import date, datetime
from typing import Literal, Optional

from pydantic import BaseModel, Field, field_validator


# --- Badges & Achievements (issue #106) ----------------------------------
# Defined up here because ProjectResponse / MakeResponse reference
# EarnedBadgeResponse in their ``newly_awarded_badges`` field.


class BadgeDefinitionResponse(BaseModel):
    """One row in the badge catalog. Public — exposed via /api/badges."""

    id: int
    slug: str
    name: str
    description: str
    icon: str
    category: str
    threshold_type: str
    threshold_value: int
    tier: str  # "bronze" | "silver" | "gold" | "single"


class EarnedBadgeResponse(BaseModel):
    """A badge a user has earned. Combines the catalog row + earned_at."""

    id: int
    slug: str
    name: str
    description: str
    icon: str
    category: str
    tier: str
    earned_at: datetime


class BadgeEvaluationResponse(BaseModel):
    """Returned by POST /api/badges/evaluate/{username}.

    ``newly_awarded`` is the list of badges that crossed the threshold on
    *this* evaluation pass — callers (frontend or another API route) can
    use it to show "you earned a new badge!" toast notifications.
    """

    username: str
    newly_awarded: list[EarnedBadgeResponse] = Field(default_factory=list)
    total_earned: int = 0


class ProjectCreate(BaseModel):
    title: str = Field(..., min_length=5, max_length=200)
    short_description: Optional[str] = Field(None, max_length=500)
    content_md: Optional[str] = None
    content_mode: Optional[str] = Field(None, pattern="^(markdown|builder)$")
    difficulty: Optional[str] = Field(None, pattern="^(beginner|intermediate|advanced)$")
    estimated_minutes: Optional[int] = Field(None, ge=1)
    code_repo_url: Optional[str] = None
    tags: list[str] = Field(default_factory=list)
    # Issue #260: the editor creates projects as private drafts. Other
    # clients keep the old default of a public ``wip`` project.
    status: str = Field("wip", pattern="^(draft|wip)$")


class ProjectUpdate(BaseModel):
    title: Optional[str] = Field(None, min_length=5, max_length=200)
    short_description: Optional[str] = Field(None, max_length=500)
    content_md: Optional[str] = None
    # Authors toggle the editor's content surface via this field —
    # ``markdown`` shows the EasyMDE pane, ``builder`` shows the
    # Instruction Builder. Optional on update so PATCHing other fields
    # doesn't reset the mode.
    content_mode: Optional[str] = Field(None, pattern="^(markdown|builder)$")
    difficulty: Optional[str] = Field(None, pattern="^(beginner|intermediate|advanced)$")
    estimated_minutes: Optional[int] = Field(None, ge=1)
    code_repo_url: Optional[str] = None
    # How the published page first shows Files & Models.
    files_view: Optional[str] = Field(None, pattern="^(filmstrip|table)$")
    status: Optional[str] = Field(None, pattern="^(draft|wip|completed|archived)$")
    cover_image: Optional[str] = None
    tags: Optional[list[str]] = None
    # Issue #152: when ``regenerate_slug`` is true, the server picks a new
    # slug derived from the (possibly updated) title. Existing slugs are
    # sticky by default — renaming a project does NOT change its URL
    # unless the user explicitly opts in. This keeps inbound links from
    # blogs / search engines stable until the author asks for a refresh.
    regenerate_slug: Optional[bool] = None
    # Issue #434/#437: the ``updated_at`` the editor last saw. When the row
    # has changed since (another tab saved, or a restore), the PUT is
    # refused with 409 ``stale`` rather than overwriting it.
    expected_updated_at: Optional[datetime] = None


class RemixedFromRef(BaseModel):
    """Minimal reference to a parent project (issue #108).

    Embedded inside :class:`ProjectResponse` when the project is a remix.
    ``slug`` is reserved for when project slugs land — keep optional now.
    """

    id: int
    slug: Optional[str] = None
    title: str
    author_username: str


class ProjectResponse(BaseModel):
    id: int
    # Issue #152: URL-friendly slug, unique per author. Combined with
    # ``author_username`` forms the canonical ``/projects/<owner>/<slug>``
    # URL on the frontend.
    slug: Optional[str] = None
    title: str
    short_description: Optional[str]
    content_md: Optional[str]
    # Author's chosen content surface for the editor. Default
    # "markdown" so legacy projects (whose DB row has the server_default
    # applied) keep showing the markdown editor.
    content_mode: str = "markdown"
    difficulty: Optional[str]
    estimated_minutes: Optional[int]
    code_repo_url: Optional[str]
    # ``filmstrip`` or ``table``: how the page first shows Files & Models.
    files_view: str = "filmstrip"
    status: str
    author_username: str
    cover_image: Optional[str]
    tags: list[str] = Field(default_factory=list)
    created_at: datetime
    updated_at: datetime
    # Issue #108: remix / fork attribution.
    remixed_from: Optional[RemixedFromRef] = None
    remix_description: Optional[str] = None
    remixes_count: int = 0
    is_remix: bool = False
    download_count: int = 0
    # Issue #115: surface featured state on the detail view so the project
    # page can render the "Staff Pick" badge near the title.
    is_featured: bool = False
    featured_at: Optional[datetime] = None
    featured_by: Optional[str] = None
    featured_note: Optional[str] = None
    # Issue #106: badges awarded as a side-effect of this request (e.g.
    # project create crossing the "First Project" threshold). Frontend uses
    # this to surface a toast notification. Always omitted from
    # response bodies that didn't trigger evaluation.
    newly_awarded_badges: list[EarnedBadgeResponse] = Field(default_factory=list)
    # Epic #433: versions. ``published_at`` is the first publish (None if
    # never published); for readers ``updated_at`` is when the live version
    # was published. ``live_number`` and ``has_unpublished_changes`` are the
    # author's alone (None for readers, who never see version numbers).
    # ``viewing`` says which state this response is: ``live``, ``working``
    # or a version number.
    published_at: Optional[datetime] = None
    live_number: Optional[int] = None
    has_unpublished_changes: Optional[bool] = None
    viewing: str = "working"
    # Suite apps the project was made with ("snakie", "bettercad"),
    # worked out from its wiring and imports (made_with.py).
    made_with: list[str] = Field(default_factory=list)


class ProjectListItem(BaseModel):
    id: int
    # Issue #152: surface slug on list cards so the hub / search / profile
    # pages can emit ``/projects/<owner>/<slug>`` URLs without an extra
    # per-card fetch. Purely additive — clients that don't read it keep
    # working.
    slug: Optional[str] = None
    title: str
    short_description: Optional[str]
    difficulty: Optional[str]
    estimated_minutes: Optional[int]
    status: str
    author_username: str
    cover_image: Optional[str]
    tags: list[str] = Field(default_factory=list)
    created_at: datetime
    # Issue #108: surface remix indicator on list cards.
    is_remix: bool = False
    download_count: int = 0
    # Issue #115: surface featured indicator on list cards so the hub can
    # render the gold ribbon without a second API call per project.
    is_featured: bool = False
    featured_note: Optional[str] = None
    # Issue #259: ids of the canonical sections the project has (Bill of
    # Materials, Wiring, ...), so cards can show a completeness hint.
    sections: list[str] = Field(default_factory=list)
    # Epic #433, author's own list (``/my/list``) only.
    live_number: Optional[int] = None
    has_unpublished_changes: Optional[bool] = None
    # Suite apps the project was made with ("snakie", "bettercad").
    made_with: list[str] = Field(default_factory=list)


class VersionSummary(BaseModel):
    """A row of the editor's version drop-down (issue #434)."""

    number: int
    kind: str
    title: Optional[str] = None
    created_at: datetime
    published_at: Optional[datetime] = None
    is_live: bool = False
    restored_from_number: Optional[int] = None
    note: Optional[str] = None


class VersionList(BaseModel):
    live_number: Optional[int] = None
    has_unpublished_changes: bool = False
    versions: list[VersionSummary] = Field(default_factory=list)


class VersionDetail(VersionSummary):
    snapshot: dict


class PublishRequest(BaseModel):
    note: Optional[str] = Field(None, max_length=200)


class PublishResponse(BaseModel):
    version: VersionSummary
    project: "ProjectResponse"


class RestoreResponse(BaseModel):
    project: "ProjectResponse"
    restored: int
    # The number the working copy was saved as first, or None when it was
    # identical to the newest version already.
    saved_as: Optional[int] = None


class ProjectRemixCreate(BaseModel):
    """Body for ``POST /api/projects/{id}/remix`` (issue #108).

    ``remix_description`` is mandatory and must be at least 10 characters
    so the resulting attribution actually documents what changed.
    """

    title: Optional[str] = Field(None, min_length=5, max_length=200)
    remix_description: str = Field(..., min_length=10, max_length=2000)


class BOMItemCreate(BaseModel):
    name: str = Field(..., max_length=200)
    quantity: int = Field(1, ge=1)
    unit: str = Field("qty", max_length=20)
    unit_cost: Optional[float] = None
    # Issue #149: ISO 4217 currency code (e.g. ``GBP``, ``USD``, ``EUR``).
    # Optional for back-compat — legacy rows without a code render as a
    # raw number on the frontend with a "currency not set" tooltip. The
    # pattern is strict (exactly three uppercase letters); the dropdown
    # in the editor only offers a handful of common codes plus
    # "other / unknown" → NULL.
    currency_code: Optional[str] = Field(None, pattern=r"^[A-Z]{3}$")
    supplier_url: Optional[str] = None
    sort_order: int = 0
    part_id: Optional[int] = None
    # Versioning Phase 3: pin this row to a specific part revision. Usually
    # omitted — the server pins to the part's current revision when the part
    # is linked. An explicit value (must belong to the linked part) lets a
    # caller pin/upgrade to a chosen revision (Phase 4); an invalid one
    # falls back to current rather than 400ing. Ignored when part_id is null.
    part_revision_id: Optional[int] = None
    # Supplier-pricing feature: optional link to a specific PartSupplier
    # row. When set AND the supplier has a non-NULL ``unit_cost``, the
    # supplier's price is the source of truth for the BOM row's display
    # (see ``effective_unit_cost`` on the response). When NULL or stale
    # the row's own ``unit_cost`` + ``currency_code`` are used. Same
    # validate-or-drop pattern as ``part_id``: a non-existent
    # ``supplier_id`` is silently set to NULL rather than 400ing, so the
    # frontend can save the rest of the row.
    supplier_id: Optional[int] = None


class BOMSyncRow(BaseModel):
    """One row of the Bill of Materials table in a project's Markdown
    (issue #264). ``part_slug`` comes from the row's catalog link. Leave
    ``unit_cost`` out (rather than null) when the table has no Price
    column, so the stored price is kept."""

    name: str = Field(..., min_length=1, max_length=200)
    quantity: int = Field(1, ge=1)
    part_slug: Optional[str] = Field(None, max_length=200)
    unit_cost: Optional[float] = None
    currency_code: Optional[str] = Field(None, pattern=r"^[A-Z]{3}$")


class BOMSync(BaseModel):
    rows: list[BOMSyncRow] = Field(default_factory=list, max_length=500)


class BOMItemResponse(BaseModel):
    id: int
    name: str
    quantity: int
    unit: str
    unit_cost: Optional[float]
    currency_code: Optional[str] = None
    supplier_url: Optional[str]
    sort_order: int
    part_id: Optional[int] = None
    # Populated when ``part_id`` is set so the BOM row can link to
    # ``/parts/view.html?slug=…`` and fall back to the part's catalogued
    # supplier if the row's own ``supplier_url`` is empty.
    part_slug: Optional[str] = None
    part_primary_supplier_url: Optional[str] = None
    # Versioning Phase 3: the part revision this row is pinned to, plus a
    # derived flag — true when the linked part has a newer revision than the
    # pin (the "update available" signal Phase 4's badge/picker will use).
    part_revision_id: Optional[int] = None
    part_revision_outdated: bool = False
    # Supplier-pricing feature: the supplier the row is linked to, if
    # any, plus the *resolved* price the frontend should render. When
    # ``supplier_id`` points at a supplier with a non-NULL ``unit_cost``,
    # ``effective_unit_cost`` / ``effective_currency_code`` mirror the
    # supplier's live values and ``price_source`` is ``"supplier"``.
    # Otherwise the row's own ``unit_cost`` / ``currency_code`` are
    # echoed back and ``price_source`` is ``"row"``. The frontend just
    # reads ``effective_*`` and renders — no client-side resolution.
    supplier_id: Optional[int] = None
    effective_unit_cost: Optional[float] = None
    effective_currency_code: Optional[str] = None
    price_source: str = "row"
    # Issue #267: every shop for the linked part is broken or reported
    # unavailable; the page shows a warning icon.
    suppliers_unavailable: bool = False
    # Render-ready cover image for the linked part — its first photo
    # (external URL as-is, uploaded → /api/parts/{slug}/photos/{id}/view,
    # which the frontend prefixes with the API base). Null when no photo.
    cover_url: Optional[str] = None


class LinkCreate(BaseModel):
    title: str = Field(..., max_length=200)
    url: str
    link_type: str = Field("article", pattern="^(article|video|tutorial|documentation|other)$")


class LinkUpdate(BaseModel):
    """Partial-update body for ``PUT /api/projects/{id}/links/{link_id}``
    (issue #171). Every field is optional so an inline edit can save a
    single column without touching the others — mirrors the
    ``BOMItemCreate`` semantics used by the BOM editor."""

    title: Optional[str] = Field(None, max_length=200)
    url: Optional[str] = None
    link_type: Optional[str] = Field(
        None, pattern="^(article|video|tutorial|documentation|other)$"
    )


class LinkResponse(BaseModel):
    id: int
    title: str
    url: str
    link_type: str


# --- YouTube videos (issue #171) -----------------------------------------
#
# Videos are first-class (separate from generic project_links rows) so the
# public view page can embed them above the description and the editor
# can offer a paste-a-URL UX with auto-extracted ids.


class VideoCreate(BaseModel):
    """Body for ``POST /api/projects/{id}/videos``.

    ``url_or_id`` is any of the four supported YouTube URL shapes (watch,
    youtu.be, embed, shorts) or a bare 11-char id. The router extracts
    the id server-side and 422s on malformed input. We keep validation
    here loose (just non-empty) — the extractor is the source of truth
    so the error message stays consistent for tests + frontend.
    """

    url_or_id: str = Field(..., min_length=1, max_length=2048)
    title: Optional[str] = Field(None, max_length=200)


class VideoUpdate(BaseModel):
    """Body for ``PUT /api/projects/{id}/videos/{video_id}``.

    The YouTube id itself is immutable — to swap a video for a different
    one the user deletes + adds. Only the human-facing title and the
    sort order are mutable post-creation.
    """

    title: Optional[str] = Field(None, max_length=200)
    sort_order: Optional[int] = Field(None, ge=0)


class VideoResponse(BaseModel):
    id: int
    project_id: int
    youtube_id: str
    title: Optional[str] = None
    sort_order: int
    created_at: datetime


# --- Build instructions (issue #178) -------------------------------------
#
# Phase 0 ("plumbing"): an ``Instruction`` is the (currently 1:1) container
# attached to a project, carrying a title + description and owning an
# ordered sequence of ``InstructionStep`` rows. Fabric.js canvas state
# rides on each step in ``canvas_json``; Phase 0 leaves it null but
# clients may set it via the standard step PUT path.


class InstructionStepCreate(BaseModel):
    """Body for ``POST /api/projects/{id}/instruction/steps``.

    No ``step_number`` is accepted — the server assigns ``max(existing) + 1``
    (or 1 on the first step) so insertion order is the source of truth.
    """

    title: Optional[str] = Field(None, max_length=200)
    description: Optional[str] = None
    canvas_json: Optional[str] = None
    # B3: step type discriminator. Defaults to "photo" to preserve the
    # legacy single-type behaviour for clients that don't set it.
    step_type: Literal["photo", "schematic", "text", "video", "blank"] = "photo"
    body: Optional[str] = None
    video_url: Optional[str] = Field(None, max_length=500)
    schematic_id: Optional[int] = None


class InstructionStepUpdate(BaseModel):
    """Partial update — fields omitted are left untouched.

    Including ``step_number`` triggers a reorder: the router moves the
    target into the requested 1-based position and renumbers the survivors
    so the resulting sequence is 1..N gap-free. ``step_number`` must be
    >= 1; values larger than the current length clamp to "last".

    B3: ``step_type`` is validated against the allowed set via
    ``Literal[...]``. Passing an unrecognised value 422s before reaching
    the DB; omitting the field leaves the current type untouched, which
    keeps the partial-update semantics intact for callers only changing
    title / description / canvas_json.
    """

    title: Optional[str] = Field(None, max_length=200)
    description: Optional[str] = None
    canvas_json: Optional[str] = None
    step_number: Optional[int] = Field(None, ge=1)
    step_type: Optional[
        Literal["photo", "schematic", "text", "video", "blank"]
    ] = None
    body: Optional[str] = None
    video_url: Optional[str] = Field(None, max_length=500)
    schematic_id: Optional[int] = None


class InstructionStepResponse(BaseModel):
    id: int
    instruction_id: int
    step_number: int
    title: Optional[str] = None
    description: Optional[str] = None
    canvas_json: Optional[str] = None
    # B3: type-specific fields. ``step_type`` always populated (NOT NULL
    # in the DB, defaults to "photo"); the other three are nullable and
    # only meaningful when ``step_type`` matches.
    step_type: str = "photo"
    body: Optional[str] = None
    video_url: Optional[str] = None
    schematic_id: Optional[int] = None
    created_at: datetime
    updated_at: datetime


class InstructionCreate(BaseModel):
    """Empty body permitted — creates the row, frontend can update later."""

    title: Optional[str] = Field(None, max_length=200)
    description: Optional[str] = None


class InstructionUpdate(BaseModel):
    """Partial — same semantics as ``InstructionStepUpdate`` (no step_number)."""

    title: Optional[str] = Field(None, max_length=200)
    description: Optional[str] = None


class InstructionResponse(BaseModel):
    id: int
    project_id: int
    title: Optional[str] = None
    description: Optional[str] = None
    created_at: datetime
    updated_at: datetime
    steps: list[InstructionStepResponse] = Field(default_factory=list)


# --- Project schematic (issue #178 Phase E2) ----------------------------
#
# One schematic per project for v1. The graph (symbol instances + nets +
# labels) is an opaque JSON blob in ``schematic_data`` — the server
# stores and returns it verbatim, the frontend owns the shape. Mirrors
# ``Instruction{Create,Update,Response}`` for surface consistency.


class ProjectSchematicCreate(BaseModel):
    """Empty body permitted — creates the row, frontend can update later."""

    name: Optional[str] = Field(None, max_length=200)
    description: Optional[str] = None
    schematic_data: Optional[str] = None


class ProjectSchematicUpdate(BaseModel):
    """Partial — fields omitted are left untouched."""

    name: Optional[str] = Field(None, max_length=200)
    description: Optional[str] = None
    schematic_data: Optional[str] = None


class ProjectSchematicResponse(BaseModel):
    id: int
    project_id: int
    name: Optional[str] = None
    description: Optional[str] = None
    schematic_data: Optional[str] = None
    created_at: datetime
    updated_at: datetime


# --- Project wiring (issue #268) -------------------------------------------
#
# Snakie's electronics workspace. ``data`` is a Snakie RobotDefinition
# (board, parts, connections); ``svg`` is the canvas the browser exported,
# cleaned before it's stored (svg_safety.py).


class ProjectWiringUpdate(BaseModel):
    data: dict
    svg: Optional[str] = None


class WiringSend(BaseModel):
    """Snakie's "Send to kevsrobots" (kevsrobots.com#582, Snakie#1310): the
    wiring (a RobotDefinition), its picture, and where the code lives."""

    data: dict
    svg: Optional[str] = None
    # The project's code on GitHub. Projects never store code (GitHub does).
    repo_url: Optional[str] = Field(default=None, max_length=500)


class WiringSent(BaseModel):
    project_id: int
    title: str
    # The project page on kevsrobots.com, or None for a project with no slug yet.
    url: Optional[str] = None
    svg_url: Optional[str] = None
    repo_url: Optional[str] = None
    # True when the project had no Wiring section and one was added for the picture.
    added_wiring_section: bool = False


class ProjectWiringResponse(BaseModel):
    project_id: int
    data: dict
    # Where the last render is served, or None before the first one.
    svg_url: Optional[str] = None
    created_at: datetime
    updated_at: datetime


# --- Project diagrams (issue #270) -----------------------------------------


class ProjectDiagramCreate(BaseModel):
    title: str = Field("Diagram", min_length=1, max_length=200)
    data: Optional[dict] = None


class ProjectDiagramUpdate(BaseModel):
    """Partial: fields left out stay as they are."""

    title: Optional[str] = Field(None, min_length=1, max_length=200)
    data: Optional[dict] = None
    # The export: SVG text, and a PNG as a data: URL.
    svg: Optional[str] = None
    png: Optional[str] = None


class ProjectDiagramSummary(BaseModel):
    id: int
    project_id: int
    title: str
    svg_url: Optional[str] = None
    png_url: Optional[str] = None
    updated_at: datetime


class ProjectDiagramResponse(ProjectDiagramSummary):
    data: dict
    created_at: datetime


# --- Project symbols (Symbol Designer) -----------------------------------
#
# Per-project user-designed schematic symbols. The body-shape and pin
# layout live in the opaque ``symbol_data`` JSON blob — the server stores
# and returns it verbatim; the shape is owned by the frontend (see
# ``web/assets/js/symbol-designer.js``). One symbol can be linked to a
# BOM row via ``bom_item_id`` so it surfaces as a ``⌗`` chip in that
# row's asset drawer in the instruction builder.


class ProjectSymbolCreate(BaseModel):
    """Required: ``name``. Everything else optional with defaults."""

    name: str = Field(..., min_length=1, max_length=200)
    ref_des_prefix: Optional[str] = Field(None, max_length=8)
    description: Optional[str] = None
    bom_item_id: Optional[int] = None
    symbol_data: Optional[str] = None


class ProjectSymbolUpdate(BaseModel):
    """Partial — fields omitted are left untouched.

    ``bom_item_id`` can be set to ``null`` explicitly to clear the link;
    fields excluded from the request body are not touched (standard
    ``exclude_unset`` semantics on the route)."""

    name: Optional[str] = Field(None, min_length=1, max_length=200)
    ref_des_prefix: Optional[str] = Field(None, max_length=8)
    description: Optional[str] = None
    bom_item_id: Optional[int] = None
    symbol_data: Optional[str] = None


class ProjectSymbolResponse(BaseModel):
    id: int
    project_id: int
    name: str
    ref_des_prefix: str
    description: Optional[str] = None
    bom_item_id: Optional[int] = None
    symbol_data: Optional[str] = None
    created_at: datetime
    updated_at: datetime


# --- Library symbols (admin-curated, global) ----------------------------
# Mirrors the ProjectSymbol shape with category validation + audit
# fields. The Literal type rejects unknown categories at the schema
# layer; the model uses plain String so we can add categories later
# without a migration.

LibrarySymbolCategory = Literal[
    "Passive", "Active", "Power", "Sensor", "Module", "Connector", "Custom"
]


class LibrarySymbolCreate(BaseModel):
    """Required: ``name``. Category defaults to ``Custom``."""

    name: str = Field(..., min_length=1, max_length=200)
    category: Optional[LibrarySymbolCategory] = "Custom"
    ref_des_prefix: Optional[str] = Field(None, max_length=8)
    description: Optional[str] = None
    symbol_data: Optional[str] = None
    # Power model: a power port / net flag (GND, V+) rather than a buyable
    # component. Power ports never generate a BOM line.
    is_power_port: bool = False


class LibrarySymbolUpdate(BaseModel):
    """Partial update — omitted fields untouched.

    Phase 2: every accepted update writes a new immutable revision.
    Owner/admin → appends to the symbol's lineage; any other logged-in
    user → forks a new lineage they own. ``change_summary`` labels the
    revision (defaults to a generic note if omitted)."""

    name: Optional[str] = Field(None, min_length=1, max_length=200)
    category: Optional[LibrarySymbolCategory] = None
    ref_des_prefix: Optional[str] = Field(None, max_length=8)
    description: Optional[str] = None
    symbol_data: Optional[str] = None
    change_summary: Optional[str] = Field(None, max_length=200)


class LibrarySymbolPromoteRequest(BaseModel):
    """Body for POST /api/library/symbols/promote-from-project.

    The route reads the source ProjectSymbol, deep-copies its
    ``symbol_data`` / ``ref_des_prefix`` / ``description`` into a new
    LibrarySymbol row, then applies any overrides the curator passed
    in (e.g. a tidied-up name or a different category). The original
    ProjectSymbol stays untouched (copy semantics).
    """

    project_symbol_id: int
    # Curator can override these at promotion time. Otherwise the
    # values from the project symbol are used (with ``Custom`` as the
    # category default since project symbols don't have one).
    name: Optional[str] = Field(None, min_length=1, max_length=200)
    category: Optional[LibrarySymbolCategory] = None
    ref_des_prefix: Optional[str] = Field(None, max_length=8)
    description: Optional[str] = None


class LibrarySymbolResponse(BaseModel):
    id: int
    name: str
    category: str
    ref_des_prefix: str
    description: Optional[str] = None
    symbol_data: Optional[str] = None
    created_by_username: Optional[str] = None
    updated_by_username: Optional[str] = None
    created_at: datetime
    updated_at: datetime
    # Versioning: the latest revision id (what an unpinned consumer
    # sees) + fork provenance. ``forked_from_symbol_id`` is non-null on
    # a fork; the client compares the requested id to the returned id
    # to detect that an edit forked rather than appended.
    current_revision_id: Optional[int] = None
    forked_from_symbol_id: Optional[int] = None
    forked_from_revision_id: Optional[int] = None
    # Power model: true for net-flag symbols (GND, V+, +5V…). Consumers
    # (BOM derivation) skip these — they never produce a BOM line.
    is_power_port: bool = False


class LibrarySymbolRevisionSummary(BaseModel):
    """One row in a symbol's revision history list."""
    id: int
    symbol_id: int
    author: str
    change_summary: str
    created_at: datetime
    is_current: bool = False


class LibrarySymbolRevisionResponse(BaseModel):
    """Full immutable snapshot of a single revision."""
    id: int
    symbol_id: int
    author: str
    change_summary: str
    created_at: datetime
    name: str
    category: str
    ref_des_prefix: str
    description: Optional[str] = None
    symbol_data: Optional[str] = None


# --- Build instructions export (issue #178, Phase 2b) --------------------
#
# Hybrid PDF pipeline: the browser renders each Fabric.js canvas to a
# PNG dataURL client-side (so the server doesn't need a headless canvas
# runtime) and POSTs the array here. The server stitches them into a
# layout-aware PDF via ReportLab.


class InstructionExportStep(BaseModel):
    """One step in an export payload.

    ``image_data_url`` is the canvas rendered to PNG by the browser
    (``data:image/png;base64,<base64>``). The route validates the prefix;
    actual base64 decoding happens during PDF assembly.
    """

    step_number: int
    title: Optional[str] = None
    description: Optional[str] = None
    image_data_url: str


class InstructionExportRequest(BaseModel):
    """Body of POST /api/projects/{id}/instruction/export/{pdf,gif,mp4}.

    ``steps_per_page`` must be 1, 2, or 4 — anything else is 422'd in
    the route. ``project_title`` is supplied by the client because the
    export endpoint doesn't otherwise load the project body, and the
    title page wants something better than "Instructions" by default.

    ``frame_seconds`` / ``final_slide_seconds`` are only meaningful for
    GIF / MP4 — the PDF route ignores them. Defaults match the spec
    (2s per step, 3s closing slide hold) so the frontend doesn't need
    to send these to get sensible behaviour.
    """

    steps: list[InstructionExportStep]
    steps_per_page: int = 1
    include_title_page: bool = True
    project_title: Optional[str] = None
    # Phase 3b/3c — video timing knobs. Bounds are intentionally generous;
    # the frontend doesn't expose either today but a future "Speed: slow /
    # normal / fast" toggle could ride on the same field without a new
    # schema bump.
    frame_seconds: float = Field(2.0, ge=0.5, le=10.0)
    final_slide_seconds: float = Field(3.0, ge=1.0, le=10.0)


class JournalEntryCreate(BaseModel):
    title: str = Field(..., max_length=200)
    content_md: Optional[str] = None
    status: str = Field("in_progress", pattern="^(planning|in_progress|completed)$")


class JournalEntryResponse(BaseModel):
    id: int
    title: str
    content_md: Optional[str]
    status: str
    created_at: datetime
    updated_at: datetime


class FileResponse(BaseModel):
    id: int
    filename: str
    file_size: int
    # model | code | document | archive (issue #261).
    file_type: str
    description: Optional[str]
    print_settings: Optional[str] = None
    print_qty: Optional[int] = None
    print_colour: Optional[str] = None
    filament: Optional[str] = None
    # Set when a rendered thumbnail exists (issue #262); it is served at
    # ``/api/projects/{id}/files/{file_id}/thumbnail?v=<thumbnail_version>``.
    thumbnail_version: Optional[str] = None
    uploaded_at: datetime
    download_count: int = 0


class FileUpdate(BaseModel):
    """Partial-update body for ``PUT /api/projects/{id}/files/{file_id}``
    (issue #187). Only ``description`` and ``print_settings`` are mutable;
    every other file field is fixed at upload time. Mirrors the ``LinkUpdate`` / BOM partial
    semantics — fields omitted (``exclude_unset``) are left untouched, an
    explicit empty string clears the description, ``None`` is treated as
    omitted (don't touch). Long descriptions are allowed up to 2000 chars
    — the editor textarea wraps in the column rather than truncating."""

    description: Optional[str] = Field(None, max_length=2000)
    # Issue #261: slicer settings for a model (layer height, infill, …).
    print_settings: Optional[str] = Field(None, max_length=2000)
    # Print details for a model; null clears each one.
    print_qty: Optional[int] = Field(None, ge=1, le=999)
    # A hex value from the colour picker (#ffffff) or a word ("white",
    # "silk gold"). Letters, digits, spaces, # and - only, so it is safe
    # to use as a CSS colour on the page.
    print_colour: Optional[str] = Field(None, max_length=40, pattern=r"^[#A-Za-z0-9 \-]*$")
    filament: Optional[str] = Field(None, max_length=60)


class ModelMissingThumbnail(BaseModel):
    """A 3D model with no thumbnail yet, for the admin backfill (#262)."""

    file_id: int
    project_id: int
    project_title: str
    filename: str
    file_size: int


class MigrationBomCandidate(BaseModel):
    """A project with stored BOM rows, for the editor migration (#273)."""

    project_id: int
    title: str
    author_username: str
    status: str
    content_mode: str
    content_md: str
    rows: list["BOMItemResponse"]


class MigrationBomTable(BaseModel):
    """The text the admin page read, and that text with a generated BOM
    table appended (#273)."""

    expected_content_md: str
    content_md: str


class MigrationSchematic(BaseModel):
    """A project still using the old schematic editor (#273)."""

    project_id: int
    title: str
    author_username: str
    content_mode: str
    updated_at: datetime


class MigrationContent(BaseModel):
    """A project's Markdown, for the open-and-save check (#273)."""

    project_id: int
    title: str
    content_mode: str
    content_md: str
    code_repo_url: Optional[str] = None
    video_count: int = 0


class ImageResponse(BaseModel):
    id: int
    filename: str
    caption: Optional[str]
    sort_order: int
    uploaded_at: datetime
    # Layers graphics: the first render's id, shared by all its renders.
    graphic_id: Optional[int] = None
    superseded_at: Optional[datetime] = None


# --- Moderation schemas ---


class ReportCreate(BaseModel):
    reason: str = Field(..., min_length=5, max_length=1000)


class ReportResponse(BaseModel):
    id: int
    project_id: int
    reporter_username: str
    reason: str
    status: str
    created_at: datetime
    reviewed_at: Optional[datetime] = None
    reviewed_by: Optional[str] = None


class ReportUpdate(BaseModel):
    status: str = Field(..., pattern="^(reviewed|dismissed)$")


class ModerationNoteUpdate(BaseModel):
    moderation_note: Optional[str] = None


class BlockedProjectResponse(BaseModel):
    id: int
    title: str
    author_username: str
    is_blocked: bool
    moderation_note: Optional[str]
    created_at: datetime


# --- Community Makes ("I Made This!") -- issue #107 -----------------------


class MakeCreate(BaseModel):
    notes: Optional[str] = Field(None, max_length=5000)
    modifications: Optional[str] = Field(None, max_length=5000)


class MakeImageResponse(BaseModel):
    id: int
    filename: str
    caption: Optional[str] = None
    sort_order: int
    file_size: int


class MakeResponse(BaseModel):
    id: int
    project_id: int
    user_id: str
    created_at: datetime
    notes: Optional[str] = None
    modifications: Optional[str] = None
    images: list[MakeImageResponse] = Field(default_factory=list)
    hearted_by_author: bool = False
    # Populated only when returning a single make (detail view); harmless
    # when omitted from list responses.
    project_title: Optional[str] = None
    # Issue #106: badges awarded as a side-effect of posting this make.
    newly_awarded_badges: list[EarnedBadgeResponse] = Field(default_factory=list)


# --- Download tracking schemas ---


class DownloadLogResponse(BaseModel):
    """Returned when a download is logged. ``dedup`` is True when the
    request was within the 24h dedup window for the same identity."""

    logged: bool
    dedup: bool


class FileDownloadStats(BaseModel):
    file_id: int
    filename: str
    total: int
    last_7d: int
    last_30d: int


class DailyDownloadCount(BaseModel):
    date: str  # ISO date, YYYY-MM-DD
    count: int


class ProjectDownloadStats(BaseModel):
    project_id: int
    total: int
    last_7d: int
    last_30d: int
    per_file: list[FileDownloadStats] = Field(default_factory=list)
    daily: list[DailyDownloadCount] = Field(default_factory=list)


class PopularProjectItem(BaseModel):
    id: int
    # Issue #152: surface slug so the popular row can emit canonical URLs.
    slug: Optional[str] = None
    title: str
    short_description: Optional[str]
    difficulty: Optional[str]
    estimated_minutes: Optional[int]
    status: str
    author_username: str
    cover_image: Optional[str]
    tags: list[str] = Field(default_factory=list)
    created_at: datetime
    download_count: int = 0


# --- Parts catalog (issue #121) ---


class PartSupplierInput(BaseModel):
    name: Optional[str] = Field(None, max_length=120)
    url: str = Field(..., max_length=2000)
    # Issue #149: ISO 3166-1 alpha-2 country code for the supplier (e.g.
    # ``GB`` for Pimoroni, ``US`` for Adafruit). Optional — NULL means
    # "global / unknown". The pattern enforces exactly two uppercase
    # letters; the dropdown on the edit page only offers a curated list
    # plus "other / unknown" → NULL.
    country_code: Optional[str] = Field(None, pattern=r"^[A-Z]{2}$")
    # Supplier-pricing feature: per-supplier price + currency. NULL means
    # "no price recorded yet" — projects that link a BOM row to this
    # supplier still fall back to the row's own unit_cost in that case.
    # The price feeds every BOM row that points at this supplier via
    # ``ProjectBOMItem.supplier_id``, so editing it auto-propagates.
    unit_cost: Optional[float] = Field(None, ge=0)
    currency_code: Optional[str] = Field(None, pattern=r"^[A-Z]{3}$")
    # Issue #267: a shop, or a technical-information link.
    kind: str = Field("shop", pattern=r"^(shop|datasheet|driver|support|docs)$")


SUPPLIER_KINDS = ("shop", "datasheet", "driver", "support", "docs")


class PartSupplierResponse(BaseModel):
    id: int
    name: Optional[str] = None
    url: str
    last_checked_at: Optional[datetime] = None
    last_status: Optional[str] = None
    # Issue #122 Phase 2: link-health fields. ``is_broken`` is the bool
    # the frontend pivots on for the warning pill; ``last_status_code``
    # and ``consecutive_failures`` are exposed for transparency / debug.
    last_status_code: Optional[int] = None
    is_broken: bool = False
    consecutive_failures: int = 0
    country_code: Optional[str] = None
    # Supplier-pricing feature: live price + currency. Surfaced on the
    # public part page next to each supplier link and as the value that
    # auto-fills BOM rows linked via ``supplier_id``.
    unit_cost: Optional[float] = None
    currency_code: Optional[str] = None
    # Issue #267
    kind: str = "shop"
    unavailable_at: Optional[datetime] = None
    unavailable_note: Optional[str] = None
    unavailable_by: Optional[str] = None
    # The last price recorded for this supplier, for showing greyed out
    # when its link is broken or it's unavailable.
    last_price: Optional[float] = None
    last_price_currency: Optional[str] = None
    last_price_at: Optional[datetime] = None


class SupplierUnavailableBody(BaseModel):
    note: Optional[str] = Field(None, max_length=500)


class PricePoint(BaseModel):
    unit_cost: float
    currency_code: Optional[str] = None
    recorded_at: datetime


class SupplierPriceHistory(BaseModel):
    """One supplier's recorded prices, oldest first (issue #267)."""

    supplier_id: int
    name: Optional[str] = None
    url: str
    points: list[PricePoint] = Field(default_factory=list)


class PartDimensions(BaseModel):
    """A part's physical size in millimetres (Snakie ``dimensions``)."""

    width: float = Field(..., ge=0)
    height: float = Field(..., ge=0)


class PartCreate(BaseModel):
    name: str = Field(..., min_length=2, max_length=200)
    sku: Optional[str] = Field(None, max_length=100)
    mpn: Optional[str] = Field(None, max_length=100)
    description_md: Optional[str] = None
    supplier_url: Optional[str] = Field(None, max_length=2000)
    supplier_name: Optional[str] = Field(None, max_length=120)
    tags: list[str] = Field(default_factory=list)
    # Issue #135: optional taxonomy + family fields at create time.
    category: Optional[str] = Field(None, max_length=60)
    family: Optional[str] = Field(None, max_length=80)
    # Part-hub: optionally link a curated library symbol at create time.
    symbol_id: Optional[int] = None


class PartSubmit(BaseModel):
    """A part submitted from the project editor's "New part" dialog. Any
    signed-in account may send one; it waits (status ``pending``) until an
    admin approves it, visible meanwhile only to the person who sent it and
    on the pages that link to it."""

    name: str = Field(..., min_length=2, max_length=200)
    description_md: Optional[str] = Field(None, max_length=20000)
    category: Optional[str] = Field(None, max_length=60)
    family: Optional[str] = Field(None, max_length=80)
    tags: list[str] = Field(default_factory=list, max_length=20)
    sku: Optional[str] = Field(None, max_length=100)
    mpn: Optional[str] = Field(None, max_length=100)
    manufacturer: Optional[str] = Field(None, max_length=120)
    package: Optional[str] = Field(None, max_length=20)
    voltage: Optional[str] = Field(None, max_length=60)
    datasheet_url: Optional[str] = Field(None, max_length=2000)
    # Shop links (with an optional price) and other links (docs, drivers).
    links: list[PartSupplierInput] = Field(default_factory=list, max_length=10)


class PartShareResponse(BaseModel):
    """A part shared with everyone (sent to review), and the points it earned."""

    part: "PartDetail"
    points_awarded: int = 0
    points_total: int = 0


class PointsAward(BaseModel):
    points: int
    reason: str
    label: str
    ref: Optional[str] = None
    created_at: datetime


class UserPointsResponse(BaseModel):
    """A maker's points: the total and the latest awards."""

    username: str
    total: int
    recent: list[PointsAward] = Field(default_factory=list)


class PartReviewItem(BaseModel):
    """A submitted part in the admin review queue."""

    id: int
    slug: str
    name: str
    status: str
    created_by: str
    created_at: datetime
    description_md: Optional[str] = None
    category: Optional[str] = None
    cover_url: Optional[str] = None
    photo_count: int = 0
    links: list[str] = Field(default_factory=list)
    usage_count: int = 0
    # Its 3-D model and pin map (definition.sockets3d): pins placed on the
    # model of those in its 2-D pinout.
    has_mesh: bool = False
    pins_total: int = 0
    pins_on_model: int = 0


class PinMapReviewItem(BaseModel):
    """A part's 3-D pin map someone saved from a project, for an admin to check."""

    slug: str
    name: str
    status: str
    cover_url: Optional[str] = None
    has_mesh: bool = False
    pins_total: int = 0
    pins_on_model: int = 0
    saved_by: str
    saved_at: datetime


class PartUpdate(BaseModel):
    name: Optional[str] = Field(None, min_length=2, max_length=200)
    sku: Optional[str] = Field(None, max_length=100)
    mpn: Optional[str] = Field(None, max_length=100)
    description_md: Optional[str] = None
    tags: Optional[list[str]] = None
    suppliers: Optional[list[PartSupplierInput]] = None
    change_summary: str = Field(..., min_length=1, max_length=200)
    # Issue #135: optional taxonomy + family fields. Use an explicit empty
    # string to clear; ``None`` means "leave unchanged" (consistent with the
    # other Optional fields above).
    category: Optional[str] = Field(None, max_length=60)
    family: Optional[str] = Field(None, max_length=80)
    # Part-hub: link/unlink a library symbol. Distinguished by presence in
    # ``model_fields_set`` — omit to leave unchanged, send ``null`` to
    # clear the link, send an id to (re)link. (None as the default can't
    # mean "clear" on its own, hence the fields-set check in the router.)
    symbol_id: Optional[int] = None
    # Issue #266: Snakie parts.yml catalogue fields. Present in the body
    # (``model_fields_set``) → set; an empty string or null clears.
    manufacturer: Optional[str] = Field(None, max_length=120)
    package: Optional[str] = Field(None, max_length=20)
    voltage: Optional[str] = Field(None, max_length=60)
    pin_spacing: Optional[float] = Field(None, ge=0, le=100)
    dimensions_mm: Optional[PartDimensions] = None
    datasheet_url: Optional[str] = Field(None, max_length=2000)


class PartSearchResult(BaseModel):
    id: int
    slug: str
    name: str
    sku: Optional[str] = None
    status: str
    usage_count: int
    primary_supplier_url: Optional[str] = None
    # Issue #135: expose category/family on search results so the parts
    # list / autocomplete UIs can show them without a second roundtrip.
    category: Optional[str] = None
    family: Optional[str] = None
    # Render-ready cover (the part's first photo). External URL as-is;
    # uploaded → /api/parts/{slug}/photos/{id}/view (frontend prefixes the
    # API base). Null when the part has no photo — the list renderer falls
    # back to a neutral icon tile so row height stays uniform.
    cover_url: Optional[str] = None


class PartCatalogEntry(BaseModel):
    """One card on the visual parts catalog (``GET /api/parts/_catalog``,
    issue #265): enough to shelve, filter and draw it."""

    id: int
    slug: str
    name: str
    sku: Optional[str] = None
    mpn: Optional[str] = None
    category: Optional[str] = None
    family: Optional[str] = None
    manufacturer: Optional[str] = None
    tags: list[str] = Field(default_factory=list)
    status: str
    usage_count: int = 0
    cover_url: Optional[str] = None
    has_price: bool = False
    # How complete the part is, for the catalog's quality marks and the
    # wiring workspace's "a more complete part" suggestions: a 3-D model,
    # pins in its pinout (and how many are placed on the model), and a
    # curated wiring picture (the definition's photo_id, or Snakie's cut-out).
    has_mesh: bool = False
    pin_count: int = 0
    pins_on_model: int = 0
    curated_photo: bool = False


class PartResolveResult(BaseModel):
    """One name looked up by ``GET /api/parts/_resolve`` (issue #263)."""

    name: str
    slug: Optional[str] = None
    part_name: Optional[str] = None
    cover_url: Optional[str] = None


class PartRevisionSummary(BaseModel):
    id: int
    author: str
    created_at: datetime
    change_summary: str


class PartRevisionDetail(BaseModel):
    id: int
    author: str
    created_at: datetime
    change_summary: str
    name: str
    sku: Optional[str] = None
    mpn: Optional[str] = None
    description_md: Optional[str] = None
    tags: list[str] = Field(default_factory=list)
    suppliers: list[PartSupplierInput] = Field(default_factory=list)
    category: Optional[str] = None
    family: Optional[str] = None
    # Part-hub: the symbol link as it stood at this revision (for rollback).
    symbol_id: Optional[int] = None
    # Issue #266: Snakie parts.yml fields. ``definition`` is the Snakie
    # PartDefinition (headers of pins, geometry, electrical model).
    manufacturer: Optional[str] = None
    package: Optional[str] = None
    voltage: Optional[str] = None
    pin_spacing: Optional[float] = None
    dimensions_mm: Optional[dict] = None
    definition: Optional[dict] = None
    datasheet_url: Optional[str] = None


class PartRelatedRef(BaseModel):
    """Minimal reference to another part (issue #135).

    Used for the "Related parts" + "Same family" lists on the detail view.
    """

    id: int
    slug: str
    name: str
    sku: Optional[str] = None
    status: str
    category: Optional[str] = None
    family: Optional[str] = None


class PartSymbolRef(BaseModel):
    """Minimal reference to a part's linked library symbol (part-hub).

    Carries just enough for the Symbol tab to render a label + deep-link
    into the symbol designer without a second roundtrip. ``current_revision_id``
    lets the UI show which version is current (full diagram-level pinning
    is a later phase). ``symbol_data`` is the JSON the canvas renders.
    """

    id: int
    name: str
    category: str
    ref_des_prefix: str
    current_revision_id: Optional[int] = None
    symbol_data: Optional[str] = None


class PartRelationCreate(BaseModel):
    """Body for ``POST /api/parts/{slug}/relations`` (issue #135).

    Identify the other part by slug (the UI deals in slugs) — the server
    resolves to an id and writes the canonical ordered pair.
    """

    related_slug: str = Field(..., min_length=1, max_length=120)


# --- User follows (issue #140) ---


class FollowToggleResponse(BaseModel):
    """Returned by POST/DELETE /api/users/{username}/follow."""

    follower: str
    followee: str
    following: bool


class FollowCountResponse(BaseModel):
    username: str
    count: int


class FollowingListResponse(BaseModel):
    """Returned by GET /api/users/me/following."""

    follower: str
    following: list[str] = Field(default_factory=list)


# --- User badges (issue #140) ---
#
# Badges are computed on-the-fly from existing data — we do not persist
# any earned-badge state. The catalog below is fixed; if you change the
# rules, bump the catalog version so older browsers' caches refresh.


class BadgeResponse(BaseModel):
    key: str
    name: str
    description: str
    icon: str  # Font Awesome class fragment, e.g. "fa-rocket"
    color: str = "primary"  # Bootstrap colour token


class UserBadgesResponse(BaseModel):
    username: str
    badges: list[BadgeResponse] = Field(default_factory=list)


# --- User profiles (issue #111) ---
#
# Public profile shape. ``stats`` is an aggregated snapshot of the user's
# activity. All fields are nullable / default-zero so the renderer can
# rely on the schema staying consistent for users who haven't edited
# their profile.


class UserSocialLinks(BaseModel):
    github: Optional[str] = None
    twitter: Optional[str] = None
    youtube: Optional[str] = None
    mastodon: Optional[str] = None


class UserProfileStats(BaseModel):
    projects: int = 0
    makes: int = 0
    downloads: int = 0
    likes: int = 0
    followers: int = 0
    following: int = 0


class UserProfileResponse(BaseModel):
    username: str
    avatar_url: Optional[str] = None
    bio: Optional[str] = None
    location: Optional[str] = None
    website_url: Optional[str] = None
    social_links: UserSocialLinks = Field(default_factory=UserSocialLinks)
    joined_at: Optional[datetime] = None
    featured_badge_slugs: list[str] = Field(default_factory=list)
    stats: UserProfileStats = Field(default_factory=UserProfileStats)
    # Issue #150: ISO 4217 code or None ("auto-detect / show native").
    preferred_currency: Optional[str] = Field(None, pattern=r"^[A-Z]{3}$")
    # The owner's pinned projects, as cards, in their chosen order. Only
    # public projects are included, so the list can be shorter than
    # ``pinned_project_ids``.
    pinned_project_ids: list[int] = Field(default_factory=list)
    pinned: list[ProjectListItem] = Field(default_factory=list)
    # How many public projects were made with each suite app, for the
    # profile's "Builds with" chips: {"snakie": 7, "bettercad": 3}.
    builds_with: dict[str, int] = Field(default_factory=dict)


class UserProfileUpdate(BaseModel):
    """PUT body for ``/api/users/me/profile``.

    Length / shape validation enforced server-side mirrors the client-side
    checks in ``profile-edit.js``. URL fields must be empty or
    ``http(s)://…`` — we validate in the route (not via ``HttpUrl``) so
    callers can clear a field by sending an empty string.
    """

    bio: Optional[str] = Field(None, max_length=500)
    location: Optional[str] = Field(None, max_length=120)
    website_url: Optional[str] = Field(None, max_length=200)
    social_links: Optional[UserSocialLinks] = None
    featured_badge_slugs: Optional[list[str]] = Field(None, max_length=3)
    # Issue #150: preferred display currency. ``None`` means "clear"
    # (back to auto-detect). Must be a 3-letter ISO 4217 alpha code.
    # The route validates the value is in the supported allow-list.
    preferred_currency: Optional[str] = Field(None, pattern=r"^[A-Z]{3}$")
    # Up to 3 of the caller's own public project ids; [] clears.
    pinned_project_ids: Optional[list[int]] = Field(None, max_length=3)


class UserActivityItem(BaseModel):
    id: int
    kind: str
    subject_id: Optional[int] = None
    subject_title: Optional[str] = None
    subject_url: Optional[str] = None
    created_at: datetime


class UserActivityResponse(BaseModel):
    username: str
    items: list[UserActivityItem] = Field(default_factory=list)
    limit: int
    offset: int


class FeedItem(UserActivityItem):
    """An activity row in the caller's following feed: whose it is too."""

    username: str


class FeedResponse(BaseModel):
    items: list[FeedItem] = Field(default_factory=list)
    limit: int
    offset: int


class UserListItem(BaseModel):
    """A single user in a followers / following list."""

    username: str


class UserListResponse(BaseModel):
    username: str
    users: list[UserListItem] = Field(default_factory=list)
    total: int
    limit: int
    offset: int


class FollowCheckResponse(BaseModel):
    """Returned by GET /api/users/me/follows/{username}."""

    following: bool


class PartDetail(BaseModel):
    id: int
    slug: str
    name: str
    sku: Optional[str] = None
    mpn: Optional[str] = None
    description_md: Optional[str] = None
    tags: list[str] = Field(default_factory=list)
    status: str
    created_by: str
    created_at: datetime
    updated_at: datetime
    current_revision_id: Optional[int] = None
    usage_count: int
    suppliers: list[PartSupplierResponse] = Field(default_factory=list)
    recent_revisions: list[PartRevisionSummary] = Field(default_factory=list)
    # Issue #135
    category: Optional[str] = None
    family: Optional[str] = None
    related_parts: list[PartRelatedRef] = Field(default_factory=list)
    family_parts: list[PartRelatedRef] = Field(default_factory=list)
    # Issue #122 Phase 2: auto-verify lifecycle fields.
    verified_at: Optional[datetime] = None
    verified_signals: int = 0
    # Part-hub: linked library symbol (null when none). ``symbol_id`` is the
    # raw FK; ``symbol`` is the resolved summary for rendering the Symbol tab.
    symbol_id: Optional[int] = None
    symbol: Optional[PartSymbolRef] = None
    # Part-hub: photo gallery (ordered by sort_order). Empty when the part
    # has no photos — the view shows the empty state.
    photos: list["PartPhotoResponse"] = Field(default_factory=list)
    # Issue #266: Snakie parts.yml fields. ``definition`` is the Snakie
    # PartDefinition (headers of pins, geometry, electrical model).
    manufacturer: Optional[str] = None
    package: Optional[str] = None
    voltage: Optional[str] = None
    pin_spacing: Optional[float] = None
    dimensions_mm: Optional[dict] = None
    definition: Optional[dict] = None
    datasheet_url: Optional[str] = None
    # Set when the part has a 3D mesh (served at /api/parts/{slug}/mesh).
    has_mesh: bool = False
    # The model's file type (stl / glb / obj), so a page knows how to show it.
    mesh_format: Optional[str] = None


# --- Part photos (part-hub gallery) --------------------------------------


class PartPhotoResponse(BaseModel):
    """One photo in a part's gallery. ``url`` is ready to drop into an
    <img src>: the /view route for uploads, or the external URL for links."""

    id: int
    title: Optional[str] = None
    url: str
    is_external: bool
    sort_order: int = 0
    created_by: str
    created_at: datetime
    # Issue #266: image credit. ``needs_review`` when the source is known
    # but its licence isn't (e.g. imported from the Snakie library).
    source: Optional[str] = None
    licence: Optional[str] = None
    needs_review: bool = False


class PartPhotoLinkCreate(BaseModel):
    """Body for linking an off-site image (POST …/photos/link)."""

    external_url: str = Field(..., min_length=4, max_length=2000)
    title: Optional[str] = Field(None, max_length=200)


# Issue #266: the terms an image is used on. ``permission-granted:<who>``
# for a supplier that gave permission, ``cc-by`` for Creative Commons
# Attribution, ``own`` for the uploader's own photo.
PHOTO_LICENCES = (
    "permission-granted:adafruit",
    "permission-granted:pimoroni",
    "permission-granted:digikey",
    "cc-by",
    "own",
)


class PartPhotoReview(BaseModel):
    """A photo whose licence needs confirming (admin parts page, #266)."""

    id: int
    part_slug: str
    part_name: str
    source: str
    url: str
    is_external: bool


class PartPhotoUpdate(BaseModel):
    """Edit a photo's title, position and credit (PUT …/photos/{id})."""

    title: Optional[str] = Field(None, max_length=200)
    sort_order: Optional[int] = None
    # Present in the body → set; "" clears.
    source: Optional[str] = Field(None, max_length=200)
    licence: Optional[str] = Field(None, max_length=60)

    @field_validator("licence")
    @classmethod
    def _known_licence(cls, v: Optional[str]) -> Optional[str]:
        if v and v not in PHOTO_LICENCES:
            raise ValueError("licence must be one of " + ", ".join(PHOTO_LICENCES))
        return v


# Resolve PartDetail's forward reference to PartPhotoResponse (defined above).
PartDetail.model_rebuild()
PartShareResponse.model_rebuild()


# --- Parts talk pages (issue #122 Phase 2) -------------------------------


class PartTalkThreadCreate(BaseModel):
    """Body for ``POST /api/parts/{slug}/talk``.

    The opening post is written atomically with the thread so the API can
    enforce "every thread has at least one post" without a follow-up call.
    """

    title: str = Field(..., min_length=3, max_length=200)
    opening_post_content_md: str = Field(..., min_length=1, max_length=4000)


class PartTalkPostCreate(BaseModel):
    """Body for ``POST /api/parts/{slug}/talk/{thread_id}/posts``."""

    content_md: str = Field(..., min_length=1, max_length=4000)


class PartTalkPostUpdate(BaseModel):
    """Body for ``PATCH …/posts/{post_id}`` — edit content only."""

    content_md: str = Field(..., min_length=1, max_length=4000)


class PartTalkThreadUpdate(BaseModel):
    """Body for ``PATCH …/talk/{thread_id}`` — toggle closed state."""

    closed: bool


class PartTalkPostResponse(BaseModel):
    id: int
    thread_id: int
    author_username: str
    content_md: str
    created_at: datetime
    edited_at: Optional[datetime] = None


class PartTalkThreadSummary(BaseModel):
    """One row in the listing on ``/api/parts/{slug}/talk``."""

    id: int
    title: str
    created_by: str
    created_at: datetime
    updated_at: datetime
    closed: bool = False
    post_count: int = 0
    last_poster: Optional[str] = None


class PartTalkThreadDetail(BaseModel):
    """Full thread + all posts in created_at order."""

    id: int
    part_id: int
    part_slug: str
    title: str
    created_by: str
    created_at: datetime
    updated_at: datetime
    closed: bool = False
    closed_by: Optional[str] = None
    closed_at: Optional[datetime] = None
    posts: list[PartTalkPostResponse] = Field(default_factory=list)


# --- Parts moderation (issue #123, Phase 3) ------------------------------


PART_REPORT_REASONS = ("spam", "wrong", "pinout", "duplicate", "other")
PART_REPORT_RESOLUTIONS = ("accepted", "dismissed")
PART_MERGE_VOTES = ("approve", "reject")


class PartReportCreate(BaseModel):
    """Body of POST /api/parts/{slug}/report."""

    reason: str = Field(..., pattern=r"^(spam|wrong|pinout|duplicate|other)$")
    note: Optional[str] = Field(None, max_length=500)


class PartReportPartRef(BaseModel):
    """Minimal part reference embedded in admin queue rows."""

    id: int
    slug: str
    name: str
    status: str


class PartReportResponse(BaseModel):
    id: int
    part_id: int
    reporter_username: str
    reason: str
    note: Optional[str] = None
    created_at: datetime
    resolved_at: Optional[datetime] = None
    resolved_by: Optional[str] = None
    resolution: Optional[str] = None
    # Embedded for admin queue rendering — None on the user-facing
    # ``POST /report`` reply since the caller already knows the part.
    part: Optional[PartReportPartRef] = None


class PartReportListResponse(BaseModel):
    items: list[PartReportResponse] = Field(default_factory=list)
    total: int = 0


class PartReportResolve(BaseModel):
    """Body of PATCH /api/admin/parts/reports/{id}."""

    resolution: str = Field(..., pattern=r"^(accepted|dismissed)$")


class PartMergeProposalCreate(BaseModel):
    """Body of POST /api/parts/{slug}/merge-proposal."""

    target_slug: str = Field(..., min_length=1, max_length=120)
    rationale: str = Field(..., min_length=10, max_length=2000)


class PartMergePartRef(BaseModel):
    """Embedded source/target on a proposal."""

    id: int
    slug: str
    name: str
    status: str


class PartMergeProposalResponse(BaseModel):
    id: int
    proposer_username: str
    rationale: str
    created_at: datetime
    resolved_at: Optional[datetime] = None
    outcome: Optional[str] = None
    source: PartMergePartRef
    target: PartMergePartRef
    approves: int = 0
    rejects: int = 0


class PartMergeProposalListResponse(BaseModel):
    items: list[PartMergeProposalResponse] = Field(default_factory=list)
    total: int = 0


class PartMergeVoteCreate(BaseModel):
    """Body of POST /api/parts/merge-proposals/{id}/vote."""

    vote: str = Field(..., pattern=r"^(approve|reject)$")


class PartMergeVoteResponse(BaseModel):
    proposal_id: int
    voter_username: str
    vote: str
    approves: int
    rejects: int
    # When auto-merge fires on this vote, the proposal flips to
    # ``outcome=merged`` and we surface that in the response so the UI can
    # show a "merged!" toast without polling.
    outcome: Optional[str] = None
    resolved_at: Optional[datetime] = None


# --- Featured projects + staff picks (issue #115) ------------------------


class FeatureProjectRequest(BaseModel):
    """Body for ``POST /api/admin/projects/{id}/feature``.

    ``note`` is the editor's reason for featuring (e.g. "Beautifully
    documented servo walker build"). The 200-char cap matches
    ``Project.featured_note``; longer notes are rejected by both pydantic
    here and SQLAlchemy at insert time.
    """

    note: Optional[str] = Field(None, max_length=200)


class FeaturedProjectResponse(BaseModel):
    """Returned by ``GET /api/projects/featured`` and the admin toggle.

    Same shape as :class:`ProjectListItem` so the hub can render a
    featured carousel using the same card template, plus the editorial
    metadata. ``featured_at`` is when the admin promoted the project so
    callers can sort "newest featured first".
    """

    id: int
    # Issue #152: surface slug so the featured carousel can emit canonical
    # /projects/<owner>/<slug> URLs.
    slug: Optional[str] = None
    title: str
    short_description: Optional[str] = None
    difficulty: Optional[str] = None
    estimated_minutes: Optional[int] = None
    status: str
    author_username: str
    cover_image: Optional[str] = None
    tags: list[str] = Field(default_factory=list)
    created_at: datetime
    is_featured: bool = True
    featured_at: Optional[datetime] = None
    featured_by: Optional[str] = None
    featured_note: Optional[str] = None
    # Suite apps the project was made with ("snakie", "bettercad").
    made_with: list[str] = Field(default_factory=list)


class StaffPickCreate(BaseModel):
    title: str = Field(..., min_length=3, max_length=200)
    description: Optional[str] = Field(None, max_length=500)
    period_start: Optional[date] = None
    period_end: Optional[date] = None
    cover_image_url: Optional[str] = Field(None, max_length=2000)
    is_published: bool = False


class StaffPickUpdate(BaseModel):
    title: Optional[str] = Field(None, min_length=3, max_length=200)
    description: Optional[str] = Field(None, max_length=500)
    period_start: Optional[date] = None
    period_end: Optional[date] = None
    cover_image_url: Optional[str] = Field(None, max_length=2000)
    is_published: Optional[bool] = None


class StaffPickItemCreate(BaseModel):
    project_id: int
    editor_note: Optional[str] = Field(None, max_length=300)
    order_index: Optional[int] = Field(None, ge=0)


class StaffPickItemUpdate(BaseModel):
    editor_note: Optional[str] = Field(None, max_length=300)
    order_index: Optional[int] = Field(None, ge=0)


class StaffPickProjectRef(BaseModel):
    """Minimal project reference embedded inside a staff pick item."""

    id: int
    # Issue #152: include slug so the staff-pick page can link to
    # /projects/<owner>/<slug> instead of /projects/view.html?id=.
    slug: Optional[str] = None
    title: str
    short_description: Optional[str] = None
    author_username: str
    cover_image: Optional[str] = None
    difficulty: Optional[str] = None
    status: str
    is_featured: bool = False


class StaffPickItemResponse(BaseModel):
    """An entry in a staff pick. ``project`` is denormalised so the public
    page can render the card without a second round-trip per item."""

    id: int
    project_id: int
    editor_note: Optional[str] = None
    order_index: int
    project: Optional[StaffPickProjectRef] = None


class StaffPickResponse(BaseModel):
    id: int
    title: str
    description: Optional[str] = None
    period_start: Optional[date] = None
    period_end: Optional[date] = None
    created_by: str
    created_at: datetime
    is_published: bool
    cover_image_url: Optional[str] = None
    item_count: int = 0


class StaffPickDetail(StaffPickResponse):
    """Single-pick view that also embeds the ordered list of items."""

    items: list[StaffPickItemResponse] = Field(default_factory=list)


# --- Feedback (issue #138) -----------------------------------------------
#
# Schemas for the feedback API. The widget POSTs the create payload as
# JSON when there's no screenshot, or as multipart/form-data when there
# is — the router accepts both shapes and folds them into
# :class:`FeedbackCreate` before validation. The admin response shape
# matches what the inbox UI already renders (see
# web/admin/feedback.html and web/feedback/API_SPEC.md).


FEEDBACK_SENTIMENTS = ("love", "like", "issue", "idea")
FEEDBACK_STATUSES = ("unread", "read", "archived")


class FeedbackCreate(BaseModel):
    """Body of POST /api/feedback (JSON variant).

    Identity fields (``user_id``, ``username``) are intentionally
    absent here — the router resolves them from the auth dependency so
    a client can't impersonate another user by spoofing the body.
    """

    sentiment: str = Field(..., pattern=r"^(love|like|issue|idea)$")
    # Larger cap so a Snakie bug report can carry its diagnostics block + the
    # (opt-in) console output. The DB column is Text; the website widget still
    # caps its textarea client-side, so this doesn't change widget behaviour.
    message: str = Field(..., min_length=10, max_length=20000)
    # Email is opt-in; Pydantic's EmailStr would force a dependency on
    # email-validator, so we keep it loose and validate the shape in the
    # router (the widget already checks client-side).
    email: Optional[str] = Field(None, max_length=320)
    page_url: str = Field(..., min_length=1, max_length=2048)
    referrer: Optional[str] = Field(None, max_length=2048)
    user_agent: Optional[str] = Field(None, max_length=500)
    viewport: Optional[str] = Field(None, max_length=40)


class FeedbackCreateResponse(BaseModel):
    """Minimal 201 payload — the widget only needs id+timestamp."""

    id: int
    status: str
    created_at: datetime


class FeedbackResponse(BaseModel):
    """Full row shape returned to admins."""

    id: int
    sentiment: str
    message: str
    email: Optional[str] = None
    username: str
    user_id: str
    status: str
    page_url: str
    referrer: Optional[str] = None
    user_agent: Optional[str] = None
    viewport: Optional[str] = None
    screenshot_url: Optional[str] = None
    read_at: Optional[datetime] = None
    read_by_user_id: Optional[str] = None
    admin_notes: Optional[str] = None
    created_at: datetime
    updated_at: datetime


class FeedbackListResponse(BaseModel):
    """Paginated list returned by GET /api/admin/feedback."""

    items: list[FeedbackResponse] = Field(default_factory=list)
    total: int = 0


class FeedbackUpdateStatus(BaseModel):
    """Body of PATCH /api/admin/feedback/{id}.

    Both fields are optional so the caller can update the status, the notes, or
    both. Only fields actually present in the request body are applied (the
    router inspects ``model_fields_set``), so PATCHing ``{"admin_notes": null}``
    clears the notes while omitting the key leaves them untouched.
    """

    status: Optional[str] = Field(default=None, pattern=r"^(unread|read|archived)$")
    admin_notes: Optional[str] = Field(default=None, max_length=20000)


class FeedbackCountsResponse(BaseModel):
    """Header strip for the admin inbox."""

    total: int = 0
    unread: int = 0
    read: int = 0
    archived: int = 0
    by_sentiment: dict[str, int] = Field(
        default_factory=lambda: {"love": 0, "like": 0, "issue": 0, "idea": 0}
    )


class StorageUsage(BaseModel):
    """A project's storage use against its limit (bytes; files as stored)."""

    used: int
    limit: int
    max_file_size: int


# --- Imports from other apps (BetterCad build steps) ---


class ImportResponse(BaseModel):
    id: int
    project_id: int
    source: str
    status: str
    title: str
    steps: int
    pictures: int = 0
    files: int = 0
    model_url: Optional[str] = None
    created_at: datetime
    applied_at: Optional[datetime] = None
    # An earlier import from the same app was brought in: this one updates it.
    is_update: bool = False


class ImportApply(BaseModel):
    # The editor's text as it stands; the section is put into it.
    content_md: Optional[str] = None


class ImportApplied(BaseModel):
    content_md: str
    import_: ImportResponse = Field(..., alias="import")
    pictures: int
    files: int
    # Parts put into the project's 3D model (its STLs).
    parts: int = 0

    model_config = {"populate_by_name": True}
