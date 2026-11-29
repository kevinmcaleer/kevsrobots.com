"""Points for helping the community.

A maker earns points when a part they added to their own project is
shared with everyone (it then goes to review), and more when it passes
review and joins the catalog. Each award is a row in ``user_points``;
``(user, reason, ref)`` is unique, so sharing, un-sharing and sharing
again never pays twice.
"""

from __future__ import annotations

from typing import Optional

from sqlalchemy import func, select
from sqlalchemy.exc import IntegrityError
from sqlalchemy.ext.asyncio import AsyncSession

from .models import UserPoints

# What each thing is worth. Most of it comes when the part passes review,
# so sharing parts nobody needs doesn't pay.
POINTS = {
    "part_shared": 10,
    "part_approved": 40,
}

REASON_LABELS = {
    "part_shared": "Shared a part with everyone",
    "part_approved": "A part you shared joined the catalog",
}


async def award(session: AsyncSession, user: str, reason: str, ref: str = "") -> int:
    """Gives ``user`` the points for ``reason`` (about ``ref``, a part's
    slug say), once. Returns the points given: 0 when they already had
    them. Flushes, but leaves committing to the caller."""
    points = POINTS[reason]
    had = await session.scalar(
        select(UserPoints.id).where(UserPoints.user_id == user, UserPoints.reason == reason, UserPoints.ref == ref)
    )
    if had is not None:
        return 0
    try:
        async with session.begin_nested():
            session.add(UserPoints(user_id=user, points=points, reason=reason, ref=ref))
    except IntegrityError:
        return 0
    return points


async def total(session: AsyncSession, user: str) -> int:
    return int(await session.scalar(select(func.coalesce(func.sum(UserPoints.points), 0)).where(UserPoints.user_id == user)) or 0)


async def recent(session: AsyncSession, user: str, limit: int = 20) -> list[dict]:
    rows = (
        await session.scalars(
            select(UserPoints).where(UserPoints.user_id == user).order_by(UserPoints.created_at.desc(), UserPoints.id.desc()).limit(limit)
        )
    ).all()
    return [
        {"points": r.points, "reason": r.reason, "label": REASON_LABELS.get(r.reason, r.reason), "ref": r.ref or None, "created_at": r.created_at}
        for r in rows
    ]


def label(reason: str) -> Optional[str]:
    return REASON_LABELS.get(reason)
