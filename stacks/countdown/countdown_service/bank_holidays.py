"""UK bank holidays, for counting working days.

GOV.UK publishes the official list (https://www.gov.uk/bank-holidays.json),
but only for the current year and the next one or two. A retirement can be
years away, so every year the feed does not cover is filled in from the
standing rules below. The feed wins where it has a year, because it also
carries one-off changes such as a coronation or a moved May holiday.
"""

from __future__ import annotations

import logging
import time
from datetime import date, timedelta

import httpx

log = logging.getLogger(__name__)

GOV_UK_URL = "https://www.gov.uk/bank-holidays.json"
REGIONS = ("england-and-wales", "scotland", "northern-ireland")
_FEED_TTL_SECONDS = 24 * 60 * 60
_RETRY_SECONDS = 60 * 60

_MON, _SAT, _SUN = 0, 5, 6


def _easter_sunday(year: int) -> date:
    """Gregorian Easter (anonymous Gregorian algorithm)."""
    a = year % 19
    b, c = divmod(year, 100)
    d, e = divmod(b, 4)
    f = (b + 8) // 25
    g = (b - f + 1) // 3
    h = (19 * a + b - d - g + 15) % 30
    i, k = divmod(c, 4)
    l = (32 + 2 * e + 2 * i - h - k) % 7
    m = (a + 11 * h + 22 * l) // 451
    month, day = divmod(h + l - 7 * m + 114, 31)
    return date(year, month, day + 1)


def _first_monday(year: int, month: int) -> date:
    first = date(year, month, 1)
    return first + timedelta(days=(_MON - first.weekday()) % 7)


def _last_monday(year: int, month: int) -> date:
    next_month = date(year + month // 12, month % 12 + 1, 1)
    last = next_month - timedelta(days=1)
    return last - timedelta(days=(last.weekday() - _MON) % 7)


def _substitute(day: date) -> date:
    """A fixed-date holiday on a weekend moves to the following Monday."""
    if day.weekday() == _SAT:
        return day + timedelta(days=2)
    if day.weekday() == _SUN:
        return day + timedelta(days=1)
    return day


def _pair(first: date) -> list[date]:
    """Two consecutive fixed-date holidays (Christmas and Boxing Day, or
    1 and 2 January in Scotland): each one on a weekend takes the next
    weekday the other has not already taken."""
    second = first + timedelta(days=1)
    taken: list[date] = []
    for day in (first, second):
        if day.weekday() < _SAT:
            taken.append(day)
    for day in (first, second):
        if day.weekday() >= _SAT:
            moved = max([second, *taken]) + timedelta(days=1)
            while moved.weekday() >= _SAT:
                moved += timedelta(days=1)
            taken.append(moved)
    return sorted(taken)


def rule_holidays(region: str, year: int) -> set[date]:
    """Bank holidays from the standing rules, without one-off changes."""
    easter = _easter_sunday(year)
    days = {
        easter - timedelta(days=2),  # Good Friday
        _first_monday(year, 5),  # Early May bank holiday
        _last_monday(year, 5),  # Spring bank holiday
        *_pair(date(year, 12, 25)),  # Christmas Day and Boxing Day
    }
    if region == "scotland":
        days.update(_pair(date(year, 1, 1)))  # New Year's Day and 2 January
        days.add(_first_monday(year, 8))  # Summer bank holiday
        days.add(_substitute(date(year, 11, 30)))  # St Andrew's Day
    else:
        days.add(_substitute(date(year, 1, 1)))  # New Year's Day
        days.add(easter + timedelta(days=1))  # Easter Monday
        days.add(_last_monday(year, 8))  # Summer bank holiday
        if region == "northern-ireland":
            days.add(_substitute(date(year, 3, 17)))  # St Patrick's Day
            days.add(_substitute(date(year, 7, 12)))  # Battle of the Boyne
    return days


def parse_feed(payload: object) -> dict[str, dict[int, set[date]]]:
    """GOV.UK's JSON as {region: {year: dates}}; anything malformed is skipped."""
    result: dict[str, dict[int, set[date]]] = {}
    if not isinstance(payload, dict):
        return result
    for region in REGIONS:
        division = payload.get(region)
        events = division.get("events") if isinstance(division, dict) else None
        if not isinstance(events, list):
            continue
        years: dict[int, set[date]] = {}
        for event in events:
            try:
                day = date.fromisoformat(event["date"])
            except (KeyError, TypeError, ValueError):
                continue
            years.setdefault(day.year, set()).add(day)
        result[region] = years
    return result


class BankHolidays:
    """Merges the GOV.UK feed (cached for a day) with the standing rules."""

    def __init__(self, url: str | None = GOV_UK_URL) -> None:
        self._url = url
        self._feed: dict[str, dict[int, set[date]]] = {}
        self._next_fetch = 0.0

    async def _refresh(self) -> None:
        if not self._url or time.monotonic() < self._next_fetch:
            return
        try:
            async with httpx.AsyncClient(timeout=5) as client:
                response = await client.get(self._url)
                response.raise_for_status()
            feed = parse_feed(response.json())
        except (httpx.HTTPError, ValueError) as error:
            log.warning("GOV.UK bank holidays unavailable: %s", error)
            self._next_fetch = time.monotonic() + _RETRY_SECONDS
            return
        if feed:
            self._feed = feed
        self._next_fetch = time.monotonic() + _FEED_TTL_SECONDS

    async def between(self, region: str, start: date, end: date) -> list[date]:
        """Bank holidays from start to end, both included, in date order."""
        await self._refresh()
        feed_years = self._feed.get(region, {})
        days: set[date] = set()
        for year in range(start.year, end.year + 1):
            days.update(feed_years.get(year) or rule_holidays(region, year))
        return sorted(day for day in days if start <= day <= end)
