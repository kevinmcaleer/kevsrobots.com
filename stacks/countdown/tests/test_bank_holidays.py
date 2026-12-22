from __future__ import annotations

from datetime import date

import pytest

from countdown_service.bank_holidays import BankHolidays, parse_feed, rule_holidays


def _dates(*values: str) -> set[date]:
    return {date.fromisoformat(value) for value in values}


# Dates as published on https://www.gov.uk/bank-holidays
def test_england_and_wales_2026() -> None:
    assert rule_holidays("england-and-wales", 2026) == _dates(
        "2026-01-01", "2026-04-03", "2026-04-06", "2026-05-04",
        "2026-05-25", "2026-08-31", "2026-12-25", "2026-12-28",
    )


def test_england_and_wales_2027_christmas_on_saturday() -> None:
    assert rule_holidays("england-and-wales", 2027) == _dates(
        "2027-01-01", "2027-03-26", "2027-03-29", "2027-05-03",
        "2027-05-31", "2027-08-30", "2027-12-27", "2027-12-28",
    )


def test_christmas_on_sunday_moves_to_tuesday() -> None:
    days = rule_holidays("england-and-wales", 2022)
    assert _dates("2022-12-26", "2022-12-27") <= days
    assert date(2022, 12, 25) not in days


def test_scotland_2027() -> None:
    assert rule_holidays("scotland", 2027) == _dates(
        "2027-01-01", "2027-01-04", "2027-03-26", "2027-05-03",
        "2027-05-31", "2027-08-02", "2027-11-30", "2027-12-27",
        "2027-12-28",
    )


def test_scotland_new_year_on_saturday() -> None:
    days = rule_holidays("scotland", 2022)
    assert _dates("2022-01-03", "2022-01-04") <= days


def test_northern_ireland_2026() -> None:
    assert rule_holidays("northern-ireland", 2026) == _dates(
        "2026-01-01", "2026-03-17", "2026-04-03", "2026-04-06",
        "2026-05-04", "2026-05-25", "2026-07-13", "2026-08-31",
        "2026-12-25", "2026-12-28",
    )


def test_parse_feed_skips_bad_entries() -> None:
    feed = parse_feed(
        {
            "england-and-wales": {
                "events": [
                    {"title": "Coronation", "date": "2023-05-08"},
                    {"title": "Broken", "date": "not a date"},
                    {"title": "Missing"},
                ]
            },
            "scotland": "nope",
        }
    )
    assert feed == {"england-and-wales": {2023: {date(2023, 5, 8)}}}


@pytest.mark.asyncio
async def test_feed_years_win_and_rules_fill_the_rest() -> None:
    holidays = BankHolidays(url=None)
    holidays._feed = {"england-and-wales": {2023: {date(2023, 5, 8)}}}

    days = await holidays.between(
        "england-and-wales", date(2023, 5, 1), date(2024, 1, 1)
    )

    # 2023 comes from the feed alone; 2024 from the rules.
    assert days == [date(2023, 5, 8), date(2024, 1, 1)]
