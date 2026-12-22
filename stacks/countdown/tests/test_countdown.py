from __future__ import annotations

import pytest


@pytest.mark.asyncio
async def test_health(client) -> None:
    response = await client.get("/health")

    assert response.status_code == 200
    assert response.text == "ok"


@pytest.mark.asyncio
async def test_creator_page_renders(client) -> None:
    response = await client.get("/")

    assert response.status_code == 200
    assert "Make every second count." in response.text
    assert "Share or embed" in response.text
    assert "frame-ancestors *" in response.headers["content-security-policy"]


@pytest.mark.asyncio
async def test_shared_countdown_is_rendered_safely(client) -> None:
    response = await client.get(
        "/",
        params={
            "at": "2030-01-02T15:04:00+00:00",
            "description": 'Robot launch "day"',
            "image": "https://example.com/robot.jpg",
        },
    )

    assert response.status_code == 200
    assert 'data-at="2030-01-02T15:04:00+00:00"' in response.text
    assert "Robot launch &#34;day&#34;" in response.text
    assert "https://example.com/robot.jpg" in response.text
    assert response.headers["cache-control"] == "no-store, max-age=0"


@pytest.mark.asyncio
async def test_date_only_countdown_mode_is_rendered(client) -> None:
    response = await client.get(
        "/",
        params={
            "at": "2030-01-02T00:00:00+00:00",
            "date_only": "1",
        },
    )

    assert response.status_code == 200
    assert 'data-date-only="true"' in response.text


@pytest.mark.asyncio
async def test_iso_date_infers_date_only_mode(client) -> None:
    response = await client.get(
        "/",
        params={
            "at": "2026-10-31",
            "description": "Halloween",
        },
    )

    assert response.status_code == 200
    assert 'data-at="2026-10-31"' in response.text
    assert 'data-date-only="true"' in response.text
    assert "shared countdown date is invalid" not in response.text


@pytest.mark.asyncio
async def test_invalid_timestamp_returns_creator_with_error(client) -> None:
    response = await client.get("/", params={"at": "tomorrow"})

    assert response.status_code == 200
    assert 'data-at=""' in response.text
    assert "shared countdown date is invalid" in response.text


@pytest.mark.asyncio
async def test_unsafe_image_scheme_is_rejected(client) -> None:
    response = await client.get(
        "/",
        params={
            "at": "2030-01-02T15:04:00+00:00",
            "image": "javascript:alert(1)",
        },
    )

    assert response.status_code == 200
    assert 'data-image=""' in response.text
    assert "must use a valid http:// or https:// URL" in response.text


@pytest.mark.asyncio
async def test_totals_options_are_rendered(client) -> None:
    response = await client.get(
        "/",
        params={"at": "2031-06-30", "totals": "1", "holidays": "scotland"},
    )

    assert response.status_code == 200
    assert 'data-totals="days,working,off"' in response.text
    assert 'data-holidays="scotland"' in response.text


@pytest.mark.asyncio
async def test_unknown_holiday_region_falls_back_to_default(client) -> None:
    response = await client.get(
        "/", params={"at": "2031-06-30", "totals": "1", "holidays": "<x>"}
    )

    assert 'data-holidays="england-and-wales"' in response.text


@pytest.mark.asyncio
async def test_bank_holidays_endpoint(client) -> None:
    response = await client.get(
        "/api/bank-holidays",
        params={
            "region": "england-and-wales",
            "start": "2027-12-01",
            "end": "2028-01-05",
        },
    )

    assert response.status_code == 200
    assert response.json() == {
        "region": "england-and-wales",
        "dates": ["2027-12-27", "2027-12-28", "2028-01-03"],
    }


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "params",
    [
        {"region": "mars", "start": "2027-01-01", "end": "2027-02-01"},
        {"region": "scotland", "start": "2027-02-01", "end": "2027-01-01"},
        {"region": "scotland", "start": "2027-01-01", "end": "2200-01-01"},
    ],
)
async def test_bank_holidays_endpoint_rejects_bad_ranges(client, params) -> None:
    response = await client.get("/api/bank-holidays", params=params)

    assert response.status_code == 422


@pytest.mark.asyncio
async def test_units_and_totals_lists_are_cleaned(client) -> None:
    response = await client.get(
        "/",
        params={
            "at": "2028-04-30",
            "units": "days,bogus,YEARS",
            "totals": "off,days,nope",
        },
    )

    assert 'data-units="years,days"' in response.text
    assert 'data-totals="days,off"' in response.text


@pytest.mark.asyncio
async def test_page_has_customise_panel(client) -> None:
    response = await client.get("/", params={"at": "2028-04-30"})

    assert "Customise" in response.text
    assert 'data-total="working"' in response.text
    assert 'data-totals=""' in response.text
