from __future__ import annotations

from datetime import date, datetime
from pathlib import Path
from urllib.parse import urlsplit

from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.responses import JSONResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles
from fastapi.templating import Jinja2Templates

from .bank_holidays import GOV_UK_URL, REGIONS, BankHolidays

_HERE = Path(__file__).resolve().parent
# Working days skip weekends and the bank holidays of one UK nation, or only
# weekends with "none".
HOLIDAY_CHOICES = (*REGIONS, "none")
_MAX_HOLIDAY_SPAN_DAYS = 60 * 366
# Units the countdown can be broken into, largest first.
UNITS = ("years", "months", "weeks", "days", "hours", "minutes", "seconds")
# Extra totals under the countdown: all days, working days, and days off
# (weekends and bank holidays). "1" or "true" turns on all three.
TOTALS = ("days", "working", "off")


def _choices(value: str, allowed: tuple[str, ...]) -> str:
    """A comma list cut down to known names, in their standard order."""
    wanted = {part.strip().lower() for part in value.split(",")}
    return ",".join(name for name in allowed if name in wanted)
_TEMPLATES = Jinja2Templates(directory=str(_HERE / "templates"))


def _timestamp_kind(value: str) -> str | None:
    if not value:
        return None
    try:
        date.fromisoformat(value)
    except ValueError:
        pass
    else:
        return "date"
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    return "datetime" if parsed.tzinfo is not None else None


def _valid_image_url(value: str) -> bool:
    if not value:
        return True
    parsed = urlsplit(value)
    return parsed.scheme in {"http", "https"} and bool(parsed.netloc)


def create_app(bank_holidays_url: str | None = GOV_UK_URL) -> FastAPI:
    app = FastAPI(
        title="KevsRobots Countdown",
        description="Create and share a countdown to any date.",
        version="1.2.0",
    )
    app.mount(
        "/static",
        StaticFiles(directory=str(_HERE / "static")),
        name="static",
    )

    @app.middleware("http")
    async def security_headers(request: Request, call_next):
        response = await call_next(request)
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; "
            "img-src 'self' http: https:; "
            "script-src 'self'; "
            "style-src 'self'; "
            "frame-ancestors *; "
            "base-uri 'none'; "
            "form-action 'self'"
        )
        response.headers["Referrer-Policy"] = "strict-origin-when-cross-origin"
        response.headers["X-Content-Type-Options"] = "nosniff"
        return response

    bank_holidays = BankHolidays(bank_holidays_url)

    @app.get("/health", response_class=PlainTextResponse)
    async def health() -> str:
        return "ok"

    @app.get("/")
    async def countdown(
        request: Request,
        at: str = Query(default="", max_length=40),
        description: str = Query(default="", max_length=280),
        image: str = Query(default="", max_length=2048),
        date_only: bool = Query(default=False),
        totals: str = Query(default="", max_length=40),
        units: str = Query(default="", max_length=80),
        holidays: str = Query(default="england-and-wales", max_length=40),
    ):
        error = ""
        if at:
            timestamp_kind = _timestamp_kind(at)
            if timestamp_kind is None:
                error = "The shared countdown date is invalid. Please create a new one."
                at = ""
            elif timestamp_kind == "date":
                date_only = True
        if totals.strip().lower() in {"1", "true", "yes", "on"}:
            totals = ",".join(TOTALS)
        else:
            totals = _choices(totals, TOTALS)
        units = _choices(units, UNITS)
        if holidays not in HOLIDAY_CHOICES:
            holidays = "england-and-wales"
        if image and not _valid_image_url(image):
            error = "The image must use a valid http:// or https:// URL."
            image = ""

        response = _TEMPLATES.TemplateResponse(
            request,
            "index.html",
            {
                "at": at,
                "description": description,
                "image": image,
                "date_only": date_only,
                "totals": totals,
                "units": units,
                # Cache-busts the CSS and JS so a new page never runs old code.
                "asset_version": app.version,
                "holidays": holidays,
                "error": error,
            },
        )
        response.headers["Cache-Control"] = "no-store, max-age=0"
        return response

    @app.get("/api/bank-holidays")
    async def bank_holiday_dates(
        region: str = Query(...),
        start: date = Query(...),
        end: date = Query(...),
    ):
        if region not in REGIONS:
            raise HTTPException(status_code=422, detail="Unknown region.")
        if end < start or (end - start).days > _MAX_HOLIDAY_SPAN_DAYS:
            raise HTTPException(status_code=422, detail="Choose a shorter range.")
        days = await bank_holidays.between(region, start, end)
        return JSONResponse(
            {"region": region, "dates": [day.isoformat() for day in days]},
            headers={"Cache-Control": "public, max-age=3600"},
        )

    return app


app = create_app()
