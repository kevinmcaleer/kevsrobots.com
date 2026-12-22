const body = document.body;
const creatorView = document.querySelector("#creator-view");
const eventView = document.querySelector("#event-view");
const form = document.querySelector("#countdown-form");
const formError = document.querySelector("#form-error");
const dateInput = document.querySelector("#event-date-input");
const timeInput = document.querySelector("#event-time-input");
const descriptionInput = document.querySelector("#description-input");
const imageInput = document.querySelector("#image-input");
const imagePanel = document.querySelector("#image-panel");
const eventImage = document.querySelector("#event-image");
const eventDescription = document.querySelector("#event-description");
const eventDate = document.querySelector("#event-date");
const countdownGrid = document.querySelector("#countdown");
const finishedMessage = document.querySelector("#finished-message");
const shareUrl = document.querySelector("#share-url");
const embedCode = document.querySelector("#embed-code");
const copyStatus = document.querySelector("#copy-status");
const totalsInput = document.querySelector("#totals-input");
const holidaysInput = document.querySelector("#holidays-input");
const holidaysField = document.querySelector("#holidays-field");
const totalsPanel = document.querySelector("#totals");
const totalsNote = document.querySelector("#totals-note");
const unitToggles = document.querySelector("#unit-toggles");
const totalToggles = document.querySelectorAll("[data-total]");
const pageHolidaysInput = document.querySelector("#page-holidays-input");

const DEFAULT_HOLIDAYS = "england-and-wales";
const HOLIDAY_NAMES = {
  "england-and-wales": "England and Wales",
  scotland: "Scotland",
  "northern-ireland": "Northern Ireland",
};
const DAY_MS = 86400000;
// Largest first. Years and months are calendar-aware; the rest are fixed lengths.
const UNITS = [
  { name: "years", label: "Years", months: 12 },
  { name: "months", label: "Months", months: 1 },
  { name: "weeks", label: "Weeks", ms: 7 * DAY_MS },
  { name: "days", label: "Days", ms: DAY_MS },
  { name: "hours", label: "Hours", ms: 3600000, timeOnly: true },
  { name: "minutes", label: "Minutes", ms: 60000, timeOnly: true },
  { name: "seconds", label: "Seconds", ms: 1000, timeOnly: true },
];
const DATE_UNITS = ["years", "months", "weeks", "days"];
const TIME_UNITS = ["days", "hours", "minutes", "seconds"];
const ALL_TOTALS = ["days", "working", "off"];

// What is on screen now: the target and the reader's choices.
let state = null;
let timerId = null;
// Day (YYYY-MM-DD) the totals were last worked out for: they only change at midnight.
let totalsDay = null;
const holidayCache = new Map();

if (window.self !== window.top) {
  body.classList.add("is-embedded");
}

function syncHolidaysField() {
  holidaysField.hidden = !totalsInput.checked;
}

totalsInput.addEventListener("change", syncHolidaysField);
syncHolidaysField();

function pad(value) {
  return String(value).padStart(2, "0");
}

function localDateValue(date) {
  return `${date.getFullYear()}-${pad(date.getMonth() + 1)}-${pad(date.getDate())}`;
}

dateInput.min = localDateValue(new Date());

function listParam(value, allowed) {
  const wanted = new Set(String(value || "").split(","));
  return allowed.filter((name) => wanted.has(name));
}

function availableUnits(dateOnly) {
  return UNITS.filter((unit) => !(dateOnly && unit.timeOnly)).map((unit) => unit.name);
}

function defaultUnits(dateOnly) {
  return dateOnly ? DATE_UNITS : TIME_UNITS;
}

function unitsFor(requested, dateOnly) {
  const units = listParam(requested.join(","), availableUnits(dateOnly));
  return units.length ? units : defaultUnits(dateOnly);
}

function sameList(a, b) {
  return a.length === b.length && a.every((value, index) => value === b[index]);
}

function eventUrl() {
  const { target, description, image, dateOnly, units, totals, holidays } = state;
  const url = new URL(window.location.pathname, window.location.origin);
  url.searchParams.set(
    "at",
    dateOnly ? localDateValue(target) : target.toISOString(),
  );
  if (description) {
    url.searchParams.set("description", description);
  }
  if (image) {
    url.searchParams.set("image", image);
  }
  if (!sameList(units, defaultUnits(dateOnly))) {
    url.searchParams.set("units", units.join(","));
  }
  if (totals.length) {
    url.searchParams.set("totals", totals.join(","));
    if (holidays !== DEFAULT_HOLIDAYS) {
      url.searchParams.set("holidays", holidays);
    }
  }
  return url;
}

function escapedAttribute(value) {
  return value
    .replaceAll("&", "&amp;")
    .replaceAll('"', "&quot;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;");
}

function updateShareDetails() {
  const url = eventUrl();
  const urlText = url.toString();
  const title = state.description || "Event countdown";
  shareUrl.value = urlText;
  embedCode.value =
    `<iframe src="${escapedAttribute(urlText)}" ` +
    `title="${escapedAttribute(title)}" width="100%" height="600" ` +
    'style="border:0;border-radius:16px" loading="lazy"></iframe>';
  window.history.replaceState({}, "", url);
}

function daysInMonth(year, month) {
  return new Date(year, month + 1, 0).getDate();
}

// Same day and time n calendar months later (31 Jan + 1 month = 28/29 Feb).
function addCalendarMonths(date, months) {
  const result = new Date(date);
  result.setDate(1);
  result.setMonth(result.getMonth() + months);
  result.setDate(
    Math.min(date.getDate(), daysInMonth(result.getFullYear(), result.getMonth())),
  );
  return result;
}

function calendarDaysBetween(start, end) {
  const startUtc = Date.UTC(start.getFullYear(), start.getMonth(), start.getDate());
  const endUtc = Date.UTC(end.getFullYear(), end.getMonth(), end.getDate());
  return Math.floor((endUtc - startUtc) / DAY_MS);
}

function startOfDay(date) {
  return new Date(date.getFullYear(), date.getMonth(), date.getDate());
}

function addDays(date, days) {
  return new Date(date.getFullYear(), date.getMonth(), date.getDate() + days);
}

// Splits the time left into the chosen units, largest first; the smallest
// chosen unit is rounded down. Returns null once the target has passed.
function breakDown(target, dateOnly, units) {
  const now = new Date();
  let cursor = dateOnly ? startOfDay(now) : now;
  if (target <= cursor) {
    return null;
  }
  const values = [];
  for (const unit of UNITS.filter((item) => units.includes(item.name))) {
    let count;
    if (unit.months) {
      // Rough guess first, then step to the exact count.
      count = Math.floor(
        ((target.getFullYear() - cursor.getFullYear()) * 12 +
          target.getMonth() - cursor.getMonth()) / unit.months,
      );
      count = Math.max(0, count);
      while (count > 0 && addCalendarMonths(cursor, count * unit.months) > target) {
        count -= 1;
      }
      while (addCalendarMonths(cursor, (count + 1) * unit.months) <= target) {
        count += 1;
      }
      cursor = addCalendarMonths(cursor, count * unit.months);
    } else if (dateOnly) {
      // Whole days, so a clock change never loses or gains one.
      const days = calendarDaysBetween(cursor, target);
      count = Math.floor(days / (unit.ms / DAY_MS));
      cursor = addDays(cursor, count * (unit.ms / DAY_MS));
    } else {
      count = Math.floor((target - cursor) / unit.ms);
      cursor = new Date(cursor.getTime() + count * unit.ms);
    }
    values.push({ unit, count });
  }
  return values;
}

function buildCountdownBlocks() {
  countdownGrid.replaceChildren();
  countdownGrid.style.setProperty("--unit-count", String(state.units.length));
  for (const name of state.units) {
    const block = document.createElement("div");
    block.className = "time-block";
    const value = document.createElement("strong");
    value.dataset.unit = name;
    value.textContent = "0";
    const label = document.createElement("span");
    label.dataset.unitLabel = name;
    label.textContent = name;
    block.append(value, label);
    countdownGrid.append(block);
  }
}

function renderCountdown() {
  const { target, dateOnly, units, totals } = state;
  if (totals.length) {
    renderTotals();
  }
  const values = breakDown(target, dateOnly, units);
  const finished = values === null;
  const padValues = !dateOnly && sameList(units, TIME_UNITS);
  for (const name of units) {
    const entry = values?.find((item) => item.unit.name === name);
    const count = entry ? entry.count : 0;
    const big = name === units[0];
    countdownGrid.querySelector(`[data-unit="${name}"]`).textContent =
      padValues && !big ? pad(count) : count.toLocaleString();
    countdownGrid.querySelector(`[data-unit-label="${name}"]`).textContent =
      count === 1 ? name.slice(0, -1) : name;
  }
  finishedMessage.hidden = !finished;
  if (finished && timerId !== null) {
    window.clearInterval(timerId);
    timerId = null;
  }
}

async function bankHolidays(region, start, end) {
  const key = `${region}|${localDateValue(start)}|${localDateValue(end)}`;
  if (!holidayCache.has(key)) {
    const query = new URLSearchParams({
      region,
      start: localDateValue(start),
      end: localDateValue(end),
    });
    const request = fetch(`/api/bank-holidays?${query}`)
      .then((response) => {
        if (!response.ok) {
          throw new Error(`HTTP ${response.status}`);
        }
        return response.json();
      })
      .then((data) => new Set(data.dates));
    request.catch(() => holidayCache.delete(key));
    holidayCache.set(key, request);
  }
  return holidayCache.get(key);
}

// Monday to Friday from today up to the day before the target, minus holidays.
function countWorkingDays(today, lastDay, holidays) {
  let count = 0;
  for (let day = today; day <= lastDay; day = addDays(day, 1)) {
    const weekday = day.getDay();
    if (weekday !== 0 && weekday !== 6 && !holidays.has(localDateValue(day))) {
      count += 1;
    }
  }
  return count;
}

function setTotal(id, count, singular, plural) {
  document.querySelector(`#${id}`).textContent =
    count === null ? "…" : count.toLocaleString();
  document.querySelector(`#${id}-label`).textContent =
    count === 1 ? singular : plural;
}

async function renderTotals() {
  const today = startOfDay(new Date());
  const todayKey = localDateValue(today);
  if (totalsDay === todayKey) {
    return;
  }
  totalsDay = todayKey;
  const { target, holidays: region } = state;

  const targetDay = startOfDay(target);
  const totalDays = Math.max(0, calendarDaysBetween(today, targetDay));
  setTotal("total-days", totalDays, "day to go", "days to go");

  const lastDay = addDays(targetDay, -1);
  const regionName = HOLIDAY_NAMES[region];
  const skipped = regionName ? `weekends and ${regionName} bank holidays` : "weekends";
  let holidays = new Set();
  let note =
    `Counted from today up to the day before. Working days are Monday to Friday; ` +
    `days off are ${skipped}.`;

  if (regionName && lastDay >= today) {
    setTotal("working-days", null, "working day", "working days");
    setTotal("days-off", null, "day off", "days off");
    try {
      holidays = await bankHolidays(region, today, lastDay);
    } catch {
      note =
        "Counted from today up to the day before. Bank holidays could not be " +
        "loaded, so only weekends count as days off.";
      totalsDay = null; // try again on the next tick
    }
    if (todayKey !== localDateValue(new Date()) || state.holidays !== region) {
      return; // the day or the region changed while loading; a redraw follows
    }
  }

  const workingDays = countWorkingDays(today, lastDay, holidays);
  setTotal("working-days", workingDays, "working day", "working days");
  setTotal("days-off", totalDays - workingDays, "day off", "days off");
  totalsNote.textContent = note;
}

function applyTotalsVisibility() {
  const { totals } = state;
  totalsPanel.hidden = !totals.length;
  totalsPanel.style.setProperty("--total-count", String(totals.length || 1));
  document.querySelector("#total-days-block").hidden = !totals.includes("days");
  document.querySelector("#working-days-block").hidden = !totals.includes("working");
  document.querySelector("#days-off-block").hidden = !totals.includes("off");
}

function syncCustomisePanel() {
  unitToggles.replaceChildren();
  for (const name of availableUnits(state.dateOnly)) {
    const unit = UNITS.find((item) => item.name === name);
    const label = document.createElement("label");
    label.className = "toggle";
    const input = document.createElement("input");
    input.type = "checkbox";
    input.dataset.unitToggle = name;
    input.checked = state.units.includes(name);
    const text = document.createElement("span");
    text.textContent = unit.label;
    label.append(input, text);
    unitToggles.append(label);
  }
  totalToggles.forEach((input) => {
    input.checked = state.totals.includes(input.dataset.total);
  });
  pageHolidaysInput.value = state.holidays;
}

function restartTimer() {
  if (timerId !== null) {
    window.clearInterval(timerId);
  }
  renderCountdown();
  const needsSeconds = !state.dateOnly;
  timerId = window.setInterval(renderCountdown, needsSeconds ? 1000 : 60000);
}

// Re-draws after the reader changes a setting on the page.
function settingsChanged() {
  buildCountdownBlocks();
  applyTotalsVisibility();
  totalsDay = null;
  updateShareDetails();
  restartTimer();
}

unitToggles.addEventListener("change", (event) => {
  const chosen = [...unitToggles.querySelectorAll("[data-unit-toggle]")]
    .filter((input) => input.checked)
    .map((input) => input.dataset.unitToggle);
  if (!chosen.length) {
    event.target.checked = true; // keep at least one unit
    return;
  }
  state.units = chosen;
  settingsChanged();
});

totalToggles.forEach((input) => {
  input.addEventListener("change", () => {
    state.totals = ALL_TOTALS.filter((name) =>
      document.querySelector(`[data-total="${name}"]`).checked,
    );
    settingsChanged();
  });
});

pageHolidaysInput.addEventListener("change", () => {
  state.holidays = pageHolidaysInput.value;
  settingsChanged();
});

function showEvent(nextState) {
  state = nextState;
  state.units = unitsFor(state.units, state.dateOnly);

  creatorView.hidden = true;
  eventView.hidden = false;
  eventDescription.textContent = state.description || "Your event";
  const dateFormat = { dateStyle: "full" };
  if (!state.dateOnly) {
    dateFormat.timeStyle = "short";
  }
  eventDate.textContent = new Intl.DateTimeFormat(undefined, dateFormat).format(
    state.target,
  );

  imagePanel.hidden = !state.image;
  eventView.classList.toggle("has-image", Boolean(state.image));
  if (state.image) {
    eventImage.src = state.image;
    eventImage.alt = state.description
      ? `Image for ${state.description}`
      : "Countdown event";
  } else {
    eventImage.removeAttribute("src");
  }

  finishedMessage.hidden = true;
  syncCustomisePanel();
  settingsChanged();
}

eventImage.addEventListener("error", () => {
  imagePanel.hidden = true;
  eventView.classList.remove("has-image");
});

form.addEventListener("submit", (event) => {
  event.preventDefault();
  formError.hidden = true;

  if (!dateInput.value) {
    formError.textContent = "Choose a date for your countdown.";
    formError.hidden = false;
    return;
  }

  const [year, month, day] = dateInput.value.split("-").map(Number);
  const dateOnly = !timeInput.value;
  const [hour, minute] = (timeInput.value || "00:00").split(":").map(Number);
  const target = new Date(year, month - 1, day, hour, minute);

  if (Number.isNaN(target.getTime())) {
    formError.textContent = "Choose a valid date and time.";
    formError.hidden = false;
    return;
  }

  showEvent({
    target,
    description: descriptionInput.value.trim(),
    image: imageInput.value.trim(),
    dateOnly,
    units: [],
    totals: totalsInput.checked ? [...ALL_TOTALS] : [],
    holidays: holidaysInput.value,
  });
});

document.querySelector("#new-countdown").addEventListener("click", () => {
  if (timerId !== null) {
    window.clearInterval(timerId);
    timerId = null;
  }
  eventView.hidden = true;
  creatorView.hidden = false;
  window.history.replaceState({}, "", window.location.pathname);
  dateInput.focus();
});

document.querySelectorAll("[data-copy-target]").forEach((button) => {
  button.addEventListener("click", async () => {
    const target = document.querySelector(`#${button.dataset.copyTarget}`);
    try {
      await navigator.clipboard.writeText(target.value);
      copyStatus.textContent = "Copied to clipboard.";
    } catch {
      target.select();
      copyStatus.textContent = "Select the text and copy it manually.";
    }
  });
});

const initialAt = body.dataset.at;
if (initialAt) {
  const dateOnly = body.dataset.dateOnly === "true";
  let target;
  if (dateOnly && /^\d{4}-\d{2}-\d{2}$/.test(initialAt)) {
    const [year, month, day] = initialAt.split("-").map(Number);
    target = new Date(year, month - 1, day);
  } else {
    target = new Date(initialAt);
  }
  if (!Number.isNaN(target.getTime())) {
    const description = body.dataset.description || "";
    const image = body.dataset.image || "";
    const totals = listParam(body.dataset.totals, ALL_TOTALS);
    const holidays = body.dataset.holidays || DEFAULT_HOLIDAYS;
    descriptionInput.value = description;
    imageInput.value = image;
    dateInput.value = localDateValue(target);
    timeInput.value = dateOnly
      ? ""
      : `${pad(target.getHours())}:${pad(target.getMinutes())}`;
    totalsInput.checked = totals.length > 0;
    holidaysInput.value = holidays;
    syncHolidaysField();
    showEvent({
      target,
      description,
      image,
      dateOnly,
      units: listParam(body.dataset.units, UNITS.map((unit) => unit.name)),
      totals,
      holidays,
    });
  }
}

if (body.dataset.error) {
  formError.textContent = body.dataset.error;
  formError.hidden = false;
}
