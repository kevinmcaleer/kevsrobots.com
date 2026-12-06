#!/usr/bin/env python3
"""Move kevsrobots' own parts into the shared catalogue (Snakie epic #1445).

kevsrobots.com used to keep its own parts catalogue in the projects API. Parts
now live in one place, github.com/kevinmcaleer/snakie-parts, and kevsrobots
keeps only buy links, prices and discussion, keyed by the same id.

This copies every part the API has that snakie-parts doesn't (by id or old
name) into a snakie-parts checkout, one folder each, and credits whoever
added it. Review the result, then open a pull request on snakie-parts: its
checks run on every part folder.

    python3 scripts/parts_to_snakie_parts.py ../snakie-parts
    python3 scripts/parts_to_snakie_parts.py ../snakie-parts --dry-run
    python3 scripts/parts_to_snakie_parts.py ../snakie-parts --with-photos
    python3 scripts/parts_to_snakie_parts.py ../snakie-parts --include-drafts

Photos are left out unless you pass --with-photos: people uploaded them to
kevsrobots, and the catalogue is CC BY 4.0, so only bring them across once
you're happy their licence allows it. Draft parts are skipped unless you pass
--include-drafts; they come in as Community parts like any other.

Needs Python 3.9+ and network access to projects.kevsrobots.com (run it at
home; the cloud can't reach the API).
"""

import argparse
import datetime
import json
import os
import re
import sys
import urllib.request

API = "https://projects.kevsrobots.com"
ID_RE = re.compile(r"^[a-z0-9][a-z0-9-]*$")


def get(path, binary=False):
    req = urllib.request.Request(API + path, headers={"User-Agent": "kevsrobots-parts-move"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        body = resp.read()
    return body if binary else body.decode("utf-8")


def known_ids(checkout):
    """Ids and old names (aliases) snakie-parts already has."""
    with open(os.path.join(checkout, "index.json"), encoding="utf-8") as f:
        index = json.load(f)
    ids = set()
    for p in index.get("parts", []):
        ids.add(p["id"])
        ids.update(p.get("aliases") or [])
    return ids


def credit_block(slug, who):
    today = datetime.date.today().isoformat()
    return (
        f"{slug}:\n"
        f"  - name: {json.dumps(who)}\n"
        f"    made: true\n"
        f"    what:\n"
        f"      - the part\n"
        f"    date: {today}\n"
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("checkout", help="path to a snakie-parts checkout")
    ap.add_argument("--dry-run", action="store_true", help="list what would move, write nothing")
    ap.add_argument("--with-photos", action="store_true", help="bring each part's first photo too")
    ap.add_argument("--include-drafts", action="store_true", help="bring draft parts too")
    args = ap.parse_args()

    have = known_ids(args.checkout)
    catalog = json.loads(get("/api/parts/_catalog"))
    moved, skipped = [], []
    credits = []
    for part in catalog:
        slug = str(part.get("slug", "")).lower()
        if not ID_RE.match(slug):
            skipped.append((slug, "id isn't lowercase letters, numbers and dashes"))
            continue
        if slug in have:
            skipped.append((slug, "already in the shared catalogue"))
            continue
        if part.get("status", "draft") == "draft" and not args.include_drafts:
            skipped.append((slug, "still a draft (add --include-drafts to bring it)"))
            continue
        try:
            yml = get(f"/api/parts/{slug}/parts.yml")
        except Exception as e:  # noqa: BLE001 - report and carry on
            skipped.append((slug, f"couldn't read parts.yml ({e})"))
            continue
        moved.append(slug)
        if args.dry_run:
            continue
        folder = os.path.join(args.checkout, "parts", slug)
        os.makedirs(folder, exist_ok=True)
        if args.with_photos:
            photos = part.get("photos") or []
            if photos:
                url = photos[0].get("url", "")
                ext = os.path.splitext(url.split("?")[0])[1] or ".jpg"
                data = get(url, binary=True) if url.startswith("/") else urllib.request.urlopen(url, timeout=30).read()
                with open(os.path.join(folder, "image" + ext), "wb") as f:
                    f.write(data)
                yml = re.sub(r"(?m)^(\s*)image:.*$", rf"\1image: image{ext}", yml, count=1)
        with open(os.path.join(folder, "parts.yml"), "w", encoding="utf-8") as f:
            f.write(yml)
        credits.append(credit_block(slug, part.get("created_by") or "kevsrobots"))

    if credits:
        with open(os.path.join(args.checkout, "credits.yml"), "a", encoding="utf-8") as f:
            f.write("".join(credits))

    print(f"{'Would move' if args.dry_run else 'Moved'} {len(moved)} parts:")
    for s in moved:
        print(f"  {s}")
    print(f"Left {len(skipped)}:")
    for s, why in skipped:
        print(f"  {s}: {why}")
    if moved and not args.dry_run:
        print("\nNext: check the folders, then open a pull request on snakie-parts.")


if __name__ == "__main__":
    sys.exit(main())
