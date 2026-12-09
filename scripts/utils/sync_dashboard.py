#!/usr/bin/env python3
"""Sync docs/devlog/entries.json into docs/dashboard.html and run a quick hygiene check.

Keeps docs/dashboard.html 100% up-to-date even when opened directly via file://
(no local HTTP server required) and checks for repo bloat or context-date drift.

Usage:
  python3 scripts/utils/sync_dashboard.py
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
ENTRIES_JSON = REPO_ROOT / "docs" / "devlog" / "entries.json"
DASHBOARD_HTML = REPO_ROOT / "docs" / "dashboard.html"
KB_MD = REPO_ROOT / "docs" / "KNOWLEDGE_BASE.md"

START_MARKER = "/*__EMBEDDED_DATA_START__*/"
END_MARKER = "/*__EMBEDDED_DATA_END__*/"


def sync_dashboard() -> dict:
  data = json.loads(ENTRIES_JSON.read_text(encoding="utf-8"))
  for req in ("last_updated", "roadmap", "calibration_params", "devlog", "lessons", "daily_reviews", "blockers"):
    if req not in data:
      raise KeyError(f"entries.json missing required key: {req!r}")

  html = DASHBOARD_HTML.read_text(encoding="utf-8")
  if START_MARKER not in html or END_MARKER not in html:
    raise RuntimeError(f"Markers {START_MARKER} / {END_MARKER} not found in {DASHBOARD_HTML}")

  payload = json.dumps(data, indent=2, ensure_ascii=False)
  # Escape any accidental </script> sequence inside JSON strings
  payload = payload.replace("</", "<\\/")
  replacement = f"{START_MARKER}\n    const EMBEDDED_DATA = {payload};\n    {END_MARKER}"
  pattern = re.compile(re.escape(START_MARKER) + r".*?" + re.escape(END_MARKER), re.DOTALL)
  new_html, n = pattern.subn(lambda _: replacement, html, count=1)
  if n != 1:
    raise RuntimeError("Failed to replace embedded data block in dashboard.html")
  DASHBOARD_HTML.write_text(new_html, encoding="utf-8")
  return data


def check_hygiene(data: dict) -> None:
  # 1. Check KNOWLEDGE_BASE.md date parity
  if KB_MD.exists():
    m = re.search(r"Last Updated:\*\*\s*`(\d{4}-\d{2}-\d{2})`", KB_MD.read_text(encoding="utf-8"))
    kb_date = m.group(1) if m else "unknown"
    if kb_date != data["last_updated"]:
      print(f"[WARN] Date drift: KNOWLEDGE_BASE.md={kb_date} vs entries.json={data['last_updated']}")
    else:
      print(f"[OK]   Context date synced: {kb_date}")

  # 2. Check git working tree & large non-ignored files (> 2 MB)
  try:
    status = subprocess.check_output(
        ["git", "status", "--porcelain", "-uall"], cwd=REPO_ROOT, text=True
    ).splitlines()
    big = []
    for line in status:
      rel = line[3:].split(" -> ")[-1].strip().strip('"')
      p = REPO_ROOT / rel
      if p.is_file() and p.stat().st_size > 2 * 1024 * 1024:
        big.append((rel, p.stat().st_size / (1024 * 1024)))
    print(f"[INFO] Git dirty entries: {len(status)}")
    for rel, mb in big:
      print(f"[WARN] Large non-ignored file ({mb:.1f} MB): {rel}")
  except Exception as e:
    print(f"[WARN] git check skipped: {e}")


def main() -> int:
  data = sync_dashboard()
  print(
      f"[OK]   Synced {ENTRIES_JSON.relative_to(REPO_ROOT)} -> {DASHBOARD_HTML.relative_to(REPO_ROOT)} "
      f"(days={len(data['daily_reviews'])}, roadmap={len(data['roadmap'])}, "
      f"blockers={len(data['blockers'])}, devlogs={len(data['devlog'])}, lessons={len(data['lessons'])})"
  )
  check_hygiene(data)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
