"""Openpilot CI blob layout: {dongle}/{route_id}/{segment}/rlog.{zst,bz2}."""

from __future__ import annotations

import os
from pathlib import Path

OPENPILOT_CI_URL = "https://commadataci.blob.core.windows.net/openpilotci"
# Kommu golden route replay packs (supercomp); same path suffix as OPENPILOT_CI_URL.
KOMMU_CI_ROUTE_REPLAY = Path("/home/kommu/data2/upload2/ci_route_replay")
KOMMU_OPENPILOT_CI_ROOT = KOMMU_CI_ROUTE_REPLAY / "openpilotci"
# Optional HTTP mirror with the same path suffix as OPENPILOT_CI_URL.
OPENPILOT_CI_MIRROR_URL = os.environ.get("OPENPILOT_CI_MIRROR_URL", "").rstrip("/")

RLOG_NAMES = ("rlog.zst", "rlog.bz2")


def local_ci_roots() -> list[Path]:
  roots: list[Path] = []
  if os.environ.get("OPENPILOT_CI_ROOT"):
    roots.append(Path(os.environ["OPENPILOT_CI_ROOT"]))
  elif KOMMU_OPENPILOT_CI_ROOT.is_dir():
    roots.append(KOMMU_OPENPILOT_CI_ROOT)
  return roots


def route_prefix(route: str) -> str:
  return route.replace("|", "/")


def local_segment_log(route: str, segment: int) -> Path | None:
  rel = route_prefix(route)
  for root in local_ci_roots():
    base = root / rel / str(segment)
    for name in RLOG_NAMES:
      path = base / name
      if path.is_file():
        return path
  return None


def remote_segment_urls(route: str, segment: int) -> list[str]:
  rel = route_prefix(route)
  urls: list[str] = []
  bases = [OPENPILOT_CI_URL]
  if OPENPILOT_CI_MIRROR_URL:
    bases.append(OPENPILOT_CI_MIRROR_URL)
  for base in bases:
    for name in RLOG_NAMES:
      urls.append(f"{base}/{rel}/{segment}/{name}")
  return urls