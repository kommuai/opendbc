import re
from collections.abc import Collection

from opendbc.car.carlog import carlog
from opendbc.car.values import BRANDS, PLATFORMS

_CAR_DOC_NAME_RE = re.compile(r"\s+\d{4}(-\d{2})?.*$")

CAR_PLATFORMS = frozenset(model.value for brand in BRANDS for model in brand)


def _car_doc_stem(name: str) -> str:
  return _CAR_DOC_NAME_RE.sub("", name).casefold().strip()


def resolve_forced_car(forced_car: str | None, interface_names: Collection[str]) -> str | None:
  if forced_car is None:
    return None
  forced_car = forced_car.strip()
  if not forced_car:
    return None
  if forced_car in interface_names:
    return forced_car

  forced_cf = forced_car.casefold()
  forced_stem = _car_doc_stem(forced_car)
  matches: set[str] = set()

  for platform_str, platform in PLATFORMS.items():
    if platform_str not in interface_names:
      continue
    if platform_str.casefold() == forced_cf:
      return platform_str
    for doc in platform.config.car_docs:
      if doc.name == forced_car or doc.name.casefold() == forced_cf:
        return platform_str
      if _car_doc_stem(doc.name) == forced_stem:
        matches.add(platform_str)

  if len(matches) == 1:
    return matches.pop()
  if len(matches) > 1:
    carlog.error({"event": "ambiguous CarName", "CarName": forced_car, "candidates": sorted(matches)})
  else:
    carlog.error({"event": "invalid CarName", "CarName": forced_car})
  return None


def fingerprint_to_display_name(fingerprint: str | None) -> str:
  if not fingerprint:
    return ""
  if fingerprint in CAR_PLATFORMS and (platform := PLATFORMS.get(fingerprint)) and (name := next(
    (doc.name for doc in platform.config.car_docs if getattr(doc, "name", None)), None
  )):
    return name
  return " ".join(
    "-".join(part.capitalize() for part in segment.split("-")) if "-" in segment else segment.capitalize()
    for segment in fingerprint.split("_") if segment
  )


_YEAR_SUFFIX_RE = re.compile(r"\s+(\d{2,4})(?:-(\d{2,4}))?$")


def remove_year(name: str | None) -> str | None:
  if name is None:
    return None
  if (match := _YEAR_SUFFIX_RE.search(name)) and all(
    0 <= (year := int(value)) <= 99 or 2000 <= year <= 3000 for value in match.groups() if value
  ):
    name = name[:match.start()]
  return name.strip()


_last_car_name = object()
_fixed_fingerprint = None
_fixed_car_name = None


def get_fixed_car(params) -> tuple[str | None, str | None]:
  global _last_car_name, _fixed_fingerprint, _fixed_car_name
  if (car_name := params.get("CarName")) != _last_car_name:
    _last_car_name = car_name
    _fixed_fingerprint = resolve_forced_car(car_name, CAR_PLATFORMS)
    _fixed_car_name = car_name if _fixed_fingerprint is not None else None
    if car_name and _fixed_fingerprint is None and params.get("CarName") == car_name:
      params.remove("CarName")
      _last_car_name = _fixed_car_name = None
  return _fixed_fingerprint, _fixed_car_name


def get_fixed_fingerprint(params) -> str | None:
  return get_fixed_car(params)[0]
