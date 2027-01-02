"""Openpilot radar SubMaster hook for BYD stock-ACC stop-and-go (bukapilot runtime only)."""

from __future__ import annotations

from collections.abc import Callable
from time import monotonic

from opendbc.car.sng_helper import SNG_DREL_MIN_M, SNG_LEAD_TOLERANCE_S, SNG_VLEAD_RESUME_THRESHOLD


def make_sng_lead_ready_fn(helper) -> Callable[[], bool]:
  from openpilot.cereal import messaging

  radar_sm = messaging.SubMaster(["radarState"])

  def lead_ready() -> bool:
    radar_sm.update(0)
    lead = radar_sm["radarState"].leadOne
    if lead.present:
      helper.lead_gap_at = None
    elif helper.lead_latched:
      now = monotonic()
      if helper.lead_gap_at is None:
        helper.lead_gap_at = now
      elif now - helper.lead_gap_at >= SNG_LEAD_TOLERANCE_S:
        helper.lead_latched = False
    return (
      helper.lead_latched
      and lead.present
      and lead.vLead > SNG_VLEAD_RESUME_THRESHOLD
      and lead.dRel > SNG_DREL_MIN_M
    )

  return lead_ready