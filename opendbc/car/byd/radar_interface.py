import time

from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.byd.values import CANBUS, CAR, DBC
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.structs import RadarData

RADAR_FREQ_HZ = 20
SEAL6_RADAR_TIMEOUT_NS = 250_000_000

# Seal6 publish / ghost-suppression
SEAL6_PUBLISH_DEFAULT = 5
SEAL6_PUBLISH_FAR = 8
SEAL6_PUBLISH_LOW_SPEED_CLOSE = 10
SEAL6_FAR_DREL_M = 100.0
SEAL6_LOW_SPEED_V_EGO_MAX = 4.0
SEAL6_LOW_SPEED_CLOSE_DREL = 25.0
SEAL6_LOW_SPEED_SNAP_M = 1.25
SEAL6_SIDE_CENTER_HIT_MIN = 5
SEAL6_CONFLICT_RANGE_M = 3.0
SEAL6_CONFLICT_VREL_DELTA = 6.0
SEAL6_CONFLICT_VREL_MIN = 5.0
SEAL6_CONFLICT_CO_MOVING_VREL_MAX = 2.0
SEAL6_CONFLICT_LATERAL_DELTA_M = 0.75
SEAL6_CONFLICT_HOLD_NS = 2_000_000_000
SEAL6_DREL_BIAS_M = 0.375


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.seal6_radar = CP.carFingerprint == CAR.BYD_SEAL6
    self.start, self.count = (
      (0x670, 16) if self.seal6_radar else (0x280, 10)
    )
    self.trigger_msg = self.start + self.count - 1
    self.hits, self.misses, self.history = {}, {}, {}
    self.last_event = self.last_wall = None
    self.speed_cp = None
    self.seal6_prev_drel: dict[int, float] = {}
    self.seal6_conflict_until: dict[int, int] = {}

    dbc = DBC[CP.carFingerprint]
    if not CP.radarUnavailable and Bus.radar in dbc:
      messages = [
        (f"RADAR_TRACK_{i:02d}", RADAR_FREQ_HZ)
        for i in range(self.count)
      ]
      self.rcp = CANParser(dbc[Bus.radar], messages, CANBUS.radar_bus)

    if not CP.radarUnavailable and Bus.pt in dbc:
      self.speed_cp = CANParser(
        dbc[Bus.pt], [("WHEEL_SPEED", 50)], CANBUS.main_bus
      )

  def _seal6_publish_threshold(self, d: float, y: float, speed: float) -> int:
    cnt = SEAL6_PUBLISH_DEFAULT
    if d > SEAL6_FAR_DREL_M:
      cnt = SEAL6_PUBLISH_FAR
    if speed < SEAL6_LOW_SPEED_V_EGO_MAX and abs(y) <= 0.5 and d <= SEAL6_LOW_SPEED_CLOSE_DREL:
      cnt = max(cnt, SEAL6_PUBLISH_LOW_SPEED_CLOSE)
    return cnt

  def _seal6_low_speed_snap_untrusted(self, d: float, y: float, v: float, speed: float, prev_drel: float | None) -> bool:
    return (speed < SEAL6_LOW_SPEED_V_EGO_MAX and abs(y) <= 0.5 and
            0.75 <= d <= SEAL6_LOW_SPEED_CLOSE_DREL and prev_drel is not None and
            abs(d - prev_drel) > SEAL6_LOW_SPEED_SNAP_M and abs(v) < 1.0)

  def _seal6_suppress_conflicting_returns(self, now_ns: int):
    confirmed = [(slot, pt) for slot, pt in self.pts.items()
                 if self.hits.get(slot, 0) >= SEAL6_PUBLISH_DEFAULT]
    for slot, pt in confirmed:
      if pt.vRel > -SEAL6_CONFLICT_VREL_MIN:
        continue
      for other_slot, other in confirmed:
        if slot == other_slot:
          continue
        if (abs(pt.dRel - other.dRel) <= SEAL6_CONFLICT_RANGE_M and
            abs(pt.vRel - other.vRel) >= SEAL6_CONFLICT_VREL_DELTA and
            abs(pt.yRel) >= abs(other.yRel) + SEAL6_CONFLICT_LATERAL_DELTA_M and
            other.vRel >= -SEAL6_CONFLICT_CO_MOVING_VREL_MAX):
          self.seal6_conflict_until[pt.trackId] = now_ns + SEAL6_CONFLICT_HOLD_NS
          break

    for slot, pt in list(self.pts.items()):
      if self.seal6_conflict_until.get(pt.trackId, 0) > now_ns:
        self._drop(slot)
    self.seal6_conflict_until = {
      tid: exp for tid, exp in self.seal6_conflict_until.items() if exp > now_ns
    }

  def _seal6_suppress_side_returns(self, speed: float):
    # Side-vs-center only below highway speeds (all-speed was dropping real near leads on fleet logs).
    if speed >= SEAL6_LOW_SPEED_V_EGO_MAX:
      return
    center = max(
      (
        p.dRel
        for s, p in self.pts.items()
        if self.hits.get(s, 0) >= SEAL6_PUBLISH_LOW_SPEED_CLOSE and p.dRel <= 25 and abs(p.yRel) <= 0.4
      ),
      default=0,
    )
    if not center:
      return
    for slot, pt in list(self.pts.items()):
      if pt.dRel < 25 and abs(pt.yRel) >= 0.45 and center >= pt.dRel + 1.5:
        self._drop(slot)

  def _drop(self, slot):
    pt = self.pts.pop(slot, None)
    if pt is not None:
      self.history[pt.trackId] = (
        pt.dRel,
        pt.yRel,
        pt.vRel,
        0,
      )
    self.hits.pop(slot, None)
    self.misses.pop(slot, None)
    self.seal6_prev_drel.pop(slot, None)
    return

  def _publish(self, slot, d, y, v):
    if slot not in self.pts:
      candidates = []
      for track_id, (old_d, old_y, old_v, age) in self.history.items():
        dx, dy, dv = (
          abs(d - old_d - old_v * age / RADAR_FREQ_HZ),
          abs(y - old_y),
          abs(v - old_v),
        )
        if age <= 8 and dx <= 2.5 and dy <= 0.8 and dv <= 4.0:
          candidates.append(
            (
              2 * dx + 1.5 * dy + 0.3 * dv,
              track_id,
            )
          )

      pt = self.pts[slot] = RadarData.RadarPoint()
      if candidates:
        pt.trackId = min(candidates, key=lambda candidate: candidate[0])[1]
      else:
        pt.trackId = self.track_id
        self.track_id += 1

    pt = self.pts[slot]
    self.history.pop(pt.trackId, None)
    pt.dRel, pt.yRel, pt.vRel = d, y, v
    return

  def update(self, can_strings: list[tuple[int, list[CanData]]]):
    if self.rcp is None:
      return super().update(can_strings)

    updated = self.rcp.update(can_strings)
    if self.speed_cp is not None:
      self.speed_cp.update(can_strings)

    triggered = self.trigger_msg in updated
    expired = False
    event_ns = self.rcp._last_update_nanos if can_strings else None
    now = time.monotonic_ns()
    if self.seal6_radar:
      # Replay uses recorded CAN time. The wall clock covers empty live reads.
      if event_ns is not None and self.last_event is not None:
        expired = not (
          0 <= event_ns - self.last_event <= SEAL6_RADAR_TIMEOUT_NS
        )
      elif self.last_wall is not None:
        expired = now - self.last_wall > SEAL6_RADAR_TIMEOUT_NS

      if expired:
        for state in (
          self.pts,
          self.hits,
          self.misses,
          self.history,
          self.updated_messages,
          self.seal6_prev_drel,
          self.seal6_conflict_until,
        ):
          state.clear()
        self.last_event = self.last_wall = None

      if triggered:
        timestamps = self.rcp.message_states[self.trigger_msg].timestamps
        self.last_event, self.last_wall = (
          timestamps[-1] if timestamps else event_ns,
          now,
        )

    self.updated_messages.update(updated)
    if not triggered:
      if expired:
        return RadarData(errors={"canError": True})
      return None

    speed = 0.0
    if self.speed_cp is not None:
      wheels = self.speed_cp.vl["WHEEL_SPEED"]
      speed = sum(
        wheels[f"WHEELSPEED_{wheel}"]
        for wheel in ("FL", "FR", "BL", "BR")
      )
      speed *= 0.25 * CV.KPH_TO_MS * self.CP.wheelSpeedFactor

    for slot in range(self.count * (2 if self.seal6_radar else 1)):
      record, index = divmod(slot, self.count)
      msg = self.rcp.vl[f"RADAR_TRACK_{index:02d}"]
      if self.seal6_radar:
        self._seal6(slot, msg, "_2" if record else "", speed)
      else:
        self._legacy(slot, msg, speed)

    if self.seal6_radar:
      clock_ns = event_ns if event_ns is not None else now
      self._seal6_suppress_conflicting_returns(clock_ns)
      self._seal6_suppress_side_returns(speed)

    self.history = {
      i: (d, y, v, age + 1)
      for i, (d, y, v, age) in self.history.items()
      if age < 10
    }
    self.updated_messages.clear()

    ret = RadarData()
    if not self.rcp.can_valid:
      ret.errors.canError = True
    ret.points = list(self.pts.values())
    return ret

  def _seal6(self, slot, msg, suffix, speed):
    d = msg[f"DREL{suffix}"] + SEAL6_DREL_BIAS_M
    y, v, a = (
      msg[f"{key}{suffix}"]
      for key in ("YREL", "VREL", "AREL")
    )

    limit = (
      0.5 if abs(speed) < 0.1
      else 1.0 if speed < 4
      else 1.2
    )
    if d > 100:
      limit = min(limit, 0.85)
    if d > 30:
      limit *= 0.7

    fresh = self.start + slot % self.count in self.updated_messages
    prev_drel = self.seal6_prev_drel.get(slot)
    if not (
      fresh
      and msg[f"VALID{suffix}"]
      and 0.75 <= d <= 250
      and abs(y) <= limit
      and abs(v) <= 16
      and abs(a) <= 4
    ):
      self._drop(slot)
      return

    if self._seal6_low_speed_snap_untrusted(d, y, v, speed, prev_drel):
      self._drop(slot)
      return

    self.seal6_prev_drel[slot] = d
    self.hits[slot] = self.hits.get(slot, 0) + 1
    pt = self.pts.get(slot)
    if pt is not None and (
      abs(d - pt.dRel - pt.vRel / RADAR_FREQ_HZ) > 2.5
      or abs(y - pt.yRel) > 0.8
      or abs(v - pt.vRel) > 4
    ):
      self.pts.pop(slot)

    publish_at = self._seal6_publish_threshold(d, y, speed)
    if self.hits[slot] >= publish_at:
      self._publish(slot, d, y, v)
    return

  def _legacy(self, slot, msg, speed):
    d, y, v = (
      msg["LONG_DIST"] - 4,
      msg["LAT_DIST"],
      msg["VLEAD"] - speed,
    )
    conf = msg["CONFIDENCE"]
    limit = 1.5 if d <= 30 else 1.5 * 0.7
    plausible = (
      0.75 <= d <= 200
      and abs(y) <= limit
      and abs(v) <= 60
      and abs(msg["ALEAD"]) <= 12
    )

    hits, misses = self.hits.get(slot, 0), self.misses.get(slot, 0)
    if plausible and conf >= (0.85 if abs(y) > 1 else 0.75):
      hits, misses = hits + 1, 0
    elif not plausible or conf <= 0.50:
      misses += 1
    else:
      hits = max(hits - 1, 0)
    self.hits[slot], self.misses[slot] = hits, misses

    pt = self.pts.get(slot)
    moving = pt is not None and (
      abs(y) > limit * 1.2
      or (d < 251 and d > pt.dRel + 3 and v > 2)
      or (abs(y) > limit and hits >= 5)
    )
    if moving or (misses > 15 and hits < 5):
      self._drop(slot)
    elif hits >= 5:
      self._publish(slot, d, y, v)
    elif pt is not None and plausible:
      pt.dRel, pt.yRel, pt.vRel = (
        0.7 * new + (1 - 0.7) * old
        for new, old in zip(
          (d, y, v),
          (pt.dRel, pt.yRel, pt.vRel),
          strict=True,
        )
      )
    return
