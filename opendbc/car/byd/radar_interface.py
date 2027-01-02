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
    if self.seal6_radar:
      now = time.monotonic_ns()
      event = self.rcp._last_update_nanos if can_strings else None

      # Replay uses recorded CAN time. The wall clock covers empty live reads.
      if event is not None and self.last_event is not None:
        expired = not (
          0 <= event - self.last_event <= SEAL6_RADAR_TIMEOUT_NS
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
        ):
          state.clear()
        self.last_event = self.last_wall = None

      if triggered:
        timestamps = self.rcp.message_states[self.trigger_msg].timestamps
        self.last_event, self.last_wall = (
          timestamps[-1] if timestamps else event,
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

    if self.seal6_radar and speed < 4.0:
      # A confirmed center return can disqualify a closer reflection off to the side.
      center = max(
        (
          p.dRel
          for s, p in self.pts.items()
          if self.hits[s] >= 10 and p.dRel <= 25 and abs(p.yRel) <= 0.4
        ),
        default=0,
      )
      for slot, pt in list(self.pts.items()):
        if pt.dRel < 25 and abs(pt.yRel) >= 0.45 and center >= pt.dRel + 1.5:
          self._drop(slot)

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
    d = msg[f"DREL{suffix}"] + 0.375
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

    self.hits[slot] = self.hits.get(slot, 0) + 1
    pt = self.pts.get(slot)
    if pt is not None and (
      abs(d - pt.dRel - pt.vRel / RADAR_FREQ_HZ) > 2.5
      or abs(y - pt.yRel) > 0.8
      or abs(v - pt.vRel) > 4
    ):
      self.pts.pop(slot)

    # Require three consecutive scans before a new return can affect fusion.
    if self.hits[slot] >= 3:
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
