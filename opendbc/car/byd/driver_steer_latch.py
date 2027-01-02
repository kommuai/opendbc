"""Seal6 driver-steer detection on MAIN_TORQUE (ignores EPS glitches during LKA)."""


class DriverSteerTorqueLatch:
  ENTER_NM = 25.0
  EXIT_NM = 4.0
  ENTER_FRAMES = 5
  EXIT_FRAMES = 20
  DISENGAGE_HOLD_FRAMES = 100

  def __init__(self):
    self._active = False
    self._enter_count = 0
    self._exit_count = 0
    self._disengage_count = 0

  def reset(self):
    self._active = False
    self._enter_count = 0
    self._exit_count = 0
    self._disengage_count = 0

  def update(self, main_torque_abs: float, latch_enabled: bool) -> tuple[bool, bool]:
    if not latch_enabled:
      self.reset()
      return False, False

    if self._active:
      if main_torque_abs <= self.EXIT_NM:
        self._exit_count += 1
        if self._exit_count >= self.EXIT_FRAMES:
          self._active = False
          self._exit_count = 0
          self._enter_count = 0
      else:
        self._exit_count = 0
    elif main_torque_abs >= self.ENTER_NM:
      self._enter_count += 1
      if self._enter_count >= self.ENTER_FRAMES:
        self._active = True
        self._enter_count = 0
        self._exit_count = 0
    else:
      self._enter_count = 0

    if main_torque_abs >= self.ENTER_NM:
      self._disengage_count += 1
    else:
      self._disengage_count = 0
    disengage = self._disengage_count >= self.DISENGAGE_HOLD_FRAMES

    return self._active, disengage