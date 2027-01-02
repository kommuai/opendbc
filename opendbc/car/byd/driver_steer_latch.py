"""Debounced driver-torque latch on STEERING_TORQUE.MAIN_TORQUE (Seal6 thresholds)."""

from dataclasses import dataclass

from opendbc.car.byd.values import CarControllerParams as P


@dataclass(frozen=True)
class DriverSteerTorqueLatchParams:
  enter_nm: float
  exit_nm: float
  enter_frames: int
  exit_frames: int
  disengage_hold_frames: int

  @classmethod
  def from_car_params(cls) -> "DriverSteerTorqueLatchParams":
    return cls(
      P.STEER_DRIVER_OVERRIDE_ENTER_NM,
      P.STEER_DRIVER_OVERRIDE_EXIT_NM,
      P.STEER_DRIVER_OVERRIDE_ENTER_FRAMES,
      P.STEER_DRIVER_OVERRIDE_EXIT_FRAMES,
      P.STEER_DRIVER_DISENGAGE_HOLD_FRAMES,
    )


class DriverSteerTorqueLatch:
  """Soft latch for CarState.steeringPressed; hard disengage edge after sustained high torque."""

  def __init__(self, params: DriverSteerTorqueLatchParams | None = None):
    self.params = params or DriverSteerTorqueLatchParams.from_car_params()
    self.active = False
    self.enter_count = 0
    self.exit_count = 0
    self.disengage_count = 0
    self.disengage_armed = False

  def reset(self) -> None:
    self.active = False
    self.enter_count = 0
    self.exit_count = 0
    self.disengage_count = 0
    self.disengage_armed = False

  def update(self, torque_nm: float, monitor: bool) -> tuple[bool, bool]:
    if not monitor:
      self.reset()
      return False, False

    t = abs(torque_nm)
    p = self.params
    steering_disengage = False

    if self.active:
      if t <= p.exit_nm:
        self.exit_count += 1
        if self.exit_count >= p.exit_frames:
          self.active = False
          self.enter_count = 0
          self.exit_count = 0
          self.disengage_count = 0
          self.disengage_armed = False
      else:
        self.exit_count = 0
    elif t >= p.enter_nm:
      self.enter_count += 1
      if self.enter_count >= p.enter_frames:
        self.active = True
        self.enter_count = 0
        self.exit_count = 0
        self.disengage_count = 0
        self.disengage_armed = True
    else:
      self.enter_count = 0

    if self.active and t >= p.enter_nm:
      self.disengage_count += 1
      if self.disengage_armed and self.disengage_count >= p.disengage_hold_frames:
        steering_disengage = True
        self.disengage_armed = False
        self.disengage_count = 0
    else:
      self.disengage_count = 0

    return self.active, steering_disengage