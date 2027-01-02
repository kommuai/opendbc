from dataclasses import dataclass
from enum import IntEnum, IntFlag
from typing import Protocol

from opendbc.car import Bus, CarSpecs, PlatformConfig, Platforms
from opendbc.car.docs_definitions import CarDocs, SupportType
from opendbc.car.fw_query_definitions import FwQueryConfig


@dataclass
class BydLegacyPlatformConfig(PlatformConfig):
  """DBC and platform metadata for Song Plus DMI MPC LKA."""


class CANBUS:
  main_bus = 0
  radar_bus = 1
  cam_bus = 2


class BydLegacyFlags(IntFlag):
  MPC_LKA = 1
  ACC_ON_ESC = 2


class CarControllerParams:
  """Song Plus MPC torque controller limits."""

  STEER_MAX = 300
  STEER_DELTA_UP = 7
  STEER_DELTA_DOWN = 10
  STEER_DRIVER_ALLOWANCE = 68
  STEER_DRIVER_MULTIPLIER = 3
  STEER_DRIVER_FACTOR = 1
  STEER_ERROR_MAX = 50
  STEER_STEP = 2
  STEER_SOFTSTART_STEP = 6
  USE_STEERING_SPEED_LIMITER = False

  def __init__(self, CP):
    del CP


class LKASConfig(IntEnum):
  DISABLE = 0
  ALARM = 1
  LKA = 2
  ALARM_AND_LKA = 3


class CAR(Platforms):
  BYD_SONG_PLUS_DMI_21 = BydLegacyPlatformConfig(
    [CarDocs("BYD Song Plus DMI 2021", "All", support_type=SupportType.REVIEW)],
    CarSpecs(wheelbase=2.765, steerRatio=15.0),
    {Bus.pt: "byd_han_dmev_2020"}, flags=BydLegacyFlags.MPC_LKA | BydLegacyFlags.ACC_ON_ESC,
  )


FW_QUERY_CONFIG = FwQueryConfig(
  requests=[],
  fw_version_regex=b"",
)


DBC = CAR.create_dbc_map()
HUD_MULTIPLIER = 1.12

BYD_DISTANCE_TO_PERSONALITY = {
  1: 0,  # 1 bar: aggressive
  2: 1,  # 2 bars: standard
  3: 2,  # 3 bars: relaxed
  4: 2,  # 4 bars: relaxed
}
BYD_PERSONALITY_DISTANCE_VALUES = frozenset(BYD_DISTANCE_TO_PERSONALITY)


class BydParamsWriter(Protocol):
  def put(self, key: str, dat: int, block: bool = False) -> None: ...


def update_byd_distance_personality(
  params: BydParamsWriter, prev_distance_val: int, distance_val: int, notify: int, disengage_notify: int = 2,
) -> bool:
  # Ignore signal clears on disengage and duplicate or unmapped values.
  if (
    distance_val not in BYD_PERSONALITY_DISTANCE_VALUES or
    prev_distance_val == distance_val or
    notify == disengage_notify
  ):
    return False

  params.put("LongitudinalPersonality", BYD_DISTANCE_TO_PERSONALITY[distance_val])
  return True


def step_byd_distance_personality(params: BydParamsWriter, distance_val: int, direction: int) -> tuple[int, bool]:
  """Apply one distance-button press to the shared BYD distance/personality mapping."""
  if direction not in (-1, 1):
    return distance_val, False

  # The HUD can be blank before its first valid status. Treat that as the minimum bar.
  current_distance = distance_val if distance_val in BYD_PERSONALITY_DISTANCE_VALUES else 1
  next_distance = max(1, min(4, current_distance + direction))
  if next_distance == current_distance:
    return current_distance, False

  update_byd_distance_personality(params, current_distance, next_distance, notify=0)
  return next_distance, True
