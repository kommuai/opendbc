from dataclasses import dataclass

from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.byd.carcontroller_cam_lka import CarController as CamLkaCarController
from opendbc.car.byd.carstate_cam_lka import CarState as CamLkaCarState
from opendbc.car.byd.carcontroller_mpc_lka import CarController as MpcLkaCarController
from opendbc.car.byd.carstate_mpc_lka import CarState as MpcLkaCarState
from opendbc.car.byd.radar_interface import RadarInterface
from opendbc.car.byd.values import (
  CAR, BydFlags, BYD_SEALION8_DMI_SAFETY_PARAM, BYD_SEAL6_SAFETY_PARAM, CANBUS, BYD_ACC_MODES, BydACCMode,
  PLATFORM_MPC_LKA, BYD_ATTO_STYLE_PLATFORMS,
)

_ANGLE_PID = ([0.52, 0.43, 0.32], [1.5, 1.4, 1.1])


@dataclass(frozen=True)
class BydControlProfile:
  state_class: type
  controller_class: type


@dataclass(frozen=True)
class _PlatformTune:
  safety_param: int
  steer_control: structs.CarParams.SteerControlType = structs.CarParams.SteerControlType.angle
  wheel_speed_factor: float | None = None
  flags: int = 0
  openpilot_longitudinal: bool | None = None
  pcm_cruise: bool | None = None
  radar_unavailable: bool | None = None
  min_steer_speed: float | None = None
  dashcam_only: bool | None = None


BYD_CONTROL_PROFILES: dict[str, BydControlProfile] = {
  CAR.BYD_ATTO_3: BydControlProfile(CamLkaCarState, CamLkaCarController),
  CAR.BYD_M6: BydControlProfile(CamLkaCarState, CamLkaCarController),
  CAR.BYD_SONG_PLUS_DMI_21: BydControlProfile(MpcLkaCarState, MpcLkaCarController),
  CAR.BYD_SEAL: BydControlProfile(CamLkaCarState, CamLkaCarController),
  CAR.BYD_SEALION7: BydControlProfile(CamLkaCarState, CamLkaCarController),
  CAR.BYD_SEAL6: BydControlProfile(CamLkaCarState, CamLkaCarController),
  CAR.BYD_SHARK: BydControlProfile(CamLkaCarState, CamLkaCarController),
  CAR.BYD_SEALION8_DMI: BydControlProfile(CamLkaCarState, CamLkaCarController),
}

_PLATFORM_TUNES: dict[str, _PlatformTune] = {
  CAR.BYD_SONG_PLUS_DMI_21: _PlatformTune(
    4,
    steer_control=structs.CarParams.SteerControlType.torque,
    flags=int(BydFlags.MPC_LKA | BydFlags.ACC_ON_ESC),
    openpilot_longitudinal=False,
    pcm_cruise=True,
    radar_unavailable=True,
    min_steer_speed=0.0,
  ),
  CAR.BYD_ATTO_3: _PlatformTune(1),
  CAR.BYD_M6: _PlatformTune(3),
  CAR.BYD_SEAL6: _PlatformTune(BYD_SEAL6_SAFETY_PARAM, pcm_cruise=True),
  CAR.BYD_SEAL: _PlatformTune(
    2, openpilot_longitudinal=False, radar_unavailable=True, wheel_speed_factor=0.6336,
  ),
  CAR.BYD_SEALION7: _PlatformTune(
    2, openpilot_longitudinal=False, radar_unavailable=True, wheel_speed_factor=0.6336,
  ),
  CAR.BYD_SHARK: _PlatformTune(
    2, openpilot_longitudinal=False, radar_unavailable=True, wheel_speed_factor=0.6336,
  ),
  CAR.BYD_SEALION8_DMI: _PlatformTune(
    BYD_SEALION8_DMI_SAFETY_PARAM,
    openpilot_longitudinal=False,
    pcm_cruise=True,
    radar_unavailable=True,
    wheel_speed_factor=0.696,
    dashcam_only=True,
  ),
}


def _configure_byd_params(ret: structs.CarParams, candidate: str) -> None:
  ret.brand = "byd"
  ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd)]
  ret.safetyConfigs[0].safetyParam = 0
  ret.steerLimitTimer = 0.6
  ret.steerActuatorDelay = 0.01
  ret.lateralTuning.init("pid")
  ret.centerToFront = ret.wheelbase * 0.44
  ret.tireStiffnessFactor = 0.9871
  ret.openpilotLongitudinalControl = BYD_ACC_MODES.get(candidate) is BydACCMode.OPENPILOT_LONGITUDINAL
  ret.lateralTuning.pid.kpBP = [0.0, 5.0, 20.0]
  ret.lateralTuning.pid.kiBP = [0.0, 5.0, 20.0]
  ret.lateralTuning.pid.kf = 0.00015
  ret.wheelSpeedFactor = 0.66
  ret.minEnableSpeed = -1
  ret.longitudinalActuatorDelay = 0.35

  if candidate in PLATFORM_MPC_LKA:
    tune = _PLATFORM_TUNES[CAR.BYD_SONG_PLUS_DMI_21]
    ret.steerControlType = tune.steer_control
    ret.lateralTuning.pid.kiV, ret.lateralTuning.pid.kpV = [list(_ANGLE_PID[0]), list(_ANGLE_PID[1])]
    ret.flags |= tune.flags
    ret.safetyConfigs[0].safetyParam = tune.safety_param
    ret.openpilotLongitudinalControl = tune.openpilot_longitudinal
    ret.pcmCruise = tune.pcm_cruise
    ret.radarUnavailable = tune.radar_unavailable
    ret.minSteerSpeed = tune.min_steer_speed
    return

  tune = _PLATFORM_TUNES.get(candidate)
  if tune is None:
    return

  ret.steerControlType = tune.steer_control
  if candidate != CAR.BYD_SEALION8_DMI:
    ret.lateralTuning.pid.kiV, ret.lateralTuning.pid.kpV = [list(_ANGLE_PID[0]), list(_ANGLE_PID[1])]
  ret.safetyConfigs[0].safetyParam = tune.safety_param
  if tune.flags:
    ret.flags |= tune.flags
  if tune.wheel_speed_factor is not None:
    ret.wheelSpeedFactor = tune.wheel_speed_factor
  if tune.openpilot_longitudinal is not None:
    ret.openpilotLongitudinalControl = tune.openpilot_longitudinal
  if tune.pcm_cruise is not None:
    ret.pcmCruise = tune.pcm_cruise
  if tune.radar_unavailable is not None:
    ret.radarUnavailable = tune.radar_unavailable
  if tune.min_steer_speed is not None:
    ret.minSteerSpeed = tune.min_steer_speed
  if tune.dashcam_only is not None:
    ret.dashcamOnly = tune.dashcam_only


class CarInterface(CarInterfaceBase):
  CarState = CamLkaCarState
  CarController = CamLkaCarController
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    if candidate not in BYD_CONTROL_PROFILES:
      raise ValueError(f"unsupported BYD platform: {candidate!r}")
    _configure_byd_params(ret, candidate)
    return ret

  def __init__(self, CP: structs.CarParams):
    profile = BYD_CONTROL_PROFILES[CP.carFingerprint]
    self.CarState = profile.state_class
    self.CarController = profile.controller_class
    super().__init__(CP)

  def update(self, can_packets):
    if not self.CP.openpilotLongitudinalControl and can_packets:
      bus = CANBUS.cam_bus if self.CP.carFingerprint in BYD_ATTO_STYLE_PLATFORMS else CANBUS.main_bus
      if isinstance(can_packets[0], int):
        _ts, frames = can_packets
      else:
        frames = can_packets
      for msg in frames:
        if hasattr(msg, "address"):
          addr, dat, src = msg.address, msg.dat, msg.src
        elif isinstance(msg, (tuple, list)) and len(msg) >= 3:
          addr, dat, src = msg[0], msg[1], msg[2]
        else:
          continue
        if addr == 0x3B0 and src == bus and len(dat) >= 8 and not dat[0] & 0x18:
          self.CS.sng_pcm_idle = bytes(dat)
    return super().update(can_packets)