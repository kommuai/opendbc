from dataclasses import dataclass

from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.byd.carcontroller import CarController as UpstreamBydCarController
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.kommu.cam_lka_controller import CarController as KommuCamLkaCarController
from opendbc.car.byd.kommu.cam_lka import CarState as KommuCamLkaCarState
from opendbc.car.byd.kommu.mpc_lka_controller import CarController as KommuMpcLkaCarController
from opendbc.car.byd.kommu.mpc_lka import CarState as KommuMpcLkaCarState
from opendbc.car.byd.radar_interface import RadarInterface
from opendbc.car.byd.values import (
  CAR, BydFlags, BYD_SEALION8_DMI_SAFETY_PARAM, BYD_SEAL6_SAFETY_PARAM, CANBUS, KOMMU_ACC_MODES, KommuACCMode,
  PLATFORM_MPC_LKA, BYD_ATTO_STYLE_PLATFORMS,
)


@dataclass(frozen=True)
class KommuBydControlProfile:
  state_class: type
  controller_class: type


KOMMU_CONTROL_PROFILES: dict[str, KommuBydControlProfile] = {
  CAR.BYD_ATTO_3: KommuBydControlProfile(KommuCamLkaCarState, KommuCamLkaCarController),
  CAR.BYD_M6: KommuBydControlProfile(KommuCamLkaCarState, KommuCamLkaCarController),
  CAR.BYD_SONG_PLUS_DMI_21: KommuBydControlProfile(KommuMpcLkaCarState, KommuMpcLkaCarController),
  CAR.BYD_SEAL: KommuBydControlProfile(KommuCamLkaCarState, KommuCamLkaCarController),
  CAR.BYD_SEALION7: KommuBydControlProfile(KommuCamLkaCarState, KommuCamLkaCarController),
  CAR.BYD_SEAL6: KommuBydControlProfile(KommuCamLkaCarState, KommuCamLkaCarController),
  CAR.BYD_SHARK: KommuBydControlProfile(KommuCamLkaCarState, KommuCamLkaCarController),
  CAR.BYD_SEALION8_DMI: KommuBydControlProfile(KommuCamLkaCarState, KommuCamLkaCarController),
}


def _configure_kommu_byd_params(ret: structs.CarParams, candidate: str) -> None:
  ret.brand = "byd"
  ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd)]
  ret.safetyConfigs[0].safetyParam = 0
  ret.steerLimitTimer = 0.6
  ret.steerActuatorDelay = 0.01
  ret.lateralTuning.init("pid")
  ret.centerToFront = ret.wheelbase * 0.44
  ret.tireStiffnessFactor = 0.9871
  ret.openpilotLongitudinalControl = KOMMU_ACC_MODES.get(candidate) is KommuACCMode.OPENPILOT_LONGITUDINAL
  ret.lateralTuning.pid.kpBP = [0.0, 5.0, 20.0]
  ret.lateralTuning.pid.kiBP = [0.0, 5.0, 20.0]
  ret.lateralTuning.pid.kf = 0.00015
  ret.wheelSpeedFactor = 0.66
  ret.minEnableSpeed = -1
  ret.longitudinalActuatorDelay = 0.35

  if candidate in PLATFORM_MPC_LKA:
    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.lateralTuning.pid.kiV, ret.lateralTuning.pid.kpV = [[0.52, 0.43, 0.32], [1.5, 1.4, 1.1]]
    ret.flags |= int(BydFlags.MPC_LKA | BydFlags.ACC_ON_ESC)
    ret.safetyConfigs[0].safetyParam = 4
    ret.openpilotLongitudinalControl = False
    ret.pcmCruise = True
    ret.radarUnavailable = True
    ret.minSteerSpeed = 0.0
  elif candidate in (CAR.BYD_ATTO_3, CAR.BYD_M6, CAR.BYD_SEAL6):
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.lateralTuning.pid.kiV, ret.lateralTuning.pid.kpV = [[0.52, 0.43, 0.32], [1.5, 1.4, 1.1]]
    if candidate == CAR.BYD_ATTO_3:
      ret.safetyConfigs[0].safetyParam = 1
    else:
      ret.safetyConfigs[0].safetyParam = 3
    if candidate == CAR.BYD_SEAL6:
      ret.safetyConfigs[0].safetyParam = BYD_SEAL6_SAFETY_PARAM
      ret.pcmCruise = True
  elif candidate in (CAR.BYD_SEAL, CAR.BYD_SEALION7, CAR.BYD_SHARK):
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.lateralTuning.pid.kiV, ret.lateralTuning.pid.kpV = [[0.52, 0.43, 0.32], [1.5, 1.4, 1.1]]
    ret.safetyConfigs[0].safetyParam = 2
    ret.openpilotLongitudinalControl = False
    ret.radarUnavailable = True
    ret.wheelSpeedFactor = 0.6336
  elif candidate == CAR.BYD_SEALION8_DMI:
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.openpilotLongitudinalControl = False
    ret.pcmCruise = True
    ret.radarUnavailable = True
    ret.wheelSpeedFactor = 0.696
    ret.dashcamOnly = True
    ret.safetyConfigs[0].safetyParam = BYD_SEALION8_DMI_SAFETY_PARAM


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = UpstreamBydCarController
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    if candidate in KOMMU_CONTROL_PROFILES:
      _configure_kommu_byd_params(ret, candidate)
      return ret

    ret.brand = "byd"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd)]
    ret.dashcamOnly = True
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 0.4
    ret.radarUnavailable = True
    ret.alphaLongitudinalAvailable = False
    return ret

  def __init__(self, CP: structs.CarParams):
    profile = KOMMU_CONTROL_PROFILES.get(CP.carFingerprint)
    if profile is not None:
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
