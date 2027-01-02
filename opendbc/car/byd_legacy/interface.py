from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.byd_legacy.carcontroller import CarController
from opendbc.car.byd_legacy.carstate import CarState
from opendbc.car.byd_legacy.values import CAR, BydLegacyFlags

_ANGLE_PID = ([0.52, 0.43, 0.32], [1.5, 1.4, 1.1])


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    if candidate != CAR.BYD_SONG_PLUS_DMI_21:
      raise ValueError(f"unsupported BYD legacy platform: {candidate!r}")

    ret.brand = "byd"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.bydLegacy)]
    ret.steerLimitTimer = 0.6
    ret.steerActuatorDelay = 0.01
    ret.lateralTuning.init("pid")
    ret.centerToFront = ret.wheelbase * 0.44
    ret.tireStiffnessFactor = 0.9871
    ret.openpilotLongitudinalControl = False
    ret.lateralTuning.pid.kpBP = [0.0, 5.0, 20.0]
    ret.lateralTuning.pid.kiBP = [0.0, 5.0, 20.0]
    ret.lateralTuning.pid.kf = 0.00015
    ret.wheelSpeedFactor = 0.66
    ret.minEnableSpeed = -1
    ret.longitudinalActuatorDelay = 0.35

    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.flags |= int(BydLegacyFlags.MPC_LKA | BydLegacyFlags.ACC_ON_ESC)
    ret.lateralTuning.pid.kiV, ret.lateralTuning.pid.kpV = [list(_ANGLE_PID[0]), list(_ANGLE_PID[1])]
    ret.pcmCruise = True
    ret.radarUnavailable = True
    ret.minSteerSpeed = 0.0
    return ret
