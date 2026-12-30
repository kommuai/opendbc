from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.proton.carcontroller import CarController
from opendbc.car.proton.carstate import CarState
from opendbc.car.proton.radar_interface import RadarInterface
from opendbc.car.proton.values import CAR, DBC, ProtonSafetyFlags

class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    del fingerprint, car_fw, alpha_long, is_release, docs
    ret.brand = "proton"
    ret.radarUnavailable = Bus.radar not in DBC[candidate]

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.proton)]
    ret.safetyConfigs[0].safetyParam = int(ProtonSafetyFlags.IGNORE_IGNITION_LINE) if candidate == CAR.PROTON_X50 else 0

    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.steerLimitTimer = 0.1
    ret.steerActuatorDelay = 0.30

    ret.lateralTuning.init('pid')
    ret.lateralTuning.pid.kpBP = [0.0, 5.0, 25.0, 35.0, 40.0]
    ret.lateralTuning.pid.kpV = [0.05, 0.05, 0.15, 0.15, 0.16]
    ret.lateralTuning.pid.kiBP = [0.0, 5.0, 20.0, 30.0]
    ret.lateralTuning.pid.kiV = [0.05, 0.10, 0.20, 0.40] if candidate != CAR.PROTON_X90 else [0.05, 0.05, 0.05, 0.05]
    ret.lateralTuning.pid.kf = 0.00007

    ret.centerToFront = ret.wheelbase * 0.44
    ret.tireStiffnessFactor = 0.7933
    ret.longitudinalActuatorDelay = 0.6
    ret.openpilotLongitudinalControl = True
    ret.wheelSpeedFactor = 1.02

    ret.stopAccel = -0.8
    ret.minEnableSpeed = -1

    return ret