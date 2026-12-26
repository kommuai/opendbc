from opendbc.car import structs
from opendbc.car.interfaces import CarControllerBase, CarStateBase


class NoOutputCarController(CarControllerBase):
  """Controller used while Kommu vehicle safety support is unreviewed.

  These interfaces may parse CAN for identification and read-only state display,
  but never construct or return CAN frames. Their CarParams also select the
  upstream noOutput safety model and dashcamOnly mode as independent gates.
  """

  def update(self, CC: structs.CarControl, CS: CarStateBase, now_nanos: int):
    del CS, now_nanos
    return CC.actuators, []


def set_no_output_params(ret: structs.CarParams, brand: str) -> structs.CarParams:
  """Configure a provisional Kommu platform so it cannot actuate the vehicle."""
  from opendbc.car import get_safety_config

  ret.brand = brand
  ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
  ret.dashcamOnly = True
  ret.openpilotLongitudinalControl = False
  ret.radarUnavailable = True
  ret.alphaLongitudinalAvailable = False
  return ret
