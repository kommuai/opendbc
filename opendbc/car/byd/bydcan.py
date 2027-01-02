def byd_checksum(address: int, sig, d: bytearray) -> int:
  return (~sum(d[:7])) & 0xFF


def create_legacy_steering_control(packer, apply_angle: float, lat_active: bool, counter: int):
  # Stock saturates the rate limits at ±299 when engaged, 0 when disengaged
  rate_limit = 299 if lat_active else 0
  values = {
    "STEER_REQ": 1 if lat_active else 0,
    "STEER_REQ_ACTIVE_LOW": 0 if lat_active else 1,
    "STEER_ANGLE": apply_angle,
    "ANGLE_RATE_LIMIT_UPPER": rate_limit,
    "ANGLE_RATE_LIMIT_LOWER": -rate_limit,
    "E2E_ALIVE_1": 1,
    "E2E_ALIVE_2": 1,
    "SET_ME_FF": 0xFF,
    "SET_ME_F": 0xF,
    "COUNTER": counter,
  }
  return packer.make_can_msg("STEERING_MODULE_ADAS", 0, values)


def create_buttons(packer, cancel: bool):
  values = {
    "SET_ME_1_1": 1,
    "SET_ME_1_2": 1,
    "ACC_ON_BTN": 1 if cancel else 0,
  }
  return packer.make_can_msg("PCM_BUTTONS", 0, values)


def create_lkas_hud(packer, lat_active: bool, counter: int, stock_lkas_hud: dict, hud_control):
  values = {**stock_lkas_hud, "COUNTER": counter, "HANDS_ON_WHEEL_REQ": 0}
  if lat_active:
    values["LKS_MODE"] = 2 # green lane line icon
    values["LKAS_STATE"] = 2 # green steering wheel icon
    # LANE_STATE: 0=Grey, 1=Green, 2=Orange
    values["LEFT_LANE_STATE"] = 1 if hud_control.leftLaneVisible else 0
    values["RIGHT_LANE_STATE"] = 1 if hud_control.rightLaneVisible else 0

  if hud_control.leftLaneDepart:
    values["LEFT_LANE_STATE"] = 2
  if hud_control.rightLaneDepart:
    values["RIGHT_LANE_STATE"] = 2

  return packer.make_can_msg("LKAS_HUD_ADAS", 0, values)


import random

from opendbc.car import rate_limit
from opendbc.car.byd.values import CANBUS

SPOOF_TARGET_MIN = 5.0
SPOOF_TARGET_VARIATION_MIN = 4.0
SPOOF_TARGET_NEGATIVE_PROB = 0.3
SPOOF_VARIATION_PROB = 0.2


def cam_lka_checksum(address: int, sig, d: bytearray) -> int:
  """BYD nibble-sum checksum. byte_key 0xAF; checksum in last byte."""
  del address, sig
  byte_key = 0xAF
  sum_first = 0
  sum_second = 0
  for i in range(len(d) - 1):
    sum_first += d[i] >> 4
    sum_second += d[i] & 0xF
  remainder = (sum_second >> 4) & 0xFF
  sum_first += byte_key & 0xF
  sum_second += byte_key >> 4
  inv_first = (-sum_first + 0x9) & 0xF
  inv_second = (-sum_second + 0x9) & 0xF
  return (((inv_first + (5 - remainder)) & 0xF) << 4 | inv_second) & 0xFF


def create_can_steer_command(packer, steer_angle, steer_req, is_standstill, ecu_fault, recovery_btn):
  set_me_xe = 0xE if is_standstill else 0xB
  eps_ok = not steer_req
  if recovery_btn:
    eps_ok = ecu_fault
  # BYD panda safety expects a neutral steering command when steering is inactive.
  steer_angle_cmd = steer_angle if steer_req else 0
  values = {
    "STEER_REQ": steer_req,
    # to recover from ecu fault, it must be momentarily pulled low.
    "EPS_OK": eps_ok,
    "STEER_ANGLE": steer_angle_cmd,
    # must be 0x1 to steer
    "SET_ME_X01": 0x1 if steer_req else 0,
    # 0xB fault lesser, maybe higher value fault lesser, 0xB also seem to have the highest angle limit at high speed.
    "SET_ME_XE": set_me_xe if steer_req else 0,
    "SET_ME_FF": 0xFF,
    "SET_ME_F": 0xF,
    "SET_ME_1_1": 1,
    "SET_ME_1_2": 1,
    "UNKNOWN": 2773 if steer_req else 0,
  }

  return packer.make_can_msg("STEERING_MODULE_ADAS", 0, values)


def create_accel_command(packer, accel, enabled, accel_mult, brake_hold):
  accel = max(min(accel * accel_mult, 30.0), -80.0)
  accel_factor = 12 if accel >= 2 else 5 if accel < 0 else 11
  enabled &= not brake_hold

  if brake_hold:
    accel = 0

  values = {
    "ACCEL_CMD": accel,
    # always 25
    "SET_ME_25_1": 25,
    "SET_ME_25_2": 25,
    "ACC_ON_1": enabled,
    "ACC_ON_2": enabled,
    # some unknown state, 12 when accel, below 11 when braking, 11 when cruising
    "ACCEL_FACTOR": accel_factor if enabled else 0,
    # some unknown state, 0 when not engaged, 3/4 when accel, 8/9 when accel uphill, 1 when braking (all speculation)
    "DECEL_FACTOR": 8 if enabled else 0,
    "SET_ME_X8": 8,
    "SET_ME_1": 1,
    "SET_ME_XF": 0xF,
    "CMD_REQ_ACTIVE_LOW": 0 if enabled else 1,
    "ACC_REQ_NOT_STANDSTILL": enabled,
    "ACC_CONTROLLABLE_AND_ON": enabled,
    "ACC_OVERRIDE_OR_STANDSTILL": brake_hold,
    "STANDSTILL_STATE": brake_hold,
    "STANDSTILL_RESUME": 0,
  }

  return packer.make_can_msg("ACC_CMD", 0, values)


def pack_lkas_hud_status_passthrough(ahb, tsr_status):
  # SET_ME_XFF (8 bits) + TSR_STATUS (3 bits) are continuous in LKAS_HUD_ADAS.
  return ((int(ahb) & 0xFF) << 3) | (int(tsr_status) & 0x7)


def unpack_lkas_hud_status_passthrough(chunk):
  chunk = int(chunk)
  ahb = (chunk >> 3) & 0xFF
  tsr_status = chunk & 0x7
  return ahb, tsr_status


def create_cam_lkas_hud(packer, lat_active, lss_state, lss_alert, tsr,
                    hma, pt2, pt3, pt4, pt5, hud_status_passthrough, lka_on,
                    hand_on_wheel_warning):
  ahb_from_chunk, passthrough_from_chunk = unpack_lkas_hud_status_passthrough(hud_status_passthrough)
  values = {
    "STEER_ACTIVE_ACTIVE_LOW": lka_on,
    "LEFT_LANE_VISIBLE": lat_active,
    "LKAS_ENABLED": lat_active,
    "RIGHT_LANE_VISIBLE": lat_active,
    "LSS_STATE": lss_state,
    "SET_ME_1_2": 1,
    "SETTINGS": lss_alert,
    "TSR_STATUS": passthrough_from_chunk,
    "SET_ME_XFF": ahb_from_chunk,
    "HAND_ON_WHEEL_WARNING": bool(hand_on_wheel_warning),
    "TSR": tsr,
    "HMA": 0, # Could be red lane related (the first bit from the left)
    "PT2": pt2,
    "PT3": pt3,
    "PT4": pt4,
    "PT5": 0, # Could be red lane related
  }

  return packer.make_can_msg("LKAS_HUD_ADAS", 0, values)


def send_buttons(packer, state, cancel, bus):
  values = {
    "SET_BTN": state,
    "RES_BTN": state,
    "SET_ME_1_1": 1,
    "SET_ME_1_2": 1,
    "ACC_ON_BTN": cancel,
  }
  return packer.make_can_msg("PCM_BUTTONS", bus, values)


def create_resume_sequence(packer, idle_dat: bytes, bus: int):
  """Stock ACC SNG SET+RES burst for Seal/SL7/Shark; clone idle PCM_BUTTONS, overlay press."""
  if len(idle_dat) < 8:
    return None
  _, press_dat, _ = send_buttons(packer, 1, 0, bus)
  msgs, counter = [], (idle_dat[6] >> 4) & 0xF
  for _ in range(3):
    counter = (counter + 1) & 0xF
    dat = bytearray(idle_dat)
    dat[0], dat[1] = press_dat[0], press_dat[1]
    dat[6] = (dat[6] & 0x0F) | ((counter & 0xF) << 4)
    dat[7] = cam_lka_checksum(0x3B0, None, dat)
    msgs.append((0x3B0, bytes(dat), bus))
  return msgs


# Module-level state for realistic torque ramp-up simulation
_torque_spoof_state = {
  "current_torque_offset": 0.0,
  "target_torque": 0.0,
  "ramp_rate": 3.0,
  "max_torque": 10.0,
}


def create_steering_torque_spoof_camera(packer, lat_active, main_torque, spoof):
  if spoof:
    if abs(_torque_spoof_state["target_torque"]) < 0.1:
      _torque_spoof_state["target_torque"] = random.uniform(SPOOF_TARGET_MIN, _torque_spoof_state["max_torque"])
      if random.random() < SPOOF_TARGET_NEGATIVE_PROB:
        _torque_spoof_state["target_torque"] = -_torque_spoof_state["target_torque"]

    target = _torque_spoof_state["target_torque"]
    current = _torque_spoof_state["current_torque_offset"]
    ramp = _torque_spoof_state["ramp_rate"]
    if abs(target - current) > 0.1:
      _torque_spoof_state["current_torque_offset"] = rate_limit(target, current, -ramp, ramp)
    else:
      if random.random() < SPOOF_VARIATION_PROB:
        _torque_spoof_state["target_torque"] = random.uniform(
          SPOOF_TARGET_VARIATION_MIN, _torque_spoof_state["max_torque"]
        )
        if random.random() < 0.5:
          _torque_spoof_state["target_torque"] = -_torque_spoof_state["target_torque"]
  else:
    current = _torque_spoof_state["current_torque_offset"]
    if abs(current) > 0.1:
      ramp = _torque_spoof_state["ramp_rate"]
      _torque_spoof_state["current_torque_offset"] = rate_limit(0.0, current, -ramp, ramp)
    else:
      _torque_spoof_state["current_torque_offset"] = 0.0
      _torque_spoof_state["target_torque"] = 0.0

  main_torque += _torque_spoof_state["current_torque_offset"]

  values = {
    "MAIN_TORQUE": main_torque,
    "STATE": 10 if lat_active else 9,
    "CURVATURE": 0,
    "UNKNOWN_TORQUE": 0,
    "STEER_ACTIVE": lat_active,
    "STEER_STATE": 0 if lat_active else 6,
  }

  return packer.make_can_msg("STEERING_TORQUE", 2, values)


def mpc_lka_checksum(byte_key: int, dat: bytes | bytearray) -> int:
  first_bytes_sum = sum(byte >> 4 for byte in dat)
  second_bytes_sum = sum(byte & 0xF for byte in dat)
  remainder = second_bytes_sum >> 4
  second_bytes_sum += byte_key >> 4
  first_bytes_sum += byte_key & 0xF
  first_part = ((-first_bytes_sum + 0x9) & 0xF)
  second_part = ((-second_bytes_sum + 0x9) & 0xF)
  return (((first_part + (-remainder + 5)) << 4) + second_part) & 0xFF


def create_steering_control(packer, cam_msg: dict, req_torque: int, req_prepare: int, active: int, hud_control, counter: int):
  """MPC -> Panda -> EPS: inject ACC_MPC_STATE (790) on ESC bus with LKAS torque."""
  values = {s: cam_msg[s] for s in [
    "AutoFullBeamState",
    "LeftLaneState",
    "LKAS_Config",
    "SETME2_0x1",
    "MPC_State",
    "AutoFullBeam_OnOff",
    "LKAS_Output",
    "LKAS_Active",
    "SETME3_0x0",
    "TrafficSignRecognition_OnOff",
    "SETME4_0x0",
    "SETME5_0x1",
    "RightLaneState",
    "LKAS_State",
    "TrafficSignRecognition_Result",
    "LKAS_AlarmType",
    "SETME7_0x3",
  ]}

  values["ReqHandsOnSteeringWheel"] = 0
  values["LKAS_ReqPrepare"] = req_prepare
  values["Counter"] = counter

  if active:
    mpc_state = values["MPC_State"]
    values.update({
      "LKAS_Output": req_torque,
      "LKAS_Active": 1,
      "LKAS_State": 4 if mpc_state == 2 else 2,
      "LeftLaneState": 3 if hud_control.leftLaneDepart else int(hud_control.leftLaneVisible) + 1,
      "RightLaneState": 3 if hud_control.rightLaneDepart else int(hud_control.rightLaneVisible) + 1,
    })
  else:
    values.update({
      "LKAS_Output": 0,
      "LKAS_Active": 0,
    })

  data = packer.make_can_msg("ACC_MPC_STATE", CANBUS.main_bus, values)[1]
  values["CheckSum"] = mpc_lka_checksum(0xAF, data)
  return packer.make_can_msg("ACC_MPC_STATE", CANBUS.main_bus, values)


def create_fake_318(packer, esc_msg: dict, faketorque: float, lkas_reqprepare: bool, lkas_active: bool, enabled: bool, counter: int):
  """Inject ACC_EPS_STATE (792) on MPC bus so stock MPC stays satisfied."""
  values = {s: esc_msg[s] for s in [
    "LKAS_Prepared",
    "CruiseActivated",
    "TorqueFailed",
    "SETME1_0x1",
    "SteerWarning",
    "SteerErrorCode",
    "MainTorque",
    "SETME3_0x1",
    "SETME4_0x3",
    "SteerDriverTorque",
    "SETME5_0xFF",
    "SETME6_0xFFF",
  ]}

  values["ReportHandsNotOnSteeringWheel"] = 0
  values["Counter"] = counter

  if enabled:
    if lkas_active:
      values.update({
        "LKAS_Prepared": 0,
        "CruiseActivated": 1,
        "MainTorque": faketorque,
      })
    elif lkas_reqprepare:
      values.update({
        "LKAS_Prepared": 1,
        "CruiseActivated": 0,
        "MainTorque": 0,
      })
    else:
      values.update({
        "LKAS_Prepared": 0,
        "CruiseActivated": 0,
        "MainTorque": 0,
      })

  data = packer.make_can_msg("ACC_EPS_STATE", CANBUS.cam_bus, values)[1]
  values["CheckSum"] = mpc_lka_checksum(0xAF, data)
  return packer.make_can_msg("ACC_EPS_STATE", CANBUS.cam_bus, values)
