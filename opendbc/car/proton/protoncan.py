import math

from opendbc.car.crc import CRC8H2F

ACC_RESUME_MODE_PULSE_NS = 80_000_000


def proton_cruise_enabled(acc_req, standstill_req):
  """Return stock ACC engagement state from the two engagement signals."""
  return bool(acc_req or standstill_req)


def proton_should_send_acc_cmd(long_active, gas_override):
  """Only transmit ACC control while openpilot is controlling or overriding gas."""
  return long_active or gas_override


def proton_checksum(address: int, sig, d: bytearray) -> int:
  """CRC8 8H2F/AUTOSAR. Checksum in last byte; CRC over bytes 0..size-2, final XOR 0xFF."""
  del address, sig
  crc = 0xFF
  for i in range(len(d) - 1):
    crc ^= d[i]
    crc = CRC8H2F[crc]
  return crc ^ 0xFF


def create_can_steer_command(packer, steer, steer_req, wheel_touch_warning, wheel_touch_warning_2,
                             lks_aux, lks_audio, lks_tactile, lks_assist_mode, lka_enable, ldw_steering,
                             new_lka):

  steer_cmd = abs(steer) if steer_req else 0
  values = {
    "LKA_ENABLE": lka_enable,
    "LKAS_ENGAGED": steer_req,
    "LKAS_LINE_ACTIVE": steer_req,
    "STEER_CMD": steer_cmd,
    "STEER_DIR": steer <= 0,
    "LDW_READY": 1,
    "LDW_STEERING": ldw_steering,
    "SET_ME_1": 1,
    "NEW_LKA": new_lka, # Currently only for X90, pre-FL X50 needs to be False or LKS cannot be changed
    # Keep the dashboard LKS icon on; passing stock status makes it flash.
    "LKS_STATUS": 1,
    "STOCK_LKS_AUX": lks_aux,
    "LKS_WARNING_AUDIO_TYPE": lks_audio,
    "LKS_WARNING_TACTILE_TYPE": lks_tactile,
    "LKS_ASSIST_MODE": lks_assist_mode,
    "HAND_ON_WHEEL_WARNING": wheel_touch_warning,
    "HAND_ON_WHEEL_WARNING_2": wheel_touch_warning_2,
  }

  return packer.make_can_msg("ADAS_LKAS", 0, values)


def create_acc_cmd(packer, accel_cmd, long_active, gas_override, car_standstill, stock_values,
                   simulate_standstill=False, resume_phase=None, resume_mode_pulse=False):

  active = gas_override or long_active # long_active is False when gas override, so gas override needs to be checked first.
  car_standstill = car_standstill and long_active and not gas_override
  simulate_standstill = simulate_standstill and car_standstill
  resume_move = simulate_standstill and resume_phase is not None and resume_phase > 0
  stop_hold = car_standstill and not resume_move
  use_stock_cmd = gas_override or (car_standstill and not simulate_standstill)

  if simulate_standstill and stop_hold:
    cmd = -31
  elif resume_move:
    cmd = accel_cmd
  else:
    cmd = stock_values["CMD"] if use_stock_cmd else 0 if not long_active else accel_cmd

  # Preserve each stock companion offset while replacing the main command.
  # X50 stock normally sends both companion commands at the main command value.
  cmd_aux_1, cmd_aux_2 = cmd, cmd

  # Use the DBC signal metadata to match CANPacker's CMD quantisation.
  cmd_signal = packer.dbc.name_to_msg["ACC_CMD"].sigs["CMD"]
  motion_cmd = math.floor((cmd - cmd_signal.offset) / cmd_signal.factor + 0.5) * cmd_signal.factor + cmd_signal.offset
  if simulate_standstill:
    acc_req = active and resume_phase != 0
    standstill_req = not resume_move
    stationary = stop_hold
    unknown1 = stop_hold
    motion_mode = 5 if stop_hold else 14 if resume_mode_pulse else 6
    accel_allowed = 1
    rising_engage = resume_move and resume_phase == 1
    brake_engaged = stock_values["BRAKE_ENGAGED"]
  else:
    acc_req = stock_values["ACC_REQ"] if car_standstill else active
    standstill_req = stock_values["STANDSTILL_REQ"]
    stationary = car_standstill and stock_values["STATIONARY"]
    unknown1 = car_standstill and stock_values["UNKNOWN1"]
    motion_mode = (
      stock_values["ACC_MOTION_MODE"] if use_stock_cmd else
      4 if (not long_active or motion_cmd < 0) else 6 if motion_cmd > 0 else 1
    )
    accel_allowed = stock_values["ACCEL_ALLOWED"] if stop_hold or not long_active else 1
    rising_engage = stock_values["RISING_ENGAGE"]
    brake_engaged = stock_values["BRAKE_ENGAGED"]

  values = {
    "ACC_REQ": acc_req,
    "CRUISE_DISABLED": not active,
    "CMD": cmd,
    "CMD_AUX_1": cmd_aux_1,
    "CMD_AUX_2": cmd_aux_2,
    "SET_ME_1": 1,

    # This byte changes across vehicles and during the stock resume sequence, so pass it through.
    "ACC_AUX_BYTE": stock_values["ACC_AUX_BYTE"],

    "STANDSTILL_REQ": standstill_req,
    "STATIONARY": stationary,
    "UNKNOWN1": unknown1,

    # X50 uses a short mode-14 launch pulse before positive-command mode 6.
    "ACC_MOTION_MODE": motion_mode,
    "ACCEL_ALLOWED": accel_allowed,
    "BRAKE_ENGAGED": brake_engaged,
    "RISING_ENGAGE": rising_engage,
  }

  return packer.make_can_msg("ACC_CMD", 0, values)


def send_buttons(packer, send_cruise=True):
  if send_cruise:
    values = {"CRUISE_BTN": 1}
  else:
    values = {
      "SET_BUTTON": 0,
      "RES_BUTTON": 1,
      "NEW_SIGNAL_1": 1,
      "RES_AUX": 1,
      "SET_ME_BUTTON_PRESSED": 1,
    }

  return packer.make_can_msg("ACC_BUTTONS", 2, values)


def create_steering_torque_spoof(packer, stock):
  addr, dat, bus = packer.make_can_msg("STEERING_TORQUE", 2, {**stock, "MAIN_TORQUE": 125})
  dat = bytearray(dat); dat[7] = proton_checksum(addr, None, dat)
  return addr, bytes(dat), bus
