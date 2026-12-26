#pragma once

#include "opendbc/safety/declarations.h"

// BYD Kommu platforms (Atto 3, Seal, Sealion, Song Plus, Sealion 8), ported from the camera-branch safety mode.
#define BYD_STEERING_MODULE_ADAS 0x1E2U   // 482
#define BYD_ACC_MPC_STATE        0x316U   // 790 mpc_lka LKAS command
#define BYD_ACC_EPS_STATE        0x318U   // 792 mpc_lka EPS handshake
#define BYD_ACC_CMD              0x32EU   // 814
#define BYD_PCM_BUTTONS          0x3B0U   // 944
#define BYD_STEERING_TORQUE      0x1FCU   // 508


static void byd_rx_hook(const CANPacket_t *msg) {
  int bus = (int)msg->bus;
  int addr = (int)msg->addr;

  if (bus == 0) {
    if (addr == 287) {
      uint32_t angle_meas_raw = GET_BYTES_LE(msg, 0, 2) & 0xFFFFU;
      int angle_meas_new = to_signed((int)angle_meas_raw, 16);
      update_sample(&safety.angle_meas, angle_meas_new);
    }

    // Kommu OP-long camera-LKA models use PEDAL (834) for driver accelerator input.
    // DRIVE_STATE.RAW_THROTTLE can include actuator throttle, so it must not suppress ACC_CMD.
    if (safety.byd_pedal_gas && (addr == 834)) {
      safety.gas_pressed = msg->data[0] > 0U;  // PEDAL.GAS_PEDAL, 0.01 units
      safety.byd_pedal_brake_pressed = msg->data[1] > 1U;  // PEDAL.BRAKE_PEDAL > 0.01 (scale 0.01)
      safety.brake_pressed = safety.byd_drive_brake_pressed || safety.byd_pedal_brake_pressed;
    }
    if (addr == 578) {
      if (!safety.byd_pedal_gas) {
        safety.gas_pressed = ((msg->data[3] & 0x7FU) > 0U);  // DRIVE_STATE.RAW_THROTTLE
      }
      safety.byd_drive_brake_pressed = ((msg->data[4] >> 5U) & 1U) != 0U;
      safety.brake_pressed = safety.byd_drive_brake_pressed || (safety.byd_pedal_gas && safety.byd_pedal_brake_pressed);
    }

    if (safety.byd_sealion8_dmi && (addr == 290)) {
      uint16_t fl_raw = (uint16_t)(GET_BYTES_LE(msg, 0, 2) & 0xFFFFU);
      uint16_t fr_raw = (uint16_t)(GET_BYTES_LE(msg, 2, 2) & 0xFFFFU);
      uint16_t bl_raw = (uint16_t)(GET_BYTES_LE(msg, 4, 2) & 0xFFFFU);
      uint16_t br_raw = (uint16_t)(GET_BYTES_LE(msg, 6, 2) & 0xFFFFU);
      uint32_t speed_raw_sum = (uint32_t)fl_raw + (uint32_t)fr_raw + (uint32_t)bl_raw + (uint32_t)br_raw;
      float speed = ((float)speed_raw_sum / 4.0f) * 0.1f * (1.0f / 3.6f);
      safety.vehicle_moving = speed > 0.0f;
      UPDATE_VEHICLE_SPEED(speed);
    } else if (!safety.byd_sealion8_dmi && (addr == 496)) {
      // WHEEL_SPEED: 12-bit packed wheel speeds @1+ (match dbc 0|12, 16|12, 28|12, 40|12).
      const uint64_t bits = GET_BYTES_64_LE(msg, 0, 8);
      const uint16_t fl_raw = (uint16_t)(bits & 0xFFFU);
      const uint16_t fr_raw = (uint16_t)((bits >> 16) & 0xFFFU);
      const uint16_t bl_raw = (uint16_t)((bits >> 28) & 0xFFFU);
      const uint16_t br_raw = (uint16_t)((bits >> 40) & 0xFFFU);
      const float speed = ((float)fl_raw + (float)fr_raw + (float)bl_raw + (float)br_raw) * 0.1f * (1.0f / 3.6f) * 0.25f;
      safety.vehicle_moving = speed > 0.1f;
      UPDATE_VEHICLE_SPEED(speed);
    } else {
      /* no action */
    }

    if (safety.byd_mpc_lka_engage && (addr == (int)BYD_ACC_EPS_STATE)) {
      uint32_t torque_high = msg->data[2] & 0x0FU;
      uint32_t torque_low = msg->data[1];
      uint32_t torque_raw = (torque_high << 8U) | torque_low;
      int torque_motor = to_signed((int)torque_raw, 12);
      update_sample(&safety.torque_meas, torque_motor);
    }

    if (addr == 944) {
      bool set_pressed = (((msg->data[0] >> 3U) & 1U) != 0U);
      bool res_pressed = (((msg->data[0] >> 4U) & 1U) != 0U);
      bool icc_pressed = (((msg->data[0] >> 6U) & 1U) != 0U);
      bool acc_pressed = (((msg->data[2] >> 3U) & 1U) != 0U);
      bool cancel_pressed = (((msg->data[2] >> 3U) & 1U) != 0U);

      if (set_pressed || res_pressed || icc_pressed || acc_pressed) {
        enter_controls();
      }
      if (cancel_pressed) {
        exit_controls();
      }
    }
  }

  if (safety.byd_sealion8_dmi) {
    if ((bus == 0) && (addr == 813)) {
      uint8_t state = (msg->data[5] >> 4) & 0xFU;
      bool engaged = (state == 3U) || (state == 5U) || (state == 6U) || (state == 7U);
      safety.byd_cruise_engaged = engaged;
      pcm_cruise_check(engaged);
    }
  } else if (safety.byd_mpc_lka_engage) {
    if ((bus == 0) && (addr == 813)) {
      uint8_t acc_state = (msg->data[2] >> 3) & 0x7U;
      bool engaged = (acc_state == 3U) || (acc_state == 5U);
      safety.byd_cruise_engaged = engaged;
      pcm_cruise_check(engaged);
    }
  } else if (safety.byd_alt_engage) {
    if (addr == 813) {
      uint8_t state = (msg->data[5] >> 4) & 0xFU;
      bool engaged = (state == 3U) || (state == 5U) || (state == 6U) || (state == 7U);
      safety.byd_cruise_engaged = engaged;
      pcm_cruise_check(engaged);
    }
  } else {
    if (addr == 813) {
      uint8_t acc_state = (msg->data[2] >> 3U) & 0x7U;
      bool engaged = (acc_state == 3U) || (acc_state == 5U);
      safety.byd_cruise_engaged = engaged;
      pcm_cruise_check(engaged);
    } else if (addr == 814) {
      bool engaged = ((msg->data[5] >> 4U) & 1U) != 0U;
      pcm_cruise_check(engaged);
    } else {
      /* no action */
    }
  }

  if (safety.byd_relax_controls && safety.byd_cruise_engaged) {
    enter_controls();
  }
}

static bool byd_tx_hook(const CANPacket_t *msg) {
  bool violation = false;
  int addr = (int)msg->addr;
  int bus = (int)msg->bus;

  if (addr == (int)BYD_PCM_BUTTONS) {
    bool set_pressed = ((msg->data[0] >> 3U) & 1U) != 0U;
    bool res_pressed = ((msg->data[0] >> 4U) & 1U) != 0U;
    bool lkas_pressed = ((msg->data[0] >> 6U) & 1U) != 0U;
    bool dec_distance_pressed = (msg->data[1] & 0x80U) != 0U;
    bool inc_distance_pressed = (msg->data[2] & 0x01U) != 0U;
    bool acc_on_pressed = ((msg->data[2] >> 3U) & 1U) != 0U;
    // Stock-long Kommu (Seal/Sealion7/Shark): ACC_ON_BTN is the cruise-cancel path in send_buttons().
    const bool cancel_only = acc_on_pressed && !set_pressed && !res_pressed && !lkas_pressed &&
                             !dec_distance_pressed && !inc_distance_pressed;
    violation = set_pressed || res_pressed || lkas_pressed || dec_distance_pressed || inc_distance_pressed ||
                (acc_on_pressed && !safety.byd_cruise_engaged &&
                 !(safety.byd_stock_long && cancel_only));
  } else if (safety.byd_mpc_lka_engage && (bus == 0) && (addr == (int)BYD_ACC_MPC_STATE)) {
    static const TorqueSteeringLimits BYD_MPC_LKA_STEERING_LIMITS = {
      .max_torque = 300,
      .max_rate_up = 9,
      .max_rate_down = 9,
      .max_torque_error = 80,
      .max_rt_delta = 113,
      .type = TorqueMotorLimited,
    };
    uint32_t torque_high = msg->data[3] & 0x07U;
    uint32_t torque_low = msg->data[2];
    uint32_t torque_raw = (torque_high << 8U) | torque_low;
    int desired_torque = to_signed((int)torque_raw, 11);
    bool steer_req = ((msg->data[3] >> 4) & 1U) != 0U;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, BYD_MPC_LKA_STEERING_LIMITS);
  } else if (addr == (int)BYD_STEERING_MODULE_ADAS) {
    uint32_t desired_angle_raw = GET_BYTES_LE(msg, 3, 2) & 0xFFFFU;
    int desired_angle = to_signed((int)desired_angle_raw, 16);
    bool lka_active = ((msg->data[2] >> 5) & 1U) != 0U;
    static const AngleSteeringLimits BYD_STEERING_LIMITS = {
      .max_angle = 3900,  // 390 deg in 0.1 degree CAN units
      .angle_deg_to_can = 10.f,
      .frequency = 50U,
    };
    static const AngleSteeringParams BYD_STEERING_PARAMS = {
      .slip_factor = -0.0006247065693306035f,  // calc_slip_factor(VM) for BYD_ATTO_3
      .steer_ratio = 16.f,
      .wheelbase = 2.72f,
    };
    // Kommu BYD packers send angle 0 when STEER_REQ is clear. The 1.0 VM inactive
    // check instead requires the command to track the measured wheel angle, which
    // rejected nearly every inactive 0x1E2 frame on the Seal 6 drive.
    if (!lka_active) {
      violation = desired_angle != 0;
      // Keep the rate limiter anchored to the measured wheel angle while inactive.
      safety.desired_angle_last = safety.angle_meas.values[0];
    } else {
      violation = steer_angle_cmd_checks_vm(desired_angle, lka_active, BYD_STEERING_LIMITS, BYD_STEERING_PARAMS);
    }
  } else if (addr == (int)BYD_ACC_CMD) {
    if (safety.byd_stock_long) {
      violation = true;
    } else {
      static const LongitudinalLimits BYD_LONG_LIMITS = {
        .max_accel = 135,
        .min_accel = 20,
        .inactive_accel = 100,
      };
      violation = longitudinal_accel_checks((int)msg->data[0], BYD_LONG_LIMITS);
    }
  } else {
    /* no action */
  }
  return !violation;
}

static bool byd_fwd_hook(int bus_num, int addr) {
  bool block = false;

  if (safety.byd_mpc_lka_engage) {
    if ((bus_num == 0) && (addr == (int)BYD_ACC_EPS_STATE)) {
      block = true;
    } else if ((bus_num == 2) && ((addr == (int)BYD_ACC_MPC_STATE) || (addr == (int)BYD_ACC_CMD))) {
      block = true;
    } else {
      /* no action */
    }
  } else if (bus_num == 0) {
    bool is_torque_msg = (addr == (int)BYD_STEERING_TORQUE);
    block = is_torque_msg && safety.byd_steering_torque_spoof;
  } else if (bus_num == 2) {
    bool is_lkas_msg = (addr == 0x1E2) || (addr == 0x316);
    bool is_acc_msg = (addr == (int)BYD_ACC_CMD);
    block = is_lkas_msg || (is_acc_msg && !safety.byd_stock_long && !safety.byd_sealion8_dmi);
  } else {
    /* no action */
  }
  return block;
}

static safety_config byd_init(uint16_t param) {
  safety.byd_alt_engage = false;
  safety.byd_steering_torque_spoof = false;
  safety.byd_mpc_lka_engage = false;
  safety.byd_relax_controls = false;
  safety.byd_stock_long = false;
  safety.byd_sealion8_dmi = false;
  safety.byd_pedal_gas = false;
  safety.byd_cruise_engaged = false;

  safety_config cfg;
  static const CanMsg BYD_TX_MSGS[] = {
    {0x1E2, 0, 8, .check_relay = true},
    {0x316, 0, 8, .check_relay = true},
    {0x32E, 0, 8, .check_relay = false},
    {0x3B0, 0, 8, .check_relay = false},
    {0x3B0, 2, 8, .check_relay = false},
    {0x1FC, 2, 8, .check_relay = false},
  };
  static const CanMsg BYD_TX_MSGS_NO_TORQUE_SPOOF[] = {
    {0x1E2, 0, 8, .check_relay = true},
    {0x316, 0, 8, .check_relay = true},
    {0x32E, 0, 8, .check_relay = false},
    {0x3B0, 0, 8, .check_relay = false},
  };
  // Stock longitudinal: forward camera ACC_CMD and do not allow openpilot to TX it.
  static const CanMsg BYD_TX_MSGS_STOCK_LONG[] = {
    {0x1E2, 0, 8, .check_relay = true},
    {0x316, 0, 8, .check_relay = true},
    {0x3B0, 0, 8, .check_relay = false},
    {0x3B0, 2, 8, .check_relay = false},
    {0x1FC, 2, 8, .check_relay = false},
  };

  static const RxCheck byd_rx_checks[] = {
    {.msg = {{287, 0, 5, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{496, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{508, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{834, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{578, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{944, 0, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{813, 2, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{814, 2, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };

  cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS_NO_TORQUE_SPOOF);
  if (param == 1U) {
    safety.byd_steering_torque_spoof = true;
    safety.byd_pedal_gas = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS);
  } else if (param == 2U) {
    // Seal / Sealion 7 / Shark: KA2 intercept leaves camera ACC HUD and ACC_CMD on bus 2.
    static const RxCheck byd_rx_checks_alt[] = {
      {.msg = {{287, 0, 5, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{496, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{508, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{834, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{578, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{944, 0, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{813, 2, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{814, 2, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    };
    safety.byd_alt_engage = true;
    safety.byd_steering_torque_spoof = true;
    safety.byd_pedal_gas = true;
    safety.byd_relax_controls = true;
    safety.byd_stock_long = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks_alt, BYD_TX_MSGS_STOCK_LONG);
  } else if ((param == 3U) || (param == 7U)) {
    safety.byd_alt_engage = true;
    safety.byd_steering_torque_spoof = true;
    safety.byd_pedal_gas = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS);
  } else if (param == 5U) {
    safety.byd_alt_engage = true;
    safety.byd_steering_torque_spoof = true;
    safety.byd_stock_long = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS_STOCK_LONG);
  } else if (param == 6U) {
    static const CanMsg BYD_TX_MSGS_SEALION8_DMI[] = {
      {0x1E2, 0, 8, .check_relay = true},
      {0x316, 0, 8, .check_relay = true},
      {0x32E, 0, 8, .check_relay = false},
      {0x3B0, 0, 8, .check_relay = false},
      {0x1FC, 2, 8, .check_relay = false},
    };
    static const RxCheck byd_rx_checks_sealion8_dmi[] = {
      {.msg = {{287, 0, 5, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{290, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{508, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{834, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{944, 0, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{813, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    };
    safety.byd_sealion8_dmi = true;
    safety.byd_steering_torque_spoof = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks_sealion8_dmi, BYD_TX_MSGS_SEALION8_DMI);
  } else if (param == 4U) {
    static const CanMsg BYD_MPC_LKA_TX_MSGS[] = {
      {0x316, 0, 8, .check_relay = true},
      {0x318, 2, 8, .check_relay = false},
    };
    static const RxCheck byd_rx_checks_mpc_lka[] = {
      {.msg = {{287, 0, 5, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{496, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{834, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{944, 0, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{792, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{813, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
      {.msg = {{790, 2, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    };
    safety.byd_mpc_lka_engage = true;
    safety.byd_relax_controls = true;
    cfg = BUILD_SAFETY_CFG(byd_rx_checks_mpc_lka, BYD_MPC_LKA_TX_MSGS);
  } else {
    /* no action */
  }
  return cfg;
}

const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
  .fwd = byd_fwd_hook,
};
