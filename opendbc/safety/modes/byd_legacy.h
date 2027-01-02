#ifndef SAFETY_MODES_BYD_LEGACY_H
#define SAFETY_MODES_BYD_LEGACY_H

#include "opendbc/safety/declarations.h"

static uint8_t byd_legacy_get_counter(const CANPacket_t *msg) {
  // Speed uses the high nibble; cruise status uses the low nibble.
  return (msg->addr == 0x1F0U) ? (msg->data[6] >> 4) : (msg->data[6] & 0xFU);
}

static uint32_t byd_legacy_get_checksum(const CANPacket_t *msg) {
  return msg->data[7];
}

static uint32_t byd_legacy_compute_checksum(const CANPacket_t *msg) {
  uint8_t sum = 0;
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  return 0xFFU - (uint32_t)sum;
}

#define BYD_LEGACY_ACC_MPC_STATE        0x316U
#define BYD_LEGACY_ACC_EPS_STATE        0x318U
#define BYD_LEGACY_ACC_CMD              0x32EU
#define BYD_LEGACY_PCM_BUTTONS          0x3B0U
#define BYD_LEGACY_STEER_ANGLE          287U
#define BYD_LEGACY_DRIVE_STATE          578U
#define BYD_LEGACY_PCM_STOCK            944U
#define BYD_LEGACY_ACC_HUD              813U
#define BYD_LEGACY_WHEEL_SPEED          496U
#define BYD_LEGACY_VEHICLE_MOVING_THRSLD 0.01f

#define BYD_LEGACY_RX_OPTS .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .max_counter = 0U

#define BYD_LEGACY_RX_LINE(ADDR, BUS, LEN, HZ) \
  {.msg = {{(ADDR), (BUS), (LEN), (HZ), BYD_LEGACY_RX_OPTS}, {0}, {0}}}

static void byd_legacy_pcm_cruise_from_hud_acc_state(const CANPacket_t *msg) {
  const uint8_t acc_state = (uint8_t)((msg->data[2] >> 3U) & 0x7U);
  const bool engaged = (acc_state == 3U) || (acc_state == 5U);
  safety.byd_cruise_engaged = engaged;
  pcm_cruise_check(engaged);
}

static void byd_legacy_update_drive_state(const CANPacket_t *msg) {
  safety.gas_pressed = ((msg->data[3] & 0x7FU) > 0U);
  safety.byd_drive_brake_pressed = ((msg->data[4] >> 5U) & 1U) != 0U;
  safety.brake_pressed = safety.byd_drive_brake_pressed;
}

static void byd_legacy_update_wheel_speed_clean(const CANPacket_t *msg) {
  const uint16_t speed_kph_raw = (uint16_t)(GET_BYTES_LE(msg, 0, 2) & 0xFFFFU);
  const float speed = (float)speed_kph_raw * 0.1f * (1.0f / 3.6f);
  safety.vehicle_moving = speed >= BYD_LEGACY_VEHICLE_MOVING_THRSLD;
  UPDATE_VEHICLE_SPEED(speed);
}

static void byd_legacy_rx_hook(const CANPacket_t *msg) {
  const int bus = (int)msg->bus;
  const int addr = (int)msg->addr;

  if (bus == 0) {
    if (addr == (int)BYD_LEGACY_STEER_ANGLE) {
      const uint32_t angle_meas_raw = GET_BYTES_LE(msg, 0, 2) & 0xFFFFU;
      update_sample(&safety.angle_meas, to_signed((int)angle_meas_raw, 16));
    }

    if (addr == (int)BYD_LEGACY_DRIVE_STATE) {
      byd_legacy_update_drive_state(msg);
    }

    if (addr == (int)BYD_LEGACY_WHEEL_SPEED) {
      byd_legacy_update_wheel_speed_clean(msg);
    }

    if (addr == (int)BYD_LEGACY_ACC_EPS_STATE) {
      const uint32_t torque_high = msg->data[2] & 0x0FU;
      const uint32_t torque_low = msg->data[1];
      const uint32_t torque_raw = (torque_high << 8U) | torque_low;
      update_sample(&safety.torque_meas, to_signed((int)torque_raw, 12));
    }

    if (addr == (int)BYD_LEGACY_PCM_STOCK) {
      const bool set_pressed = (((msg->data[0] >> 3U) & 1U) != 0U);
      const bool res_pressed = (((msg->data[0] >> 4U) & 1U) != 0U);
      const bool icc_pressed = (((msg->data[0] >> 6U) & 1U) != 0U);
      const bool acc_pressed = (((msg->data[2] >> 3U) & 1U) != 0U);
      const bool cancel_pressed = (((msg->data[2] >> 3U) & 1U) != 0U);
      if (set_pressed || res_pressed || icc_pressed || acc_pressed) {
        enter_controls();
      }
      if (cancel_pressed) {
        exit_controls();
      }
    }

    if (addr == (int)BYD_LEGACY_ACC_HUD) {
      byd_legacy_pcm_cruise_from_hud_acc_state(msg);
    }
  }

  if (safety.byd_cruise_engaged) {
    enter_controls();
  }
}

static bool byd_legacy_tx_pcm_buttons_violation(const CANPacket_t *msg) {
  const bool set_pressed = ((msg->data[0] >> 3U) & 1U) != 0U;
  const bool res_pressed = ((msg->data[0] >> 4U) & 1U) != 0U;
  const bool lkas_pressed = ((msg->data[0] >> 6U) & 1U) != 0U;
  const bool dec_distance_pressed = (msg->data[1] & 0x80U) != 0U;
  const bool inc_distance_pressed = (msg->data[2] & 0x01U) != 0U;
  const bool acc_on_pressed = ((msg->data[2] >> 3U) & 1U) != 0U;
  return set_pressed || res_pressed || lkas_pressed || dec_distance_pressed || inc_distance_pressed ||
         (acc_on_pressed && !safety.byd_cruise_engaged);
}

static bool byd_legacy_tx_hook(const CANPacket_t *msg) {
  const int addr = (int)msg->addr;
  const int bus = (int)msg->bus;
  bool violation = false;

  if (addr == (int)BYD_LEGACY_PCM_BUTTONS) {
    violation = byd_legacy_tx_pcm_buttons_violation(msg);
  } else if ((bus == 0) && (addr == (int)BYD_LEGACY_ACC_MPC_STATE)) {
    static const TorqueSteeringLimits BYD_LEGACY_MPC_LKA_STEERING_LIMITS = {
      .max_torque = 300,
      .max_rate_up = 9,
      .max_rate_down = 9,
      .max_torque_error = 80,
      .max_rt_delta = 113,
      .type = TorqueMotorLimited,
    };
    const uint32_t torque_high = msg->data[3] & 0x07U;
    const uint32_t torque_low = msg->data[2];
    const uint32_t torque_raw = (torque_high << 8U) | torque_low;
    const int desired_torque = to_signed((int)torque_raw, 11);
    const bool steer_req = ((msg->data[3] >> 4) & 1U) != 0U;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, BYD_LEGACY_MPC_LKA_STEERING_LIMITS);
  } else {
    /* no action */
  }
  return !violation;
}

static bool byd_legacy_fwd_hook(int bus_num, int addr) {
  bool block = false;

  if ((bus_num == 0) && (addr == (int)BYD_LEGACY_ACC_EPS_STATE)) {
    block = true;
  } else if ((bus_num == 2) && ((addr == (int)BYD_LEGACY_ACC_MPC_STATE) || (addr == (int)BYD_LEGACY_ACC_CMD))) {
    block = true;
  } else {
    /* no action */
  }
  return block;
}

static safety_config byd_legacy_init(uint16_t param) {
  SAFETY_UNUSED(param);
  safety.byd_cruise_engaged = false;
  safety.byd_drive_brake_pressed = false;

  static const CanMsg BYD_LEGACY_TX_MSGS[] = {
    {0x316, 0, 8, .check_relay = true},
    {0x318, 2, 8, .check_relay = false},
  };

  static const RxCheck byd_legacy_rx_checks[] = {
    BYD_LEGACY_RX_LINE(287, 0, 5, 100U),
    BYD_LEGACY_RX_LINE(496, 0, 8, 50U),
    BYD_LEGACY_RX_LINE(578, 0, 8, 50U),
    BYD_LEGACY_RX_LINE(834, 0, 8, 50U),
    BYD_LEGACY_RX_LINE(944, 0, 8, 20U),
    BYD_LEGACY_RX_LINE(792, 0, 8, 50U),
    BYD_LEGACY_RX_LINE(813, 0, 8, 50U),
    BYD_LEGACY_RX_LINE(790, 2, 8, 50U),
  };

  return BUILD_SAFETY_CFG(byd_legacy_rx_checks, BYD_LEGACY_TX_MSGS);
}

const safety_hooks byd_legacy_hooks = {
  .init = byd_legacy_init,
  .rx = byd_legacy_rx_hook,
  .tx = byd_legacy_tx_hook,
  .fwd = byd_legacy_fwd_hook,
  .get_counter = byd_legacy_get_counter,
  .get_checksum = byd_legacy_get_checksum,
  .compute_checksum = byd_legacy_compute_checksum,
};

#endif  // SAFETY_MODES_BYD_LEGACY_H
