#ifndef SAFETY_MODES_MERCEDES_H
#define SAFETY_MODES_MERCEDES_H

#include "opendbc/safety/declarations.h"

// Mercedes-Benz W166/X166 with the harness at the N93/7 central gateway on CAN E2.
// Signal layout from the Xentry 166/292 K-matrix; scaling and cycle times are not yet validated on a car.

#define MERCEDES_STA_RS        0x0D1U  // EPS: driver torque
#define MERCEDES_DTQ_RQ1       0x0E1U  // gateway -> EPS: rack force request (DISTRONIC PLUS Steer Assist)
#define MERCEDES_ENG_RS3       0x105U  // ECM: accelerator pedal
#define MERCEDES_BRK_STAT      0x005U  // ESP: brake pedal
#define MERCEDES_WHL_STAT2     0x203U  // ESP: wheel speeds
#define MERCEDES_LDC_DISP_RQ   0x38BU  // ESP: DISTRONIC state

static uint8_t mercedes_get_counter(const CANPacket_t *msg) {
  // legacy MC_* counters: byte 6 high nibble
  return msg->data[6] >> 4;
}

static uint32_t mercedes_get_checksum(const CANPacket_t *msg) {
  return msg->data[7];
}

static uint32_t mercedes_compute_checksum(const CANPacket_t *msg) {
  // CRC-8/SAE-J1850 over bytes 0-6
  uint8_t crc = 0xFFU;
  for (int i = 0; i < 7; i++) {
    crc = crc8_update(crc, msg->data[i], 0x1DU);
  }
  return (uint8_t)(~crc);
}

static void mercedes_rx_hook(const CANPacket_t *msg) {
  // WHL_STAT2.WhlRPM_*: 14 bits per wheel
  if (msg_matches(msg, MERCEDES_WHL_STAT2, 0U)) {
    bool moving = false;
    for (int i = 0; i < 8; i += 2) {
      uint32_t whl_rpm = GET_BYTES_BE(msg, i, 2) & 0x3FFFU;
      moving = moving || (whl_rpm != 0U);
    }
    safety.vehicle_moving = moving;
  }

  // STA_RS.StW_Trq_EPS: signed 14 bits
  if (msg_matches(msg, MERCEDES_STA_RS, 0U)) {
    int torque_driver_new = to_signed(GET_BYTES_BE(msg, 0, 2) & 0x3FFFU, 14);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // ENG_RS3.AccelPdlPosn
  if (msg_matches(msg, MERCEDES_ENG_RS3, 0U)) {
    safety.gas_pressed = msg->data[3] != 0U;
  }

  // BRK_STAT.BrkPdl_Stat: 1 = PSD
  if (msg_matches(msg, MERCEDES_BRK_STAT, 0U)) {
    safety.brake_pressed = ((msg->data[0] >> 4) & 0x3U) == 1U;
  }

  // LDC_DISP_RQ.LDC_DTR_Stat: 1 = DTR_ON
  if (msg_matches(msg, MERCEDES_LDC_DISP_RQ, 0U)) {
    pcm_cruise_check((msg->data[1] & 0xFU) == 1U);
  }
}

static bool mercedes_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits MERCEDES_STEERING_LIMITS = {
    .max_torque = 1000,
    .max_rate_up = 10,
    .max_rate_down = 20,
    .max_rt_delta = 188,
    .driver_torque_multiplier = 4,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
  };

  // The TX list dispatches only DTQ_Rq1 (0x0E1, bus 0) to this hook.
  // DTQ_AddRf_Rq: signed 12 bits from byte 2; DTQ_RfIfc_Rq: byte 6 bit 7
  int desired_torque = to_signed((GET_BYTES_BE(msg, 2, 2) >> 4) & 0xFFFU, 12);
  bool steer_req = GET_BIT(msg, 55U);
  bool violation = steer_torque_cmd_checks(desired_torque, steer_req, MERCEDES_STEERING_LIMITS);

  // only the rack force interface is used: the angle interface (DTQ_AnglIfc_Rq, byte 6 bit 6) is never requested
  if (GET_BIT(msg, 54U)) {
    violation = true;
  }

  // DTQ_Stat_RDU = DTQ_STEER (3) exactly when the rack force interface is requested; force is gated above
  bool steer_state = ((msg->data[1] >> 4) & 0xFU) == 3U;
  if (steer_state != steer_req) {
    violation = true;
  }
  return !violation;
}

static safety_config mercedes_init(uint16_t param) {
  SAFETY_UNUSED(param);

  static const CanMsg MERCEDES_TX_MSGS[] = {{MERCEDES_DTQ_RQ1, 0, 8, .check_relay = true}};

  // frequencies are conservative lower bounds; the K-matrix does not list cycle times
  static const RxCheck mercedes_rx_checks[] = {
    {.msg = {{MERCEDES_WHL_STAT2, 0, 8, .frequency = 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MERCEDES_STA_RS, 0, 8, .frequency = 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MERCEDES_ENG_RS3, 0, 8, .frequency = 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MERCEDES_BRK_STAT, 0, 8, .frequency = 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MERCEDES_LDC_DISP_RQ, 0, 8, .frequency = 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  safety_config ret;
  SET_RX_CHECKS(mercedes_rx_checks, ret);
  SET_TX_MSGS(MERCEDES_TX_MSGS, ret);
  return ret;
}

const safety_hooks mercedes_hooks = {
  .init = mercedes_init,
  .rx = mercedes_rx_hook,
  .tx = mercedes_tx_hook,
  .get_checksum = mercedes_get_checksum,
  .compute_checksum = mercedes_compute_checksum,
  .get_counter = mercedes_get_counter,
};

#endif  // SAFETY_MODES_MERCEDES_H
