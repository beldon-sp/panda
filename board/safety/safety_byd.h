#pragma once

// BYD lateral control, ported to the 0.9.x-era panda safety structure for the
// tici-compatible board (official v0.10.1 firmware does not boot on it).
// Same protocol/logic as opendbc/safety/modes/byd.h in the main repo.
//
// NOTE: keep this file in sync with opendbc/safety/modes/byd.h in the main
// repo (longitudinal port = BYD_PARAM_LONGITUDINAL below; the main-repo tree
// additionally carries MADS gating which this 0.9.x tree does not compile -
// lateral permission here is driven by pcm_cruise_check on the ACC main edge).
// Bins built from this tree report their provenance as the first token of
// get_version() (git short HEAD); record it when flashing.
//
//  param 0 (default): TORQUE path. The EPS follows the LKAS request carried in
//    ACC_MPC_STATE (0x316): LKAS_Config=LKA, LKAS_Output=steer torque,
//    LKAS_Active=actuation. Stock ACC is used for longitudinal; PCM_BUTTONS
//    (0x3B0) UP_RESETSPEED is spoofed for auto-resume from standstill.
//  param 1: experimental ANGLE path (Atto 3 style), spoofing
//    STEERING_MODULE_ADAS (0x1E2) with a desired angle.
//  param 2 (LONGITUDINAL, combines with the default torque path): OP
//    longitudinal control via transparent replacement of the radar's ACC
//    frames on bus 0 - ACC_CMD (0x32E) is the radar frame with accel
//    overridden while engaged, ACC_HUD_ADAS (0x32D) / ACC_AEB (0x32F) are
//    relays. The stock radar stays the session owner (bus-2 frames keep
//    feeding cruiseState); this flag adds the 0x32D/E/F TX whitelist entries,
//    the 0x32E accel checks and the bus2->bus0 forward block for 0x32D/E/F.
//    Mirrors opendbc/safety/modes/byd.h in the main repo (no MADS here: this
//    tree gates lateral on pcm_cruise_check/controls_allowed directly).
//  param 4 (RELAY_ONLY, dashcam forward-only bridge): the panda becomes a
//    transparent bus0<->bus2 Y-wire. Every host TX is rejected and the
//    0x316/0x1E2 forward blocks are lifted (they only exist because OP
//    re-broadcasts those addresses - in this mode it never transmits at
//    all), so the stock camera/radar reach the car exactly as they would
//    without the device. card.py selects this instead of noOutput for byd
//    when the flashed firmware advertises support ("BydFwVersion" param).
//
// TODO(Song Plus DM-i): verify LKAS_Output scaling and driver torque
// thresholds from real vehicle CAN logs. 0x122 is confirmed to read all
// zeros on this car; speed comes from 0x1F0 ESP_SPEED instead.

#define BYD_PARAM_ANGLE_STEERING 1
#define BYD_PARAM_LONGITUDINAL 2
#define BYD_PARAM_RELAY_ONLY 4

// ACC main fall hold (0x32D frames): mirrors BYD_ACC_MAIN_FALL_HOLD in
// opendbc/safety/modes/byd.h. The camera drops the main posture for ~2 s with
// no button event (route 11 t=156.4, route 12 t=200.3); hold through short
// drops so pcm_cruise_check only sees a genuine main-off. 60 frames at the
// measured 100 Hz 0x32D rate = 0.6 s, deliberately longer than OP's own 0.5 s
// carstate debounce so OP stops transmitting first.
#define BYD_ACC_MAIN_FALL_HOLD 60U

// ACC trio group window (vendor fw parity, panda_fw/byd_safety_recovered.c
// §8.3): the stock ACC domain's bus-2 frames 0x32D/0x32E/0x32F are ONE group -
// the vendor build records the trio's liveness slots together and voids the
// group bookkeeping unless all three are present. 1 s is the same conservative
// window the generic lag check uses; at the real 50 Hz rate it only trips on a
// genuinely frozen/dead domain, never on a CAN blip.
#define BYD_ACC_GROUP_TIMEOUT_US 1000000U

static bool byd_brake_pedal_pressed = false;
static bool byd_angle_steering = false;
static bool byd_longitudinal = false;
static bool byd_relay_only = false;
static unsigned int byd_acc_main_hold = 0U;  // 0x32D frames since main dropped
// ACC trio group liveness (mirrors SafetyState.byd_acc_seen_ts in the main
// repo): last µs each bus-2 ACC-domain member (0=0x32D, 1=0x32E, 2=0x32F) was
// SEEN at its source. Stored as time + 1 so 0 means "never seen".
static unsigned int byd_acc_seen_ts[3] = {0U, 0U, 0U};

static void byd_rx_hook(const CANPacket_t *to_push) {
  int bus = GET_BUS(to_push);
  int addr = GET_ADDR(to_push);

  if (bus == 0U) {
    // EPS: measured steering angle, factor 0.1 deg, little endian
    if (addr == 0x11FU) {
      int angle_meas_new = to_signed((GET_BYTES(to_push, 0, 2) & 0xFFFFU), 16);
      update_sample(&angle_meas, angle_meas_new);
    }

    // WHEEL_SPEED: 0x122 reads all zeros on Song Plus DM-i (verified on real
    // vehicle logs), so it must NOT be used for speed or motion detection.
    // Kept in the RX checks only for liveness.

    // ESP_SPEED: real vehicle speed, byte 4, factor 1 km/h (bus 0)
    if (addr == 0x1F0U) {
      uint16_t esp_speed_kph = GET_BYTE(to_push, 4);
      vehicle_moving = esp_speed_kph != 0U;
      UPDATE_VEHICLE_SPEED(esp_speed_kph / 3.6);
    }

    // PEDAL: analog gas and brake pedal, factor 0.01 (percent)
    if (addr == 0x342U) {
      gas_pressed = GET_BYTE(to_push, 0) > 1U;
      byd_brake_pedal_pressed = GET_BYTE(to_push, 1) > 1U;
    }

    // DRIVE_STATE: brake switch
    if (addr == 0x242U) {
      brake_pressed = GET_BIT(to_push, 37U) || byd_brake_pedal_pressed;
    }

    // ACC_EPS_STATE: EPS feedback to the ADAS domain
    if (addr == 0x318U) {
      int torque_driver_new = to_signed((((GET_BYTE(to_push, 4) & 0xFU) << 8) | GET_BYTE(to_push, 3)), 12);  // SteerDriverTorque 24|12
      update_sample(&torque_driver, torque_driver_new);

      int torque_meas_new = to_signed((((GET_BYTE(to_push, 2) & 0xFU) << 8) | GET_BYTE(to_push, 1)), 12);    // MainTorque 8|12
      update_sample(&torque_meas, torque_meas_new);
    }
  }

  // ACC trio group liveness (vendor fw parity, mirrors modes/byd.h): record
  // every bus-2 sighting of 0x32D/0x32E/0x32F. Only the bus-2 SOURCE counts -
  // OP's own bus-0 echoes deliberately do not, or a frozen domain would be
  // kept "alive" by our re-broadcast of its last frame (the stale-echo hazard
  // the vendor group check exists to catch, byd_safety_recovered.c §8.3).
  // +1 encoding: 0 = never seen (slot 0 is also the boot value).
  if (byd_longitudinal && (bus == 2U)) {
    if (addr == 0x32DU) {
      byd_acc_seen_ts[0] = microsecond_timer_get() + 1U;
    } else if (addr == 0x32EU) {
      byd_acc_seen_ts[1] = microsecond_timer_get() + 1U;
    } else if (addr == 0x32FU) {
      byd_acc_seen_ts[2] = microsecond_timer_get() + 1U;
    }
  }

  // ACC_HUD_ADAS: stock ACC status
  // NOTE(Song Plus DM-i): the stock DiPilot camera TXes on the camera-side
  // segment (bus 2); it never appears on bus 0.
  if ((addr == 0x32DU) && (bus == 2U)) {
    // Mirror opendbc/safety/modes/byd.h acc_main_on (port to the 0.9.x
    // structure). pcm_cruise_check here drives controls_allowed (the lateral
    // torque gate) directly, so this must be the MAIN posture (the stalk's ACC
    // main switch), NOT the radar session: lateral permission has to survive
    // brake-cancel / CANCEL / the radar's bounce blips (AccOn1 stays 1 through
    // all of them - route 11/12) because the driver never asked anything to
    // stop. The old "(state!=0 && state!=7)" formula killed lateral on the
    // camera's ~2 s main glitch (route 11 t=156.4, route 12 t=200.3: AccState
    // and AccOn1 fall together) - which is exactly the "brake / cancel-
    // activation drops lateral control" symptom. Only a genuine, sustained
    // main-off (past the fall hold) disengages lateral. The session drop is
    // absorbed by the OP longitudinal output gate (carcontroller), not here.
    uint8_t acc_state = ((GET_BYTE(to_push, 2) >> 3) & 0x7U);
    bool acc_on1 = GET_BIT(to_push, 22U);
    bool raw_main = acc_on1 || (acc_state == 1U) || (acc_state == 2U) || (acc_state == 3U) || (acc_state == 5U);
    if (raw_main) {
      byd_acc_main_hold = 0U;
    } else {
      byd_acc_main_hold += 1U;
    }
    bool acc_main = raw_main || (byd_acc_main_hold < BYD_ACC_MAIN_FALL_HOLD);
    pcm_cruise_check(acc_main);
  }
}

static bool byd_button_checks(const CANPacket_t *to_send) {
  // PCM_BUTTONS: UP_RESETSPEED spoof (SNG auto-resume) is only allowed while
  // stationary; cancel/toggle/distance buttons are never allowed
  bool violation = false;
  if (GET_ADDR(to_send) == 0x3B0U) {
    // BTN_AccUpDown_Cmd is motorola 4|2: bits 4 (msb) and 3 (lsb)
    uint8_t updown_cmd = ((GET_BYTE(to_send, 0) >> 3) & 0x3U);
    bool other_btns = GET_BIT(to_send, 6U) || GET_BIT(to_send, 8U) || GET_BIT(to_send, 15U) || GET_BIT(to_send, 16U);

    if (other_btns || vehicle_moving || (updown_cmd != 0U && updown_cmd != 3U)) {
      violation = true;
    }
  }
  return violation;
}

static bool byd_tx_hook(const CANPacket_t *to_send) {
  bool tx = true;
  bool violation = false;
  int addr = GET_ADDR(to_send);

  // RELAY_ONLY: every host frame is rejected. The caller counts the reject
  // into safetyTxBlocked, which is the tripwire - a healthy passive BYD
  // state must never move that counter (card gates controls_update on
  // passive, MADS is short-circuited for byd).
  if (byd_relay_only) {
    return false;
  }

  if (byd_angle_steering) {
    const SteeringLimits BYD_ANGLE_STEERING_LIMITS = {
      .max_steer = 900,             // 90 deg, DiPilot faults above this
      .max_rt_interval = 250000,
      .angle_deg_to_can = 10,
      .angle_rate_up_lookup = {
        {0., 5., 15.},
        {3., 1.2, 0.35}
      },
      .angle_rate_down_lookup = {
        {0., 5., 15.},
        {3., 2.5, 0.6}
      },
    };

    // STEERING_MODULE_ADAS: steering angle command (experimental angle path)
    if (addr == 0x1E2U) {
      // STEER_ANGLE: factor -0.1, little endian, start bit 24
      int desired_angle = to_signed(((GET_BYTE(to_send, 4) << 8) | GET_BYTE(to_send, 3)), 16);
      bool steer_req = GET_BIT(to_send, 21U);

      // no steering control allowed when openpilot is not engaged
      if (steer_req && !controls_allowed) {
        violation = true;
      }

      if (steer_angle_cmd_checks(desired_angle, steer_req, BYD_ANGLE_STEERING_LIMITS)) {
        violation = true;
      }
    }
  } else {
    const SteeringLimits BYD_TORQUE_STEERING_LIMITS = {
      .max_steer = 300,             // matches python STEER_MAX
      .max_rate_up = 18,            // per frame at 50 Hz, matches python STEER_DELTA_UP
      .max_rate_down = 18,          // per frame at 50 Hz, matches python STEER_DELTA_DOWN
      .max_rt_delta = 250,          // 250 ms realtime limit
      .max_rt_interval = 250000,
      .type = TorqueDriverLimited,

      // matches python STEER_DRIVER_ALLOWANCE / STEER_DRIVER_FACTOR
      .driver_torque_allowance = 120,
      .driver_torque_factor = 3,

      .max_torque_error = 350,
    };

    // ACC_MPC_STATE: LKAS torque command (default torque path)
    if (addr == 0x316U) {
      // LKAS_Output 16|11, signed
      int desired_torque = to_signed(((GET_BYTE(to_send, 2) | ((GET_BYTE(to_send, 3) & 0x7U) << 8)) & 0x7FFU), 11);
      bool lka_active = GET_BIT(to_send, 28U);  // LKAS_Active

      // no explicit req gate here: steer_torque_cmd_checks already blocks any
      // nonzero torque while not engaged, matching the main repo's modes/byd.h
      // (the idle/retry-burst frames OP streams carry LKAS_Active=0 with zero
      // torque and must keep passing)
      if (steer_torque_cmd_checks(desired_torque, lka_active, BYD_TORQUE_STEERING_LIMITS)) {
        violation = true;
      }
    }
  }

  // OP longitudinal (transparent ACC replacement, param LONGITUDINAL):
  // ACC_CMD (0x32E) re-broadcasts the stock radar's frame with the accel
  // fields overridden while engaged. Echo-relay semantics (mirror of
  // opendbc/safety/modes/byd.h) differ from the hyundai-style gate: with OP
  // disengaged the frame is the RADAR's own command (its bus-2 frames stay
  // alive and OP relays them), so a nonzero accel with AccControlActive=0 is
  // legitimate stock-ACC braking, not an OP injection. Rules:
  //   - AccControlActive=1: requires controls_allowed (OP is commanding) and
  //     accel within raw limits. Covers the stale-echo hazard too: a phantom
  //     engaged radar cannot inject accel while OP is off.
  //   - AccControlActive=0: relay/standby frame - accel within raw limits.
  // Group freshness (vendor §8.3 parity): an OP frame that CLAIMS an active
  // ACC session (AccControlActive=1) is only honoured while all three bus-2
  // source slots are fresh - a stale domain echoed by OP can never be
  // escalated into an OP command, and one dead member voids the whole group.
  // The relay channels (AccControlActive=0, and the 0x32D/0x32F echoes) stay
  // ungated: they are verbatim stock traffic and blocking them would fault
  // the dash instead of protecting it.
  if (byd_longitudinal && (addr == 0x32EU)) {
    // AccelCmd 0|8 (0.05, -5): raw [20, 140] = [-4.0, 2.0] m/s2, raw 100 = 0.0
    int desired_accel_raw = (int)GET_BYTE(to_send, 0) - 100;
    bool acc_control_active = GET_BIT(to_send, 44U);

    bool accel_violation = false;
    if (acc_control_active) {
      bool group_fresh = true;
      uint32_t now = microsecond_timer_get();
      for (int i = 0; i < 3; i++) {
        // slots store time + 1 (0 = never seen), age against the same bias
        if ((byd_acc_seen_ts[i] == 0U) ||
            (get_ts_elapsed(now + 1U, byd_acc_seen_ts[i]) > BYD_ACC_GROUP_TIMEOUT_US)) {
          group_fresh = false;
          break;
        }
      }
      accel_violation |= !controls_allowed || !group_fresh;
    }
    accel_violation |= max_limit_check(desired_accel_raw, 40, -80);

    if (accel_violation) {
      violation = true;
    }
  }

  if (byd_button_checks(to_send)) {
    violation = true;
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static int byd_fwd_hook(int bus_num, int addr) {
  // Full relay bus 0 <-> bus 2: the stock camera AND front radar are fed
  // through it (a narrow white-list was tried and starved the radar -
  // 'check front millimeter-wave radar').
  // Block only the LKAS/angle control frames: the camera's own 0x316 must
  // NOT reach the EPS (OP replaces it - the controller transmits 0x316 at
  // 50 Hz unconditionally, idle echo frames while disengaged, or the EPS's
  // LKAS subsystem starves and faults the ADAS domain). Matches the
  // community-verified BYD_Files firmware policy (block 0x316; we also block
  // the unused 0x1E2 angle path; 0x32E ACC_CMD must keep flowing for stock ACC).
  int bus_fwd = -1;

  if (bus_num == 0) {
    bus_fwd = 2;
  }

  if (bus_num == 2) {
    bus_fwd = 0;
  }

  // RELAY_ONLY: transparent Y-wire, nothing is blocked. The 0x316/0x1E2
  // blocks below only exist because OP re-broadcasts those addresses; with
  // host TX rejected there is a single sender per frame and blocking it
  // would starve the stock LKAS path instead.
  if (byd_relay_only) {
    return bus_fwd;
  }

  bool block_msg = (addr == 0x1E2U) || (addr == 0x316U);

  // OP longitudinal: block the ACC domain's own frames from relaying onto
  // bus 0 - OP re-broadcasts 0x32D/0x32E/0x32F itself (transparent
  // replacement, vendor route 37: the stock frames must not collide with
  // OP's on bus 0). Bus-2 RX is unaffected, so cruiseState/pcm_cruise_check
  // keep seeing the radar's frames. Toggling the param (no LONG flag) puts
  // the relay back to stock-ACC pass-through with no reflash.
  // Direction-agnostic like the 0x1E2/0x316 block above: it also stops OP's
  // own bus-0 TX from looping back onto bus 2.
  if (byd_longitudinal) {
    block_msg |= (addr == 0x32DU) || (addr == 0x32EU) || (addr == 0x32FU);
  }

  if (block_msg) {
    bus_fwd = -1;
  }

  return bus_fwd;
}

static safety_config byd_init(uint16_t param) {
  byd_angle_steering = GET_FLAG(param, BYD_PARAM_ANGLE_STEERING);
  byd_longitudinal = GET_FLAG(param, BYD_PARAM_LONGITUDINAL);
  // 0.9.x core resets RxStatus but not mode globals: stale group slots from a
  // previous mode must not satisfy the fresh check after a param switch.
  byd_acc_seen_ts[0] = 0U;
  byd_acc_seen_ts[1] = 0U;
  byd_acc_seen_ts[2] = 0U;

  static const CanMsg BYD_TX_MSGS_TORQUE[] = {
    {0x316, 0, 8},  // ACC_MPC_STATE (LKAS torque request)
    {0x3B0, 0, 8},  // PCM_BUTTONS (SNG auto-resume)
  };

  static const CanMsg BYD_TX_MSGS_ANGLE[] = {
    {0x1E2, 0, 8},  // STEERING_MODULE_ADAS (experimental angle path)
    {0x3B0, 0, 8},  // PCM_BUTTONS (SNG auto-resume)
  };

  // OP longitudinal (torque lateral + transparent ACC replacement)
  static const CanMsg BYD_TX_MSGS_LONG[] = {
    {0x316, 0, 8},  // ACC_MPC_STATE (LKAS torque request)
    {0x32D, 0, 8},  // ACC_HUD_ADAS relay (camera HUD echo)
    {0x32E, 0, 8},  // ACC_CMD (radar frame echo + OP accel override)
    {0x32F, 0, 8},  // ACC_AEB heartbeat relay
    {0x3B0, 0, 8},  // PCM_BUTTONS (SNG auto-resume)
  };

  // RELAY_ONLY: host TX is rejected unconditionally in byd_tx_hook; the C
  // whitelist cannot be a zero-length array, so this never-matched sentinel
  // entry is the belt to that suspenders.
  static const CanMsg BYD_TX_MSGS_RELAY[] = {
    {0x000U, 0, 0},
  };

  static RxCheck byd_rx_checks_torque[] = {
    {.msg = {{0x11F, 0, 5, .frequency = 100U}, { 0 }, { 0 }}},  // EPS
    {.msg = {{0x122, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // WHEEL_SPEED (all zeros on Song Plus, liveness only)
    {.msg = {{0x1F0, 0, 8, .frequency = 20U}, { 0 }, { 0 }}},   // ESP_SPEED (real vehicle speed)
    {.msg = {{0x242, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // DRIVE_STATE
    {.msg = {{0x342, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // PEDAL
    {.msg = {{0x32D, 2, 8, .frequency = 10U}, { 0 }, { 0 }}},   // ACC_HUD_ADAS (camera side, bus 2)
    {.msg = {{0x318, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // ACC_EPS_STATE
  };

  static RxCheck byd_rx_checks_angle[] = {
    {.msg = {{0x11F, 0, 5, .frequency = 100U}, { 0 }, { 0 }}},  // EPS
    {.msg = {{0x122, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // WHEEL_SPEED (all zeros on Song Plus, liveness only)
    {.msg = {{0x1F0, 0, 8, .frequency = 20U}, { 0 }, { 0 }}},   // ESP_SPEED (real vehicle speed)
    {.msg = {{0x242, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // DRIVE_STATE
    {.msg = {{0x342, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // PEDAL
    {.msg = {{0x32D, 2, 8, .frequency = 10U}, { 0 }, { 0 }}},   // ACC_HUD_ADAS (camera side, bus 2)
  };

  // LONG: torque-path checks plus the other two ACC-domain members on bus 2.
  // Required so byd_rx_hook actually SEES them (the core only dispatches the
  // mode hook for whitelisted addresses) and so the generic lag check covers
  // the whole trio, not just 0x32D. Both are continuous 50 Hz radar
  // broadcasts when the ADAS branch is powered (carstate parses them at 50 Hz
  // too) - requiring them adds no new failure mode beyond 0x32D already having.
  static RxCheck byd_rx_checks_long[] = {
    {.msg = {{0x11F, 0, 5, .frequency = 100U}, { 0 }, { 0 }}},  // EPS
    {.msg = {{0x122, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // WHEEL_SPEED (all zeros on Song Plus, liveness only)
    {.msg = {{0x1F0, 0, 8, .frequency = 20U}, { 0 }, { 0 }}},   // ESP_SPEED (real vehicle speed)
    {.msg = {{0x242, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // DRIVE_STATE
    {.msg = {{0x342, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // PEDAL
    {.msg = {{0x32D, 2, 8, .frequency = 10U}, { 0 }, { 0 }}},   // ACC_HUD_ADAS (camera side, bus 2)
    {.msg = {{0x32E, 2, 8, .frequency = 50U}, { 0 }, { 0 }}},   // ACC_CMD source (bus 2, group slot 1)
    {.msg = {{0x32F, 2, 8, .frequency = 50U}, { 0 }, { 0 }}},   // ACC_AEB source (bus 2, group slot 2)
    {.msg = {{0x318, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // ACC_EPS_STATE
  };

  // Q1 (design): same bus-0 set as the torque path but WITHOUT the bus-2
  // 0x32D entry - a passive mode must not raise safetyRxChecksInvalid (and
  // via it controlsMismatch) over a missing camera-side frame.
  static RxCheck byd_rx_checks_relay[] = {
    {.msg = {{0x11F, 0, 5, .frequency = 100U}, { 0 }, { 0 }}},  // EPS
    {.msg = {{0x122, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // WHEEL_SPEED
    {.msg = {{0x1F0, 0, 8, .frequency = 20U}, { 0 }, { 0 }}},   // ESP_SPEED (real vehicle speed)
    {.msg = {{0x242, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // DRIVE_STATE
    {.msg = {{0x342, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // PEDAL
    {.msg = {{0x318, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // ACC_EPS_STATE
  };

  safety_config ret;
  byd_relay_only = GET_FLAG(param, BYD_PARAM_RELAY_ONLY);
  if (byd_relay_only) {
    // forward-only bridge: no OP TX in any form, no longitudinal frame
    // blocking, angle path unused - the flag dominates the others.
    byd_angle_steering = false;
    byd_longitudinal = false;
    ret = BUILD_SAFETY_CFG(byd_rx_checks_relay, BYD_TX_MSGS_RELAY);
  } else if (GET_FLAG(param, BYD_PARAM_ANGLE_STEERING)) {
    ret = BUILD_SAFETY_CFG(byd_rx_checks_angle, BYD_TX_MSGS_ANGLE);
  } else if (GET_FLAG(param, BYD_PARAM_LONGITUDINAL)) {
    ret = BUILD_SAFETY_CFG(byd_rx_checks_long, BYD_TX_MSGS_LONG);
  } else {
    ret = BUILD_SAFETY_CFG(byd_rx_checks_torque, BYD_TX_MSGS_TORQUE);
  }
  return ret;
}

const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
  .fwd = byd_fwd_hook,
};
