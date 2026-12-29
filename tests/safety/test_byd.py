#!/usr/bin/env python3
"""Safety tests for the BYD port on the 0.9.x tree (board/safety/safety_byd.h).

Mirror of opendbc/safety/tests/test_byd.py in the main repo, adapted to this
tree's test harness (libpanda, SteeringLimits). The longitudinal class covers
the BYD_PARAM_LONGITUDINAL port (transparent ACC_CMD/ACC_HUD/ACC_AEB
replacement): whitelist, accel echo-relay rule, forward block.
"""
import unittest

from panda import Panda
from panda.tests.libpanda import libpanda_py
import panda.tests.safety.common as common
from panda.tests.safety.common import CANPackerPanda

SAFETY_BYD = Panda.SAFETY_BYD


class BydPacker(CANPackerPanda):
  """CANPackerPanda against the main-repo opendbc (the byd dbc lives there):
  its CANPacker returns (addr, dat, bus) 3-tuples while this tree's harness
  expects the older (addr, ts, dat, bus). Accept both."""

  def make_can_msg_panda(self, name_or_addr, bus, values, fix_checksum=None):
    msg = self.make_can_msg(name_or_addr, bus, values)
    if fix_checksum is not None:
      msg = fix_checksum(msg)
    if len(msg) == 3:
      addr, dat, b = msg
    else:
      addr, _, dat, b = msg
    return libpanda_py.make_CANPacket(addr, b, dat)


class BydButtonTestBase:
  """PCM_BUTTONS (0x3B0) resume spoofing rules, shared by all steering paths."""

  # Full relay bus 0 <-> bus 2 (camera and radar are fed through it); block
  # only the LKAS (0x316) and angle (0x1E2) control frames. See byd_fwd_hook.
  FWD_BUS_LOOKUP = {0: 2, 2: 0}
  FWD_BLACKLISTED_ADDRS = {0: [0x1E2, 0x316], 2: [0x1E2, 0x316]}

  # BYD_ACC_MAIN_FALL_HOLD in byd.h, plus margin
  MAIN_FALL_HOLD_FRAMES = 65

  # byd.h reads vehicle_moving/speed from 0x1F0 ESP_SPEED only (0x122 reads
  # all zeros on Song Plus DM-i), so the generic harness drives ESP_SPEED.
  # The car's threshold is any nonzero km/h.
  STANDSTILL_THRESHOLD = 0

  def _rx_main_off(self):
    """Sustained ACC main-off: past the fall hold, so acc_main_on actually
    drops and the pcm edge machinery sees a genuine main-off."""
    for _ in range(self.MAIN_FALL_HOLD_FRAMES):
      self._rx(self._pcm_status_msg(False))

  # The main fall hold means a SINGLE main-off frame no longer cancels -
  # cruise status keeps reading engaged through the hold. Override the three
  # generic pcm tests to drive a sustained main-off where they assert the drop.
  def test_enable_control_allowed_from_cruise(self):
    self._rx_main_off()
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_disable_control_allowed_from_cruise(self):
    self.safety.set_controls_allowed(1)
    self._rx_main_off()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_engaged_prev(self):
    for engaged in [True, False]:
      self._rx(self._pcm_status_msg(engaged))
      self.assertEqual(engaged, self.safety.get_cruise_engaged_prev())
      self._rx_main_off()
      self.assertFalse(self.safety.get_cruise_engaged_prev())

  def test_main_survives_short_drop(self):
    # the camera's ~2 s main glitches must not kill actuation permission:
    # a burst of main-off frames shorter than the hold keeps acc_main_on up
    # (hold = 60 frames; the 60th drop frame is the first to let go)
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    for _ in range(59):
      self._rx(self._pcm_status_msg(False))
      self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_standby_posture_is_main_on(self):
    # AccState=1 (standby, also the ignition-leftover posture) + AccOn1=1 is
    # MAIN-ON now: actuation permission stays up through brake cancel / CANCEL
    # standby - the session gate lives in the OP controller
    self.safety.set_controls_allowed(False)
    self._rx_main_off()
    self.assertFalse(self.safety.get_controls_allowed())
    values = {"AccState": 1, "AccOn1": 1}
    self._rx(self.packer.make_can_msg_panda("ACC_HUD_ADAS", 2, values))
    self.assertTrue(self.safety.get_controls_allowed())

  # BYD lifecycle design (docs/byd-lateral-lifecycle.md): the ACC main edge
  # through pcm_cruise_check is the ONLY controls_allowed gate. byd.h does NOT
  # call generic_rx_checks(), so brake/gas edges must not drop panda-level
  # permission - brake-cancel lateral survival is the whole point (the driver
  # never asked anything to stop), and OP gates the longitudinal output on the
  # live radar session + brake in the controller instead. Override the generic
  # disengage tests to assert the intended non-disengage behavior.
  def test_disengage_on_gas(self):
    self._rx(self._user_gas_msg(0))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_allow_user_brake_at_zero_speed(self):
    self._rx(self._vehicle_moving_msg(0))
    self._rx(self._user_brake_msg(1))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(0))

  def test_not_allow_user_brake_when_moving(self):
    self._rx(self._user_brake_msg(1))
    self.safety.set_controls_allowed(True)
    self._rx(self._vehicle_moving_msg(self.STANDSTILL_THRESHOLD))
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._vehicle_moving_msg(self.STANDSTILL_THRESHOLD + 1))
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._vehicle_moving_msg(0))

  def test_tx_hook_on_wrong_safety_mode(self):
    # the three byd safetyParam paths intentionally share TX addrs (0x3B0 on
    # all, 0x316 on torque+long), and this tree's generic collision test has
    # no same-brand exclusion - skip (the main repo's new harness skips by
    # brand and runs this check for byd there)
    raise unittest.SkipTest("byd param paths share TX addrs by design")

  # byd.h never calls generic_rx_checks(): no panda-level gas/brake disengage
  # (the main-edge pcm_cruise_check is the only controls_allowed gate) and no
  # *_prev tracking either. Assert the intended semantics instead of the
  # generic disengage/prev expectations.
  def test_prev_gas(self):
    self._rx(self._user_gas_msg(0))
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1))
    self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_prev_user_brake(self, _user_brake_msg=None, get_brake_pressed_prev=None):
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_brake_pressed_prev())

  def test_alternative_experience_no_disengage_on_gas(self):
    raise unittest.SkipTest("ALT_EXP disengage-on-gas not implemented in byd.h (no generic_rx_checks)")

  def test_resume_buttons(self):
    # BTN_AccUpDown_Cmd=3 (UP_RESETSPEED) spoof is only allowed while stationary
    for stationary in (True, False):
      self._rx(self._speed_msg(0. if stationary else 5.))

      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)

        # all-zero message (no button press) is allowed only while stationary
        self.assertEqual(stationary, self._tx(self.packer.make_can_msg_panda("PCM_BUTTONS", 0, {})))

        # resume press
        values = {"BTN_AccUpDown_Cmd": 3}
        self.assertEqual(stationary, self._tx(self.packer.make_can_msg_panda("PCM_BUTTONS", 0, values)))

        # other buttons are never allowed
        for btn in ("BTN_AccCancel", "BTN_TOGGLE_ACC_OnOff", "BTN_AccDistanceDecrease", "BTN_AccDistanceIncrease"):
          values = {btn: 1}
          self.assertFalse(self._tx(self.packer.make_can_msg_panda("PCM_BUTTONS", 0, values)))

        # down (setspeed) press is never allowed
        values = {"BTN_AccUpDown_Cmd": 1}
        self.assertFalse(self._tx(self.packer.make_can_msg_panda("PCM_BUTTONS", 0, values)))

    self._rx(self._speed_msg(0.))


class TestBydSafetyTorque(BydButtonTestBase, common.PandaCarSafetyTest, common.DriverTorqueSteeringSafetyTest):

  # torque path TX whitelist: OP's own messages only, matches BYD_TX_MSGS_TORQUE
  TX_MSGS = [[0x316, 0], [0x3B0, 0]]
  # NOTE: 0x316 and 0x3B0 are natively visible on bus 0 on Song Plus DM-i, so
  # relay malfunction detection cannot be enabled - it would false-trigger and
  # block all control (byd.h never calls generic_rx_checks).
  RELAY_MALFUNCTION_ADDRS = {}

  GAS_PRESSED_THRESHOLD = 1  # factor 0.01 percent

  # torque control limits (matches BYD_TORQUE_STEERING_LIMITS in byd.h)
  MAX_RATE_UP = 18
  MAX_RATE_DOWN = 18
  MAX_RT_DELTA = 250
  RT_INTERVAL = 250000
  MAX_TORQUE = 300
  # our actuation bit cut does not lock the mode out; mismatch (torque with
  # LKAS_Active=0) is still blocked by the central steer_req_mismatch check,
  # asserted in test_torque_req_mismatch
  NO_STEER_REQ_BIT = True

  DRIVER_TORQUE_ALLOWANCE = 120
  DRIVER_TORQUE_FACTOR = 3

  def setUp(self):
    self.packer = BydPacker("byd_general_pt")
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(SAFETY_BYD, 0)
    self.safety.init_tests()

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Active": steer_req}
    return self.packer.make_can_msg_panda("ACC_MPC_STATE", 0, values)

  def _torque_driver_msg(self, torque):
    values = {"SteerDriverTorque": torque}
    return self.packer.make_can_msg_panda("ACC_EPS_STATE", 0, values)

  def _pcm_status_msg(self, enable):
    # ACC MAIN posture (route-verified): enable = engaged session frame
    # (AccState=3, AccOn1=1); disable = true main-off (AccState=0, AccOn1=0).
    # AccState=1 + AccOn1=1 would be MAIN-ON standby, NOT an off.
    values = {"AccState": 3 if enable else 0, "AccOn1": 1 if enable else 0}
    return self.packer.make_can_msg_panda("ACC_HUD_ADAS", 2, values)  # camera side is bus 2

  def _speed_msg(self, speed):
    # 0x1F0 ESP_SPEED (real vehicle speed on Song Plus DM-i, km/h)
    values = {"VehicleSpeed": speed * 3.6}
    return self.packer.make_can_msg_panda("ESP_SPEED", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrakePressed": brake}
    return self.packer.make_can_msg_panda("DRIVE_STATE", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AcceleratorPedal": gas}
    return self.packer.make_can_msg_panda("PEDAL", 0, values)

  def test_torque_req_mismatch(self):
    # torque request with LKAS_Active=0 is blocked (no tolerance on mismatch)
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(self.MAX_TORQUE)
    self.assertTrue(self._tx(self._torque_cmd_msg(self.MAX_TORQUE, 1)))
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_TORQUE, 0)))


class TestBydSafetyAngle(BydButtonTestBase, common.PandaCarSafetyTest, common.AngleSteeringSafetyTest):
  """Experimental 482 angle path (safetyParam ANGLE_STEERING). Unused on Song
  Plus DM-i (no 0x1E2 traffic); kept to guard the fallback path."""

  TX_MSGS = [[0x1E2, 0], [0x3B0, 0]]  # STEERING_MODULE_ADAS, PCM_BUTTONS
  RELAY_MALFUNCTION_ADDRS = {}

  GAS_PRESSED_THRESHOLD = 1

  # Angle control limits (matches BYD_ANGLE_STEERING_LIMITS in byd.h)
  DEG_TO_CAN = 10

  ANGLE_RATE_BP = [0., 5., 15.]
  ANGLE_RATE_UP = [3., 1.2, 0.35]   # windup limit
  ANGLE_RATE_DOWN = [3., 2.5, 0.6]  # unwind limit

  def setUp(self):
    self.packer = BydPacker("byd_general_pt")
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(SAFETY_BYD, 1)  # BYD_PARAM_ANGLE_STEERING
    self.safety.init_tests()

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"STEER_ANGLE": angle, "STEER_REQ": 1 if enabled else 0}
    return self.packer.make_can_msg_panda("STEERING_MODULE_ADAS", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"SteeringAngle": angle}
    return self.packer.make_can_msg_panda("EPS", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"AccState": 3 if enable else 0, "AccOn1": 1 if enable else 0}
    return self.packer.make_can_msg_panda("ACC_HUD_ADAS", 2, values)

  def _speed_msg(self, speed):
    values = {"VehicleSpeed": speed * 3.6}
    return self.packer.make_can_msg_panda("ESP_SPEED", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrakePressed": brake}
    return self.packer.make_can_msg_panda("DRIVE_STATE", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AcceleratorPedal": gas}
    return self.packer.make_can_msg_panda("PEDAL", 0, values)

  def test_vehicle_speed_measurements(self):
    # ESP_SPEED VehicleSpeed has 1 km/h resolution (0.28 m/s/bit) - both the
    # generic 0-80 m/s range (overflows the 8-bit field) and its 0.1 m/s delta
    # are impossible to hold. Spot-check parsing at exact kph values instead.
    for kph in (0, 36, 72, 108, 144, 180, 216, 252):
      self._reset_safety_hooks()
      for _ in range(6):  # counter sync before the sample takes (RxChecks are not skipped)
        self._rx(self._speed_msg(kph / 3.6))
      self.assertAlmostEqual(self.safety.get_vehicle_speed_min() / common.VEHICLE_SPEED_FACTOR, kph / 3.6, delta=0.02)
      self.assertAlmostEqual(self.safety.get_vehicle_speed_max() / common.VEHICLE_SPEED_FACTOR, kph / 3.6, delta=0.02)
      self._rx(self._speed_msg(0))


class TestBydSafetyLong(BydButtonTestBase, common.PandaCarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  """OP longitudinal (safetyParam LONGITUDINAL=2): torque lateral + transparent
  ACC_CMD/ACC_HUD/ACC_AEB replacement on bus 0."""

  # torque lateral + the three ACC-domain frames; matches BYD_TX_MSGS_LONG in byd.h
  TX_MSGS = [[0x316, 0], [0x32D, 0], [0x32E, 0], [0x32F, 0], [0x3B0, 0]]
  # forward block adds the ACC-domain frames (both relay directions)
  FWD_BLACKLISTED_ADDRS = {0: [0x1E2, 0x316, 0x32D, 0x32E, 0x32F],
                           2: [0x1E2, 0x316, 0x32D, 0x32E, 0x32F]}
  RELAY_MALFUNCTION_ADDRS = {}

  GAS_PRESSED_THRESHOLD = 1

  MAX_RATE_UP = 18
  MAX_RATE_DOWN = 18
  MAX_RT_DELTA = 250
  RT_INTERVAL = 250000
  MAX_TORQUE = 300
  NO_STEER_REQ_BIT = True

  DRIVER_TORQUE_ALLOWANCE = 120
  DRIVER_TORQUE_FACTOR = 3

  # ACC_CMD accel limits, raw units (0.05, -5): [-4.0, 2.0] m/s2
  MAX_ACCEL_RAW = 140
  MIN_ACCEL_RAW = 20
  INACTIVE_ACCEL_RAW = 100

  def setUp(self):
    self.packer = BydPacker("byd_general_pt")
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(SAFETY_BYD, 2)  # BYD_PARAM_LONGITUDINAL
    self.safety.init_tests()

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Active": steer_req}
    return self.packer.make_can_msg_panda("ACC_MPC_STATE", 0, values)

  def _torque_driver_msg(self, torque):
    values = {"SteerDriverTorque": torque}
    return self.packer.make_can_msg_panda("ACC_EPS_STATE", 0, values)

  def _accel_cmd_msg(self, accel_raw, acc_control_active=0):
    # packer takes the physical value (0.05, -5); accel_raw is the CAN raw
    values = {"AccelCmd": accel_raw * 0.05 - 5.0, "AccControlActive": acc_control_active}
    return self.packer.make_can_msg_panda("ACC_CMD", 0, values)

  def _feed_acc_group(self, main_on=True):
    # safety_byd.h gates AccControlActive=1 claims on a FRESH bus-2 source
    # group (0x32D/0x32E/0x32F, vendor §8.3 parity). 0x32D is fed as a real
    # posture frame (its hook also drives acc_main_on); E/F only need to exist.
    self._rx(self._pcm_status_msg(main_on))
    self._rx(common.make_msg(2, 0x32E))
    self._rx(common.make_msg(2, 0x32F))

  def _pcm_status_msg(self, enable):
    values = {"AccState": 3 if enable else 0, "AccOn1": 1 if enable else 0}
    return self.packer.make_can_msg_panda("ACC_HUD_ADAS", 2, values)  # camera side is bus 2

  def _speed_msg(self, speed):
    values = {"VehicleSpeed": speed * 3.6}
    return self.packer.make_can_msg_panda("ESP_SPEED", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrakePressed": brake}
    return self.packer.make_can_msg_panda("DRIVE_STATE", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AcceleratorPedal": gas}
    return self.packer.make_can_msg_panda("PEDAL", 0, values)

  def test_accel_cmd_active(self):
    # OP commanding (AccControlActive=1): accel within [-4, 2] m/s2 and
    # controls_allowed required for ANY accel value (the stale-echo guard),
    # plus a fresh bus-2 source group (see _feed_acc_group)
    self._feed_acc_group()
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))
    # bounds
    self.assertTrue(self._tx(self._accel_cmd_msg(self.MAX_ACCEL_RAW, acc_control_active=1)))
    self.assertTrue(self._tx(self._accel_cmd_msg(self.MIN_ACCEL_RAW, acc_control_active=1)))
    # out of bounds
    self.assertFalse(self._tx(self._accel_cmd_msg(self.MAX_ACCEL_RAW + 1, acc_control_active=1)))
    self.assertFalse(self._tx(self._accel_cmd_msg(self.MIN_ACCEL_RAW - 1, acc_control_active=1)))

    # commanding (any accel) without controls_allowed is blocked
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))
    self.assertFalse(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW + 20, acc_control_active=1)))

  def test_accel_cmd_echo_relay(self):
    # AccControlActive=0 (radar relay/standby): accel within limits allowed
    # regardless of controls_allowed - this carries the radar's own braking
    # while OP is disengaged (stock ACC still working)
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=0)))
    self.assertTrue(self._tx(self._accel_cmd_msg(self.MIN_ACCEL_RAW, acc_control_active=0)))
    self.assertTrue(self._tx(self._accel_cmd_msg(self.MAX_ACCEL_RAW, acc_control_active=0)))
    # out of bounds is never allowed
    self.assertFalse(self._tx(self._accel_cmd_msg(self.MIN_ACCEL_RAW - 1, acc_control_active=0)))
    self.assertFalse(self._tx(self._accel_cmd_msg(self.MAX_ACCEL_RAW + 1, acc_control_active=0)))

  # --- ACC trio group liveness gate (vendor §8.3 parity, see safety_byd.h) ---

  GROUP_TIMEOUT_US = 1000000  # BYD_ACC_GROUP_TIMEOUT_US

  def _reset_long_mode(self):
    self.safety.set_safety_hooks(SAFETY_BYD, 2)
    self.safety.init_tests()
    self.safety.set_timer(0)

  def test_acc_group_never_seen_blocks_active(self):
    # fresh mode init: slots empty -> an OP frame claiming an active session
    # is a pure injection (nothing on the camera bus says the domain is alive)
    self._reset_long_mode()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))
    # relay claim (active=0) and the pure echoes never depend on the group
    self.assertTrue(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=0)))
    self.assertTrue(self._tx(common.make_msg(0, 0x32D)))
    self.assertTrue(self._tx(common.make_msg(0, 0x32F)))

  def test_acc_group_membership_required(self):
    # any single missing member voids the whole group
    for missing in (0x32D, 0x32E, 0x32F):
      self._reset_long_mode()
      self.safety.set_controls_allowed(True)
      for addr in (0x32D, 0x32E, 0x32F):
        if addr != missing:
          self._rx(self._pcm_status_msg(True)) if addr == 0x32D else self._rx(common.make_msg(2, addr))
      self.assertFalse(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)),
                       msg=f"group must be void while {missing:#x} was never seen")

  def test_acc_group_timeout_voids_active(self):
    self._feed_acc_group()
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))
    # just inside the window: still allowed
    self.safety.set_timer(self.GROUP_TIMEOUT_US - 10)
    self.assertTrue(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))
    # past the window with NO bus-2 traffic: a frozen domain echoed by OP
    # must not keep an active claim alive
    self.safety.set_timer(self.GROUP_TIMEOUT_US + 10)
    self.assertFalse(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))
    # one member going stale voids the group, the other two don't keep it up
    self._reset_long_mode()
    self._feed_acc_group()
    self.safety.set_timer(200000)
    self._rx(common.make_msg(2, 0x32E))
    self._rx(common.make_msg(2, 0x32F))
    self.safety.set_timer(self.GROUP_TIMEOUT_US + 500000)
    self.assertFalse(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))
    # full refresh brings the claim channel back
    self._feed_acc_group()
    self.assertTrue(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))

  def test_acc_group_ignores_bus0_echoes(self):
    # only the bus-2 SOURCE counts: OP echoing a stale frame onto bus 0 must
    # not re-mark its slot (that is the exact stale-echo hazard the vendor
    # group check exists to catch)
    self._reset_long_mode()
    self.safety.set_controls_allowed(True)
    for addr in (0x32D, 0x32E, 0x32F):
      for _ in range(10):
        self._rx(common.make_msg(0, addr))
    self.assertFalse(self._tx(self._accel_cmd_msg(self.INACTIVE_ACCEL_RAW, acc_control_active=1)))

  def test_torque_req_mismatch(self):
    # torque request with LKAS_Active=0 is blocked (no tolerance on mismatch)
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(self.MAX_TORQUE)
    self.assertTrue(self._tx(self._torque_cmd_msg(self.MAX_TORQUE, 1)))
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_TORQUE, 0)))


class TestBydHeartbeatVeto(unittest.TestCase):
  """FW-A1 heartbeat veto latch + FW-A2 ALLOUTPUT de-registration.

  The 0xf3 heartbeat USB command is simulated through the REAL firmware code
  path (no shadow logic): set_heartbeat_engaged() writes the flag the handler
  writes, and safety_heartbeat_apply() is the exact engagement application the
  handler calls (controls_allowed = heartbeat_engaged && !safety_veto_latched).
  heartbeat_mismatch_tick() is the exact function main.c ticks at 1 Hz for the
  3-strike mismatch (it lives in safety.h so this harness compiles it).

  Route 19610c61f2 context: the heartbeat mirror into controls_allowed stays
  for MADS re-SET with no resume-button moment; the latch only blocks revival
  AFTER one of the core vetoes fired, and the car-side ACC rising edge (the
  standby-posture frame, AccState=1 + AccOn1=1) is the on-road recovery path.
  """

  # index of 0x32D ACC_HUD_ADAS in byd_rx_checks_long (safety_byd.h order)
  RXCHECK_IDX_ACC_HUD = 5

  # this class is a behavior test, not a car port: empty TX list so the
  # cross-mode TX collision scan in common.test_tx_hook_on_wrong_safety_mode
  # (which imports every test module and reads every Test* class) skips it
  TX_MSGS: list = []

  # BYD_ACC_MAIN_FALL_HOLD in safety_byd.h, plus margin
  MAIN_FALL_HOLD_FRAMES = 65

  def setUp(self):
    self.packer = BydPacker("byd_general_pt")
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(SAFETY_BYD, 2)  # LONG: richest rx_checks
    self.safety.init_tests()
    self.safety.set_timer(0)

  def _rx(self, msg):
    return self.safety.safety_rx_hook(msg)

  def _tx(self, msg):
    return self.safety.safety_tx_hook(msg)

  def _heartbeat(self, engaged):
    """0xf3 param1 semantics (main_comms.h): flag write + engagement apply."""
    self.safety.set_heartbeat_engaged(engaged)
    self.safety.safety_heartbeat_apply()

  def _pcm_status_msg(self, enable):
    values = {"AccState": 3 if enable else 0, "AccOn1": 1 if enable else 0}
    return self.packer.make_can_msg_panda("ACC_HUD_ADAS", 2, values)

  def _latch_via_lagging(self):
    """Drive the safety_tick lagging veto: one main-on frame (rising edge
    grants controls_allowed), then starve past the 1 s lag threshold."""
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_timer(2000000)
    self.safety.safety_tick_current_safety_config()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_safety_veto_latched())

  # --- FW-A1: the latch blocks heartbeat revival ---

  def test_lagging_veto_blocks_heartbeat_revive(self):
    self._latch_via_lagging()
    # host keeps claiming engagement (the <=1s revival the audit flagged)
    self._heartbeat(True)
    self.assertTrue(self.safety.get_heartbeat_engaged())  # claim is recorded...
    self.assertFalse(self.safety.get_controls_allowed())  # ...but not granted
    self.assertTrue(self.safety.get_safety_veto_latched())

  def test_invalid_msg_veto_blocks_heartbeat_revive(self):
    # feed every rx check so all entries are seen and valid, then corrupt the
    # 0x32D checksum status and run the real is_msg_valid via safety_tick
    # (byd has no checksum/counter hooks, so the corruption goes through the
    # set helper - the invalid branch under test is the shared core one)
    self._rx(self._pcm_status_msg(True))
    for addr, bus, length in ((0x11F, 0, 5), (0x122, 0, 8), (0x1F0, 0, 8),
                              (0x242, 0, 8), (0x342, 0, 8), (0x32E, 2, 8),
                              (0x32F, 2, 8), (0x318, 0, 8)):
      self._rx(libpanda_py.make_CANPacket(addr, bus, b"\x00" * length))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_rx_checksum_valid(self.RXCHECK_IDX_ACC_HUD, False)
    self.safety.safety_tick_current_safety_config()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_safety_veto_latched())
    self._heartbeat(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_3strike_mismatch_blocks_heartbeat_revive(self):
    # engage normally, then the host stops claiming engagement (raw flag
    # write: no 0xf3 arrives, exactly the conditions main.c's 1 Hz tick sees)
    self._rx(self._pcm_status_msg(True))
    self._heartbeat(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_heartbeat_engaged(False)
    for _ in range(2):
      self.safety.heartbeat_mismatch_tick()
      self.assertTrue(self.safety.get_controls_allowed())  # 3-strike grace
    self.safety.heartbeat_mismatch_tick()  # third strike
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_safety_veto_latched())
    # host resumes claiming (0xf3 param1=1): must NOT revive (previously the
    # 3-strike drop was immediately undone by the next heartbeat)
    self._heartbeat(True)
    self.assertFalse(self.safety.get_controls_allowed())

  # --- FW-A1: recovery paths ---

  def test_car_side_acc_rising_edge_clears_veto(self):
    self._latch_via_lagging()
    # sustained genuine main-off (past the fall hold): the falling edge
    # latches too - the driver (or the car) said stop
    for _ in range(self.MAIN_FALL_HOLD_FRAMES):
      self._rx(self._pcm_status_msg(False))
    self.assertTrue(self.safety.get_safety_veto_latched())
    self.assertFalse(self.safety.get_controls_allowed())
    # standby posture (AccState=1 + AccOn1=1) or re-SET: genuine rising edge
    # is the on-road recovery (BYD MADS re-SET with no resume button, route
    # 19610c61f2 - car-side path, tests at :90-99)
    self._rx(self.packer.make_can_msg_panda("ACC_HUD_ADAS", 2, {"AccState": 1, "AccOn1": 1}))
    self.assertFalse(self.safety.get_safety_veto_latched())
    self.assertTrue(self.safety.get_controls_allowed())  # car-side grant, unchanged
    # and the heartbeat path works again after the clear
    self._heartbeat(False)
    self.assertFalse(self.safety.get_controls_allowed())
    self._heartbeat(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_mode_switch_clears_veto(self):
    self._latch_via_lagging()
    self._heartbeat(True)
    self.assertFalse(self.safety.get_controls_allowed())
    # a safety mode switch is a brand new session
    self.safety.set_safety_hooks(SAFETY_BYD, 2)
    self.assertFalse(self.safety.get_safety_veto_latched())
    self._heartbeat(True)
    self.assertTrue(self.safety.get_controls_allowed())

  # --- regression: route 19610c61f2 behavior preserved ---

  def test_no_veto_heartbeat_engage_regression(self):
    # with no veto latched, a heartbeat claim engages immediately (MADS
    # re-SET while moving) and drops cleanly on claim drop
    self._heartbeat(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_safety_veto_latched())
    self._heartbeat(False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_safety_veto_latched())

  # --- FW-A2: SAFETY_ALLOUTPUT (17) is not in the registry ---

  def test_alloputput_mode_not_registered(self):
    # set_safety_hooks scans safety_hook_registry; ALLOUTPUT was removed from
    # the ALLOW_DEBUG block. Actual behavior on an unregistered mode: the
    # scan finds no match, set_status stays -1 and current_safety_mode /
    # current_hooks are NOT touched (the init branch is skipped entirely), so
    # the previously active mode stays active (here: BYD from setUp, and on a
    # fresh boot it would be SILENT).
    ret = self.safety.set_safety_hooks(17, 0)
    self.assertEqual(-1, ret)
    self.assertEqual(SAFETY_BYD, self.safety.get_current_safety_mode())

  def test_alloputput_cannot_bypass_tx_rules(self):
    # after a rejected ALLOUTPUT attempt the previous mode's tx rules still
    # govern: arbitrary bus-0 injection stays blocked
    self.assertEqual(0, self.safety.set_safety_hooks(SAFETY_BYD, 2))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(libpanda_py.make_CANPacket(0x123, 0, b"\x00" * 8)))
    ret = self.safety.set_safety_hooks(17, 0)
    self.assertEqual(-1, ret)
    self.assertEqual(SAFETY_BYD, self.safety.get_current_safety_mode())
    self.assertFalse(self._tx(libpanda_py.make_CANPacket(0x123, 0, b"\x00" * 8)))

  def test_relay_only_mode_unaffected_by_latch(self):
    # RELAY_ONLY (param 4): tx is rejected unconditionally in byd_tx_hook
    # before any controls_allowed/veto logic, and pcm_cruise_check is never
    # dispatched (0x32D is not in byd_rx_checks_relay). The latch must not
    # change anything here: engage attempt + lagging veto, still all reject.
    self.assertEqual(0, self.safety.set_safety_hooks(SAFETY_BYD, 4))
    self._heartbeat(True)
    self.assertFalse(self._tx(libpanda_py.make_CANPacket(0x123, 0, b"\x00" * 8)))
    self.safety.set_timer(2000000)
    self.safety.safety_tick_current_safety_config()
    self.assertTrue(self.safety.get_safety_veto_latched())
    self.assertFalse(self._tx(libpanda_py.make_CANPacket(0x123, 0, b"\x00" * 8)))


if __name__ == "__main__":
  unittest.main()
