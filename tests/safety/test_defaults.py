#!/usr/bin/env python3
import unittest

import panda.tests.safety.common as common

from panda import Panda
from panda.tests.libpanda import libpanda_py


class TestDefaultRxHookBase(common.PandaSafetyTest):
  def test_rx_hook(self):
    # default rx hook allows all msgs
    for bus in range(4):
      for addr in self.SCANNED_ADDRS:
        self.assertTrue(self._rx(common.make_msg(bus, addr, 8)), f"failed RX {addr=}")


class TestNoOutput(TestDefaultRxHookBase):
  TX_MSGS = []

  def setUp(self):
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(Panda.SAFETY_NOOUTPUT, 0)
    self.safety.init_tests()


class TestSilent(TestNoOutput):
  """SILENT uses same hooks as NOOUTPUT"""

  def setUp(self):
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(Panda.SAFETY_SILENT, 0)
    self.safety.init_tests()


class TestAllOutputNotRegistered(unittest.TestCase):
  """FW-A2: SAFETY_ALLOUTPUT (17) is deliberately NOT registered in this BYD
  tree. The deployed build is ALLOW_DEBUG, and ALLOUTPUT bypasses the tx hook
  and whitelist entirely, so any host process could set it and inject
  arbitrary frames onto the vehicle bus; this tree has no ALLOUTPUT use case
  (the forward-bridge mode is RELAY_ONLY, param 4). The   former
  TestAllOutput/TestAllOutputPassthrough suites asserted the allow-all
  semantics - their coverage is inverted here, not deleted: set_safety_mode
  on an unregistered mode must fail closed (set_safety_hooks returns -1, the
  previous mode stays active with its tx rules intact)."""

  TX_MSGS = []  # no car-port TX; keeps the common.py cross-mode scan happy

  def setUp(self):
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(Panda.SAFETY_NOOUTPUT, 0)
    self.safety.init_tests()

  def test_alloputput_mode_not_registered(self):
    for param in (0, 1):  # plain + passthrough flag variants
      ret = self.safety.set_safety_hooks(Panda.SAFETY_ALLOUTPUT, param)
      self.assertEqual(-1, ret, f"ALLOUTPUT param {param} must be rejected")
      self.assertEqual(Panda.SAFETY_NOOUTPUT, self.safety.get_current_safety_mode())

  def test_alloputput_cannot_bypass_tx_rules(self):
    # the rejected ALLOUTPUT attempt must not open any hole: the previous
    # mode's (NOOUTPUT: reject-all) tx rules still govern every scanned addr
    self.safety.set_safety_hooks(Panda.SAFETY_ALLOUTPUT, 0)
    for bus in range(4):
      for addr in common.PandaSafetyTest.SCANNED_ADDRS:
        self.assertFalse(self.safety.safety_tx_hook(common.make_msg(bus, addr, 8)),
                         f"tx must stay blocked after rejected ALLOUTPUT: {addr=} {bus=}")


if __name__ == "__main__":
  unittest.main()
