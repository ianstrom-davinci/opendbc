import unittest
from unittest.mock import Mock, patch

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda import hondacan
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests.test_mdx_replay import mdx_params
from opendbc.car.honda.values import CAR, DBC, CarControllerParams, HondaFlags, HondaSafetyFlags


class TestMdxPassive(unittest.TestCase):
  def test_base_and_firmware_override_are_passive(self):
    fp = gen_empty_fingerprint()
    fw = [structs.CarParams.CarFw(ecu='eps', fwVersion=b'synthetic,eps')]
    for release in (False, True):
      cp = CarInterface.get_params(CAR.ACURA_MDX_4G, fp, fw, True, release, False)
      self.assertTrue(cp.dashcamOnly and cp.passive)
      CarInterface.get_params_sp(cp, CAR.ACURA_MDX_4G, fp, fw, True, release, False)
      self.assertTrue(cp.dashcamOnly and cp.passive)

  def test_no_mdx_pedal_or_acceleration_override(self):
    # Other Honda platforms mutate the shared class lookup. Start from the pinned
    # upstream value and restore the prior value even if a test fails.
    for alpha in (False, True):
      for alt_brake in (False, True):
        with self.subTest(alpha=alpha, alt_brake=alt_brake), patch.object(CarControllerParams, 'BOSCH_GAS_LOOKUP_V', [0, 1600]):
          cp, cp_sp = mdx_params(alpha=alpha, alt_brake=alt_brake)
          ci = CarInterface(cp, cp_sp)
          self.assertEqual(ci.CC.params.BOSCH_GAS_LOOKUP_V, [0, 1600])
          self.assertEqual(ci.CC.params.BOSCH_GAS_LOOKUP_BP, [-0.2, 2.0])
          for speed in (0., 5., 20., 35.):
            self.assertEqual(ci.get_pid_accel_limits(cp, cp_sp, speed, 30.), (-3.5, 2.0))

  def test_controller_never_transmits(self):
    for alpha in (False, True):
      for alt_brake in (False, True):
        with self.subTest(alpha=alpha, alt_brake=alt_brake):
          cp, cp_sp = mdx_params(alpha=alpha, alt_brake=alt_brake)
          self.assertTrue(cp.dashcamOnly)
          ci = CarInterface(cp, cp_sp)
          rx, tx = Mock(), Mock()
          ci.init(cp, cp_sp, rx, tx)
          ci.deinit(cp, rx, tx)
          rx.assert_not_called()
          tx.assert_not_called()
          for engaged in (False, True, False):
            request = structs.CarControl(enabled=engaged, latActive=engaged, longActive=engaged)
            request.actuators.torque = .5
            request.actuators.accel = 1.
            output, messages = ci.apply(request.as_reader(), structs.CarControlSP(), 0)
            self.assertEqual(messages, [])
            self.assertEqual((output.torque, output.torqueOutputCan, output.accel, output.gas, output.brake), (0, 0, 0, 0, 0))

  def test_inhibited_init_and_cleanup_are_not_success(self):
    for alpha in (False, True):
      for alt in (False, True):
        cp, cp_sp = mdx_params(alpha=alpha, alt_brake=alt)
        trap = Mock(side_effect=AssertionError('unexpected transport'))
        with patch('opendbc.car.honda.interface.disable_ecu', trap):
          self.assertIs(CarInterface.init(cp, cp_sp, trap, trap), False)
          with patch.object(CarInterface, 'init', trap):
            self.assertIs(CarInterface.deinit(cp, trap, trap), False)
        trap.assert_not_called()

  def test_tja_candidate_preserves_limits(self):
    for alpha in (False, True):
      cp, cp_sp = mdx_params(alpha=alpha)
      ci = CarInterface(cp, cp_sp)
      self.assertTrue(ci.CC.tja_control)
      self.assertEqual(cp.lateralTuning.which(), 'torque')
      self.assertAlmostEqual(cp.steerActuatorDelay, .15)
      self.assertEqual(ci.CC.params.STEER_MAX, 3840)
      self.assertEqual((ci.CC.params.STEER_DELTA_UP, ci.CC.params.STEER_DELTA_DOWN), (3, 3))
      self.assertEqual(cp.openpilotLongitudinalControl, alpha)
      self.assertEqual(cp.pcmCruise, not alpha)
      self.assertEqual(cp.safetyConfigs[0].safetyParam, int(HondaSafetyFlags.ALT_BRAKE) | (int(HondaSafetyFlags.BOSCH_LONG) if alpha else 0))
      # Only exercise the packer/decoder in memory; never pass the result to a transport.
      can = ci.CC.CAN
      parser = CANParser(DBC[cp.carFingerprint][Bus.pt], [('STEERING_CONTROL', 100)], can.lkas)
      for index, active in enumerate((False, True, False)):
        msg = hondacan.create_steering_control(ci.CC.packer, can, 32, active, ci.CC.tja_control)
        self.assertEqual(msg[2], 1 if alpha else 0)
        self.assertTrue(parser.update([((index + 1) * 10_000_000, [msg])]))
        values = parser.vl['STEERING_CONTROL']
        self.assertEqual(values['STEER_DOWN_TO_ZERO'], active)
        self.assertEqual(values['STEER_TORQUE_REQUEST'], active)
        self.assertEqual(values['STEER_TORQUE'], 32 if active else 0)

  def test_unconfirmed_brake_variant_stays_passive_without_tja(self):
    cp, _ = mdx_params(alt_brake=False)
    self.assertTrue(cp.dashcamOnly)
    self.assertFalse(cp.flags & HondaFlags.BOSCH_TJA_CONTROL)

  def test_other_hondas_do_not_inherit_the_candidate(self):
    for model in (CAR.ACURA_MDX_4G_MMR, CAR.ACURA_RDX_3G, CAR.HONDA_ACCORD, CAR.HONDA_CIVIC_2022, CAR.HONDA_CIVIC):
      with self.subTest(model=model):
        cp, cp_sp = mdx_params(model, alpha=False)
        self.assertFalse(cp.dashcamOnly)
        self.assertEqual(bool(cp.flags & HondaFlags.BOSCH_TJA_CONTROL), bool(model.config.flags & HondaFlags.BOSCH_TJA_CONTROL))
        ci = CarInterface(cp, cp_sp)
        ci.update([])
        _, messages = ci.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
        self.assertTrue(messages)

  def test_real_brake_fault_is_not_hidden(self):
    cp, cp_sp = mdx_params()
    ci = CarInterface(cp, cp_sp)
    ci.update([])  # let the interface register the messages it uses
    for index, fault in enumerate((False, True, True, False)):
      brake = ci.CC.packer.make_can_msg('BRAKE_MODULE', ci.CC.CAN.pt, {'CRUISE_FAULT': fault, 'BRAKE_PRESSED': fault})
      state, _ = ci.update([((index + 1) * 10_000_000, [brake])])
      self.assertEqual(state.accFaulted, fault)
      self.assertEqual(state.brakePressed, fault)
