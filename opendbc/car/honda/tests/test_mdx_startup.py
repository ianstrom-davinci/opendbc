"""All traffic and independent measurements below are synthetic. No CAN transport."""
import unittest
from unittest.mock import Mock

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.honda.mdx_replay import Capture, Phase, Source
from opendbc.car.honda.mdx_simulation import MdxStartupSimulation
from opendbc.car.honda.mdx_startup import MdxTraffic, Window
from opendbc.car.honda.tests.test_mdx_replay import MS, mdx_params
from opendbc.car.honda.values import CAR, DBC


class Fixture:
  def __init__(self, alpha=True):
    cp, sp = mdx_params(alpha=alpha)
    self.ci = CarInterface(cp, sp)
    self.ci.update([])  # register the base interface's lazy subscriptions
    self.rx = self.ci.mdx_startup
    self.packers = [CANPacker(DBC[cp.carFingerprint][Bus.pt]) for _ in range(3)]
    self.sim = MdxStartupSimulation(self.ci) if alpha else None
    self.n = 0

  def msg(self, name, bus=1, **values):
    return self.packers[bus].make_can_msg(name, bus, values)

  def frames(self, *, split=False, stock=None, camera=True, main=True, fault=False, engaged=False, eps=0,
             omit=(), radar=None, before=(), after=()):
    # Populate all upstream subscriptions. No assignment to canValid or other health flags.
    signals = {'BRAKE_MODULE': {'CRUISE_FAULT': fault}, 'SCM_FEEDBACK': {'MAIN_ON': main},
               'POWERTRAIN_DATA': {'ACC_STATUS': engaged}, 'STEER_STATUS': {'STEER_STATUS': eps}}
    frames = list(before)
    for message in self.ci.can_parsers[Bus.pt].message_states.values():
      if message.name not in omit and message.name != 'ACC_CONTROL':
        frames.append(self.msg(message.name, **signals.get(message.name, {})))
    if split:
      frames.append(self.msg('STEERING_CONTROL', 0))
    if camera:
      frames.append(self.msg('STEERING_CONTROL', 2))
    if stock is True or (stock is None and self.n % 2 == 0):
      frames.append(self.msg('ACC_CONTROL', **(radar or {})))
    return frames + list(after)

  def tick(self, *, ms=None, relay=True, ready=True, timeout=False, measured=True, **kwargs):
    t = (ms if ms is not None else self.n * 10) * MS
    self.state, _ = self.ci.update([(t, self.frames(**kwargs))])
    self.n += 1
    if self.sim is not None:
      safety_sample = Capture(Source.SAFETY_STATE, t, self.n, ready) if measured else None
      relay_sample = None if relay is None else Capture(Source.RELAY_SENSOR, t, self.n, relay)
      return self.sim.step(safety=safety_sample, relay=relay_sample, relay_timed_out=timeout)
    return None

  def until(self, last, **kwargs):
    while self.n <= last:
      self.tick(**kwargs)

  def prime(self):
    self.tick(split=True, relay=False, ready=False)
    self.until(26)


class TestMdxStartupInputs(unittest.TestCase):
  def test_platform_scope(self):
    for kw in ({'model': CAR.ACURA_MDX_4G_MMR}, {'model': CAR.ACURA_RDX_3G}, {'model': CAR.HONDA_ACCORD}, {'alt_brake': False}):
      ci = CarInterface(*mdx_params(**kw))
      self.assertIsNone(ci.mdx_startup)
      with self.assertRaises(ValueError):
        MdxStartupSimulation(ci)
    with self.assertRaises(ValueError):
      MdxStartupSimulation(Fixture(False).ci)

  def test_exact_legacy_boundaries(self):
    r = MdxTraffic()
    for n in range(50):
      r.tick(n % 2 == 0, False)
      self.assertEqual(r.window, Window.WAIT if n < 49 else Window.LATE_BOOT)
    r.tick(True, True)
    for n in range(1, 26):
      r.tick(True, False)
      self.assertEqual(r.window, Window.WAIT if n < 25 else Window.SPLIT_QUIET)
    for n in range(1, 5):
      r.tick(False, False)
      self.assertEqual(r.stock_alive, n < 4)
    r.tick(True, True)
    self.assertTrue(r.stock_alive)
    self.assertEqual(r.window, Window.WAIT)

  def test_stock_braking_reaches_vehicle_state_in_both_modes(self):
    for alpha in (False, True):
      r = Fixture(alpha)
      r.tick(stock=True, radar={'AEB_STATUS': 1, 'ACCEL_COMMAND': -0.5})
      self.assertTrue(r.state.canValid and r.state.stockAeb and r.ci.CS.out.stockAeb)
      self.assertFalse(r.state.stockFcw or r.state.accFaulted)
      self.assertIn('emergency braking', r.rx.error)
      r.tick(stock=True)
      self.assertFalse(r.state.stockAeb)

  def test_aeb_then_clear_in_same_acquisition(self):
    for alpha in (False, True):
      for grouped in (False, True):
        r = Fixture(alpha)
        warning = r.msg('ACC_CONTROL', AEB_STATUS=1, ACCEL_COMMAND=-1.)
        frames = r.frames(stock=True)
        packets = [(0, [warning]), (10 * MS, frames)] if grouped else [(0, [warning, *frames])]
        state, _ = r.ci.update(packets)
        self.assertTrue(state.stockAeb and r.ci.CS.out.stockAeb)
        self.assertIn('emergency braking', r.rx.error)
        clear, _ = r.ci.update([(20 * MS, r.frames(stock=True))])
        self.assertFalse(clear.stockAeb)

  def test_aeb_requires_both_signals_in_same_valid_stock_frame(self):
    for alpha in (False, True):
      for flags in ({'AEB_PREPARE': 1}, {'AEB_BRAKING': 1}, {'AEB_STATUS': 1}, {'AEB_STATUS': 1, 'ACCEL_COMMAND': 0.1},
                    {'ACCEL_COMMAND': -1.}, {'ACC_FAULTED': 1}):
        r = Fixture(alpha)
        r.tick(stock=True, radar=flags)
        self.assertFalse(r.state.stockAeb or r.state.stockFcw or r.state.accFaulted)
        if 'ACCEL_COMMAND' not in flags or flags.get('AEB_STATUS'):
          self.assertIn('radar fault', r.rx.error)
      r = Fixture(alpha)
      r.tick(before=[r.msg('ACC_CONTROL', AEB_STATUS=1)], stock=True, radar={'ACCEL_COMMAND': -1.})
      self.assertFalse(r.state.stockAeb)

  def test_corruption_other_bus_or_local_echo_cannot_create_aeb(self):
    for case in ('wrong bus', 'echo', 'corrupted', 'bad counter'):
      r = Fixture()
      address, payload, bus = r.msg('ACC_CONTROL', AEB_STATUS=1, ACCEL_COMMAND=-1.)
      if case == 'echo':
        bus = 129
      elif case == 'wrong bus':
        bus = 0
      elif case == 'corrupted':
        payload = payload[:-1] + bytes([payload[-1] ^ 1])
      else:
        r.tick(stock=True)
      r.tick(stock=False, before=[(address, payload, bus)])
      self.assertFalse(r.state.stockAeb)
      if case in ('corrupted', 'bad counter'):
        self.assertIn('corrupt', r.rx.error)

  def test_no_upstream_alert_is_cleared_by_startup_screen(self):
    r = Fixture()
    state = structs.CarState(canValid=True, stockAeb=True, stockFcw=True)
    state.cruiseState.available = True
    r.rx.update([(0, r.frames(stock=True))], state)
    self.assertTrue(state.stockAeb and state.stockFcw)
    self.assertTrue(r.rx.error)

  def test_brake_fault_is_never_hidden_in_either_mode(self):
    for alpha in (False, True):
      r = Fixture(alpha)
      for n in range(1010):
        fault = n not in (50, 1000, 1005)
        r.tick(fault=fault)
        self.assertTrue(r.state.canValid)
        self.assertEqual(r.state.accFaulted, fault)
        self.assertEqual(r.state.cruiseState.available, not fault)
        self.assertEqual(r.ci.CS.out.accFaulted, fault)
      if alpha:
        self.assertEqual(r.sim.phase, Phase.FAULT)

  def test_brake_fault_does_not_disappear_on_batch_clear_or_missing_packet(self):
    for alpha in (False, True):
      r = Fixture(alpha)
      r.tick(before=[r.msg('BRAKE_MODULE', CRUISE_FAULT=1)])
      self.assertTrue(r.state.accFaulted)
      self.assertFalse(r.state.cruiseState.available)
      r.tick(fault=True)
      r.tick(omit=['BRAKE_MODULE'])
      self.assertTrue(r.state.accFaulted)
      self.assertFalse(r.state.cruiseState.available)
      r.tick()
      self.assertFalse(r.state.accFaulted)

  def test_main_off_and_acc_already_active(self):
    for args in ({'main': False}, {'engaged': True}, {'main': False, 'engaged': True}, {'radar': {'ACC_ENABLED': 1}}):
      r = Fixture()
      self.assertEqual(r.tick(**args), Phase.FAULT)
      self.assertEqual(r.state.cruiseState.enabled, args.get('engaged', False))
      self.assertEqual(r.state.cruiseState.available, args.get('main', True))

  def test_missing_wrong_source_or_stale_brake_main_power(self):
    for msg, age in [('BRAKE_MODULE', 40), ('SCM_FEEDBACK', 250), ('POWERTRAIN_DATA', 40)]:
      for missing in (False, True):
        r = Fixture()
        if not missing:
          r.tick()
        for _ in range(1 if missing else age // 10):
          r.tick(omit=[msg], before=[r.msg(msg, 2)])
        self.assertTrue(r.rx.error, (msg, missing))
        self.assertEqual(r.sim.phase, Phase.FAULT)

  def test_split_not_pt_and_local_echo_is_not_stock(self):
    r = Fixture()
    for _ in range(60):
      a, data, _ = r.msg('ACC_CONTROL', 0)
      r.tick(stock=False, after=[r.msg('STEERING_CONTROL', 1), (a, data, 129)])
    self.assertFalse(r.rx.traffic.split_seen or r.rx.traffic.stock_seen)
    self.assertEqual(r.rx.traffic.window, Window.WAIT)
    self.assertEqual(r.sim.phase, Phase.OBSERVING)
    self.assertIsNone(r.sim.cutover_ns)

  def test_integrity_errors_do_not_count_as_silence(self):
    for msg, bus in [('BRAKE_MODULE', 1), ('SCM_FEEDBACK', 1), ('POWERTRAIN_DATA', 1), ('ACC_CONTROL', 1),
                     ('STEER_STATUS', 1), ('STEERING_CONTROL', 0), ('STEERING_CONTROL', 2)]:
      for mode in ('checksum', 'counter', 'length'):
        r = Fixture()
        a, b, source = r.msg(msg, bus)
        damage = {'checksum': [b[:-1] + bytes([b[-1] ^ 1])], 'counter': [b, b], 'length': [b[:-1]]}[mode]
        r.tick(before=[(a, payload, source) for payload in damage])
        self.assertEqual(r.sim.phase, Phase.FAULT, (msg, bus, mode))
        self.assertTrue(r.rx.error)
        self.assertFalse(r.rx.traffic.stock_seen)

  def test_multiple_batches_do_not_create_cycles_or_hide_faults(self):
    r = Fixture()
    a = r.frames(fault=True, split=True)
    b = r.frames()
    state, _ = r.ci.update([(0, a), (10 * MS, b)])
    self.assertEqual(r.rx.cycle, 2)  # includes registration
    self.assertTrue(state.accFaulted and r.rx.traffic.split_seen)
    self.assertEqual(r.sim.step(), Phase.FAULT)

  def test_bad_batch_fails_closed_before_generic_parser(self):
    for packets in (None, True, iter([]), [()], [(1, None)], [(False, [])], [(2**64, [])],
                    [(1, [(1,)])], [(1, [(1, None, 1)])], [(1, [(0, bytes(65), 0)])], [(1, [(0, b'', 256)])],
                    [(1, [(False, b'', 1)])], [(1, [(0, b'', 0)] * 600 + [(1,)])]):
      r = Fixture()
      r.tick()
      state, _ = r.ci.update(packets)
      self.assertFalse(state.canValid or state.cruiseState.available)
      self.assertFalse(r.rx.stamps)
      self.assertEqual(r.sim.step(), Phase.FAULT)
    r = Fixture()
    r.tick()
    r.rx.update([(10 * MS, [(1,)])], r.state)
    self.assertFalse(r.rx.stamps or r.state.canValid or r.state.cruiseState.available)

  def backlog(self, r, entries, fault_at=None):
    packets = []
    for i in range(entries):
      packets.append((r.n * 10 * MS, r.frames(fault=i == fault_at)))
      r.n += 1
    return packets

  def test_large_valid_backlog_is_processed_like_upstream(self):
    # A late cycle delivers many acquisitions at once. They are valid data, not malformed input:
    # the ordinary parser must see them exactly as upstream and the result must not be forced invalid.
    for entries in (33, 40, 60, 150):
      r, twin = Fixture(), Fixture()
      for _ in range(12):
        r.tick()
        twin.state, _ = CarInterfaceBase.update(twin.ci, [(twin.n * 10 * MS, twin.frames())])
        twin.n += 1
      packets, same = self.backlog(r, entries), self.backlog(twin, entries)
      # every case exceeds a limit the earlier revision enforced (32 acquisitions or 512 frames)
      self.assertTrue(len(packets) > 32 or sum(len(frames) for _, frames in packets) > 512)
      state, _ = r.ci.update(packets)
      upstream, _ = CarInterfaceBase.update(twin.ci, same)
      self.assertTrue(upstream.canValid)
      self.assertEqual(state.canValid, upstream.canValid)
      self.assertTrue(state.cruiseState.available and r.rx.stamps)
      self.assertFalse(r.rx.single_sample or state.accFaulted)
      # the next ordinary acquisition continues without a gap
      r.tick()
      self.assertTrue(r.state.canValid and r.rx.single_sample and r.rx.stamps)

  def test_fault_inside_large_backlog_is_kept(self):
    r = Fixture()
    for _ in range(12):
      r.tick()
    state, _ = r.ci.update(self.backlog(r, 60, fault_at=30))
    self.assertTrue(state.accFaulted)
    self.assertFalse(state.cruiseState.available)

  def test_clock_screen_is_not_a_vehicle_fault(self):
    r = Fixture()
    r.tick()
    self.assertEqual(r.tick(ms=40), Phase.FAULT)
    self.assertTrue(r.state.canValid and r.state.cruiseState.available)
    self.assertFalse(r.state.accFaulted)
    self.assertFalse(r.rx.stamps)

  def test_multiple_good_batches_count_once(self):
    r = Fixture()
    r.tick(split=True, relay=False)
    r.ci.update([(10 * MS, r.frames()), (20 * MS, r.frames())])
    self.assertEqual(r.rx.traffic.split_missed, 1)
    self.assertEqual(r.sim.step(), Phase.FAULT)

  def test_sparse_good_batches_cannot_imply_early_readiness(self):
    r = Fixture()
    for n in range(25):
      self.assertEqual(r.tick(ms=15 * n, split=n == 0, relay=n > 0), Phase.OBSERVING)
    self.assertIsNone(r.sim.settle_ns)
    self.assertEqual(r.tick(ms=375), Phase.READY)

  def test_new_instance_does_not_inherit_state(self):
    a, b = Fixture(), Fixture()
    a.prime()
    self.assertFalse(b.rx.traffic.split_seen)
    self.assertIsNone(b.rx.brake_fault)
    self.assertEqual(b.sim.phase, Phase.OBSERVING)
    a.tick(fault=True)
    self.assertEqual(a.sim.phase, Phase.FAULT)
    b.prime()
    self.assertEqual(b.sim.phase, Phase.READY)


class TestMdxStartupSimulation(unittest.TestCase):
  def test_normal_start_and_clocked_slots_without_transmitting(self):
    r = Fixture()
    rx, tx = Mock(), Mock()
    r.ci.init(r.ci.CP, r.ci.CP_SP, rx, tx)
    for n in range(61):
      r.tick(split=n == 0, relay=n > 0, ready=n > 0, stock=n <= 31 and n % 2 == 0)
      self.assertTrue(r.state.canValid and r.state.cruiseState.available)
      cmd = structs.CarControl(enabled=True, latActive=True, longActive=True)
      cmd.actuators.torque, cmd.actuators.accel = .3, .6
      output, msgs = r.ci.apply(cmd.as_reader(), structs.CarControlSP(), n * 10 * MS)
      self.assertEqual((output.torque, output.accel, output.gas, output.brake, msgs), (0, 0, 0, 0, []))
      if n < 36:
        self.assertEqual((r.sim.acc_slots, r.sim.hud_slots, r.sim.keepalive_slots), (0, 0, 0))
    self.assertEqual(r.sim.phase, Phase.REPLACEMENT, r.sim.reason)
    self.assertEqual((r.sim.settle_ns, r.sim.cutover_ns, r.sim.first_slot_ns), (260 * MS, 310 * MS, 360 * MS))
    self.assertEqual((r.sim.predicted_gap_ns, r.sim.acc_slots, r.sim.hud_slots, r.sim.keepalive_slots), (60 * MS, 13, 3, 3))
    r.ci.deinit(r.ci.CP, rx, tx)
    rx.assert_not_called()
    tx.assert_not_called()

  def test_late_boot(self):
    r = Fixture()
    r.until(49)
    self.assertEqual(r.rx.traffic.window, Window.LATE_BOOT)
    self.assertIsNone(r.sim.settle_ns)
    r.until(55)
    self.assertEqual((r.sim.settle_ns, r.sim.cutover_ns), (500 * MS, 550 * MS))
    r.until(60, stock=False)
    self.assertEqual(r.sim.phase, Phase.REPLACEMENT)

  def test_panda_rejection_is_not_silence_or_an_echo(self):
    for final in (26, 31, 35, 40):
      for bus in (0, 1, 2):
        with self.subTest(at=final, bus=bus):
          r = Fixture()
          r.prime()
          r.until(min(31, final))
          r.until(final, stock=False)
          slots = r.sim.acc_slots
          self.assertNotEqual(r.sim.phase, Phase.FAULT)
          self.assertEqual(r.tick(stock=False, before=[(0x123, b'', 0xC0 + bus)]), Phase.FAULT)
          self.assertIn('Panda rejected', r.sim.reason)
          self.assertFalse(r.state.accFaulted or r.state.stockAeb)
          self.assertTrue(r.state.cruiseState.available)
          r.until(70)
          self.assertEqual(r.sim.acc_slots, slots)
          self.assertTrue(r.rx.board_rejection_seen)
          self.assertIn('Panda rejected', r.rx.error)

  def test_rejection_survives_grouped_and_reversed_acquisitions(self):
    r = Fixture()
    r.tick(stock=True)
    r.ci.update([(0, [(0x123, b'', 0xC1)]), (10 * MS, r.frames(stock=True))])
    self.assertTrue(r.rx.board_rejection_seen)
    self.assertIn('Panda rejected', r.rx.error)
    fresh = Fixture()
    fresh.tick(before=[(0x123, b'', 0x81)])
    self.assertFalse(fresh.rx.board_rejection_seen)
    self.assertFalse(fresh.rx.error)

  def test_missing_relay_or_safety_never_starts(self):
    for args in ({'relay': None}, {'relay': False}, {'measured': False}, {'ready': False}):
      r = Fixture()
      r.until(110, **args)
      self.assertEqual(r.rx.traffic.window, Window.LATE_BOOT)
      self.assertIsNone(r.sim.settle_ns)
      self.assertIsNone(r.sim.cutover_ns)
      self.assertEqual(r.sim.acc_slots, 0)

  def test_latched_interruptions_at_each_stage(self):
    for last in (26, 31, 35, 40):
      for change in ({'timeout': True}, {'ready': False}, {'relay': None}, {'relay': False}, {'measured': False}, {'split': True},
                     {'fault': True}, {'eps': 1}, {'eps': 5}, {'main': False}, {'engaged': True}, {'before': []}):
        r = Fixture()
        r.prime()
        r.until(min(31, last))
        r.until(last, stock=False)
        count = r.sim.acc_slots
        if 'before' in change:
          change = {'before': [r.msg('ACC_CONTROL', AEB_PREPARE=1)]}
        self.assertEqual(r.tick(stock=False, **change), Phase.FAULT, (last, change))
        first = r.sim.reason
        r.until(70)
        self.assertEqual((r.sim.phase, r.sim.reason, r.sim.acc_slots), (Phase.FAULT, first, count))

  def test_new_frame_must_not_conceal_an_expired_signal(self):
    for name, limit in (('BRAKE_MODULE', 40), ('STEER_STATUS', 40), ('POWERTRAIN_DATA', 40), ('SCM_FEEDBACK', 250)):
      for delta in (0, -1):
        f = Fixture()
        f.tick(ms=0, stock=True)
        for t in range(10, limit, 10):
          f.tick(ms=t, omit=(name,), stock=True)
          self.assertNotEqual(f.sim.phase, Phase.FAULT)
        phase = f.tick(ms=limit + delta, stock=True)
        self.assertEqual(phase == Phase.FAULT, delta == 0, name)
        self.assertFalse(f.state.accFaulted)
        self.assertTrue(f.state.cruiseState.available)
        if not delta:
          self.assertIn('expired', f.sim.reason)
          self.assertEqual(f.tick(ms=limit + 10, stock=True), Phase.FAULT)

  def test_lost_stock_during_settling_never_retries(self):
    r = Fixture()
    r.prime()
    r.until(90, stock=False)
    self.assertEqual(r.sim.phase, Phase.FAULT)
    self.assertIsNone(r.sim.cutover_ns)

  def test_stock_resume_and_no_confirmation(self):
    for last in (35, 36, 40):
      r = Fixture()
      r.prime()
      r.until(31)
      r.until(last, stock=False)
      self.assertEqual(r.tick(stock=True), Phase.FAULT)
    r = Fixture()
    r.prime()
    r.until(90)
    self.assertEqual(r.sim.phase, Phase.FAULT)
    self.assertEqual(r.sim.acc_slots, 0)

  def test_elapsed_time_and_tick_count_are_both_required(self):
    for step in (5, 15):
      r = Fixture()
      for i in range(120):
        r.tick(ms=i * step, split=i == 0, relay=i > 0)
        if r.sim.cutover_ns is not None:
          break
      self.assertIsNotNone(r.sim.cutover_ns)
      self.assertGreaterEqual(r.sim.cutover_ns - r.sim.settle_ns, max(50, step * 5) * MS)
      self.assertGreaterEqual(i, 30)
      self.assertGreaterEqual(r.sim.settle_ns, 250 * MS)

  def test_missing_or_duplicate_clock(self):
    for ms in (0, 10, 41):
      r = Fixture()
      r.tick()
      r.tick()
      self.assertEqual(r.tick(ms=ms), Phase.FAULT)
    r = Fixture()
    self.assertEqual(r.sim.step(), Phase.FAULT)
    r = Fixture()
    r.ci.update([(0, r.frames())])
    r.ci.update([(10 * MS, r.frames())])
    self.assertEqual(r.sim.step(), Phase.FAULT)
