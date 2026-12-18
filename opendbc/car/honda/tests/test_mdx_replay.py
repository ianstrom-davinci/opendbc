"""No hardware, networking, diagnostic messages or recorded identifiers."""
import unittest
from itertools import chain
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.mdx_replay import Capture, MdxHandoff, MdxReplayReader, Observation, Phase, Source
from opendbc.car.honda.values import CAR, DBC


def mdx_params(model=CAR.ACURA_MDX_4G, alpha=True, alt_brake=True):
  fp = gen_empty_fingerprint()
  fp[1][0x1A3] = 8
  if alt_brake:
    fp[1][0x1BE] = 3
  cp = CarInterface.get_params(model, fp, [], alpha, False, False)
  cp_sp = CarInterface.get_params_sp(cp, model, fp, [], alpha, False, False)
  return cp, cp_sp


MS = 1_000_000


def synthetic(t, ready, relay):
  # Test input only; a recorded run must use original independent channels.
  return dict(safety_capture=Capture(Source.SAFETY_STATE, t, t, ready),
              relay_capture=None if relay is None else Capture(Source.RELAY_SENSOR, t, t, relay))


class TestMdxHandoff(unittest.TestCase):
  def setUp(self):
    self.h = MdxHandoff(mdx_params()[0])

  def sample(self, ms, *, stock=True, split=False, camera=True, ready=True, healthy=True, marker=False, tx=False,
             relay=True, timeout=False):
    return self.h.observe(Observation(ms * MS, camera, split, stock, healthy, ready, marker, tx,
                                     relay_open=relay, relay_timed_out=timeout, **synthetic(ms * MS, ready, relay)))

  def prime(self):
    self.sample(0, split=True, ready=False, relay=False)
    for t in range(10, 260, 10):
      self.assertEqual(self.sample(t, stock=t % 20 == 0), Phase.OBSERVING)
    self.assertEqual(self.sample(260), Phase.READY)

  def quiet(self):
    self.prime()
    self.assertEqual(self.sample(270, marker=True), Phase.CONFIRMING)
    for t in (280, 290, 300):
      self.assertEqual(self.sample(t, stock=False), Phase.CONFIRMING)
    self.assertEqual(self.sample(310, stock=False), Phase.QUIET)

  def test_scope(self):
    for kwargs in ({'alpha': False}, {'alt_brake': False}, {'model': CAR.ACURA_MDX_4G_MMR}, {'model': CAR.ACURA_RDX_3G},
                   {'model': CAR.HONDA_CIVIC_2022}, {'model': CAR.HONDA_CIVIC}):
      with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
        MdxHandoff(mdx_params(**kwargs)[0])

  def test_confirmed_transition(self):
    self.quiet()
    self.assertEqual(self.sample(320, stock=False, tx=True), Phase.REPLACEMENT)
    self.assertEqual(self.h.gap_ns, 50 * MS)
    for t in range(330, 1000, 10):
      self.assertEqual(self.sample(t, stock=False, tx=t % 20 == 0), Phase.REPLACEMENT)

  def test_late_boot_needs_longer_observation(self):
    for t in range(0, 500, 10):
      self.assertEqual(self.sample(t, stock=t % 20 == 0), Phase.OBSERVING)
    self.assertEqual(self.sample(500), Phase.READY)

  def test_timers_cannot_replace_evidence(self):
    for missing in ('stock', 'camera', 'ready'):
      self.setUp()
      for t in range(0, 1000, 10):
        self.assertEqual(self.sample(t, **{missing: False}), Phase.OBSERVING)

  def test_no_relay_evidence_or_never_open(self):
    for relay in (None, False):
      self.setUp()
      for t in range(0, 800, 10):
        self.assertEqual(self.sample(t, relay=relay), Phase.OBSERVING)
      self.assertEqual(self.sample(800, relay=relay, marker=True), Phase.FAULT)

  def test_relay_loss_at_each_stage(self):
    for relay in (None, False):
      for stop in (270, 280, 320, 330):
        with self.subTest(relay=relay, stop=stop):
          self.setUp()
          self.prime()
          for t in range(270, stop + 1, 10):
            self.sample(t, marker=t == 270, stock=t == 270, tx=t == 320, relay=relay if t == stop else True)
          self.assertEqual(self.h.phase, Phase.FAULT)
          self.assertEqual(self.sample(stop + 10, stock=False), Phase.FAULT)

  def test_recorded_timeout_latches(self):
    self.quiet()
    self.assertEqual(self.sample(320, stock=False, timeout=True, tx=True), Phase.FAULT)
    self.assertIn('relay timeout', self.h.reason)
    self.assertEqual(self.sample(330, stock=False), Phase.FAULT)

  def test_contradictory_relay_evidence(self):
    self.assertEqual(self.sample(0, split=True, relay=True), Phase.FAULT)
    self.assertIn('contradicts', self.h.reason)

  def test_returning_camera_does_not_erase_gap(self):
    self.prime()
    self.sample(270, marker=True)
    self.sample(290, stock=False, camera=False)
    self.assertEqual(self.sample(310, stock=False), Phase.FAULT)
    self.assertIn('camera', self.h.reason)

  def test_gap_before_marker_restarts_observation(self):
    self.prime()
    self.sample(280, stock=False)
    self.assertEqual(self.sample(300), Phase.OBSERVING)
    self.assertEqual(self.sample(310, marker=True), Phase.FAULT)

  def test_stock_reappears_at_silence_boundary(self):
    self.prime()
    self.sample(270, marker=True)
    self.sample(290, stock=False)
    self.assertEqual(self.sample(310), Phase.FAULT)

  def test_split_stream_reappears(self):
    self.prime()
    self.assertEqual(self.sample(270, split=True, relay=False), Phase.OBSERVING)
    self.assertEqual(self.sample(280, marker=True), Phase.FAULT)

  def test_gap_rejected_and_latched(self):
    self.quiet()
    for t in range(320, 390, 10):
      self.assertEqual(self.sample(t, stock=False), Phase.QUIET)
    self.assertEqual(self.sample(390, stock=False, tx=True), Phase.FAULT)
    self.assertIn('gap', self.h.reason)
    self.assertEqual(self.sample(400), Phase.FAULT)

  def test_stream_overlap_and_unconfirmed_silence(self):
    for stock in (True, False):
      self.setUp()
      self.prime()
      self.sample(270, marker=True)
      self.assertEqual(self.sample(280, stock=stock, tx=True), Phase.FAULT)

  def test_stock_resumes(self):
    self.quiet()
    self.sample(320, stock=False, tx=True)
    self.assertEqual(self.sample(330), Phase.FAULT)

  def test_replacement_drops_out(self):
    self.quiet()
    self.sample(320, stock=False, tx=True)
    for t in range(330, 370, 10):
      self.sample(t, stock=False)
    self.assertEqual(self.h.phase, Phase.FAULT)

  def test_no_handoff_without_evidence(self):
    self.assertEqual(self.sample(0, tx=True), Phase.FAULT)
    self.setUp()
    self.assertEqual(self.sample(0, marker=True), Phase.FAULT)

  def test_stock_never_goes_silent(self):
    self.prime()
    self.sample(270, marker=True)
    for t in range(280, 780, 10):
      self.sample(t)
    self.assertEqual(self.h.phase, Phase.FAULT)

  def test_invalid_timestamps(self):
    for t in (259, 260, 291):
      self.setUp()
      self.prime()
      self.assertEqual(self.sample(t), Phase.FAULT)

  def test_readiness_loss(self):
    for invalid in ({'healthy': False}, {'split': True}, {'ready': False}, {'marker': True}):
      self.setUp()
      self.quiet()
      self.assertEqual(self.sample(320, stock=False, **invalid), Phase.FAULT)


class TestMdxReplayReader(unittest.TestCase):
  def setUp(self):
    self.cp, _ = mdx_params()
    self.reader = MdxReplayReader(self.cp)
    self.cs = structs.CarState(canValid=True)
    self.cs.cruiseState.available = True
    dbc = DBC[self.cp.carFingerprint][Bus.pt]
    self.packer = [CANPacker(dbc) for _ in range(3)]

  def steer(self, bus):
    return self.packer[bus].make_can_msg('STEERING_CONTROL', bus, {})

  def acc(self, **signals):
    return self.packer[1].make_can_msg('ACC_CONTROL', 1, signals)

  def cruise(self, *, main=True, active=False):
    return [self.packer[1].make_can_msg('SCM_FEEDBACK', 1, {'MAIN_ON': main}),
            self.packer[1].make_can_msg('POWERTRAIN_DATA', 1, {'ACC_STATUS': active})]

  def raw_status(self, name, value=0):
    field = 'CRUISE_FAULT' if name == 'BRAKE_MODULE' else 'STEER_STATUS'
    return self.packer[1].make_can_msg(name, 1, {field: value})

  def feed(self, t, frames, *, raw_cruise=True, blocked=0, omit_status=(), **kwargs):
    # Only this synthetic fixture supplies raw proof. A recording must contain it.
    if raw_cruise:
      frames = chain(frames, self.cruise())
    frames = chain(frames, [self.raw_status(name) for name in ('BRAKE_MODULE', 'STEER_STATUS') if name not in omit_status])
    return self.reader.update(t * MS, frames, car_state=self.cs, safety_ready=True, safety_tx_blocked=blocked,
                              **synthetic(t * MS, True, kwargs.get('relay_open')), **kwargs)

  def test_raw_status_absent_or_echo_cannot_qualify(self):
    for name in ('BRAKE_MODULE', 'STEER_STATUS'):
      for src in (None, 0, 129):
        self.setUp()
        for t in range(0, 540, 10):
          frames = [self.acc(), self.steer(2)]
          if src is not None:
            addr, dat, _ = self.raw_status(name)
            frames.append((addr, dat, src))
          self.assertEqual(self.feed(t, frames, omit_status=(name,), relay_open=True), Phase.OBSERVING)
          self.assertIsNone(self.reader.handoff.good_since)
        self.assertEqual(self.feed(540, [], omit_status=(name,), handoff_marker=True, relay_open=True), Phase.FAULT)

  def test_raw_status_late_first_sample_starts_a_new_window(self):
    for name in ('BRAKE_MODULE', 'STEER_STATUS'):
      self.setUp()
      for t in range(0, 60, 10):
        self.feed(t, [self.steer(2), self.acc()], omit_status=(name,) if t < 50 else (), relay_open=True)
      self.assertEqual(self.reader.handoff.good_since, 50 * MS)

  def test_raw_status_fault_or_error_not_erased_by_clear(self):
    for name in ('BRAKE_MODULE', 'STEER_STATUS'):
      for condition in ('fault', 'truncated', 'checksum', 'repeat'):
        self.setUp()
        for t in range(0, 270, 10):
          self.feed(t, [self.steer(2), self.acc()] + ([self.steer(0)] if t == 0 else []), relay_open=t > 0)
        self.assertEqual(self.reader.handoff.phase, Phase.READY)
        addr, dat, src = self.raw_status(name, 1 if condition == 'fault' else 0)
        if condition == 'checksum':
          dat = dat[:-1] + bytes([dat[-1] ^ 1])
        elif condition == 'truncated':
          dat = dat[:-1]
        frames = [(addr, dat, src)] * (2 if condition == 'repeat' else 1)
        self.assertEqual(self.feed(270, frames, handoff_marker=True, relay_open=True), Phase.FAULT)
        self.assertIsNone(self.reader.handoff.marker)
        self.assertEqual(self.feed(280, [self.steer(2), self.acc()], relay_open=True), Phase.FAULT)
        self.assertFalse(self.cs.accFaulted or self.cs.steerFaultTemporary or self.cs.steerFaultPermanent)

  def test_raw_status_expiry_is_checked_before_refresh(self):
    for name in ('BRAKE_MODULE', 'STEER_STATUS'):
      for refresh in (False, True):
        self.setUp()
        for t in (0, 10, 20, 30, 39, 40):
          omit = (name,) if t and not (refresh and t == 40) else ()
          self.assertEqual(self.feed(t, [self.acc(), self.steer(2)], omit_status=omit, relay_open=True),
                           Phase.OBSERVING if t < 40 else Phase.FAULT)
        self.assertIn('stale', self.reader.handoff.reason)

  def test_default_false_is_not_engagement_evidence(self):
    # Cap'n Proto serializes absent and explicitly-false Bool fields identically.
    paired = structs.CarState(canValid=True)
    paired.cruiseState.available = True
    paired.cruiseState.enabled = False
    self.assertEqual(self.cs.to_bytes(), paired.to_bytes())
    for excluded in (0, 1):
      self.setUp()
      partial = self.cruise()
      partial.pop(excluded)
      self.assertEqual(self.feed(0, partial, raw_cruise=False), Phase.OBSERVING)
      self.assertIsNone(self.reader.handoff.good_since)
      self.assertEqual(self.feed(10, [], raw_cruise=False, handoff_marker=True, relay_open=True), Phase.FAULT)
      self.assertIn('cruise evidence', self.reader.handoff.reason)

  def test_partial_cruise_data_cannot_start_readiness_clock(self):
    for first in (0, 1):
      self.setUp()
      signals = self.cruise()
      for i in range(2):
        frames = [signals[(first + i) % 2], self.steer(2), self.acc()]
        self.assertEqual(self.feed(i * 10, frames, raw_cruise=False, relay_open=True), Phase.OBSERVING)
        self.assertEqual(self.reader.handoff.good_since, None if i == 0 else 10 * MS)

  def test_safety_report_requires_explicit_zero_blocked_count(self):
    for count in (1, -1, 0.0, False, None, '0'):
      self.setUp()
      self.assertEqual(self.feed(0, [self.steer(2), self.acc()], blocked=count, relay_open=True), Phase.FAULT)
      self.assertIn('board rejection count', self.reader.handoff.reason)
      self.assertEqual(self.feed(10, [self.steer(2), self.acc()], relay_open=True), Phase.FAULT)

  def test_counter_only_refusal_at_marker_latches(self):
    for t in range(0, 270, 10):
      self.feed(t, [self.steer(2), self.acc()] + ([self.steer(0)] if t == 0 else []), relay_open=t > 0)
    self.assertEqual(self.reader.handoff.phase, Phase.READY)
    self.assertEqual(self.feed(270, [self.steer(2)], relay_open=True, handoff_marker=True, blocked=1), Phase.FAULT)
    self.assertEqual(self.feed(280, [self.steer(2)], relay_open=True), Phase.FAULT)
    self.assertIsNone(self.reader.handoff.marker)

  def test_raw_cruise_conflict_in_a_batch_cannot_be_erased(self):
    for kw in ({'main': False}, {'active': True}):
      self.setUp()
      self.assertEqual(self.feed(0, [*self.cruise(**kw), *self.cruise()], raw_cruise=False), Phase.FAULT)
      self.assertIn('cruise evidence', self.reader.handoff.reason)

  def test_cruise_evidence_is_physical_checked_and_fresh(self):
    for field in (0, 1):
      for cause in ('echo', 'wrong_bus', 'corrupt', 'repeat'):
        self.setUp()
        pair = self.cruise()
        address, payload, _ = pair[field]
        if cause == 'repeat':
          self.assertEqual(self.feed(0, pair, raw_cruise=False), Phase.OBSERVING)
        else:
          if cause == 'corrupt':
            payload = payload[:-1] + bytes([payload[-1] ^ 1])
          pair[field] = (address, payload, {'corrupt': 1, 'echo': 129, 'wrong_bus': 0}[cause])
        result = self.feed(10, pair, raw_cruise=False, relay_open=True)
        if cause in ('wrong_bus', 'echo'):
          # These are not physical evidence, not proof of corruption either.
          self.assertEqual(result, Phase.OBSERVING)
          self.assertIsNone(self.reader.handoff.good_since)
          self.assertEqual(self.feed(20, [], raw_cruise=False, relay_open=True, handoff_marker=True), Phase.FAULT)
          self.assertIn('cruise evidence', self.reader.handoff.reason)
        else:
          self.assertEqual(result, Phase.FAULT)
          self.assertIn('checksum or counter', self.reader.handoff.reason)

  def test_cruise_refresh_cannot_hide_an_expired_interval(self):
    for missing, limit in ((0, 250), (1, 40)):
      for renew_at_limit in (False, True):
        self.setUp()
        self.assertEqual(self.feed(0, self.cruise(), raw_cruise=False), Phase.OBSERVING)
        for t in range(10, limit + 1, 10):
          raw = []
          if missing == 0 or (t == limit and renew_at_limit):
            raw.append(self.packer[1].make_can_msg('POWERTRAIN_DATA', 1, {'ACC_STATUS': 0}))
          if t == limit and renew_at_limit:
            raw.append(self.packer[1].make_can_msg('SCM_FEEDBACK', 1, {'MAIN_ON': 1}))
          self.assertEqual(self.feed(t, raw, raw_cruise=False), Phase.FAULT if t == limit else Phase.OBSERVING)
        self.assertIn('cruise evidence', self.reader.handoff.reason)

  def test_replay_requires_available_unengaged_cruise(self):
    for change in ('unavailable', 'already_engaged', 'missing', 'not_bool'):
      with self.subTest(change=change):
        self.setUp()
        if change == 'unavailable':
          self.cs.cruiseState.available = False
        elif change == 'already_engaged':
          self.cs.cruiseState.enabled = True
        else:
          self.cs = SimpleNamespace(**{k: getattr(self.cs, k) for k in ('canValid', 'canTimeout', 'accFaulted', 'steerFaultPermanent',
                                                                         'steerFaultTemporary', 'stockAeb', 'stockFcw', 'carFaultedNonCritical')})
          if change == 'not_bool':
            self.cs.cruiseState = SimpleNamespace(available=1, enabled=0)
        self.assertEqual(self.feed(0, [self.acc()]), Phase.FAULT)
        self.cs = structs.CarState(canValid=True)
        self.cs.cruiseState.available = True
        self.assertEqual(self.feed(10, [self.acc()]), Phase.FAULT)

  def test_factory_engagement_cannot_be_hidden_by_same_batch_clear(self):
    for clear in (False, True):
      self.setUp()
      frames = [self.acc(ACC_ENABLED=1)]
      if clear:
        frames.append(self.acc())
      self.assertEqual(self.feed(0, frames), Phase.FAULT)
      self.assertIn('stock ACC active', self.reader.handoff.reason)
      self.assertEqual(self.feed(10, [self.acc()]), Phase.FAULT)

  def test_engagement_at_ready_or_after_marker_vetoes_transition(self):
    for stage in ('ready', 'marked', 'quiet'):
      self.setUp()
      for t in range(0, 270, 10):
        self.feed(t, [self.steer(2), self.acc()] + ([self.steer(0)] if t == 0 else []), relay_open=t > 0)
      self.assertEqual(self.reader.handoff.phase, Phase.READY)
      t = 270
      if stage != 'ready':
        self.assertEqual(self.feed(t, [self.steer(2)], handoff_marker=True, relay_open=True), Phase.CONFIRMING)
        t += 10
      if stage == 'quiet':
        for t in (280, 290, 300, 310):
          self.feed(t, [self.steer(2)], relay_open=True)
        self.assertEqual(self.reader.handoff.phase, Phase.QUIET)
        t += 10
      self.cs.cruiseState.enabled = True
      self.assertEqual(self.feed(t, [self.steer(2)], relay_open=True), Phase.FAULT)
      self.cs.cruiseState.enabled = False
      self.assertEqual(self.feed(t + 10, [self.steer(2)], relay_open=True), Phase.FAULT)

  def test_local_engagement_echo_is_not_factory_evidence(self):
    address, data, _ = self.acc(ACC_ENABLED=1)
    self.assertEqual(self.feed(0, [(address, data, 129)]), Phase.OBSERVING)
    self.assertIsNone(self.reader.handoff.last_stock)

  def test_board_rejection_any_bus_blocks_even_with_confirming_inputs(self):
    for bus in range(8):
      self.setUp()
      self.assertEqual(self.feed(0, [self.steer(2), self.acc(), (0x123, b'', 0xC0 + bus)], relay_open=True), Phase.FAULT)
      self.assertIn('Panda rejected', self.reader.handoff.reason)
      self.assertEqual(self.feed(10, [self.steer(2), self.acc()], relay_open=True), Phase.FAULT)

  def test_buses_and_echo(self):
    for t in range(0, 270, 10):
      frames = [self.steer(2), self.steer(1)]
      if t == 0:
        frames.append(self.steer(0))
      if t % 20 == 0:
        frames.append(self.acc())
      self.feed(t, frames, relay_open=t > 0)
    self.assertEqual(self.reader.handoff.phase, Phase.READY)
    self.assertEqual(self.reader.handoff.last_split, 0)
    self.feed(270, [self.steer(2)], handoff_marker=True, relay_open=True)
    for t in (280, 290, 300, 310):
      # Local TX echoes must not extend the stock stream.
      echo = self.acc()
      self.feed(t, [self.steer(2), (echo[0], echo[1], 129)], relay_open=True)
    self.assertEqual(self.reader.handoff.phase, Phase.QUIET)

  def test_reader_does_not_infer_relay_from_silence(self):
    for t in range(0, 610, 10):
      self.assertEqual(self.feed(t, [self.steer(2), self.acc()]), Phase.OBSERVING)
    self.assertEqual(self.feed(610, [self.steer(2), self.acc()], handoff_marker=True), Phase.FAULT)

  def test_reader_accepts_recorded_timeout_as_failure_only(self):
    self.assertEqual(self.feed(0, [self.steer(2), self.acc()], relay_open=True, relay_timed_out=True), Phase.FAULT)
    self.assertIn('relay timeout', self.reader.handoff.reason)

  def test_warning_before_clear_in_same_batch(self):
    for signal in ('ACC_FAULTED', 'AEB_STATUS', 'AEB_BRAKING', 'AEB_PREPARE'):
      self.setUp()
      frames = iter([self.steer(2), self.acc(**{signal: 1}), self.acc()])
      self.assertEqual(self.feed(0, frames), Phase.FAULT)
      self.assertIn('radar fault', self.reader.handoff.reason)

  def test_corrupt_or_truncated_packet(self):
    addr, data, src = self.acc()
    for bad in (data[:-1], data[:-1] + bytes([data[-1] ^ 1])):
      self.setUp()
      self.assertEqual(self.feed(0, [(addr, bad, src)]), Phase.FAULT)

  def test_counter_must_advance_after_first_sample(self):
    msg = self.steer(0)
    self.assertEqual(self.feed(0, [msg]), Phase.OBSERVING)
    self.assertEqual(self.feed(10, [msg]), Phase.FAULT)

  def test_car_fault_is_preserved(self):
    for key in ('accFaulted', 'canTimeout', 'steerFaultTemporary', 'steerFaultPermanent', 'stockAeb', 'stockFcw', 'canValid'):
      self.setUp()
      setattr(self.cs, key, key != 'canValid')
      self.assertEqual(self.feed(0, [self.acc()]), Phase.FAULT)
      self.assertEqual(getattr(self.cs, key), key != 'canValid')

  def test_radar_warning_or_emergency_braking(self):
    for signal in ('ACC_FAULTED', 'AEB_STATUS', 'AEB_BRAKING', 'AEB_PREPARE'):
      self.setUp()
      self.assertEqual(self.feed(0, [self.acc(**{signal: 1})]), Phase.FAULT)


class TestAcquisitionContract(unittest.TestCase):
  def setUp(self):
    self.reader = MdxReplayReader(mdx_params()[0])
    self.h = self.reader.handoff
    self.cs = structs.CarState(canValid=True)
    self.cs.cruiseState.available = True

  def sample(self, t, **changes):
    args = dict(time_ns=t, camera_rx=True, split_rx=False, stock_rx=True, healthy=True, safety_ready=True, relay_open=True,
                **synthetic(t, True, True))
    args.update(changes)
    return self.h.observe(Observation(**args))

  def test_no_unstamped_readiness(self):
    for missing in ({'safety_capture': None}, {'relay_capture': None}, {'relay_capture': None, 'safety_capture': None}):
      self.setUp()
      for t in range(0, 650, 10):
        self.assertEqual(self.sample(t * MS, **missing), Phase.OBSERVING)
      self.assertEqual(self.sample(650 * MS, handoff_marker=True, **missing), Phase.FAULT)

  def test_invalid_capture_latches(self):
    for key, channel, wrong in [('safety_capture', Source.SAFETY_STATE, Source.RELAY_SENSOR),
                                 ('relay_capture', Source.RELAY_SENSOR, Source.SAFETY_STATE)]:
      for bad in (Capture(channel, 0, 999999999, True), Capture(channel, 60 * MS, 999999999, True),
                  Capture(wrong, 50 * MS, 999999999, True), Capture(channel, 50 * MS, 999999999, False),
                  Capture(channel, 40 * MS, 999999999, True), Capture(channel, 50 * MS, 40 * MS, True),
                  Capture(channel, 50 * MS, -1, True), Capture(channel, 50 * MS, True, True), True):
        with self.subTest(key=key, bad=bad):
          self.setUp()
          self.sample(40 * MS)
          self.assertEqual(self.sample(50 * MS, **{key: bad}), Phase.FAULT)
          reason = self.h.reason
          self.assertEqual(self.sample(60 * MS), Phase.FAULT)
          self.assertEqual(self.h.reason, reason)

  def test_missing_captures_after_marker(self):
    for key in ('safety_capture', 'relay_capture'):
      self.setUp()
      for t in range(0, 510, 10):
        self.sample(t * MS)
      self.assertEqual(self.sample(510 * MS, handoff_marker=True), Phase.CONFIRMING)
      self.assertEqual(self.sample(520 * MS, **{key: None}), Phase.FAULT)

  def test_fresh_delivery_does_not_bridge_an_acquisition_gap(self):
    for key, source in [('safety_capture', Source.SAFETY_STATE), ('relay_capture', Source.RELAY_SENSOR)]:
      for jump in (30, 31, 40):
        self.setUp()
        self.assertEqual(self.sample(30 * MS, **{key: Capture(source, 0, 0, True)}), Phase.OBSERVING)
        phase = self.sample(40 * MS, **{key: Capture(source, jump * MS, 1, True)})
        self.assertEqual(phase, Phase.FAULT if jump > 30 else Phase.OBSERVING)
        if jump > 30:
          self.assertIn('capture gap', self.h.reason)
          self.assertEqual(self.sample(50 * MS), Phase.FAULT)

  def test_delivery_time_cannot_stretch_the_measured_window(self):
    for key, source in [('safety_capture', Source.SAFETY_STATE), ('relay_capture', Source.RELAY_SENSOR)]:
      self.setUp()
      for t in range(0, 520, 10):
        stamp = t if t < 500 else t - 5
        phase = self.sample(t * MS, **{key: Capture(source, stamp * MS, t, True)})
        self.assertEqual(phase, Phase.READY if t == 510 else Phase.OBSERVING)

  def test_replayed_batch_time_cannot_rewrite_capture(self):
    self.sample(10 * MS)
    self.assertEqual(self.sample(20 * MS, **synthetic(10 * MS, True, True)), Phase.FAULT)

  def test_malformed_unrelated_frame_or_iterator(self):
    def broken():
      yield (1, b'', 1)
      raise RuntimeError()
    for frames in ([None], None, [(1,)], [(False, b'', 1)], [(1, None, 1)], [(-1, b'', 2)], [(1, b'', 256)],
                   [(1, b'x' * 65, 2)], {'bad': 1}, b'', broken(), [(1, b'', 1)] * 513):
      self.setUp()
      self.assertEqual(self.reader.update(0, frames, car_state=self.cs, safety_ready=True, relay_open=True), Phase.FAULT)
      self.assertEqual(self.reader.update(MS, [], car_state=self.cs, safety_ready=False), Phase.FAULT)

  def test_noncritical_fault_or_invalid_health(self):
    self.cs.carFaultedNonCritical = True
    for cs in (self.cs, None):
      self.setUp()
      self.assertEqual(self.reader.update(0, [], car_state=cs, safety_ready=True), Phase.FAULT)

  def test_malformed_time_or_flag(self):
    for bad in ({'time_ns': True}, {'time_ns': float('nan')}, {'relay_open': 1}, {'safety_ready': 'false'}, {'healthy': 1}):
      self.setUp()
      self.assertEqual(self.sample(0, **bad), Phase.FAULT)
