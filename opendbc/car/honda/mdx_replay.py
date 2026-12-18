"""Offline startup evaluation for the 2022-24 MDX. No device, TX or diagnostic APIs.

Use validated observations from the split radar bus, not steering on the powertrain
bus. The transition markers are recorded/simulated evidence, never requests to an ECU.
"""
from dataclasses import dataclass
from enum import Enum, auto
from itertools import islice

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.mdx_startup import STATUS_MAX_AGE_MS, board_rejected, classic_mdx, decode_frame, stock_issue
from opendbc.car.honda.values import DBC


class Phase(Enum):
  OBSERVING = auto()
  READY = auto()
  CONFIRMING = auto()
  QUIET = auto()
  REPLACEMENT = auto()
  FAULT = auto()


class Source(Enum):
  SAFETY_STATE = auto()
  RELAY_SENSOR = auto()


@dataclass(frozen=True)
class Capture:
  """Original acquisition stamp and value, not the reader's delivery time.

  Source identity is a contract with the recorder, not cryptographic proof. Never
  manufacture a relay channel from actuator commands, silence or a fault's absence.
  """
  source: Source
  time_ns: int
  sequence: int
  asserted: bool


@dataclass(frozen=True)
class Observation:
  # One recorded or simulated sample, chronologically ordered. No default for readiness.
  time_ns: int
  camera_rx: bool
  split_rx: bool
  stock_rx: bool
  healthy: bool
  safety_ready: bool
  handoff_marker: bool = False
  replacement_tx: bool = False
  # Independent, current evidence, never inferred from bus silence or a marker.
  relay_open: bool | None = None
  relay_timed_out: bool = False
  safety_capture: Capture | None = None
  relay_capture: Capture | None = None


class MdxHandoff:
  """Track one ignition cycle. A rejected trace stays rejected until a new instance.

  The timing hypotheses come from the old MDX branch. They are replay parameters,
  not validated vehicle limits. A timer by itself cannot make a transition eligible.
  """
  MS = 1_000_000
  SPLIT_QUIET = 250 * MS
  LATE_BOOT = 500 * MS
  RADAR_QUIET = 40 * MS
  MAX_SAMPLE_GAP = 30 * MS
  MAX_CAMERA_AGE = 30 * MS
  # Conservative offline review threshold, not a verified hardware deadline.
  GAP_REVIEW = 110 * MS
  CONFIRMATION_TIMEOUT = 500 * MS

  def __init__(self, cp: structs.CarParams):
    if not classic_mdx(cp) or not cp.openpilotLongitudinalControl:
      raise ValueError('requires classic Bosch MDX with alternate brake and alpha longitudinal')
    self.phase = Phase.OBSERVING
    self.reason = ''
    self.last_time: int | None = None
    self.last_stock: int | None = None
    self.last_camera: int | None = None
    self.last_split: int | None = None
    self.good_since: int | None = None
    self.marker: int | None = None
    self.last_replacement: int | None = None
    self.gap_ns: int | None = None
    self.last_capture: dict[Source, Capture] = {}

  def reject(self, reason: str) -> Phase:
    if self.phase != Phase.FAULT:
      self.phase = Phase.FAULT
      self.reason = reason
    return self.phase

  def observe(self, event: Observation, *, cruise_pending: bool = False) -> Phase:
    if self.phase == Phase.FAULT:
      return self.phase
    if not isinstance(event, Observation) or type(cruise_pending) is not bool:
      return self.reject('invalid observation')
    t = event.time_ns
    if (type(t) is not int or any(type(x) is not bool for x in (event.camera_rx, event.split_rx, event.stock_rx, event.healthy,
                                                               event.safety_ready, event.handoff_marker, event.replacement_tx,
                                                               event.relay_timed_out)) or
        (event.relay_open is not None and type(event.relay_open) is not bool)):
      return self.reject('malformed observation')
    if t < 0 or (self.last_time is not None and not 0 < t - self.last_time <= self.MAX_SAMPLE_GAP):
      return self.reject('invalid time or missing samples')
    self.last_time = t
    if cruise_pending and (event.handoff_marker or self.marker is not None):
      return self.reject('missing raw cruise evidence')
    if not event.healthy:
      return self.reject('invalid CAN or vehicle fault')
    if event.relay_timed_out:
      return self.reject('recorded relay timeout')
    if event.relay_open is True and event.split_rx:
      return self.reject('relay evidence contradicts split traffic')
    if self.marker is not None and event.relay_open is not True:
      return self.reject('relay evidence lost during handoff')
    # Strict offline screen, not an in-vehicle deadline. A repeated delivery,
    # even with a new batch time, is not another independent observation.
    complete = True
    for channel, capture, value in ((Source.SAFETY_STATE, event.safety_capture, event.safety_ready),
                                    (Source.RELAY_SENSOR, event.relay_capture, event.relay_open)):
      if capture is None:
        complete = False
        continue
      if (not isinstance(capture, Capture) or capture.source is not channel or type(capture.asserted) is not bool or
          capture.asserted is not value or type(capture.time_ns) is not int or type(capture.sequence) is not int or
          capture.sequence < 0 or capture.time_ns < 0 or not 0 <= t - capture.time_ns <= self.MAX_SAMPLE_GAP):
        return self.reject('invalid or stale capture')
      previous = self.last_capture.get(channel)
      if previous is not None and (capture.sequence <= previous.sequence or capture.time_ns <= previous.time_ns):
        return self.reject('repeated or reversed capture')
      if previous is not None and capture.time_ns - previous.time_ns > self.MAX_SAMPLE_GAP:
        return self.reject('independent capture gap')
      self.last_capture[channel] = capture
    if self.marker is not None and not complete:
      return self.reject('independent capture lost during handoff')
    # Evaluate gaps before a new frame can make its own stream look fresh again.
    if self.last_camera is not None and t - self.last_camera > self.MAX_CAMERA_AGE:
      if self.marker is not None:
        return self.reject('camera stream interrupted')
      self.good_since = None
      self.phase = Phase.OBSERVING
    if self.last_stock is not None and t - self.last_stock >= self.RADAR_QUIET:
      if self.marker is None:
        self.good_since = None
        self.phase = Phase.OBSERVING
      elif event.stock_rx and t - self.marker >= self.RADAR_QUIET:
        return self.reject('stock stream resumed')
    if event.camera_rx:
      self.last_camera = t
    if event.split_rx:
      self.last_split = t
    if event.stock_rx:
      self.last_stock = t
    camera_fresh = self.last_camera is not None and t - self.last_camera <= self.MAX_CAMERA_AGE
    stock_fresh = self.last_stock is not None and t - self.last_stock < self.RADAR_QUIET

    if self.marker is None:
      if event.replacement_tx:
        return self.reject('replacement before handoff')
      if cruise_pending or event.split_rx or not (complete and stock_fresh and camera_fresh and event.safety_ready and event.relay_open is True):
        self.good_since = None
        self.phase = Phase.OBSERVING
      else:
        if self.good_since is None:
          self.good_since = t
        margin = self.SPLIT_QUIET if self.last_split is not None else self.LATE_BOOT
        # Delivery jitter cannot fill a hole in either physical stream or
        # extend the observed window past the earlier acquisition.
        observed_through = min(sample.time_ns for sample in self.last_capture.values())
        if observed_through - self.good_since >= margin:
          self.phase = Phase.READY
      if event.handoff_marker:
        if self.phase != Phase.READY:
          return self.reject('premature handoff')
        self.marker = t
        self.phase = Phase.CONFIRMING
      return self.phase

    if event.handoff_marker or event.split_rx or not event.safety_ready or not camera_fresh:
      return self.reject('handoff repeated or readiness lost')
    if self.last_stock is None:
      return self.reject('no verified stock stream')
    if self.phase == Phase.CONFIRMING:
      if t - self.marker >= self.CONFIRMATION_TIMEOUT:
        return self.reject('no timely confirmation')
      if t - max(self.marker, self.last_stock) >= self.RADAR_QUIET:
        self.phase = Phase.QUIET
    elif event.stock_rx:
      return self.reject('stock stream resumed')
    if self.phase != Phase.REPLACEMENT and t - self.last_stock > self.GAP_REVIEW:
      return self.reject('handoff gap needs review')
    if self.last_replacement is not None and t - self.last_replacement >= self.RADAR_QUIET:
      return self.reject('replacement stream interrupted')
    if event.replacement_tx:
      if self.phase == Phase.CONFIRMING or event.stock_rx:
        return self.reject('stock/replacement overlap or silence not confirmed')
      if self.last_replacement is None:
        self.gap_ns = t - self.last_stock
      self.last_replacement = t
      self.phase = Phase.REPLACEMENT
    return self.phase


class MdxReplayReader:
  """Decode a time-ordered RX trace with the same DBC and checksum checks as the car.

  Inputs are individual acquisition batches. TX evidence comes separately from the
  recording, not just send intentions. A safety capture must also include the
  original blocked count. Wait for physical MAIN, engagement, brake-module
  and steering status. Incomplete windows cannot prove a successful handoff.
  """
  def __init__(self, cp: structs.CarParams):
    self.handoff = MdxHandoff(cp)
    bus = CanBus(cp)
    dbc = DBC[cp.carFingerprint][Bus.pt]
    self.camera = CANParser(dbc, [('STEERING_CONTROL', 100)], bus.camera)
    self.split = CANParser(dbc, [('STEERING_CONTROL', 100)], bus.radar)
    self.stock = CANParser(dbc, [('ACC_CONTROL', 50)], bus.pt)
    self.main = CANParser(dbc, [('SCM_FEEDBACK', 0)], bus.pt)
    self.power = CANParser(dbc, [('POWERTRAIN_DATA', 0)], bus.pt)
    self.brake = CANParser(dbc, [('BRAKE_MODULE', 0)], bus.pt)
    self.eps = CANParser(dbc, [('STEER_STATUS', 0)], bus.pt)
    self.status = {'main': self.main, 'power': self.power, 'brake': self.brake, 'eps': self.eps}
    self.last_status: dict[str, int] = {}

  def _rx(self, parser, time_ns, frames):
    # Only the requested RX signal matters, not other traffic or a local transmit echo.
    address, = parser.addresses
    matches = [msg for msg in frames if msg[0] == address and msg[2] == parser.bus]
    if not matches:
      return False
    for msg in matches:
      values = decode_frame(parser, time_ns, msg)
      if (parser is self.main and not values['MAIN_ON']) or (parser is self.power and values['ACC_STATUS']):
        raise ValueError('conflicting raw cruise evidence')
      if parser is self.brake and values['CRUISE_FAULT']:
        raise ValueError('raw brake cruise fault')
      if parser is self.eps and values['STEER_STATUS']:
        raise ValueError('raw steering status not normal')
      if parser is self.stock and (issue := stock_issue(values)):
        raise ValueError(issue)
    return True

  def update(self, time_ns, frames, *, car_state, safety_ready: bool, handoff_marker: bool = False,
             replacement_tx: bool = False, relay_open: bool | None = None, relay_timed_out: bool = False,
             safety_capture: Capture | None = None, relay_capture: Capture | None = None, safety_tx_blocked: int | None = None):
    if self.handoff.phase == Phase.FAULT:
      return Phase.FAULT
    # A missing rejection packet is not acceptance. Screen the board counter
    # on the same report as the safety evidence, not a value held across ticks.
    if safety_capture is not None or safety_tx_blocked is not None:
      if type(safety_tx_blocked) is not int or safety_tx_blocked != 0:
        return self.handoff.reject('missing or nonzero board rejection count')
    if type(time_ns) is not int or time_ns < 0:
      return self.handoff.reject('invalid batch time')
    try:
      flags = (car_state.canTimeout, car_state.accFaulted, car_state.steerFaultPermanent, car_state.steerFaultTemporary,
               car_state.stockAeb, car_state.stockFcw, car_state.carFaultedNonCritical)
      healthy = car_state.canValid is True and all(x is False for x in flags)
      # Neither a clear warning bit nor a quiet radar establishes that stock
      # cruise is available and disengaged. Incomplete recordings cannot qualify.
      if car_state.cruiseState.available is not True or car_state.cruiseState.enabled is not False:
        return self.handoff.reject('missing or conflicting cruise state')
      # Bound generator input, and validate even unrelated frames before any parser sees the batch.
      if isinstance(frames, (str, bytes, bytearray, dict)):
        return self.handoff.reject('malformed batch')
      frames = tuple(islice(frames, 513))
      if len(frames) > 512 or any(not isinstance(m, (list, tuple)) or len(m) != 3 or type(m[0]) is not int or
                                  not 0 <= m[0] <= 0x1fffffff or not isinstance(m[1], bytes) or len(m[1]) > 64 or
                                  type(m[2]) is not int or not 0 <= m[2] <= 255 for m in frames):
        return self.handoff.reject('malformed batch')
      if any(board_rejected(m[2]) for m in frames):
        return self.handoff.reject('Panda rejected a transmission')
    except Exception:
      # Treat a failed iterator or a missing health field as an incomplete acquisition.
      return self.handoff.reject('unreadable batch or health')
    try:
      rx = [self._rx(parser, time_ns, frames) for parser in (self.camera, self.split, self.stock)]
      # Default false fields in a summary are not proof of a clear fault or
      # disengagement. Require the physical inputs on their original buses.
      for key, age_ms in STATUS_MAX_AGE_MS.items():
        last = self.last_status.get(key)
        if last is not None and time_ns - last >= age_ms * self.handoff.MS:
          return self.handoff.reject('stale raw cruise evidence: ' + key)
        if self._rx(self.status[key], time_ns, frames):
          self.last_status[key] = time_ns
      pending = len(self.last_status) != len(STATUS_MAX_AGE_MS)
    except ValueError as exc:
      return self.handoff.reject(str(exc))
    return self.handoff.observe(Observation(time_ns, *rx, healthy, safety_ready, handoff_marker, replacement_tx,
                                             relay_open=relay_open, relay_timed_out=relay_timed_out,
                                             safety_capture=safety_capture, relay_capture=relay_capture), cruise_pending=pending)
