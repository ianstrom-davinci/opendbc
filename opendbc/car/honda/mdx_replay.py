"""Offline startup evaluation for the 2022-24 MDX. No device, TX or diagnostic APIs.

Use validated observations from the split radar bus, not steering on the powertrain
bus. The transition markers are recorded/simulated evidence, never requests to an ECU.
"""
from dataclasses import dataclass
from enum import Enum, auto

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.values import CAR, DBC, HondaFlags


class Phase(Enum):
  OBSERVING = auto()
  READY = auto()
  CONFIRMING = auto()
  QUIET = auto()
  REPLACEMENT = auto()
  FAULT = auto()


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
    required = HondaFlags.BOSCH | HondaFlags.BOSCH_ALT_RADAR | HondaFlags.BOSCH_ALT_BRAKE
    if (cp.carFingerprint != CAR.ACURA_MDX_4G or not cp.openpilotLongitudinalControl or
        cp.flags & required != required or cp.flags & (HondaFlags.BOSCH_CANFD | HondaFlags.BOSCH_RADARLESS)):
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

  def reject(self, reason: str) -> Phase:
    if self.phase != Phase.FAULT:
      self.phase = Phase.FAULT
      self.reason = reason
    return self.phase

  def observe(self, event: Observation) -> Phase:
    if self.phase == Phase.FAULT:
      return self.phase
    t = event.time_ns
    if t < 0 or (self.last_time is not None and not 0 < t - self.last_time <= self.MAX_SAMPLE_GAP):
      return self.reject('invalid time or missing samples')
    self.last_time = t
    if not event.healthy:
      return self.reject('invalid CAN or vehicle fault')
    if event.relay_timed_out:
      return self.reject('recorded relay timeout')
    if event.relay_open is True and event.split_rx:
      return self.reject('relay evidence contradicts split traffic')
    if self.marker is not None and event.relay_open is not True:
      return self.reject('relay evidence lost during handoff')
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
      if not (stock_fresh and camera_fresh and event.safety_ready and event.relay_open is True) or event.split_rx:
        self.good_since = None
        self.phase = Phase.OBSERVING
      else:
        if self.good_since is None:
          self.good_since = t
        margin = self.SPLIT_QUIET if self.last_split is not None else self.LATE_BOOT
        if t - self.good_since >= margin:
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
  recorded send channel. Never infer a safe handoff merely from missing/invalid RX.
  """
  def __init__(self, cp: structs.CarParams):
    self.handoff = MdxHandoff(cp)
    bus = CanBus(cp)
    dbc = DBC[cp.carFingerprint][Bus.pt]
    self.camera = CANParser(dbc, [('STEERING_CONTROL', 100)], bus.camera)
    self.split = CANParser(dbc, [('STEERING_CONTROL', 100)], bus.radar)
    self.stock = CANParser(dbc, [('ACC_CONTROL', 50)], bus.pt)

  def _rx(self, parser, time_ns, frames):
    # Only the requested RX signal matters, not other traffic or a local transmit echo.
    address, = parser.addresses
    matches = [msg for msg in frames if msg[0] == address and msg[2] == parser.bus]
    if not matches:
      return False
    state = parser.message_states[address]
    for msg in matches:
      # A capture can start at any counter value. From the second frame onward
      # require strict continuity in addition to the parser's checksum validation.
      previous = state.counter if state.timestamps else None
      if len(msg[1]) != state.size or address not in parser.update([(time_ns, [msg])]):
        raise ValueError('invalid frame length, checksum or counter')
      maximum = parser.dbc.addr_to_msg[address].sigs['COUNTER'].max_counter
      if previous is not None and state.counter != (previous + 1) % (maximum + 1):
        raise ValueError('invalid frame length, checksum or counter')
      # Check each frame before a later clear one can overwrite its warning.
      if parser is self.stock and any(parser.vl['ACC_CONTROL'][sig] for sig in ('ACC_FAULTED', 'AEB_STATUS', 'AEB_BRAKING', 'AEB_PREPARE')):
        raise ValueError('radar fault or emergency braking')
    return True

  def update(self, time_ns, frames, *, car_state, safety_ready: bool, handoff_marker: bool = False,
             replacement_tx: bool = False, relay_open: bool | None = None, relay_timed_out: bool = False):
    healthy = (car_state.canValid and not car_state.canTimeout and not car_state.accFaulted and
               not car_state.steerFaultPermanent and not car_state.steerFaultTemporary and not car_state.stockAeb and not car_state.stockFcw)
    frames = tuple(frames)  # all three parsers must see the same batch, even for a generator
    try:
      rx = [self._rx(parser, time_ns, frames) for parser in (self.camera, self.split, self.stock)]
    except ValueError as exc:
      return self.handoff.reject(str(exc))
    return self.handoff.observe(Observation(time_ns, *rx, healthy, safety_ready, handoff_marker, replacement_tx,
                                             relay_open=relay_open, relay_timed_out=relay_timed_out))
