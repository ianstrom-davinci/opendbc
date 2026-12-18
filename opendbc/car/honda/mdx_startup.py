"""Classic 2022-24 MDX startup inputs, shared by the passive interface and simulation.

One update per CarInterface cycle, not per packet. No diagnostic, transmit or
actuator API. Traffic windows describe the OLD timing heuristic, not relay state.
"""
from enum import Enum, auto

from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.values import CAR, DBC, HondaFlags


def classic_mdx(cp) -> bool:
  required = HondaFlags.BOSCH | HondaFlags.BOSCH_ALT_RADAR | HondaFlags.BOSCH_ALT_BRAKE
  return (cp.carFingerprint == CAR.ACURA_MDX_4G and cp.flags & required == required and
          not cp.flags & (HondaFlags.BOSCH_CANFD | HondaFlags.BOSCH_RADARLESS))


def decode_frame(parser, time_ns, msg):
  """Check a single matching input before a later frame can hide an error."""
  address, data, bus = msg
  state = parser.message_states[address]
  previous = state.counter if state.timestamps else None
  if bus != parser.bus or len(data) != state.size or address not in parser.update([(time_ns, [msg])]):
    raise ValueError('invalid frame length, checksum or counter')
  maximum = parser.dbc.addr_to_msg[address].sigs['COUNTER'].max_counter
  if previous is not None and state.counter != (previous + 1) % (maximum + 1):
    raise ValueError('invalid frame length, checksum or counter')
  return parser.vl[address]


class Window(Enum):
  WAIT = auto()
  SPLIT_QUIET = auto()
  LATE_BOOT = auto()


class MdxTraffic:
  """Receive-only port of 835a430b carstate.py. Never equate silence with an open relay."""
  def __init__(self):
    self.stock_missed = 0
    self.split_missed = 0
    self.split_seen = False
    self.stock_seen = False
    self.stock_alive = False
    self.window = Window.WAIT

  def tick(self, stock_rx: bool, split_rx: bool) -> None:
    self.stock_seen |= stock_rx
    self.stock_missed = 0 if stock_rx else min(4, self.stock_missed + 1)
    self.stock_alive = self.stock_missed < 4
    self.split_seen |= split_rx
    self.split_missed = 0 if split_rx else min(50, self.split_missed + 1)
    self.window = Window.WAIT
    if self.split_seen and self.split_missed >= 25:
      self.window = Window.SPLIT_QUIET
    elif not self.split_seen and self.stock_alive and self.split_missed >= 50:
      self.window = Window.LATE_BOOT


RADAR_WARNINGS = ('ACC_FAULTED', 'AEB_STATUS', 'AEB_BRAKING', 'AEB_PREPARE')
# Existing review screens shared by passive timing analysis and raw replay.
# These are not vehicle deadlines or reasons to suppress a vehicle alert.
STATUS_MAX_AGE_MS = {'brake': 40, 'eps': 40, 'main': 250, 'power': 40}


def board_rejected(source: int) -> bool:
  # pandad/panda.h: a rejection is a local refusal, not a returned TX echo
  # or physical traffic. The transport header carries a three-bit bus index.
  return 0xC0 <= source < 0xC8


def stock_issue(values) -> str:
  if any(values[s] for s in RADAR_WARNINGS):
    return 'radar fault or emergency braking'
  return 'stock ACC active' if values['ACC_ENABLED'] else ''


class MdxStartupInputs:
  """Per-interface receive state. No parser here can vote the global CAN state valid.

  The split bus can legitimately go quiet; use independent parsers so adding that
  observation cannot change the upstream validity checks or mask a timeout.
  Freshness bounds are conservative development screens, not measured vehicle limits.
  """
  MS = 1_000_000

  def __init__(self, cp):
    if not classic_mdx(cp):
      raise ValueError('requires a classic alternate-brake MDX')
    self.traffic = MdxTraffic()
    self.cycle = 0
    self.single_sample = False
    self.time_ns: int | None = None
    self.error = 'no input'
    self.camera_rx = self.split_rx = self.stock_rx = False
    self.brake_fault: bool | None = None
    self.main_on: bool | None = None
    self.acc_active: bool | None = None
    self.eps_ok = False
    self.radar_issue = ''
    self.board_rejection_seen = False
    self.stamps: dict[str, int] = {}
    self.parsers = {}
    bus = CanBus(cp)
    dbc = DBC[cp.carFingerprint][Bus.pt]
    for key, source, signal in [('camera', bus.camera, 'STEERING_CONTROL'), ('split', bus.radar, 'STEERING_CONTROL'),
                                ('stock', bus.pt, 'ACC_CONTROL'), ('brake', bus.pt, 'BRAKE_MODULE'),
                                ('main', bus.pt, 'SCM_FEEDBACK'), ('power', bus.pt, 'POWERTRAIN_DATA'),
                                ('eps', bus.pt, 'STEER_STATUS')]:
      parser = CANParser(dbc, [(signal, 0)], source)
      address, = parser.addresses
      self.parsers[source, address] = key, parser

  def fresh(self, key, ms):
    return self.time_ns is not None and key in self.stamps and 0 <= self.time_ns - self.stamps[key] < ms * self.MS

  @staticmethod
  def well_formed(packets) -> bool:
    # Structure and types only. The native decoder delivers concrete lists/tuples;
    # never consume an unbounded iterator, even if a test or replay supplies one.
    # No size limit here: a large but valid backlog after a late cycle must reach the
    # ordinary parser exactly as upstream, not be replaced by an empty update.
    if type(packets) not in (list, tuple):
      return False
    for entry in packets:
      if type(entry) not in (list, tuple) or len(entry) != 2:
        return False
      t, frames = entry
      if type(t) is not int or not 0 <= t < (1 << 64) or type(frames) not in (list, tuple):
        return False
      for msg in frames:
        if (not isinstance(msg, (tuple, list)) or len(msg) != 3 or type(msg[0]) is not int or not 0 <= msg[0] <= 0x1fffffff or
            type(msg[1]) is not bytes or len(msg[1]) > 64 or type(msg[2]) is not int or not 0 <= msg[2] <= 255):
          return False
    return True

  def update(self, packets, state) -> None:
    if not self.well_formed(packets):
      packets = []
      state.canValid = False
    self.cycle += 1
    self.single_sample = len(packets) == 1
    self.camera_rx = self.split_rx = self.stock_rx = False
    # Keep a board refusal for the entire observed start, including a refusal
    # in a grouped or non-monotone acquisition. It invalidates the evaluation;
    # it is NOT evidence of a vehicle fault or of a change to MAIN.
    self.board_rejection_seen |= any(board_rejected(source) for _, frames in packets for _, _, source in frames)
    self.error = 'Panda rejected a transmission' if self.board_rejection_seen else ''
    saw_fault = False
    dropout = not packets
    for t, frames in packets:
      if self.time_ns is not None and not 0 < t - self.time_ns <= 30 * self.MS:
        dropout = True
      if self.time_ns is not None and t <= self.time_ns:
        continue
      self.time_ns = t
      # Test the *previous* observation before any newly arrived value can
      # hide an expired interval. Do not manufacture a CarState fault.
      if any(key in self.stamps and not self.fresh(key, age) for key, age in STATUS_MAX_AGE_MS.items()):
        self.error = self.error or 'expired raw status interval'
      for msg in frames:
        address, _, source = msg
        match = self.parsers.get((source, address))
        if match is None:
          continue  # In particular, no local transmit echoes or PT steering as split evidence.
        key, parser = match
        try:
          values = decode_frame(parser, t, msg)
        except ValueError:
          self.stamps.pop(key, None)
          dropout = True
          continue
        self.stamps[key] = t
        if key == 'camera':
          self.camera_rx = True
        elif key == 'split':
          self.split_rx = True
        elif key == 'stock':
          self.stock_rx = True
          # Match the stock Bosch predicate on a single verified incoming frame.
          # In Alpha mode the base parser does not subscribe to stock ACC. Preserve
          # a positive indication through a same-batch clear, never infer it from
          # a preparation bit, a radar fault, separate frames or our own echoes.
          if values['AEB_STATUS'] and values['ACCEL_COMMAND'] < -1e-5:
            state.stockAeb = True
          self.radar_issue = stock_issue(values)
          self.error = self.error or self.radar_issue
        elif key == 'eps':
          self.eps_ok = not values['STEER_STATUS']
          if not self.eps_ok:
            self.error = self.error or 'EPS not normal'
        elif key == 'brake':
          self.brake_fault = bool(values['CRUISE_FAULT'])
          saw_fault |= self.brake_fault
        elif key == 'main':
          self.main_on = bool(values['MAIN_ON'])
          if not self.main_on:
            self.error = self.error or 'MAIN off'
        elif key == 'power':
          self.acc_active = bool(values['ACC_STATUS'])
          if self.acc_active:
            self.error = self.error or 'stock ACC active'

    # The old startup grace could hide a persistent fault. Only add evidence
    # or veto availability; never clear an upstream warning or set MAIN true.
    if saw_fault or self.brake_fault:
      state.accFaulted = True
    if state.accFaulted or not state.canValid or state.canTimeout or self.main_on is False:
      state.cruiseState.available = False

    # The remaining screens apply only to the shadow model, not to the
    # vehicle's reported MAIN state. A delayed acquisition is not a brake fault.
    if dropout:
      self.stamps.clear()
      self.traffic = MdxTraffic()
      self.error = self.error or 'incomplete or corrupt acquisition'
    else:
      self.traffic.tick(self.stock_rx, self.split_rx)
    known = all(self.fresh(key, age) for key, age in STATUS_MAX_AGE_MS.items())
    self.error = self.error or self.radar_issue
    if not known or not self.eps_ok or not self.main_on or self.acc_active or not state.cruiseState.available or state.cruiseState.enabled:
      self.error = self.error or 'missing or inconsistent cruise inputs'
    if not state.canValid or state.canTimeout or state.accFaulted or state.steerFaultPermanent or state.steerFaultTemporary or \
       state.stockAeb or state.stockFcw or state.carFaultedNonCritical:
      self.error = self.error or 'invalid CAN or vehicle fault'
