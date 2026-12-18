"""Clocked MDX startup model. Tests only: never imported by a vehicle process.

Unlike replay this predicts a timeline without requiring a handoff marker or a
reported replacement stream. The predictions are *not* observations. There are
no CAN payloads, hardware callbacks, diagnostic APIs or permissions here.
"""
from opendbc.car.honda.mdx_replay import Capture, MdxHandoff, Observation, Phase
from opendbc.car.honda.mdx_startup import MdxStartupInputs, Window


class MdxStartupSimulation:
  """Model one start, aligned to actual passive CarInterface.update calls.

  Model the old five-cycle separation, four missed stock cycles, and controller
  cadence. Require elapsed time as well as counts, independent acquisitions and
  valid streams. A failed attempt ends this simulation, never retries or resets.
  """
  def __init__(self, interface):
    if not (interface.CP.passive and interface.CP.dashcamOnly and isinstance(interface.mdx_startup, MdxStartupInputs)):
      raise ValueError('requires a passive MDX interface')
    self._check = MdxHandoff(interface.CP)
    self._inputs = interface.mdx_startup
    self._cycle = self._inputs.cycle
    self._frame = -1
    self._start_frame: int | None = None
    self.settle_ns: int | None = None
    self.cutover_ns: int | None = None
    self.first_slot_ns: int | None = None
    self.acc_slots = 0
    self.hud_slots = 0
    self.keepalive_slots = 0

  @property
  def phase(self):
    if self._check.phase == Phase.READY and self.settle_ns is None:
      return Phase.OBSERVING
    return self._check.phase

  @property
  def reason(self):
    return self._check.reason

  @property
  def predicted_gap_ns(self):
    return self._check.gap_ns

  def step(self, *, safety: Capture | None = None, relay: Capture | None = None, relay_timed_out: bool = False) -> Phase:
    """Record one hypothetical control tick. Do not fabricate inputs for a recording."""
    h, inputs = self._check, self._inputs
    if h.phase == Phase.FAULT:
      return h.phase
    t = inputs.time_ns
    if inputs.cycle != self._cycle + 1 or t is None or not inputs.single_sample:
      return h.reject('not exactly one acquisition per simulation tick')
    self._cycle = inputs.cycle
    self._frame += 1
    if inputs.error:
      return h.reject(inputs.error)
    if (safety is not None and not isinstance(safety, Capture)) or (relay is not None and not isinstance(relay, Capture)):
      return h.reject('invalid independent capture')
    timing = inputs.traffic
    # The historical timing heuristic can only add a hold, never supply relay evidence.
    eligible = timing.window != Window.WAIT and timing.stock_seen and timing.stock_alive
    settling = self.settle_ns is not None and self.cutover_ns is None
    marker = (settling and self._start_frame is not None and self._frame - self._start_frame >= 5 and
              self.settle_ns is not None and t - self.settle_ns >= 50 * h.MS)
    if settling and (not eligible or safety is None or relay is None):
      return h.reject('lost evidence while settling')
    # Never advance on a silent boot, a single lost stock packet, a local echo,
    # or on a timer alone. The validator checks the same tick before counting it.
    quiet = (self.cutover_ns is not None and h.last_stock is not None and not timing.stock_alive and
             not inputs.stock_rx and t - max(self.cutover_ns, h.last_stock) >= h.RADAR_QUIET)
    slot = quiet and self._frame % 2 == 0
    phase = h.observe(Observation(t, inputs.camera_rx, inputs.split_rx, inputs.stock_rx, True,
                                  safety.asserted if safety is not None else False, marker, slot,
                                  relay.asserted if relay is not None else None, relay_timed_out, safety, relay))
    if phase == Phase.FAULT:
      return self.phase
    if settling and phase not in (Phase.READY, Phase.CONFIRMING):
      return h.reject('lost readiness while settling')
    if phase == Phase.READY and eligible and self.settle_ns is None:
      self.settle_ns = t
      self._start_frame = self._frame
    if marker:
      self.cutover_ns = t
    if slot and phase == Phase.REPLACEMENT:
      if self.first_slot_ns is None:
        self.first_slot_ns = t
      self.acc_slots += 1
      if self._frame % 10 == 0:
        self.hud_slots += 1
        self.keepalive_slots += 1
    return self.phase
