"""KIA_EV_SK3 (carrot-wip-tj): timed request cut above 90 degrees (`Sk3Over90Mode`).

Port of rust/crates/card/src/brands/hyundai/sk3_over90.rs on carrot-wip-tj-noo
(f01a3e2c, daa0afc3), kept in its own module so upstream merges stay clean.

Two drives on 2026-12-16/17 (132 CF_Mdps_ToiFlt, 100 Hz CAN): this MDPS faults
0.93-0.96 s after it has been applying our torque (CF_Mdps_ToiActive) with the
wheel past 90 degrees, whatever torque is asked (it also faulted at |torque| <= 9).
While the request is on but the overlay is not active it never faults. After the
fault lateral is off for 0.13 s, the overlay latches 0.13 s after the request
returns and only at near-zero torque, and the torque then climbs 3 a frame, so
past 90 degrees the car gets a 0..250 sawtooth, about a quarter of full torque.

Mode 0 keeps that. The modes cut the request before the fault. The first test
drive (2026-12-17 noon, 28 cuts) showed the MDPS timer runs from the request bit,
not from the overlay: every missed fault came 0.96-0.98 s after the request came
back, 0.59-0.97 s after the overlay latched, and no cut made within 0.96 s of
the request was followed by a fault. So the frames counted are request frames
past 90 degrees, and the cut waits only for the overlay to be active:
- 1: one frame, torque held. On that drive all 4 held cuts dropped the overlay.
  Two overlay drops after such cuts switch to mode 2.
- 2: two frames at zero torque (the generic pattern, at the latch torque). Same
  torque as mode 0 at best, without the fault and the lateral dropout.
"""

# The MDPS timer tolerated dips to 89.5 degrees; counting from 89 only cuts earlier.
ANGLE = 89.
# Request frames past ANGLE before a zero-torque cut (fault seen from 96).
CUT_AT = 86
# Panda (min_valid_request_frames): a request cut with torque needs this many
# valid request frames before it, so a held cut comes at this count instead.
PANDA_VALID_FRAMES = 89
# Frames after a cut in which an overlay drop is blamed on the cut.
WATCH = 15

CUT_NONE, CUT_HELD, CUT_ZERO = "none", "held", "zero"


class Over90:
  def __init__(self):
    self.over = 0
    self.requested = 0
    self.cutting = 0
    self.since_cut = None
    self.last_held = False
    self.held_drops = 0
    # Cuts made and overlay drops seen after held cuts, for the log.
    self.cuts = 0
    self.drops = 0

  def watching(self) -> bool:
    """Shortly after a cut: an overlay that dropped must get zero torque at once."""
    return self.since_cut is not None

  def update(self, mode: int, lat: bool, angle: float, overlay: bool) -> str:
    """`mode` is Sk3Over90Mode; `lat` the lateral request before any cut."""
    if mode not in (1, 2) or not lat:
      self.over = 0
      self.requested = 0
      self.cutting = 0
      self.since_cut = None
      if mode not in (1, 2):
        self.held_drops = 0
      return CUT_NONE

    if self.since_cut is not None:
      if not overlay and self.cutting == 0 and self.last_held:
        self.held_drops += 1
        self.drops += 1
        self.last_held = False
      self.since_cut = self.since_cut + 1 if self.since_cut < WATCH else None

    if self.cutting > 0:
      self.cutting -= 1
      self.over = 0
      self.requested = 0
      return CUT_ZERO

    self.over = self.over + 1 if abs(angle) >= ANGLE else 0
    held = mode == 1 and self.held_drops < 2
    cut_at = PANDA_VALID_FRAMES + 1 if held else CUT_AT
    # Without the overlay the MDPS does not fault; cut as soon as it is active.
    if self.over < cut_at or not overlay or (held and self.requested < PANDA_VALID_FRAMES):
      self.requested += 1
      return CUT_NONE

    self.over = 0
    self.requested = 0
    self.cuts += 1
    self.since_cut = 0
    self.last_held = held
    if held:
      return CUT_HELD
    self.cutting = 1
    return CUT_ZERO
