from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carcontroller
from opendbc.car.hyundai.sk3_over90 import Over90, CUT_NONE, CUT_HELD, CUT_ZERO
from opendbc.car.hyundai.values import CAR

LKAS11_STOCK = bytes.fromhex("0400002406014011")


def run(state, mode, frames, angle, overlay):
  return [state.update(mode, True, angle, overlay) for _ in range(frames)]


def test_off_and_below_the_angle_never_cut():
  state = Over90()
  assert all(cut == CUT_NONE for cut in run(state, 0, 500, 200., True))
  assert all(cut == CUT_NONE for cut in run(state, 1, 500, 88.9, True))
  # request on but the MDPS not applying it: it does not fault
  assert all(cut == CUT_NONE for cut in run(state, 1, 500, 200., False))
  assert state.cuts == 0


def test_held_cut_is_one_frame_every_ninety_before_the_fault():
  state = Over90()
  cuts = run(state, 1, 400, -150., True)
  at = [index for index, cut in enumerate(cuts) if cut != CUT_NONE]
  assert at == [89, 179, 269, 359]
  assert all(cuts[index] == CUT_HELD for index in at)
  # panda: at least 89 valid request frames between cuts with torque
  assert all(b - a - 1 >= 89 for a, b in zip(at, at[1:], strict=False))
  assert state.drops == 0


def test_zero_cut_is_two_frames():
  state = Over90()
  cuts = run(state, 2, 200, 120., True)
  assert cuts[85] == CUT_ZERO and cuts[86] == CUT_ZERO and cuts[87] == CUT_NONE
  # the next one 86 request frames after the request came back
  assert cuts[171] == CUT_NONE and cuts[172] == CUT_ZERO
  assert cuts.count(CUT_ZERO) == 4
  assert CUT_HELD not in cuts


def test_the_count_runs_from_the_request_not_from_the_late_overlay():
  state = Over90()
  # the overlay latches 40 frames after the request: still cut at 86
  assert CUT_ZERO not in run(state, 2, 40, 120., False)
  cuts = run(state, 2, 50, 120., True)
  assert cuts[44] == CUT_NONE and cuts[45] == CUT_ZERO
  # the overlay latches after the count is over: cut at once
  state = Over90()
  run(state, 2, 120, 120., False)
  assert state.update(2, True, 120., True) == CUT_ZERO


def test_two_overlay_drops_after_held_cuts_switch_to_zero_cuts():
  state = Over90()
  # the 20 frames without the overlay below count: the request was on
  for at in (89, 69):
    cuts = run(state, 1, at + 1, 120., True)
    assert next(i for i, cut in enumerate(cuts) if cut != CUT_NONE) == at
    assert cuts[at] == CUT_HELD
    assert state.watching()
    # the overlay drops right after the cut and latches again later
    run(state, 1, 20, 120., False)
    assert not state.watching()
  assert state.drops == 2
  cuts = run(state, 1, 91, 120., True)
  assert cuts[65] == CUT_ZERO and cuts[66] == CUT_ZERO
  # turning the setting off and on again allows held cuts again
  state.update(0, True, 120., True)
  assert run(state, 1, 90, 120., True)[89] == CUT_HELD


def test_a_held_cut_needs_the_valid_request_frames_panda_asks_for():
  state = Over90()
  assert run(state, 1, 90, 120., True)[89] == CUT_HELD
  # lateral off resets everything
  assert state.update(1, False, 120., True) == CUT_NONE
  assert run(state, 1, 89, 120., True)[88] == CUT_NONE


def test_overlay_surviving_the_cut_is_not_a_drop():
  state = Over90()
  run(state, 1, 300, 120., True)
  assert state.cuts == 3
  assert state.drops == 0


def test_lateral_off_resets():
  state = Over90()
  run(state, 2, 80, 120., True)
  assert state.update(2, False, 120., True) == CUT_NONE
  assert all(cut == CUT_NONE for cut in run(state, 2, 85, 120., True))


def _controller(monkeypatch, mode, candidate=CAR.KIA_EV_SK3, long_control=True):
  params = SimpleNamespace(get_int=lambda key: mode if key == "Sk3Over90Mode" else (89 if key == "MaxAngleFrames" else 0),
                           get_bool=lambda key: False, get_float=lambda key: 0.0)
  monkeypatch.setattr(carcontroller, "Params", lambda: params)
  cp = structs.CarParams(carFingerprint=candidate, wheelbase=2.6, steerRatio=13.75,
                         openpilotLongitudinalControl=long_control)
  controller = carcontroller.CarController({Bus.pt: "hyundai_kia_generic"}, cp)
  controller.lkas11_active = True
  parser = CANParser("hyundai_kia_generic", [("LKAS11", 100)], 0)
  parser.update([1_000_000_000, [(0x340, LKAS11_STOCK, 0)]])
  state = SimpleNamespace(out=structs.CarState(vEgo=5.0, vEgoRaw=5.0, steeringAngleDeg=120.0), modelV2=None,
                          is_metric=True, lkas11=dict(parser.vl["LKAS11"]), clu11=None, mdps12=None,
                          paddle_button_prev=0, softHoldActive=0, steer_state=1,
                          scc11=None, scc12=None, scc13=None, scc14=None, fca11=None)
  control = structs.CarControl(enabled=True, latActive=True)
  control.actuators.torque = 0.3
  return controller, state, control.as_reader()


def _lkas(controller, state, control, frames):
  out = []
  for frame in range(frames):
    controller.frame = frame
    _, messages = controller.update(control, state, frame * 10_000_000)
    raw = int.from_bytes(next(msg for msg in messages if msg[0] == 0x340)[1], "little")
    torque = ((raw >> 16) & 0x7FF) - 1024
    out.append(((raw >> 27) & 1, (raw >> 28) & 1, torque))  # request, ToiFlt, torque
  return out


def test_controller_mode2_cuts_at_zero_torque(monkeypatch):
  controller, state, control = _controller(monkeypatch, 2)
  out = _lkas(controller, state, control, 200)
  cuts = [index for index, (req, _, _) in enumerate(out) if not req]
  assert cuts == [85, 86, 172, 173]
  assert all(out[index][1] == 1 and out[index][2] == 0 for index in cuts)
  assert out[84][2] != 0


def test_controller_mode0_keeps_request_steady(monkeypatch):
  controller, state, control = _controller(monkeypatch, 0)
  out = _lkas(controller, state, control, 300)
  assert all(req == 1 for req, _, _ in out)


def test_controller_only_sk3_long(monkeypatch):
  # stock-SCC SK3 keeps the generic 85-degree cut, not the over-90 one
  controller, state, control = _controller(monkeypatch, 2, long_control=False)
  out = _lkas(controller, state, control, 200)
  cuts = [index for index, (req, _, _) in enumerate(out) if not req]
  assert 85 not in cuts


def test_controller_mode1_holds_torque_on_the_cut(monkeypatch):
  controller, state, control = _controller(monkeypatch, 1)
  out = _lkas(controller, state, control, 100)
  cuts = [index for index, (req, _, _) in enumerate(out) if not req]
  assert cuts == [89]
  assert out[89][1] == 1 and out[89][2] == out[88][2] != 0
