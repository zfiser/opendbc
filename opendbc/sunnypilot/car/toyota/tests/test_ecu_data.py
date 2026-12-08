"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import pytest

from opendbc.car import structs
from opendbc.car.structs import CarParams
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, ToyotaSafetyFlags
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota import ecu_data as ed
from opendbc.sunnypilot.car.toyota.values import ToyotaSafetyFlagsSP

# replies of the RAV4 2023 hybrid on 24 Nov 2026 (analysis 2026-11-23_diag, probe 1 and 2, tyres from tpms_raw.py)
REPLIES = {
  "221F5C": "621f5c39", "221F05": "621f0539", "221040": "621040cfc039", "2210A5": "6210a538393a",
  "2210A6": "6210a6353636", "2210A8": "6210a8373738", "2210B2": "6210b23c", "2210A7": "6210a739393a3a", "2215EE": "6215ee2e20",
  "2215F7": "6215f78603", "2215F8": "6215f80207", "221F42": "621f423741", "221002": "6210022e08",
  "22106E": "62106e00", "221F9A": "621f9a0e003e00000f", "221814": "62181441b541d74159414741eb419c", "2121": "61215e",
  "2116": "61163535363500", "2130": "6130b0aeafb000",
}
EXPECTED = {  # what the dash / the probe showed that day
  "diag_oil_temp": 17, "diag_coolant": 17, "diag_transaxle_oil": 17, "diag_12v_v": 14.41, "diag_12v_a": 5.87,
  "diag_12v_temp": 11.9, "diag_12v_smooth": 14.14, "diag_hv_temp1": 15.71, "diag_cabin": 17.0,
  "diag_tire_t_fl": 13, "diag_tire_t_rl": 14, "diag_tire_p_fl": 253.4, "diag_tire_p_fr": 250.0,
  "diag_hv_v": 248.0, "diag_hv_a": 1.5,
}


class Clock:
  def __init__(self):
    self.t = 0.0

  def __call__(self):
    return self.t


def reader(focus=False):
  clock = Clock()
  return ed.EcuDataReader(now=clock, focus=lambda: focus), clock


def reply_frames(r: ed.EcuRead, payload: bytes) -> list[bytes]:
  """The ECU's ISO-TP frames for a payload (single frame, or first + consecutive frames), with the sub-address."""
  pre = bytes([r.sub]) if r.sub is not None else b""
  room = 7 - len(pre)
  if len(payload) <= room:
    return [pre + bytes([len(payload)]) + payload]
  frames = [pre + bytes([0x10 | (len(payload) >> 8), len(payload) & 0xFF]) + payload[:room - 1]]
  rest, n = payload[room - 1:], 1
  while rest:
    frames.append(pre + bytes([0x20 | (n & 0xF)]) + rest[:room])
    rest, n = rest[room:], n + 1
  return frames


def run_one_round(rd, clock):
  """Every read once: send, answer like the car did, step the clock."""
  sent = []
  clock.t = ed.START_DELAY
  for _ in ed.READS:
    out = rd.frames_to_send()
    assert len(out) == 1
    sent += out
    r = next(x for x in ed.READS if x.tx == out[0].address and ed.request_frame(x) == out[0].dat)
    frames = reply_frames(r, bytes.fromhex(REPLIES[r.req.hex().upper()]))
    rd.on_can([(0, [(r.rx, frames[0], 0)])])
    fc = rd.frames_to_send()
    if len(frames) > 1:
      assert fc == [ed.CanData(r.tx, ed.flow_control_frame(r), 0)]
      sent += fc
      rd.on_can([(0, [(r.rx, f, 0) for f in frames[1:]])])
    else:
      assert fc == []
    clock.t += ed.SPACING
  return sent


class TestEcuData:
  def test_decodes_the_recorded_replies(self):
    rd, clock = reader()
    run_one_round(rd, clock)
    for key, want in EXPECTED.items():
      assert rd.values[key][0] == pytest.approx(want, abs=0.06), key

  def test_empty_tyre_slots_are_no_values(self):
    # 24 Nov, parked: front left / right temperature slots were 0 (decoded as -40 C before), a pressure reply can be all 0
    temps = next(r for r in ed.READS if r.req.hex() == "2116")
    pressures = next(r for r in ed.READS if r.req.hex() == "2130")
    assert ed.decode(temps, bytes.fromhex("61160000353500")) == {"diag_tire_t_rl": 13.0, "diag_tire_t_rr": 13.0}
    assert ed.decode(pressures, bytes.fromhex("61300000000000")) == {}
    oil = ed.READS[0]
    assert ed.decode(oil, bytes.fromhex("621f5c00")) == {"diag_oil_temp": -40.0}  # elsewhere 0 is a real reading

  def test_spacing_and_start_delay(self):
    rd, clock = reader()
    assert rd.frames_to_send() == []
    clock.t = ed.START_DELAY - 0.01
    assert rd.frames_to_send() == []
    clock.t = ed.START_DELAY
    assert len(rd.frames_to_send()) == 1
    clock.t += ed.TIMEOUT + 0.1  # no answer: given up, but the next one only after SPACING
    assert rd.frames_to_send() == []
    clock.t = ed.START_DELAY + ed.SPACING
    assert len(rd.frames_to_send()) == 1
    assert ed.SPACING * len(ed.READS) <= 65  # about once a minute

  def test_every_sent_frame_passes_the_panda(self):
    from opendbc.safety.tests.libsafety import libsafety_py
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(ToyotaSafetyFlagsSP.ECU_DATA)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, 73 | ToyotaSafetyFlags.STOCK_LONGITUDINAL | ToyotaSafetyFlags.LTA)
    safety.init_tests()
    rd, clock = reader()
    sent = run_one_round(rd, clock)
    assert len(sent) > len(ed.READS)  # requests plus flow control
    for msg in sent:
      assert safety.safety_tx_hook(libsafety_py.make_CANPacket(msg.address, msg.src, msg.dat)), f"{msg.address:#x} {msg.dat.hex()}"
    safety.set_current_safety_param_sp(0)

  def test_page_open_reads_the_tile_values_once_a_second(self):
    rd, clock = reader(focus=True)
    assert len(ed.FAST_READS) == 3 and {s.key for r in ed.FAST_READS for s in r.sigs} == {"diag_12v_a", "diag_transaxle_oil",
                                                                                          "diag_hv_v", "diag_hv_a"}
    clock.t = ed.START_DELAY - 0.01
    assert rd.frames_to_send() == []  # the start delay holds for the fast reads too
    sent = []
    t = ed.START_DELAY
    while t < ed.START_DELAY + 10.0:  # 10 s, no replies: every request times out (or is answered) within TIMEOUT
      clock.t = t
      for msg in rd.frames_to_send():
        sent.append(msg.dat)
        rd._pending = None  # answered at once
      t += 0.01
    fast = [ed.request_frame(r) for r in ed.FAST_READS]
    for r, frame in zip(ed.FAST_READS, fast, strict=True):
      lo, hi = (19, 22) if r.req == bytes.fromhex("221F9A") else (9, 12)  # HV twice a second, the others once (plus the round)
      assert lo <= sent.count(frame) <= hi, (r.req.hex(), sent.count(frame))
    others = [d for d in sent if d not in fast]
    assert 3 <= len(others) <= 4  # the round goes on at one every SPACING seconds

  def test_page_open_with_real_reply_times_the_round_still_goes_on(self):
    rd, clock = reader(focus=True)
    sent, t, busy_until = [], ed.START_DELAY, 0.0
    while t < ed.START_DELAY + 30.0:
      clock.t = t
      if rd._pending is not None and t >= busy_until:
        rd._pending = None  # the reply arrived
      for msg in rd.frames_to_send():
        sent.append(msg.dat)
        busy_until = t + 0.27  # the HV reply took 0.27 s on 8 Dec (two frames), the others less
      t += 0.01
    fast = {ed.request_frame(r) for r in ed.FAST_READS}
    others = [d for d in sent if d not in fast]
    assert len(others) >= 8  # 30 s: the once-a-minute round keeps going (one every SPACING s at best: 10)

  def test_page_closed_no_fast_reads_and_the_file_is_looked_at_once_a_second(self):
    looks = []
    clock = Clock()
    rd = ed.EcuDataReader(now=clock, focus=lambda: looks.append(clock.t) or False)
    sent = []
    t = ed.START_DELAY
    while t < ed.START_DELAY + 10.0:
      clock.t = t
      sent += rd.frames_to_send()
      rd._pending = None
      t += 0.01
    assert len(sent) == 4 and 9 <= len(looks) <= 11

  def test_page_open_file(self, tmp_path):
    path = tmp_path / "focus"
    assert not ed.page_open(str(path))
    path.touch()
    assert ed.page_open(str(path))
    old = ed.time.time() - ed.FOCUS_FRESH - 1
    ed.os.utime(path, (old, old))
    assert not ed.page_open(str(path))

  def test_stale_values_become_invalid(self):
    rd, clock = reader()
    run_one_round(rd, clock)
    assert all(i.valid for i in rd.items())
    clock.t += ed.STALE + 1
    assert not any(i.valid for i in rd.items())

  def test_negative_reply_and_garbage_are_harmless(self):
    rd, clock = reader()
    clock.t = ed.START_DELAY
    r = ed.READS[0]
    rd.frames_to_send()
    rd.on_can([(0, [(r.rx, bytes.fromhex("037f2231"), 0)])])  # request out of range
    rd.on_can([(0, [(r.rx, b"\xff" * 8, 0), (r.rx, b"", 0), (0x123, b"\x00", 0)])])
    rd.on_can("not a can list")
    assert rd.values == {}
    assert rd.frames_to_send() == []

  def test_tyre_reads_log_what_came_back(self):
    import logging
    from opendbc.car.carlog import carlog
    lines = []

    class Grab(logging.Handler):
      def emit(self, record):
        lines.append(record.getMessage())
    grab = Grab(level=logging.INFO)
    carlog.addHandler(grab)
    try:
      rd, clock = reader()
      tyres = [i for i, r in enumerate(ed.READS) if r.sub is not None]
      temps, pressures = ed.READS[tyres[0]], ed.READS[tyres[1]]

      def ask(r):
        rd._pending = None
        rd._next = 0.0
        clock.t += 1.0
        out = rd.frames_to_send()
        assert out and out[0].dat == ed.request_frame(r)

      def read_index(r):
        rd._index = ed.READS.index(r)
      clock.t = ed.START_DELAY
      read_index(temps)
      ask(temps)
      clock.t += ed.TIMEOUT + 0.1
      rd.frames_to_send()  # nothing came back
      read_index(pressures)
      ask(pressures)
      first = reply_frames(pressures, bytes.fromhex("6130adabababac"))[0]
      rd.on_can([(0, [(pressures.rx, first, 0)])])
      rd.frames_to_send()  # our flow control
      clock.t += ed.TIMEOUT + 0.1
      rd.frames_to_send()  # the consecutive frame never came
      read_index(temps)
      ask(temps)
      for f in reply_frames(temps, bytes.fromhex("61163030" + "2f2f")):
        rd.on_can([(0, [(temps.rx, f, 0)])])
        rd.frames_to_send()
      read_index(pressures)
      ask(pressures)
      for f in reply_frames(pressures, bytes.fromhex("613000000000" + "00")):
        rd.on_can([(0, [(pressures.rx, f, 0)])])
        rd.frames_to_send()
    finally:
      carlog.removeHandler(grab)
    tyre = [x for x in lines if x.startswith("ecu data tyre read")]
    assert [x.split(": ")[1].split(" after")[0] for x in tyre] == ["no reply", "first frame only", "ok", "zero data"]
    assert tyre[0].startswith("ecu data tyre read 2116") and tyre[1].startswith("ecu data tyre read 2130")

  def test_reply_from_the_wrong_tyre_sub_address_ignored(self):
    rd, clock = reader()
    tyres = next(i for i, r in enumerate(ed.READS) if r.sub is not None)
    clock.t = ed.START_DELAY
    for _ in range(tyres + 1):
      rd._pending = None
      rd._next = 0.0
      out = rd.frames_to_send()
    r = ed.READS[tyres]
    assert out[0].address == 0x750
    rd.on_can([(0, [(0x758, bytes([0x0F, 0x10, 0x07, 0x61, 0x16, 0x35, 0x35, 0x36]), 0)])])  # the radar's sub-address
    assert rd.frames_to_send() == [] and rd._pending is r


class TestEcuDataSetup:
  def _setup(self, car, enabled, stock_long=True):
    CP = CarInterface.get_non_essential_params(car)
    CP.openpilotLongitudinalControl = not stock_long
    CP_SP = structs.CarParamsSP()
    setup_interfaces(CarInterface, CP, CP_SP, [{"ToyotaEcuData": "1" if enabled else "0"}])
    return CP, CP_SP

  def test_flag_only_when_enabled_on_the_rav4_2023_with_stock_longitudinal(self):
    assert self._setup(CAR.TOYOTA_RAV4_TSS2_2023, True)[1].safetyParam & ToyotaSafetyFlagsSP.ECU_DATA
    assert not self._setup(CAR.TOYOTA_RAV4_TSS2_2023, False)[1].safetyParam & ToyotaSafetyFlagsSP.ECU_DATA
    assert not self._setup(CAR.TOYOTA_RAV4_TSS2_2023, True, stock_long=False)[1].safetyParam & ToyotaSafetyFlagsSP.ECU_DATA
    assert not self._setup(CAR.TOYOTA_RAV4_TSS2, True)[1].safetyParam & ToyotaSafetyFlagsSP.ECU_DATA

  def test_reader_only_with_the_flag(self):
    CP = CarInterface.get_non_essential_params(CAR.TOYOTA_RAV4_TSS2_2023)
    assert CarInterface(CP, structs.CarParamsSP()).CS.ecu_data is None
    CP_SP = structs.CarParamsSP()
    CP_SP.safetyParam = ToyotaSafetyFlagsSP.ECU_DATA
    CI = CarInterface(CP, CP_SP)
    assert CI.CS.ecu_data is not None
    cs, sp = CI.update([(0, [])])  # a car state update with the reader works
    assert cs is not None


def test_hv_current_signed():
  r = next(x for x in ed.READS if x.req == bytes.fromhex("221F9A"))
  got = ed.decode(r, bytes.fromhex("621f9a0e003e00ff9c"))  # 0xFF9C = -100 -> -10.0 A
  assert got["diag_hv_v"] == pytest.approx(248.0) and got["diag_hv_a"] == pytest.approx(-10.0)
  assert ed.decode(r, bytes.fromhex("621f9a0e003e807fff"))["diag_hv_a"] == pytest.approx(3276.7)  # largest positive
