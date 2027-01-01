#!/usr/bin/env python3
"""
Volvo CMA/SPA with the FlexRay box on bus 1 (safetyParam 16, VOLVO_FLAG_FLEXRAY_BOX).
Modes: opendbc/safety/modes/volvo_cma.h with the car-agnostic opendbc/safety/modes/flexray_box.h.

Bus 1 carries no front_1 frames. Cruise and the gas pedal come from forwarded FlexRay frames 14 and
28 while both and the FlexRay box's heartbeat are fresh; the comma may send the host heartbeat, a limited set of FlexRay box commands, the
ASDM and ASDM_2 accel request (bounded, only with controls allowed and no gas) and the RADAR_INFO_2 lead claim (only
"a lead is there", only with controls allowed).
Companion to: opendbc/car/flexray_box.py, opendbc/car/volvo/carstate.py.
"""
import unittest

from opendbc.car import flexray_box as fb
from opendbc.car.structs import CarParams
from opendbc.car.volvo.interface import SAFETY_VOLVO
from opendbc.car.volvo.tests.test_cma import checksummed_lca_2, sources
from opendbc.car.volvo.values import VolvoSafetyFlags
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

FLEXRAY_BOX_BUS = 1
ASDM = 0x0A
ASDM_2 = 0x29
RADAR_INFO_2 = 0x20
RADAR_INFO_2_N4 = 2000  # payload_id of frame 32's N=4 index 1 phase channel, not the frame itself
HEARTBEAT_MAX_AGE_US = 2500000  # FLEXRAY_BOX_HEARTBEAT_MAX_AGE_US
FRAME_MAX_AGE_US = 250000       # VOLVO_FLEXRAY_BOX_FRAME_MAX_AGE_US
ACCEL_MIN, ACCEL_MAX = -448, 256  # VOLVO_ASDM_ACCEL_MIN/MAX
# exactly what FlexRayBoxSession sends; GET_STATUS and CHANNEL_UNCONFIGURE stay offroad tools
ALLOWED_CMDS = (fb.CMD_INJECTOR_ENABLE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_SUBSCRIBE, fb.CMD_GET_INVENTORY, fb.CMD_SET_DATA_RATE)


def asdm(raw, base=bytes(32)):
  d = bytearray(base)
  value = raw & 0x3FF
  d[8] = value >> 2
  d[9] = (d[9] & 0x3F) | ((value & 0x3) << 6)
  return bytes(d)


def asdm_2(raw, raw_2, base=bytes(32)):
  """ACCEL_DECEL_REQUEST in the first 10 bits, ACCEL_DECEL_REQUEST_2 in the next 10"""
  d = bytearray(base)
  d[:3] = (((raw & 0x3FF) << 14) | ((raw_2 & 0x3FF) << 4) | (d[2] & 0x0F)).to_bytes(3, 'big')
  return bytes(d)


def radar_info_2(has_lead, distance, disallow_cruise, base=bytes(32)):
  """HAS_LEAD byte 9 bit 5, DISTANCE (signed 10 bit) byte 12 low 2 bits + byte 13, DISALLOW_CRUISE byte 16 bit 3"""
  d = bytearray(base)
  d[9] = (d[9] & ~0x20) | ((has_lead & 1) << 5)
  d[12] = (d[12] & ~0x03) | ((distance >> 8) & 0x03)
  d[13] = distance & 0xFF
  d[16] = (d[16] & ~0x08) | ((disallow_cruise & 1) << 3)
  return bytes(d)


def radar_info_2_n4(cancel_cruise, cancel_cruise_inv, base=bytes(32)):
  """N4_I1_CANCEL_CRUISE byte 22 bit 7, N4_I1_CANCEL_CRUISE_INV byte 22 bit 6"""
  d = bytearray(base)
  d[22] = (d[22] & ~0xC0) | ((cancel_cruise & 1) << 7) | ((cancel_cruise_inv & 1) << 6)
  return bytes(d)


class TestVolvoCMAFlexRayBox(unittest.TestCase):
  PARAM = VolvoSafetyFlags.FLEXRAY_BOX.value

  def setUp(self):
    self.flexray = CANPackerSafety('volvo_flexray_generated')
    self.mid = CANPackerSafety('volvo_mid_1')
    self.safety = libsafety_py.libsafety
    self.safety.set_alternative_experience(0)
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, self.PARAM), 0)
    self.safety.init_tests()
    self.now = 0
    self.counter = 0

  def _rx(self, address, data, bus=FLEXRAY_BOX_BUS):
    self.safety.set_timer(self.now)
    return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))

  def _tx(self, address, data, bus=FLEXRAY_BOX_BUS):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, data))

  def _heartbeat(self, data=None):
    self._rx(fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter) if data is None else data)
    self.counter += 1

  def _cruise(self, enabled, source=fb.SRC_ECU, frame_id=14, cycle=0, tag=fb.FWD_TAG_SINGLE, length=32):
    self._rx(*self._cruise_msg(enabled, source, frame_id, cycle, tag, length))

  def _cruise_msg(self, enabled=True, source=fb.SRC_ECU, frame_id=14, cycle=0, tag=fb.FWD_TAG_SINGLE, length=32):
    data = self.flexray.make_can_msg('VCU_STATUS_0E', FLEXRAY_BOX_BUS, {'CRUISE_ENABLED': int(enabled)})[1]
    return fb.forward_id(source, frame_id, cycle, tag), data[:length]

  def _gas(self, percent=0., source=fb.SRC_ECU, frame_id=28, cycle=0, tag=fb.FWD_TAG_SINGLE, length=32, bus=FLEXRAY_BOX_BUS):
    data = self.flexray.make_can_msg('VCU_STATUS_1C', FLEXRAY_BOX_BUS, {'ACCEL_PEDAL': percent})[1]
    self._rx(fb.forward_id(source, frame_id, cycle, tag), data[:length], bus)

  def _speed(self, speed=12):
    # fill the vehicle_speed sample window so both its min and max settle on this value
    for _ in range(6):
      self._rx(0x60, self.mid.make_can_msg('SPEED', 0, {'SPEED': speed})[1], bus=0)

  def _engage(self):
    self._heartbeat()
    self._gas()
    self._cruise(False)
    self._gas()
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def _cmd(self, cmd, major=fb.PROTO_MAJOR):
    data = bytearray(fb.build_cmd(cmd, 1, b'\x01'))
    data[0] = (major << 4) | fb.PROTO_MINOR
    return self._tx(fb.CANID_CMD, bytes(data))

  # ---- mode selection ----

  def test_unknown_param_falls_back_to_no_output(self):
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, self.PARAM + 1), -1)
    self.assertEqual(self.safety.get_current_safety_mode(), CarParams.SafetyModel.noOutput)

  def test_only_flexray_box_mode_routes_bus_1_to_the_obd_pins(self):
    # FlexRay box rev1's link is on the harness's OBD CAN pins; the panda switches bus 1 there for this mode only
    self.assertTrue(self.safety.get_obd_can_routing())
    for param in (0, VolvoSafetyFlags.C1.value, VolvoSafetyFlags.EUCD.value):
      self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, param), 0)
      self.assertFalse(self.safety.get_obd_can_routing())
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, self.PARAM), 0)
    self.assertTrue(self.safety.get_obd_can_routing())

  def test_rx_checks_need_no_front_1(self):
    # Every SPA RX check except ECM_1/BUS1_CRUISE_CONTROL, which never arrive on a FlexRay box car
    for frame in range(150):
      self.now = frame * 10000
      for address, data, bus in sources('POLESTAR_2', frame=frame):
        if bus != FLEXRAY_BOX_BUS:
          self._rx(address, data, bus)
      if frame % 100 == 0:
        self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid())
    self.assertFalse(self.safety.safety_test_toyota_rx_summary_invalid())  # safety_rx_checks_invalid, any mode

  def test_front_1_frames_ignored(self):
    pt = CANPackerSafety('volvo_front_1_spa')
    self._heartbeat()
    self._rx(*pt.make_can_msg('BUS1_CRUISE_CONTROL', FLEXRAY_BOX_BUS, {'CRUISE_CONTROL_SPA_ENABLED': 0})[:2])
    self._rx(*pt.make_can_msg('BUS1_CRUISE_CONTROL', FLEXRAY_BOX_BUS, {'CRUISE_CONTROL_SPA_ENABLED': 1})[:2])
    self.assertFalse(self.safety.get_controls_allowed())

  # ---- heartbeat ----

  def test_cruise_needs_heartbeat(self):
    self._gas()
    self._cruise(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_invalid_heartbeats(self):
    good = fb.build_heartbeat()
    bad_crc = bytearray(good)
    bad_crc[7] ^= 0x01
    wrong_major = fb.build_heartbeat(proto_major=2)
    for data in (bytes(bad_crc), wrong_major, good[:7] + b'\x00' * 5, good[:6]):
      self.setUp()
      self._heartbeat(data)
      self._gas()
      self._cruise(True)
      self.assertFalse(self.safety.get_controls_allowed(), data.hex())

  def test_heartbeat_on_other_bus_ignored(self):
    self._rx(fb.CANID_HEARTBEAT, fb.build_heartbeat(), bus=0)
    self._gas()
    self._cruise(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_heartbeat_expiry(self):
    self._heartbeat()
    self.now = HEARTBEAT_MAX_AGE_US
    self._gas()
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.setUp()
    self._heartbeat()
    self.now = HEARTBEAT_MAX_AGE_US + 1
    self._gas()
    self._cruise(True)
    self.assertFalse(self.safety.get_controls_allowed())

  # ---- cruise from FlexRay ----

  def test_cruise_edges(self):
    self._engage()
    self._gas()
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self._gas()
    self._cruise(False)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_every_cycle_and_genuine_source(self):
    for source in (fb.SRC_VEHICLE, fb.SRC_ECU, fb.SRC_BYPASS):
      for cycle in (0, 5, 63):
        self.setUp()
        self._heartbeat()
        self._gas()
        self._cruise(True, source=source, cycle=cycle)
        self.assertTrue(self.safety.get_controls_allowed(), (source, cycle))

  def test_cruise_ignores_other_frames(self):
    for kwargs in ({'source': fb.SRC_INJECTED}, {'frame_id': 15}, {'frame_id': 14 + 2048 // 2}, {'tag': fb.FWD_TAG_SEGMENTED},
                   {'length': 24}, {'length': 8}):
      self.setUp()
      self._heartbeat()
      self._gas()
      self._cruise(True, **kwargs)
      self.assertFalse(self.safety.get_controls_allowed(), kwargs)

  def test_stale_cruise_frame_disengages_on_speed(self):
    self._engage()
    self.now = FRAME_MAX_AGE_US
    self._heartbeat()
    self._speed()
    self.assertTrue(self.safety.get_controls_allowed())
    self.now = FRAME_MAX_AGE_US + 1
    self._speed()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stale_gas_frame_disengages_on_speed(self):
    self._engage()
    for t in range(0, FRAME_MAX_AGE_US + 1, 50000):
      self.now = t
      self._heartbeat()
      self._rx(*self._cruise_msg())
      self._speed()
    self.assertTrue(self.safety.get_controls_allowed())
    self.now = FRAME_MAX_AGE_US + 1
    self._speed()
    self.assertFalse(self.safety.get_controls_allowed())
    # Cruise frames alone don't bring controls back
    self._rx(*self._cruise_msg())
    self.assertFalse(self.safety.get_controls_allowed())
    self._gas()
    self._rx(*self._cruise_msg())
    self.assertTrue(self.safety.get_controls_allowed())

  def test_stale_heartbeat_disengages_on_speed(self):
    self._engage()
    for t in range(0, HEARTBEAT_MAX_AGE_US + 1, 100000):
      self.now = t
      self._gas()
      self._cruise(True)
      self._speed()
    self.assertTrue(self.safety.get_controls_allowed())
    self.now = HEARTBEAT_MAX_AGE_US + 10000
    self._gas()
    self._cruise(True)
    self._speed()
    self.assertFalse(self.safety.get_controls_allowed())
    # Back with cruise still on: a new rising edge, as the host sees it
    self._heartbeat()
    self._gas()
    self._cruise(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_speed_without_flexray_box_mode_leaves_controls(self):
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, 0), 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self._speed()
    self.assertTrue(self.safety.get_controls_allowed())

  # ---- gas pedal from FlexRay ----

  def test_cruise_needs_gas_frame(self):
    self._heartbeat()
    self._rx(*self._cruise_msg())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_gas_threshold(self):
    # ACCEL_PEDAL is 1/256 percent per count: exactly 1% is not pressed, as in carstate.py
    self._engage()
    for percent, pressed in ((0.5, False), (1.0, False), (1 + 1 / 256, True), (100., True), (0., False)):
      self._gas(percent)
      self.assertEqual(self.safety.get_gas_pressed_prev(), pressed, percent)
      self.assertTrue(self.safety.get_controls_allowed())  # gas overrides, it doesn't disengage

  def test_gas_ignores_other_frames(self):
    for kwargs in ({'source': fb.SRC_INJECTED}, {'frame_id': 27}, {'tag': fb.FWD_TAG_SEGMENTED}, {'length': 24}, {'bus': 0}):
      self.setUp()
      self._gas(50., **kwargs)
      self.assertFalse(self.safety.get_gas_pressed_prev(), kwargs)
      self._heartbeat()
      self._rx(*self._cruise_msg())
      self.assertFalse(self.safety.get_controls_allowed(), kwargs)

  def test_long_blocked_while_gas_pressed(self):
    self._engage()
    self.assertTrue(self._tx(ASDM, asdm(-100)))
    self._gas(20.)
    for raw in (-100, 0, 100):
      self.assertFalse(self._tx(ASDM, asdm(raw)))
    for address, data in ((ASDM_2, asdm_2(-100, -100)), (RADAR_INFO_2, radar_info_2(1, 50, 0)), (RADAR_INFO_2_N4, radar_info_2_n4(0, 1))):
      self.assertFalse(self._tx(address, data))
    self._gas()
    self.assertTrue(self._tx(ASDM_2, asdm_2(-100, -100)))
    self.assertTrue(self._tx(ASDM, asdm(-100)))

  # ---- TX ----

  def test_host_heartbeat_allowed(self):
    self.assertTrue(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(12)))
    self.assertFalse(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(12), bus=0))
    self.assertFalse(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(8)))

  def test_cmd_opcodes(self):
    for cmd in range(0x100):
      self.assertEqual(self._cmd(cmd), cmd in ALLOWED_CMDS, hex(cmd))
    self.assertFalse(self._cmd(fb.CMD_SUBSCRIBE, major=2))
    self.assertFalse(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SUBSCRIBE, 0)[:48]))

  def test_set_data_rate_codes(self):
    for code in range(0x100):
      self.assertEqual(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SET_DATA_RATE, 1, bytes([code]))), code <= 1, code)
    self.assertFalse(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SET_DATA_RATE, 1)))  # no argument

  def test_asdm_needs_controls_and_fresh_flexray_box(self):
    self.assertFalse(self._tx(ASDM, asdm(0)))
    self._engage()
    self.assertTrue(self._tx(ASDM, asdm(0)))
    self.assertFalse(self._tx(ASDM, asdm(0), bus=0))
    self.now = FRAME_MAX_AGE_US + 1
    self.safety.set_timer(self.now)
    self.assertFalse(self._tx(ASDM, asdm(0)))

  def test_asdm_accel_bounds(self):
    self._engage()
    base = bytes(range(32))  # bits around the request must not matter
    for raw in range(-512, 512):
      self.assertEqual(self._tx(ASDM, asdm(raw, base)), ACCEL_MIN <= raw <= ACCEL_MAX, raw)

  def test_asdm_2_needs_controls_and_fresh_flexray_box(self):
    self.assertFalse(self._tx(ASDM_2, asdm_2(0, 0)))
    self._engage()
    self.assertTrue(self._tx(ASDM_2, asdm_2(0, 0)))
    self.assertFalse(self._tx(ASDM_2, asdm_2(0, 0), bus=0))
    self.now = FRAME_MAX_AGE_US + 1
    self.safety.set_timer(self.now)
    self.assertFalse(self._tx(ASDM_2, asdm_2(0, 0)))

  def test_asdm_2_accel_bounds(self):
    self._engage()
    base = bytes(range(32))
    for raw in range(-512, 512):
      self.assertEqual(self._tx(ASDM_2, asdm_2(raw, raw, base)), ACCEL_MIN <= raw <= ACCEL_MAX, raw)

  def test_asdm_2_copies_must_match(self):
    self._engage()
    for bit in range(10):
      self.assertFalse(self._tx(ASDM_2, asdm_2(-100, -100 ^ (1 << bit))), bit)

  def test_radar_info_2_needs_controls_and_fresh_flexray_box(self):
    self.assertFalse(self._tx(RADAR_INFO_2, radar_info_2(1, 50, 0)))
    self._engage()
    self.assertTrue(self._tx(RADAR_INFO_2, radar_info_2(1, 50, 0)))
    self.assertFalse(self._tx(RADAR_INFO_2, radar_info_2(1, 50, 0), bus=0))
    self.now = FRAME_MAX_AGE_US + 1
    self.safety.set_timer(self.now)
    self.assertFalse(self._tx(RADAR_INFO_2, radar_info_2(1, 50, 0)))

  def test_radar_info_2_may_only_claim_a_lead_cruise_can_follow(self):
    """Lead present, cruise allowed, a real (non-negative) distance; anything else is refused. Bits around the
    three signals must not matter."""
    self._engage()
    base = bytes(range(32))
    for has_lead in (0, 1):
      for disallow in (0, 1):
        for distance in (-512, -4, -1, 0, 1, 50, 511):
          want = has_lead == 1 and disallow == 0 and distance >= 0
          self.assertEqual(self._tx(RADAR_INFO_2, radar_info_2(has_lead, distance & 0x3FF, disallow, base)), want,
                           (has_lead, disallow, distance))

  def test_radar_info_2_n4_needs_controls_and_fresh_flexray_box(self):
    self.assertFalse(self._tx(RADAR_INFO_2_N4, radar_info_2_n4(0, 1)))
    self._engage()
    self.assertTrue(self._tx(RADAR_INFO_2_N4, radar_info_2_n4(0, 1)))
    self.assertFalse(self._tx(RADAR_INFO_2_N4, radar_info_2_n4(0, 1), bus=0))
    self.now = FRAME_MAX_AGE_US + 1
    self.safety.set_timer(self.now)
    self.assertFalse(self._tx(RADAR_INFO_2_N4, radar_info_2_n4(0, 1)))

  def test_radar_info_2_n4_may_only_clear_the_cancel_bit(self):
    """openpilot may clear N4_I1_CANCEL_CRUISE (with N4_I1_CANCEL_CRUISE_INV set to match), never set it. Bits
    around the two signals must not matter."""
    self._engage()
    base = bytes(range(32))
    for cancel_cruise in (0, 1):
      for cancel_cruise_inv in (0, 1):
        want = cancel_cruise == 0 and cancel_cruise_inv == 1
        self.assertEqual(self._tx(RADAR_INFO_2_N4, radar_info_2_n4(cancel_cruise, cancel_cruise_inv, base)), want,
                         (cancel_cruise, cancel_cruise_inv))

  def test_flexray_box_tx_not_allowed_without_flexray_box_mode(self):
    self.assertEqual(self.safety.set_safety_hooks(SAFETY_VOLVO, 0), 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(fb.CANID_HOST_HEARTBEAT, bytes(12)))
    self.assertFalse(self._tx(fb.CANID_CMD, fb.build_cmd(fb.CMD_SUBSCRIBE, 0)))
    self.assertFalse(self._tx(ASDM, asdm(0)))
    self.assertFalse(self._tx(ASDM_2, asdm_2(0, 0)))
    self.assertFalse(self._tx(RADAR_INFO_2, radar_info_2(1, 50, 0)))
    self.assertFalse(self._tx(RADAR_INFO_2_N4, radar_info_2_n4(0, 1)))

  def test_lateral_replacements_still_allowed(self):
    # The FlexRay box mode keeps the SPA lateral TX list; LCA_2 is one of the replaced frames.
    self._engage()
    address, data, _ = checksummed_lca_2()
    self.assertTrue(self._tx(address, data, bus=2))


if __name__ == "__main__":
  unittest.main()
