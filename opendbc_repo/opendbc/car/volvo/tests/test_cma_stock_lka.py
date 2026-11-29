"""A stock Lane Keeping Aid intervention must not take the rack away from openpilot"""
import pytest
from opendbc.can.dbc import DBC
from opendbc.car import structs
from opendbc.car.volvo.tests.test_cma import CMA, interface, packet, sources
from opendbc.safety.tests.libsafety import libsafety_py

LCA, LCA_3 = 0x58, 0x57
# Set by openpilot's torque-authority envelope, not under test here
ENVELOPE = ('RIGHT_TORQUE_AUTHORITY', 'LEFT_TORQUE_AUTHORITY')

STOCK = {
  'idle': (bytes.fromhex('c8003800fbffbbf0'), bytes.fromhex('00fe45708a38e180')),
  'lka': (bytes.fromhex('c08c000017ff93f0'), bytes.fromhex('7f9583afc977c186')),
  # LKA_STATE/LKA_STATE_2 back at idle values, but the rack was still steering to LCA_STEER
  'lka_late': (bytes.fromhex('c08c000015c0c5f0'), bytes.fromhex('7ffe24516a18c180')),
}

# Fields openpilot always sets while steering
LCA_ENABLE = {'NEW_SIGNAL_1': 3, 'LCA_ENABLE_INV': 0, 'LANE_KEEP_ACTIVE_INV': 3, 'NEW_SIGNAL_6': 15}
LCA_3_ENABLE = {'LCA_ACCEPT_COMMANDS_RELATED': 15, 'LCA_ACCEPT_COMMANDS_INV': 0}
# The stock LKA mode fields, pinned to their idle/Pilot Assist values
LCA_PINNED = {'LKA_INACTIVE': 7}
LCA_3_PINNED = {'LKA_ACTIVE': 0, 'LKA_MODE': 0}


def _decode(address, data):
  msg = next(m for m in DBC('volvo_mid_1').msgs.values() if m.address == address)
  values = {}
  for name, sig in msg.sigs.items():
    raw = sig.get_raw_value(data)
    if sig.is_signed and raw & (1 << (sig.size - 1)):
      raw -= 1 << sig.size
    values[name] = raw
  return values


def _run(identity, stock_lca, stock_lca_3, frames=40):
  cp, ci = interface(identity)
  lib = libsafety_py.libsafety
  lib.set_alternative_experience(0)  # don't inherit another test's AOL marking
  assert lib.set_safety_hooks(cp.safetyConfigs[0].safetyModel.raw, cp.safetyConfigs[0].safetyParam) == 0
  lib.init_tests()
  cc = structs.CarControl.new_message()
  cc.actuators.steeringAngleDeg = 0
  sent = {}
  for frame in range(frames):
    now = 1_000_000_000 + frame * 10_000_000
    incoming = [msg for msg in sources(identity, frame=frame) if msg[0] not in (LCA, LCA_3)]
    incoming += [(LCA, stock_lca, 0), (LCA_3, stock_lca_3, 0)]
    lib.set_timer(frame * 10000)
    for msg in incoming:
      assert lib.safety_rx_hook(packet(msg))
    lib.safety_tick()
    lib.set_controls_allowed(True)
    ci.update([(now, incoming)])
    cc.latActive = frame >= 10
    _, output = ci.apply(cc.as_reader(), now)
    for msg in output:
      assert lib.safety_tx_hook(packet(msg)), (identity, frame, hex(msg[0]), msg[1].hex())
      sent[msg[0]] = msg[1]
  return _decode(LCA, sent[LCA]), _decode(LCA_3, sent[LCA_3])


@pytest.mark.parametrize('case', STOCK)
@pytest.mark.parametrize('identity', CMA)
def test_stock_lka_mode_is_not_relayed_to_the_rack(identity, case):
  """The LKA mode fields go out at their idle/Pilot Assist values. Everything else, including the
  stock LCA_STEER angle, LCA_RATE_OF_CHANGE and LKA_STATE/LKA_STATE_2, is relayed as stock sent it."""
  stock_lca, stock_lca_3 = STOCK[case]
  lca, lca_3 = _run(identity, stock_lca, stock_lca_3)

  expected_lca = _decode(LCA, stock_lca) | LCA_ENABLE | LCA_PINNED
  expected_lca_3 = _decode(LCA_3, stock_lca_3) | LCA_3_ENABLE | LCA_3_PINNED
  assert {k: v for k, v in lca.items() if k not in ENVELOPE} == {k: v for k, v in expected_lca.items() if k not in ENVELOPE}
  assert lca_3 == expected_lca_3


@pytest.mark.parametrize('identity', CMA)
def test_pins_match_stock_outside_an_intervention(identity):
  """Idle stock frames already carry the pinned values, so pinning changes nothing until stock LKA fires."""
  stock_lca, stock_lca_3 = STOCK['idle']
  assert LCA_PINNED.items() <= _decode(LCA, stock_lca).items()
  assert LCA_3_PINNED.items() <= _decode(LCA_3, stock_lca_3).items()
  for case in ('lka', 'lka_late'):
    stock_lca, stock_lca_3 = STOCK[case]
    assert not LCA_PINNED.items() <= _decode(LCA, stock_lca).items()
    assert not LCA_3_PINNED.items() <= _decode(LCA_3, stock_lca_3).items()
