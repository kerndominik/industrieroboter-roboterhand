import math

import pytest
from robothand_interface import protocol
from robothand_interface.hand_model import ActuatorMap, FingerActuation, JointModel

URDF = """<robot name="t">
  <link name="a"/><link name="b"/><link name="c"/><link name="d"/>
  <joint name="j1" type="revolute"><parent link="a"/><child link="b"/>
    <limit lower="0" upper="1.5" effort="1" velocity="1"/></joint>
  <joint name="j2" type="revolute"><parent link="b"/><child link="c"/>
    <limit lower="0" upper="1.5" effort="1" velocity="1"/>
    <mimic joint="j1" multiplier="0.5" offset="0.1"/></joint>
  <joint name="j3" type="revolute"><parent link="c"/><child link="d"/>
    <limit lower="0" upper="1.5" effort="1" velocity="1"/>
    <mimic joint="j2" multiplier="2.0"/></joint>
  <joint name="fixed" type="fixed"><parent link="a"/><child link="d"/></joint>
</robot>"""

FINGERS = list(protocol.FINGERS)


def make_map(k=1.0):
    return ActuatorMap(FINGERS, protocol.DEFAULT_SERVO_OPEN_DEG, protocol.DEFAULT_SERVO_CLOSED_DEG,
                       [k] * 5, [f + '_mcp_joint' for f in FINGERS],
                       ['thumb_ip_joint'] + [f + '_pip_joint' for f in FINGERS[1:]],
                       [1.5] * 5, [1.2] * 5)


def test_index_finger_servo_angles():
    # index: base 115 (open) -> 70 (closed), all-joints 0 -> 179
    act = FingerActuation(115.0, 70.0, 0.0, 179.0)
    assert act.to_servos(0.0, 0.0) == (115.0, 0.0)          # stretched
    assert act.to_servos(1.0, 1.0) == (70.0, 179.0)         # fist: both at "closed"
    # base only: the all-joints servo turns by the same 45 deg as the base servo
    assert act.to_servos(1.0, 0.0) == pytest.approx((70.0, 45.0))
    # distal only: the all-joints servo uses the range that is left
    assert act.to_servos(0.0, 1.0) == pytest.approx((115.0, 134.0))
    assert act.to_servos(2.0, -1.0) == pytest.approx((70.0, 45.0))   # clamped


def test_closure_roundtrip():
    act = FingerActuation(135.0, 50.0, 75.0, 179.0, flex_per_base=0.8)
    for b in (0.0, 0.3, 1.0):
        for d in (0.0, 0.5, 1.0):
            assert act.to_closures(*act.to_servos(b, d)) == pytest.approx((b, d))


def test_coupling_violation_reads_as_straight_distal():
    act = FingerActuation(115.0, 70.0, 0.0, 179.0)
    assert act.to_closures(70.0, 0.0) == (1.0, 0.0)


def test_invalid_actuation():
    with pytest.raises(ValueError):
        FingerActuation(10.0, 10.0, 0.0, 100.0)
    with pytest.raises(ValueError):  # base range eats the whole all-joints range
        FingerActuation(0.0, 100.0, 0.0, 90.0)


def test_actuator_map():
    m = make_map()
    assert m.n_servos == 10
    assert m.servo_names[:3] == ['thumb_base', 'thumb_all', 'index_base']
    servos = m.to_servos([0.0, 1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.5, 0.0, 0.0])
    assert servos[2:4] == [70.0, 179.0]
    assert servos[4:6] == pytest.approx([115.0, 67.0])
    base, distal = m.to_closures(servos)
    assert base == pytest.approx([0.0, 1.0, 0.0, 0.0, 0.0])
    assert distal == pytest.approx([0.0, 1.0, 0.5, 0.0, 0.0])
    assert m.joint_index('middle_pip_joint') == (2, 'distal')
    assert m.joint_index('thumb_mcp_joint') == (0, 'base')
    assert m.joint_index('nope') is None
    assert m.joint_to_closure(0, 'base', 0.75) == pytest.approx(0.5)
    values = m.joint_values(base, distal)
    assert values['index_mcp_joint'] == pytest.approx(1.5)
    assert values['middle_pip_joint'] == pytest.approx(0.6)


def test_invalid_map():
    with pytest.raises(ValueError):
        ActuatorMap(['a'], [10.0], [20.0], [1.0], ['j'], ['k'], [1.0], [1.0])
    with pytest.raises(ValueError):
        ActuatorMap(['a'], [10.0, 0.0], [20.0, 90.0], [1.0], ['j'], ['k'], [0.0], [1.0])


def test_mimic_expansion_and_chain():
    jm = JointModel.from_urdf(URDF)
    assert jm.order == ['j1', 'j2', 'j3']
    assert jm.is_mimic('j2') and not jm.is_mimic('j1')
    names, pos = jm.expand({'j1': 1.0})
    vals = dict(zip(names, pos))
    assert vals['j1'] == 1.0
    assert vals['j2'] == pytest.approx(0.6)
    assert vals['j3'] == pytest.approx(1.2)
    assert jm.clamp('j1', 2.0) == 1.5


def test_empty_model_passthrough():
    names, pos = JointModel().expand({'x': 0.5})
    assert names == ['x'] and pos == [0.5]


def test_real_urdf_if_available():
    try:
        import xacro
        from ament_index_python.packages import get_package_share_directory
        path = get_package_share_directory('robothand_description') + '/urdf/robothand.urdf.xacro'
    except Exception:
        pytest.skip('robothand_description not available')
    jm = JointModel.from_urdf(xacro.process_file(path).toxml())
    names, pos = jm.expand({'index_mcp_joint': 1.0, 'index_pip_joint': 0.5,
                            'thumb_mcp_joint': 0.5, 'thumb_ip_joint': 0.3})
    vals = dict(zip(names, pos))
    assert len(names) == 15
    assert vals['index_dip_joint'] == pytest.approx(0.35)
    assert vals['thumb_ip_joint'] == pytest.approx(0.3)
    assert vals['middle_dip_joint'] == 0.0
    for f in FINGERS:
        assert not jm.is_mimic(f + '_mcp_joint')
    assert not jm.is_mimic('index_pip_joint') and not jm.is_mimic('thumb_ip_joint')
    assert not math.isnan(sum(pos))
