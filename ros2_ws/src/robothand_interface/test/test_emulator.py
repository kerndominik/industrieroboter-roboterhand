from robothand_interface import protocol as p
from robothand_interface.links import EmulatedMcu

OPEN = list(p.DEFAULT_SERVO_OPEN_DEG)


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def messages(mcu):
    return [p.parse_line(line) for line in mcu.read_lines()]


def status(mcu):
    return [m for m in messages(mcu) if isinstance(m, p.ServoStatus)]


def test_boot_and_info():
    clk = FakeClock()
    mcu = EmulatedMcu(clock=clk)
    mcu.open()
    msgs = messages(mcu)
    assert isinstance(msgs[0], p.InfoMessage)
    assert msgs[0].n_servos == 10


def test_ramp_and_telemetry():
    clk = FakeClock()
    mcu = EmulatedMcu(clock=clk, max_speed_deg_s=100.0, telemetry_hz=10.0)
    mcu.open()
    mcu.read_lines()
    target = list(OPEN)
    target[3] = 100.0                      # index all-joints servo 0 -> 100
    mcu.write_line(p.cmd_set_all(target))
    clk.t = 0.5
    msgs = status(mcu)
    assert msgs and msgs[-1].enabled
    assert abs(msgs[-1].angles_deg[3] - 50.0) < 1e-6     # 100 deg/s * 0.5 s
    clk.t = 2.0
    assert status(mcu)[-1].angles_deg[3] == 100.0


def test_errors_limits_and_coupling():
    clk = FakeClock()
    mcu = EmulatedMcu(clock=clk, max_speed_deg_s=0.0)
    mcu.open()
    mcu.read_lines()
    mcu.write_line('S 1 2')
    mcu.write_line('X')
    # thumb base 0 -> clamped to 50 (closed, 85 deg from open); index all-joints 500 -> 179;
    # middle base 70 (closed) with all-joints 0 -> pushed to 45 (coupling)
    target = list(OPEN)
    target[0], target[3], target[4], target[5] = 0.0, 500.0, 70.0, 0.0
    mcu.write_line(p.cmd_set_all(target))
    mcu.write_line('Q')
    msgs = messages(mcu)
    errors = [m for m in msgs if isinstance(m, p.ErrorMessage)]
    angles = [m for m in msgs if isinstance(m, p.ServoStatus)][-1].angles_deg
    assert len(errors) == 2
    assert angles[0] == 50.0
    assert angles[1] == 75.0 + 85.0        # thumb all-joints follows the thumb base (135 -> 50)
    assert angles[3] == 179.0
    assert angles[4:6] == [70.0, 45.0]


def test_home_opens_hand():
    clk = FakeClock()
    mcu = EmulatedMcu(clock=clk, max_speed_deg_s=0.0)
    mcu.open()
    mcu.write_line(p.cmd_set_all(p.DEFAULT_SERVO_CLOSED_DEG))
    mcu.write_line('H')
    mcu.write_line('Q')
    assert status(mcu)[-1].angles_deg == OPEN


def test_tare_zeroes_gauges():
    clk = FakeClock()
    mcu = EmulatedMcu(clock=clk)
    mcu.open()
    mcu.write_line('T')
    mcu.write_line('Q')
    gauges = [m for m in messages(mcu) if isinstance(m, p.GaugeStatus)]
    assert all(abs(v) < 40 for v in gauges[-1].values)
