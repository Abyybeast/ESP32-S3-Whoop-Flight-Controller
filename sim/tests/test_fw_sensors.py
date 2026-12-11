import pytest

from firmware.defines import load_espdrone_defines
from firmware.estimator_complementary import EstimatorComplementary
from firmware.fw_types import AxisRemap, Axis3, SensorData, State
from firmware.sensfusion6 import Sensfusion6
from firmware.sensors_proc import SensorsProcessor

K = 4000 / 65536          # derajat/s per LSB pada +-2000


@pytest.fixture(scope="module")
def defs():
    return load_espdrone_defines()


def calibrated(sp, acc=(0, 0, 2048)):
    for _ in range(1500):
        sp.feed((0, 0, 0), acc)
    return sp


def test_firmware_default_matches_c_steps_2_1_and_2_4():
    # 2.1: gyroRaw.y = reg X, gyroRaw.x = reg Y; 2.4: gyro.x = -gyroRaw.x
    assert AxisRemap.FIRMWARE_DEFAULT == AxisRemap((1, 0, 2), (-1, 1, 1))


def test_bias_then_data(defs):
    sp = SensorsProcessor(defs)
    outs = [sp.feed((0, 0, 0), (0, 0, 2048)) for _ in range(1023)]
    assert all(o is None for o in outs)
    outs = [sp.feed((0, 0, 0), (0, 0, 2048)) for _ in range(600)]
    assert outs[-1] is not None


def test_bias_removed(defs):
    sp = calibrated(SensorsProcessor(defs), acc=(0, 0, 2048))
    sp2 = SensorsProcessor(defs)
    for _ in range(1500):
        sp2.feed((50, -30, 20), (0, 0, 2048))
    d = sp2.feed((50, -30, 20), (0, 0, 2048))
    assert abs(d.gyro.x) < 1e-6 and abs(d.gyro.y) < 1e-6 and abs(d.gyro.z) < 1e-6


def test_default_remap_and_custom_remap(defs):
    sp = calibrated(SensorsProcessor(defs))
    for _ in range(300):
        d = sp.feed((164, 0, 0), (0, 0, 2048))
    assert abs(d.gyro.y - 164 * K) < 0.05 and abs(d.gyro.x) < 0.05 and abs(d.acc.z - 1.0) < 0.01
    sp = calibrated(SensorsProcessor(defs, AxisRemap((1, 0, 2), (-1, -1, -1))), acc=(0, 0, -2048))
    for _ in range(300):
        d = sp.feed((0, 164, 0), (0, 0, -2048))
    assert abs(d.gyro.x + 164 * K) < 0.05 and abs(d.acc.z - 1.0) < 0.01


def test_sensfusion_converges_roll_pitch_and_integrates_yaw(defs):
    for acc, idx, want in [((0, 0.5, 0.8660254), 0, 30.0), ((0.5, 0, 0.8660254), 1, 30.0)]:
        f = Sensfusion6(defs)
        for _ in range(5000):                       # tau Mahony ~2.5 s, jadi 20 s
            f.update_q(0, 0, 0, *acc, 1 / 250)
        assert abs(f.get_euler_rpy()[idx] - want) < 0.5
    f = Sensfusion6(defs)
    for _ in range(250):
        f.update_q(0, 0, 90, 0, 0, 1, 1 / 250)
    assert abs(f.get_euler_rpy()[2] - 90) < 1.0


def test_estimator_rate(defs):
    e, s = EstimatorComplementary(defs), State()
    for k in range(1, 101):
        e.step(s, SensorData(acc=Axis3(0, 0, 1)), k)
    assert e.update_count == 25
