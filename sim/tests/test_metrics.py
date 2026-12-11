import numpy as np

from metrics import decay_ratio, overshoot, recovery_time, saturation_time, settling_time


def test_metrics_exact():
    t = np.arange(0, 2, 0.001)
    y = np.where(t < 1, 0, 20 * (1 - np.exp(-(t - 1) / 0.05)))
    assert overshoot(t, y, 1.0, 20) == 0.0 and abs(settling_time(t, y, 1.0, 20, 0.02) - 0.05 * np.log(50)) < 0.002
    d = np.full((len(t), 4), 0.5)
    d[1000:1030, 2] = 255 / 256
    assert abs(saturation_time(t, d, 0.0) - 0.030) < 0.0015


def test_overshoot_and_never_settles():
    t = np.arange(0, 2, 0.001)
    y = np.where(t < 1, 0, 25.0)
    assert abs(overshoot(t, y, 1.0, 20) - 0.25) < 1e-9 and settling_time(t, y, 1.0, 20, 0.02) == float("inf")


def test_recovery_and_decay():
    t = np.arange(0, 2, 0.001)
    roll = np.where(t < 1, 0, 10 * np.exp(-(t - 1) / 0.1))
    assert abs(recovery_time(t, roll, np.zeros_like(t), 1.0, 2.0) - 0.1 * np.log(5)) < 0.002
    assert abs(decay_ratio(t, roll, 1.0, 0.3) - np.exp(-3)) < 0.01
