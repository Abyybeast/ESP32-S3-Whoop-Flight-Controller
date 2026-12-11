import time

import numpy as np

from firmware.fw_types import AxisRemap
from firmware.stabilizer import FirmwareConfig
from physics import StepInfo
from simulate import Scenario, SimConfig, analytic_remap, build, run


def still_info(plant):
    return StepInfo(np.zeros(4), np.zeros(4), 3.7, np.zeros(3), np.zeros(3), False)


def hover(dur):
    return Scenario("hover", dur, lambda t, o: (0.0, 0.0, 0.0, None))


def test_imu_static_bottom_side():
    plant, fw, imu, tr = build(SimConfig(noise=False))
    g, a = imu.sample(plant.initial_state(pos=(0, 0, 1)), still_info(plant), plant.cfg.mp.com_m)
    assert abs(a[2] + 2048) <= 2 and abs(a[0]) <= 2 and abs(a[1]) <= 2


def test_analytic_remap_value():
    assert analytic_remap() == AxisRemap((1, 0, 2), (-1, -1, -1))


# Tes mekanisme memakai motor 1.6x lebih kuat dari placeholder (T/W ~2): yang diuji simulatornya,
# bukan kecukupan motor placeholder (itu dinilai check_hover).
STRONG = 1.6


def test_hover_stable_analytic_remap():
    r = run(hover(3.0), SimConfig(thrust_scale=STRONG))
    assert not r.diverged, r.reason
    assert abs(r.pos[-1, 2] - 0.5) < 0.1 and np.abs(r.euler_true[:, :2]).max() < 3.0


def test_wrong_gain_diverges_cleanly():
    bad = AxisRemap((1, 0, 2), (1, -1, -1))           # tanda roll terbalik -> umpan balik positif
    r = run(hover(3.0), SimConfig(thrust_scale=STRONG, fw=FirmwareConfig(remap=bad)))
    assert r.diverged and r.reason and len(r.t) < 3000


def test_underpowered_placeholder_does_not_crash():
    r = run(hover(1.0), SimConfig())
    assert not r.diverged and len(r.t) == 1000


def test_runtime_budget():
    t0 = time.perf_counter()
    run(hover(5.0), SimConfig(thrust_scale=STRONG))
    assert time.perf_counter() - t0 < 15.0


def test_extra_delay_must_be_integer():
    import pytest
    with pytest.raises(ValueError, match="bilangan bulat"):
        run(hover(0.1), SimConfig(thrust_scale=STRONG, extra_delay_ms=2.5))
