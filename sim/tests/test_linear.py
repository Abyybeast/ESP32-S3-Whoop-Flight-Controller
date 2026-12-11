import control
import numpy as np
import pytest
import scipy.signal

from linear import estimate_loop, loop_frd, margins, multisine
from simulate import SimConfig


def test_estimate_loop_known_filter():
    fs, f = 1000.0, [2.0, 10.0, 40.0]
    u = multisine(f, 1.0)(np.arange(0, 8, 1 / fs))
    b, a = [0.2, 0.1], [1.0, -0.6]
    c = -scipy.signal.lfilter(b, a, u)
    L = estimate_loop(u[1000:], c[1000:], fs, f)
    H = scipy.signal.freqz(b, a, worN=np.array(f), fs=fs)[1]
    assert np.allclose(np.abs(L), np.abs(H), rtol=0.02)
    assert np.allclose(np.angle(L, deg=True), np.angle(H, deg=True), atol=2.0)


def test_margins_match_python_control():
    sys = control.tf([10], [1, 6, 5, 0])
    w = np.logspace(-1, 2, 400)
    m = margins(control.frd(sys, w))
    gm, pm, _, _ = control.margin(sys)
    assert abs(m["gm_db"] - 20 * np.log10(gm)) < 0.5 and abs(m["pm_deg"] - pm) < 1.0


@pytest.mark.slow
def test_loop_frd_roll_runs():
    m = margins(loop_frd(SimConfig(thrust_scale=1.87), "roll", "sudut", duration_s=4.0))
    assert np.isfinite(m["pm_deg"])


@pytest.mark.slow
def test_check_margin_smoke(tmp_path):
    from checks import Ctx, run_one
    r = run_one("check_margin", Ctx(tmp_path, fast=True))
    assert r.status in ("OK", "GAGAL") and "roll_sudut_pm_deg" in r.angka and r.grafik
