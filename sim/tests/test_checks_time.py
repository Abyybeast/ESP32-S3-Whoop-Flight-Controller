import pytest

from checks import CHECKS, Ctx, run_one

CEK_WAKTU = ["check_langkah", "check_hembusan", "check_benturan", "check_motor_lemah", "check_baterai"]


def test_time_checks_registered_in_order():
    k = list(CHECKS)
    assert all(n in k for n in CEK_WAKTU)
    assert [k.index(n) for n in CEK_WAKTU] == sorted(k.index(n) for n in CEK_WAKTU)
    assert k.index("check_margin") < k.index("check_langkah")


@pytest.mark.slow
@pytest.mark.parametrize("nama", CEK_WAKTU)
def test_time_check_smoke(tmp_path, nama):
    r = run_one(nama, Ctx(tmp_path, fast=True))
    assert r.status in ("OK", "GAGAL") and r.angka and r.grafik and all(p.exists() for p in r.grafik), r.catatan[-3:]


@pytest.mark.slow
def test_langkah_reports_estimator_drift(tmp_path):
    r = run_one("check_langkah", Ctx(tmp_path, fast=True))
    assert "roll_drift_estimator_deg" in r.angka and "pitch_drift_estimator_deg" in r.angka


@pytest.mark.slow
def test_baterai_overshoot_matches_langkah(tmp_path):
    ctx = Ctx(tmp_path, fast=True)
    a, b = run_one("check_langkah", ctx), run_one("check_baterai", ctx)
    assert abs(b.angka["overshoot_3.8V_tanpa"] - a.angka["roll_overshoot"]) < 0.02
    assert "drift_3.8V_tanpa" in b.angka
