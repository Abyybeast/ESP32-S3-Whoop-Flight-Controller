import pytest

from checks import CHECKS, Ctx, run_one

CEK_EXTRA = ["check_kepekaan", "check_sapuan_gain", "check_getaran", "check_lepas_landas"]


def test_extra_checks_registered_last():
    k = list(CHECKS)
    assert all(n in k for n in CEK_EXTRA) and min(k.index(n) for n in CEK_EXTRA) > k.index("check_baterai")


@pytest.mark.slow
@pytest.mark.parametrize("nama", CEK_EXTRA)
def test_extra_check_smoke(tmp_path, nama):
    r = run_one(nama, Ctx(tmp_path, fast=True))
    assert r.status in ("INFO", "GAGAL") and r.angka, r.catatan[-3:]
