from dataclasses import replace

import pytest

import geom_frames
from checks import CHECKS, Ctx, run_one
from report import write_report


def test_report_lists_placeholders(tmp_path):
    ctx = Ctx(tmp_path, fast=True)
    p = write_report([run_one("check_massa", ctx)], ctx)
    s = p.read_text(encoding="utf-8")
    assert "Parameter belum pasti" in s and "| `ct` |" in s and "check_massa" in s


def test_report_prints_gains(tmp_path):
    s = write_report([], Ctx(tmp_path, fast=True)).read_text(encoding="utf-8")
    assert "PID_ROLL_RATE_KP = 190" in s and "9d5a4f8" in s


def test_hover_check_keys_and_gagal_when_heavy(tmp_path):
    r = run_one("check_hover", Ctx(tmp_path, fast=True))
    assert {"duty_hover_3v7", "tw_3v7", "tw_3v5", "arus_hover_A", "waktu_terbang_min"} <= r.angka.keys()
    ctx = Ctx(tmp_path, fast=True)
    ctx.base_cfg = replace(ctx.base_cfg, param_overrides={"m_battery": 30.0})
    assert run_one("check_hover", ctx).status == "GAGAL"


def test_hover_check_ok_when_strong(tmp_path):
    ctx = Ctx(tmp_path, fast=True)
    ctx.base_cfg = replace(ctx.base_cfg, thrust_scale=2.5)
    assert run_one("check_hover", ctx).status == "OK"


def test_beban_motor_keys(tmp_path):
    r = run_one("check_beban_motor", Ctx(tmp_path, fast=True))
    assert {"beban_maks", "duty_motor_terberat", "sisa_kendali"} <= r.angka.keys() and r.status in ("OK", "GAGAL")


def test_dyn_cfg_scales_to_tw_min(tmp_path):
    ctx = Ctx(tmp_path, fast=True)
    cfg, scale = ctx.dyn_cfg, ctx.dyn_scale
    assert scale >= 1.0 and cfg.thrust_scale == pytest.approx(ctx.base_cfg.thrust_scale * scale)


def test_check_exception_becomes_gagal(tmp_path, monkeypatch):
    monkeypatch.setitem(CHECKS, "check_rusak", lambda ctx: 1 / 0)
    r = run_one("check_rusak", Ctx(tmp_path))
    assert r.status == "GAGAL" and "ZeroDivisionError" in "\n".join(r.catatan)


def test_missing_pcb_json_message(tmp_path, monkeypatch):
    monkeypatch.setattr(geom_frames, "DATA", tmp_path)
    with pytest.raises(SystemExit, match="export_pcb.py"):
        geom_frames.load_pcb()


def test_beban_motor_sisa_kendali_against_max_thrust(tmp_path):
    from trim import DUTY_MAX_FW
    r = run_one("check_beban_motor", Ctx(tmp_path, fast=True))
    assert abs(r.angka["sisa_kendali"] - (DUTY_MAX_FW - r.angka["duty_motor_terberat"])) < 1e-12


def test_divergent_info_checks_become_gagal(tmp_path, monkeypatch):
    from firmware.fw_types import AxisRemap
    from firmware.stabilizer import FirmwareConfig
    from simulate import Scenario, SimConfig, run
    bad = run(Scenario("x", 1.0, lambda t, o: (0.0, 0.0, 0.0, None)),
              SimConfig(thrust_scale=1.6, fw=FirmwareConfig(remap=AxisRemap((1, 0, 2), (1, -1, -1)))))
    assert bad.diverged
    ctx = Ctx(tmp_path, fast=True)
    monkeypatch.setattr(ctx, "run", lambda sc, cfg: bad)
    assert run_one("check_getaran", ctx).status == "GAGAL"
    assert run_one("check_lepas_landas", ctx).status == "GAGAL"


def test_gain_consistency():
    from checks import gain_consistency
    n, bad = gain_consistency([0.5, 1.0, 2.0], [6.0, 3.0, -1.0], [True, True, False])
    assert n == 3 and bad == []
    n, bad = gain_consistency([0.5, 1.0], [6.0, -2.0], [True, True])
    assert n == 1 and bad == [1.0]


def test_remap_change_text():
    from checks import remap_change_text
    from firmware.fw_types import AxisRemap
    assert remap_change_text(AxisRemap.FIRMWARE_DEFAULT, AxisRemap((1, 0, 2), (-1, -1, -1))) == \
        "ubah baris langkah 2.4: gyro.y, gyro.z, acc.y, acc.z"
    assert remap_change_text(AxisRemap.FIRMWARE_DEFAULT, AxisRemap.FIRMWARE_DEFAULT) == "tidak perlu diubah"
