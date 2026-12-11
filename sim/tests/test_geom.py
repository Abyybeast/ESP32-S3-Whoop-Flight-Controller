import math

import numpy as np
import pytest

from export_geom import export_geom, parse_echo
from firmware.fw_types import AxisRemap, all_remaps
from geom_frames import chip_axes_body, chip_axes_model, kicad_to_model, load_pcb, model_to_body, remap_from_axes


def qfn24_pads(rot_deg=0, mirror_y=False):
    """Pad QFN-24 4x4 pitch 0.5 dilihat dari atas (kerangka model, Y ke atas)."""
    pads = {}
    for i in range(6):
        off = 1.25 - 0.5 * i
        pads[str(1 + i)] = (-1.95, off)          # kiri, atas -> bawah
        pads[str(7 + i)] = (-off, -1.95)         # bawah, kiri -> kanan
        pads[str(13 + i)] = (1.95, -off)         # kanan, bawah -> atas
        pads[str(19 + i)] = (off, 1.95)          # atas, kanan -> kiri
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    out = {}
    for k, (x, y) in pads.items():
        if mirror_y:
            y = -y
        out[k] = (c * x - s * y, s * x + c * y)
    return out


def test_kicad_to_model():
    assert kicad_to_model(100, 98.5) == (0.0, 1.5) and kicad_to_model(102.5, 91.0) == (2.5, 9.0)


def test_model_to_body():
    assert np.allclose(model_to_body([1, 0, 0]), [0, -1, 0]) and np.allclose(model_to_body([0, 1, 0]), [1, 0, 0])


def test_chip_axes_top_bottom_rotated():
    assert np.allclose(chip_axes_model(qfn24_pads()), np.eye(3))
    assert np.allclose(chip_axes_model(qfn24_pads(mirror_y=True)), np.diag([1, -1, -1]))
    assert np.allclose(chip_axes_model(qfn24_pads(rot_deg=90)), [[0, -1, 0], [1, 0, 0], [0, 0, 1]])


def test_remap_from_axes_bottom_side():
    axes = chip_axes_body(np.diag([1, -1, -1]))
    assert remap_from_axes(axes) == AxisRemap((1, 0, 2), (-1, -1, -1))


def test_all_remaps_count():
    assert len(set(all_remaps())) == 48 and AxisRemap.FIRMWARE_DEFAULT in all_remaps()


def test_parse_echo_missing():
    with pytest.raises(ValueError, match="SIMGEOM"):
        parse_echo("ECHO: \"prop_z=7\"")


def test_real_board_u3_axes():            # memakai data/pcb_imu.json hasil export_pcb.py
    pcb = load_pcb()
    assert np.allclose(pcb["U3"]["pos_model_mm"], [0.0, 1.5], atol=1e-3) and pcb["U3"]["side"] == "B"
    assert np.allclose(chip_axes_model(pcb["U3"]["pads_model"]), np.diag([1, -1, -1]), atol=1e-6)


@pytest.mark.slow
def test_export_geom_values():
    g = export_geom()
    assert abs(g["mo"] - 22.981) < 1e-3 and g["prop_d"] == 31 and abs(g["fc_top"] - 3.8) < 1e-9
    assert g["batt"] == [12, 45, 7] and abs(g["batt_top"] + 1.4) < 1e-9 and abs(g["batt_bot"] + 8.4) < 1e-9
    assert g["cam_tilt"] == 20


def test_load_geom_regenerates_when_stale(tmp_path, monkeypatch):
    import json
    import export_geom as eg
    monkeypatch.setattr(eg, "DATA", tmp_path)
    (tmp_path / "geom.json").write_text(json.dumps({"mo": 1.0, "_sumber_sha256": "kuno"}), encoding="utf-8")
    called = []
    monkeypatch.setattr(eg, "export_geom", lambda out=None, **k: called.append(out) or {"mo": 22.981})
    assert eg.load_geom()["mo"] == 22.981 and called


def test_load_pcb_regenerates_when_stale(tmp_path, monkeypatch):
    import json
    import geom_frames as gf
    monkeypatch.setattr(gf, "DATA", tmp_path)
    (tmp_path / "pcb_imu.json").write_text(json.dumps({"U3": {"pos_model_mm": [9, 9]}, "source_sha256": "kuno"}), encoding="utf-8")
    fresh = {"U3": {"pos_model_mm": [0.0, 1.5], "pads_model": {}}, "source_sha256": gf.pcb_sha256()}
    monkeypatch.setattr(gf, "_regenerate_pcb", lambda: (tmp_path / "pcb_imu.json").write_text(json.dumps(fresh), encoding="utf-8"))
    assert gf.load_pcb()["U3"]["pos_model_mm"] == [0.0, 1.5]


def test_export_geom_names_fix_command(tmp_path):
    import sys
    import export_geom as eg
    with pytest.raises(FileNotFoundError, match="export_geom.py"):
        eg.export_geom(tmp_path / "g.json", openscad=tmp_path / "tidak_ada.exe")
    with pytest.raises(ValueError, match="export_geom.py"):
        eg.export_geom(tmp_path / "g.json", openscad=sys.executable)   # bukan OpenSCAD -> tidak ada echo
