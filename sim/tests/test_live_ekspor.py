import json
import re

import pytest

from live.demo import DEMO, buat_demo
from live.ekspor import ekspor_file, html_replay, simpan_rekaman
from live.mesh import mesh_payload

BANNER = ["Motors: placeholder scaled ×1.87 (T/W 2.0)", "IMU axes: datasheet assumption"]


def ekstrak_data(h: str) -> str:
    m = re.search(r'<script id="rekaman" type="application/json">(.*?)</script>', h, re.S)
    return m.group(1)


def rekaman_sintetis(detik: float) -> dict:
    frames = []
    for k in range(int(detik * 60)):
        t = k / 60
        frames.append({"t": round(t, 4), "pos": [0.1, -0.2, 0.5], "quat": [1.0, 0.0, 0.0, 0.0], "rpy": [1.25, -2.5, 30.0],
                       "rpy_est": [1.0, -2.0, 29.5], "omega_motor": [4800.1, 4801.2, 4799.3, 4800.4],
                       "thrust": [0.07812, 0.07801, 0.07833, 0.07799], "duty": [0.5432, 0.5411, 0.5455, 0.5401],
                       "v_bus": 3.701, "v_bat_fw": 3.702, "i_batt": 1.532, "wind": [0.0, 0.0, 0.0], "jatuh": False,
                       "skor": 0, "watchdog": "normal"})
    return {"meta": {"banner": BANNER, "setelan": {"bantuan_ketinggian": False}, "ruang": {"ukuran": [6, 6, 3], "r_drone": 0.06, "gerbang": []}},
            "frames": frames, "events": []}


@pytest.fixture(scope="module")
def mesh():
    return mesh_payload()


def test_ekspor_kosong(mesh):
    with pytest.raises(ValueError, match="empty recording"):
        html_replay({"meta": {}, "frames": [], "events": []}, mesh)


def test_replay_mandiri(mesh):
    r = buat_demo("hover")
    h = html_replay(r, mesh)
    assert 'src="http' not in h and 'href="http' not in h and "cdn." not in h
    assert "/*__" not in h                                             # semua penanda terganti
    assert "--biru: #0072bd" in h                                      # css/figure.css ikut tersisip
    assert r["meta"]["judul"] == "hover"
    data = json.loads(ekstrak_data(h))
    assert data["frames"][-1]["t"] == r["frames"][-1]["t"] and data["mesh"]["motor"]
    assert "</script" not in ekstrak_data(h)                           # JSON aman di dalam <script>


def test_ukuran_60_detik(mesh):
    assert len(html_replay(rekaman_sintetis(60.0), mesh).encode()) < 10_000_000


def test_simpan_dan_ekspor_file(tmp_path, mesh):
    r = rekaman_sintetis(1.0)
    p = simpan_rekaman(r, tmp_path)
    assert p.suffix == ".json" and json.loads(p.read_text(encoding="utf-8"))["frames"][0]["t"] == 0.0
    q = ekspor_file(r, mesh, tmp_path)
    assert q.suffix == ".html" and q.stat().st_size > 600_000


@pytest.mark.slow
def test_demo_lengkap_dan_imu_salah_jatuh():
    for n in DEMO:
        assert len(buat_demo(n)["frames"]) > 30, n
    r = buat_demo("imu_salah")
    assert r["frames"][-1]["jatuh"] and any("datasheet assumption" in b for b in r["meta"]["banner"])


def test_demo_tidak_dikenal():
    with pytest.raises(ValueError, match="unknown demo"):
        buat_demo("tidak_ada")
