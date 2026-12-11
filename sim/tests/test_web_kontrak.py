"""Kontrak lintas bahasa: web/drone_model.js (halaman satu file) harus mengikuti simulator Python tik demi tik.

Kedua mesin diberi urutan perintah aplikasi yang sama (tanpa umpan balik dari state, supaya perintahnya identik),
derau IMU dimatikan, dan bias gyro Python diteruskan ke JS. Yang dibandingkan: posisi, sudut sebenarnya,
sudut estimasi firmware, duty motor, tegangan bus, kecepatan rotor.
"""
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from checks import skala_tw
from firmware.fw_types import AxisRemap
from firmware.stabilizer import FirmwareConfig
from simulate import SimConfig, SimSession, analytic_remap

RUNNER = Path(__file__).resolve().parents[1] / "web" / "tests" / "run_session.js"
DATA = Path(__file__).resolve().parents[1] / "web" / "data" / "drone_data.json"
NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None or not DATA.exists(), reason="node atau web/data/drone_data.json tidak ada")


def _js(cfg: dict, opts: dict, cmds: list, impulses: dict) -> dict:
    inp = json.dumps({"cfg": cfg, "opts": opts, "cmds": cmds, "impulses": impulses})
    r = subprocess.run([NODE, str(RUNNER)], input=inp, capture_output=True, text=True, check=True)
    return json.loads(r.stdout)


def _bandingkan(py_cfg: SimConfig, js_cfg: dict, start_in_air: bool, preroll_packet: bool, cmds: list, impulses: dict,
                tol: dict) -> dict:
    s = SimSession(py_cfg, start_in_air=start_in_air, prarol_paket=preroll_packet)
    js = _js({**js_cfg, "noise": False, "biasG": [float(v) for v in s.imu.bias_g]},
             {"startInAir": start_in_air, "prerollPacket": preroll_packet}, cmds,
             {str(k): v for k, v in impulses.items()})
    assert np.allclose(js["trim"]["omega"], s.trim.omega, rtol=1e-12), (js["trim"]["omega"], s.trim.omega)
    assert js["hover"] == s.hover_thrust_raw()
    maks = {k: 0.0 for k in tol}
    for k, cmd in enumerate(cmds):
        if k in impulses:
            s.apply_impulse(impulses[k])
        st = s.step(None if cmd is None else tuple(cmd))
        j = js["ticks"][k]
        pairs = {"pos": (st.pos, j["pos"]), "euler_true": (st.euler_true, j["eulerTrue"]),
                 "euler_est": (st.euler_est, j["eulerEst"]), "duty": (st.duty, j["duty"]),
                 "v_bus": ([st.v_bus], [j["vBus"]]), "motor_omega": (st.motor_omega, j["motorOmega"])}
        for name, (a, b) in pairs.items():
            maks[name] = max(maks[name], float(np.max(np.abs(np.asarray(a) - np.asarray(b)))))
    for name, lim in tol.items():
        assert maks[name] <= lim, f"{name}: selisih maks {maks[name]:.3g} > {lim:g} (semua: {maks})"
    return maks


# Selisih yang diizinkan. Kedua mesin memakai operasi yang sama dalam urutan yang sama; numpy (BLAS, pow, norm)
# hanya berbeda di bit terakhir. Terukur 2026-11-30: pos 9e-15 m, sudut 3e-12°, duty 0, v_bus 4e-16 V.
TOL = {"pos": 1e-9, "euler_true": 1e-8, "euler_est": 1e-8, "duty": 1e-12, "v_bus": 1e-12, "motor_omega": 1e-8}


def test_melayang_langkah_roll_yaw_dan_impuls_sama_dengan_python():
    skala = skala_tw(SimConfig())
    py = SimConfig(noise=False, seed=0, thrust_scale=skala)
    hover = SimSession(py).hover_thrust_raw()
    cmds = []
    for k in range(2500):
        t = k * 1e-3
        if k % 20:                                   # paket aplikasi 50 Hz, tik lain tanpa paket
            cmds.append(None)
            continue
        roll = 10.0 if 0.4 <= t < 1.4 else 0.0
        yaw = 60.0 if 1.6 <= t < 2.0 else 0.0
        cmds.append([roll, -5.0 if t >= 2.1 else 0.0, yaw, hover])
    maks = _bandingkan(py, {"thrustScale": skala}, True, True, cmds, {1500: (300.0, 0.0, 0.0)}, TOL)
    print(maks)


def test_lepas_landas_dari_tanah_dengan_kunci_thrust_dan_watchdog():
    py = SimConfig(noise=False, seed=0, thrust_scale=skala_tw(SimConfig()))
    cmds = []
    for k in range(4000):
        t = k * 1e-3
        if k % 20 or t > 3.0:                        # paket berhenti di t = 3 s: watchdog 0.5 s lalu 2 s
            cmds.append(None)
        elif t < 0.3:
            cmds.append([0.0, 0.0, 0.0, 30000])      # thrust > 0 sebelum throttle 0: harus tetap terkunci
        elif t < 0.5:
            cmds.append([0.0, 0.0, 0.0, 0])
        else:
            cmds.append([0.0, 0.0, 0.0, 36000])
    _bandingkan(py, {"thrustScale": skala_tw(SimConfig())}, False, False, cmds, {}, TOL)


def test_remap_bawaan_dan_kompensasi_baterai_baterai_menurun():
    fw = FirmwareConfig(remap=AxisRemap.FIRMWARE_DEFAULT, bat_comp=True)
    py = SimConfig(noise=False, seed=0, fw=fw, v_ocv=None, thrust_scale=1.6)
    cmds = [[0.0, 0.0, 0.0, 40000] if k % 20 == 0 else None for k in range(600)]
    stock = {"perm": list(AxisRemap.FIRMWARE_DEFAULT.perm), "sign": list(AxisRemap.FIRMWARE_DEFAULT.sign)}
    _bandingkan(py, {"thrustScale": 1.6, "remap": stock, "batComp": True, "vOcv": None}, True, True, cmds, {}, TOL)


def test_cek_analitik_dan_aturan_live_di_js():
    """web/tests/check_drone.mjs: jatuh bebas, trim hover, motor tunak, kunci thrust, bantuan ketinggian, tabrakan."""
    r = subprocess.run([NODE, str(RUNNER.parent / "check_drone.mjs")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_halaman_satu_file_lengkap(tmp_path):
    """build.py menyisipkan semua kode dan data; tidak ada penanda tersisa dan tidak ada sumber dari internet."""
    import sys
    sys.path.insert(0, str(RUNNER.parents[1]))
    import build
    build.OUT = tmp_path / "drone_sim.html"
    h = build.build().read_text(encoding="utf-8")
    assert "/*__" not in h and 'src="http' not in h and "cdn." not in h
    assert 'id="drone-data"' in h and "DroneSim" in h and "SimScene" in h and "SimPlot" in h


def test_remap_pcb_sama():
    with DATA.open(encoding="utf-8") as f:
        d = json.load(f)
    r = analytic_remap()
    assert d["imu"]["remap_pcb"] == {"perm": list(r.perm), "sign": list(r.sign)}
