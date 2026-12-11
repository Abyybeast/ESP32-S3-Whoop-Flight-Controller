import base64
import json

import numpy as np

from export_geom import load_geom
from live.mesh import mesh_payload
from physics import layout_from


def decode(p, nama):
    m = next(m for m in p["meshes"] if m["nama"] == nama)
    return np.frombuffer(base64.b64decode(m["posisi_b64"]), dtype="<f4")


def test_frame_bbox_kerangka_badan():
    p = mesh_payload()
    v = decode(p, "frame").reshape(-1, 3)
    assert np.allclose(v.min(0), [-0.04108, -0.04108, 0.0], atol=2e-5) and np.allclose(v.max(0)[2], 0.01109, atol=2e-5)
    assert len(v) % 3 == 0


def test_tray_di_bawah_dan_kamera_di_atas():
    p = mesh_payload()
    tray = decode(p, "tray").reshape(-1, 3)
    cam = decode(p, "cam_mount").reshape(-1, 3)
    assert abs(tray[:, 2].min() + 0.0092) < 2e-5 and abs(cam[:, 2].min() - 0.0038) < 2e-5


def test_motor_sesuai_layout():
    p = mesh_payload()
    lay = layout_from(load_geom())
    assert np.allclose([m["pos"] for m in p["motor"]], lay.pos_body_m) and [m["spin"] for m in p["motor"]] == [1, -1, 1, -1]


def test_kamera_fpv_di_depan():
    p = mesh_payload()
    k = p["kamera_fpv"]
    assert k["pos"][0] > 0.005 and k["tilt_deg"] == 20 and k["fov_deg"] == 120
    assert {b["nama"] for b in p["kotak"]} == {"fc", "baterai", "kamera"}
    assert abs(p["massa_kg"] - 0.03187) < 2e-4


def test_json_dan_ukuran():
    s = json.dumps(mesh_payload())
    assert len(s) < 3_000_000


def test_quat_dari_rot():
    import math
    from live.mesh import _quat_dari_rot
    assert np.allclose(_quat_dari_rot(np.eye(3)), [1, 0, 0, 0])
    c, s = math.cos(math.radians(40)), math.sin(math.radians(40))
    q = _quat_dari_rot(np.array([[1, 0, 0], [0, c, -s], [0, s, c]]))          # 40 derajat di sumbu x
    assert np.allclose(q, [math.cos(math.radians(20)), math.sin(math.radians(20)), 0, 0])
    q = _quat_dari_rot(np.diag([-1.0, -1.0, 1.0]))                               # 180 derajat di z
    assert np.allclose(np.abs(q), [0, 0, 0, 1])
