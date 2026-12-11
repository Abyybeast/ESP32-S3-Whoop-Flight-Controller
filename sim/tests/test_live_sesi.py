import json

from live.dunia import Gerbang, Ruang
from live.kendali import Stik
from live.sesi import LiveSession, Pacer, Setelan

WALL = 1000.0


def kirim(s, stik, detik, sumber="uji"):
    global WALL
    for _ in range(int(round(detik / 0.02))):
        WALL += 0.02
        s.masukan(stik, sumber, WALL)
        s.maju(0.02)


def sesi_hover(**setelan):
    s = LiveSession(Setelan(bantuan_ketinggian=True, **setelan))
    kirim(s, Stik(throttle=0.0), 0.1)
    kirim(s, Stik(throttle=0.2), 2.0)
    return s


def terbang_maju(s, detik):
    kirim(s, Stik(throttle=0.0), 0.1)
    kirim(s, Stik(pitch=0.4, throttle=0.2), detik)


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def test_hover_dengan_bantuan():
    s = sesi_hover()
    sn = s.snapshot()
    assert not s.jatuh and 0.3 < sn["pos"][2] < 0.7 and sn["watchdog"] == "normal"


def test_tanpa_masukan_diratakan_lalu_mati():
    s = sesi_hover()
    s.maju(0.6)
    assert s.snapshot()["watchdog"] == "diratakan"
    s.maju(1.6)
    sn = s.snapshot()
    assert sn["watchdog"] == "mati" and max(sn["duty"]) == 0


def test_kunci_thrust_setelah_watchdog():
    s = sesi_hover()
    s.maju(2.2)
    kirim(s, Stik(throttle=0.6), 0.2)
    assert max(s.snapshot()["duty"]) == 0 and any("throttle to 0" in p for p in s.snapshot()["pesan"])
    kirim(s, Stik(throttle=0.0), 0.1)
    kirim(s, Stik(throttle=0.6), 0.2)
    assert max(s.snapshot()["duty"]) > 0


def test_sumber_aktif():
    s = sesi_hover()
    s.masukan(Stik(), "gamepad", now_wall=WALL + 0.01)          # diam dari sumber lain
    assert s.snapshot()["sumber"] == "uji"
    s.masukan(Stik(roll=0.5, throttle=0.2), "gamepad", now_wall=WALL + 0.02)
    assert s.snapshot()["sumber"] == "gamepad"


def test_remap_bawaan_jatuh_tanpa_exception():
    s = sesi_hover(remap="bawaan")
    assert s.jatuh and "flipped" in s.snapshot()["alasan_jatuh"]


def test_tabrakan_dinding_jatuh():
    s = sesi_hover()
    kirim(s, Stik(roll=1.0, throttle=0.2), 4.0)
    assert s.jatuh and s.snapshot()["alasan_jatuh"] == "dinding"


def test_skor_gerbang():
    s = LiveSession(Setelan(bantuan_ketinggian=True), Ruang(gerbang=(Gerbang((0.8, 0, 0.5), "x"),)))
    terbang_maju(s, 3.0)
    assert s.skor == 1


def test_rekam_berhenti_batas():
    s = LiveSession(Setelan(bantuan_ketinggian=True), max_rekam_s=0.5)
    s.mulai_rekam()
    s.maju(1.0)
    sn = s.snapshot()
    assert not sn["rekam"] and any("limit" in p for p in sn["pesan"]) and len(s.rekaman_terakhir["frames"]) > 20


def test_pacer_batas_lag():
    c = FakeClock()
    p = Pacer(clock=c)
    p.dt_sim(1.0)
    c.t += 0.016
    assert abs(p.dt_sim(1.0) - 0.016) < 1e-12
    c.t += 0.016
    assert abs(p.dt_sim(0.5) - 0.008) < 1e-12
    c.t += 1.0
    assert p.dt_sim(1.0) == 0.05 and p.lambat < 1.0


def test_setelan_langsung_berlaku():
    s = sesi_hover()
    kt = s.sesi.plant.motors[1].kt
    s.ubah_setelan(motor_lemah=1, angin=(1.0, 0.0))
    s.maju(0.1)
    assert abs(s.sesi.plant.motors[1].kt - 0.9 * kt) < 1e-18 and abs(s.snapshot()["wind"][0] - 1.0) < 1e-9
    assert s.ubah_setelan(remap="bawaan") and s.snapshot()["kalibrasi"] is False


def test_snapshot_json_dan_banner():
    s = LiveSession()
    sn = json.loads(json.dumps(s.snapshot()))
    assert any("T/W 2.0" in b for b in sn["banner"]) and any("datasheet assumption" in b for b in sn["banner"])


def test_reset_tidak_langsung_terbang_dengan_throttle_lama():
    # firmware baru menyala: thrust terkunci sampai ada paket throttle 0 (seperti drone asli)
    s = LiveSession()
    kirim(s, Stik(throttle=0.0), 0.1)
    kirim(s, Stik(throttle=0.8), 1.0)
    s.event("reset")
    kirim(s, Stik(throttle=0.8), 1.0)
    sn = s.snapshot()
    assert sn["pos"][2] < 0.02 and max(sn["duty"]) == 0 and any("throttle to 0" in p for p in sn["pesan"])


def test_tabrakan_menghentikan_drone():
    s = LiveSession()
    kirim(s, Stik(throttle=0.0), 0.1)
    z_maks = 0.0
    for _ in range(150):                                   # throttle penuh sampai menabrak plafon
        kirim(s, Stik(throttle=1.0), 0.02)
        z_maks = max(z_maks, s.snapshot()["pos"][2])
    assert s.jatuh and s.snapshot()["alasan_jatuh"] == "plafon" and z_maks <= 3.0 - 0.06 + 0.01
