from live.dunia import GERBANG_BAWAAN, Gerbang, Ruang, lewat_gerbang, ruang_ke_dict, tabrakan


def test_dinding_plafon():
    r = Ruang()
    assert tabrakan(r, (2.95, 0, 1)) == "dinding" and tabrakan(r, (0, -2.97, 1)) == "dinding"
    assert tabrakan(r, (0, 0, 2.95)) == "plafon"
    assert tabrakan(r, (0, 0, 1)) is None and tabrakan(r, (0, 0, 0.01)) is None


def test_tiang_dan_bukaan():
    r = Ruang()
    assert tabrakan(r, (1.5, 0.0, 1.0)) is None and tabrakan(r, (1.5, 0.3, 1.0)) == "gerbang"
    assert tabrakan(r, (1.5, 0.0, 1.32)) == "gerbang"                       # palang atas


def test_gerbang_arah_y():
    r = Ruang(gerbang=(Gerbang((0.0, 1.5, 0.8), "y"),))
    assert tabrakan(r, (0.3, 1.5, 0.8)) == "gerbang" and lewat_gerbang(r, (0, 1.4, 0.8), (0, 1.6, 0.8)) == 0


def test_lewat_gerbang():
    r = Ruang()
    assert lewat_gerbang(r, (1.4, 0, 1.0), (1.6, 0, 1.0)) == 0
    assert lewat_gerbang(r, (1.6, 0, 1.0), (1.4, 0, 1.0)) == 0               # arah balik juga dihitung
    assert lewat_gerbang(r, (1.4, 0.5, 1.0), (1.6, 0.5, 1.0)) is None
    assert lewat_gerbang(r, (1.4, 0, 1.0), (1.45, 0, 1.0)) is None


def test_ruang_ke_dict():
    d = ruang_ke_dict(Ruang())
    assert d["ukuran"] == [6.0, 6.0, 3.0] and len(d["gerbang"]) == len(GERBANG_BAWAAN) and d["r_drone"] == 0.06
