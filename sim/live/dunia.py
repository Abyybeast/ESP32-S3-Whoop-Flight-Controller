"""Dunia latihan: ruangan dalam, gerbang, tabrakan, dan penghitung gerbang.

Kerangka dunia: z atas, m. Ruangan x, y di [-L/2, L/2], z di [0, H]. Lantai tidak dianggap
tabrakan (ditangani tanah plant). Drone dibungkus bola R_DRONE (frame 82 mm).
Gerbang berdiri di lantai: dua tiang tegak dari lantai sampai sisi atas bukaan, palang atas,
dan palang bawah; `arah` = sumbu normal bidang gerbang ("x" atau "y").
"""
from __future__ import annotations

import math
from dataclasses import dataclass

R_DRONE = 0.06


@dataclass(frozen=True)
class Gerbang:
    pusat: tuple
    arah: str                 # "x" atau "y"
    lebar: float = 0.6
    tinggi: float = 0.6
    r_tiang: float = 0.02


GERBANG_BAWAAN = (Gerbang((1.5, 0.0, 1.0), "x"), Gerbang((0.0, 1.5, 0.8), "y"), Gerbang((-1.5, -1.0, 1.2), "x"))


@dataclass(frozen=True)
class Ruang:
    ukuran: tuple = (6.0, 6.0, 3.0)
    gerbang: tuple = GERBANG_BAWAAN


def _seg_dist(p, a, b) -> float:
    ax, ay, az = a
    bx, by, bz = b
    dx, dy, dz = bx - ax, by - ay, bz - az
    L2 = dx * dx + dy * dy + dz * dz
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy + (p[2] - az) * dz) / L2))
    cx, cy, cz = ax + t * dx, ay + t * dy, az + t * dz
    return math.sqrt((p[0] - cx) ** 2 + (p[1] - cy) ** 2 + (p[2] - cz) ** 2)


def _segmen(g: Gerbang) -> list:
    """Segmen bingkai gerbang dalam koordinat dunia."""
    cx, cy, cz = g.pusat
    u = g.lebar / 2 + g.r_tiang           # sumbu tiang di tepi bukaan + jari-jari
    top, bot = cz + g.tinggi / 2 + g.r_tiang, cz - g.tinggi / 2 - g.r_tiang

    def P(s, z):                          # s = posisi lateral di bidang gerbang
        return (cx, cy + s, z) if g.arah == "x" else (cx + s, cy, z)

    return [(P(-u, 0.0), P(-u, top)), (P(u, 0.0), P(u, top)), (P(-u, top), P(u, top)), (P(-u, bot), P(u, bot))]


def tabrakan(ruang: Ruang, pos) -> str | None:
    L, W, H = ruang.ukuran
    x, y, z = pos
    if abs(x) + R_DRONE > L / 2 or abs(y) + R_DRONE > W / 2:
        return "dinding"
    if z + R_DRONE > H:
        return "plafon"
    for g in ruang.gerbang:
        for a, b in _segmen(g):
            if _seg_dist(pos, a, b) < R_DRONE + g.r_tiang:
                return "gerbang"
    return None


def lewat_gerbang(ruang: Ruang, pos_lama, pos_baru) -> int | None:
    """Indeks gerbang yang bidangnya dilintasi di dalam bukaan (jarak ke bingkai >= R_DRONE)."""
    for i, g in enumerate(ruang.gerbang):
        n = 0 if g.arah == "x" else 1
        lat = 1 if g.arah == "x" else 0
        c = g.pusat[n]
        d0, d1 = pos_lama[n] - c, pos_baru[n] - c
        if d0 == d1 or d0 * d1 > 0:          # tidak melintasi bidang (atau diam di bidang)
            continue
        f = d0 / (d0 - d1)
        p = [pos_lama[k] + f * (pos_baru[k] - pos_lama[k]) for k in range(3)]
        if abs(p[lat] - g.pusat[lat]) <= g.lebar / 2 - R_DRONE and abs(p[2] - g.pusat[2]) <= g.tinggi / 2 - R_DRONE:
            return i
    return None


def ruang_ke_dict(ruang: Ruang) -> dict:
    return {"ukuran": [float(v) for v in ruang.ukuran], "r_drone": R_DRONE,
            "gerbang": [{"pusat": [float(v) for v in g.pusat], "arah": g.arah, "lebar": g.lebar, "tinggi": g.tinggi,
                         "r_tiang": g.r_tiang} for g in ruang.gerbang]}
