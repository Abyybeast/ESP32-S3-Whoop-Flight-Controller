"""Kasus golden: keluaran run() direkam SEBELUM refactor simulator terbang (RENCANA_TERBANG Task 1).

Rekam ulang hanya kalau perubahan perilaku memang disengaja:
    D:\\Anaconda\\python.exe -c "from tests.golden_cases import save_golden; save_golden()"
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from aero import Gust, Wind
from simulate import Scenario, SimConfig, run

DATA = Path(__file__).resolve().parent / "data"
GOLDEN = DATA / "golden_run.npz"
KEYS = ("pos", "euler_true", "euler_est", "duty", "v_bus", "control")


def _hover(t, o):
    return 0.0, 0.0, 0.0, None


CASES = [
    ("hover", Scenario("golden_hover", 1.0, _hover), SimConfig(thrust_scale=1.6)),
    ("gangguan", Scenario("golden_gangguan", 1.0, _hover, impulses=((0.4, (100.0, 0.0, 0.0)),),
                          wind=Wind(gusts=(Gust(0.2, 0.5, (2.0, 1.0, 0.0)),))), SimConfig(thrust_scale=1.6)),
    ("tanah", Scenario("golden_tanah", 1.0, _hover, start_in_air=False), SimConfig(thrust_scale=1.6, extra_delay_ms=2)),
]


def save_golden(path: Path = GOLDEN) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    arrays = {}
    for name, sc, cfg in CASES:
        r = run(sc, cfg)
        for k in KEYS:
            arrays[f"{name}__{k}"] = getattr(r, k)
    np.savez(path, **arrays)
