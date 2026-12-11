import numpy as np
import pytest

from simulate import run
from tests.golden_cases import CASES, GOLDEN, KEYS


@pytest.mark.parametrize("nama,sc,cfg", CASES, ids=[c[0] for c in CASES])
def test_run_matches_golden(nama, sc, cfg):
    g, r = np.load(GOLDEN), run(sc, cfg)
    for k in KEYS:
        assert np.array_equal(getattr(r, k), g[f"{nama}__{k}"]), k
