"""Kontrak lintas bahasa: konversi sudut/kerangka di util.js harus cocok dengan Python."""
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from firmware.sensfusion6 import euler_from_quat

UTIL = Path(__file__).resolve().parents[1] / "live" / "static" / "js" / "util.js"
NODE = shutil.which("node")


@pytest.mark.skipif(NODE is None, reason="node tidak ada")
def test_rpy_fw_ke_quat_kebalikan_euler_from_quat():
    kasus = [(12.0, -7.0, 33.0), (-40.0, 25.0, -150.0), (5.0, 60.0, 10.0)]
    js = f"const U=require({json.dumps(str(UTIL))});console.log(JSON.stringify({json.dumps(kasus)}.map(c=>U.rpyFwKeQuat(...c))))"
    qs = json.loads(subprocess.run([NODE, "-e", js], capture_output=True, text=True, check=True).stdout)
    for (r, p, y), q in zip(kasus, qs):
        assert np.allclose(euler_from_quat(q), (r, p, y), atol=1e-6)
