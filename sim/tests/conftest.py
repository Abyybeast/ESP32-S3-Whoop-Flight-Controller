"""Konfigurasi pytest untuk simulator: folder sim/ masuk sys.path, marker `slow` terdaftar."""
import sys
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: tes lambat (OpenSCAD, simulasi panjang)")
