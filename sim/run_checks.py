"""Jalankan cek kestabilan dan tulis laporan.

Pakai (dari D:\\drone\\sim):
    D:\\Anaconda\\python.exe run_checks.py               # semua cek -> hasil/laporan.md
    D:\\Anaconda\\python.exe run_checks.py hover margin  # sebagian (awalan check_ boleh dihilangkan)
    D:\\Anaconda\\python.exe run_checks.py --cepat       # durasi skenario setengah (hanya untuk uji)
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from checks import CHECKS, Ctx, run_one  # noqa: E402
from report import write_report  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Cek kestabilan simulasi drone")
    ap.add_argument("nama", nargs="*", help="cek yang dijalankan (default semua)")
    ap.add_argument("--cepat", action="store_true", help="durasi skenario setengah (hanya untuk uji)")
    ap.add_argument("--out", default=str(HERE / "hasil"))
    a = ap.parse_args(argv)
    names = [n if n.startswith("check_") else f"check_{n}" for n in a.nama] or list(CHECKS)
    unknown = [n for n in names if n not in CHECKS]
    if unknown:
        print("cek tidak dikenal:", ", ".join(unknown), "| tersedia:", ", ".join(CHECKS))
        return 2
    ctx = Ctx(Path(a.out), fast=a.cepat)
    results = []
    t_all = time.perf_counter()
    for n in names:
        t0 = time.perf_counter()
        r = run_one(n, ctx)
        results.append(r)
        print(f"[{r.status:<5}] {n:<22} {r.ringkasan}  ({time.perf_counter() - t0:.0f} s)", flush=True)
    p = write_report(results, ctx)
    print(f"laporan: {p}  (total {time.perf_counter() - t_all:.0f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
