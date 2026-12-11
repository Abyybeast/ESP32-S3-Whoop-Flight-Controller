"""Build web/drone_sim.html: one self-contained page (no Python, no internet) with the whole flight simulator.

    D:\\Anaconda\\python.exe web\\build.py            export data from the CAD/PCB/firmware sources, then build
    D:\\Anaconda\\python.exe web\\build.py --no-export  reuse web/data/drone_data.json

Each /*__X__*/ marker in page_drone.html is replaced by a file's text; "</" inside inlined code and data is escaped
so it cannot close the <script> element early.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parent
LIVE = WEB.parent / "live" / "static"
OUT = WEB / "drone_sim.html"
PARTS = {
    "/*__THREE__*/": LIVE / "vendor" / "three" / "three.min.js",
    "/*__ORBIT__*/": LIVE / "vendor" / "three" / "OrbitControls.js",
    "/*__UTIL__*/": LIVE / "js" / "util.js",
    "/*__SCENE__*/": LIVE / "js" / "scene.js",
    "/*__INPUT__*/": LIVE / "js" / "input.js",
    "/*__CORE__*/": WEB / "lib" / "sim-core.js",
    "/*__PLOT__*/": WEB / "lib" / "plot.js",
    "/*__MODEL__*/": WEB / "drone_model.js",
    "/*__APP__*/": WEB / "app_drone.js",
}


def build() -> Path:
    page = (WEB / "page_drone.html").read_text(encoding="utf-8")
    css = (WEB / "lib" / "figure.css").read_text(encoding="utf-8") + "\n" + (WEB / "drone.css").read_text(encoding="utf-8")
    page = page.replace("/*__CSS__*/", css)
    for marker, path in PARTS.items():
        if marker not in page:
            raise ValueError(f"marker {marker} missing from page_drone.html")
        page = page.replace(marker, path.read_text(encoding="utf-8").replace("</script", "<\\/script"))
    data = (WEB / "data" / "drone_data.json").read_text(encoding="utf-8").replace("</", "<\\/")
    page = page.replace("/*__DATA__*/", data)
    if "/*__" in page:
        raise ValueError("an unreplaced marker is left in the page")
    OUT.write_text(page, encoding="utf-8")
    return OUT


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--no-export", action="store_true")
    a = ap.parse_args()
    if not a.no_export:
        sys.path.insert(0, str(WEB))
        from export_data import export
        export()
    p = build()
    print(f"{p}: {p.stat().st_size / 1024:.0f} KB")
