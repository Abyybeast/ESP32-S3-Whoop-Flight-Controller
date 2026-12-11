"""Rekaman -> file JSON, dan rekaman -> satu file HTML replay mandiri (tanpa Python/internet).

HTML dibuat dari static/replay_template.html: penanda /*__X__*/ diganti isi css/figure.css dan file JS
(three.js r147 UMD, OrbitControls, dan modul viewer yang SAMA dengan viewer live), lalu data rekaman + mesh ditaruh
di <script id="rekaman" type="application/json"> dengan "</" di-escape menjadi "<\\/".
"""
from __future__ import annotations

import datetime as _dt
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"
REKAMAN = HERE / "rekaman"
PENANDA = {
    "/*__CSS__*/": "css/figure.css",
    "/*__THREE__*/": "vendor/three/three.min.js",
    "/*__ORBIT__*/": "vendor/three/OrbitControls.js",
    "/*__UTIL__*/": "js/util.js",
    "/*__SCENE__*/": "js/scene.js",
    "/*__HUD__*/": "js/hud.js",
    "/*__GRAF__*/": "js/graf.js",
    "/*__REPLAY__*/": "js/replay.js",
    "/*__APP__*/": "js/app_replay.js",
}


def _js(rel: str) -> str:
    return (STATIC / rel).read_text(encoding="utf-8").replace("</script", "<\\/script")


def html_replay(rekaman: dict, mesh: dict) -> str:
    if not rekaman.get("frames"):
        raise ValueError("empty recording: no frames to play")
    h = (STATIC / "replay_template.html").read_text(encoding="utf-8")
    for penanda, rel in PENANDA.items():
        h = h.replace(penanda, _js(rel))
    data = json.dumps({**rekaman, "mesh": mesh}, separators=(",", ":"), ensure_ascii=False).replace("</", "<\\/")
    return h.replace("/*__DATA__*/", data)


def _stempel() -> str:
    return _dt.datetime.now().strftime("%Y%m%d-%H%M%S")


def simpan_rekaman(rekaman: dict, folder: Path = REKAMAN) -> Path:
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    p = folder / f"rekaman-{_stempel()}.json"
    p.write_text(json.dumps(rekaman, separators=(",", ":"), ensure_ascii=False), encoding="utf-8")
    return p


def ekspor_file(rekaman: dict, mesh: dict, folder: Path = REKAMAN) -> Path:
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    nama = rekaman.get("meta", {}).get("demo")
    p = folder / f"replay-{nama + '-' if nama else ''}{_stempel()}.html"
    p.write_text(html_replay(rekaman, mesh), encoding="utf-8")
    return p
