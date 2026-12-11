"""Builds field_test.html (one self-contained page) and scene.json / preflight.json next to it.
Run from sim/field:  python build.py      (needs node for preflight.json; skipped with a note if missing)."""
import json, pathlib, subprocess, shutil

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
SRC = {
    "THREE": SIM / "live/static/vendor/three/three.min.js",
    "ORBIT": SIM / "live/static/vendor/three/OrbitControls.js",
    "UTIL": SIM / "live/static/js/util.js",
    "SCENE": SIM / "live/static/js/scene.js",
    "MODEL": SIM / "web/drone_model.js",
    "GATE": HERE / "gate.js",
    "APP": HERE / "app_field.js",
}
DATA = SIM / "web/data/drone_data.json"


def courses(room):
    """Courses of rising difficulty. Course 2 is the project's own practice room (live/dunia.py).
    Gate openings: 0.6 m (project) and 0.40 m; the drone is 96 mm across the prop tips, collision radius 0.06 m."""
    base = {"ukuran": room["ukuran"], "r_drone": room["r_drone"]}
    g = lambda p, arah: {"pusat": p, "arah": arah, "lebar": 0.40, "tinggi": 0.40, "r_tiang": 0.015}
    return [
        {"id": 1, "name": "Hover box: hold 0.5-1.2 m within 0.5 m of the start for 8 s, then land",
         "room": {**base, "gerbang": []}, "box": {"zmin": 0.5, "zmax": 1.2, "r": 0.5, "hold": 8.0}},
        {"id": 2, "name": "Project practice room: 3 gates 0.6 m (live/dunia.py), then land",
         "room": room},
        {"id": 3, "name": "Slalom: 5 gates 0.40 m in order, then land",
         "room": {**base, "gerbang": [g([1.0, 0.0, 0.6], "x"), g([2.0, 0.9, 0.9], "x"), g([1.0, 1.8, 1.1], "x"),
                                       g([-0.5, 1.8, 0.8], "x"), g([-1.5, 0.6, 0.6], "y")]}},
    ]


def main():
    data = json.loads(DATA.read_text(encoding="utf-8"))
    cs = courses(data["room"])
    page = (HERE / "page_field.html").read_text(encoding="utf-8")
    for k, p in SRC.items():
        page = page.replace(f"/*__{k}__*/", p.read_text(encoding="utf-8").replace("</script", "<\\/script"))
    page = page.replace("/*__DATA__*/", json.dumps(data, separators=(",", ":")).replace("<", "\\u003c"))
    page = page.replace("/*__COURSES__*/", json.dumps(cs))
    (HERE / "field_test.html").write_text(page, encoding="utf-8")
    (HERE / "scene.json").write_text(json.dumps({"units": "m", "courses": cs}, indent=1), encoding="utf-8")
    node = shutil.which("node")
    if node:
        subprocess.run([node, str(HERE / "gate_cli.js")], check=True, cwd=HERE)
    else:
        print("node not found: preflight.json not refreshed")
    print(f"field_test.html {len(page) / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
