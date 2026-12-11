"""Server simulator terbang: HTTP + WebSocket (tornado) + thread simulasi real-time.

Jalankan dari D:\\drone\\sim:
    D:\\Anaconda\\python.exe live\\server.py            (lalu buka http://localhost:8765)
HP di WiFi yang sama: http://<IP-PC>:8765/hp  (Windows Firewall akan meminta izin sekali).

Protokol WS (JSON):
  klien -> server: input {stik, sumber} | event {nama, ...} | setelan {...} | rekam {aksi} | demo {nama}
  server -> klien: init (saat terhubung) | state (60 Hz) | pesan {teks} | replay {rekaman}
"""
from __future__ import annotations

import argparse
import json
import logging
import socket
import sys
import threading
import time
import traceback
from dataclasses import asdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
if str(SIM) not in sys.path:
    sys.path.insert(0, str(SIM))

import tornado.ioloop  # noqa: E402
import tornado.web  # noqa: E402
import tornado.websocket  # noqa: E402

from live.dunia import ruang_ke_dict  # noqa: E402
from live.kendali import Stik  # noqa: E402
from live.mesh import mesh_payload  # noqa: E402
from live.sesi import LiveSession, Pacer  # noqa: E402

STATIC = HERE / "static"
REKAMAN = HERE / "rekaman"
LOG = logging.getLogger("sim.live")
STIK_KUNCI = ("roll", "pitch", "yaw", "throttle")


class SimThread(threading.Thread):
    """Memajukan sesi mengikuti jam dinding. Exception tidak mematikan thread: sesi di-reset."""

    def __init__(self, sesi: LiveSession, pacer: Pacer, lock: threading.Lock | None = None):
        super().__init__(daemon=True, name="sim")
        self.sesi, self.pacer = sesi, pacer
        self.lock = lock or threading.Lock()
        self._berhenti = threading.Event()

    def run(self) -> None:
        while not self._berhenti.is_set():
            st = self.sesi.setelan
            dt = self.pacer.dt_sim(0.0 if st.jeda else st.kecepatan)
            try:
                with self.lock:
                    if dt > 0:
                        self.sesi.maju(dt)
                    self.sesi.lambat = self.pacer.lambat if not st.jeda else 1.0
            except Exception:  # noqa: BLE001 - simulasi tidak boleh mematikan server
                LOG.error("simulasi error, sesi di-reset:\n%s", traceback.format_exc())
                with self.lock:
                    self.sesi.event("reset")
                    self.sesi._psn("simulation error, session reset (see the server log)")
            time.sleep(0.002)

    def stop(self) -> None:
        self._berhenti.set()
        self.join(timeout=2.0)


class _Base(tornado.web.RequestHandler):
    @property
    def sim(self) -> dict:
        return self.application.settings["sim"]


class StatikHandler(tornado.web.StaticFileHandler):
    """File statis selalu divalidasi ulang (ETag), supaya JS/CSS yang baru diedit tidak tertahan cache browser."""

    def set_extra_headers(self, path):
        self.set_header("Cache-Control", "no-cache")


class HalamanHandler(_Base):
    def initialize(self, nama: str):
        self.nama = nama

    def get(self):
        self.set_header("Content-Type", "text/html; charset=utf-8")
        self.set_header("Cache-Control", "no-cache")
        self.write((self.sim["static_dir"] / self.nama).read_bytes())


class MeshHandler(_Base):
    def get(self):
        if self.sim.get("mesh_json") is None:
            self.sim["mesh_json"] = json.dumps(mesh_payload())
        self.set_header("Content-Type", "application/json")
        self.write(self.sim["mesh_json"])


class EksporHandler(_Base):
    def post(self):
        sesi: LiveSession = self.sim["sesi"]
        rek = sesi.rekaman_terakhir
        if not rek or not rek.get("frames"):
            self.set_status(400)
            self.write("no recording yet: press Record, fly, then Stop recording")
            return
        try:
            from live.ekspor import ekspor_file, html_replay  # noqa: F401
        except ImportError:
            self.set_status(501)
            self.write("replay export is not available")
            return
        path = ekspor_file(rek, json.loads(self.sim.get("mesh_json") or json.dumps(mesh_payload())), self.sim["rekaman_dir"])
        self.set_header("Content-Type", "text/html; charset=utf-8")
        self.set_header("Content-Disposition", f'attachment; filename="{path.name}"')
        self.write(path.read_bytes())


class WSHandler(tornado.websocket.WebSocketHandler):
    def check_origin(self, origin):            # dipakai di LAN rumah (HP); tidak ada data rahasia
        return True

    @property
    def sim(self) -> dict:
        return self.application.settings["sim"]

    def open(self):
        self.sim["clients"].add(self)
        sesi: LiveSession = self.sim["sesi"]
        with self.sim["lock"]:
            init = {"type": "init", "mesh_url": "/mesh", "ruang": ruang_ke_dict(sesi.ruang),
                    "batas": asdict(sesi.setelan.batas), "setelan": asdict(sesi.setelan)}
        self.write_message(json.dumps(init))

    def on_close(self):
        self.sim["clients"].discard(self)

    def _pesan(self, teks: str) -> None:
        self.write_message(json.dumps({"type": "pesan", "teks": teks}))

    def on_message(self, message):
        sesi: LiveSession = self.sim["sesi"]
        try:
            m = json.loads(message)
            typ = m.get("type")
            with self.sim["lock"]:
                if typ == "input":
                    s = m.get("stik", {})
                    sesi.masukan(Stik(**{k: float(s.get(k, 0.0)) for k in STIK_KUNCI}), str(m.get("sumber", "?")),
                                 time.perf_counter())
                elif typ == "event":
                    p = {k: v for k, v in m.items() if k not in ("type", "nama")}
                    sesi.event(m["nama"], **p)
                elif typ == "setelan":
                    kw = {k: v for k, v in m.items() if k != "type"}
                    for n in sesi.ubah_setelan(**kw):
                        self._pesan(n)
                elif typ == "rekam":
                    if m.get("aksi") == "mulai":
                        sesi.mulai_rekam()
                    else:
                        rek = sesi.berhenti_rekam()
                        self._simpan(rek)
                elif typ == "demo":
                    from live.demo import DEMO
                    nama = str(m.get("nama"))
                    if nama not in DEMO:
                        raise ValueError(f"unknown demo: {nama}")
                    tornado.ioloop.IOLoop.current().spawn_callback(self._demo, nama)
                else:
                    raise ValueError(f"unknown message type: {typ}")
        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as e:
            self._pesan(f"command rejected: {e}")

    def _simpan(self, rek: dict) -> None:
        try:
            from live.ekspor import simpan_rekaman
        except ImportError:
            return
        p = simpan_rekaman(rek, self.sim["rekaman_dir"])
        self._pesan(f"recording saved: {p.name}")

    async def _demo(self, nama: str) -> None:
        """Demo dijalankan di thread executor (beberapa detik) supaya WebSocket dan siaran state tetap lancar.
        Rekamannya jadi rekaman terakhir, sehingga tombol Ekspor replay bisa langsung dipakai."""
        from live.demo import buat_demo
        try:
            rek = await tornado.ioloop.IOLoop.current().run_in_executor(None, buat_demo, nama)
        except Exception as e:  # noqa: BLE001
            LOG.error("demo gagal:\n%s", traceback.format_exc())
            self._pesan(f"demo failed: {e}")
            return
        with self.sim["lock"]:
            self.sim["sesi"].rekaman_terakhir = rek
        try:
            self.write_message(json.dumps({"type": "replay", "rekaman": rek}))
        except tornado.websocket.WebSocketClosedError:
            pass


def make_app(sesi: LiveSession, jalankan_thread: bool = True, static_dir: Path = STATIC,
             rekaman_dir: Path = REKAMAN) -> tornado.web.Application:
    lock = threading.Lock()
    sim = {"sesi": sesi, "lock": lock, "clients": set(), "static_dir": Path(static_dir),
           "rekaman_dir": Path(rekaman_dir), "mesh_json": None}
    app = tornado.web.Application([
        (r"/", HalamanHandler, {"nama": "viewer.html"}),
        (r"/hp", HalamanHandler, {"nama": "hp.html"}),
        (r"/static/(.*)", StatikHandler, {"path": str(static_dir)}),
        (r"/mesh", MeshHandler),
        (r"/ekspor", EksporHandler),
        (r"/ws", WSHandler),
    ], sim=sim, static_hash_cache=False)      # ETag dihitung ulang: file JS/CSS yang diedit langsung terbaca

    def siar():
        if not sim["clients"]:
            return
        with lock:
            msg = json.dumps({"type": "state", **sesi.snapshot()})
        for c in list(sim["clients"]):
            try:
                c.write_message(msg)
            except tornado.websocket.WebSocketClosedError:
                sim["clients"].discard(c)

    app.siar = tornado.ioloop.PeriodicCallback(siar, 1000.0 / 60.0)
    app.siar.start()
    app.sim_thread = None
    if jalankan_thread:
        app.sim_thread = SimThread(sesi, Pacer(), lock)
        app.sim_thread.start()
    return app


def _ip_lan() -> list[str]:
    try:
        return [ip for ip in socket.gethostbyname_ex(socket.gethostname())[2] if not ip.startswith("127.")]
    except OSError:
        return []


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Simulator terbang drone (real-time)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="0.0.0.0")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    print("preparing the session (gyro calibration) ...", flush=True)
    sesi = LiveSession()
    app = make_app(sesi)
    app.listen(a.port, a.host)
    print(f"open on this PC : http://localhost:{a.port}", flush=True)
    for ip in _ip_lan():
        print(f"open on a phone : http://{ip}:{a.port}/hp   (same WiFi)", flush=True)
    print("Ctrl+C to stop.", flush=True)
    try:
        tornado.ioloop.IOLoop.current().start()
    except KeyboardInterrupt:
        pass
    finally:
        if app.sim_thread:
            app.sim_thread.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
