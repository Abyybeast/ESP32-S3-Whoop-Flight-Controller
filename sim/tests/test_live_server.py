import asyncio
import json
import time

import pytest
from tornado.testing import AsyncHTTPTestCase, gen_test
from tornado.websocket import websocket_connect

from live.server import SimThread, make_app
from live.sesi import LiveSession, Pacer


async def baca_sampai(ws, cocok, maks=20):
    for _ in range(maks):
        m = json.loads(await ws.read_message())
        if cocok(m):
            return m
    return None


class TesServer(AsyncHTTPTestCase):
    def get_app(self):
        self.sesi = LiveSession()
        return make_app(self.sesi, jalankan_thread=False)

    def ws_url(self):
        return self.get_url("/ws").replace("http", "ws")

    def test_halaman_dan_mesh(self):
        assert b'id="tampilan"' in self.fetch("/").body and b'id="tampilan"' in self.fetch("/hp").body
        assert len(json.loads(self.fetch("/mesh").body)["motor"]) == 4

    def test_statik_selalu_divalidasi_ulang(self):
        r = self.fetch("/static/js/hud.js")
        assert r.code == 200 and r.headers["Cache-Control"] == "no-cache" and r.headers.get("Etag")
        assert self.fetch("/static/css/figure.css").code == 200

    @gen_test
    async def test_ws_init_input_state(self):
        ws = await websocket_connect(self.ws_url())
        init = json.loads(await ws.read_message())
        assert init["type"] == "init" and init["mesh_url"] == "/mesh" and len(init["ruang"]["gerbang"]) == 3
        ws.write_message(json.dumps({"type": "input", "stik": {"throttle": 0.0}, "sumber": "uji"}))
        await asyncio.sleep(0.05)
        self.sesi.maju(0.05)
        m = await baca_sampai(ws, lambda m: m["type"] == "state" and m["sumber"] == "uji")
        assert m is not None and "banner" in m

    @gen_test
    async def test_ws_perintah_salah_tidak_mematikan(self):
        ws = await websocket_connect(self.ws_url())
        await ws.read_message()
        ws.write_message(json.dumps({"type": "setelan", "tidak_ada": 1}))
        m = await baca_sampai(ws, lambda m: m["type"] == "pesan")
        assert m is not None and "rejected" in m["teks"]
        ws.write_message("bukan json")
        m = await baca_sampai(ws, lambda m: m["type"] == "pesan")
        assert m is not None and "rejected" in m["teks"]

    def test_ekspor_tanpa_rekaman(self):
        r = self.fetch("/ekspor", method="POST", body="")
        assert r.code == 400 and "no recording yet" in r.body.decode()

    @pytest.mark.slow
    def test_simthread_real_time(self):                       # DESAIN_TERBANG 7.7: tertinggal <= 5%
        th = SimThread(self.sesi, Pacer())
        t0 = self.sesi.snapshot()["t"]
        th.start()
        time.sleep(2.0)
        th.stop()
        assert self.sesi.snapshot()["t"] - t0 >= 1.9

    @gen_test
    async def test_ws_tetap_hidup_setelah_jatuh(self):
        ws = await websocket_connect(self.ws_url())
        await ws.read_message()
        ws.write_message(json.dumps({"type": "setelan", "remap": "bawaan"}))
        await asyncio.sleep(0.05)
        self.sesi.maju(3.0)
        m = json.loads(await ws.read_message())
        assert m["type"] in ("state", "pesan")


class TesServerDemo(AsyncHTTPTestCase):
    def get_app(self):
        self.sesi = LiveSession()
        return make_app(self.sesi, jalankan_thread=False, rekaman_dir=self.get_tmp())

    def get_tmp(self):
        import tempfile
        self._tmp = getattr(self, "_tmp", tempfile.mkdtemp())
        return self._tmp

    @pytest.mark.slow
    @gen_test(timeout=60)
    async def test_ws_demo_kirim_replay_dan_bisa_diekspor(self):
        ws = await websocket_connect(self.get_url("/ws").replace("http", "ws"))
        await ws.read_message()
        ws.write_message(json.dumps({"type": "demo", "nama": "hover"}))
        m = await baca_sampai(ws, lambda m: m["type"] == "replay", maks=2000)
        assert m is not None and len(m["rekaman"]["frames"]) > 30 and m["rekaman"]["meta"]["demo"] == "hover"
        r = await self.http_client.fetch(self.get_url("/ekspor"), method="POST", body="")
        assert r.code == 200 and b"/*__" not in r.body and b'id="rekaman"' in r.body
