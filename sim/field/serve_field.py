"""Local HTTPS server for the field test, so a phone can be the controller WITH its tilt sensor.

Why: inside Claude the page runs in an embedded frame and iOS gives it no motion sensor. Served from your
laptop as a normal https page, the phone's browser asks "Allow motion & orientation" and tilt works.

Run from D:\\drone\\sim\\field (standard library only, no pip install):
    D:\\Anaconda\\python.exe serve_field.py            (port 8443)
Then:
    laptop:  https://localhost:8443
    phone:   https://<laptop IP>:8443   (same WiFi; accept the certificate warning once)
On the laptop click "Pair a phone to this screen", on the phone "Use this device as the controller", type the code.

The certificate is self-signed and made once in sim/field/cert/ with the `cryptography` package (in Anaconda)
or, if that is missing, the `openssl` command (Git for Windows ships one). Windows Firewall asks once.
The server only serves field_test.html and relays controller messages between pages with the same code.
"""
from __future__ import annotations

import argparse
import base64
import datetime
import hashlib
import http.server
import ipaddress
import json
import shutil
import socket
import ssl
import struct
import subprocess
import threading
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
PAGE = HERE / "field_test.html"
CERT_DIR = HERE / "cert"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

ROOMS: dict[str, set] = {}
LOCK = threading.Lock()


def lan_ips() -> list[str]:
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))          # no packet is sent; picks the outgoing interface
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(i for i in ips if not i.startswith("127."))


def make_cert(ips: list[str]) -> tuple[Path, Path]:
    CERT_DIR.mkdir(exist_ok=True)
    crt, key = CERT_DIR / "field.crt", CERT_DIR / "field.key"
    names = json.dumps(sorted(ips))
    stamp = CERT_DIR / "ips.json"
    if crt.exists() and key.exists() and stamp.exists() and stamp.read_text() == names:
        return crt, key
    try:
        from cryptography import x509
        from cryptography.hazmat.primitives import hashes, serialization
        from cryptography.hazmat.primitives.asymmetric import rsa
        from cryptography.x509.oid import NameOID

        k = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "drone field test")])
        san = [x509.DNSName("localhost"), x509.IPAddress(ipaddress.ip_address("127.0.0.1"))]
        san += [x509.IPAddress(ipaddress.ip_address(i)) for i in ips]
        now = datetime.datetime.now(datetime.timezone.utc)
        c = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(k.public_key())
             .serial_number(x509.random_serial_number()).not_valid_before(now - datetime.timedelta(days=1))
             .not_valid_after(now + datetime.timedelta(days=825))
             .add_extension(x509.SubjectAlternativeName(san), critical=False).sign(k, hashes.SHA256()))
        key.write_bytes(k.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.TraditionalOpenSSL,
                                        serialization.NoEncryption()))
        crt.write_bytes(c.public_bytes(serialization.Encoding.PEM))
    except ImportError:
        exe = shutil.which("openssl") or next((p for p in (r"C:\Program Files\Git\usr\bin\openssl.exe",
                                                           r"C:\Program Files\Git\mingw64\bin\openssl.exe") if Path(p).exists()), None)
        if not exe:
            raise SystemExit("Need the 'cryptography' package (Anaconda has it) or the openssl command to make a certificate.")
        san = ",".join(["DNS:localhost", "IP:127.0.0.1"] + [f"IP:{i}" for i in ips])
        subprocess.run([exe, "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "825", "-subj", "/CN=drone field test",
                        "-addext", f"subjectAltName={san}", "-keyout", str(key), "-out", str(crt)], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    stamp.write_text(names)
    return crt, key


# ---------------------------------------------------------------- minimal WebSocket (RFC 6455, text frames)
def ws_send(sock, text: str) -> None:
    data = text.encode("utf-8")
    n = len(data)
    head = bytes([0x81]) + (bytes([n]) if n < 126 else bytes([126]) + struct.pack(">H", n) if n < 65536
                            else bytes([127]) + struct.pack(">Q", n))
    sock.sendall(head + data)


def ws_recv(rfile) -> str | None:
    """One message; None on close. Control frames: ping is answered by the caller, pong ignored."""
    while True:
        h = rfile.read(2)
        if len(h) < 2:
            return None
        op, ln = h[0] & 0x0F, h[1] & 0x7F
        if ln == 126:
            ln = struct.unpack(">H", rfile.read(2))[0]
        elif ln == 127:
            ln = struct.unpack(">Q", rfile.read(8))[0]
        if ln > 65536:
            return None
        mask = rfile.read(4) if h[1] & 0x80 else b"\0\0\0\0"
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(rfile.read(ln)))
        if op == 0x8:
            return None
        if op == 0x1:
            return payload.decode("utf-8", "replace")
        # 0x9 ping / 0xA pong / binary: ignored (browsers do not ping)


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):            # quiet; errors still print
        pass

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/ws" and self.headers.get("Upgrade", "").lower() == "websocket":
            return self.websocket(parse_qs(u.query).get("code", [""])[0])
        if u.path in ("/", "/index.html", "/field_test.html"):
            if not PAGE.exists():
                self.send_error(500, "field_test.html missing: run python build.py first")
                return
            body = PAGE.read_bytes().replace(b"/*__RELAY__*/", b'window.FIELD_RELAY="ws";', 1)
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)

    def websocket(self, code: str):
        if not (code.isdigit() and len(code) == 4):
            self.send_error(400, "code must be 4 digits")
            return
        accept = base64.b64encode(hashlib.sha1((self.headers["Sec-WebSocket-Key"] + WS_GUID).encode()).digest()).decode()
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.wfile.flush()
        sock, peer = self.connection, {"lock": threading.Lock()}
        peer["sock"] = sock
        with LOCK:
            ROOMS.setdefault(code, set()).add(id(peer))
            PEERS[id(peer)] = peer
        try:
            while True:
                msg = ws_recv(self.rfile)
                if msg is None:
                    break
                if len(msg) > 4096:
                    continue
                with LOCK:
                    others = [PEERS[i] for i in ROOMS.get(code, ()) if i != id(peer) and i in PEERS]
                for o in others:
                    try:
                        with o["lock"]:
                            ws_send(o["sock"], msg)
                    except OSError:
                        pass
        except (OSError, ValueError):
            pass
        finally:
            with LOCK:
                ROOMS.get(code, set()).discard(id(peer))
                PEERS.pop(id(peer), None)
            self.close_connection = True


PEERS: dict[int, dict] = {}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8443)
    ap.add_argument("--http", action="store_true", help="plain http (laptop only: phones need https for the tilt sensor)")
    a = ap.parse_args()
    ips = lan_ips()
    srv = http.server.ThreadingHTTPServer(("0.0.0.0", a.port), Handler)
    srv.daemon_threads = True
    scheme = "http"
    if not a.http:
        crt, key = make_cert(ips)
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(crt, key)
        srv.socket = ctx.wrap_socket(srv.socket, server_side=True)
        scheme = "https"
    print(f"Field test server ({scheme}) on port {a.port}")
    print(f"  laptop: {scheme}://localhost:{a.port}")
    for i in ips:
        print(f"  phone:  {scheme}://{i}:{a.port}   (same WiFi)")
    if scheme == "https":
        print("  The certificate is self-signed: accept the warning once on each device.")
    print("Ctrl+C to stop.")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
