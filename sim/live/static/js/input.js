/* Masukan keyboard dan gamepad -> stik ternormalisasi, dikirim 50 Hz selama sumber aktif.
 * Keyboard aktif selama ada tombol ditekan atau throttle > 0 (supaya melayang tetap mengirim paket);
 * berhenti mengirim -> watchdog firmware yang bekerja, sama seperti HP yang putus. */
(function (root) {
  "use strict";
  const U = root.SimUtil;
  const ABAIKAN = new Set(["INPUT", "SELECT", "TEXTAREA", "BUTTON"]);
  const TOMBOL_KENDALI = new Set(["w", "a", "s", "d", "W", "A", "S", "D", " ", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"]);

  function buat(kirim, onTombolKhusus) {
    const tombol = new Set();
    let throttle = 0, tLama = performance.now(), stik = { roll: 0, pitch: 0, yaw: 0, throttle: 0 }, sumber = null;
    addEventListener("keydown", (e) => {
      if (ABAIKAN.has((e.target && e.target.tagName) || "")) return;
      if (TOMBOL_KENDALI.has(e.key)) { tombol.add(e.key); e.preventDefault(); }
      else if (onTombolKhusus) onTombolKhusus(e.key);
    });
    addEventListener("keyup", (e) => tombol.delete(e.key));
    addEventListener("blur", () => tombol.clear());

    function baca() {
      const now = performance.now(), dt = (now - tLama) / 1000;
      tLama = now;
      const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter((p) => p && p.axes.length >= 4) : [];
      if (pads.length) {
        const g = U.gamepadKeStik(pads[0].axes);
        const aktif = g.throttle > 0.02 || Math.abs(g.roll) + Math.abs(g.pitch) + Math.abs(g.yaw) > 0.05;
        if (aktif || sumber === "gamepad") { stik = g; sumber = aktif || g.throttle > 0.02 ? "gamepad" : null; return; }
      }
      const k = U.keyboardKeStik(tombol, throttle, dt);
      throttle = k.throttle;
      stik = k;
      sumber = tombol.size || throttle > 0 ? "keyboard" : null;
    }

    setInterval(() => {
      baca();
      if (sumber) kirim({ type: "input", stik, sumber });
    }, 20);

    return { stik: () => stik, sumber: () => sumber, nolkan: () => { throttle = 0; } };
  }

  root.SimInput = { buat };
})(typeof self !== "undefined" ? self : this);
