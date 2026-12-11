// Runner for the cross-language contract test (tests/test_web_kontrak.py).
// stdin: { cfg, opts, cmds: [[roll, pitch, yawRate, thrust] | null, ...], impulses: { tick: [p, q, r] } }
// stdout: { trim, ticks: [{ pos, eulerTrue, eulerEst, duty, vBus, motorOmega }] } one entry per command.
const path = require("path");
const fs = require("fs");
const D = require(path.join(__dirname, "..", "drone_model.js"));
const data = JSON.parse(fs.readFileSync(path.join(__dirname, "..", "data", "drone_data.json"), "utf8"));
const inp = JSON.parse(fs.readFileSync(0, "utf8"));
const s = new D.SimSession(data, inp.cfg, inp.opts);
const out = { trim: s.trim, hover: s.hoverThrustRaw(), margin: D.thrustMargin(data, { params: inp.cfg.params || {} }), ticks: [] };
inp.cmds.forEach((cmd, k) => {
  if (inp.impulses && inp.impulses[k]) s.applyImpulse(inp.impulses[k]);
  const st = s.step(cmd);
  out.ticks.push({ pos: st.pos, eulerTrue: st.eulerTrue, eulerEst: st.eulerEst, duty: st.duty, vBus: st.vBus, motorOmega: st.motorOmega });
});
process.stdout.write(JSON.stringify(out));
