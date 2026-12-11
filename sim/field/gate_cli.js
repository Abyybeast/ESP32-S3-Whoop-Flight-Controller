// Writes preflight.json for every variant: node gate_cli.js (run from sim/field)
const path = require("path"), fs = require("fs");
const D = require(path.join(__dirname, "..", "web", "drone_model.js"));
const data = JSON.parse(fs.readFileSync(path.join(__dirname, "..", "web", "data", "drone_data.json"), "utf8"));
const G = require(path.join(__dirname, "gate.js"));
const out = {};
for (const v of G.VARIANTS) {
  const g = G.preflight(D, data, v.id);
  out[v.id] = { variant: v, mass_g: +g.mass_g.toFixed(2), v_ocv_min_hover: g.vStar, counts: g.counts, findings: g.findings, not_checked: g.notChecked };
  console.log(`${v.id}: ${JSON.stringify(g.counts)}  ${g.findings.filter((f) => f.verdict === "fail" || f.verdict === "marginal").map((f) => f.id + " " + f.verdict).join(", ")}`);
}
fs.writeFileSync(path.join(__dirname, "preflight.json"), JSON.stringify(out, null, 1));
