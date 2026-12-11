import uuid, json, math, os, sys
from design import parts

OUT = sys.argv[1]
U = lambda: str(uuid.uuid4())
CX, CY = 100.0, 100.0          # board centre
BW = BH = 29.0                 # board size (mm)  -- 65 mm whoop frame, 25.5 mm hole pattern
R_CORNER = 2.5
HOLE = 25.5 / 2                # hole offset from centre
HOLE_D = 1.6
THICK = 1.0

nets = sorted({n for p in parts for n in p["pins"].values() if n})
netid = {n: i + 1 for i, n in enumerate(nets)}


def f(v):
    return f"{round(v, 4):g}"


o = [f'(kicad_pcb (version 20240108) (generator "pcbnew") (generator_version "8.0")',
     f'(general (thickness {THICK}) (legacy_teardrops no))', '(paper "A4")',
     '(title_block (title "Mini Drone FC - ESP32-S3 Brushed 1S") (date "2026-11-28") (rev "A"))',
     '''(layers (0 "F.Cu" signal) (1 "In1.Cu" power) (2 "In2.Cu" power) (31 "B.Cu" signal)
 (32 "B.Adhes" user "B.Adhesive") (33 "F.Adhes" user "F.Adhesive") (34 "B.Paste" user) (35 "F.Paste" user)
 (36 "B.SilkS" user "B.Silkscreen") (37 "F.SilkS" user "F.Silkscreen") (38 "B.Mask" user) (39 "F.Mask" user)
 (40 "Dwgs.User" user "User.Drawings") (41 "Cmts.User" user "User.Comments") (42 "Eco1.User" user "User.Eco1")
 (43 "Eco2.User" user "User.Eco2") (44 "Edge.Cuts" user) (45 "Margin" user) (46 "B.CrtYd" user "B.Courtyard")
 (47 "F.CrtYd" user "F.Courtyard") (48 "B.Fab" user) (49 "F.Fab" user))''',
     '''(setup
 (stackup
  (layer "F.SilkS" (type "Top Silk Screen"))
  (layer "F.Paste" (type "Top Solder Paste"))
  (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
  (layer "F.Cu" (type "copper") (thickness 0.035))
  (layer "dielectric 1" (type "prepreg") (thickness 0.1) (material "FR4") (epsilon_r 4.05) (loss_tangent 0.02))
  (layer "In1.Cu" (type "copper") (thickness 0.0152))
  (layer "dielectric 2" (type "core") (thickness 0.6496) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
  (layer "In2.Cu" (type "copper") (thickness 0.0152))
  (layer "dielectric 3" (type "prepreg") (thickness 0.1) (material "FR4") (epsilon_r 4.05) (loss_tangent 0.02))
  (layer "B.Cu" (type "copper") (thickness 0.035))
  (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
  (layer "B.Paste" (type "Bottom Solder Paste"))
  (layer "B.SilkS" (type "Bottom Silk Screen"))
  (copper_finish "ENIG") (dielectric_constraints no))
 (pad_to_mask_clearance 0)
 (allow_soldermask_bridges_in_footprints no))''',
     '(net 0 "")']
# KiCad menamai net dari label di root sheet dengan awalan "/" (mis. "/GND").
# Nama di PCB, zona, dan pola netclass harus memakai awalan yang sama, kalau tidak
# net zona hilang (jadi <no net>) setelah Update PCB from Schematic.
NP = "/"
for n in nets:
    o.append(f'(net {netid[n]} "{NP}{n}")')

# ---- outline with rounded corners ----
x0, y0, x1, y1 = CX - BW / 2, CY - BH / 2, CX + BW / 2, CY + BH / 2
r = R_CORNER
segs = [((x0 + r, y0), (x1 - r, y0)), ((x1, y0 + r), (x1, y1 - r)),
        ((x1 - r, y1), (x0 + r, y1)), ((x0, y1 - r), (x0, y0 + r))]
for (a, b) in segs:
    o.append(f'(gr_line (start {f(a[0])} {f(a[1])}) (end {f(b[0])} {f(b[1])}) '
             f'(stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
k = r * (1 - 1 / math.sqrt(2))
corners = [((x1 - r, y0), (x1 - k, y0 + k), (x1, y0 + r)), ((x1, y1 - r), (x1 - k, y1 - k), (x1 - r, y1)),
           ((x0 + r, y1), (x0 + k, y1 - k), (x0, y1 - r)), ((x0, y0 + r), (x0 + k, y0 + k), (x0 + r, y0))]
for s, m, e in corners:
    o.append(f'(gr_arc (start {f(s[0])} {f(s[1])}) (mid {f(m[0])} {f(m[1])}) (end {f(e[0])} {f(e[1])}) '
             f'(stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
# mounting holes as Edge.Cuts circles (NPTH) - survive "Update PCB from Schematic"
for sx in (-1, 1):
    for sy in (-1, 1):
        hx, hy = CX + sx * HOLE, CY + sy * HOLE
        o.append(f'(gr_circle (center {f(hx)} {f(hy)}) (end {f(hx + HOLE_D / 2)} {f(hy)}) '
                 f'(stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "{U()}"))')
        # 0.6 mm copper keepout ring around each hole
        rr = HOLE_D / 2 + 0.6
        pts = " ".join(f"(xy {f(hx + rr * math.cos(t * math.pi / 8))} {f(hy + rr * math.sin(t * math.pi / 8))})"
                       for t in range(16))
        o.append(f'''(zone (net 0) (net_name "") (layers "*.Cu") (uuid "{U()}") (name "HOLE_KEEPOUT") (hatch edge 0.5)
 (connect_pads (clearance 0)) (min_thickness 0.25) (filled_areas_thickness no)
 (keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) (copperpour not_allowed) (footprints allowed))
 (fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts {pts})))''')

# silkscreen text / orientation marks
txt = [("FRONT ^", CX, y0 + 7.5, "F.SilkS"), ("ESP32-S3 WHOOP FC", CX, y1 - 1.2, "B.SilkS")]
for t, x, y, layer in txt:
    mirror = " (justify mirror)" if layer.startswith("B") else ""
    o.append(f'(gr_text "{t}" (at {f(x)} {f(y)} 0) (layer "{layer}") (uuid "{U()}") '
             f'(effects (font (size 0.8 0.8) (thickness 0.12)){mirror}))')

# antenna keepout: module antenna at front edge, all copper layers
ax0, ax1, ay0, ay1 = CX - 8.2, CX + 8.2, y0 - 0.5, y0 + 5.6
pts = f"(xy {f(ax0)} {f(ay0)}) (xy {f(ax1)} {f(ay0)}) (xy {f(ax1)} {f(ay1)}) (xy {f(ax0)} {f(ay1)})"
o.append(f'''(zone (net 0) (net_name "") (layers "*.Cu") (uuid "{U()}") (name "ANTENNA_KEEPOUT") (hatch edge 0.5)
 (connect_pads (clearance 0)) (min_thickness 0.25) (filled_areas_thickness no)
 (keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) (copperpour not_allowed) (footprints allowed))
 (fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts {pts})))''')

# copper pours: In1 = solid GND, In2 = VBAT, outer layers GND fill
m = 0.3
pts = (f"(xy {f(x0 + m)} {f(y0 + m)}) (xy {f(x1 - m)} {f(y0 + m)}) "
       f"(xy {f(x1 - m)} {f(y1 - m)}) (xy {f(x0 + m)} {f(y1 - m)})")
for net, layers, prio in [("GND", '"In1.Cu"', 0), ("VBAT", '"In2.Cu"', 0), ("GND", '"F.Cu" "B.Cu"', 0)]:
    o.append(f'''(zone (net {netid[net]}) (net_name "{NP}{net}") (layers {layers}) (uuid "{U()}") (name "{net}_POUR") (hatch edge 0.5)
 (priority {prio}) (connect_pads (clearance 0.2)) (min_thickness 0.15) (filled_areas_thickness no)
 (fill yes (thermal_gap 0.25) (thermal_bridge_width 0.3)) (polygon (pts {pts})))''')
o.append(")")
open(os.path.join(OUT, "drone_fc.kicad_pcb"), "w").write("\n".join(o) + "\n")

# ---------------- project file with net classes & JLCPCB 4-layer rules ----------------
def nc(name, track, clr, via_d, via_dr, prio):
    return {"name": name, "clearance": clr, "track_width": track, "via_diameter": via_d, "via_drill": via_dr,
            "diff_pair_gap": 0.15, "diff_pair_width": 0.2, "diff_pair_via_gap": 0.25,
            "microvia_diameter": 0.3, "microvia_drill": 0.1, "wire_width": 6, "bus_width": 12,
            "line_style": 0, "priority": prio,
            "schematic_color": "rgba(0, 0, 0, 0.000)", "pcb_color": "rgba(0, 0, 0, 0.000)"}


pro = {
    "board": {"design_settings": {
        "defaults": {"board_outline_line_width": 0.1, "copper_line_width": 0.2},
        "rules": {"min_clearance": 0.1, "min_track_width": 0.1, "min_via_diameter": 0.4,
                  "min_via_annular_width": 0.1, "min_through_hole_diameter": 0.2,
                  "min_hole_to_hole": 0.25, "min_copper_edge_clearance": 0.3,
                  "min_hole_clearance": 0.2, "min_silk_clearance": 0.0},
        "track_widths": [0.0, 0.15, 0.2, 0.3, 0.5, 0.8],
        "via_dimensions": [{"diameter": 0.0, "drill": 0.0}, {"diameter": 0.45, "drill": 0.2},
                           {"diameter": 0.6, "drill": 0.3}]}},
    "meta": {"filename": "drone_fc.kicad_pro", "version": 1},
    "net_settings": {
        # disamakan dengan drone_fc.kicad_pro yang dipakai sekarang (2026-11-28)
        "classes": [nc("Default", 0.127, 0.127, 0.45, 0.2, 2147483647),
                    nc("Power", 0.5, 0.15, 0.6, 0.3, 0),
                    nc("Motor", 0.5, 0.15, 0.6, 0.3, 1),
                    nc("3V3", 0.3, 0.127, 0.45, 0.2, 2),
                    nc("USB", 0.2, 0.15, 0.45, 0.2, 3)],
        "meta": {"version": 3},
        "netclass_patterns": [{"netclass": "Power", "pattern": NP + p} for p in ["VBAT", "VBUS"]] +
                             [{"netclass": "3V3", "pattern": NP + p} for p in ["VSYS", "BB_L*", "+3V3"]] +
                             [{"netclass": "Motor", "pattern": NP + "M*_NEG"},
                              {"netclass": "USB", "pattern": NP + "USB_D_*"}]},
}
json.dump(pro, open(os.path.join(OUT, "drone_fc.kicad_pro"), "w"), indent=2)
print("nets", len(nets))
