import uuid, json, sys
from design import parts, STACK

LIB = "drone"
_ctr=[0]
def U():
    _ctr[0]+=1
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"drone_fc/{_ctr[0]}"))
ROOT = U()
GRID = 2.54


def fmt(v):
    return f"{round(v, 4):g}"


def font(hide=False, justify=None):
    j = f" (justify {justify})" if justify else ""
    h = " (hide yes)" if hide else ""
    return f"(effects (font (size 1.27 1.27)){j}{h})"


# ---------- symbol shape definitions ----------
# Each kind -> dict(pins=[(num, name, x, y, angle, length)], body=(x1,y1,x2,y2), ref_prefix)
def two_pin(names=("~", "~")):
    return dict(pins=[("1", names[0], 0, 3.81, 270, 1.27), ("2", names[1], 0, -3.81, 90, 1.27)],
                body=(-1.016, 2.54, 1.016, -2.54))


def ic(left, right, width=15.24):
    n = max(len(left), len(right))
    top = (n - 1) * GRID / 2
    top = round(top / 1.27) * 1.27
    pins = []
    for i, (num, name) in enumerate(left):
        pins.append((num, name, -(width / 2 + GRID), top - i * GRID, 0, GRID))
    for i, (num, name) in enumerate(right):
        pins.append((num, name, width / 2 + GRID, top - i * GRID, 180, GRID))
    return dict(pins=pins, body=(-width / 2, top + GRID, width / 2, top - n * GRID))


KINDS = {
    "R": two_pin(), "C": two_pin(), "L": two_pin(),
    "D": two_pin(("K", "A")), "LED": two_pin(("K", "A")), "SW": two_pin(),
    "NMOS": dict(pins=[("1", "G", -5.08, 0, 0, 2.54), ("3", "D", 2.54, 5.08, 270, 2.54),
                       ("2", "S", 2.54, -5.08, 90, 2.54)], body=(-2.54, 2.54, 2.54, -2.54)),
    "CONN2": ic([("1", "1"), ("2", "2")], [], 5.08),
    "CONN3": ic([("1", "1"), ("2", "2"), ("3", "3")], [], 5.08),
    "CONN10": ic([(str(i), str(i)) for i in range(1, 11)], [], 5.08),
    "TPS63001": ic([("5", "VIN"), ("8", "VINA"), ("6", "EN"), ("7", "PS/SYNC"), ("4", "L1"), ("9", "GND"), ("3", "PGND")],
                   [("1", "VOUT"), ("10", "FB"), ("2", "L2"), ("11", "EP")], 12.7),
    "USBLC6": ic([("1", "I/O1"), ("3", "I/O2"), ("5", "VBUS")], [("6", "I/O1"), ("4", "I/O2"), ("2", "GND")], 10.16),
    "USBC": ic([("A4", "VBUS"), ("A5", "CC1"), ("B5", "CC2"), ("A1", "GND")],
               [("A6", "D+"), ("B6", "D+"), ("A7", "D-"), ("B7", "D-"), ("A8", "SBU1"), ("B8", "SBU2")], 12.7),
    "MPU6050": ic([("13", "VDD"), ("8", "VLOGIC"), ("10", "REGOUT"), ("20", "CPOUT"), ("1", "CLKIN"),
                   ("9", "AD0"), ("11", "FSYNC"), ("18", "GND")] +
                  [(p, "NC") for p in ["2", "3", "4", "5"]],
                  [("24", "SDA"), ("23", "SCL"), ("12", "INT"), ("6", "AUX_DA"), ("7", "AUX_CL")] +
                  [(p, "NC") for p in ["14", "15", "16", "17"]] +
                  [(p, "RESV") for p in ["19", "21", "22"]], 15.24),
}
KINDS["PMOS"] = KINDS["NMOS"]
# ESP32-S3-MINI-1
_esp_names = {"1": "GND", "3": "3V3", "45": "EN", "39": "TXD0", "40": "RXD0"}
_io = {4: 0, 5: 1, 6: 2, 7: 3, 8: 4, 9: 5, 10: 6, 11: 7, 12: 8, 13: 9, 14: 10, 15: 11, 16: 12, 17: 13,
       18: 14, 19: 15, 20: 16, 21: 17, 22: 18, 23: 19, 24: 20, 25: 21, 26: 26, 27: 47, 28: 33, 29: 34,
       30: 48, 31: 35, 32: 36, 33: 37, 34: 38, 35: 39, 36: 40, 37: 41, 38: 42, 41: 45, 44: 46}
for k, v in _io.items():
    _esp_names[str(k)] = f"IO{v}"
_left = ["3", "45", "1"] + [str(k) for k in range(4, 23)]
_right = [str(k) for k in range(23, 39)] + ["39", "40", "41", "44"]
KINDS["ESP32S3MINI"] = ic([(p, _esp_names[p]) for p in _left], [(p, _esp_names[p]) for p in _right], 20.32)

PREFIX = {"R": "R", "C": "C", "L": "L", "D": "D", "LED": "D", "SW": "SW", "NMOS": "Q", "PMOS": "Q",
          "CONN2": "J", "CONN3": "J", "CONN10": "J", "TPS63001": "U", "USBLC6": "U", "USBC": "J",
          "MPU6050": "U", "ESP32S3MINI": "U"}


def lib_symbol(kind):
    d = KINDS[kind]
    x1, y1, x2, y2 = d["body"]
    out = [f'(symbol "{LIB}:{kind}" (pin_names (offset 0.508)) (exclude_from_sim no) (in_bom yes) (on_board yes)',
           f'(property "Reference" "{PREFIX[kind]}" (at {fmt(x2 + 1.27)} {fmt(y1)} 0) {font(justify="left")})',
           f'(property "Value" "{kind}" (at {fmt(x2 + 1.27)} {fmt(y1 - 2.54)} 0) {font(justify="left")})',
           f'(property "Footprint" "" (at 0 0 0) {font(True)})',
           f'(property "Datasheet" "" (at 0 0 0) {font(True)})',
           f'(symbol "{kind}_0_1" (rectangle (start {fmt(x1)} {fmt(y1)}) (end {fmt(x2)} {fmt(y2)}) '
           f'(stroke (width 0.254) (type default)) (fill (type background))))',
           f'(symbol "{kind}_1_1"']
    for num, name, x, y, ang, ln in d["pins"]:
        out.append(f'(pin passive line (at {fmt(x)} {fmt(y)} {ang}) (length {fmt(ln)}) '
                   f'(name "{name}" {font()}) (number "{num}" {font()}))')
        for hid in STACK.get(kind, {}).get(num, []):
            out.append(f'(pin passive line (at {fmt(x)} {fmt(y)} {ang}) (length {fmt(ln)}) hide '
                       f'(name "{name}" {font()}) (number "{hid}" {font()}))')
    out.append("))")
    return "\n".join(out)


# ---------- placement ----------
GROUP_ORIGIN = {"power": (25.4, 30.48), "mcu": (152.4, 30.48), "imu": (279.4, 30.48),
                "motor": (25.4, 160.02), "usb": (152.4, 200.66), "ext": (279.4, 200.66)}
GROUP_COLS = {"power": 5, "mcu": 4, "imu": 5, "motor": 5, "usb": 4, "ext": 3}
CELL = {"small": (20.32, 22.86)}


def cell_size(kind):
    d = KINDS[kind]
    x1, y1, x2, y2 = d["body"]
    w = (x2 - x1) + 2 * 2.54 + 2 * 12.7   # room for labels on both sides
    h = (y1 - y2) + 2 * 7.62
    return w, h


items = []
wires = []
labels = []
ncs = []
texts = []
netpins = {}  # net -> list of (ref,pin) for verification

layout = {}
cells = []
gx, gy, grow_h = 20.32, 30.48, 0
PAGE_W = 800
for g in GROUP_ORIGIN:
    gp = [p for p in parts if p["group"] == g]
    # pre-compute group size
    def place(ox, oy, commit):
        x, y, rowh, col, maxx = ox, oy, 0, 0, ox
        for p in gp:
            w, h = cell_size(p["kind"])
            big = p["kind"] in ("ESP32S3MINI", "MPU6050", "TPS63001", "USBC", "USBLC6", "CONN10")
            if big and col:
                x, y, col = ox, y + rowh, 0
                rowh = 0
            if commit:
                cx = round((x + w / 2) / 2.54) * 2.54
                cy = round((y + h / 2) / 2.54) * 2.54
                layout[p["ref"]] = (cx, cy)
                cells.append((p["ref"], x, y, x + w, y + h))
            rowh = max(rowh, h)
            col += 1
            x += w
            maxx = max(maxx, x)
            if big or col >= GROUP_COLS[g]:
                x, y, col = ox, y + rowh, 0
                rowh = 0
        return maxx - ox, (y + rowh) - oy
    gw, gh = place(0, 0, False)
    if gx + gw > PAGE_W:
        gx, gy, grow_h = 20.32, gy + grow_h + 15.24, 0
    place(gx, gy, True)
    texts.append((g.upper(), gx, gy - 2.54))
    gx += gw + 15.24
    grow_h = max(grow_h, gh)
print("extent", gx, gy + grow_h)
for i in range(len(cells)):
    for j in range(i + 1, len(cells)):
        a, b = cells[i], cells[j]
        if a[1] < b[3] - 0.01 and b[1] < a[3] - 0.01 and a[2] < b[4] - 0.01 and b[2] < a[4] - 0.01:
            print("OVERLAP", a[0], b[0])

OUT = {0: (-1, 0), 180: (1, 0), 270: (0, -1), 90: (0, 1)}   # sheet-space outward dir
LBL_ANG = {(-1, 0): (180, "right bottom"), (1, 0): (0, "left bottom"),
           (0, -1): (90, "left bottom"), (0, 1): (270, "right bottom")}

for p in parts:
    kind = p["kind"]
    d = KINDS[kind]
    X, Y = layout[p["ref"]]
    sym_pins = {num: (x, y, a) for num, name, x, y, a, ln in d["pins"]}
    # every pin of the symbol (non-stacked) must be in the design
    missing = set(sym_pins) - set(p["pins"])
    extra = set(p["pins"]) - set(sym_pins)
    assert not missing and not extra, (p["ref"], missing, extra)
    x1, y1, x2, y2 = d["body"]
    pin_uuid = []
    for num, (px, py, a) in sym_pins.items():
        ax, ay = X + px, Y - py
        net = p["pins"][num]
        pin_uuid.append(num)
        for hid in STACK.get(kind, {}).get(num, []):
            pin_uuid.append(hid)
        if net is None:
            ncs.append((ax, ay))
            continue
        dx, dy = OUT[a]
        ex, ey = ax + dx * 2.54, ay + dy * 2.54
        wires.append((ax, ay, ex, ey))
        ang, just = LBL_ANG[(dx, dy)]
        labels.append((net, ex, ey, ang, just))
        netpins.setdefault(net, []).append(f'{p["ref"]}.{num}')
        for hid in STACK.get(kind, {}).get(num, []):
            netpins[net].append(f'{p["ref"]}.{hid}')
    p["_pin_list"] = pin_uuid
    p["_ref_at"] = (X + x2 + 1.27, Y - y1)
    p["_val_at"] = (X + x2 + 1.27, Y - y1 + 2.54)

# ---------- emit ----------
o = [f'(kicad_sch (version 20231120) (generator "eeschema") (generator_version "8.0") (uuid "{ROOT}") (paper "A1")',
     '(title_block (title "Mini Drone FC - ESP32-S3 Brushed 1S") (date "2026-11-28") (rev "A") '
     '(comment 1 "Firmware target: ESP-Drone (pin map ESP32-S2-Drone V1.2)"))',
     "(lib_symbols"]
for k in sorted({p["kind"] for p in parts}):
    o.append(lib_symbol(k))
o.append(")")
for t, x, y in texts:
    o.append(f'(text "{t}" (exclude_from_sim no) (at {fmt(x)} {fmt(y)} 0) '
             f'(effects (font (size 2.54 2.54) (bold yes)) (justify left bottom)) (uuid "{U()}"))')
for p in parts:
    X, Y = layout[p["ref"]]
    rx, ry = p["_ref_at"]
    vx, vy = p["_val_at"]
    props = [("Reference", p["ref"], rx, ry, False), ("Value", p["value"], vx, vy, False),
             ("Footprint", p["fp"], X, Y, True), ("Datasheet", "", X, Y, True),
             ("MPN", p["mpn"], X, Y, True)]
    if p["note"]:
        props.append(("Catatan", p["note"], X, Y, True))
    s = [f'(symbol (lib_id "{LIB}:{p["kind"]}") (at {fmt(X)} {fmt(Y)} 0) (unit 1) (exclude_from_sim no) '
         f'(in_bom {"yes" if p.get("bom", True) else "no"}) (on_board yes) (dnp no) (uuid "{U()}")']
    for name, val, x, y, hide in props:
        s.append(f'(property "{name}" "{val}" (at {fmt(x)} {fmt(y)} 0) {font(hide, None if hide else "left")})')
    for num in p["_pin_list"]:
        s.append(f'(pin "{num}" (uuid "{U()}"))')
    s.append(f'(instances (project "drone_fc" (path "/{ROOT}" (reference "{p["ref"]}") (unit 1)))))')
    o.append("\n".join(s))
for x1, y1, x2, y2 in wires:
    o.append(f'(wire (pts (xy {fmt(x1)} {fmt(y1)}) (xy {fmt(x2)} {fmt(y2)})) (stroke (width 0) (type default)) (uuid "{U()}"))')
for net, x, y, a, j in labels:
    o.append(f'(label "{net}" (at {fmt(x)} {fmt(y)} {a}) (fields_autoplaced yes) '
             f'(effects (font (size 1.27 1.27)) (justify {j})) (uuid "{U()}"))')
for x, y in ncs:
    o.append(f'(no_connect (at {fmt(x)} {fmt(y)}) (uuid "{U()}"))')
o.append('(sheet_instances (path "/" (page "1")))')
o.append(")")

open(sys.argv[1], "w").write("\n".join(o) + "\n")
json.dump(netpins, open(sys.argv[2], "w"), indent=1, sort_keys=True)

# ---------- self checks ----------
pts = {}
for x1, y1, x2, y2 in wires:
    for pt in ((round(x1, 3), round(y1, 3)), (round(x2, 3), round(y2, 3))):
        pts[pt] = pts.get(pt, 0) + 1
# A wire end shared by two different stubs would short nets
lbl_pts = {}
for net, x, y, a, j in labels:
    k = (round(x, 3), round(y, 3))
    lbl_pts.setdefault(k, set()).add(net)
bad = {k: v for k, v in lbl_pts.items() if len(v) > 1}
dup = {k: c for k, c in pts.items() if c > 1}
print("parts", len(parts), "wires", len(wires), "labels", len(labels), "nc", len(ncs))
print("label collisions", bad)
print("shared wire endpoints", dup)
single = {n: v for n, v in netpins.items() if len(v) < 2}
print("single-pin nets", single)
