"""Opsi C (2026-11-28): ganti konektor J1-J5 dengan pad solder.

  J1  JST PH tegak         -> pad solder baterai (pigtail disolder)
  J2-J5 PicoBlade 53398    -> pad solder kabel motor

Cara kerja:
  * Pad sinyal lama (1 dan 2) tetap di posisinya, jadi jalur yang sudah ada tidak dirutekan ulang.
  * Pad mekanis MP dibuang.
  * Tiap pad diperbesar sedikit demi sedikit ke ruang kosong di B.Cu, dengan margin ke tembaga
    net lain, lubang, tepi board, courtyard footprint lain, dan rule area.
  * Footprint hasil disimpan ke library proyek drone.pretty (satu footprint per referensi,
    karena ruang kosong di tiap sudut berbeda), lalu zona diisi ulang.

Jalankan SEKALI dengan:  D:\\KiCad\\bin\\python.exe fix_solderpads.py [--dry-run]
Skrip berhenti kalau J1 sudah memakai library "drone".
"""
import math
import os
import shutil
import sys

import pcbnew

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # root proyek (script ada di riwayat_perbaikan/)
PCB = os.path.join(HERE, "drone_fc.kicad_pcb")
LIB = os.path.join(HERE, "drone.pretty")
DRY = "--dry-run" in sys.argv

CLR = 0.25        # margin ke tembaga net lain (aturan terbesar di proyek 0.15)
CLR_VIA_SAME = 0.05   # pad tidak boleh menutupi via net sendiri (hindari via-in-pad)
CLR_HOLE = 0.35   # ke tepi lubang bor / NPTH (aturan 0.2)
CLR_EDGE = 0.45   # ke tepi board (aturan 0.3)
# Lubang mounting: di bawahnya ada tiang frame d 3.2 mm (3d/drone.scad, post_d). Pad, solder,
# dan kabel harus menjauh: jarak dari pusat lubang >= 1.6 + 0.35 = 1.95 mm.
MOUNT_KEEP_R = 1.95
CY_MARGIN = 0.10  # courtyard baru = kotak pad + margin ini
PAIR_GAP = 0.60   # jarak minimum antar dua pad satu footprint (anti bridging)
STEP = 0.025

SPEC = {  # ref: (nama footprint, (batas sisi pendek, batas sisi panjang))
    "J1": ("SolderPad_Batt_J1", (2.0, 5.5)),
    "J2": ("SolderPad_Motor_J2", (1.5, 2.6)),
    "J3": ("SolderPad_Motor_J3", (1.5, 2.6)),
    "J4": ("SolderPad_Motor_J4", (1.5, 2.6)),
    "J5": ("SolderPad_Motor_J5", (1.5, 2.6)),
}

mm = pcbnew.ToMM
FM = pcbnew.FromMM


# ---------------- geometri (mm) ----------------
def pt_rect(px, py, r):
    dx = max(r[0] - px, 0, px - r[2]); dy = max(r[1] - py, 0, py - r[3])
    return math.hypot(dx, dy)


def pt_seg(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay; L = vx * vx + vy * vy
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * vx + (py - ay) * vy) / L))
    return math.hypot(px - ax - t * vx, py - ay - t * vy)


def seg_cross(a, b, c, d):
    def orient(p, q, r): return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def seg_rect(ax, ay, bx, by, r):
    if r[0] <= ax <= r[2] and r[1] <= ay <= r[3]: return 0.0
    if r[0] <= bx <= r[2] and r[1] <= by <= r[3]: return 0.0
    cs = [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]
    for i in range(4):
        if seg_cross((ax, ay), (bx, by), cs[i], cs[(i + 1) % 4]): return 0.0
    d = min(pt_rect(ax, ay, r), pt_rect(bx, by, r))
    for (cx, cy) in cs: d = min(d, pt_seg(cx, cy, ax, ay, bx, by))
    return d


def rect_rect(a, b):
    dx = max(b[0] - a[2], a[0] - b[2], 0); dy = max(b[1] - a[3], a[1] - b[3], 0)
    return math.hypot(dx, dy)


def bbox_mm(bb):
    return (mm(bb.GetLeft()), mm(bb.GetTop()), mm(bb.GetRight()), mm(bb.GetBottom()))


# ---------------- hambatan ----------------
def collect(board, skip_refs):
    obs = []   # (jenis, net, data, clearance)
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            obs.append(("pt", t.GetNetname(), (mm(t.GetPosition().x), mm(t.GetPosition().y), mm(t.GetWidth(pcbnew.B_Cu)) / 2), "via"))
        elif t.GetLayer() == pcbnew.B_Cu:
            obs.append(("seg", t.GetNetname(), (mm(t.GetStart().x), mm(t.GetStart().y), mm(t.GetEnd().x), mm(t.GetEnd().y), mm(t.GetWidth()) / 2), "trk"))
    for fp in board.GetFootprints():
        own = fp.GetReference() in skip_refs
        for p in fp.Pads():
            if p.GetDrillSize().x > 0:
                obs.append(("pt", "", (mm(p.GetPosition().x), mm(p.GetPosition().y), mm(p.GetDrillSize().x) / 2), "hole"))
            if own or not p.IsOnLayer(pcbnew.B_Cu) or p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                continue
            obs.append(("rect", p.GetNetname(), bbox_mm(p.GetBoundingBox()), "pad"))
        if fp.IsFlipped() and not own:
            fp.BuildCourtyardCaches()
            cy = fp.GetCourtyard(pcbnew.B_CrtYd)
            if cy.OutlineCount():
                obs.append(("rect", None, bbox_mm(cy.BBox()), "cy"))
    for d in board.GetDrawings():   # lubang mounting (lingkaran Edge.Cuts)
        if d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_CIRCLE:
            obs.append(("pt", "", (mm(d.GetCenter().x), mm(d.GetCenter().y), mm(d.GetRadius())), "edgehole"))
    poly = pcbnew.SHAPE_POLY_SET(); board.GetBoardPolygonOutlines(poly)
    ol = poly.Outline(0); n = ol.PointCount()
    for i in range(n):
        a, b = ol.CPoint(i), ol.CPoint((i + 1) % n)
        obs.append(("seg", None, (mm(a.x), mm(a.y), mm(b.x), mm(b.y), 0.0), "edge"))
    for z in board.Zones():
        if z.GetIsRuleArea() and z.IsOnLayer(pcbnew.B_Cu) and (z.GetDoNotAllowPads() or z.GetDoNotAllowTracks()):
            obs.append(("rect", None, bbox_mm(z.GetBoundingBox()), "keepout"))
    return obs


def dist(o, r):
    kind, _, d, _ = o
    if kind == "pt": return pt_rect(d[0], d[1], r) - d[2]
    if kind == "seg": return seg_rect(d[0], d[1], d[2], d[3], r) - d[4]
    return rect_rect(r, d)


def need(o, net):
    kind, onet, _, what = o
    if what == "edge": return CLR_EDGE
    if what == "hole": return CLR_HOLE
    if what == "edgehole": return MOUNT_KEEP_R - o[2][2]   # diukur dari tepi lubang
    if what == "cy": return CY_MARGIN + 0.01
    if what == "keepout": return 0.05
    if onet == net: return CLR_VIA_SAME if what == "via" else None   # tembaga net sendiri boleh ditimpa
    return CLR


def grow(rect0, net, obs, partner, cap):
    base = {}
    for i, o in enumerate(obs):
        q = need(o, net)
        if q is None: continue
        d = dist(o, rect0)
        base[i] = (q, d)     # kalau semula sudah lebih dekat dari q, jaraknya tidak boleh berkurang
    gap0 = min(PAIR_GAP, rect_rect(rect0, partner)) if partner is not None else 0

    def ok(r):
        w, h = r[2] - r[0], r[3] - r[1]
        if min(w, h) > cap[0] + 1e-9 or max(w, h) > cap[1] + 1e-9: return False
        if partner is not None and rect_rect(r, partner) < gap0 - 1e-6: return False
        for i, (q, d0) in base.items():
            d = dist(obs[i], r)
            if d < min(q, d0) - 1e-6: return False
        return True

    r = list(rect0)
    grown = True
    while grown:
        grown = False
        for side, s in ((0, -STEP), (1, -STEP), (2, STEP), (3, STEP)):
            t = list(r); t[side] += s
            if ok(t): r = t; grown = True
    return tuple(round(v, 3) for v in r)


GAP_TARGET = 0.80   # celah antar pad yang diinginkan setelah tumbuh
CENTER_KEEP = 0.225 # pad tetap menutupi titik ujung jalur lama (pusat pad lama) sejauh ini
MIN_W = 0.80        # lebar pad minimum


def widen_gap(rects, centers):
    """Mundurkan sisi pad yang berhadapan sampai celah >= GAP_TARGET.
    Pad yang lebih lebar dimundurkan dulu; pad tetap menutupi pusat pad lama +- CENTER_KEEP."""
    r = {k: list(v) for k, v in rects.items()}
    a, b = r["1"], r["2"]
    ax = 0 if (a[2] <= b[0] or b[2] <= a[0]) else 1          # sumbu pemisah: 0 = X, 1 = Y
    lo, hi = (a, b) if a[ax] < b[ax] else (b, a)              # lo di sisi kecil
    clo = centers["1"] if lo is a else centers["2"]
    chi = centers["2"] if lo is a else centers["1"]
    while hi[ax] - lo[ax + 2] < GAP_TARGET - 1e-9:
        can_lo = lo[ax + 2] - STEP >= clo[ax] + CENTER_KEEP - 1e-9 and (lo[ax + 2] - lo[ax]) - STEP >= MIN_W - 1e-9
        can_hi = hi[ax] + STEP <= chi[ax] - CENTER_KEEP + 1e-9 and (hi[ax + 2] - hi[ax]) - STEP >= MIN_W - 1e-9
        if not (can_lo or can_hi):
            break
        if can_lo and (not can_hi or (lo[ax + 2] - lo[ax]) >= (hi[ax + 2] - hi[ax])):
            lo[ax + 2] -= STEP
        else:
            hi[ax] += STEP
    return {k: tuple(round(v, 3) for v in r[k]) for k in r}


# ---------------- utama ----------------
def main():
    board = pcbnew.LoadBoard(PCB)
    j1 = board.FindFootprintByReference("J1")
    if j1.GetFPID().GetLibNickname().wx_str() == "drone":
        print("Sudah diterapkan (J1 memakai library drone). Tidak ada yang diubah."); return

    if not DRY:
        bak = os.path.join(HERE, "drone_fc-backups", "drone_fc.kicad_pcb.sebelum-padsolder")
        shutil.copy2(PCB, bak); print("backup:", bak)

    refs = list(SPEC)
    obs = collect(board, refs)
    results = {}
    for ref in refs:
        fp = board.FindFootprintByReference(ref)
        name, cap = SPEC[ref]
        sig = sorted([p for p in fp.Pads() if p.GetNumber() in ("1", "2")], key=lambda p: p.GetNumber())
        rects = {p.GetNumber(): bbox_mm(p.GetBoundingBox()) for p in sig}
        nets = {p.GetNumber(): p.GetNetname() for p in sig}
        centers = {p.GetNumber(): (mm(p.GetPosition().x), mm(p.GetPosition().y)) for p in sig}
        # tumbuhkan bergantian supaya kedua pad mendapat ruang yang adil
        for _ in range(2):
            for num in ("1", "2"):
                other = rects["2" if num == "1" else "1"]
                rects[num] = grow(rects[num], nets[num], obs, other, cap)
        rects = widen_gap(rects, centers)
        for num in ("1", "2"):   # pad hasil jadi hambatan untuk footprint berikutnya
            obs.append(("rect", nets[num], rects[num], "pad"))
        results[ref] = (fp, sig, rects, nets, name)
        for num in ("1", "2"):
            r = rects[num]
            print("%s pad %s %-9s %.2f x %.2f mm  (%.3f,%.3f)-(%.3f,%.3f)" % (ref, num, nets[num], r[2] - r[0], r[3] - r[1], *r))

    if DRY:
        print("dry-run: board tidak diubah"); return

    os.makedirs(LIB, exist_ok=True)
    lset = pcbnew.LSET(); lset.AddLayer(pcbnew.B_Cu); lset.AddLayer(pcbnew.B_Mask)
    gfx_layers = (pcbnew.B_Fab, pcbnew.B_CrtYd, pcbnew.B_SilkS, pcbnew.F_Fab, pcbnew.F_CrtYd, pcbnew.F_SilkS)
    # SWIG KiCad 9: setelah fp.Remove() pertama, wrapper container (Pads(), GraphicalItems(),
    # Zones(), ...) di SEMUA objek kehilangan tipenya. Maka semua daftar dikumpulkan di tahap 0,
    # sebelum ada Remove apa pun.
    zones = board.Zones()
    todo = {}
    for ref, (fp, sig, rects, nets, name) in results.items():
        old_gfx = [g for g in fp.GraphicalItems() if g.GetLayer() in gfx_layers]
        mp_pads = [p for p in fp.Pads() if p.GetNumber() not in ("1", "2")]
        fp.Models().clear()
        batt = ref == "J1"
        fp.SetLibDescription("Pad solder kabel %s, pengganti konektor (opsi C 2026-11-28). Dibuat oleh fix_solderpads.py"
                             % ("baterai 1S" if batt else "motor brushed"))
        fp.SetKeywords("solder pad wire")
        for fname, val in (("MPN", "- (pad solder, tanpa konektor)"),
                           ("Catatan", "Pigtail baterai disolder; '+' = VBAT" if batt else "Kabel motor disolder; '+' = VBAT")):
            f = fp.GetFieldByName(fname) if hasattr(fp, "GetFieldByName") else None
            if f is not None:
                f.SetText(val)
        todo[ref] = (old_gfx, mp_pads)

    for ref, (fp, sig, rects, nets, name) in results.items():
        old_gfx, mp_pads = todo[ref]
        for p in sig:
            r = rects[p.GetNumber()]
            p.SetPosition(pcbnew.VECTOR2I(FM((r[0] + r[2]) / 2), FM((r[1] + r[3]) / 2)))
            p.SetSize(pcbnew.VECTOR2I(FM(r[2] - r[0]), FM(r[3] - r[1])))
            p.SetLayerSet(lset)                       # tanpa paste: pad untuk solder kabel
            if ref == "J1":
                p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)   # arus baterai ~6 A
        allr = list(rects.values())
        bx = (min(r[0] for r in allr), min(r[1] for r in allr), max(r[2] for r in allr), max(r[3] for r in allr))
        # courtyard per pad (bukan kotak pembungkus): kotak pembungkus bisa menabrak courtyard
        # tetangga walau pad-nya sendiri tidak (terjadi di J3/D12 dan J4/D13)
        boxes = [(pcbnew.B_CrtYd, CY_MARGIN, 0.05, r) for r in allr] + [(pcbnew.B_Fab, 0.0, 0.1, bx)]
        for layer, m, w, r in boxes:
            s = pcbnew.PCB_SHAPE(fp, pcbnew.SHAPE_T_RECT)
            s.SetStart(pcbnew.VECTOR2I(FM(r[0] - m), FM(r[1] - m)))
            s.SetEnd(pcbnew.VECTOR2I(FM(r[2] + m), FM(r[3] + m)))
            s.SetLayer(layer); s.SetWidth(FM(w)); fp.Add(s)
        # tanda polaritas "+" di sebelah pad VBAT (pad 1), di sisi yang jauh dari pad 2
        r1, r2 = rects["1"], rects["2"]
        c1 = ((r1[0] + r1[2]) / 2, (r1[1] + r1[3]) / 2); c2 = ((r2[0] + r2[2]) / 2, (r2[1] + r2[3]) / 2)
        vx, vy = c1[0] - c2[0], c1[1] - c2[1]; L = math.hypot(vx, vy) or 1
        off = (abs(vx) >= abs(vy)) and ((r1[2] - r1[0]) / 2 + 0.6) or ((r1[3] - r1[1]) / 2 + 0.6)
        t = pcbnew.PCB_TEXT(fp)
        t.SetText("+"); t.SetLayer(pcbnew.B_SilkS); t.SetMirrored(True)
        t.SetTextSize(pcbnew.VECTOR2I(FM(0.8), FM(0.8))); t.SetTextThickness(FM(0.12))
        t.SetPosition(pcbnew.VECTOR2I(FM(c1[0] + vx / L * off), FM(c1[1] + vy / L * off)))
        fp.Add(t)
        for g in old_gfx:
            fp.Remove(g)
        for p in mp_pads:
            fp.Remove(p)
        fp.SetFPID(pcbnew.LIB_ID("drone", name))
        fp.SetExcludedFromBOM(True); fp.SetExcludedFromPosFiles(True)
        # pcbnew.FootprintSave() gagal untuk library yang masih kosong (tipe plugin tidak terdeteksi)
        pcbnew.PCB_IO_KICAD_SEXPR().FootprintSave(LIB, fp)
        print("footprint:", "drone:" + name)

    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(zones)
    board.Save(PCB)
    print("board disimpan:", PCB)


if __name__ == "__main__":
    main()
