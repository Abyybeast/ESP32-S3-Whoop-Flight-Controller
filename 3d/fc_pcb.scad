// =====================================================================
//  Model 3D PCB flight controller, dibangun dari pcb_data.scad
//  (data itu dibuat otomatis oleh generator/gen_scad.py dari drone_fc.kicad_pcb).
//  Badan komponen disederhanakan: kotak dari layer Fab + tinggi model 3D KiCad.
//  Koordinat: +X kanan, +Y DEPAN, pusat board (0,0). Satuan mm.
// =====================================================================
include <pcb_data.scad>

C_PCB     = [0.05, 0.20, 0.14];   // solder mask hijau tua
C_GOLD    = [0.85, 0.68, 0.30];
C_SILVER  = [0.78, 0.79, 0.80];
C_BLACK   = [0.10, 0.10, 0.11];
C_DARK    = [0.22, 0.22, 0.24];
C_MODPCB  = [0.12, 0.14, 0.18];
C_CAP     = [0.72, 0.58, 0.40];
C_IVORY   = [0.93, 0.91, 0.84];
C_PICO    = [0.95, 0.94, 0.90];
C_MARK    = [0.30, 0.30, 0.32];

LED_COLOR = [["led_red", [1, 0.15, 0.1]], ["led_green", [0.1, 0.9, 0.2]], ["led_blue", [0.15, 0.35, 1]]];

// cari baris komponen berdasarkan referensi, mis. fc_part("J2")
function fc_part(ref, i = 0) =
    i >= len(PCB_PARTS) ? undef : (PCB_PARTS[i][0] == ref ? PCB_PARTS[i] : fc_part(ref, i + 1));
function fc_center(p) = [(p[3] + p[5]) / 2, (p[4] + p[6]) / 2];
function rot2(v, a) = [v[0] * cos(a) - v[1] * sin(a), v[0] * sin(a) + v[1] * cos(a)];
function lookup_color(k, tbl, i = 0) =
    i >= len(tbl) ? [1, 1, 1] : (tbl[i][0] == k ? tbl[i][1] : lookup_color(k, tbl, i + 1));

// z0 = tinggi sisi bawah PCB. plugs = gambar konektor pasangan (baterai/motor).
module fc_board(z0 = 0, plugs = true) {
    color(C_PCB) translate([0, 0, z0]) linear_extrude(PCB_THICK)
        difference() {
            polygon(PCB_OUTLINE);
            for (h = PCB_HOLES) translate([h[0], h[1]]) circle(d = h[2], $fn = 24);
        }
    // ring ENIG di lubang mounting (dua sisi)
    for (h = PCB_HOLES, z = [z0 - 0.01, z0 + PCB_THICK - 0.01])
        color(C_GOLD) translate([h[0], h[1], z]) linear_extrude(0.02)
            difference() { circle(d = h[2] + 1.0, $fn = 24); circle(d = h[2], $fn = 24); }

    for (p = PCB_PARTS) {
        if (p[2] == "F") translate([0, 0, z0 + PCB_THICK]) fc_part_body(p, false);
        else translate([0, 0, z0]) mirror([0, 0, 1]) fc_part_body(p, plugs);
    }
    // pad solder kabel baterai/motor (J1-J5, ENIG)
    for (q = PCB_PADS)
        color(C_GOLD) translate([q[3], q[4], q[2] == "F" ? z0 + PCB_THICK : z0 - 0.04])
            cube([q[5] - q[3], q[6] - q[4], 0.04]);
}

// Badan komponen digambar "ke atas" dari z = 0 (untuk sisi bawah dicerminkan).
module fc_part_body(p, plugs) {
    k = p[1]; x0 = p[3]; y0 = p[4]; x1 = p[5]; y1 = p[6]; h = p[7]; rot = p[10]; n = p[11];
    w = x1 - x0; l = y1 - y0; cx = (x0 + x1) / 2; cy = (y0 + y1) / 2;
    if (k == "pad") { }   // pad solder digambar terpisah dari PCB_PADS di fc_board()
    else if (k == "esp32") esp32_body(x0, y0, x1, y1, h, rot);
    else if (k == "usbc") usbc_body(x0, y0, x1, y1, h, rot);
    else if (k == "jst_ph") shrouded_header(x0, y0, x1, y1, h, 2.0, 1.0, C_IVORY, plugs ? 3.0 : 0);
    else if (k == "picoblade") shrouded_header(x0, y0, x1, y1, h, 1.25, 0.9, C_PICO, plugs ? 2.0 : 0);
    else if (k == "header") pin_header(x0, y0, x1, y1, h, n);
    else if (k == "button") {
        color(C_BLACK) translate([x0 + 0.2, y0 + 0.2, 0]) cube([w - 0.4, l - 0.4, h * 0.55]);
        color(C_SILVER) translate([x0 + 0.3, y0 + 0.3, h * 0.55]) cube([w - 0.6, l - 0.6, h * 0.25]);
        color(C_DARK) translate([cx, cy, 0]) cylinder(d = min(w, l) * 0.45, h = h, $fn = 20);
    }
    else if (substr_is(k, "led_")) {
        color(C_IVORY) translate([x0, y0, 0]) cube([w, l, h * 0.45]);
        color(lookup_color(k, LED_COLOR), 0.85) translate([x0 + 0.1, y0 + 0.1, h * 0.45]) cube([w - 0.2, l - 0.2, h * 0.55]);
    }
    else if (k == "cap") chip(x0, y0, x1, y1, h, C_CAP);
    else if (k == "res") chip(x0, y0, x1, y1, h, C_BLACK);
    else if (k == "inductor") chip(x0, y0, x1, y1, h, C_DARK);
    else {   // IC, transistor, dioda
        color(C_BLACK) translate([x0, y0, 0]) cube([w, l, h]);
        color(C_MARK) translate([x0 + 0.35, y0 + 0.35, h]) cylinder(d = 0.35, h = 0.01, $fn = 8);
    }
}

function substr_is(s, pre) = len(s) >= len(pre) &&
    [for (i = [0 : len(pre) - 1]) s[i]] == [for (i = [0 : len(pre) - 1]) pre[i]];

// komponen chip 0402/0603/0805 dengan ujung timah
module chip(x0, y0, x1, y1, h, c) {
    w = x1 - x0; l = y1 - y0; e = max(w, l) * 0.2;
    color(c) translate([x0, y0, 0]) cube([w, l, h]);
    color(C_SILVER)
        if (w >= l) { for (x = [x0 - 0.01, x1 - e + 0.01]) translate([x, y0 - 0.01, -0.01]) cube([e, l + 0.02, h + 0.02]); }
        else        { for (y = [y0 - 0.01, y1 - e + 0.01]) translate([x0 - 0.01, y, -0.01]) cube([w + 0.02, e, h + 0.02]); }
}

// ESP32-S3-MINI-1: PCB modul + shield logam + area antena
module esp32_body(x0, y0, x1, y1, h, rot) {
    ad = rot2([0, 1], rot);          // arah antena
    ant = 5.05;                      // panjang area antena tanpa shield (datasheet ESP32-S3-MINI-1 v1.7)
    color(C_MODPCB) translate([x0, y0, 0]) cube([x1 - x0, y1 - y0, 0.8]);
    sx0 = ad[0] < -0.5 ? x0 + ant : x0 + 0.3;
    sx1 = ad[0] >  0.5 ? x1 - ant : x1 - 0.3;
    sy0 = ad[1] < -0.5 ? y0 + ant : y0 + 0.3;
    sy1 = ad[1] >  0.5 ? y1 - ant : y1 - 0.3;
    color(C_SILVER) translate([sx0, sy0, 0.8]) cube([sx1 - sx0, sy1 - sy0, h - 0.8]);
    color(C_MARK) translate([(sx0 + sx1) / 2, (sy0 + sy1) / 2, h]) rotate(rot) linear_extrude(0.02) {
        translate([0, 1.2]) text("ESP32-S3", size = 1.5, halign = "center", valign = "center");
        translate([0, -1.2]) text("MINI-1", size = 1.2, halign = "center", valign = "center");
    }
    // jejak antena meander (hanya untuk antena menghadap +Y/-Y)
    if (abs(ad[1]) > 0.5) {
        ya = ad[1] > 0 ? y1 - ant + 0.8 : y0 + 0.8;
        color(C_GOLD) translate([0, 0, 0.8]) {
            for (i = [0 : 6]) translate([x0 + 1.5 + i * 1.9, ya, 0]) cube([0.35, ant - 1.6, 0.03]);
            for (i = [0 : 5]) translate([x0 + 1.5 + i * 1.9, (i % 2 == 0) ? ya + ant - 1.95 : ya, 0]) cube([2.25, 0.35, 0.03]);
        }
    }
}

// USB-C receptacle (badan stadium, lubang menghadap tepi board)
module usbc_body(x0, y0, x1, y1, h, rot) {
    od = rot2([0, -1], rot);                     // arah lubang colokan
    along_x = abs(od[0]) > 0.5;
    L = along_x ? x1 - x0 : y1 - y0;
    W = along_x ? y1 - y0 : x1 - x0;
    translate([(x0 + x1) / 2, (y0 + y1) / 2, 0]) rotate(atan2(od[1], od[0]) + 180) translate([-L / 2, 0, 0]) {
        // lokal: lubang di x = 0 menghadap -X
        difference() {
            color(C_SILVER) stadium_x(L, W, h);
            translate([-0.01, 0, 0.3]) stadium_x(L - 1.2, W - 0.8, h - 0.6);
        }
        color(C_BLACK) translate([0.6, -W * 0.3, h / 2 - 0.35]) cube([L - 1.8, W * 0.6, 0.7]);
    }
}
module stadium_x(L, W, H) {   // memanjang di X dari 0..L, penampang stadium di YZ
    r = H / 2;
    hull() for (s = [-1, 1]) translate([0, s * (W / 2 - r), r]) rotate([0, 90, 0]) cylinder(r = r, h = L, $fn = 24);
}

// Header konektor ber-shroud tegak (JST PH / Molex PicoBlade) + plug pasangan
module shrouded_header(x0, y0, x1, y1, h, pitch, tab, c, plug_extra) {
    w = x1 - x0; l = y1 - y0; lx = w >= l;
    L = lx ? w : l; S = lx ? l : w;
    translate([(x0 + x1) / 2, (y0 + y1) / 2, 0]) rotate(lx ? 0 : 90) {
        hl = L - 2 * tab; hs = S * 0.85;
        color(c) difference() {
            translate([-hl / 2, -hs / 2, 0]) cube([hl, hs, h]);
            translate([-hl / 2 + 0.6, -hs / 2 + 0.6, 1.0]) cube([hl - 1.2, hs - 1.2, h]);
        }
        color(C_SILVER) for (s = [-1, 1]) translate([s * (L / 2 - tab / 2) - tab / 2, -hs * 0.3, 0]) cube([tab, hs * 0.6, 0.25]);
        color(C_GOLD) for (s = [-1, 1]) translate([s * pitch / 2 - 0.25, -0.25, 0]) cube([0.5, 0.5, h - 1.2]);
        // plug pasangan + ujung kabel
        if (plug_extra > 0) {
            color(c * 0.96) translate([-hl / 2 + 0.65, -hs / 2 + 0.65, 1.6]) cube([hl - 1.3, hs - 1.3, h - 1.6 + plug_extra]);
        }
    }
}

// Pin header SMD 1.27 mm tegak
module pin_header(x0, y0, x1, y1, h, n) {
    w = x1 - x0; l = y1 - y0;
    rowx = abs(w - n * 1.27) < abs(l - n * 1.27);
    cx = (x0 + x1) / 2; cy = (y0 + y1) / 2;
    spread = rowx ? l : w;
    translate([cx, cy, 0]) rotate(rowx ? 0 : 90) {
        color(C_BLACK) translate([-n * 1.27 / 2, -0.8, 0]) cube([n * 1.27, 1.6, 1.0]);
        for (i = [0 : n - 1]) {
            px = -(n - 1) * 1.27 / 2 + i * 1.27;
            color(C_GOLD) translate([px - 0.2, -0.2, 0]) cube([0.4, 0.4, h]);
            color(C_GOLD) translate([px - 0.2, (i % 2 == 0) ? -spread / 2 : 0, 0]) cube([0.4, spread / 2, 0.15]);
        }
    }
}

// Volume sederhana FC (untuk cek tabrakan): board + kotak semua komponen + plug.
module fc_volume(z0 = 0, plugs = true) {
    translate([0, 0, z0]) linear_extrude(PCB_THICK) polygon(PCB_OUTLINE);
    for (p = PCB_PARTS) {
        extra = !plugs ? 0 : (p[1] == "jst_ph" ? 3.0 : (p[1] == "picoblade" ? 2.0 : 0));
        hh = p[7] + (p[2] == "B" ? extra : 0);
        if (p[2] == "F") translate([p[3], p[4], z0 + PCB_THICK]) cube([p[5] - p[3], p[6] - p[4], hh]);
        else translate([p[3], p[4], z0 - hh]) cube([p[5] - p[3], p[6] - p[4], hh]);
    }
}

// pratinjau PCB saja jika file ini dibuka langsung
fc_board(0);
