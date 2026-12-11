// =====================================================================
//  DRONE MINI 65 mm  -  FC ESP32-S3 (ESP-Drone), motor brushed coreless, LiPo 1S
//  Model 3D rakitan + frame & tray baterai yang bisa dicetak 3D.
//
//  Satuan mm.  +X = kanan, +Y = DEPAN, +Z = atas.  z = 0 = alas frame.
//  PCB diambil dari pcb_data.scad (generator/gen_scad.py). Kalau PCB berubah,
//  jalankan ulang generator lalu render lagi file ini.
//
//  part = "assembly"        rakitan lengkap (default)
//         "exploded"        rakitan terurai
//         "frame"           frame saja, orientasi cetak  -> STL
//         "tray"            tray baterai, orientasi cetak (dibalik) -> STL
//         "pcb"             PCB saja
//         "check_prop_fc"   irisan sapuan prop x FC      (harus kosong)
//         "check_frame_fc"  irisan frame x FC + plug     (harus kosong)
//         "check_prop_frame" irisan sapuan prop x frame  (harus kosong)
//         "check_battery"   irisan baterai x frame/motor (harus kosong)
//         "cam_mount"       dudukan kamera FPV, orientasi cetak (kaki di bed) -> STL
//         "check_prop_camera"    irisan sapuan prop x kamera/dudukan/kabel/sekrup depan (harus kosong)
//         "check_camera_fc"      irisan kamera+dudukan x FC/frame/jalur USB (harus kosong)
//         "check_camera_antenna" irisan kamera+dudukan+kabel x area di atas & depan antena ESP32 (harus kosong)
//
//  Contoh CLI:  openscad -o frame.stl -D "part=\"frame\"" drone.scad
// =====================================================================

part = "assembly";

include <pcb_data.scad>
use <fc_pcb.scad>

/* [Ukuran utama] */
wheelbase   = 65;     // diagonal motor ke motor
prop_d      = 31;     // prop 31 mm (1.2"), 4 bilah
prop_blades = 4;
prop_pitch  = 20;     // sudut bilah, hanya visual
motor_d     = 7;      // coreless 0716/0720 = 7 mm, 0820 = 8 mm
motor_len   = 16;     // 0716 = 16, 0720/0820 = 20
shaft_d     = 0.8;
fit         = 0.10;   // press-fit: bore pod = motor_d - fit

/* [Frame] */
plate_t     = 1.2;    // tebal alas
duct_gap    = 1.0;    // celah ujung prop ke dinding duct
duct_wall   = 0.8;
post_d      = 3.2;    // tiang FC
post_hole   = 1.1;    // pilot sekrup M1.4 self-tapping
// Tinggi sisi bawah PCB dari alas frame. Sejak opsi C (J1-J5 jadi pad solder) yang membatasi
// adalah dioda SOD-123 D12/D13 (1.26 mm) di atas palang belakang: plate_t + 1.26 + 0.3.
// Dulu 9.5 mm karena konektor PH/PicoBlade tegak plus plug-nya.
fc_z        = 2.8;
bridge_h    = 8;      // tinggi jembatan antar-duct (depan & samping)
pod_wall    = 0.9;
arm_w       = 2.6;
duct_windows = true;  // jendela belah ketupat di bawah bidang prop (hemat berat)

/* [Baterai & tray] */
batt        = [12, 45, 7];   // lebar X, panjang Y, tebal Z (1S 250-300 mAh, PH2.0) - sesuaikan
batt_y      = 0;
tray_t      = 1.2;
tray_wall   = 0.8;
tray_len    = 40;

/* [Kamera FPV AIO + dudukan] */
// Kamera AIO analog 5.8 GHz (kamera + VTX jadi satu, 2 kabel daya ke pad J10 "CAM" di sisi atas FC).
// Default = BETAFPV H01/H02 (47 x 14.8 x 12.5 mm termasuk antena, 3.6 g). Ukur kamera aslinya lalu sesuaikan.
// Celah antar-prop depan di bidang prop hanya 14.4 mm (di Y = 23), jadi kamera duduk lebih ke belakang:
// di atas shield modul ESP32, di belakang area antena, dengan kedua dinding dudukan berdiri di kiri-kanan modul.
camera      = true;   // tampilkan kamera + dudukan di rakitan
cam_w       = 14.8;   // lebar badan (X)
cam_h       = 12.5;   // tinggi badan
cam_d       = 14.0;   // panjang badan dari muka depan ke belakang, tanpa lensa (perkiraan, cek kamera aslinya)
cam_lens_d  = 8.0;    // diameter lensa
cam_lens_l  = 3.0;    // lensa menonjol dari muka depan
cam_lens_z  = 0.55;   // tinggi sumbu lensa, pecahan dari cam_h
cam_ant_l   = 28;     // antena VTX (kawat) keluar dari belakang-atas
cam_tilt    = 20;     // sudut kamera, hidung ke atas (derajat). Ubah lalu cetak ulang dudukan.
cam_y       = 10.5;   // Y tepi bawah muka depan badan kamera
cam_fit     = 0.2;    // celah kamera ke dudukan per sisi (PETG/PLA). Untuk TPU boleh 0.
cm_wall     = 1.2;    // tebal dinding samping dudukan
cm_wall_h   = 8.0;    // tinggi dinding di atas alas kamera (tegak lurus alas)
cm_gap      = 0.25;   // celah dinding ke sisi modul U1
cm_foot_t   = 1.2;    // tebal kaki di bawah 2 sekrup FC depan (sekrup depan jadi 1.2 mm lebih panjang)
cm_bar_t    = 0.8;    // tebal minimum palang alas belakang
cm_stop     = [0.8, 4.0];  // penahan belakang: tebal, tinggi di atas alas kamera
cm_lip      = [0.8, 1.2];  // bibir depan: tebal, tinggi di atas alas kamera
cm_notch_w  = 6.0;    // takik kabel daya di penahan belakang
cm_strap    = [2.8, 1.4];  // lubang tali (Y x Z) untuk cable tie 2.5 mm atau karet, satu di tiap dinding
prop_margin = 0.5;    // jarak tambahan dudukan ke sapuan prop (di luar 0.3 mm milik prop_sweep)
ant_gap     = 1.0;    // kamera, dudukan, dan kabel minimal sejauh ini di belakang awal area antena ESP32
esp_ant     = 5.05;   // panjang area antena ESP32-S3-MINI-1 (datasheet v1.7)

$fn = 48;

// ---------------- turunan ----------------
mo         = wheelbase / (2 * sqrt(2));       // offset motor di X dan Y
r_in       = prop_d / 2 + duct_gap;
r_out      = r_in + duct_wall;
fc_top     = fc_z + PCB_THICK;
blade_c    = 3.4;                              // setengah lebar bilah
blade_t    = 0.35;                             // setengah tebal bilah
blade_half = blade_c * sin(prop_pitch) + blade_t * cos(prop_pitch);
// Lubang FC hanya 14.5 mm dari sumbu motor (< jari-jari prop 15.5), jadi FC harus di BAWAH
// bidang prop. Bilah dibuat lewat di atas seluruh modul ESP32 (2.4 mm) + celah top_clear.
esp_h      = 2.4;
top_clear  = 0.8;
prop_z     = fc_top + esp_h + top_clear + blade_half;  // bidang tengah bilah
hub_bot    = prop_z - 1.6;
pod_top    = hub_bot - 0.4;                    // bibir pod 0.4 mm di bawah hub prop
motor_top  = pod_top - 0.6;
duct_h     = prop_z + 2.6;
bore_d     = motor_d - fit;
pod_r      = bore_d / 2 + pod_wall;
batt_top   = -tray_t - 0.2;
batt_bot   = batt_top - batt[2];
HOLES      = [for (h = PCB_HOLES) [h[0], h[1]]];
HOLE_OFS   = abs(PCB_HOLES[0][0]);

// ---------------- turunan kamera ----------------
U1         = fc_part("U1");
cam_x      = (U1[3] + U1[5]) / 2;              // kamera di tengah modul ESP32 (2.5 mm kanan garis tengah)
ant_y0     = U1[6] - esp_ant;                  // awal area antena (Y); antena ada di depan garis ini
cm_z0      = fc_top + U1[7] + 0.3;             // sisi bawah palang alas = 0.3 mm di atas shield U1
cam_z      = cm_z0 + cm_bar_t + cam_d * sin(cam_tilt);   // Z tepi bawah muka depan kamera
cm_yb      = -cam_d - cam_fit - cm_stop[0];    // (lokal) sisi belakang penahan belakang
cm_yf      = cam_fit + cm_lip[0];              // (lokal) sisi depan bibir depan
cm_xl_lo   = U1[3] - cm_gap;                   // sisi dalam dinding di samping U1 (sampai PCB)
cm_xr_lo   = U1[5] + cm_gap;
cm_xl_hi   = cam_x - cam_w / 2 - cam_fit;      // sisi dalam dinding di atas U1 (rapat ke kamera)
cm_xr_hi   = cam_x + cam_w / 2 + cam_fit;

// [nama, x, y, arah (+1 = CCW dilihat dari atas, -1 = CW), konektor]
// arah mengikuti konvensi Crazyflie (M1 & M3 CCW) - cek ulang dengan dokumentasi ESP-Drone
MOTORS = [
    ["M1",  mo,  mo, +1, "J2"],   // depan-kanan
    ["M2",  mo, -mo, -1, "J3"],   // belakang-kanan
    ["M3", -mo, -mo, +1, "J4"],   // belakang-kiri
    ["M4", -mo,  mo, -1, "J5"],   // depan-kiri
];

C_FRAME = [0.17, 0.18, 0.20];
C_CCW   = [0.15, 0.60, 1.00];
C_CW    = [1.00, 0.45, 0.10];
C_MOTOR = [0.80, 0.80, 0.82];
C_BATT  = [0.16, 0.30, 0.68];
C_LABEL = [0.98, 0.80, 0.10];
C_SCREW = [0.70, 0.70, 0.72];

echo(str("prop_z=", prop_z, "  motor_top=", motor_top, "  duct_h=", duct_h,
         "  ukuran luar frame=", 2 * (mo + r_out + 0.8), " mm",
         "  jendela=", win_rows, "x", win_n, " b=", win_b, " a=", win_a, " dz=", win_dz));

// =====================================================================
//  FRAME
// =====================================================================
module fc_footprint_2d() {
    polygon(PCB_OUTLINE);
    for (p = PCB_PARTS) translate([p[3], p[4]]) square([p[5] - p[3], p[6] - p[4]]);
}

module duct(m) translate([m[1], m[2], 0]) difference() {
    union() {
        cylinder(r = r_out, h = duct_h, $fn = 120);
        translate([0, 0, duct_h - 1.8]) cylinder(r1 = r_out, r2 = r_out + 0.8, h = 0.8, $fn = 120);
        translate([0, 0, duct_h - 1.0]) cylinder(r = r_out + 0.8, h = 1.0, $fn = 120);
    }
    translate([0, 0, -1]) cylinder(r = r_in, h = duct_h + 2, $fn = 120);
    // kisi belah ketupat (baris selang-seling) di bawah bidang prop, lihat win_* di bawah
    if (duct_windows && win_rows > 0)
        for (row = [0 : win_rows - 1], i = [0 : win_n - 1])
            rotate((i + row / 2) * 360 / win_n)
                translate([r_in + duct_wall / 2, 0, win_z0 + row * win_dz]) rotate([0, 90, 0])
                    linear_extrude(4, center = true)
                        polygon([[win_b, 0], [0, win_a], [-win_b, 0], [0, -win_a]]);
}
// Kisi adaptif: mengisi pita dari atas alas sampai 1 mm di bawah bilah prop.
// Rusuk ~1 mm; setengah lebar <= setengah tinggi supaya sisi jendela >= 45 derajat (cetak tanpa support).
win_rib  = 1.0;
win_band = (prop_z - blade_half - 1) - (plate_t + 0.4);
win_rows = win_band >= 6.0 ? 2 : (win_band >= 3.6 ? 1 : 0);
win_b    = win_rows == 2 ? min(3.2, win_band / 3.4, (win_band - 1.0) / 3) : min(3.2, win_band / 2);
win_a    = min(2.8, win_b);                                              // setengah lebar
win_n    = floor(2 * PI * (r_in + duct_wall / 2) / (2 * win_a + win_rib)); // jendela per baris
win_s    = PI * (r_in + duct_wall / 2) / win_n;                          // setengah jarak antar jendela
win_dz   = win_b * (2 + win_rib * sqrt(1 / (win_a * win_a) + 1 / (win_b * win_b)) - win_s / win_a);
win_z0   = plate_t + 0.4 + win_b;
assert(win_rows == 0 || win_z0 + (win_rows - 1) * win_dz + win_b <= prop_z - blade_half - 0.9,
       "jendela duct masuk ke bidang prop");

module pod(m) translate([m[1], m[2], 0]) difference() {
    cylinder(r = pod_r, h = pod_top, $fn = 40);
    // celah jepit di sisi luar, supaya motor bisa ditekan masuk
    rotate(atan2(m[2], m[1])) translate([pod_r - 1.2, -0.4, -1]) cube([2, 0.8, pod_top - 2.5 + 1]);
}

module spokes(m) translate([m[1], m[2], 0])
    for (a = [120, -120]) rotate(atan2(-m[2], -m[1]) + a)
        translate([0, -0.6, 0]) cube([r_in + 0.4, 1.2, 2.0]);

module arm(m) {
    hp = [sign(m[1]) * HOLE_OFS, sign(m[2]) * HOLE_OFS];
    hull() {
        translate([hp[0], hp[1], 0]) cylinder(d = arm_w, h = plate_t);
        translate([m[1], m[2], 0]) cylinder(d = arm_w, h = plate_t);
    }
    hull() {   // rusuk penguat
        translate([hp[0], hp[1], 0]) cylinder(d = 0.9, h = plate_t + 1.6, $fn = 12);
        translate([m[1], m[2], 0]) cylinder(d = 0.9, h = plate_t + 1.6, $fn = 12);
    }
}

module bar(a, b, d = 2.4, h = plate_t) hull() {
    translate([a[0], a[1], 0]) cylinder(d = d, h = h, $fn = 20);
    translate([b[0], b[1], 0]) cylinder(d = d, h = h, $fn = 20);
}

module beams() {
    o = HOLE_OFS;
    bar([-o, o], [o, o]);                                   // palang depan
    // palang belakang memutar di belakang konektor baterai J1
    pts = [[-o, -o], [-6, -o], [-6, -17], [6, -17], [6, -o], [o, -o]];
    for (i = [0 : len(pts) - 2]) bar(pts[i], pts[i + 1]);
}

module bridges() {
    L = 2 * (mo - r_in) - 0.1;
    translate([-L / 2, mo - 0.5, 0]) cube([L, 1.0, bridge_h]);                 // depan
    for (s = [-1, 1]) translate([s * mo - 0.5, -L / 2, 0]) cube([1.0, L, bridge_h]); // samping
    translate([-L / 2, -mo - 0.8, 0]) cube([L, 1.6, plate_t]);                 // belakang, rendah (jalur kabel baterai)
}

module posts() for (h = HOLES) translate([h[0], h[1], 0]) {
    cylinder(d = post_d, h = fc_z, $fn = 24);
    cylinder(d1 = post_d + 1.0, d2 = post_d, h = 2, $fn = 24);
}

// ruang bebas di bawah pad solder J1-J5 untuk kabel baterai & motor (semua ketinggian)
module plug_keepouts() for (r = ["J1", "J2", "J3", "J4", "J5"]) {
    p = fc_part(r);
    translate([0, 0, -30]) linear_extrude(fc_z + 30)
        offset(delta = 0.5) translate([p[3], p[4]]) square([p[5] - p[3], p[6] - p[4]]);
}

// jalur colokan kabel USB-C dari kiri
module usb_keepout() {
    p = fc_part("J6");
    zc = fc_top + p[7] / 2;
    translate([-60, (p[4] + p[6]) / 2 - 6.5, zc - 3.6]) cube([60 + p[3] + 0.5, 13, 60]);
}

module frame() {
    difference() {
        union() {
            difference() {
                union() {
                    for (m = MOTORS) { duct(m); pod(m); spokes(m); arm(m); }
                    beams();
                    bridges();
                }
                // ruang FC di atas alas: sisi dalam duct dipotong
                translate([0, 0, plate_t]) linear_extrude(60) offset(r = 0.8) fc_footprint_2d();
                plug_keepouts();
                usb_keepout();
            }
            posts();
        }
        for (h = HOLES) translate([h[0], h[1], -1]) cylinder(d = post_hole, h = fc_z + 2, $fn = 16);
        for (m = MOTORS) translate([m[1], m[2], 0]) {
            translate([0, 0, -1]) cylinder(d = bore_d, h = pod_top - 0.6 + 1, $fn = 40);
            cylinder(d = 4.6, h = pod_top + 1, $fn = 32);         // lubang bibir atas untuk boss bearing
        }
    }
}

// =====================================================================
//  TRAY BATERAI (dibaut dari bawah ke tiang FC)
// =====================================================================
module tray() {
    o = HOLE_OFS;
    W2 = batt[0] / 2 + 0.2;
    difference() {
        union() {
            for (h = HOLES) translate([h[0], h[1], -tray_t]) cylinder(d = post_d + 0.6, h = tray_t, $fn = 24);
            for (s = [-1, 1]) translate([0, 0, -tray_t]) bar([s * o, -o], [s * o, o], 2.4, tray_t);
            for (y = [o, 0]) translate([0, 0, -tray_t]) bar([-o, y], [o, y], 2.4, tray_t);
            for (s = [-1, 1]) {
                // dinding kanal
                translate([s > 0 ? W2 : -W2 - tray_wall, -tray_len / 2, batt_bot - 0.8])
                    cube([tray_wall, tray_len, -(batt_bot - 0.8)]);
                // bibir penahan, chamfer 45 derajat supaya bisa dicetak terbalik tanpa support
                mirror([s > 0 ? 0 : 1, 0, 0]) translate([0, tray_len / 2, 0]) rotate([90, 0, 0])
                    linear_extrude(tray_len)
                        polygon([[W2 + 0.4, batt_bot - 0.8], [W2 - 1.4, batt_bot - 0.8], [W2 - 1.4, batt_bot],
                                 [W2 - 0.8, batt_bot], [W2, batt_bot + 0.8], [W2 + 0.4, batt_bot + 0.8]]);
            }
        }
        for (h = HOLES) translate([h[0], h[1], -tray_t - 1]) cylinder(d = 1.6, h = tray_t + 2, $fn = 16);
    }
}

// =====================================================================
//  KOMPONEN NON-CETAK
// =====================================================================
module motor(m) translate([m[1], m[2], motor_top - motor_len]) {
    color(C_MOTOR) cylinder(d = motor_d, h = motor_len, $fn = 40);
    color([0.12, 0.12, 0.12]) translate([0, 0, -0.01]) cylinder(d = motor_d + 0.02, h = 2.5, $fn = 40);
    color(m[3] > 0 ? C_CCW : C_CW) translate([0, 0, 3.2]) cylinder(d = motor_d + 0.04, h = 0.8, $fn = 40);
    color(C_MOTOR) translate([0, 0, motor_len]) cylinder(d = 2.4, h = 0.5, $fn = 20);
    color([0.55, 0.55, 0.57]) cylinder(d = shaft_d, h = motor_len + 4.5, $fn = 12);
}

module blade(dir) {
    r0 = 2.0; r1 = prop_d / 2;
    translate([(r0 + r1) / 2, 0, 0]) rotate([dir * prop_pitch, 0, 0])
        scale([(r1 - r0) / 2, blade_c, blade_t]) sphere(1, $fn = 32);
}

module prop(m) translate([m[1], m[2], prop_z]) color(m[3] > 0 ? C_CCW : C_CW, 0.85) {
    translate([0, 0, -1.6]) cylinder(d = 4.6, h = 3.2, $fn = 32);
    for (i = [0 : prop_blades - 1]) rotate(i * 360 / prop_blades + 20) blade(m[3]);
}

// e = tebal tambahan, L = panjang (default panjang baterai), berpusat di batt_y
module battery_shape(e = 0, L = 0) {
    r = 1.0; len_ = L > 0 ? L : batt[1];
    translate([0, batt_y, 0]) hull()
        for (sx = [-1, 1], sz = [0, 1])
            translate([sx * (batt[0] / 2 - r), len_ / 2, batt_bot + r + sz * (batt[2] - 2 * r)])
                rotate([90, 0, 0]) cylinder(r = r + e, h = len_, $fn = 20);
}

module battery() {
    color(C_BATT) battery_shape();
    color(C_LABEL) battery_shape(0.12, 18);
    color([0.1, 0.1, 0.1]) translate([0, batt_y, batt_bot - 0.2]) mirror([1, 0, 0]) rotate(90)
        linear_extrude(0.05) text("1S 300mAh", size = 2.4, halign = "center", valign = "center");
}

module wire(path, d = 0.6) for (i = [0 : len(path) - 2]) hull() {
    translate(path[i]) sphere(d / 2, $fn = 10);
    translate(path[i + 1]) sphere(d / 2, $fn = 10);
}

// pusat pad solder (dari PCB_PADS), nomor "1" = VBAT
function pad_row(ref, num, i = 0) =
    i >= len(PCB_PADS) ? undef : (PCB_PADS[i][0] == ref && PCB_PADS[i][1] == num ? PCB_PADS[i] : pad_row(ref, num, i + 1));
function pad_c(ref, num) = let(q = pad_row(ref, num)) [(q[3] + q[5]) / 2, (q[4] + q[6]) / 2];

module battery_wires() {
    zp = fc_z - 0.04;                       // permukaan pad di sisi bawah PCB
    ye = batt_y - batt[1] / 2;
    for (k = [0, 1]) {                      // k = 0: VBAT (merah) ke pad 1, k = 1: GND (hitam) ke pad 2
        c = pad_c("J1", k == 0 ? "1" : "2");
        x = (k == 0 ? -1.0 : 1.0);
        color(k == 0 ? [0.9, 0.1, 0.1] : [0.1, 0.1, 0.1])
            wire([[x, ye + 0.5, batt_bot + batt[2] / 2], [x, ye - 1.2, batt_bot + batt[2] / 2],
                  [x, ye - 1.2, batt_top + 0.6], [x, c[1] - 1.5, batt_top + 0.6],
                  [c[0], c[1], zp - 0.6], [c[0], c[1], zp]]);
    }
}

module motor_wires(m) {
    sx = sign(m[1]); sy = sign(m[2]);
    zb = motor_top - motor_len;
    zp = fc_z - 0.04;
    u = 1 / sqrt(2);
    // [kabel +, kabel -]: CCW putih/hitam, CW merah/biru (konvensi motor 7 mm Crazyflie)
    cols = m[3] > 0 ? [[0.95, 0.95, 0.95], [0.08, 0.08, 0.08]] : [[0.90, 0.10, 0.10], [0.10, 0.30, 0.90]];
    for (k = [0, 1]) {
        c = pad_c(m[4], k == 0 ? "1" : "2");
        px = abs(c[0]); py = abs(c[1]);
        o = k == 0 ? -0.35 : 0.35;
        q = [
            [mo - 1.2 * u + o * u, mo - 1.2 * u - o * u, zb + 0.3],
            [mo - 1.2 * u + o * u, mo - 1.2 * u - o * u, zb - 0.8],
            [mo - 2.95 * u + o * u, mo - 6.75 * u - o * u, zb - 0.8],
            [mo - 2.95 * u + o * u, mo - 6.75 * u - o * u, 2.0],
            [14.6 + o * u, 10.6 - o * u, 2.0],
            [px, py, zp - 0.8],
            [px, py, zp],
        ];
        color(cols[k]) wire([for (v = q) [sx * v[0], sy * v[1], v[2]]]);
    }
}

// dz_cam: geser tambahan sekrup depan (yang juga menjepit kaki dudukan kamera)
module screws(dz_top = 0, dz_bot = 0, dz_cam = 0) color(C_SCREW) for (h = HOLES) {
    translate([h[0], h[1], fc_top + dz_top + (camera && h[1] > 0 ? cm_foot_t + dz_cam : 0)]) cylinder(d = 2.6, h = 0.9, $fn = 20);
    translate([h[0], h[1], -tray_t - 0.9 + dz_bot]) cylinder(d = 2.6, h = 0.9, $fn = 20);
}

// =====================================================================
//  KAMERA FPV AIO + DUDUKAN (dicetak terpisah, dijepit 2 sekrup FC depan)
// =====================================================================
// Lokal kamera -> dunia. Lokal: x kanan (0 = tengah kamera), y maju (muka depan di 0, badan di y < 0),
// z tegak lurus alas kamera (alas di 0). Kamera diputar cam_tilt pada sumbu X (hidung ke atas).
function cw(v) = [cam_x + v[0],
                  cam_y + v[1] * cos(cam_tilt) - v[2] * sin(cam_tilt),
                  cam_z + v[1] * sin(cam_tilt) + v[2] * cos(cam_tilt)];
function cyz(ly, lz) = let(p = cw([0, ly, lz])) [p[1], p[2]];
module cam_frame() translate([cam_x, cam_y, cam_z]) rotate([cam_tilt, 0, 0]) children();

// Y terjauh ke depan yang masih sejauh m di luar sapuan prop depan, untuk titik di |X| = xa
function prop_free_y(xa, m) = let(R = prop_d / 2 + 0.3 + m, dx = mo - xa)
    dx >= R ? 1e3 : mo - sqrt(R * R - dx * dx);

module xbox(xr, z0, z1) translate([xr[0], -60, z0]) cube([xr[1] - xr[0], 120, z1 - z0]);
module yz_extrude(x0, x1) translate([x0, 0, 0]) rotate([90, 0, 90]) linear_extrude(x1 - x0) children();

function cm_wall_xo(s) = s < 0 ? min(cm_xl_lo, cm_xl_hi) - cm_wall : max(cm_xr_lo, cm_xr_hi) + cm_wall;
function cm_wall_yf(s) = min(cyz(cm_yf, 0)[0], prop_free_y(abs(cm_wall_xo(s)), prop_margin));

// Dinding samping (s = -1 kiri, +1 kanan). Profil YZ: kaki di PCB, tepi depan tegak (dibatasi sapuan prop),
// tepi atas sejajar alas kamera, tepi belakang mengikuti penahan belakang (condong cam_tilt, aman dicetak).
// Di samping U1 dinding turun sampai PCB; di atas cm_z0 dinding bergeser ke kamera dengan kemiringan 45 derajat.
module cm_wall(s) {
    lo_in = s < 0 ? cm_xl_lo : cm_xr_lo;
    hi_in = s < 0 ? cm_xl_hi : cm_xr_hi;
    lo = s < 0 ? [lo_in - cm_wall, lo_in] : [lo_in, lo_in + cm_wall];
    hi = s < 0 ? [hi_in - cm_wall, hi_in] : [hi_in, hi_in + cm_wall];
    dz = abs(hi_in - lo_in);
    lz = (cm_z0 - cam_z - cm_yb * sin(cam_tilt)) / cos(cam_tilt);   // lokal z penahan pada Z = cm_z0
    r_lo = cyz(cm_yb, lz);
    yf = cm_wall_yf(s);
    prof = [[r_lo[0], fc_top], [yf, fc_top], [yf, cyz(cm_yf, cm_lip[1])[1]],
            cyz(cm_yf, cm_wall_h), cyz(cm_yb, cm_wall_h), r_lo];
    difference() {
        intersection() {
            yz_extrude(min(lo[0], hi[0]) - 1, max(lo[1], hi[1]) + 1) polygon(prof);
            union() {
                xbox(lo, fc_top - 1, cm_z0);
                hull() { xbox(lo, cm_z0 - 0.01, cm_z0); xbox(hi, cm_z0 + dz, cm_z0 + dz + 0.01); }
                xbox(hi, cm_z0 + dz, 100);
            }
        }
        // lengkung di atas komponen sisi atas yang ada di bawah kaki dinding, selebar tebal dinding
        // (tanpa ini tersisa sirip tipis di samping komponen)
        for (p = PCB_PARTS) if (p[2] == "F" && p[5] > lo[0] && p[3] < lo[1])
            translate([lo[0] - 0.01, p[4] - 0.2, fc_top - 1]) cube([cm_wall + 0.02, p[6] - p[4] + 0.4, 1 + p[7] + 0.25]);
    }
}

// Palang alas belakang + penahan belakang, palang alas depan + bibir depan. Sisi bawah palang datar
// (jembatan antar-dinding saat dicetak); permukaan atasnya miring cam_tilt = alas kamera.
module cm_cradle() {
    xs = [min(cm_xl_lo, cm_xl_hi) - 0.3, max(cm_xr_lo, cm_xr_hi) + 0.3];
    zf = cw([0, -2.2, 0])[2] - 1.0;
    intersection() {
        xbox(xs, cm_z0, 100);
        difference() {
            cam_frame() {
                translate([-50, cm_yb, -10]) cube([100, -cm_yb - cam_d + 2.2, 10]);
                translate([-50, cm_yb, -10]) cube([100, cm_stop[0], 10 + cm_stop[1]]);
            }
            cam_frame() translate([-2.6 - cm_notch_w / 2, cm_yb - 1, 0]) cube([cm_notch_w, cm_stop[0] + 2, 20]);
        }
    }
    intersection() {
        xbox(xs, zf, 100);
        cam_frame() {
            translate([-50, -2.2, -10]) cube([100, 2.2 + cm_yf, 10]);
            translate([-50, cam_fit, -1]) cube([100, cm_lip[0], 1 + cm_lip[1]]);
        }
    }
}

// Kaki: cincin di 2 lubang FC depan (dijepit sekrup FC), disambung ke kaki dinding. Tebal cm_foot_t,
// lewat di bawah piringan prop (kepala sekrup tetap di bawah sapuan prop).
module cm_feet() {
    t = cm_foot_t;
    for (h = HOLES) if (h[1] > 0) translate([h[0], h[1], fc_top]) cylinder(d = 3.4, h = t, $fn = 32);
    hull() {   // kanan-depan
        translate([cm_xr_lo, cm_wall_yf(1) - 2.0, fc_top]) cube([cm_wall, 2.0, t]);
        translate([HOLE_OFS, HOLE_OFS, fc_top]) cylinder(d = 3.0, h = t, $fn = 32);
    }
    // kiri-depan: lewat di belakang pad kamera J10 supaya sambungan solder kabelnya bebas
    j = fc_part("J10");
    y1 = j[4] - 0.4; y0 = y1 - 1.6; xa = -HOLE_OFS + 0.6;
    translate([xa, y0, fc_top]) cube([cm_xl_lo - cm_wall + 0.5 - xa, y1 - y0, t]);
    hull() {
        translate([xa, y0, fc_top]) cube([1.2, y1 - y0, t]);
        translate([-HOLE_OFS, HOLE_OFS, fc_top]) cylinder(d = 3.0, h = t, $fn = 32);
    }
}

// ruang yang tidak boleh diisi dudukan: komponen sisi atas + 0.2 mm (dinding jadi melengkung di atas tombol
// dan R6), pad J10 + solder kabel, dan lubang sekrup
module cm_clearance() {
    for (p = PCB_PARTS) if (p[2] == "F")
        translate([p[3] - 0.2, p[4] - 0.2, fc_top - 1])
            cube([p[5] - p[3] + 0.4, p[6] - p[4] + 0.4, 1 + (p[1] == "pad" ? 1.5 : p[7] + 0.25)]);
    for (h = HOLES) translate([h[0], h[1], -1]) cylinder(d = 1.6, h = 50, $fn = 16);
}

// lubang tali di kedua dinding, di bawah tengah kamera (tali lewat di bawah alas kamera, di atas shield U1)
module cm_strap_slots() {
    c = cw([0, -cam_d / 2, 0]);
    zs = (cm_z0 + c[2]) / 2 - cm_strap[1] / 2;
    translate([-60, c[1] - cm_strap[0] / 2, zs]) cube([120, cm_strap[0], cm_strap[1]]);
}

module cam_mount() difference() {
    union() { cm_wall(-1); cm_wall(1); cm_cradle(); cm_feet(); }
    cm_clearance();
    cm_strap_slots();
}

module rbox(s, r) hull() for (x = [r, s[0] - r], z = [r, s[2] - r])
    translate([x, 0, z]) rotate([-90, 0, 0]) cylinder(r = r, h = s[1], $fn = 16);

module fpv_camera() {
    cam_frame() {
        color([0.09, 0.09, 0.10]) translate([-cam_w / 2, -cam_d * 0.45, 0]) rbox([cam_w, cam_d * 0.45, cam_h], 1.0);
        color([0.20, 0.21, 0.24]) translate([-cam_w / 2 + 0.3, -cam_d, 0.3]) rbox([cam_w - 0.6, cam_d * 0.55 + 0.01, cam_h - 0.6], 0.8);
        translate([0, 0, cam_h * cam_lens_z]) rotate([-90, 0, 0]) {
            color([0.05, 0.05, 0.06]) cylinder(d = cam_lens_d, h = cam_lens_l, $fn = 40);
            color([0.25, 0.42, 0.75]) translate([0, 0, cam_lens_l]) cylinder(d = cam_lens_d * 0.6, h = 0.05, $fn = 30);
        }
    }
    a0 = cw([0, -cam_d + 1.5, cam_h - 0.5]);   // antena VTX: dari belakang-atas, condong 45 derajat ke belakang
    color([0.12, 0.12, 0.12]) wire([a0, a0 + cam_ant_l * [0, -cos(45), sin(45)]], 1.0);
}

// kabel daya: keluar di belakang-bawah kamera lewat takik penahan, ke kiri di belakang dinding kiri,
// maju di luar dinding kiri (di atas USB-C), lalu turun ke pad J10 "+" (merah) dan "-" (hitam)
module cam_wires() {
    zw = fc_top + max(fc_part("J6")[7], fc_part("J7")[7]) + 0.7;   // di atas USB-C dan header J7 (kalau dipasang)
    xw = cm_xl_lo - cm_wall - 0.6;
    for (k = [0, 1]) {
        c  = pad_c("J10", k == 0 ? "1" : "2");
        lx = -2.2 - 0.8 * k;
        e  = cw([lx, -cam_d - 0.1, 1.2]);
        b  = cw([lx, cm_yb - 1.0, 1.2]);
        xk = xw - 0.8 * k;
        color(k == 0 ? [0.9, 0.1, 0.1] : [0.1, 0.1, 0.1])
            wire([e, b, [xk, b[1], zw], [xk, c[1] - 1.5, zw], [c[0], c[1] - 0.3, fc_top + 1.2], [c[0], c[1], fc_top + 0.3]]);
    }
}

// area yang harus bebas kamera/kabel/dudukan: di atas area antena ESP32 (dari atas modul, mundur ant_gap)
// dan di depan ujung antena; keduanya 1 mm lebih lebar dari modul di kiri-kanan
module antenna_keepout() {
    x0 = U1[3] - 1; w = U1[5] - U1[3] + 2;
    translate([x0, ant_y0 - ant_gap, fc_top + U1[7]]) cube([w, 100, 100]);   // di atas antena
    translate([x0, U1[6], fc_z - 3]) cube([w, 100, 100]);                    // di depan antena
}

module camera_all() { cam_mount(); fpv_camera(); cam_wires(); for (h = HOLES) if (h[1] > 0) screws_at(h); }
module screws_at(h) translate([h[0], h[1], fc_top + cm_foot_t]) cylinder(d = 2.6, h = 0.9, $fn = 20);

C_MOUNT = [0.50, 0.22, 0.62];
echo(str("kamera: x=", cam_x, " depan-bawah y=", cam_y, " z=", cam_z,
         "  puncak z=", cw([0, 0, cam_h])[2],
         "  lensa paling depan y=", cw([0, cam_lens_l, cam_h * cam_lens_z - cam_lens_d / 2])[1],
         "  awal antena y=", ant_y0, "  palang z0=", cm_z0,
         "  dinding kanan s/d y=", cm_wall_yf(1), "  kiri s/d y=", cm_wall_yf(-1)));

module prop_sweep() for (m = MOTORS)
    translate([m[1], m[2], prop_z - blade_half - 0.3])
        cylinder(r = prop_d / 2 + 0.3, h = 2 * blade_half + 0.6, $fn = 64);

// =====================================================================
//  RAKITAN
// =====================================================================
module assembly(ex = 0) {
    color(C_FRAME) frame();
    color(C_FRAME) translate([0, 0, -12 * ex]) tray();
    translate([0, 0, 14 * ex]) fc_board(fc_z, ex == 0);
    screws(20 * ex, -18 * ex, 16 * ex);
    if (camera) {
        color(C_MOUNT) translate([0, 0, 26 * ex]) cam_mount();
        translate([0, 0, 40 * ex]) fpv_camera();
        if (ex == 0) cam_wires();
    }
    for (m = MOTORS) {
        translate([0, 0, -10 * ex]) motor(m);
        translate([0, 0, 24 * ex]) prop(m);
    }
    translate([0, 0, -22 * ex]) battery();
    if (ex == 0) { battery_wires(); for (m = MOTORS) motor_wires(m); }
}

if (part == "assembly")              assembly(0);
else if (part == "exploded")         assembly(1);
else if (part == "frame")            frame();
else if (part == "tray")             mirror([0, 0, 1]) tray();
else if (part == "pcb")              fc_board(0);
else if (part == "check_prop_fc")    intersection() { prop_sweep(); fc_volume(fc_z); }
else if (part == "check_frame_fc")   intersection() { frame(); translate([0, 0, 0.01]) fc_volume(fc_z); }
else if (part == "check_prop_frame") intersection() { prop_sweep(); frame(); }
else if (part == "check_battery")    intersection() { battery_shape(); union() { frame(); for (m = MOTORS) motor(m); } }
else if (part == "cam_mount")        translate([0, 0, -fc_top]) cam_mount();
else if (part == "check_prop_camera")    intersection() { prop_sweep(); camera_all(); }
else if (part == "check_camera_fc")      intersection() {
    union() { cam_mount(); fpv_camera(); }
    union() { translate([0, 0, -0.01]) fc_volume(fc_z); frame(); usb_keepout(); }
}
else if (part == "check_camera_antenna") intersection() { antenna_keepout(); union() { cam_mount(); fpv_camera(); cam_wires(); } }
else assert(false, str("part tidak dikenal: ", part));
