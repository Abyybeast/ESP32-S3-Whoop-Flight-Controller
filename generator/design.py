"""Netlist & parts for the ESP32-S3 brushed 1S whoop flight controller.
Every part: ref, symbol kind, value, footprint, MPN, pins {number: net}.
net None  -> no-connect.
"""

FP_R0402 = "Resistor_SMD:R_0402_1005Metric"
FP_R0201 = "Resistor_SMD:R_0201_0603Metric"
FP_C0402 = "Capacitor_SMD:C_0402_1005Metric"
FP_C0201 = "Capacitor_SMD:C_0201_0603Metric"
FP_C0603 = "Capacitor_SMD:C_0603_1608Metric"
FP_C0805 = "Capacitor_SMD:C_0805_2012Metric"
FP_LED = "LED_SMD:LED_0603_1608Metric"
FP_SOD123 = "Diode_SMD:D_SOD-123"
FP_SOT23 = "Package_TO_SOT_SMD:SOT-23"
FP_SW = "Button_Switch_SMD:SW_SPST_B3U-1000P"
# J1-J5 sejak 2026-11-28 (opsi C): bukan konektor lagi, tapi pad solder kabel di library proyek
# drone.pretty (dibuat fix_solderpads.py). Dulu: JST PH B2B-PH-SM4-TB dan Molex PicoBlade 53398 tegak.
PAD_MPN = "- (pad solder, tanpa konektor)"

# Nomor LCSC per (nilai, footprint). Semua sudah dicek di halaman produk lcsc.com pada 2026-11-29.
# Isinya: (LCSC, MPN sebenarnya + catatan). Dipakai generator/gen_bom.py.
LCSC = {
    ("22uF", "C_0805_2012Metric"): ("C45783", "Samsung CL21A226MAQNNNE, 22uF 25V X5R"),
    ("B5819W", "D_SOD-123"): ("C8598", "JSCJ B5819W SL, 40V 1A"),
    ("DMG2305UX", "SOT-23"): ("C150470", "Diodes DMG2305UX-7"),
    ("100k", "R_0402_1005Metric"): ("C25741", "UNI-ROYAL 0402WGF1003TCE, 1%"),
    ("TPS63001DRCR", "Texas_DRC0010J"): ("C28060", "TI TPS63001DRCR"),
    ("2.2uH", "L_1008_2520Metric"): ("C576403", "Murata DFE252012F-2R2M=P2, 2.3A, Isat 3.6A, 82mOhm"),
    ("10uF", "C_0603_1608Metric"): ("C19702", "Samsung CL10A106KP8NNNC, 10V X5R"),
    ("100nF", "C_0402_1005Metric"): ("C1525", "Samsung CL05B104KO5NNNC, 16V X7R"),
    ("100nF", "C_0201_0603Metric"): ("C76939", "Murata GRM033R61E104KE14D, 25V X5R"),
    ("ESP32-S3-MINI-1-N8", "ESP32-S2-MINI-1"): ("C2913206", "Espressif ESP32-S3-MINI-1-N8"),
    ("10k", "R_0402_1005Metric"): ("C25744", "UNI-ROYAL 0402WGF1002TCE, 1%"),
    ("1uF", "C_0402_1005Metric"): ("C52923", "Samsung CL05A105KA5NQNC, 25V X5R"),
    ("RESET", "SW_SPST_B3U-1000P"): ("C231329", "Omron B3U-1000P"),
    ("BOOT", "SW_SPST_B3U-1000P"): ("C231329", "Omron B3U-1000P"),
    ("1k", "R_0402_1005Metric"): ("C11702", "UNI-ROYAL 0402WGF1001TCE, 1%"),
    ("330", "R_0402_1005Metric"): ("C25104", "UNI-ROYAL 0402WGF3300TCE, 1% (LED hijau/biru, dicek 2026-11-29)"),
    ("RED", "LED_0603_1608Metric"): ("C2286", "KENTO KT-0603R"),
    ("GREEN", "LED_0603_1608Metric"): ("C72043", "Everlight 19-217/GHC-YR1S2/3T (Vf ~3.0-3.3V)"),
    ("BLUE", "LED_0603_1608Metric"): ("C72041", "Everlight 19-217/BHC-ZL1M2RY/3T"),
    ("MPU-6050", "InvenSense_QFN-24_4x4mm_P0.5mm"): ("C24112", "TDK InvenSense MPU-6050"),
    ("2.2nF", "C_0402_1005Metric"): ("C1531", "FH 0402B222K500NT, 50V X7R (CPOUT wajib >=50V)"),
    ("10nF", "C_0402_1005Metric"): ("C15195", "Samsung CL05B103KB5NNNC, 50V X7R"),
    ("4.7uF", "C_0603_1608Metric"): ("C19666", "Samsung CL10A475KO8NNNC, 16V X5R"),
    ("4.7k", "R_0402_1005Metric"): ("C25900", "UNI-ROYAL 0402WGF4701TCE, 1%"),
    ("AO3400A", "SOT-23"): ("C20917", "AOS AO3400A"),
    ("47", "R_0402_1005Metric"): ("C25118", "UNI-ROYAL 0402WGF470JTCE, 5% (cukup untuk resistor gate)"),
    ("USB-C", "USB_C_Receptacle_HRO_TYPE-C-31-M-12"): ("C165948", "Korean Hroparts TYPE-C-31-M-12"),
    ("5.1k", "R_0402_1005Metric"): ("C25905", "UNI-ROYAL 0402WGF5101TCE, 1%"),
    ("USBLC6-2SC6", "SOT-23-6"): ("C7519", "ST USBLC6-2SC6"),
    ("100", "R_0201_0603Metric"): ("C270366", "UNI-ROYAL 0201WMF1000TEE, 1% (filter VINA, dicek 2026-11-29)"),
    # J1-J5 dan J7-J9 tidak dirakit (pad saja), jadi tidak perlu nomor LCSC.
}

parts = []


def add(ref, kind, value, fp, mpn, pins, group, note="", bom=True):
    parts.append(dict(ref=ref, kind=kind, value=value, fp=fp, mpn=mpn,
                      pins=pins, group=group, note=note, bom=bom))


def R(ref, val, a, b, group, fp=FP_R0402, mpn=""):
    add(ref, "R", val, fp, mpn or f"0402 {val} 1%", {"1": a, "2": b}, group)


def C(ref, val, a, b, group, fp=FP_C0402, mpn=""):
    add(ref, "C", val, fp, mpn or f"{val} X5R/X7R", {"1": a, "2": b}, group)


# ---------------- POWER ----------------
G = "power"
add("J1", "CONN2", "BATT 1S", "drone:SolderPad_Batt_J1",
    PAD_MPN, {"1": "VBAT", "2": "GND"}, G, "Pigtail baterai disolder; '+' = VBAT", bom=False)
C("C1", "22uF", "VBAT", "GND", G, FP_C0805, "22uF 10V X5R 0805")
C("C2", "22uF", "VBAT", "GND", G, FP_C0805, "22uF 10V X5R 0805")
# Power path: USB -> Schottky -> VSYS ; Battery -> PMOS ideal diode -> VSYS
add("D5", "D", "B5819W", FP_SOD123, "B5819W", {"1": "VSYS", "2": "VBUS"}, G)
add("Q5", "PMOS", "DMG2305UX", FP_SOT23, "DMG2305UX-7",
    {"1": "VBUS", "2": "VSYS", "3": "VBAT"}, G, "Ideal-diode baterai; mati saat USB colok")
R("R20", "100k", "VBUS", "GND", G)
# Buck-boost 3.3V fixed: TPS63001 (DRC VSON-10), FB tied to VOUT, up to 800 mA in boost
add("U2", "TPS63001", "TPS63001DRCR", "Package_SON:Texas_DRC0010J",
    "TPS63001DRCR",
    {"1": "+3V3", "2": "BB_L2", "3": "GND", "4": "BB_L1", "5": "VSYS", "6": "VSYS",
     "7": "GND", "8": "VINA", "9": "GND", "10": "+3V3", "11": "GND"}, G,
    "Fixed 3.3 V; PS/SYNC=GND (power save); EP=PGND; VINA lewat filter RC R29/C18")
add("L1", "L", "2.2uH", "Inductor_SMD:L_1008_2520Metric", "Murata DFE252012F-2R2M (>=1.5 A)",
    {"1": "BB_L1", "2": "BB_L2"}, G)
C("C4", "10uF", "VSYS", "GND", G, FP_C0603, "10uF 10V X5R 0603")
C("C5", "10uF", "VSYS", "GND", G, FP_C0603, "10uF 10V X5R 0603")
C("C6", "22uF", "+3V3", "GND", G, FP_C0805, "22uF 10V X5R 0805")
C("C7", "22uF", "+3V3", "GND", G, FP_C0805, "22uF 10V X5R 0805")
# Battery sense VBAT/2
R("R3", "100k", "VBAT", "VBAT_SENSE", G)
R("R4", "100k", "VBAT_SENSE", "GND", G)
C("C8", "100nF", "VBAT_SENSE", "GND", G)

# ---------------- MCU ----------------
G = "mcu"
esp = {"3": "+3V3", "45": "EN", "4": "BOOT", "5": "EXT_IO1", "6": "VBAT_SENSE",
       "7": "M3_G", "8": "M4_G", "9": "M1_G", "10": "M2_G",
       "11": "LED_B", "12": "LED_R", "13": "LED_G",
       "14": "I2C0_SCL", "15": "I2C0_SDA", "16": "IMU_INT",
       "23": "USB_D_N", "24": "USB_D_P",
       "29": "SPI_CS", "31": "SPI_MOSI", "32": "SPI_CLK", "33": "SPI_MISO",
       "34": "BUZ_N", "35": "BUZ_P", "36": "I2C1_SDA", "37": "I2C1_SCL",
       "39": "U0TXD", "40": "U0RXD"}
for p in ["17", "18", "19", "20", "21", "22", "25", "26", "27", "28", "30", "38", "41", "44"]:
    esp[p] = None
esp["1"] = "GND"  # GND (other GND pins stacked in symbol)
add("U1", "ESP32S3MINI", "ESP32-S3-MINI-1-N8", "RF_Module:ESP32-S2-MINI-1",
    "ESP32-S3-MINI-1-N8", esp, G, "Footprint S2-MINI-1: land pattern & nomor pin sudah dicek sama dgn datasheet S3-MINI-1 v1.7 (2026-11-29)")
C("C9", "10uF", "+3V3", "GND", G, FP_C0603)
C("C10", "100nF", "+3V3", "GND", G)
R("R6", "10k", "+3V3", "EN", G)
C("C11", "1uF", "EN", "GND", G)
R("R7", "10k", "+3V3", "BOOT", G)
add("SW1", "SW", "RESET", FP_SW, "Omron B3U-1000P", {"1": "EN", "2": "GND"}, G)
add("SW2", "SW", "BOOT", FP_SW, "Omron B3U-1000P", {"1": "BOOT", "2": "GND"}, G)
# R hijau/biru 330 Ohm sejak 2026-11-29: Vf LED hijau/biru ~2.7-3.0 V pada arus kecil, jadi dengan 1k arusnya
# hanya ~0.3 mA (redup). 330 Ohm -> ~1-2 mA, seimbang dengan merah 1k (~1.4 mA).
for i, (col, gpio_net, rval) in enumerate([("RED", "LED_R", "1k"), ("GREEN", "LED_G", "330"), ("BLUE", "LED_B", "330")]):
    R(f"R{8+i}", rval, gpio_net, f"{gpio_net}_A", G)
    add(f"D{1+i}", "LED", col, FP_LED, f"0603 LED {col.lower()}",
        {"1": "GND", "2": f"{gpio_net}_A"}, G)

# ---------------- IMU ----------------
G = "imu"
mpu = {"13": "+3V3", "8": "+3V3", "18": "GND", "1": "GND", "9": "GND", "11": "GND",
       "10": "REGOUT", "20": "CPOUT", "23": "I2C0_SCL", "24": "I2C0_SDA", "12": "IMU_INT"}
for p in ["2", "3", "4", "5", "6", "7", "14", "15", "16", "17", "19", "21", "22"]:
    mpu[p] = None
add("U3", "MPU6050", "MPU-6050", "Sensor_Motion:InvenSense_QFN-24_4x4mm_P0.5mm",
    "TDK InvenSense MPU-6050", mpu, G, "Alamat I2C 0x68 (AD0=GND)")
# C12 0201: satu-satunya celah courtyard di dekat pin 10 (antara D14, Q1, C14, U3) terlalu sempit untuk 0402
C("C12", "100nF", "REGOUT", "GND", G, FP_C0201)
C("C13", "2.2nF", "CPOUT", "GND", G)
C("C14", "100nF", "+3V3", "GND", G)
C("C15", "10nF", "+3V3", "GND", G)
C("C16", "4.7uF", "+3V3", "GND", G, FP_C0603)
R("R11", "4.7k", "+3V3", "I2C0_SCL", G)
R("R12", "4.7k", "+3V3", "I2C0_SDA", G)
R("R13", "4.7k", "+3V3", "I2C1_SCL", G)
R("R14", "4.7k", "+3V3", "I2C1_SDA", G)

# ---------------- MOTORS ----------------
G = "motor"
for n in range(1, 5):
    add(f"Q{n}", "NMOS", "AO3400A", FP_SOT23, "AOS AO3400A",
        {"1": f"M{n}_GATE", "2": "GND", "3": f"M{n}_NEG"}, G)
    R(f"R{20+n*2-1}", "47", f"M{n}_G", f"M{n}_GATE", G)        # R21,R23,R25,R27
    R(f"R{20+n*2}", "10k", f"M{n}_GATE", "GND", G)             # R22,R24,R26,R28
    add(f"D{10+n}", "D", "B5819W", FP_SOD123, "B5819W", {"1": "VBAT", "2": f"M{n}_NEG"}, G)
    add(f"J{1+n}", "CONN2", f"MOTOR{n}", f"drone:SolderPad_Motor_J{1+n}", PAD_MPN,
        {"1": "VBAT", "2": f"M{n}_NEG"}, G, "Kabel motor disolder; '+' = VBAT", bom=False)

# ---------------- USB ----------------
G = "usb"
add("J6", "USBC", "USB-C", "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
    "HRO TYPE-C-31-M-12",
    {"A4": "VBUS", "A1": "GND", "A5": "CC1", "B5": "CC2", "A6": "USB_D_P", "B6": "USB_D_P",
     "A7": "USB_D_N", "B7": "USB_D_N", "A8": None, "B8": None}, G)
R("R15", "5.1k", "CC1", "GND", G)
R("R16", "5.1k", "CC2", "GND", G)
add("U4", "USBLC6", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6", "ST USBLC6-2SC6",
    {"1": "USB_D_P", "2": "GND", "3": "USB_D_N", "4": "USB_D_N", "5": "VBUS", "6": "USB_D_P"}, G)
C("C17", "4.7uF", "VBUS", "GND", G, FP_C0603)

# ---------------- EXPANSION ----------------
G = "ext"
# J7-J9 sejak 2026-11-29: hanya pad, TIDAK dirakit JLC (bom=False, dikecualikan dari BOM dan file posisi).
# Kabel buzzer/UART atau header 1.27 mm disolder manual kalau perlu.
add("J7", "CONN2", "BUZZER", "Connector_PinHeader_1.27mm:PinHeader_1x02_P1.27mm_Vertical_SMD_Pin1Left",
    "pad buzzer piezo", {"1": "BUZ_P", "2": "BUZ_N"}, G, bom=False)
add("J8", "CONN10", "EXPANSION", "Connector_PinHeader_1.27mm:PinHeader_1x10_P1.27mm_Vertical_SMD_Pin1Left",
    "header 1.27mm 1x10",
    {"1": "+3V3", "2": "GND", "3": "I2C1_SDA", "4": "I2C1_SCL", "5": "SPI_CS",
     "6": "SPI_CLK", "7": "SPI_MOSI", "8": "SPI_MISO", "9": "EXT_IO1", "10": "GND"}, G,
    "Untuk deck PMW3901 + VL53L1X", bom=False)
add("J9", "CONN3", "UART", "Connector_PinHeader_1.27mm:PinHeader_1x03_P1.27mm_Vertical_SMD_Pin1Left",
    "test pad UART", {"1": "U0TXD", "2": "U0RXD", "3": "GND"}, G, bom=False)
# J10 sejak 2026-11-29: pad solder daya kamera FPV AIO 5.8 GHz (mis. BETAFPV H01, Caddx Beetle; 2.5/2.9-5.5 V),
# langsung dari VBAT 1S. Di sisi atas depan-kiri.
add("J10", "CONN2", "CAM", "drone:SolderPad_Cam_J10", PAD_MPN, {"1": "VBAT", "2": "GND"}, G,
    "Daya kamera FPV AIO: '+' = VBAT, '-' = GND", bom=False)

# BAGIAN BARU SELALU DITAMBAH DI SINI (paling akhir): UUID skematik dibuat berurutan, jadi menyisipkan
# bagian di tengah akan menggeser UUID dan memutus tautan PCB.
# R29/C18 (2026-11-29): filter RC VINA TPS63001 sesuai aplikasi tipikal TI (SLVS520C, Table 1: 100 Ohm + 0.1 uF).
# 0201 karena celah courtyard antara U2 dan U3 hanya 1.81 mm. Dipasang oleh fix_vina.py.
R("R29", "100", "VSYS", "VINA", "power", FP_R0201, "UNI-ROYAL 0201WMF1000TEE")
C("C18", "100nF", "VINA", "GND", "power", FP_C0201)

# hidden stacked pins (same net as the visible one)
STACK = {
    "ESP32S3MINI": {"1": ["2", "42", "43"] + [str(i) for i in range(46, 66)]},
    "USBC": {"A4": ["B4", "A9", "B9"], "A1": ["B1", "A12", "B12", "S1"]},
}
