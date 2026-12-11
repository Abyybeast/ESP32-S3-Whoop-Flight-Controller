import numpy as np

from firmware.stabilizer import Firmware, FirmwareConfig


def calibrated_unlocked(fw):
    for _ in range(1500):
        fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 0))
    return fw


def test_zero_duty_before_calibration():
    fw = Firmware(FirmwareConfig())
    assert all(np.all(fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 30000)).duty == 0) for _ in range(1000))


def test_level_hover_equal_duty():
    fw = Firmware(FirmwareConfig())
    for k in range(3000):
        out = fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 0 if k < 1500 else 30000))
    assert np.ptp(out.duty) <= 1 / 256 and abs(out.duty[0] - (30000 >> 8) / 256) <= 1 / 256


def test_gain_scale():
    fw = Firmware(FirmwareConfig(gain_scale={"PID_ROLL_RATE": 2.0}))
    assert fw.defs["PID_ROLL_RATE_KP"] == 380.0 and fw.defs["PID_ROLL_KP"] == 5.3


def test_inject_reaches_mixer():
    fw = calibrated_unlocked(Firmware(FirmwareConfig()))
    for _ in range(2):                                   # thrust aktuator diperbarui di tik genap
        out = fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 30000), inject=(2000, 0, 0))
    assert out.duty[2] > out.duty[0]                     # +roll: M3/M4 naik


def test_battery_voltage_sampled_every_100ms():
    # pm_esplane.c pmTask: satu bacaan ADC tiap 100 ms, ditahan; kompensasi memakai nilai tahanan itu
    fw = Firmware(FirmwareConfig(bat_comp=True))
    for _ in range(1500):
        fw.tick((0, 0, 0), (0, 0, 2048), 4.0, (0, 0, 0, 0))
    for _ in range(2):
        out_a = fw.tick((0, 0, 0), (0, 0, 2048), 4.0, (0, 0, 0, 30000))
    held = fw.pm.voltage
    outs = [fw.tick((0, 0, 0), (0, 0, 2048), 3.0, (0, 0, 0, 30000)) for _ in range(150)]
    assert held == 4.0
    v_seen = [o.v_bat_fw for o in outs]
    assert v_seen.count(4.0) >= 1 and v_seen[-1] == 3.0 and len(set(v_seen)) == 2
    first_new = v_seen.index(3.0)
    assert all(v == 3.0 for v in v_seen[first_new:]) and first_new <= 100

