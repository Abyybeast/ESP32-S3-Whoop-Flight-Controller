import pytest

from firmware.commander import Commander
from firmware.commander_rpyt import CommanderRpyt
from firmware.defines import load_espdrone_defines
from firmware.stabilizer import Firmware, FirmwareConfig

Z, ACC = (0, 0, 0), (0, 0, 2048)


@pytest.fixture(scope="module")
def defs():
    return load_espdrone_defines()


def rpyt_sp(defs, roll=0.0, thrust=0):
    c = CommanderRpyt(defs)
    c.decode(0, 0, 0, 0)                       # buka kunci thrust
    return c.decode(roll, 0, 0, thrust)


def calibrated_unlocked(fw):
    for _ in range(1500):
        fw.tick(Z, ACC, 3.7, (0, 0, 0, 0))
    return fw


def test_timeout_dari_commander_h(defs):
    c = Commander(defs)
    assert (c.stabilize_ms, c.shutdown_ms) == (500, 2000)


def test_watchdog_meratakan_setelah_500ms(defs):
    c = Commander(defs)
    c.set_setpoint(rpyt_sp(defs, roll=10, thrust=30000), 0)
    assert c.get_setpoint(500).attitude.roll == 10
    s = c.get_setpoint(501)
    assert s.attitude.roll == 0 and s.thrust == 30000 and c.priority_disabled


def test_watchdog_mati_setelah_2000ms(defs):
    c = Commander(defs)
    c.set_setpoint(rpyt_sp(defs, roll=10, thrust=30000), 0)
    s = c.get_setpoint(2001)
    assert s.thrust == 0 and s.mode.roll == "disable"


def test_kunci_thrust_lagi_setelah_watchdog():
    fw = calibrated_unlocked(Firmware(FirmwareConfig()))
    for _ in range(10):
        fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000))
    for _ in range(600):                                        # > 500 ms tanpa paket
        fw.tick(Z, ACC, 3.7, None)
    assert fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000)).setpoint.thrust == 0     # terkunci
    fw.tick(Z, ACC, 3.7, (0, 0, 0, 0))
    assert fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000)).setpoint.thrust == 30000
