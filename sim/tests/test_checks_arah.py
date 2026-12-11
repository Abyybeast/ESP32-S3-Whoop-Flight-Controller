import pytest

from checks import Ctx, remap_to_c, run_one
from firmware.fw_types import AxisRemap


def test_remap_to_c_default_matches_firmware():
    lines = remap_to_c(AxisRemap.FIRMWARE_DEFAULT)
    assert lines[0] == "sensorData.gyro.x = -(gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;"
    assert lines[1] == "sensorData.gyro.y = (gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;"
    assert lines[5] == "accScaled.z = (accelRaw.z) * SENSORS_G_PER_LSB_CFG / accScale;"


def test_remap_to_c_bottom_side():
    # langkah 2.1 C (tukar x<->y) dibiarkan; baris 2.4 ditulis terhadap gyroRaw C
    lines = remap_to_c(AxisRemap((1, 0, 2), (-1, -1, -1)))
    assert lines[0] == "sensorData.gyro.x = -(gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;"
    assert lines[1] == "sensorData.gyro.y = -(gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;"
    assert lines[3] == "accScaled.x = -(accelRaw.x) * SENSORS_G_PER_LSB_CFG / accScale;" and len(lines) == 6


def test_remap_to_c_extra_swap():
    lines = remap_to_c(AxisRemap((0, 1, 2), (1, 1, 1)))      # register langsung, tanpa tukar
    assert lines[0] == "sensorData.gyro.x = (gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;"


@pytest.mark.slow
def test_check_arah_and_imu(tmp_path):
    ctx = Ctx(tmp_path, fast=True)
    a, b = run_one("check_arah", ctx), run_one("check_imu_orientasi", ctx)
    assert a.status in ("OK", "GAGAL") and b.status in ("OK", "GAGAL")
    assert "stabil_analitik" in b.angka and a.angka
    assert any("asumsi" in c and "datasheet" in c for c in b.catatan)
