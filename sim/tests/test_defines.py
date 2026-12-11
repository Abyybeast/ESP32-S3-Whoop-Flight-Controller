import pytest

from firmware.defines import load_espdrone_defines, require


def test_defines_target_branch():
    d = load_espdrone_defines()
    assert d["PID_ROLL_RATE_KP"] == 190.0 and d["PID_ROLL_RATE_KI"] == 440.0 and d["PID_ROLL_RATE_KD"] == 2.6
    assert d["PID_ROLL_KP"] == 5.3 and d["PID_YAW_RATE_KP"] == 120.0 and d["PID_YAW_KD"] == 0.35
    assert load_espdrone_defines(target=None)["PID_ROLL_RATE_KP"] == 250.0


def test_defines_rates_and_filters():
    d = load_espdrone_defines()
    assert (d["RATE_MAIN_LOOP"], d["ATTITUDE_RATE"], d["POSITION_RATE"]) == (1000, 500, 100)
    assert d["GYRO_LPF_CUTOFF_FREQ"] == 80 and d["ACCEL_LPF_CUTOFF_FREQ"] == 30
    assert abs(d["TWO_KP_DEF"] - 0.8) < 1e-9 and abs(d["TWO_KI_DEF"] - 0.002) < 1e-9
    assert d["MIN_THRUST"] == 1000 and d["MAX_THRUST"] == 60000
    assert d["ATTITUDE_RATE_LPF_ENABLE"] == 0.0


def test_defines_commented_out_not_defined():
    d = load_espdrone_defines()
    assert "ENABLE_THRUST_BAT_COMPENSATED" not in d and "QUAD_FORMATION_X" in d


def test_require_reports_all_missing():
    with pytest.raises(KeyError, match="TIDAK_ADA_1.*TIDAK_ADA_2"):
        require(load_espdrone_defines(), ["PID_ROLL_RATE_KP", "TIDAK_ADA_1", "TIDAK_ADA_2"])
