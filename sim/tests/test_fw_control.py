import pytest

from firmware.commander_rpyt import CommanderRpyt
from firmware.controller_pid import ControllerPid
from firmware.defines import load_espdrone_defines
from firmware.fw_types import Attitude, Axis3, Control, Mode, SensorData, Setpoint, State
from firmware.motors import ratio_to_duty
from firmware.power_distribution import power_distribution


@pytest.fixture(scope="module")
def defs():
    return load_espdrone_defines()


def sp_rate(yaw, thrust):
    return Setpoint(attitude=Attitude(), attitude_rate=Attitude(0.0, 0.0, yaw), thrust=thrust,
                    mode=Mode(roll="abs", pitch="abs", yaw="velocity"))


def sp_rate_rp(thrust):
    return Setpoint(attitude=Attitude(), attitude_rate=Attitude(), thrust=thrust,
                    mode=Mode(roll="velocity", pitch="velocity", yaw="velocity"))


def test_commander_lock_and_limits(defs):
    c = CommanderRpyt(defs)
    assert c.decode(0, 0, 0, 30000).thrust == 0            # terkunci sampai ada paket thrust 0
    c.decode(0, 0, 0, 0)
    assert c.decode(0, 0, 0, 30000).thrust == 30000 and c.decode(0, 0, 0, 500).thrust == 0
    assert c.decode(0, 0, 0, 65535).thrust == 60000
    sp = c.decode(5, -3, 10, 30000)
    assert (sp.mode.roll, sp.mode.pitch, sp.mode.yaw, sp.mode.z) == ("abs", "abs", "velocity", "disable")
    assert sp.attitude.roll == 5 and sp.attitude.pitch == -3 and sp.attitude_rate.yaw == -10   # yaw legacy dibalik


def test_commander_rate_mode(defs):
    c = CommanderRpyt(defs, rate_mode_rp=True)
    sp = c.decode(5, -3, 0, 0)
    assert (sp.mode.roll, sp.mode.pitch) == ("velocity", "velocity") and sp.attitude_rate.roll == 5


def test_controller_yaw_negated_and_pitch_sign(defs):
    ctl, c = ControllerPid(defs), Control()
    ctl.step(c, sp_rate(yaw=10, thrust=30000), SensorData(), State(), tick=2)
    assert c.yaw < 0
    ctl, c = ControllerPid(defs), Control()
    ctl.step(c, sp_rate_rp(thrust=30000), SensorData(gyro=Axis3(0, 10, 0)), State(), tick=2)
    assert c.pitch > 0


def test_controller_runs_on_even_ticks_and_resets_on_zero_thrust(defs):
    ctl, c = ControllerPid(defs), Control()
    ctl.step(c, sp_rate(yaw=10, thrust=30000), SensorData(), State(), tick=1)
    assert c.yaw == 0
    ctl.step(c, sp_rate(yaw=10, thrust=0), SensorData(), State(), tick=2)
    assert (c.roll, c.pitch, c.yaw, c.thrust) == (0, 0, 0, 0) and ctl.att.pid_yaw_rate.integ == 0


def test_mixer_quad_x():
    assert power_distribution(Control(1000, 0, 0, 30000)) == (29500, 29500, 30500, 30500)
    assert power_distribution(Control(0, 1000, 0, 30000)) == (30500, 29500, 29500, 30500)
    assert power_distribution(Control(0, 0, 100, 30000)) == (30100, 29900, 30100, 29900)
    assert power_distribution(Control(0, 0, 1000, 65000))[0] == 65535
    assert power_distribution(Control(0, 0, -1000, 500))[0] == 0
    assert power_distribution(Control(-1, 0, 0, 30000)) == (30000,) * 4


def test_ratio_to_duty():
    assert ratio_to_duty(65535, 4.0, False) == 255 / 256 and ratio_to_duty(32768, 4.0, False) == 0.5
    assert ratio_to_duty(32768, 4.0, True) == 96 / 256 and ratio_to_duty(32768, 0.05, True) == 0.0


def test_thrust_zero_resets_desired_yaw(defs):
    # controller_pid.c baris 153: attitudeDesired.yaw = state->attitude.yaw saat thrust 0
    ctl, c = ControllerPid(defs), Control()
    st = State(Attitude(0.0, 0.0, 30.0))
    ctl.step(c, sp_rate(yaw=10, thrust=0), SensorData(), st, tick=2)
    assert ctl.attitude_desired.yaw == 30.0
