from firmware.attitude_pid_controller import AttitudeController, saturate_signed_int16
from firmware.defines import load_espdrone_defines
from firmware.filter_lpf2p import Lpf2p
from firmware.pid import PidObject, pid_init, pid_set_integral_limit, pid_update


def test_lpf2p_coefficients_and_dc():
    f = Lpf2p(1000, 80)
    assert (round(f.b0, 6), round(f.a1, 6), round(f.a2, 6)) == (0.046132, -1.307285, 0.491812)
    assert abs(f.apply(1.0) - f.b0) < 1e-12
    for _ in range(300):
        y = f.apply(1.0)
    assert abs(y - 1) < 1e-6


def test_pid_update_exact():
    p = PidObject()
    pid_init(p, 1.0, 2.0, 1.0, 0.5, 0.002, 500, 30, False)
    assert abs(pid_update(p, 0.0, True) - 252.002) < 1e-9 and abs(pid_update(p, 0.0, True) - 2.004) < 1e-9
    pid_set_integral_limit(p, 0.003)
    pid_update(p, 0.0, True)
    assert abs(p.integ - 0.003) < 1e-12


def test_saturate_and_yaw_wrap():
    assert saturate_signed_int16(40000) == 32767 and saturate_signed_int16(-40000) == -32767
    assert saturate_signed_int16(1490.88) == 1490 and saturate_signed_int16(-1490.88) == -1490
    ac = AttitudeController(load_espdrone_defines(), 1 / 500)
    ac.correct_attitude_pid(0, 0, -170, 0, 0, 170)
    assert ac.pid_yaw.error == -20.0


def test_rate_pid_first_step_uses_espdrone_gains():
    ac = AttitudeController(load_espdrone_defines(), 1 / 500)
    ac.correct_rate_pid(0, 0, 0, 1.0, 0, 0)
    assert ac.get_actuator_output()[0] == 1490   # 190 + 2.6/0.002 + 440*0.002
