from simulate import SimConfig, SimSession


def test_step_maju_waktu():
    s = SimSession(SimConfig(thrust_scale=1.6))
    h = s.hover_thrust_raw()
    for _ in range(10):
        s.step((0, 0, 0, h))
    assert s.k == 10 and abs(s.t - 0.010) < 1e-12


def test_cmd_none_memakai_paket_terakhir():
    s = SimSession(SimConfig(thrust_scale=1.6))
    h = s.hover_thrust_raw()
    s.step((0, 0, 0, h))
    s.step((0, 0, 0, h))                       # thrust aktuator diperbarui di tik genap
    st = s.step(None)
    assert st.setpoint_thrust == min(h, 60000)


def test_set_motor_scale():
    s = SimSession(SimConfig(thrust_scale=1.6))
    kt0 = s.plant.motors[2].kt
    s.set_motor_scale(2, 0.9)
    assert abs(s.plant.motors[2].kt - 0.9 * kt0) < 1e-18
    s.set_motor_scale(2, 1.0)
    assert abs(s.plant.motors[2].kt - kt0) < 1e-18


def test_tickstate_salinan():
    s = SimSession(SimConfig(thrust_scale=1.6))
    a = s.step((0, 0, 0, s.hover_thrust_raw()))
    pos_awal = a.pos.copy()
    s.step((0, 0, 0, s.hover_thrust_raw()))
    assert (a.pos == pos_awal).all() and a.quat.shape == (4,) and a.motor_omega.shape == (4,)
