import numpy as np

from live.kendali import Stik, expo, stik_idle, stik_ke_cmd
from simulate import AltHelper, SimConfig, SimSession


def terbang(stik_fn, durasi=1.5):
    s = SimSession(SimConfig(thrust_scale=1.87))
    alt = AltHelper(s.hover_thrust_raw())
    out = []
    for k in range(int(durasi * 1000)):
        t = k * 0.001
        roll, pitch, yaw, _ = stik_ke_cmd(stik_fn(t))
        out.append(s.step((roll, pitch, yaw, alt.thrust(0.5, s.x[2], s.x[5]))))
    return out


def test_stik_ke_cmd_nilai():
    assert stik_ke_cmd(Stik(roll=0.5, pitch=0.5, yaw=-1, throttle=0.5)) == (15.0, -15.0, -200.0, 30000)
    assert stik_ke_cmd(Stik(roll=2.0, throttle=1.5))[0] == 30.0 and stik_ke_cmd(Stik(throttle=1.5))[3] == 60000
    assert abs(expo(0.5, 0.3) - (0.7 * 0.5 + 0.3 * 0.125)) < 1e-12


def test_stik_idle():
    assert stik_idle(Stik()) and not stik_idle(Stik(throttle=0.1)) and not stik_idle(Stik(roll=-0.2))


def test_stik_maju_bergerak_maju():
    st = terbang(lambda t: Stik(pitch=0.5 if t > 0.2 else 0.0))
    assert st[-1].vel[0] > 0.3 and abs(st[-1].vel[1]) < 0.15


def test_stik_kanan_bergerak_kanan():
    st = terbang(lambda t: Stik(roll=0.5 if t > 0.2 else 0.0))
    assert st[-1].vel[1] < -0.3 and abs(st[-1].vel[0]) < 0.15


def test_yaw_kanan_searah_jarum_jam():
    st = terbang(lambda t: Stik(yaw=0.5 if t > 0.2 else 0.0))
    assert np.mean([x.omega_dps[2] for x in st[-300:]]) < -50
