"""Simulator loop tertutup: plant + model MPU-6050 + terjemahan firmware ESP-Drone, 1 kHz.

Urutan run():
1. Prarol 1.5 s: drone "dipegang" diam di pose awal (plant tidak diintegrasikan), firmware
   disuapi sampel IMU diam dan perintah thrust 0 (kalibrasi bias + buka kunci thrust).
2. Lepas: di udara pada alt_ref_m dengan rotor di kecepatan trim (start_in_air), atau di tanah.
3. Loop 1 kHz: IMU -> firmware -> (antrean delay tambahan) -> plant.
4. Berhenti dengan diverged=True kalau ada nilai tak hingga, |roll|/|pitch| > 120 derajat,
   |w| > 3000 derajat/s, atau |posisi| > 50 m.

AltHelper adalah ALAT UJI (jempol pilot yang menjaga ketinggian), BUKAN bagian firmware.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, replace
from functools import partial
from typing import Callable

import numpy as np

import params
from aero import Wind
from battery import battery_from
from export_geom import load_geom
from firmware.fw_types import AxisRemap
from firmware.sensfusion6 import euler_from_quat
from firmware.stabilizer import Firmware, FirmwareConfig
from geom_frames import chip_axes_body, chip_axes_model, load_pcb, model_to_body, remap_from_axes
from mass_props import Z_MIN_MODEL_MM, MassProps, drone_mass_props
from motor import motor_params_from
from physics import MOT, OMEGA, POS, QUAT, VEL, Plant, PlantConfig, StepInfo, layout_from
from sensors import Mpu6050Model
from trim import Trim, hover_trim

DT = 1e-3
PREROLL_S = 1.5


@dataclass
class Scenario:
    name: str
    duration_s: float
    cmd: Callable[[float, dict], tuple]           # (t, obs) -> (roll, pitch, yaw_rate, thrust | None)
    alt_ref_m: float = 0.5
    wind: Wind = field(default_factory=Wind)
    impulses: tuple = ()                          # ((t, (dp, dq, dr) derajat/s), ...)
    inject: Callable[[float], tuple] | None = None
    start_in_air: bool = True


@dataclass
class SimConfig:
    with_camera: bool = True
    v_ocv: float | None = 3.8                     # None: baterai dengan SoC berkurang dari start_soc
    start_soc: float = 1.0
    motor_scale: tuple = (1.0, 1.0, 1.0, 1.0)
    param_overrides: dict = field(default_factory=dict)
    fw: FirmwareConfig | None = None              # None: remap analitik dari PCB
    spin: tuple = (+1, -1, +1, -1)
    extra_delay_ms: float = 0.0
    noise: bool = True
    seed: int = 0
    vibration_g: float = 0.0
    thrust_scale: float = 1.0
    inertia_scale: float = 1.0
    j_scale: float = 1.0


@dataclass
class SimResult:
    t: np.ndarray
    pos: np.ndarray
    vel: np.ndarray
    euler_true: np.ndarray
    euler_est: np.ndarray
    omega_dps: np.ndarray
    duty: np.ndarray
    thrust: np.ndarray
    current: np.ndarray
    v_bus: np.ndarray
    control: np.ndarray
    control_applied: np.ndarray
    diverged: bool
    reason: str
    trim: Trim
    cmd: np.ndarray = None                        # (roll, pitch, yaw_rate aplikasi, thrust)
    yaw_rate_sp: np.ndarray = None                # setpoint yaw rate firmware (= -yaw_rate aplikasi)


class AltHelper:
    """ALAT UJI, bukan firmware: thrust mentah untuk menjaga ketinggian (seperti jempol pilot)."""

    def __init__(self, hover_thrust_raw: int, kp: float = 20000.0, kd: float = 8000.0):
        self.hover = hover_thrust_raw
        self.kp, self.kd = kp, kd

    def thrust(self, z_ref: float, z: float, vz: float) -> int:
        v = self.hover + self.kp * (z_ref - z) - self.kd * vz
        return int(min(60000.0, max(1000.0, v)))


def analytic_remap() -> AxisRemap:
    pcb = load_pcb()
    return remap_from_axes(chip_axes_body(chip_axes_model(pcb["U3"]["pads_model"])))


def _prm(cfg: SimConfig):
    return partial(params.get, overrides=cfg.param_overrides) if cfg.param_overrides else params.get


def build(cfg: SimConfig) -> tuple[Plant, Firmware, Mpu6050Model, Trim]:
    prm = _prm(cfg)
    geom, pcb = load_geom(), load_pcb()
    mp = drone_mass_props(geom, pcb, prm, cfg.with_camera)
    if cfg.inertia_scale != 1.0:
        mp = MassProps(mp.mass_kg, mp.com_m, mp.inertia_kgm2 * cfg.inertia_scale)
    prop_d_m = geom["prop_d"] / 1000.0
    motors = [motor_params_from(prm, prop_d_m, thrust_scale=cfg.thrust_scale * cfg.motor_scale[i], j_scale=cfg.j_scale)
              for i in range(4)]
    aero = {k: prm(k) for k in ("k_rotor_drag", "cda_xy", "cda_z", "rho")}
    pcfg = PlantConfig(mp=mp, motors=motors, layout=layout_from(geom, cfg.spin),
                       battery=battery_from(prm, fixed_ocv=cfg.v_ocv), aero=aero, wind=Wind(),
                       z_min_m=Z_MIN_MODEL_MM / 1000.0, prop_r_m=prop_d_m / 2.0, i_elec=prm("i_elec"))
    plant = Plant(pcfg)
    fw = Firmware(cfg.fw or FirmwareConfig(remap=analytic_remap()))
    u3 = pcb["U3"]
    half = prm("mpu_thick_mm") / 2.0
    z = geom["fc_z"] - half if u3["side"] == "B" else geom["fc_z"] + 1.0 + half
    pos_body = model_to_body([u3["pos_model_mm"][0], u3["pos_model_mm"][1], z]) / 1000.0
    imu = Mpu6050Model(chip_axes_body(chip_axes_model(u3["pads_model"])), pos_body, prm, cfg.noise, cfg.seed,
                       cfg.vibration_g)
    v_ocv = cfg.v_ocv if cfg.v_ocv is not None else pcfg.battery.ocv(cfg.start_soc)
    trim = hover_trim(pcfg, v_ocv)
    return plant, fw, imu, trim


def hover_thrust_raw(trim: Trim, bat_comp: bool) -> int:
    """Perintah thrust (0..65535) yang kira-kira membuat drone melayang."""
    if bat_comp:
        grams = float(np.mean(trim.thrust_n)) / 9.81 * 1000.0
        # balik kurva motors.c: volts = -0.0006239 t^2 + 0.088 t harus = duty * v_bus
        target_v = float(np.mean(trim.duty)) * trim.v_bus
        a, b, c = -0.0006239, 0.088, -target_v
        disc = b * b - 4 * a * c
        t_g = (-b + math.sqrt(disc)) / (2 * a) if disc >= 0 else 40.0
        return int(min(60000, max(1000, t_g / 40.0 * 65536)))
    return int(min(60000, max(1000, float(np.mean(trim.duty)) * 65536)))


def _still(v_bus: float) -> StepInfo:
    return StepInfo(np.zeros(4), np.zeros(4), v_bus, np.zeros(3), np.zeros(3), False)


@dataclass
class TickState:
    """Keadaan satu tik 1 ms (semua vektor salinan)."""
    t: float
    pos: np.ndarray
    vel: np.ndarray
    quat: np.ndarray                 # w, x, y, z (badan -> dunia)
    euler_true: np.ndarray           # derajat, konvensi sensfusion6
    euler_est: np.ndarray            # derajat, estimasi firmware
    omega_dps: np.ndarray
    motor_omega: np.ndarray          # rad/s
    thrust: np.ndarray
    current: np.ndarray
    duty: np.ndarray
    v_bus: float
    v_bat_fw: float
    i_batt: float
    control: np.ndarray
    control_applied: np.ndarray
    setpoint_thrust: float
    wind: np.ndarray


class SimSession:
    """Mesin simulasi yang dijalankan tik demi tik (dipakai run() dan simulator terbang).

    __init__ membangun plant/firmware/IMU dan menjalankan prarol kalibrasi 1.5 s.
    step(cmd) = satu tik 1 ms; cmd None berarti tidak ada paket aplikasi baru pada tik itu.
    """

    def __init__(self, cfg: SimConfig, start_in_air: bool = True, alt_ref_m: float = 0.5, wind: Wind | None = None,
                 prarol_paket: bool = True):
        """prarol_paket=True: selama prarol dikirim paket thrust 0 (membuka kunci thrust; dipakai run()).
        False: tanpa paket, seperti drone yang baru menyala sebelum aplikasi terhubung -> thrust tetap
        terkunci sampai ada paket throttle 0 (dipakai simulator terbang)."""
        if float(cfg.extra_delay_ms) != int(cfg.extra_delay_ms):
            raise ValueError(f"extra_delay_ms harus bilangan bulat (resolusi tik 1 ms), bukan {cfg.extra_delay_ms}")
        self.cfg = cfg
        self.plant, self.fw, self.imu, self.trim = build(cfg)
        self.plant.cfg.wind = wind if wind is not None else Wind()
        self.com = self.plant.com
        self._motors0 = list(self.plant.motors)
        soc0 = cfg.start_soc
        if start_in_air:
            self.x = self.plant.initial_state(pos=(0.0, 0.0, alt_ref_m), soc=soc0, motor_omega=self.trim.omega)
        else:
            self.x = self.plant.initial_state(pos=(0.0, 0.0, self.plant.rest_height()), soc=soc0)
        v_idle = self.plant.cfg.battery.terminal_voltage(soc0, self.plant.cfg.i_elec)
        still = _still(v_idle)
        paket = (0.0, 0.0, 0.0, 0) if prarol_paket else None
        for _ in range(int(PREROLL_S / DT)):
            g, a = self.imu.sample(self.x, still, self.com)
            self.fw.tick(g, a, v_idle, paket)
        if not self.fw.calibrated:
            raise RuntimeError("firmware belum terkalibrasi setelah prarol")
        n_delay = int(cfg.extra_delay_ms)
        start_duty = self.trim.duty if start_in_air else np.zeros(4)
        self._queue = deque([np.array(start_duty)] * n_delay)
        self._n_delay = n_delay
        self.info = StepInfo(np.zeros(4), np.zeros(4), v_idle, np.zeros(3), np.zeros(3), False)
        if start_in_air:
            self.info.v_bus = self.trim.v_bus
        self.k = 0

    @property
    def t(self) -> float:
        return self.k * DT

    def hover_thrust_raw(self) -> int:
        return hover_thrust_raw(self.trim, self.fw.cfg.bat_comp)

    def apply_impulse(self, d_omega_dps) -> None:
        self.x = self.plant.apply_impulse(self.x, d_omega_dps)

    def set_motor_scale(self, i: int, scale: float) -> None:
        """Dorong motor i = scale x dorong awalnya (motor lemah)."""
        self.plant.motors[i] = replace(self._motors0[i], kt=self._motors0[i].kt * scale)

    def step(self, cmd: tuple | None, inject=(0.0, 0.0, 0.0)) -> TickState:
        t = self.k * DT
        g, a = self.imu.sample(self.x, self.info, self.com)
        packet = None if cmd is None else (cmd[0], cmd[1], cmd[2], int(cmd[3]))
        out = self.fw.tick(g, a, self.info.v_bus, packet, inject)
        if self._n_delay:
            self._queue.append(out.duty)
            duty = self._queue.popleft()
        else:
            duty = out.duty
        self.x, self.info = self.plant.step(t, self.x, duty, DT)
        self.k += 1
        x, info, st = self.x, self.info, out.state.attitude
        return TickState(
            t=t, pos=x[POS].copy(), vel=x[VEL].copy(), quat=x[QUAT].copy(),
            euler_true=np.array(euler_from_quat(x[QUAT])), euler_est=np.array((st.roll, st.pitch, st.yaw)),
            omega_dps=np.degrees(x[OMEGA]), motor_omega=x[MOT].copy(), thrust=np.array(info.thrust),
            current=np.array(info.current), duty=np.array(duty), v_bus=float(info.v_bus), v_bat_fw=float(out.v_bat_fw),
            i_batt=float(info.i_batt), control=np.array((out.control.roll, out.control.pitch, out.control.yaw), dtype=float),
            control_applied=np.array(out.control_applied, dtype=float),
            setpoint_thrust=float(out.setpoint.thrust) if out.setpoint is not None else 0.0,
            wind=np.array(self.plant.cfg.wind.velocity(t)))


def run(scenario: Scenario, cfg: SimConfig) -> SimResult:
    session = SimSession(cfg, scenario.start_in_air, scenario.alt_ref_m, scenario.wind)
    trim = session.trim
    alt = AltHelper(session.hover_thrust_raw())
    n = int(round(scenario.duration_s / DT))
    impulses = {int(round(t / DT)): d for t, d in scenario.impulses}

    t_arr = np.arange(n) * DT
    pos, vel = np.zeros((n, 3)), np.zeros((n, 3))
    eul_t, eul_e, om = np.zeros((n, 3)), np.zeros((n, 3)), np.zeros((n, 3))
    duty_a, thr_a, cur_a = np.zeros((n, 4)), np.zeros((n, 4)), np.zeros((n, 4))
    vbus_a, ctl_a, app_a = np.zeros(n), np.zeros((n, 3)), np.zeros((n, 3))
    cmd_a, yawsp_a = np.zeros((n, 4)), np.zeros(n)
    diverged, reason, last = False, "", n
    obs: dict = {}
    for k in range(n):
        t = k * DT
        if k in impulses:
            session.apply_impulse(impulses[k])
        x = session.x
        obs["t"], obs["z"], obs["vz"] = t, x[2], x[5]
        roll, pitch, yaw_rate, thrust = scenario.cmd(t, obs)
        if thrust is None:
            thrust = alt.thrust(scenario.alt_ref_m, x[2], x[5])
        inj = scenario.inject(t) if scenario.inject is not None else (0.0, 0.0, 0.0)
        s = session.step((roll, pitch, yaw_rate, int(thrust)), inj)
        x = session.x

        pos[k], vel[k] = s.pos, s.vel
        eul_t[k] = s.euler_true
        eul_e[k] = s.euler_est
        om[k] = s.omega_dps
        duty_a[k], thr_a[k], cur_a[k], vbus_a[k] = s.duty, s.thrust, s.current, s.v_bus
        ctl_a[k] = s.control
        app_a[k] = s.control_applied
        cmd_a[k] = (roll, pitch, yaw_rate, thrust)
        yawsp_a[k] = -yaw_rate

        if not np.all(np.isfinite(x)):
            diverged, reason = True, f"nilai tak hingga pada t={t:.3f} s"
        elif abs(eul_t[k, 0]) > 120 or abs(eul_t[k, 1]) > 120:
            diverged, reason = True, f"terbalik: roll {eul_t[k, 0]:.0f}, pitch {eul_t[k, 1]:.0f} derajat pada t={t:.3f} s"
        elif np.max(np.abs(om[k])) > 3000:
            diverged, reason = True, f"kecepatan sudut {np.max(np.abs(om[k])):.0f} derajat/s pada t={t:.3f} s"
        elif np.max(np.abs(x[POS])) > 50:
            diverged, reason = True, f"posisi > 50 m pada t={t:.3f} s"
        if diverged:
            last = k + 1
            break

    sl = slice(0, last)
    return SimResult(t_arr[sl], pos[sl], vel[sl], eul_t[sl], eul_e[sl], om[sl], duty_a[sl], thr_a[sl], cur_a[sl],
                     vbus_a[sl], ctl_a[sl], app_a[sl], diverged, reason, trim, cmd_a[sl], yawsp_a[sl])
