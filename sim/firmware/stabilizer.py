"""Loop stabilizer 1 kHz: terjemahan urutan stabilizerTask di stabilizer.c.

Rujukan: components/core/crazyflie/modules/src/stabilizer.c (baris 244-330):
tunggu sensorsAreCalibrated(); tick = 1; lalu tiap tik: sensor -> stateEstimator ->
commanderGetSetpoint -> controller -> powerDistribution. Paket commander diterima task CRTP
terpisah, jadi decode berjalan juga sebelum kalibrasi (membuka kunci thrust).
Sistem dianggap armed dan tanpa emergency stop.

`inject` menambah sinyal ke control.roll/pitch/yaw tepat sebelum mixer. Ini hanya alat
analisis respons frekuensi (bukan bagian firmware), dan hanya aktif saat thrust > 0.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

from firmware.commander import Commander
from firmware.commander_rpyt import CommanderRpyt
from firmware.controller_pid import ControllerPid
from firmware.defines import DEFAULT_TARGET, load_espdrone_defines
from firmware.estimator_complementary import EstimatorComplementary
from firmware.fw_types import Attitude, AxisRemap, Control, SensorData, Setpoint, State
from firmware.motors import ratio_to_duty
from firmware.pm import PowerMonitor
from firmware.power_distribution import power_distribution
from firmware.sensors_proc import SensorsProcessor


@dataclass
class FirmwareConfig:
    target: str | None = DEFAULT_TARGET
    remap: AxisRemap = AxisRemap.FIRMWARE_DEFAULT
    bat_comp: bool = False
    rate_mode_rp: bool = False
    gain_scale: dict = field(default_factory=dict)   # prefiks -> faktor, mis. {"PID_ROLL_RATE": 2.0}


@dataclass
class TickOut:
    duty: np.ndarray
    ratio: tuple
    control: Control
    control_applied: tuple
    state: State
    sensors: SensorData | None
    v_bat_fw: float = 0.0          # tegangan baterai yang dilihat firmware (pmGetBatteryVoltage)
    setpoint: Setpoint | None = None   # setpoint yang dipakai controller tik ini (setelah watchdog)


def scaled_defines(defs: dict, gain_scale: dict) -> dict:
    out = dict(defs)
    for prefix, factor in gain_scale.items():
        hit = False
        for suffix in ("_KP", "_KI", "_KD"):
            name = prefix + suffix
            if name in out:
                out[name] = out[name] * factor
                hit = True
        if not hit:
            raise KeyError(f"prefiks gain tidak dikenal: {prefix}")
    return out


class Firmware:
    def __init__(self, cfg: FirmwareConfig | None = None):
        self.cfg = cfg or FirmwareConfig()
        self.defs = scaled_defines(load_espdrone_defines(self.cfg.target), self.cfg.gain_scale)
        self.sensors = SensorsProcessor(self.defs, self.cfg.remap)
        self.estimator = EstimatorComplementary(self.defs)
        self.commander = CommanderRpyt(self.defs, self.cfg.rate_mode_rp)   # dekoder paket aplikasi
        self.cmd_store = Commander(self.defs)                                  # commander.c: setpoint + watchdog
        self.ms = 0                                                            # xTaskGetTickCount (1 ms)
        self.controller = ControllerPid(self.defs)
        self.pm = PowerMonitor()                 # pmTask: sampel VBAT tiap 100 ms, ditahan
        self.state = State()
        self.control = Control()
        self.tick_count = 1
        self.calibrated = False

    def tick(self, gyro_raw, acc_raw, v_bat: float, cmd, inject=(0.0, 0.0, 0.0)) -> TickOut:
        """Satu tik 1 ms.

        cmd = (roll, pitch, yaw_rate, thrust) kalau ada paket baru dari aplikasi pada tik ini, atau None
        kalau tidak ada (setpoint terakhir dipakai dan watchdog commander berjalan).
        v_bat = tegangan VBAT sesaat di papan; firmware melihatnya lewat PowerMonitor (100 ms).
        """
        self.ms += 1
        if cmd is not None:                       # task CRTP: paket diterima kapan saja, juga sebelum kalibrasi
            sp_new = self.commander.decode(*cmd, priority_disabled=self.cmd_store.priority_disabled)
            self.cmd_store.set_setpoint(sp_new, self.ms)
        v_fw = self.pm.feed(v_bat)               # task PM berjalan terpisah dari stabilizer
        sd = self.sensors.feed(gyro_raw, acc_raw)
        if sd is None:
            return TickOut(np.zeros(4), (0, 0, 0, 0), Control(), (0.0, 0.0, 0.0), State(), None, v_fw)
        self.calibrated = True
        tick = self.tick_count
        self.estimator.step(self.state, sd, tick)
        setpoint = self.cmd_store.get_setpoint(self.ms)           # commanderGetSetpoint (watchdog)
        self.controller.step(self.control, setpoint, sd, self.state, tick)
        c = self.control
        if c.thrust > 0:
            applied = (c.roll + inject[0], c.pitch + inject[1], c.yaw + inject[2])
        else:
            applied = (float(c.roll), float(c.pitch), float(c.yaw))
        ratio = power_distribution(Control(applied[0], applied[1], applied[2], c.thrust))
        duty = np.array([ratio_to_duty(r, v_fw, self.cfg.bat_comp) for r in ratio])
        self.tick_count += 1
        state = State(Attitude(self.state.attitude.roll, self.state.attitude.pitch, self.state.attitude.yaw))
        return TickOut(duty, ratio, replace(c), applied, state, sd, v_fw, setpoint)
