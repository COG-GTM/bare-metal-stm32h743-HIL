"""Closed-loop scenarios shared by host/hil_check.py and the dashboard.

Every scenario is plant-side only (initial TAS, setpoint step, gust), so the
same scenario runs against the host build (setpoint passed on the command line)
and against the unmodified firmware ELF under Renode (setpoint compiled in as
80 m/s = 155.5 kt, so only scenarios with that setpoint run there).
"""
import argparse
import os

import plant

FIRMWARE_SP_KT = 80.0 / plant.KT2MS

SCENARIOS = {
    "slowdown": dict(
        title="Commanded slow-down 150 -> 120 kt",
        ref_kt=150.0, step_kt=120.0, step_time=60.0, init_kt=150.0, duration=150.0,
        gust_kt=0.0, gust_time=0.0, event_time=60.0, firmware=False),
    "gust": dict(
        title="Gust: +25 kt airspeed disturbance while holding 155.5 kt",
        ref_kt=FIRMWARE_SP_KT, step_kt=FIRMWARE_SP_KT, step_time=0.0, init_kt=FIRMWARE_SP_KT,
        duration=150.0, gust_kt=25.0, gust_time=60.0, event_time=60.0, firmware=True),
    "gust_down": dict(
        title="Gust: -25 kt airspeed loss while holding 155.5 kt (thrust ceiling)",
        ref_kt=FIRMWARE_SP_KT, step_kt=FIRMWARE_SP_KT, step_time=0.0, init_kt=FIRMWARE_SP_KT,
        duration=150.0, gust_kt=-25.0, gust_time=60.0, event_time=60.0, firmware=True),
    "speedup": dict(
        title="Commanded speed-up 120 -> 150 kt (regression guard)",
        ref_kt=120.0, step_kt=150.0, step_time=60.0, init_kt=120.0, duration=150.0,
        gust_kt=0.0, gust_time=0.0, event_time=60.0, firmware=False),
}

T_MAX = 10e3  # N, Saturation block in Simulink/uart.slx


def plant_args(name, controller=None, tcp=None, realtime_scale=0.0):
    sc = SCENARIOS[name]
    a = argparse.Namespace(
        controller=controller or os.path.join(os.path.dirname(__file__), "pid_node"),
        dev=None, tcp=tcp, out=None, dt=0.1, duration=sc["duration"],
        ref_kt=sc["ref_kt"], step_kt=sc["step_kt"], step_time=sc["step_time"],
        init_kt=sc["init_kt"], t_max=T_MAX, realtime=False,
        gust_kt=sc["gust_kt"], gust_time=sc["gust_time"])
    a.ref_ms = a.ref_kt * plant.KT2MS
    a.sp_ms = a.step_kt * plant.KT2MS
    a.init_tas = a.init_kt * plant.KT2MS
    return a


def metrics(name, log):
    return plant.response_metrics(log, SCENARIOS[name]["event_time"], 0.0, T_MAX)
