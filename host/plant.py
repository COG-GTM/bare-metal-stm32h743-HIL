#!/usr/bin/env python3
"""Software-HIL plant: point-mass aircraft airspeed model over a UART byte protocol.

Stands in for Simulink/uart.slx. Opens a pseudo-terminal pair, launches the
host-built controller (host/pid_node, which compiles the same src/pid.c as the
firmware) on the slave side, and exchanges bytes with it using exactly the
protocol the STM32 firmware speaks:

    plant -> controller : float32 TAS (4 bytes, little endian)
    controller -> plant : b'H' + float32 thrust (4 bytes) + b'\\0'

Plant (from Simulink/param_init.m, level flight, lift = weight):
    alpha = (2 M g / (rho V^2 S) - Cl0) / Cla
    D     = 0.5 rho V^2 S (Cd0 + Cd1 alpha + Cd2 alpha^2)
    M dV/dt = T - D
"""
import argparse
import csv
import os
import select
import pty
import struct
import subprocess
import sys
import time
import tty

KT2MS = 0.514444

# --- parameters (Simulink/param_init.m, get_rho.m) --------------------------
G = 9.81
M = 2994.0
S = 30.19
ALTITUDE = 3000.0
CL = (0.2, 4.8)
CD = (0.0357, 0.0763, 1.4515)
INIT_TAS = 66.5


def get_rho(h):
    p0, T0, g, L, R, Mair = 101325, 288.15, 9.80665, 0.0065, 8.31446, 0.0289652
    return p0 * Mair / (R * T0) * (1 - L * h / T0) ** (g * Mair / (R * L) - 1)


RHO = get_rho(ALTITUDE)


def drag(v):
    q = 0.5 * RHO * v * v * S
    alpha = (M * G / q - CL[0]) / CL[1]
    return q * (CD[0] + CD[1] * alpha + CD[2] * alpha ** 2)


def plant_step(v, thrust, dt, t_max):
    """One zero-order-hold sample period, integrated with RK4 on the continuous plant."""
    thrust = min(max(thrust, 0.0), t_max)  # actuator limits

    def f(vv):
        return (thrust - drag(vv)) / M

    k1 = f(v)
    k2 = f(v + 0.5 * dt * k1)
    k3 = f(v + 0.5 * dt * k2)
    k4 = f(v + dt * k3)
    return v + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4), thrust


# --- UART framing -----------------------------------------------------------
def read_exact(fd, n, timeout=10.0):
    buf = b""
    while len(buf) < n:
        if not select.select([fd], [], [], timeout)[0]:
            raise TimeoutError("controller did not answer within %.0f s" % timeout)
        chunk = os.read(fd, n - len(buf))
        if not chunk:
            raise EOFError("controller closed the link")
        buf += chunk
    return buf


def recv_frame(fd):
    """Sync on header 'H', return float32 payload, expect '\\0' terminator."""
    for _ in range(64):
        if read_exact(fd, 1) == b"H":
            break
    else:
        raise ValueError("no frame header in 64 bytes")
    payload = read_exact(fd, 4)
    term = read_exact(fd, 1)
    if term != b"\0":
        raise ValueError("bad terminator %r" % term)
    return struct.unpack("<f", payload)[0]


def open_link(args):
    """Return (fd, proc). Either spawn the host controller on a fresh PTY, or
    open an existing serial device (real board, or firmware under Renode)."""
    if args.tcp:
        import socket
        host, port = args.tcp.rsplit(":", 1)
        s = socket.create_connection((host, int(port)), timeout=30)
        s.setblocking(True)
        return os.dup(s.fileno()), None
    if args.dev:
        import termios
        fd = os.open(args.dev, os.O_RDWR | os.O_NOCTTY)
        tio = termios.tcgetattr(fd)
        tty.setraw(fd)
        tio = termios.tcgetattr(fd)
        tio[4] = tio[5] = termios.B38400
        termios.tcsetattr(fd, termios.TCSANOW, tio)
        return fd, None
    master, slave = pty.openpty()
    tty.setraw(slave)
    step_sample = int(round(args.step_time / args.dt))
    # Hand the slave end to the controller as an inherited fd; it opens it like
    # any other serial device path (robust to sandboxed /dev/pts namespaces).
    proc = subprocess.Popen([args.controller, "/dev/fd/%d" % slave, str(args.ref_ms),
                             str(args.sp_ms), str(step_sample)], pass_fds=[slave])
    os.close(slave)
    return master, proc


def run(args, on_sample=None, stop=None):
    """Close the loop for args.duration of plant time. Returns the sample log.
    on_sample(row) is called for each (t, tas, sp, thrust, err) row; stop is an
    optional threading.Event to abort early."""
    master, proc = open_link(args)
    step_sample = int(round(args.step_time / args.dt))
    gust_sample = int(round(args.gust_time / args.dt)) if getattr(args, "gust_kt", 0) else -1

    dt = args.dt
    v = args.init_tas
    t = 0.0
    log = []
    k = 0
    try:
        while t <= args.duration + 1e-9:
            if stop is not None and stop.is_set():
                break
            sp = args.sp_ms if k >= step_sample else args.ref_ms
            if k == gust_sample:
                v += args.gust_kt * KT2MS  # gust: instantaneous airspeed disturbance
            k += 1
            os.write(master, struct.pack("<f", v))
            u = recv_frame(master)
            err = sp - v
            log.append((t, v, sp, u, err))
            if on_sample:
                on_sample(log[-1])
            v, _ = plant_step(v, u, dt, args.t_max)
            t += dt
            if args.realtime:
                time.sleep(dt)
    finally:
        os.close(master)
        if proc:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
    return log


def write_outputs(log, out):
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    with open(out + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "tas_ms", "sp_ms", "thrust_N", "err_ms"])
        w.writerows(log)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [r[0] for r in log]
    tas = [r[1] / KT2MS for r in log]
    sp = [r[2] / KT2MS for r in log]
    u = [r[3] / 1000 for r in log]
    err = [r[4] / KT2MS for r in log]

    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    ax[0].plot(t, sp, "k--", label="setpoint")
    ax[0].plot(t, tas, label="TAS (plant)")
    ax[0].set_ylabel("TAS [kt]")
    ax[0].legend()
    ax[0].grid(True)
    ax[0].set_title("Software HIL: src/pid.c (host gcc) vs point-mass aircraft plant over PTY/UART")
    ax[1].plot(t, u, color="tab:red")
    ax[1].set_ylabel("thrust cmd [kN]")
    ax[1].grid(True)
    ax[2].plot(t, err, color="tab:green")
    ax[2].axhline(0, color="k", lw=0.5)
    ax[2].set_ylabel("error [kt]")
    ax[2].set_xlabel("time [s]")
    ax[2].grid(True)
    fig.tight_layout()
    fig.savefig(out + ".png", dpi=120)
    print("wrote", out + ".csv", out + ".png")


def response_metrics(log, event_time, t_min=0.0, t_max=None):
    """Metrics of the response after an event (setpoint step or gust) at event_time.

    Direction-aware: the error right after the event says which way the loop has
    to move, and overshoot is how far it then goes past the setpoint (in % of the
    initial error and in kt). Settling uses a 2% band of the initial error.
    Command range / limit violations are over the whole run."""
    post = [r for r in log if r[0] >= event_time - 1e-9]
    if not post:
        return {}
    sp = post[0][2]
    e0 = sp - post[0][1]
    sign = 1.0 if e0 >= 0 else -1.0
    beyond = max(sign * (r[1] - sp) for r in post)
    overshoot_kt = max(beyond, 0.0) / KT2MS
    overshoot_pct = (max(beyond, 0.0) / abs(e0) * 100) if e0 else 0.0
    band = 0.02 * abs(e0)
    settle = None
    for i, r in enumerate(post):
        if all(abs(rr[1] - sp) <= band for rr in post[i:]):
            settle = r[0] - event_time
            break
    rise = next((r[0] - event_time for r in post if e0 and sign * (r[1] - post[0][1]) >= 0.9 * abs(e0)), None)
    cmds = [r[3] for r in log]
    lo = t_min
    hi = t_max if t_max is not None else float("inf")
    return {
        "from_kt": post[0][1] / KT2MS,
        "to_kt": sp / KT2MS,
        "rise_s": rise,
        "overshoot_pct": overshoot_pct,
        "overshoot_kt": overshoot_kt,
        "settle_s": settle,
        "final_err_kt": post[-1][4] / KT2MS,
        "cmd_min_N": min(cmds),
        "cmd_max_N": max(cmds),
        "cmd_out_of_range": sum(1 for u in cmds if not lo <= u <= hi),
    }


def step_metrics(log, event_time, t_max=None):
    m = response_metrics(log, event_time, 0.0, t_max)
    if not m:
        return
    fmt = lambda x: "never" if x is None else f"{x:.1f}s"
    print(f"event {m['from_kt']:.1f} -> {m['to_kt']:.1f} kt @ t={event_time:g}s: "
          f"rise(90%)={fmt(m['rise_s'])}  overshoot={m['overshoot_pct']:.1f}% ({m['overshoot_kt']:.2f} kt)  "
          f"settle(2%)={fmt(m['settle_s'])}  final err={m['final_err_kt']:+.3f} kt  "
          f"thrust cmd [{m['cmd_min_N']:.0f}, {m['cmd_max_N']:.0f}] N, "
          f"{m['cmd_out_of_range']} samples outside actuator range")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--controller", default=os.path.join(os.path.dirname(__file__), "pid_node"))
    p.add_argument("--dev", default=None,
                   help="existing serial device to talk to instead of spawning --controller "
                        "(e.g. Renode UART pty or a real board; setpoint step then unavailable)")
    p.add_argument("--tcp", default=None,
                   help="host:port of a raw TCP UART bridge (Renode CreateServerSocketTerminal)")
    p.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "results", "hil"))
    p.add_argument("--dt", type=float, default=0.1, help="sample period [s] (firmware d)")
    p.add_argument("--duration", type=float, default=120.0)
    p.add_argument("--ref-kt", type=float, default=120.0, help="controller setpoint [kt]")
    p.add_argument("--step-kt", type=float, default=150.0, help="setpoint after step [kt]")
    p.add_argument("--step-time", type=float, default=60.0)
    p.add_argument("--init-kt", type=float, default=120.0, help="initial TAS [kt]")
    p.add_argument("--t-max", type=float, default=10e3,
                   help="max thrust [N] (Saturation block in Simulink/uart.slx)")
    p.add_argument("--gust-kt", type=float, default=0.0,
                   help="airspeed disturbance applied once at --gust-time [kt] (e.g. 25 for a gust)")
    p.add_argument("--gust-time", type=float, default=60.0)
    p.add_argument("--realtime", action="store_true", help="sleep dt each sample")
    args = p.parse_args()
    args.ref_ms = args.ref_kt * KT2MS
    args.sp_ms = args.step_kt * KT2MS
    args.init_tas = args.init_kt * KT2MS

    log = run(args)
    write_outputs(log, args.out)
    step_metrics(log, args.gust_time if args.gust_kt else args.step_time, args.t_max)


if __name__ == "__main__":
    sys.exit(main())
