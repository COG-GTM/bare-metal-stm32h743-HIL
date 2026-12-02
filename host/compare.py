#!/usr/bin/env python3
"""Run a scenario against two builds and plot them on one figure.

  python3 host/compare.py --scenario gust                       # host builds
  python3 host/compare.py --scenario gust --renode              # firmware ELFs on Renode
  python3 host/compare.py --before build/baseline --after . --out docs/x.png
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import plant  # noqa: E402
import scenarios  # noqa: E402


def run(root, name, renode):
    if renode:
        from renode_run import RenodeTarget
        with RenodeTarget(os.path.join(root, "main.elf")) as tgt:
            return plant.run(scenarios.plant_args(name, tcp=tgt.tcp))
    return plant.run(scenarios.plant_args(name, controller=os.path.join(root, "host", "pid_node")))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scenario", default="gust", choices=sorted(scenarios.SCENARIOS))
    p.add_argument("--before", default=os.path.join(os.path.dirname(HERE), "build", "baseline"))
    p.add_argument("--after", default=os.path.dirname(HERE))
    p.add_argument("--renode", action="store_true", help="run main.elf of each build under Renode")
    p.add_argument("--out", default=None)
    a = p.parse_args()
    if a.renode and not scenarios.SCENARIOS[a.scenario]["firmware"]:
        p.error("the firmware setpoint is compiled in; --renode only supports: "
                + ", ".join(k for k, v in scenarios.SCENARIOS.items() if v["firmware"]))
    sc = scenarios.SCENARIOS[a.scenario]
    logs = {k: run(r, a.scenario, a.renode) for k, r in (("before", a.before), ("after", a.after))}
    mets = {k: scenarios.metrics(a.scenario, v) for k, v in logs.items()}

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = {"before": "#b4532a", "after": "#1f5fa8"}
    fig, ax = plt.subplots(2, 1, figsize=(11, 7.5), sharex=True, gridspec_kw=dict(height_ratios=[3, 2]))
    t_sp = [r[0] for r in logs["after"]]
    ax[0].plot(t_sp, [r[2] / plant.KT2MS for r in logs["after"]], "k--", lw=1, label="setpoint")
    for k, log in logs.items():
        m = mets[k]
        settle = f"{m['settle_s']:.1f} s" if m["settle_s"] is not None else "never"
        lbl = (f"{k}: overshoot {m['overshoot_kt']:.2f} kt, settle {settle}, "
               f"{m['cmd_out_of_range']} cmds outside [0, {scenarios.T_MAX / 1e3:g}] kN")
        ax[0].plot([r[0] for r in log], [r[1] / plant.KT2MS for r in log], color=col[k], lw=1.8, label=lbl)
        ax[1].plot([r[0] for r in log], [r[3] / 1000 for r in log], color=col[k], lw=1.8, label=k)
    lo = min(r[3] for log in logs.values() for r in log) / 1000
    ax[1].axhspan(min(lo, -1) * 1.2, 0, color="#b3261e", alpha=0.07, lw=0)
    ax[1].axhline(0, color="k", lw=0.6)
    ax[1].text(1, min(lo, -1) * 0.9, "negative thrust: not physically achievable", color="#b3261e", fontsize=9)
    for a_ in ax:
        a_.axvline(sc["event_time"], color="k", ls=":", lw=0.8)
        a_.grid(True, color="#e6e9ec")
        for s in ("top", "right"):
            a_.spines[s].set_visible(False)
    where = "firmware ELF on Renode STM32H743 (emulated MCU)" if a.renode else "host gcc build of src/pid.c"
    ax[0].set_title(f"{sc['title']}\ncontroller: {where}; plant: Python port of Simulink aircraft model (simulated)",
                    fontsize=11, loc="left")
    ax[0].set_ylabel("true airspeed [kt]")
    ax[0].legend(fontsize=9, frameon=False)
    ax[1].set_ylabel("thrust command [kN]")
    ax[1].set_xlabel("time [s]")
    fig.tight_layout()
    out = a.out or os.path.join(HERE, "results", f"compare_{a.scenario}{'_renode' if a.renode else ''}.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=130)
    for k, m in mets.items():
        print(f"{k:>6}: overshoot {m['overshoot_kt']:.2f} kt ({m['overshoot_pct']:.1f}%), settle {m['settle_s']} s, "
              f"cmd [{m['cmd_min_N']:.0f}, {m['cmd_max_N']:.0f}] N, {m['cmd_out_of_range']} outside range")
    print("wrote", out)


if __name__ == "__main__":
    main()
