#!/usr/bin/env python3
"""Closed-loop acceptance test: run the controller against the plant and check
the response against requirements. Black-box: works on any pid_node build or
firmware ELF, so it can be run on the baseline to show what the change fixes.

  python3 host/hil_check.py                         # host/pid_node, all scenarios
  python3 host/hil_check.py --controller build/baseline/host/pid_node
  python3 host/hil_check.py --elf main.elf          # firmware under Renode (gust scenarios)
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import plant  # noqa: E402
import scenarios  # noqa: E402

# (id, scenario, description, metric, limit, comparison)
REQUIREMENTS = [
    ("REQ-ACT-1", "slowdown", f"thrust command within actuator range [0, {scenarios.T_MAX / 1e3:g}] kN", "cmd_out_of_range", 0, "<="),
    ("REQ-SPD-1", "slowdown", "slow-down overshoot <= 2 kt", "overshoot_kt", 2.0, "<="),
    ("REQ-SPD-2", "slowdown", "slow-down settles (2%) within 50 s", "settle_s", 50.0, "<="),
    ("REQ-ACT-1", "gust", f"thrust command within actuator range [0, {scenarios.T_MAX / 1e3:g}] kN", "cmd_out_of_range", 0, "<="),
    ("REQ-GST-1", "gust", "gust recovery overshoot <= 3 kt", "overshoot_kt", 3.0, "<="),
    ("REQ-GST-2", "gust", "gust recovery settles (2%) within 55 s", "settle_s", 55.0, "<="),
    ("REQ-ACT-1", "gust_down", f"thrust command within actuator range [0, {scenarios.T_MAX / 1e3:g}] kN", "cmd_out_of_range", 0, "<="),
    ("REQ-ACT-1", "speedup", f"thrust command within actuator range [0, {scenarios.T_MAX / 1e3:g}] kN", "cmd_out_of_range", 0, "<="),
    ("REQ-REG-1", "speedup", "speed-up overshoot <= 12 %", "overshoot_pct", 12.0, "<="),
    ("REQ-REG-2", "speedup", "speed-up settles within 55 s", "settle_s", 55.0, "<="),
]


def run_scenario(name, controller=None, elf=None):
    if elf:
        from renode_run import RenodeTarget
        with RenodeTarget(elf) as tgt:
            return plant.run(scenarios.plant_args(name, tcp=tgt.tcp))
    return plant.run(scenarios.plant_args(name, controller=controller))


def check(controller=None, elf=None):
    names = [n for n, sc in scenarios.SCENARIOS.items() if sc["firmware"] or not elf]
    m = {n: scenarios.metrics(n, run_scenario(n, controller, elf)) for n in names}
    results = []
    for rid, sc, desc, key, limit, _ in REQUIREMENTS:
        if sc not in m:
            continue
        val = m[sc][key]
        ok = val is not None and val <= limit
        results.append(dict(id=rid, scenario=sc, desc=desc, metric=key, value=val, limit=limit, ok=ok))
    return results, m


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--controller", help="host pid_node binary (default host/pid_node)")
    p.add_argument("--elf", help="run firmware ELF under Renode instead of a host binary")
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    results, m = check(a.controller, a.elf)
    if a.json:
        print(json.dumps(dict(results=results, metrics=m)))
    else:
        target = f"firmware {a.elf} on Renode STM32H743" if a.elf else (a.controller or "host/pid_node")
        print(f"closed-loop acceptance: {target}")
        for r in results:
            v = "never" if r["value"] is None else f"{r['value']:.2f}"
            print(f"  {'PASS' if r['ok'] else 'FAIL'}  {r['id']:<10} {r['scenario']:<9} {r['desc']:<55} measured {v} (limit {r['limit']})")
        n_fail = sum(not r["ok"] for r in results)
        print(f"{'PASSED' if not n_fail else 'FAILED'} ({n_fail} of {len(results)} failed)")
    return 1 if any(not r["ok"] for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
