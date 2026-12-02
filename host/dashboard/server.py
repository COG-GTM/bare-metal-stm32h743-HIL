#!/usr/bin/env python3
"""Live before/after telemetry dashboard for the software / Renode HIL.

Runs two closed loops side by side -- the baseline build and the current build
of the controller -- against the same plant scenario and streams every UART
exchange to the browser (Server-Sent Events). Nothing is replayed: each run
spawns the real host binary or boots the real firmware ELF on Renode.

  make all host baseline && make dashboard      # http://localhost:8080
"""
import argparse
import hashlib
import json
import math
import os
import queue
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
HOST_DIR = os.path.dirname(HERE)
ROOT = os.path.dirname(HOST_DIR)
sys.path.insert(0, HOST_DIR)
import plant  # noqa: E402
import scenarios  # noqa: E402
import renode_run  # noqa: E402

BUILDS = {}


def sh(cmd, cwd=ROOT):
    try:
        return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=20).stdout.strip()
    except Exception:
        return ""


def describe_build(name, root):
    elf = os.path.join(root, "main.elf")
    node = os.path.join(root, "host", "pid_node")
    info = dict(name=name, root=root, elf=elf, node=node,
                rev=sh(["git", "rev-parse", "--short", "HEAD"], root),
                subject=sh(["git", "log", "-1", "--format=%s"], root),
                branch=sh(["git", "rev-parse", "--abbrev-ref", "HEAD"], root),
                dirty=bool(sh(["git", "status", "--porcelain", "--untracked-files=no"], root)),
                have_elf=os.path.exists(elf), have_node=os.path.exists(node))
    if info["have_elf"]:
        with open(elf, "rb") as f:
            info["elf_sha256"] = hashlib.sha256(f.read()).hexdigest()[:12]
        size = sh(["arm-none-eabi-size", elf]).splitlines()
        info["elf_text"] = int(size[1].split()[0]) if len(size) > 1 else None
    return info


def env_info():
    return dict(
        arm_gcc=sh(["arm-none-eabi-gcc", "--version"]).splitlines()[0:1],
        host_gcc=sh(["gcc", "--version"]).splitlines()[0:1],
        renode=(sh([renode_run.find_renode(), "--version"]).splitlines()[0:1]
                if renode_run.find_renode() else []),
    )


def keep_renode_line(line):
    return ("[INFO]" in line and any(k in line for k in ("Loading", "PC =", "Machine started", "Including"))) \
        or "ERROR" in line


def run_one(build, target, scenario, speed, out, stop):
    b = BUILDS[build]
    dt = 0.1
    pace = dt / speed if speed >= 1 else 0
    last = [time.time()]

    def on_sample(r):
        out.put(("sample", dict(build=build, t=round(r[0], 2), tas=r[1] / plant.KT2MS,
                                sp=r[2] / plant.KT2MS, u=r[3])))
        if pace:
            nxt = last[0] + pace
            delay = nxt - time.time()
            if delay > 0:
                time.sleep(delay)
            last[0] = max(nxt, time.time() - pace)

    try:
        exe = b["elf"] if target == "renode" else b["node"]
        if not os.path.exists(exe):
            raise FileNotFoundError(f"{os.path.relpath(exe, ROOT)} not built (make all host baseline)")
        if target == "renode":
            out.put(("status", dict(build=build, msg=f"booting {os.path.relpath(b['elf'], ROOT)} on Renode STM32H743")))
            n_warn = [0]

            def on_log(line):
                if "WARNING" in line:
                    n_warn[0] += 1
                elif keep_renode_line(line):
                    out.put(("log", dict(build=build, line=line)))

            with renode_run.RenodeTarget(b["elf"], on_log=on_log) as tgt:
                out.put(("log", dict(build=build, line=f"firmware booted; {n_warn[0]} unmodelled-register warnings "
                                     f"during SystemClock_Config; UART5 bridged to tcp {tgt.tcp}")))
                out.put(("status", dict(build=build, msg="closed loop running: plant <-> UART5 <-> firmware")))
                last[0] = time.time()
                log = plant.run(scenarios.plant_args(scenario, tcp=tgt.tcp), on_sample, stop)
        else:
            out.put(("status", dict(build=build, msg=f"spawning {os.path.relpath(b['node'], ROOT)} on a PTY")))
            log = plant.run(scenarios.plant_args(scenario, controller=b["node"]), on_sample, stop)
        out.put(("done", dict(build=build, metrics=scenarios.metrics(scenario, log), samples=len(log))))
    except Exception as e:  # surface failures in the UI instead of hanging the stream
        out.put(("error", dict(build=build, msg=str(e))))


def _finite(o):
    """Non-finite floats (a controller returning NaN) become null so the JSON stays valid."""
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _finite(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_finite(v) for v in o]
    return o


def dumps(o):
    return json.dumps(_finite(o), allow_nan=False)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        body = dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif u.path == "/api/info":
            pub = {k: {f: v for f, v in b.items() if f not in ("root", "elf", "node")} for k, b in BUILDS.items()}
            self._json(dict(builds=pub, env=env_info(), t_max=scenarios.T_MAX,
                            scenarios={k: dict(title=v["title"], firmware=v["firmware"], duration=v["duration"],
                                               event_time=v["event_time"], gust=bool(v["gust_kt"]))
                                       for k, v in scenarios.SCENARIOS.items()}))
        elif u.path == "/api/run":
            self.stream_run(q.get("target", "host"), q.get("scenario", "gust"), min(max(float(q.get("speed", 8)), 0.0), 100.0))
        elif u.path == "/api/check":
            b = BUILDS[q.get("build", "after")]
            cmd = [sys.executable, os.path.join(HOST_DIR, "hil_check.py"), "--json"]
            cmd += ["--elf", b["elf"]] if q.get("target") == "renode" else ["--controller", b["node"]]
            p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=300)
            try:
                self._json(dict(json.loads(p.stdout), exit=p.returncode, cmd=" ".join(os.path.relpath(c, ROOT) if c.startswith("/") else c for c in cmd[1:])))
            except ValueError:
                self._json(dict(error=p.stderr[-2000:], exit=p.returncode), 500)
        elif u.path == "/api/unit":
            exe = os.path.join(ROOT, "host", "pid_test")
            p = subprocess.run([exe], cwd=ROOT, capture_output=True, text=True, timeout=30)
            self._json(dict(stdout=p.stdout, exit=p.returncode))
        else:
            self.send_error(404)

    def stream_run(self, target, scenario, speed):
        if scenario not in scenarios.SCENARIOS:
            return self.send_error(400, "unknown scenario")
        if target == "renode" and not scenarios.SCENARIOS[scenario]["firmware"]:
            return self.send_error(400, "scenario needs a setpoint change; firmware setpoint is compiled in")
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        out, stop = queue.Queue(), threading.Event()
        threads = [threading.Thread(target=run_one, args=(b, target, scenario, speed, out, stop), daemon=True)
                   for b in ("before", "after")]
        for t in threads:
            t.start()
        finished = 0
        try:
            while finished < len(threads):
                try:
                    kind, data = out.get(timeout=1)
                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
                    continue
                if kind in ("done", "error"):
                    finished += 1
                self.wfile.write(f"event: {kind}\ndata: {dumps(data)}\n\n".encode())
                if kind != "sample" or out.empty():
                    self.wfile.flush()
            self.wfile.write(b"event: end\ndata: {}\n\n")
            self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            stop.set()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--bind", default="127.0.0.1", help="listen address (default: localhost only)")
    p.add_argument("--baseline", default="build/baseline", help="checkout of the baseline revision (make baseline)")
    a = p.parse_args()
    BUILDS["before"] = describe_build("before", os.path.abspath(os.path.join(ROOT, a.baseline)))
    BUILDS["after"] = describe_build("after", ROOT)
    for b in BUILDS.values():
        print(f"{b['name']:>6}: {b['rev']} {b['subject'][:60]}  elf={b['have_elf']} node={b['have_node']}")
    print(f"dashboard on http://localhost:{a.port}")
    ThreadingHTTPServer((a.bind, a.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
