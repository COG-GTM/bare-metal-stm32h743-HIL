"""Boot a firmware ELF on Renode's STM32H743 model with UART5 bridged to TCP.

Used by host/hil_check.py and host/dashboard/server.py. Renode is looked up in
$RENODE, then PATH, then ~/tools/renode-bin.
"""
import os
import shutil
import socket
import subprocess
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RESC = os.path.join(HERE, "renode", "stm32h743_hil.resc")


def find_renode():
    for cand in (os.environ.get("RENODE"), shutil.which("renode"),
                 os.path.expanduser("~/tools/renode-bin")):
        if cand and os.path.exists(cand):
            return cand
    return None


_handed_out = set()
_port_lock = threading.Lock()


def free_port():
    """A free local port not already handed to another RenodeTarget in this process."""
    with _port_lock:
        while True:
            with socket.socket() as s:
                s.bind(("127.0.0.1", 0))
                port = s.getsockname()[1]
            if port not in _handed_out:
                _handed_out.add(port)
                return port


def release_port(port):
    with _port_lock:
        _handed_out.discard(port)


class RenodeTarget:
    """Context manager: Renode running `elf`, UART5 on 127.0.0.1:<port>.
    Log lines are kept in .log and passed to on_log(line) if given."""

    def __init__(self, elf, on_log=None, renode=None):
        self.elf = os.path.abspath(elf)
        self.renode = renode or find_renode()
        if not self.renode:
            raise RuntimeError("Renode not found (set RENODE=/path/to/renode)")
        self.port = free_port()
        self.on_log = on_log
        self.log = []
        self.proc = None

    def __enter__(self):
        cmd = [self.renode, "--disable-gui", "-P", "-1", "--plain",
               "-e", f"$elf=@{self.elf}; $port={self.port}; include @{RESC}; start"]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, text=True, bufsize=1)
        threading.Thread(target=self._pump, daemon=True).start()
        # The firmware spends its first ~1 s of emulated time in SystemClock_Config
        # (logged as RCC/PWR accesses) before UART_Init; bytes sent earlier are
        # dropped by the disabled UART. Wait for boot, then for the log to go quiet.
        deadline = time.time() + 60
        started = None
        while time.time() < deadline:
            if self.proc.poll() is not None:
                break
            if started is None and any("Machine started" in line for line in self.log):
                started = time.time()
            if started is not None:
                n = len(self.log)
                time.sleep(1.5)
                if len(self.log) == n and time.time() - started > 2.0:
                    return self
                continue
            time.sleep(0.1)
        self.__exit__(None, None, None)
        raise RuntimeError("Renode did not start:\n" + "\n".join(self.log[-20:]))

    def _pump(self):
        for line in self.proc.stdout:
            line = line.rstrip()
            self.log.append(line)
            if self.on_log:
                self.on_log(line)

    @property
    def tcp(self):
        return f"127.0.0.1:{self.port}"

    def __exit__(self, *exc):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        release_port(self.port)
