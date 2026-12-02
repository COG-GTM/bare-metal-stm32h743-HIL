# Software HIL: same control code, same plant, before hardware

> Hand-written safety-critical control code, tested in the loop against the
> same plant model — before hardware, and again on hardware.

## Architecture

The PID control law lives in `src/pid.c` and knows nothing about registers.
The byte protocol (`custom_float_t`, `'H'` header, `'\0'` terminator) lives in
`include/hil_protocol.h`. Both files are compiled twice:

| Build            | Compiler          | I/O                             | Plant                              |
|------------------|-------------------|---------------------------------|------------------------------------|
| `make`           | `arm-none-eabi-gcc` (Cortex-M7, FPv5) | `UART5->TDR / RDR` registers | Simulink `uart.slx` over a USB-UART |
| `make host hil`  | host `gcc`        | POSIX `read()/write()` on a PTY | `host/plant.py` (same point-mass model, same parameters as `Simulink/param_init.m`) |

```mermaid
flowchart LR
    subgraph HW["Hardware-in-the-loop (target)"]
        SIM["Simulink plant<br/>uart.slx<br/>point-mass aircraft"]
        FW["STM32H743 firmware<br/>src/main.c + src/pid.c<br/>bare-metal UART5, 480 MHz"]
        SIM -- "float32 TAS (4 bytes)" --> FW
        FW -- "'H' + float32 thrust + '\\0'" --> SIM
    end

    subgraph SW["Software-in-the-loop (host, no hardware)"]
        PY["host/plant.py<br/>same point-mass model<br/>RK4, ZOH @ 0.1 s"]
        NODE["host/pid_node<br/>host gcc build of<br/>src/pid.c + firmware loop"]
        PY -- "float32 TAS (4 bytes)" --> NODE
        NODE -- "'H' + float32 thrust + '\\0'" --> PY
    end

    PID["src/pid.c<br/>include/hil_protocol.h<br/>(single source)"]
    PID -. "arm-none-eabi-gcc" .-> FW
    PID -. "gcc" .-> NODE
    PY -. "substitutes" .-> SIM
```

Both sides of the loop talk the identical UART byte stream (38400 8N1 on the
target; a pseudo-terminal on the host), so the host harness exercises the
framing, the byte/float union and the control law exactly as the target does.

## Running it

```sh
# 1. Target firmware (needs gcc-arm-none-eabi on PATH or in /opt/gcc-arm/bin)
make                     # -> main.elf, main.bin + arm-none-eabi-size report

# 2. Host build of the same PID + unit tests
make host test

# 3. Software HIL run: 120 kt hold, step to 150 kt at t=60 s, 120 s total
make hil                 # -> host/results.csv, host/results.png
python3 host/plant.py --ref-kt 120 --step-kt 150 --step-time 60 --duration 120
```

## Result: step 120 kt -> 150 kt (firmware gains k_p=500, k_i=30, k_d=10, d=0.1 s)

![software HIL step response](software_hil_step_120_150kt.png)

```
event 120.0 -> 150.0 kt @ t=60s: rise(90%)=9.4s  overshoot=10.7% (3.21 kt)  settle(2%)=51.1s  final err=-0.260 kt  thrust cmd [43, 10000] N, 0 samples outside actuator range
```

The controller starts cold (zero integral state, zero thrust) at 120 kt, so the
first 40 s show the integrator winding up to trim thrust (~2.7 kN) against
drag. The 30 kt step then drives the command to the 10 kN actuator limit, ~11 % overshoot and
a slow tail as the integrator re-trims — a useful, honest picture of the gains
before anything is flashed.

## Stretch: the real firmware ELF under Renode, same plant

Renode ships an STM32H743 platform, and the unmodified `main.elf` boots on it:
`SystemClock_Config()` runs to completion (Renode's PWR stub reports VOSRDY,
the RCC model tolerates the PLL writes), `UART_Init()` enables UART5, and the
firmware sits in `UART_rcv_blocking()` waiting for the plant. UART5 is bridged
to a TCP socket and `host/plant.py --tcp` closes the loop:

```sh
make                                         # main.elf
renode --disable-gui --console \
  -e '$elf=@main.elf; include @host/renode/stm32h743_hil.resc; start'
python3 host/plant.py --tcp 127.0.0.1:3456 --ref-kt 155.5 --step-kt 155.5 \
        --init-kt 130 --duration 60 --out host/results_renode
```

(The firmware's compiled-in setpoint is 80 m/s = 155.5 kt, hence the 130 -> 155.5 kt capture; 60 s of plant time runs in ~3 s wall clock.)

![firmware under Renode](renode_firmware_hil_155kt.png)

Comparing this run against the host `pid_node` build with identical initial
conditions gives max |thrust diff| = 79 N (of ~3 kN trim) and max |TAS diff| =
0.05 m/s over 600 samples — the residual comes from the Cortex-M7 build
contracting `a*b+c` into fused multiply-adds while the x86 host build does not.
The control law, framing and protocol are otherwise identical across
host / emulated target / (and by construction) hardware.

## What's what

- `src/pid.c`, `include/pid.h` — `pid_ctrl_t`, `pid_init()`, `pid_step()`. Derivative is on the
  measurement `(v_{k-1} - v_k)/d`, as in the original firmware.
- `include/hil_protocol.h` — `custom_float_t` union, header/terminator, payload size.
- `host/pid_node.c` — the firmware main loop with `UART_send_blocking`/`UART_rcv_blocking`
  reimplemented on a file descriptor. Takes an optional setpoint step
  (`ref step_ref step_sample`) so the harness can command a step without changing the protocol.
- `host/pid_test.c` — host unit tests for the control law (`make test`).
- `host/plant.py` — plant, PTY plumbing, CSV + PNG output, step metrics.

Note: the README describes the header as `'A'`; the firmware (and therefore
`hil_protocol.h`) uses `'H'`. Keep the Simulink receive block in sync with the
constant in `hil_protocol.h`.

## Change: output saturation + anti-windup in `src/pid.c`

The original law had no notion of actuator limits. Whenever the airspeed is
above the setpoint by more than ~6 kt the PID asks for **negative thrust**,
which the plant (and a real engine) clamps to 0, while the integrator keeps
accumulating the error the actuator cannot act on. When the airspeed comes back
the wound-down integrator has to be burned off, so the aircraft sinks well
below the setpoint.

`pid_set_limits()` now gives the law its actuator range (`include/ctrl_config.h`:
0 to 10 kN, the same range as the Saturation block in `Simulink/uart.slx` and
`host/plant.py`, shared by firmware and host build), the output is clamped, and
the integral is only committed when it does not drive a saturated output further
into saturation (conditional integration). Inside the limits the law is
bit-for-bit unchanged; the speed-up step only touches the 10 kN cap for 0.5 s.

| Scenario (`host/scenarios.py`) | Run on | Overshoot before -> after | Settle (2%) before -> after | Cmds outside [0, 10] kN |
|---|---|---|---|---|
| slow-down 150 -> 120 kt | host build | 7.66 -> 0.95 kt | 61.2 -> 46.6 s | 169 -> 0 |
| +25 kt gust at 155.5 kt | firmware ELF on Renode | 4.74 -> 1.98 kt | 56.2 -> 50.0 s | 72 -> 0 |
| -25 kt gust at 155.5 kt (thrust ceiling) | firmware ELF on Renode | 3.72 -> 3.65 kt | 53.0 -> 52.9 s | 2 -> 0 |
| speed-up 120 -> 150 kt (regression guard) | host build | 3.44 -> 3.21 kt | 51.5 -> 51.1 s | 5 -> 0 |

![slow-down, host build](anti_windup_slowdown_host.png)
![gust, firmware on Renode](anti_windup_gust_renode.png)

```sh
make all host test          # firmware ELF, host build, unit tests (incl. saturation/anti-windup)
make hil-check              # closed-loop requirements against host/pid_node
make renode-check           # same requirements against main.elf on Renode (both gust scenarios)
make baseline               # build origin/main into build/baseline for comparison
python3 host/hil_check.py --controller build/baseline/host/pid_node   # baseline: 8 of 10 FAIL
python3 host/compare.py --scenario gust --renode                      # before/after plot
make dashboard              # live before/after telemetry on http://localhost:8080
```

The dashboard (`host/dashboard/`) runs both builds at once against identical
plants and streams every UART exchange to the browser; with "Firmware ELF on
Renode" it boots both ELFs on two Renode instances. It also runs the unit tests
(current checkout) and the closed-loop acceptance checks (either build).

What is real vs. simulated: `src/pid.c`, the firmware loop and the UART framing
are the real code (host gcc build, or the cross-compiled ELF executing on
Renode's emulated Cortex-M7 / STM32H743 peripherals, not silicon). The aircraft
is `host/plant.py`, a Python port of the Simulink point-mass model; the gusts are
modelled as instantaneous +25 kt / -25 kt airspeed disturbances.
