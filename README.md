# TWSBR-LQR (Shinta)

ESP-IDF 6.0.2 firmware for a discrete-time LQR with full-state feedback on the TWSBR (two-wheeled
self-balancing robot), following Shinta's thesis manuscript, Eq. 2.18–2.37.

The project is self-contained. `components/` (IMU, encoder, motor, supply-voltage and LED drivers, angle
filter, microSD logger) and `main/ctrl_cycle.c`, `console.c`, `app_common.c` are **copies** from
TWSBR-Identification (2026-12-03), without the B2/rectest application selection. If the pins, signs, wheel
radius, CPR or supply values change in the identification project, update
`components/twsbr_platform/include/twsbr_config.h` here by hand.

The control cycle order is the same: D_(k−1) is applied at the start of cycle k (one-sample delay, as in the
MATLAB simulation).

## Files

| File | Content |
|---|---|
| `main/lqr_config.h` | Default K, dead zone Vdz, ueps, velocity window m, reference limits, safety limits |
| `main/lqr_engine.c` | Estimation of p and ṗ; step/trapezoid reference; u = −K(x − x_ref); saturation; dead-zone compensation; safety limits |
| `main/app_lqr.c` | Serial commands, automatic start, one file per run, file header |

## VSCode

Open `TWSBR-LQR.code-workspace`. It contains this firmware, the MATLAB design folder
(`TWSBR-LQR Shinta`), the shared MATLAB tools (`MATLAB`, includes the recording reader `read_twsbr_bin.m`),
the recordings folder (`Data2`) and TWSBR-Identification as a read-only reference.

ESP-IDF settings (IDF path, serial port) are in `.vscode/settings.json`. Check the port before flashing.

## Automatic start (default)

No command is needed to start a run:

1. **Lay the robot down / tilt it more than 10°** → serial prints `# auto armed`.
2. **Hold it upright, |θ| < 3°, for 1 s** with the wheels on the floor → `# auto start`, the file is opened and
   the LQR runs. Hold it lightly and let go as soon as it starts.
3. The run ends (SPACE, a safety limit, or 120 s) → the motors coast, so **catch the robot**; the file is closed.
4. For the next replicate, repeat steps 1–2.

Do not run the LQR with the robot on a stand: the wheels spin freely and the run trips on the position limit.
Use `auto:off` while the robot is on a stand.

Protection:

- After boot, after a run, after `zero` and after `auto:on`, a new start happens only after the robot has been
  tilted more than 10° first.
- A fallen robot (> 10°) is armed immediately. If it is then picked up and held upright for 1 s, the next run
  starts. **Pressing SPACE while holding it cancels that start** (it must be tilted again). `auto:off`
  disables the automatic start completely.

The type of the next run is chosen with `bal`, `step:D` or `trap:D` and applies to all following runs until
changed. Default: `bal`.

## Commands (serial monitor, 115200 baud)

| Command | Function |
|---|---|
| SPACE or `x` | STOP, no Enter needed. Motors coast: **catch the robot**. Also cancels a pending automatic start |
| `auto:on` / `auto:off` | Automatic / manual start |
| `bal` | Next run: balance at p = 0 (auto:off → starts at once) |
| `step:0.3` / `trap:0.3` | Next run: balance 2 s, then reference D in metres (negative = backward), \|D\| ≤ 0.6 m (auto:off → starts at once) |
| `zero` | Hold the robot still at its balance point for 2 s → θ0. Do this after every power-up |
| `k:K1,K2,K3,K4` | Change the gain (no spaces) |
| `st`, `h` | Status (including the next run), help |

A run starts only if |θ| < 3° and the motor supply (VM) is 11.0–12.8 V. The motors are switched off if
|θ| > 15°, |p − p_ref| > 0.5 m, VM < 10.5 V (200 ms) or > 13.5 V, on repeated sensor errors, or after 120 s.

## Recordings

Files `bal_rNN.BIN`, `step_0p30_fwd_rNN.BIN`, `trap_0p60_bwd_rNN.BIN` (+ `.EVT`), in the same `rec80_v1`
format as the identification recordings. The header records `start_mode` (auto/manual). LQR-specific meaning
of the fields (also written in the header):

- `eta` = p_ref [m]
- `u` = LQR output before saturation [V]
- `ud` = u after saturation [V]
- `duty` = (ud + dead-zone compensation) / 12 V

ṗ is not stored; it can be recomputed from `n_l`, `n_r` and `omega`.

## Status (2026-12-04)

- Build: passes.
- Tested on the robot: `bal` only. Recording `bal_r10` balanced for 120 s (ended by the run time limit, no gaps
  in k). θ0 was not measured in that session, and the position settled at about −4 cm.
- Not tested yet: `step` and `trap` references, repeated runs with measured θ0.
- The default K is a trial candidate from simulation (x_max = [0.2 1.0 0.2 2.0], u_max = 3 V), not the final design.
- Provisional values: Vdz = B2 stop thresholds (1 replicate), m = 4, a_max = 0.40 m/s², wheel radius
  (rolling test not done).
- GPIO14 (right motor IN2) may move the motor during reset/boot: not decided yet.
