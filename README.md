# Sampled-data DC motor speed control

[![Motor control verification](https://github.com/Albin-cleatus/sampled-dc-motor-control/actions/workflows/verify.yml/badge.svg)](https://github.com/Albin-cleatus/sampled-dc-motor-control/actions/workflows/verify.yml) [![MIT License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

A software control-engineering project for a brushed permanent-magnet DC motor. It models the armature and mechanical dynamics, implements a 1 kHz digital PI controller with a voltage-limited ideal drive, and tests disturbance rejection and saturation recovery. The controller is designed from a reduced-order plant, then evaluated against the full two-state electrical and mechanical model with parameter deviations.

![Numerically simulated speed, current, applied voltage and antiwindup comparison](docs/response.png)

## Reproduce the results

Python 3.11 or 3.12, standard library only for simulation, tests and reports.

```bash
python -m unittest discover -s tests -v
python -m motorlab.report --out evidence
```

The report command exits with code 1 if any acceptance criterion fails. CI runs it on both Python versions and compares the regenerated CSV and JSON evidence against the committed files. Generate the optional graph from the same evidence:

```bash
python -m pip install "matplotlib>=3.8,<4"
python -m motorlab.plot --evidence evidence --out docs/response.png
```

## Plant model

The two state variables are armature current `i` in amperes and shaft angular speed `ω` in radians per second. A positive load torque `τL` opposes positive motor torque. The commanded terminal voltage is `v`.

```text
L di/dt = v - R i - Ke ω
J dω/dt = Kt i - b ω - τL
```

| Parameter | Nominal value | Unit |
|---|---:|---|
| Armature resistance, R | 1.2 | Ω |
| Armature inductance, L | 0.003 | H |
| Torque constant, Kt | 0.055 | N·m/A |
| Back-EMF constant, Ke | 0.055 | V·s/rad |
| Rotor/load inertia, J | 0.0002 | kg·m² |
| Viscous damping, b | 0.0002 | N·m·s/rad |
| Supply limit | ±12 | V |

These are illustrative engineering model values and are not taken from a measured motor. The full-bridge average-voltage model allows positive and negative voltage. It omits transistor switching, current limiting and regenerative supply interactions.

At constant voltage and load, an independent analytical equilibrium follows by setting both derivatives to zero:

```text
ωss = (Kt v - R τL) / (R b + Kt Ke)
iss = (v - Ke ωss) / R
```

The unit tests compare numerical open-loop integration to that equilibrium, verify a zero-input equilibrium, and compare results at 250 µs and 125 µs plant steps to test numerical convergence.

## Controller design

The armature electrical time constant `L/R` is 2.5 ms nominal. Approximating the electrical state by its quasi-steady value for gain design only gives `i ≈ (v - Ke ω)/R`. The reduced mechanical model is:

```text
dω/dt = -a ω + β v - τL/J
a = (b + Kt Ke/R)/J = 13.60417 s⁻¹
β = Kt/(R J) = 229.16667 rad/s²/V
```

For PI feedback with speed error `e = ωref - ω`, the linear reduced model has characteristic polynomial `s² + (a + β Kp) s + β Ki`. Matching a second-order denominator at natural frequency `ωn = 25 rad/s` and damping ratio `ζ = 0.9` yields:

```text
Kp = (2 ζ ωn - a)/β = 0.137 V/(rad/s)
Ki = ωn²/β = 2.72727 V/rad
```

The discrete controller uses the sampled state at time `kT`, computes a saturated voltage, and updates an integrator state `x` (volts) by forward Euler:

```text
e[k]    = ωref[k] - ω[k]
u[k]    = Kp e[k] + x[k]
v[k]    = clamp(u[k], -Vbus, +Vbus)
x[k+1]  = x[k] + T (Ki e[k] + Kaw (v[k] - u[k]))
```

`Kaw = 30 s⁻¹` tracks the difference between raw and applied voltage so the integral state recovers when the drive saturates. The command is held over the 1 ms controller period. Four RK4 steps of 250 µs integrate the full motor plant over each held interval. This design is based on model equations and verified in finite simulated experiments. Frequency-domain robust-stability certification and hardware timing measurements are outside the current scope.

## Verification and acceptance

The tracking profile starts at rest, commands 110 rad/s (approximately 1050 rpm) at 0.1 s, applies an opposing 0.06 N·m load from 0.9 to 1.5 s, and runs until 2.2 s. Settling time is the first time after the event from which every remaining sample in its analysis window is within ±2% of the 110 rad/s target. Overshoot is the maximum positive speed error over the initial step window. The load error is the largest absolute deviation in the load window. Final error uses the last recorded sample at 2.199 s.

The fixed nominal controller is tested against all 64 full-factorial corner combinations of resistance (±20%), inductance (±20%), inertia (±30%), coupled Kt/Ke (±10%), damping (±25%), and supply (±10%). These are chosen stress-test ranges, not statistical tolerances measured on hardware. The supply constraint is checked for each run. Peak current is the maximum absolute current over all plant substep endpoints, including those between controller samples, and is reported independently because no physical current rating is available.

| Metric | Pass criterion | Nominal | Worst corner |
|---|---:|---:|---:|
| Step settling | ≤ 0.350 s | 0.169 s | 0.285 s |
| Initial overshoot | ≤ 15% | 3.21% | 12.57% |
| Load deviation | ≤ 8% | 4.57% | 6.30% |
| Load recovery | ≤ 0.200 s | 0.106 s | 0.145 s |
| Load removal deviation | ≤ 8% | 4.57% | 6.30% |
| Load removal recovery | ≤ 0.200 s | 0.106 s | 0.145 s |
| Final error | ≤ 1% | <0.001% | 0.0016% |
| Peak armature current | Reported | 9.19 A | 12.80 A |

**64 of 64 corner cases pass the specified tracking criteria.** These worst-case columns summarize independent maxima, which may come from different parameter combinations.

An independent analytical reference replays the exact voltage and load held during each 1 ms controller interval. The DC motor's two-state linear model has a constant state matrix `A`, so each reference interval is calculated using the closed-form 2×2 matrix exponential, `x[k+1] = x_ss + exp(AT)(x[k] - x_ss)`. The reference covers both real and complex-conjugate motor eigenvalues and checks against RK4 at all recorded controller sample times. The same nominal case and 64 parameter corners pass 1 mA and 1 mrad/s absolute numerical-error limits. Worst observed errors are 15.51 μA and 11.12 μrad/s.

Run `python -m motorlab.reference` to recreate the [exact-reference comparison](evidence/reference_comparison.json). This replays recorded commands to isolate numerical integration error from differences in controller behavior. The reference solves the stated differential equations exactly under each held input; physical motor identification and discretization of the actual measured system remain separate engineering tasks.

The separate saturation experiment commands 300 rad/s from 0.1 to 0.7 s. This exceeds the nominal no-load equilibrium speed of about 202 rad/s at 12 V. The command then returns to 110 rad/s and the experiment runs until 1.6 s. The antiwindup criterion requires recovery into the ±2% band within 0.30 s, faster than the unprotected PI, and lower peak integrator magnitude.

| Result | With antiwindup | Without antiwindup |
|---|---:|---:|
| Recovery time | 0.192 s | 0.882 s |
| Peak absolute integrator state | 7.49 V | 201.02 V |

## Evidence and code

- [Machine-readable result and limits](evidence/metrics.json)
- [Nominal full-rate trace](evidence/tracking.csv) and [saturation traces](evidence/saturation.csv)
- [Parameter corner results for every case](evidence/corners.csv)
- `motorlab/model.py` implements the plant, gain calculation and controller.
- `motorlab/simulation.py` defines stimuli, fixed-step simulation and metric extraction.
- `motorlab/report.py` generates all evidence and enforces acceptance.
- `tests/` checks equilibrium, numerical convergence, saturation and report reproducibility.

## Practical limitations

The numerical motor has ideal speed measurement and an ideal averaged voltage source. A practical controller requires motor identification, encoder and sampling quantization, current sensing and limiting, PWM/timer and power-stage design, braking/regeneration management, fault detection, and bench verification. Peak modeled current is evidence for sizing and follow-up design; the project makes no hardware performance or safety claims. The source and evidence are released under the [MIT license](LICENSE).

## Basys 3 digital-controller extension

The nominal sampled PI is also implemented as a signed fixed-point RTL core,
with a 4,096-vector self-test replay of the original floating-point simulation
and independent integer arithmetic. This validates controller arithmetic, not
the motor or the power stage. The Basys 3 uses only its clock, center button and
LEDs; do not connect a motor or external power electronics. See the
[FPGA verification and bring-up procedure](docs/basys3-pi-bringup.md).
Vivado fitting, timing closure and physical board validation remain pending.
