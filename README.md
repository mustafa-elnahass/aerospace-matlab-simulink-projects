# Spacecraft Attitude Dynamics — Final Projects 1 & 2

This folder contains a complete, runnable MATLAB/Simulink implementation of the two
course projects shown on the lecture slides, plus Python preview plots that show what
the results look like before you even open MATLAB.

---

## 1. What the assignment actually is

The slides define two simulations of **passively stabilized satellites** — a satellite
whose attitude is held without active control (no thrusters, no reaction wheels):

### Final Project 1 — Spin-stabilized satellite

A rigid satellite spinning about its **maximum-inertia axis** (Ix = 500 > Iy = Iz = 100
kg·m²) at **5 deg/s** (with small transverse rates 0.01 deg/s). You simulate:

* **Orbit dynamics** (the slide's `m·ẍ = Fx` etc.): two-body gravity,
  `r̈ = −μ·r/|r|³`, starting from elements a = 6678 km, e = 0.001, i = 40°.
* **Attitude dynamics**: Euler's rigid-body equations
  `I·ω̇ + ω × (I·ω) = M` with `M = 0` (free spin).
* **Kinematics** (linearized about the orbit frame): `ωx = φ̇ − ω₀ψ`,
  `ωy = θ̇ − ω₀`, `ωz = ψ̇ + ω₀φ`, with the orbital rate
  `ω₀ = √(μ/a³)`.

**Physics point:** a fast spin makes the spacecraft a gyroscope — the spin axis stays
fixed in inertial space and the small transverse perturbation only produces a bounded
*nutation*. The orbit frame (local vertical / local horizontal, LVLH) rotates once per
orbit under the satellite, which is why the Euler angles relative to the orbit frame
keep ramping.

### Final Project 2 — Gravity-gradient stabilized satellite

A nadir-pointing satellite in a ~500 km orbit (a = 6871 km, e = 0.0001, i = 20°) with
Iz = 1000 < Ix = 2000 < Iy = 3000 kg·m². Because the **minimum-inertia axis points at
Earth**, the gravity-gradient torque `N = 3μ/r³·(n̂ × I·n̂)` acts like a spring pulling
the satellite back to Earth-pointing. The slide's linearized equations are:

```
Ix(φ̈ − ω₀ψ̇) + (Iy−Iz)(ω₀²φ + ω₀ψ̇) = 3ω₀²(Iz−Iy)φ
Iy·θ̈                             = 3ω₀²(Iz−Ix)θ
Iz(ψ̈ + ω₀φ̇) + (Iy−Ix)(ω₀²ψ − ω₀φ̇) = 0
```

**Physics point:** with these inertias `c = Ix + Iz − Iy = 0` exactly, so the three
axes **decouple** into independent librations. The simulation must show bounded
oscillations around the Earth-pointing attitude — that *is* gravity-gradient
stabilization.

---

## 2. What the end result of the project should be

For a course like this, the expected deliverable is typically:

1. **A Simulink model (.slx)** implementing the equations as an integrator/gain block
   diagram (this repo builds both models for you).
2. **Result plots** (Simulink scopes or exported figures):
   * Project 1: body rates ωx, ωy, ωz vs time; Euler angles vs the orbit frame; orbit
     trajectory (XYZ).
   * Project 2: φ(t), θ(t), ψ(t) librations and their rates; orbit trajectory.
3. **A short report**: the equations, the block diagram, the parameter table, the
   plots, and 2–3 sentences of interpretation per project (see §4 for the numbers and
   the interpretation you can reuse).

---

## 3. How to run everything (MATLAB)

All MATLAB files are in `matlab/`. Run them from that folder.

**Script path (no Simulink needed):**

```matlab
run_project1     % Project 1: plots + key numbers, saves project1_results.mat
run_project2     % Project 2: plots + key numbers, saves project2_results.mat
```

`run_project1` runs *two* models: (a) the slide-exact model (Euler equations +
linearized kinematics) and (b) a full nonlinear 6-DOF model (quaternion attitude +
real gravity-gradient torque) as a cross-check.

**Simulink path:**

```matlab
build_project2_model    % creates Project2_GravityGradient.slx, runs it, plots
build_project1_model    % creates Project1_SpinStabilized.slx, runs it, plots
```

Each builder creates the model from primitive blocks (integrators, gains, sums, an
orbit subsystem with a 1/r³ gravity network, XYZ Graph, scopes, To Workspace blocks),
saves the .slx, then tries to run it and produce the result figures. Units inside the
models are **radians**; plots convert to degrees.

**Python preview (no MATLAB needed):** `python_preview/` already contains the result
figures and `expected_results.txt` produced by an independent Python implementation of
the same equations — use them to check your MATLAB/Simulink output.

---

## 4. Verified expected results (computed independently in Python)

### Project 1 (spin-stabilized)

| Quantity | Value |
|---|---|
| Orbital rate ω₀ = √(μ/a³), a = 6678 km | 1.1569e-3 rad/s = 0.0663 deg/s |
| Orbital period | 5431 s = 90.5 min |
| Spin rate ωx | constant 5.0000 deg/s (Iy = Iz ⇒ ω̇x = 0 exactly) |
| Nutation of ωy, ωz | oscillation, amplitude 0.0141 deg/s, period 18.0 s |
| Nutation rate k = (Ix−Iz)/Iy·ωx | 0.3491 rad/s (FFT peak of ωy: 0.3490) |
| Nutation cone half-angle | 0.162° |
| Spin-axis drift (full 6-DOF, GG torque, max 8.0e-4 N·m) | ≤ 0.95° over 3 orbits |

Interpretation: the spin is **stable** (Ix is the maximum inertia axis), ωy/ωz just
nutation-precess around the spin axis at 18 s period, and the spin axis stays fixed in
inertial space (the ~1°/3-orbit drift is the tiny gravity-gradient torque acting on the
spinning body). Relative to the *orbit frame* the angles ramp/wrap — a spinning
satellite does not track Earth; that is normal, and it is exactly what Project 2 fixes.

### Project 2 (gravity-gradient stabilized)

| Quantity | Value |
|---|---|
| Orbital rate ω₀, a = 6871 km | 1.1085e-3 rad/s = 0.0635 deg/s |
| Orbital period | 5668 s = 94.5 min |
| Coupling c = Ix + Iz − Iy | 0 ⇒ roll/pitch/yaw decouple |
| Pitch libration | frequency ω₀, period 5668 s (one cycle per orbit), amplitude 90.2° |
| Roll libration | frequency 2ω₀, period 2834 s (two per orbit), amplitude 22.6° |
| Yaw | stays at 0 (zero initial yaw and yaw rate) |
| Numeric vs analytic mismatch | ≤ 6e-5 deg |

Interpretation: all three angles stay **bounded** — no exponential divergence — which
is the signature of gravity-gradient stabilization with the minimum-inertia axis
nadir-pointing (Iz < Ix < Iy). Note the amplitudes are large because the slide's
initial rates (0.1 and 0.05 deg/s) are big compared to the libration phase rates
(0.0635 and 0.127 deg/s); the exercise still works because the point is *boundedness*,
not small angles. If your instructor wants small librations, re-run with e.g.
θ̇₀ = 0.01 deg/s ⇒ pitch amplitude ≈ 9°.

---

## 5. Notes and assumptions (worth one line in your report)

* **Project 2, pitch equation:** the slide's second row reads
  `Iy·θ̈ = 3ω₀²(Iy−Ix)θ`, which would make the pitch motion *unstable*
  (exponential growth) — impossible for a slide titled "gravity-gradient
  stabilization" and inconsistent with the pattern of the other two rows
  (torque about an axis uses the inertias about the *other two* axes). The
  physically correct reading, used here, is `Iy·θ̈ = 3ω₀²(Iz−Ix)θ`, i.e.
  `Iy·θ̈ + 3ω₀²(Ix−Iz)θ = 0` — the classic pitch libration equation with
  frequency `ω₀√(3(Ix−Iz)/Iy)`. Double-check this row against your textbook.
* **Project 1 angles:** because the satellite spins at 5 deg/s, the angles from the
  linearized kinematics grow far beyond the small-angle assumption (φ wraps every
  72 s, θ every orbit, ψ drifts quadratically). The physically meaningful outputs are
  the constant spin rate, the bounded 18 s nutation, and the inertially fixed spin
  axis — all plotted.
* **Full vs slide model (Project 1):** body rates differ by ≤ 0.13 deg/s; the
  difference is the orbit-rate transport term (~ω₀ = 0.066 deg/s per axis) that the
  slide's linearized kinematics neglects, plus the tiny GG torque. The 18 s nutation is
  identical in both.
* μ = 398600.4418 km³/s²; orbit angles in degrees, dynamics in radians; the Simulink
  models integrate in radians.
* Files: `python_preview/expected_results.txt` lists every number above with the
  checks (FFT peak, torque magnitude, numeric-analytic mismatch) that produced it.
