# Spacecraft Attitude Dynamics — Project 2: Gravity-Gradient Stabilization

A MATLAB/Simulink coursework simulation of a nadir-pointing spacecraft using the linearized gravity-gradient attitude equations. This repository contains only the files associated with **Final Project 2**. The orbital-element conversion helper is included locally so the repository is self-contained.

## Project overview

The model represents a satellite in a nearly circular orbit at approximately 500 km altitude. Its minimum principal-inertia axis is the nadir-pointing body axis:

| Parameter | Value |
|---|---:|
| Earth gravitational parameter, μ | 398600.4418 km³/s² |
| Semi-major axis, a | 6871 km |
| Eccentricity, e | 0.0001 |
| Inclination | 20° |
| Principal moments, [Ix, Iy, Iz] | [2000, 3000, 1000] kg·m² |
| Initial roll, pitch, yaw | [1°, 2°, 0°] |
| Initial roll rate | 0.05 deg/s |
| Initial pitch rate | 0.1 deg/s |
| Simulated duration | 2 orbital periods |

The attitude equations are linearized about the Earth-pointing (LVLH) equilibrium. For these selected inertia values,

\[
c=I_x+I_z-I_y=0,
\]

so the roll, pitch, and yaw equations decouple in the implementation. The numerical script overlays the numerical integration with analytical solutions for the decoupled case.

## Repository structure

```text
spacecraft-attitude-project-2-gravity-gradient/
├── README.md
├── matlab/
│   ├── build_project2_model.m
│   ├── orbital_elements_to_state.m
│   ├── orbit_deriv.m
│   ├── params_project2.m
│   ├── project2_deriv.m
│   └── run_project2.m
└── python_preview/
    ├── expected_results.txt
    ├── p2_librations.png
    ├── p2_orbit_3d.png
    └── p2_rates.png
```

The preview directory contains reference plots and archived numerical results. The Python script that originally generated those previews was not part of the supplied archive and is therefore not included here.

## Requirements

- MATLAB with standard ODE integration and plotting functionality.
- Simulink is required only for the block-diagram builder workflow.
- No third-party MATLAB toolbox is intentionally required by the numerical script.

## Run the numerical simulation

1. Open MATLAB.
2. Set the current folder to this repository's `matlab/` directory.
3. Run:

```matlab
run_project2
```

The script integrates the linearized attitude equations and the two-body orbit, plots attitude angles, rates, and orbit trajectory, compares the numerical attitude solution with its analytical counterpart, and saves `project2_results.mat` in the current MATLAB folder.

## Build the Simulink model

From the `matlab/` directory, run:

```matlab
build_project2_model
```

The builder attempts to create `Project2_GravityGradient.slx`, run it, and plot the attitude angles and rates. The generated `.slx` is not included in this repository; it is created by the script. Simulink execution was not available during packaging, so the builder should be run and checked in the MATLAB/Simulink version you intend to use.

## Model equations

The implementation rearranges the linearized equations into explicit second derivatives:

\[
\ddot\phi=\frac{c\omega_0\dot\psi-4\omega_0^2(I_y-I_z)\phi}{I_x},
\]

\[
\ddot\theta=\frac{3\omega_0^2(I_z-I_x)\theta}{I_y},
\]

\[
\ddot\psi=\frac{-c\omega_0\dot\phi-\omega_0^2(I_y-I_x)\psi}{I_z},
\]

where \(\omega_0=\sqrt{\mu/a^3}\) and \(c=I_x+I_z-I_y\). For the selected inertias, \(c=0\), and the resulting frequencies are:

- Roll: \(2\omega_0\).
- Pitch: \(\omega_0\).
- Yaw: \(\omega_0\) (the configured initial yaw and yaw rate are both zero, so yaw remains zero).

Angles and rates are stored in radians internally and converted to degrees for plots. Orbital position and velocity use km and km/s.

## Important equation note

The original project notes bundled with the archive identify an ambiguity in the pitch-equation row of the assignment slides. This implementation uses

\[
I_y\ddot\theta=3\omega_0^2(I_z-I_x)\theta,
\]

which gives a restoring (oscillatory) pitch response for the supplied inertia ordering \(I_z<I_x<I_y\). The archived notes warn that a slide transcription using \((I_y-I_x)\) instead changes the sign and produces a non-restoring equation. **Check the pitch equation against the official assignment sheet or instructor before treating this interpretation as authoritative.**

## Archived reference results

The supplied reference output reports:

- Orbital period: approximately **94.47 minutes**.
- Pitch libration: frequency \(\omega_0\), period one orbit, archived amplitude approximately **90.23°**.
- Roll libration: frequency \(2\omega_0\), period half an orbit, archived amplitude approximately **22.57°**.
- Yaw remains at **0°** for the selected zero initial yaw and rate.
- Archived numerical/analytical mismatch: approximately **5.5 × 10⁻⁵ degrees** for roll and pitch.

See [`python_preview/expected_results.txt`](python_preview/expected_results.txt) and the PNG previews for the detailed archived values and plots. These are supplied reference results, not a claim that the current MATLAB installation has been executed or independently revalidated as part of packaging.

## Modeling limitations

- The equations are linearized about the nominal Earth-pointing attitude, yet the archived pitch amplitude is about 90°. This is a large excursion and lies outside the usual small-angle interpretation. The result should therefore be presented as the behavior of the supplied linearized equations, not as a high-fidelity prediction of a real spacecraft over that range.
- The decoupling is a consequence of the specifically selected inertia values satisfying \(I_x+I_z-I_y=0\); it is not a general property of gravity-gradient-stabilized spacecraft.
- The orbital model is two-body and does not include perturbations such as J2, atmospheric drag, solar radiation pressure, or third-body gravity.
- No hardware-in-the-loop, laboratory, flight, or on-orbit validation is included.

## Reproducibility and reuse

The model parameters are centralized in `matlab/params_project2.m`. Change the orbit, inertia values, or initial attitude carefully, and note that the analytical overlay in `run_project2.m` is specifically derived for the decoupled case. For nonzero coupling, the current analytical expressions would need to be updated.

No license file was included because no reuse license was specified. Add a license before publishing if you want to grant others explicit reuse rights.
