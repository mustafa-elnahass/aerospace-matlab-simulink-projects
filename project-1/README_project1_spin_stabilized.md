# Spacecraft Attitude Dynamics — Project 1: Spin Stabilization

A MATLAB/Simulink coursework simulation of a torque-free, spin-stabilized spacecraft in a near-circular Earth orbit. This repository contains only the files associated with **Final Project 1**; shared orbital-element conversion code is included locally so the repository is self-contained.

## Project overview

The spacecraft is modeled as a rigid body spinning about its maximum principal-inertia axis. The nominal parameters are:

| Parameter | Value |
|---|---:|
| Earth gravitational parameter, μ | 398600.4418 km³/s² |
| Semi-major axis, a | 6678 km |
| Eccentricity, e | 0.001 |
| Inclination | 40° |
| Principal moments, [Ix, Iy, Iz] | [500, 100, 100] kg·m² |
| Initial body rates, [ωx, ωy, ωz] | [5, 0.01, 0.01] deg/s |
| Simulated duration | 3 orbital periods |

Two Project 1 formulations are provided:

1. **Slide-equation model:** two-body orbital motion, torque-free Euler rotational equations, and the linearized attitude kinematics specified for the exercise.
2. **Full nonlinear 6-DOF model:** two-body orbit propagation, quaternion attitude kinematics, rigid-body Euler dynamics, and gravity-gradient torque. This model is included as a higher-fidelity comparison to the simplified course model.

The Simulink builder creates the slide-equation block model. The prebuilt `Project1_SpinStabilized.slx` model is also included.

## Repository structure

```text
spacecraft-attitude-project-1-spin-stabilized/
├── README.md
├── matlab/
│   ├── build_project1_model.m
│   ├── Project1_SpinStabilized.slx
│   ├── orbital_elements_to_state.m
│   ├── params_project1.m
│   ├── project1_deriv_full.m
│   ├── project1_deriv_slide.m
│   ├── quat_to_dcm.m
│   ├── quat_to_euler321.m
│   └── run_project1.m
└── python_preview/
    ├── expected_results.txt
    ├── p1_angles_slide.png
    ├── p1_attitude_full.png
    ├── p1_body_rates.png
    └── p1_orbit_3d.png
```

The preview directory contains reference plots and archived numerical results. The Python script that originally generated those previews was not part of the supplied archive and is therefore not included here.

## Requirements

- MATLAB with the standard numerical ODE and plotting functionality.
- Simulink is required only for the Simulink model/builder workflow.
- No third-party MATLAB toolbox is intentionally required by the numerical script.

## Run the numerical simulation

1. Open MATLAB.
2. Set the current folder to this repository's `matlab/` directory.
3. Run:

```matlab
run_project1
```

The script integrates both formulations, opens result figures, prints key diagnostics, and saves `project1_results.mat` in the current MATLAB folder.

## Build or open the Simulink model

From the `matlab/` directory, run:

```matlab
build_project1_model
```

The builder creates or replaces `Project1_SpinStabilized.slx`, attempts to simulate it, and plots the body rates and orbit-frame angles. You can also open the included `.slx` file directly in Simulink.

## Equations and conventions

The orbital model uses the two-body point-mass equation:

\[
\ddot{\mathbf r}=-\frac{\mu}{\lVert\mathbf r\rVert^3}\mathbf r.
\]

For the torque-free rigid body, the principal-axis Euler equations are:

\[
\begin{aligned}
\dot\omega_x &= -\frac{I_z-I_y}{I_x}\omega_y\omega_z,\\
\dot\omega_y &= -\frac{I_x-I_z}{I_y}\omega_z\omega_x,\\
\dot\omega_z &= -\frac{I_y-I_x}{I_z}\omega_x\omega_y.
\end{aligned}
\]

The slide-equation model uses the linearized orbit-frame kinematics:

\[
\dot\phi=\omega_x+\omega_0\psi,\quad
\dot\theta=\omega_y+\omega_0,\quad
\dot\psi=\omega_z-\omega_0\phi,
\]

where \(\omega_0=\sqrt{\mu/a^3}\). Angles and angular rates are integrated in radians and converted to degrees for plotting.

The full model uses scalar-first quaternions \([q_0,q_1,q_2,q_3]\), with the quaternion representing body-to-inertial attitude. Its gravity-gradient torque is calculated from the nadir direction expressed in body coordinates.

## Archived reference results

The supplied reference output reports:

- Orbital period: approximately **90.52 minutes**.
- Nominal spin rate: **5 deg/s**, constant in the slide-equation model because \(I_y=I_z\).
- Transverse-rate nutation: approximately **0.0141 deg/s** amplitude and **18 s** period.
- Nutation frequency: approximately **0.3491 rad/s**.
- Full-model spin-axis tilt: archived maximum approximately **0.946°** over the simulated interval.

See [`python_preview/expected_results.txt`](python_preview/expected_results.txt) for the full archived diagnostic output, and the PNG files for the corresponding plots. These are supplied reference results, not a claim that the current MATLAB installation has been executed or independently revalidated as part of packaging.

## Modeling limitations

- The slide-equation attitude kinematics are a **linearized** approximation. Over multiple orbits, the plotted orbit-frame angles can wrap or leave the small-angle regime; interpret them as outputs of the specified simplified model, not as universally valid large-angle attitude coordinates.
- The full nonlinear model is still an idealized simulation: it uses a point-mass Earth gravity model and does not represent every environmental disturbance, spacecraft flexibility, actuator, sensor, or operational constraint.
- No hardware-in-the-loop, laboratory, flight, or on-orbit validation is included.
- During packaging, the two Project 1 ODE callbacks were corrected to return derivatives in the declared state order `[r; v; ...]`, including `r_dot = v`. MATLAB/Simulink execution was not available in the packaging environment, so runtime verification remains to be performed by the repository user.

## Reproducibility and reuse

The model parameters are centralized in `matlab/params_project1.m`. Adjust those values to explore different inertia ratios, spin rates, and orbital conditions. Keep units consistent: orbit position is in km, velocity in km/s, time in seconds, inertia in kg·m², and attitude states in radians internally.

No license file was included because no reuse license was specified. Add a license before publishing if you want to grant others explicit reuse rights.
