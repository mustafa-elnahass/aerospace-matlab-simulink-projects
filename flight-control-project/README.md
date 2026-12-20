# Flight Control and Guidance — Final Project

**Course:** Flight Control and Guidance  
**Author:** Mustafa Elnahass  
**Primary tools:** MATLAB, Simulink, Python  
**Project type:** Undergraduate coursework and simulation study  
**Status:** Academic project; selected scripts and model builders require further portability and verification work.

## Overview

This project brings together three related topics from flight dynamics, feedback control, and autonomous-vehicle guidance. The work is organized as a sequence: establish a simplified dynamic model, study feedback-control behaviour, and then examine guidance and path-following concepts in a separate fixed-wing UAV simulation.

The repository includes MATLAB implementations, Python companion scripts, generated figures, and the final written report in PDF, DOCX, and LaTeX formats.

The project is intended for coursework, numerical experimentation, and learning. It is **not** an operational flight-control system, a deployable guidance system, or a validated model of a real aircraft or missile. No hardware-in-the-loop, flight-test, or operational validation is claimed.

## Project contents

### Part I — Longitudinal dynamics linearization

A simplified longitudinal flight-dynamics case study is linearized about a selected operating condition. The work illustrates:

- Nonlinear state-model formulation and local Jacobian linearization.
- State-space representation and open-loop stability analysis.
- Transfer-function and frequency-response analysis.
- Pole/zero interpretation and time-response visualization.
- A separate simple-pendulum example to illustrate the local nature of linearization and the difference between equilibria.

**Main files**

- `matlab_code/part1_linearization.m` — MATLAB implementation.
- `matlab_code/run_part1.py` — Python companion analysis and plotting script.

### Part II — Three-loop autopilot coursework

This part studies a classical nested feedback-control architecture for the simplified longitudinal model. The report compares open-loop and closed-loop behaviour and discusses damping, response characteristics, disturbance response, and sensitivity to design choices. A linear-quadratic design approach is also discussed in the report and implementation.

**Main files**

- `matlab_code/part2_three_loop_autopilot.m` — MATLAB control-system analysis.
- `matlab_code/run_part2.py` — Python companion analysis and plotting script.

The controller simulations are educational mathematical models. Their parameters and responses must not be interpreted as specifications for a real vehicle or as evidence of operational suitability.

### Part III — Fixed-wing UAV guidance and path-following study

This part uses a reduced-order fixed-wing UAV guidance model, based on the Aerosonde reference vehicle discussed in the cited textbook. The study includes:

- Straight-line path following.
- Circular-orbit following.
- Dubins-style path construction for selected path cases.
- Simplified wind-disturbance examples.
- A theory-level proportional-navigation (PN) guidance exercise and an examination of how simplified autopilot response lag affects the simulated result.
- A combined UAV guidance demonstration and a high-level guidance architecture figure.

**Main files**

- `matlab_code/part3_uav_guidance.m` — MATLAB implementation.
- `matlab_code/run_part3.py` — Python companion analysis and plotting script.

The UAV simulation is a reduced-order guidance demonstration, not a complete nonlinear six-degree-of-freedom aircraft model. The PN material is included solely as an academic control-theory exercise and must not be adapted for real-world weapon or interception use.

### Part IV — Simulink model construction

`matlab_code/part4_simulink_models.m` programmatically creates several illustrative Simulink block diagrams related to the preceding topics.

**Important:** this file is a model-construction prototype, not proof that every generated diagram is a complete executable simulation. The three-loop diagram has signal connections, while the PN and UAV diagrams currently create block layouts without a complete set of signal connections. Inspect and verify each generated model in MATLAB/Simulink before treating it as runnable.

## Repository structure

```text
Flight_Control_Project/
├── README.md
├── Flight_Control_Final_Project_Report.pdf
├── Flight_Control_Final_Project_Report.docx
├── Flight_Control_Final_Project_Report.tex
├── Flight_Control_Report_Body.pdf
├── Flight_Control_Report_Body.tex
├── cover.pdf
├── matlab_code/
│   ├── part1_linearization.m
│   ├── part2_three_loop_autopilot.m
│   ├── part3_uav_guidance.m
│   ├── part4_simulink_models.m
│   ├── run_part1.py
│   ├── run_part2.py
│   └── run_part3.py
└── results/
    ├── *.png
    └── (generated figures and reference plots)
```

The `results/` folder contains figures supplied with the project. The final report uses many of these figures to document the analysis.

### Selected results

**Feedback-control study**

![Three-loop closed-loop response](results/threeloop_step_response.png)

**Fixed-wing UAV path-following example**

![Straight-line path following](results/straightline_following.png)

**Dubins-style path example**

![Dubins-style path](results/dubins_path.png)

**Guidance architecture overview**

![UAV guidance architecture](results/guidance_architecture.png)

## Software and dependencies

### Python companion scripts

The Python scripts use:

- Python 3
- NumPy
- SciPy
- Matplotlib

Install the main Python dependencies with:

```bash
python -m pip install numpy scipy matplotlib
```

No `requirements.txt` is currently included in this archive.

**Portability note:** the Python scripts currently contain a machine-specific output directory (`/home/z/my-project/download/results`). Parts I and II also refer to Linux font files by absolute path. These paths will not work on a typical Windows computer and may not exist on another Linux installation. Before rerunning the Python scripts, change `RESULTS_DIR` in each `run_part*.py` file to the project's local `results/` directory and make the font setup optional or use fonts installed on your machine. The pre-generated images in `results/` can be viewed without rerunning the scripts.

After correcting those local paths, run a Python companion script from the project root, for example:

```bash
python matlab_code/run_part1.py
python matlab_code/run_part2.py
python matlab_code/run_part3.py
```

Each script produces plots for its corresponding part. The Python scripts are companion implementations; they are not guaranteed to reproduce every MATLAB figure or every item in the written report exactly.

### MATLAB and Simulink

The MATLAB scripts use functionality from MATLAB's Control System Toolbox for state-space, transfer-function, response, and frequency-domain analysis. Simulink is required for the model-construction script.

Run the scripts from the project root so relative paths to `results/` resolve consistently. Ensure the `results/` directory exists before running scripts that save figures.

```matlab
run('matlab_code/part1_linearization.m')
run('matlab_code/part2_three_loop_autopilot.m')
run('matlab_code/part3_uav_guidance.m')
```

The Simulink model-construction script can be opened and inspected separately:

```matlab
run('matlab_code/part4_simulink_models.m')
```

Generated Simulink models are saved in MATLAB's current working directory. As noted above, the PN and UAV block diagrams are incomplete construction prototypes and need further wiring and verification.

## Reports and figures

- `Flight_Control_Final_Project_Report.pdf` — full final report.
- `Flight_Control_Final_Project_Report.docx` — editable report document.
- `Flight_Control_Final_Project_Report.tex` — LaTeX source for the full report.
- `Flight_Control_Report_Body.pdf` and `Flight_Control_Report_Body.tex` — report-body versions.
- `results/` — exported plots covering linearization, control-system responses, path following, and guidance demonstrations.

The PDF report is the main narrative reference for the assumptions, analysis, interpretations, and bibliography. The MATLAB and Python scripts are the computational companion material.

## Basic source checks

The three Python companion scripts pass Python bytecode compilation (`py_compile`), which checks syntax but does not establish that the scripts execute successfully on another computer. Runtime execution still requires the output-path and font-path adjustments described above. MATLAB and Simulink execution has not been independently verified in this packaging environment.

## Technical limitations and verification notes

A few limitations should be understood before using the results in further academic work:

1. **Simplified models:** the longitudinal model is linearized about a selected operating point. Its conclusions apply locally to that model and operating condition.
2. **Reduced-order UAV simulation:** the guidance section does not implement a complete nonlinear six-degree-of-freedom aircraft model, detailed actuator dynamics, or a validated onboard autopilot.
3. **Simplified environment:** the wind examples are idealized simulation inputs, not measured atmospheric data or a validated weather field.
4. **Dubins implementation scope:** the code implements selected Dubins-style path cases; it should not be described as a verified general-purpose global path planner without further tests.
5. **Simulink completeness:** the model builder creates block diagrams, but the PN and UAV diagrams are not fully connected in the current script.
6. **Python portability:** hard-coded Linux paths and font locations must be corrected before running the Python scripts on another computer.
7. **No physical validation:** no real aircraft, missile, hardware-in-the-loop system, or flight-test data were used to validate the models.

The project should therefore be presented as an undergraduate simulation and control-systems coursework project, not as a flight-qualified design or a physically validated guidance system.

## References

The report cites the principal textbooks and references used in the coursework, including:

- Beard, R. W., and McLain, T. W., *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012.
- Blakelock, J. H., *Automatic Control of Aircraft and Missiles*, Wiley.
- Slotine, J.-J. E., and Li, W., *Applied Nonlinear Control*, Prentice Hall.
- Franklin, G. F., Powell, J. D., and Emami-Naeini, A., *Feedback Control of Dynamic Systems*, Prentice Hall.
- Zipfel, P. H., *Modeling and Simulation of Aerospace Vehicle Dynamics*, AIAA.
- Chen, C.-T., *Linear System Theory and Design*, Saunders College Publishing, 1984.

See the References section in `Flight_Control_Final_Project_Report.pdf` and the LaTeX source for the complete bibliography.

## License

No license file was included in the supplied archive. Unless a license is added, the source should be treated as copyrighted by its author and reuse permissions should not be assumed.
