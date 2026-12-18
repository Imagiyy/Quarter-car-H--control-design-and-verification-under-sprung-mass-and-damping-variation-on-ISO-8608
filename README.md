# Quarter-Car Active Suspension: $H_\infty$ & LQR Robust Control

Design, simulation, and robustness verification of a 2-DOF quarter-car active suspension system comparing **Passive (zero control)**, **LQR**, and **$H_\infty$** state-feedback controllers under **ISO 8608 Class C** road excitation and parametric uncertainty in sprung mass ($m_s$) and suspension damping ($c_s$).

## Overview

Automotive suspension design involves an inherent trade-off between **ride comfort** (minimizing sprung-mass vertical acceleration $\ddot{z}_s$), **suspension travel** (keeping $z_s - z_u$ within physical stroke limits), **road-holding** (minimizing dynamic tire deflection $z_u - z_r$), and **actuator effort** (bounding control force $f_a$).

This repository provides modular MATLAB scripts and a Simulink model ([`untitled.slx`](untitled.slx)) to:

1. Construct the 2-DOF linear state-space quarter-car plant (`build_quarter_car_ss.m`, `quarter_car_params.m`).
2. Synthesize an **LQR** baseline (`lqr_and_passive.m`) and a frequency-weighted **$H_\infty$** controller (`hinfinity_design.m`).
3. Generate deterministic **bump** and stochastic **ISO 8608** road-roughness profiles (`road_profiles.m`).
4. Simulate all three control modes in Simulink with actuator saturation ($\pm 2500\text{ N}$) across nominal and perturbed plant variants (`run_sweep.m`).
5. Verify closed-loop stability and $\|T_{zw}\|_\infty$ norm under $\pm 20\%$ and $\pm 30\%$ variations in $m_s$ and $c_s$ (`check_robust_freq.m`).

## System Model & Parameters

### State-Space Representation (`build_quarter_car_ss.m`)

- **States:** $x = \begin{bmatrix} s_d & \dot{z}_s & t_d & \dot{z}_u \end{bmatrix}^T$, where $s_d = z_s - z_u$ (suspension deflection) and $t_d = z_u - z_r$ (dynamic tire deflection)
- **Inputs:** $u = \begin{bmatrix} \dot{z}_r & f_a \end{bmatrix}^T$ (road vertical velocity disturbance and actuator force)
- **Outputs:** $y = \begin{bmatrix} s_d & \dot{z}_s & t_d & \dot{z}_u & \ddot{z}_s \end{bmatrix}^T$

### Physical Parameters (`quarter_car_params.m`)

| Parameter | Symbol | Nominal Value | Unit |
| --- | --- | --- | --- |
| Sprung mass | $m_s$ | `290` | kg |
| Unsprung mass | $m_u$ | `59` | kg |
| Suspension stiffness | $k_s$ | `16812` | N/m |
| Tire stiffness | $k_t$ | `190000` | N/m |
| Suspension damping | $c_s$ | `1000` | Ns/m |
| Tire damping | $c_t$ | `50` | Ns/m |
| Max actuator force | $f_{a,\max}$ | `2500` | N |
| Max suspension stroke | $s_{d,\max}$ | `0.10` | m |

Supported uncertainty variants scale $m_s$ and $c_s$ simultaneously by $(1 + \Delta)$: `'nominal'` ($0\%$), `'+20pct'`, `'-20pct'`, `'+30pct'`, and `'-30pct'`.

## Controller Designs

### 1. Passive (`ctrl_mode = 1`)
Zero actuator force ($f_a = 0$), representing the baseline spring-damper suspension.

### 2. LQR (`ctrl_mode = 2`, `lqr_and_passive.m`)
Minimizes the quadratic cost:
$$J = \int_0^\infty \left( w_{\text{acc}} \ddot{z}_s^2 + w_{sd} s_d^2 + w_{td} t_d^2 + w_{fa} f_a^2 \right) dt$$

Default selected weights from [`lqr_sweep_table.txt`](lqr_sweep_table.txt) (`s = 1`, `rf = 1e-6`):
- `acc = 1`, `sd = 400`, `td = 2500`, `fa = 1e-6`

### 3. $H_\infty$ Controller (`ctrl_mode = 3`, `hinfinity_design.m`)
Synthesized using `hinfsyn` (`nmeas = 3` for $s_d, \dot{z}_s, \dot{z}_u$; `ncon = 1` for $f_a$) on the generalized plant built with `connect`:

- **Ride comfort weight:** $W_{ab} = \text{makeweight}(1.5, [8 \cdot 2\pi, 2], 40)$
- **Suspension travel weight:** $W_{sd} = \text{makeweight}(2 / s_{d,\max}, [10 \cdot 2\pi, 1 / s_{d,\max}], 0.05 / s_{d,\max})$
- **Dynamic tire load weight:** $W_{td} = \text{makeweight}(0.2, [15 \cdot 2\pi, 1], 5)$
- **Actuator effort weight:** $W_{\text{act}} = 0.1 / f_{a,\max}$
- **Road disturbance weight:** $W_{\text{road}} = 1$

In `init_workspace.m`, `K_hinf_ss` is synthesized on the `-20pct` plant variant and evaluated across perturbed plants.

## Requirements

- **MATLAB & Simulink** (model saved in **R2026a**)
- **Control System Toolbox** (`ss`, `tf`, `lqr`, `lft`)
- **Robust Control Toolbox** (`makeweight`, `connect`, `sumblk`, `hinfsyn`)

## Repository Structure

```text
.
├── init_workspace.m         # Initializes plant parameters, LQR/Hinf controllers, and road signal
├── quarter_car_params.m     # Nominal and perturbed quarter-car parameters
├── build_quarter_car_ss.m   # 2-DOF quarter-car state-space model builder
├── lqr_and_passive.m        # LQR gain synthesis and passive plant model
├── hinfinity_design.m       # Generalized plant interconnection and hinfsyn design
├── road_profiles.m          # Deterministic bump and ISO 8608 (Classes A-E) road profiles
├── run_sweep.m              # Simulink sweep across nominal, +20%, and -20% variants
├── check_robust_freq.m      # Closed-loop stability and H-infinity norm check across +/-20%, +/-30%
├── make_plots.m             # Runs 10 s simulations for all 3 modes and exports individual PNG plots
├── lqr_sweep_table.txt      # LQR weight-tuning sweep summary (linear model, no saturation)
├── untitled.slx             # Simulink closed-loop quarter-car model (with +/-2500 N saturation)
└── figures/                 # Road profile and controller comparison plots
    ├── road_profile.png
    ├── acc_compare.png
    ├── susp_compare.png
    ├── tire_compare.png
    └── force_compare.png
```

## Quick Start

Open MATLAB in the repository root directory and run:

1. **Initialize the workspace** (loads parameters, computes `K_lqr` and `K_hinf_ss`, generates the 10 s ISO 8608 Class C road signal at $V = 20\text{ m/s}$ with `seed = 42`):
   ```matlab
   init_workspace
   ```

2. **Simulate in Simulink** (`untitled.slx` uses `ctrl_mode`: `1` = Passive, `2` = LQR, `3` = $H_\infty$):
   ```matlab
   ctrl_mode = 3;
   out = sim('untitled', 'StopTime', '10');
   ```

3. **Run the robustness time-domain sweep** across `'nominal'`, `'+20pct'`, and `'-20pct'` for all three controllers (prints summary metrics, plots body acceleration, and saves `sweep_results.mat`):
   ```matlab
   run_sweep
   ```

4. **Check closed-loop frequency-domain robustness** of the frozen $H_\infty$ controller across `nominal`, `+/-20pct`, and `+/-30pct`:
   ```matlab
   check_robust_freq
   ```

5. **Regenerate individual plots** (`road_profile.png` and 12 per-controller plots in the working directory):
   ```matlab
   make_plots
   ```

## Results & Comparison Plots

All comparison plots below are evaluated under the default 10 s ISO 8608 Class C road profile ($V = 20\text{ m/s}$, `seed = 42`).

### ISO 8608 Class C Road Profile
![ISO 8608 Class C Road Profile](figures/road_profile.png)

### Controller Comparisons (Passive vs. LQR vs. $H_\infty$)

| Body Acceleration | Suspension Travel |
| :---: | :---: |
| ![Body Acceleration Comparison](figures/acc_compare.png) | ![Suspension Travel Comparison](figures/susp_compare.png) |

| Dynamic Tire Deflection | Actuator Control Force |
| :---: | :---: |
| ![Tire Deflection Comparison](figures/tire_compare.png) | ![Actuator Force Comparison](figures/force_compare.png) |

### LQR Weight Sweep (`lqr_sweep_table.txt`)

Linear model sweep (without actuator saturation) used to select the LQR baseline weights (`s = 1`, `rf = 1e-6`):

| Case | `sd_w` | `td_w` | `rf` | `RMSacc` (m/s²) | `max\|fa\|` (N) | `max\|sd\|` (m) | `RMStd` (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Passive | - | - | - | 0.901 | 0 | 0.0295 | 0.0037 |
| `s=0.1` | 40 | 250 | 1e-07 | 0.193 | 1494 | 0.0536 | 0.0100 |
| `s=0.1` | 40 | 250 | 1e-06 | 0.374 | 915 | 0.0429 | 0.0066 |
| `s=0.1` | 40 | 250 | 1e-05 | 0.656 | 349 | 0.0273 | 0.0044 |
| `s=1` | 400 | 2500 | 1e-07 | 0.360 | 963 | 0.0422 | 0.0068 |
| **`s=1` (selected)** | **400** | **2500** | **1e-06** | **0.445** | **725** | **0.0373** | **0.0059** |
| `s=1` | 400 | 2500 | 1e-05 | 0.668 | 336 | 0.0267 | 0.0043 |
| `s=10` | 4000 | 25000 | 1e-07 | 0.711 | 357 | 0.0247 | 0.0041 |
| `s=10` | 4000 | 25000 | 1e-06 | 0.719 | 344 | 0.0243 | 0.0040 |
| `s=10` | 4000 | 25000 | 1e-05 | 0.764 | 257 | 0.0232 | 0.0039 |

## License

This project is licensed under the [MIT License](LICENSE).
