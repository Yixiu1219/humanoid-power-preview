# `humanoid-power-preview`

**Trajectory-Preview Feedforward Power Requests and Peak Shaving in Dual-Arm Humanoid Robots**

[![Status](https://img.shields.io/badge/Status-Under%20Review-1F4E79.svg)](#citation)
[![Python](https://img.shields.io/badge/Python-3.9%2B-1B7F79.svg)](#installation)
[![License](https://img.shields.io/badge/License-MIT-C04A24.svg)](#license)

Official code, analytical verification suite, calibrated power-prediction models, and standardized hardware benchmark documentation accompanying the paper:

> **Trajectory-Preview Feedforward Power Requests and Peak Shaving in Dual-Arm Humanoid Robots**  
> Hongxing Liu$^{a,*}$, Guangdi Hu$^b$, Shide Xiao$^a$, Feng Guo$^c$  
> $^a$ School of Mechanical Engineering, Southwest Jiaotong University, Chengdu, 610031, P.R. China  
> $^b$ School of Vehicles and Intelligent Transportation, Fuyao University of Science and Technology, Fuzhou, 350109, P.R. China  
> $^c$ Institute for Materials Research (IUMAT), Hasselt University, Wetenschapspark 1, 3590 Diepenbeek, Belgium  
> $^*$ Corresponding author: `lhx@my.swjtu.edu.cn` | ORCID: [0009-0006-4212-0416](https://orcid.org/0009-0006-4212-0416)

---

## Overview

Onboard power-distribution boards in full-scale humanoid robots enforce strict overcurrent and overvoltage limits across head, waist, and dual-arm motor rails. During high-speed collaborative tasks—such as bimanual logistics sorting, industrial loading/unloading, and material handling—or under drive-controller communication jitter, discontinuous or abrupt acceleration commands can inject severe instantaneous current surges that trip protection circuits, cause arm power shutoff, reduce task success rates, and risk motor overheating.

`humanoid-power-preview` provides a **platform-agnostic** trajectory-preview feedforward power request and peak-shaving framework designed for general multi-DOF humanoid robots. Because the formulation relies only on standard joint-space dynamics, shared-bus rail telemetry, and reference-preview interfaces, it transfers directly across diverse dual-arm humanoid hardware architectures.

### Core Components

1. **Online Residual Power Calibration (CWLS):** Four-term normalized joint-space regressor combining velocity, squared-velocity, squared-torque, and static-baseline terms updated causally via constrained exponentially weighted least squares with one-sided safety margins.
2. **Exact $O(H)$ Continuous-Time Lipschitz Envelope:** Linear-time two-pass forward–backward propagation over nodal upper bounds and piecewise slew-rate limits, constructing the unique pointwise-tightest continuous-time envelope $p^\star(t)$ bounding worst-case peak load, positive energy, and arbitrary sub-window integrals (cutting peak conservatism by up to **91.7%** vs. local two-endpoint bounds).
3. **Supply Admissibility, Timing Bounds & Bounded-Time Negotiation:** Unified first-order RC battery pulse-current admissibility $I_{\mathrm{adm}}(d)$, history-anchored cross-action rolling checks via exact finite breakpoint/stationary-point evaluation, correlated common-shift vs. pointwise-dilated timing-uncertainty bounds, and a deterministic bounded-time negotiation loop (Algorithm 1) with $C^2$ quintic path-progress splices.
4. **Two-Level Multi-Timescale Evaluation Toolkit:** Exact continuous-time zero-order-hold (ZOH) maximum moving-average estimators ($h \in [20\,\mathrm{ms}, 60\,\mathrm{s}]$), bilateral superposition factorization ($C_h = U_h \gamma_h$), integrated mean-excess profiles $G(c)$, RMS current variance–mean decomposition, and symmetric battery energy decomposition.

---

## Key Results Summary

### 1. Synthetic Analytical Verification (`>1,500` Test Cases)
- **Two-pass $O(H)$ envelope vs. $O(H^2)$ direct minimization:** max pointwise discrepancy $< 10^{-10}\text{ W}$; benchmark peak reduced $60 \to 5\text{ W}$ (**$-91.7\%$**) and energy $74.25 \to 9.0\text{ J}$ (**$-87.9\%$**).
- **Retimed electrical energy convexity:** matches high-resolution quadrature to $< 10^{-9}\text{ J}$ ($T^\star = 0.73\text{ s}, E^\star = 13.0\text{ J}$).
- **RC pulse-current admissibility:** matches 4096-step implicit trapezoidal ODE integration to $< 2 \times 10^{-8}\text{ V}$.
- **Rolling finite checks & $C^2$ quintic splices:** exact to $< 10^{-9}\text{ W}$ and $< 6.1 \times 10^{-12}$ boundary continuity error.

### 2. Full-Scale Dual-Arm Humanoid Hardware Validation (`6900.21 s`, 4 Paired Runs)

| Experiment / Regime | Bilateral 100-ms Current $\Delta I_{0.1\,\mathrm{s}}$ | Bilateral 100-ms Power $\Delta C_{0.1\,\mathrm{s}}$ | Battery BMS Peak Current | Arm 30-s Max $\Delta C_{30\,\mathrm{s}}$ | Online CWLS RMSE (FF) | $O(H)$ Envelope Coverage (FF) | $>1800\text{ W}$ Exceedances (Ctrl $\to$ FF) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Exp. 1:** Real high-power sorting (1190.4 s) | **$-20.41\%$** | **$-30.78\%$** | **$-48.74\%$** | $+4.41\%$ | **51.2 W** (3.63%) | **99.13%** | 1280 $\to$ **0** ($-100\%$) |
| **Exp. 2:** Complete 500-parcel benchmark | **$-18.63\%$** | **$-24.97\%$** | **$-48.31\%$** | $+4.01\%$ | **42.0 W** (2.97%) | **99.24%** | 779 $\to$ **0** ($-100\%$) |
| **Exp. 3G:** Recorded replay, gentle (224.6 s) | **$-3.87\%$** | **$-9.08\%$** | Pack peaks down | $+0.68\%$ | **163.4 W** (11.96%) | **99.03%** | 63 $\to$ **32** ($-49.2\%$) |
| **Exp. 3F:** Recorded replay, fast (318.3 s) | **$-10.78\%$** | **$-18.30\%$** | Pack peaks down | $+7.48\%$ | **137.3 W** (10.05%) | **99.14%** | 877 $\to$ **17** ($-98.1\%$) |

- **Task & Energy Benchmark (Exp. 2):** 500/500 on-time completion in both runs, **$-66.2\%$** 14-axis tracking RMS error (`0.0125 -> 0.0042 rad`), and **$-13.71\%$** whole-robot net battery energy (`203.58 -> 175.67 Wh`).
- **Hard Real-Time Feasibility:** Full two-pass $O(H)$ envelope construction and Algorithm 1 excess evaluation executes in **4.72–4.93 µs/segment** on a standard CPU ($>200\times$ faster than a 1-ms EtherCAT control cycle).

---

## Repository Structure

```text
humanoid-power-preview/
├── README.md
├── LICENSE
├── CITATION.cff
├── requirements.txt
├── core/
│   ├── cwls_calibrator.py         # Online constrained weighted least squares (Eq. 10–11)
│   ├── lipschitz_envelope.py      # Exact O(H) two-pass continuous-time envelope (Eq. 16–19)
│   ├── rc_battery_limit.py        # First-order RC pulse-current admissibility (Eq. 20–21)
│   ├── rolling_ledger.py          # History-anchored rolling & timing-uncertainty checks (Eq. 22–27)
│   ├── quintic_splice.py          # Closed-form C2 path-progress candidate splices
│   └── negotiation_loop.py        # Bounded-time negotiation controller (Algorithm 1)
├── models/
│   ├── regressor_configs/         # Reference normalization scales & box parameter bounds (Theta)
│   └── battery_ecm_params.yaml    # Representative 48-V dual-pack RC parameters
├── experiments/
│   ├── run_analytical_suite.py    # Reproduces Table 3 & Fig. 2 (>1,500 synthetic checks)
│   ├── run_hardware_envelope.py   # Reproduces Table 9 & Fig. 8 (causal CWLS, O(H) coverage, Alg. 1)
│   └── run_multiscale_metrics.py  # Reproduces Tables 5–8 & Figs. 3–7, 9 (ZOH multi-timescale audit)
├── data/
│   ├── README_data.md             # Standardized telemetry schema & availability notes
│   ├── sample/                    # Lightweight synthetic / anonymized sample traces for quickstart
│   └── processed/                 # Processed summary tables & figure-reproduction CSVs/JSONs
└── figures/                       # Scripts to regenerate publication-quality vector figures
```

---

## Standardized Telemetry Schema

To remain independent of vendor-specific middleware topics or hardware board identifiers, datasets and evaluation scripts use a unified three-table schema (CSV or Parquet):

| File / Table | Sampling Rate | Required Columns | Description |
|---|---:|---|---|
| `joint_states.parquet` | ~100 Hz | `timestamp_s`, `q_cmd_1..N`, `q_meas_1..N`, `dq_meas_1..N`, `tau_meas_1..N` | Commanded/measured multi-DOF joint trajectories and torques |
| `arm_rail_power.parquet` | ~100–200 Hz | `timestamp_s`, `v_left_V`, `i_left_A`, `v_right_V`, `i_right_A` | Upper-body power-board arm-rail voltages and branch currents |
| `bms_power.parquet` | ~1 Hz | `timestamp_s`, `v_pack1_V`, `i_pack1_A`, `v_pack2_V`, `i_pack2_A`, `soc1_pct`, `soc2_pct`, `temp1_C`, `temp2_C` | Dual-pack battery-side signed output, SOC, and temperature |

> **Data Availability:** Synthetic analytical verification suites, model parameter templates, and processed benchmark summaries are provided directly in this repository. Additional experimental telemetry supporting the findings of the paper is available from the corresponding author upon reasonable request.

---

## Installation

```bash
git clone https://github.com/<your-github-username>/humanoid-power-preview.git
cd humanoid-power-preview
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Core dependencies: `numpy>=1.24`, `scipy>=1.10`, `pandas>=2.0`, `pyarrow>=12.0`, `matplotlib>=3.7`, `pyyaml>=6.0`.

---

## Quick Start

### 1. Run the Constructive Analytical Verification Suite (`>1,500` cases)
```bash
python3 experiments/run_analytical_suite.py
```

### 2. Evaluate Online CWLS, $O(H)$ Envelope Coverage, and Algorithm 1 Triggers
```bash
python3 experiments/run_hardware_envelope.py \
  --data-dir data/sample \
  --horizon 5 \
  --cap-watts 1800 \
  --forgetting 0.992
```

### 3. Compute Exact Multi-Timescale ZOH Current & Power Metrics
```bash
python3 experiments/run_multiscale_metrics.py \
  --ctrl-dir data/sample/ctrl \
  --ff-dir data/sample/ff \
  --horizons 0.02 0.05 0.1 0.2 0.5 1 2 5 10 30 60
```

---

## Citation

If you find this framework, analytical verification suite, or benchmark methodology useful in your research, please cite:

```bibtex
@article{liu2026humanoid_power_preview,
  author  = {Liu, Hongxing and Hu, Guangdi and Xiao, Shide and Guo, Feng},
  title   = {Trajectory-Preview Feedforward Power Requests and Peak Shaving in Dual-Arm Humanoid Robots},
  journal = {Engineering Science and Technology, an International Journal},
  year    = {2026},
  note    = {Submitted manuscript}
}
```

---

## Acknowledgments

We gratefully acknowledge experimental platform access and technical support during the dual-arm humanoid hardware experiments, as well as institutional support from the School of Mechanical Engineering at Southwest Jiaotong University and the School of Vehicles and Intelligent Transportation at Fuyao University of Science and Technology. Feng Guo is supported by the Research Foundation – Flanders (FWO) under Grant No. 1252326N.

---

## License

This repository's source code is released under the [MIT License](LICENSE). Processed benchmark summaries and documentation are released under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
