# ELC 3252 – Two-Tank Liquid-Level Control System
**Cairo University | Computer Engineering | Spring 2026**

---

## Project Overview

This project models and analyzes a two-tank hydraulic system using Python.  
It answers Questions 2–10 from the ELC 3252 project brief:

| Question | Topic |
|----------|-------|
| Q2 | State-space model & all 4 transfer functions |
| Q3 | Stability analysis via pole locations |
| Q4 | Open-loop step response (Qin = 2 m³/s) |
| Q5 | Feedback control architecture (analytical) |
| Q6 | Closed-loop simulation for hd = 5 m |
| Q7 | Transient-response metrics |
| Q8 | Proportional gain comparison (Kp = 1, 10, 100) |
| Q9 | Can P-only achieve ess < 0.01 m without overflow? |
| Q10 | PID controller design by trial-and-error |

---

## File Structure

```
two_tank_project/
│
├── main.py          ← Entry point – run this
├── config.py        ← All physical parameters & simulation settings
├── system_model.py  ← State-space, transfer functions, CL models
├── simulator.py     ← lsim wrappers & transient-metric calculations
├── plotter.py       ← All Matplotlib figures (saved to figures/)
├── reporter.py      ← Console pretty-printing helpers
│
└── figures/         ← Auto-created; all output PNGs saved here
```

---

## Requirements

```
Python >= 3.8
numpy
scipy
matplotlib
```

Install dependencies in one command:

```bash
pip install numpy scipy matplotlib
```

---

## How to Run

```bash
# 1. Navigate to the project folder
cd two_tank_project

# 2. Run the main script
python main.py 
OR 
python3 main.py
```

The script will:
- Print all results and analysis to the terminal
- Save 8 figures to the `figures/` directory

---

## Output Figures

| File | Description |
|------|-------------|
| `q3_pole_zero_map.png` | Pole-zero map of H2(s)/Qin(s) |
| `q4_openloop_responses.png` | h1, h2, q1, qout open-loop responses |
| `q6_closed_loop_h1_h2.png` | Closed-loop h1 & h2 for hd = 5 m |
| `q7_transient_annotated.png` | h2 with peak annotation & metrics |
| `q8_proportional_comparison.png` | h2 for Kp = 1, 10, 100 |
| `q9_overflow_demonstration.png` | Overflow zone at high Kp |
| `q10_pid_trials.png` | All 4 PID trial responses |
| `q10_pid_best.png` | Best PID with settling band |

---

## System Parameters

| Symbol | Value | Units | Description |
|--------|-------|-------|-------------|
| A1 | 6 | m² | Tank 1 cross-section |
| A2 | 5 | m² | Tank 2 cross-section |
| R1 | 3 | s/m² | Valve 1 resistance (inter-tank) |
| R2 | 4 | s/m² | Valve 2 resistance (outlet) |

To change any parameter, edit **`config.py`** only — everything else updates automatically.

---

## Key Results Summary

- **Stability**: Both open-loop poles are in the LHP → asymptotically stable
- **Open-loop SS**: h1=14 m, h2=8 m, q1=qout=2 m³/s  ✓
- **P-only ess** reduces with higher Kp but causes overflow for ess < 0.01 m
- **PID** (Kp=5, Ki=0.12, Kd=18) eliminates steady-state error entirely

---

*ELC 3252 – Control Engineering | Prof. Dr. Ragia Badr & Dr. Meena Elia*
