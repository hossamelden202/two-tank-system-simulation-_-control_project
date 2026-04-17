"""
plotter.py
==========
All Matplotlib figures for the project.
Each function saves to the figures/ directory and returns the Figure object.
"""

import os
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from config import FIGURES_DIR

# ── shared style 
plt.rcParams.update({
    "axes.grid"      : True,
    "grid.alpha"     : 0.4,
    "axes.linewidth" : 1.2,
    "font.size"      : 10,
})


def _savefig(fig, filename: str):
    os.makedirs(FIGURES_DIR, exist_ok=True)
    path = os.path.join(FIGURES_DIR, filename)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    print(f"  [saved] {path}")
    return path


# ── Q3: Pole-Zero Map 
def plot_pole_zero(poles, zeros=None, title="Pole-Zero Map"):
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.axvline(0, color="k", lw=0.8, ls="--", alpha=0.5)
    ax.axhline(0, color="k", lw=0.8, ls="--", alpha=0.5)
    ax.scatter(poles.real, poles.imag, marker="x", s=120,
               color="crimson", lw=2.5, label="Poles", zorder=5)
    if zeros is not None and len(zeros):
        ax.scatter(zeros.real, zeros.imag, marker="o", s=100,
                   facecolors="none", edgecolors="royalblue",
                   lw=2, label="Zeros", zorder=5)
    ax.set_xlabel("Real Axis  (s⁻¹)")
    ax.set_ylabel("Imaginary Axis  (s⁻¹)")
    ax.set_title(title, fontsize=12)
    ax.legend()
    _savefig(fig, "q3_pole_zero_map.png")
    return fig


# ── Q4: Open-Loop Step Responses 
def plot_openloop_responses(t, y_matrix, ss_vals: dict):
    """
    y_matrix columns: [q_out, q1, h1, h2]   (order from state-space)
    ss_vals: dict with theoretical steady-state values
    """
    labels   = ["$q_{out}$ (m³/s)", "$q_1$ (m³/s)", "$h_1$ (m)", "$h_2$ (m)"]
    theories = [ss_vals["qout"], ss_vals["q1"], ss_vals["h1"], ss_vals["h2"]]
    cols     = ["purple", "seagreen", "steelblue", "tomato"]

    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    axes = axes.flatten()

    for i, ax in enumerate(axes):
        ax.plot(t, y_matrix[:, i], color=cols[i], lw=1.8)
        ax.axhline(theories[i], color="k", ls="--", lw=1.2,
                   label=f"SS = {theories[i]:.2f}")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel(labels[i])
        ax.set_title(f"{labels[i].split('(')[0].strip()}  —  Simulated SS = {y_matrix[-1,i]:.4f}")
        ax.legend(fontsize=9)

    fig.suptitle("Q4 — Open-Loop Responses  ($Q_{in}$ = 2 m³/s)", fontsize=13, y=1.01)
    fig.tight_layout()
    _savefig(fig, "q4_openloop_responses.png")
    return fig


# ── Q6: Closed-Loop h1 & h2 
def plot_closed_loop_levels(t, h2_trace, h1_trace, desired_level):
    fig, ax = plt.subplots(figsize=(9, 5))
    ax.plot(t, h2_trace, color="royalblue",  lw=2.5, label="$h_2$ (controlled)")
    ax.plot(t, h1_trace, color="tomato",     lw=2.0, ls="--", label="$h_1$")
    ax.axhline(desired_level, color="k", lw=1.5, ls=":", label=f"$h_d$ = {desired_level} m")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Liquid Level (m)")
    ax.set_title(f"Q6 — Closed-Loop Response   $h_d$ = {desired_level} m  (Kp = 1)", fontsize=12)
    ax.legend()
    _savefig(fig, "q6_closed_loop_h1_h2.png")
    return fig


# ── Q7: Transient Response Annotation 
def plot_transient_annotated(t, h2_trace, setpoint, metrics: dict):
    fig, ax = plt.subplots(figsize=(9, 5))
    ax.plot(t, h2_trace, color="royalblue", lw=2.2, label="$h_2$")
    ax.axhline(setpoint, color="k", ls="--", lw=1.5, label=f"$h_d$ = {setpoint} m")

    # mark peak
    pk_t  = metrics["peak_time"]
    pk_v  = metrics["peak_value"]
    ax.annotate(f"Peak = {pk_v:.3f} m",
                xy=(pk_t, pk_v), xytext=(pk_t + 2, pk_v + 0.15),
                arrowprops=dict(arrowstyle="->", color="crimson"),
                color="crimson", fontsize=9)
    ax.scatter([pk_t], [pk_v], color="crimson", zorder=5, s=60)

    title_str = (
        f"Q7 — Transient Response   $h_d$ = {setpoint} m  (Kp = 1)\n"
        f"$t_r$ = {metrics['rise_time']:.2f} s  |  "
        f"$t_p$ = {metrics['peak_time']:.2f} s  |  "
        f"$M_p$ = {metrics['overshoot_pct']:.2f}%  |  "
        f"$t_s$ = {metrics['settling_time']:.2f} s  |  "
        f"$e_{{ss}}$ = {metrics['ess']:.4f} m"
    )
    ax.set_title(title_str, fontsize=10)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$h_2$ (m)")
    ax.legend()
    _savefig(fig, "q7_transient_annotated.png")
    return fig


# ── Q8: Proportional Gain Comparison 
def plot_proportional_comparison(results: list, desired_level: float):
    """
    results: list of dicts {Kp, t, y, metrics}
    """
    palette = ["steelblue", "crimson", "darkorange"]
    fig, axes = plt.subplots(len(results), 1, figsize=(10, 9), sharex=False)

    for i, (res, ax) in enumerate(zip(results, axes)):
        kp  = res["Kp"]
        ess = res["metrics"]["ess"]
        ax.plot(res["t"], res["y"], color=palette[i], lw=2.0)
        ax.axhline(desired_level, color="k", ls="--", lw=1.2)
        ax.set_ylabel("$h_2$ (m)")
        ax.set_xlabel("Time (s)")
        ax.set_title(f"$K_p$ = {kp}   |   $e_{{ss}}$ = {ess:.5f} m", fontsize=10)

    fig.suptitle("Q8 — Effect of Proportional Gain on $h_2$  ($h_d$ = 5 m)",
                 fontsize=13, y=1.01)
    fig.tight_layout()
    _savefig(fig, "q8_proportional_comparison.png")
    return fig


# ── Q9: Overflow Demonstration ──
def plot_overflow(t, h2_trace, wall_height, Kp, zeta, Mp):
    fig, ax = plt.subplots(figsize=(9, 5))

    # shaded overflow zone
    overflow_region = np.maximum(h2_trace, wall_height)
    ax.fill_between(t, wall_height, overflow_region,
                    color="salmon", alpha=0.55, label="Overflow zone")

    ax.plot(t, h2_trace, color="crimson", lw=2.2, label="$h_2$ response")
    ax.axhline(wall_height, color="k", ls="--", lw=1.8,
               label=f"Wall & $h_d$ = {wall_height} m")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$h_2$ (m)")
    ax.set_title(
        f"Q9 — P-only (Kp={Kp}):  Peak = {max(h2_trace):.2f} m  >>  Wall = {wall_height} m\n"
        f"ζ = {zeta:.4f}   |   Overshoot = {Mp:.1f}%   →   OVERFLOW!",
        fontsize=11
    )
    ax.legend()
    _savefig(fig, "q9_overflow_demonstration.png")
    return fig


# ── Q10: PID Trial Comparison ───
def plot_pid_trials(trial_results: list, desired_level: float):
    """
    trial_results: list of dicts {label, Kp, Ki, Kd, t, y, stable, peak}
    """
    palette = ["#aaaaaa", "#e05c20", "#d4a017", "#1a57a0"]
    line_w  = [1.5, 1.5, 1.5, 3.0]
    fig, ax = plt.subplots(figsize=(11, 6))

    for i, tr in enumerate(trial_results):
        leg = (f"{tr['label']}:  Kp={tr['Kp']}, Ki={tr['Ki']}, Kd={tr['Kd']}"
               f"  {'[CHOSEN]' if i == len(trial_results)-1 else ''}")
        ax.plot(tr["t"], tr["y"], color=palette[i], lw=line_w[i], label=leg)

    ax.axhline(desired_level, color="k", ls="--", lw=1.5, label=f"$h_d$ = {desired_level} m")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$h_2$ (m)")
    ax.set_title("Q10 — PID Trial-and-Error Comparison  ($h_d$ = 6 m)", fontsize=12)
    ax.legend(fontsize=8.5, loc="lower right")
    _savefig(fig, "q10_pid_trials.png")
    return fig


def plot_pid_best(t, h2_trace, desired_level, metrics: dict, Kp, Ki, Kd):
    fig, ax = plt.subplots(figsize=(10, 5))

    # 2 % settling band
    band_lo = desired_level * 0.98
    band_hi = desired_level * 1.02
    ax.fill_between(t, band_lo, band_hi, color="palegreen", alpha=0.5,
                    label="2% settling band")

    ax.plot(t, h2_trace, color="royalblue", lw=2.5, label="$h_2$ (PID)")
    ax.axhline(desired_level, color="crimson", ls="--", lw=1.5,
               label=f"$h_d$ = {desired_level} m")

    title_str = (
        f"Q10 — Best PID:  Kp={Kp},  Ki={Ki},  Kd={Kd}\n"
        f"$t_r$={metrics['rise_time']:.2f} s  |  "
        f"$t_p$={metrics['peak_time']:.2f} s  |  "
        f"$M_p$={metrics['overshoot_pct']:.2f}%  |  "
        f"$t_s$={metrics['settling_time']:.2f} s  |  "
        f"$e_{{ss}}$={metrics['ess']:.2e} m"
    )
    ax.set_title(title_str, fontsize=11)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$h_2$ (m)")
    ax.legend()
    _savefig(fig, "q10_pid_best.png")
    return fig
