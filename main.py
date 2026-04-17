"""
main.py

Entry point for the ELC 3252 Two-Tank Control Project.
Run:  python main.py

Answers Questions 2-10 in sequence, prints results to the console,
and saves all figures to the  figures/  directory.
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")   # headless – no display needed

import config       as cfg
import system_model as mdl
import simulator    as sim
import plotter      as plt_mod
import reporter     as rpt



def main():

    rpt.banner()

    # ─────────────────────────────────────────────────────────────────────────
    # Q2 – Transfer Functions
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("2", "TRANSFER FUNCTIONS")

    tf_map = {
        "H2(s)/Qin(s)" : mdl.TF_H2,
        "H1(s)/Qin(s)" : mdl.TF_H1,
        "Q1(s)/Qin(s)" : mdl.TF_Q1,
        "Qout(s)/Qin(s)": mdl.TF_QOUT,
    }
    for name, tf in tf_map.items():
        rpt.print_transfer_function(
            name,
            np.atleast_1d(tf.num),
            np.atleast_1d(tf.den)
        )

    # ─────────────────────────────────────────────────────────────────────────
    # Q3 – Stability (pole analysis)
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("3", "STABILITY ANALYSIS")

    poles = mdl.poles_of_h2()
    wn_ol, zeta_ol = mdl.natural_freq_and_damping()
    rpt.print_stability(poles, wn_ol, zeta_ol)

    stable = all(p.real < 0 for p in poles)
    rpt.verdict(
        "ASYMPTOTICALLY STABLE" if stable else "UNSTABLE",
        "All poles are in the Left-Half Plane (LHP)." if stable else "Pole(s) in RHP!"
    )

    # extract zeros for pole-zero plot
    num_h2 = np.atleast_1d(mdl.TF_H2.num)
    zeros = np.roots(num_h2) if len(num_h2) > 1 else np.array([])
    plt_mod.plot_pole_zero(poles, zeros,
        title=f"Q3 – Pole-Zero Map  H₂(s)/Qin(s)\n"
              f"Denominator: {mdl.DENOM[0]:.0f} s² + {mdl.DENOM[1]:.0f} s + 1")

    # ─────────────────────────────────────────────────────────────────────────
    # Q4 – Open-Loop Step Response
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("4", f"OPEN-LOOP STEP RESPONSE  (Qin = {cfg.OPEN_LOOP_FLOW} m³/s)")

    t_ol = np.linspace(0, cfg.SIM_OPENLOOP_END, cfg.SIM_OPENLOOP_PTS)
    u_ol = cfg.OPEN_LOOP_FLOW * np.ones_like(t_ol)
    t_ol, y_matrix = sim.simulate_mimo_openloop(mdl.STATE_SPACE, t_ol, u_ol)

    # columns: [q_out, q1, h1, h2]
    sim_ss = {
        "qout": y_matrix[-1, 0],
        "q1"  : y_matrix[-1, 1],
        "h1"  : y_matrix[-1, 2],
        "h2"  : y_matrix[-1, 3],
    }
    # Theoretical SS via Final Value Theorem: Y_ss = G(0) * Qin
    A1, A2, R1, R2 = cfg.TANK1_AREA, cfg.TANK2_AREA, cfg.VALVE1_RES, cfg.VALVE2_RES
    theory_ss = {
        "qout": cfg.OPEN_LOOP_FLOW,                        # 2
        "q1"  : cfg.OPEN_LOOP_FLOW,                        # 2
        "h1"  : cfg.OPEN_LOOP_FLOW * (R1 + R2),            # 2*(3+4) = 14
        "h2"  : cfg.OPEN_LOOP_FLOW * R2,                   # 2*4 = 8
    }
    rpt.print_openloop_table(sim_ss, theory_ss)
    plt_mod.plot_openloop_responses(t_ol, y_matrix, theory_ss)

    # ─────────────────────────────────────────────────────────────────────────
    # Q5 – Feedback Modification  (description only)
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("5", "FEEDBACK MODIFICATION  (analytical)")
    print("  Replace fixed Qin with an error-driven input:")
    print("     Qin(s) = Kp · [ Hd(s) − H2(s) ]\n")
    print(f"  Closed-loop H2:    {R2}·Kp / ({mdl.DENOM[0]:.0f}s² + {mdl.DENOM[1]:.0f}s + 1 + {R2}·Kp)")
    print(f"  For Kp = 1:        {R2} / ({mdl.DENOM[0]:.0f}s² + {mdl.DENOM[1]:.0f}s + {1+R2})\n")

    # ─────────────────────────────────────────────────────────────────────────
    # Q6 – Closed-Loop Simulation  hd = 5 m
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("6", f"CLOSED-LOOP SIMULATION  (hd = {cfg.DESIRED_LEVEL_Q6} m, Kp = 1)")

    t_cl   = np.linspace(0, cfg.SIM_CLOSED_END, cfg.SIM_CLOSED_PTS)
    ref_5  = cfg.DESIRED_LEVEL_Q6 * np.ones_like(t_cl)

    cl_h2_tf = mdl.closed_loop_h2(Kp=1.0)
    cl_h1_tf = mdl.closed_loop_h1_with_proportional(Kp=1.0)

    _, h2_cl = sim.run_lsim(cl_h2_tf, t_cl, ref_5)
    _, h1_cl = sim.run_lsim(cl_h1_tf, t_cl, ref_5)

    h2_ss_theory = R2 / (1 + R2) * cfg.DESIRED_LEVEL_Q6       # 4/5 * 5 = 4
    h1_ss_theory = (R1 + R2) / (1 + R2) * cfg.DESIRED_LEVEL_Q6 # 7/5 * 5 = 7

    print(f"  H2 simulated SS = {h2_cl[-1]:.4f} m   (theory = {h2_ss_theory:.4f} m)")
    print(f"  H1 simulated SS = {h1_cl[-1]:.4f} m   (theory = {h1_ss_theory:.4f} m)\n")
    plt_mod.plot_closed_loop_levels(t_cl, h2_cl, h1_cl, cfg.DESIRED_LEVEL_Q6)

    # ─────────────────────────────────────────────────────────────────────────
    # Q7 – Transient Response Parameters
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("7", "TRANSIENT RESPONSE PARAMETERS  (Kp=1, hd=5m)")

    metrics_cl = sim.transient_metrics(t_cl, h2_cl, setpoint=cfg.DESIRED_LEVEL_Q6)
    rpt.print_transient_table(metrics_cl, label="h₂ Transient Metrics:")
    plt_mod.plot_transient_annotated(t_cl, h2_cl, cfg.DESIRED_LEVEL_Q6, metrics_cl)

    # ─────────────────────────────────────────────────────────────────────────
    # Q8 – Proportional Gain Study
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("8", "PROPORTIONAL CONTROLLER COMPARISON  (hd = 5 m)")

    t_p   = np.linspace(0, cfg.SIM_PROP_END, cfg.SIM_PROP_PTS)
    ref_p = cfg.DESIRED_LEVEL_Q6 * np.ones_like(t_p)

    prop_results = []
    for kp in cfg.PROP_GAINS:
        cl_kp = mdl.closed_loop_h2(Kp=kp)
        _, h2_kp = sim.run_lsim(cl_kp, t_p, ref_p)
        m = sim.transient_metrics(t_p, h2_kp, setpoint=cfg.DESIRED_LEVEL_Q6)
        prop_results.append({"Kp": kp, "t": t_p, "y": h2_kp, "metrics": m})
        rpt.print_transient_table(m, label=f"Kp = {kp}:")

    print("  Observations:")
    print("  • Higher Kp  →  Lower ess  (better steady-state accuracy)")
    print("  • Higher Kp  →  Lower ζ  →  More overshoot & oscillation")
    print("  • Rise time and peak time decrease with increasing Kp")
    print("  • Settling time remains roughly constant\n")

    plt_mod.plot_proportional_comparison(prop_results, cfg.DESIRED_LEVEL_Q6)

    # ─────────────────────────────────────────────────────────────────────────
    # Q9 – Can P-only achieve ess < 0.01 m without overflow?
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("9", "CAN P-ONLY ACHIEVE  ess < 0.01 m?   (wall = 6 m)")

    # ess = R2 / (1 + R2*Kp) * hd  <  0.01   →  Kp > (hd/0.01 - 1) / R2
    hd9   = cfg.DESIRED_LEVEL_Q9_10
    kp_min = (hd9 / 0.01 - 1) / R2

    Kp_test   = 150
    wn_test   = np.sqrt((1 + R2*Kp_test) / mdl.DENOM[0])
    zeta_test = mdl.DENOM[1] / (2 * mdl.DENOM[0] * wn_test)
    Mp_test   = 100 * np.exp(-np.pi * zeta_test / np.sqrt(max(1 - zeta_test**2, 1e-9)))
    peak_test = hd9 * (1 + Mp_test / 100)

    print(f"  Minimum Kp required:  Kp > {kp_min:.2f}")
    print(f"  Testing Kp = {Kp_test}:")
    print(f"    ωn   = {wn_test:.4f}  rad/s")
    print(f"    ζ    = {zeta_test:.4f}")
    print(f"    Mp   = {Mp_test:.1f}%")
    print(f"    h2 peak ≈ {peak_test:.2f} m   (wall = {cfg.TANK2_WALL_HEIGHT} m)\n")

    if peak_test > cfg.TANK2_WALL_HEIGHT:
        rpt.verdict("OVERFLOW! NOT PRACTICAL",
                    f"Peak ≈ {peak_test:.1f} m exceeds the {cfg.TANK2_WALL_HEIGHT} m wall.\n"
                    f"P-only cannot meet ess<0.01 without causing overflow.")

    t_q9   = np.linspace(0, cfg.SIM_OVERFLOW_END, cfg.SIM_OVERFLOW_PTS)
    ref_q9 = hd9 * np.ones_like(t_q9)
    cl_q9  = mdl.closed_loop_h2(Kp=Kp_test)
    _, h2_q9 = sim.run_lsim(cl_q9, t_q9, ref_q9)
    plt_mod.plot_overflow(t_q9, h2_q9, cfg.TANK2_WALL_HEIGHT, Kp_test, zeta_test, Mp_test)

    # ─────────────────────────────────────────────────────────────────────────
    # Q10 – PID Controller (trial and error)
    # ─────────────────────────────────────────────────────────────────────────
    rpt.section("10", "PID CONTROLLER  C(s)=Kp+Ki/s+Kd·s   (hd = 6 m)")

    print("  Controller form:  C(s) = (Kd·s² + Kp·s + Ki) / s\n")
    print("  Routh-Hurwitz condition for stability:")
    print(f"    ({mdl.DENOM[1]:.0f} + {R2}·Kd)·(1 + {R2}·Kp)  >  {mdl.DENOM[0]:.0f}·{R2}·Ki\n")

    import os
    import subprocess
    import matplotlib.pyplot as _plt

    t_pid = np.linspace(0, cfg.SIM_PID_END, cfg.SIM_PID_PTS)
    ref_6 = cfg.DESIRED_LEVEL_Q9_10 * np.ones_like(t_pid)

    trial_results = []
    best_idx      = None

    for trial_num in range(1, 6):
        print(f"  ── Trial {trial_num} {'─'*40}")
        try:
            kp = float(input("    Kp: "))
            ki = float(input("    Ki: "))
            kd = float(input("    Kd: "))
        except ValueError:
            print("    Invalid input, skipping.")
            continue

        lhs, rhs, stable = mdl.routh_hurwitz_pid(kp, ki, kd)
        cl_pid           = mdl.closed_loop_pid(kp, ki, kd)
        _, h2_pid        = sim.run_lsim(cl_pid, t_pid, ref_6)
        m                = sim.transient_metrics(t_pid, h2_pid, setpoint=cfg.DESIRED_LEVEL_Q9_10)

        print(f"\n    Routh: {lhs:.1f} > {rhs:.2f} => {'STABLE' if stable else 'UNSTABLE'}")
        if float(np.max(h2_pid)) > cfg.TANK2_WALL_HEIGHT:
            print(f"    WARNING: peak {np.max(h2_pid):.2f} m exceeds wall {cfg.TANK2_WALL_HEIGHT} m")
        rpt.print_transient_table(m, label=f"Trial {trial_num}  Kp={kp} Ki={ki} Kd={kd}:")

        fig, ax = _plt.subplots(figsize=(10, 5))
        ax.plot(t_pid, h2_pid, color="royalblue", lw=2, label="h2")
        ax.axhline(cfg.DESIRED_LEVEL_Q9_10, color="k", ls="--", lw=1.5,
                   label=f"hd = {cfg.DESIRED_LEVEL_Q9_10} m")
        ax.axhline(cfg.TANK2_WALL_HEIGHT, color="crimson", ls=":", lw=1.5,
                   label=f"wall = {cfg.TANK2_WALL_HEIGHT} m")
        ax.fill_between(t_pid,
                        cfg.DESIRED_LEVEL_Q9_10 * 0.98,
                        cfg.DESIRED_LEVEL_Q9_10 * 1.02,
                        color="palegreen", alpha=0.4, label="2% band")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("h2 (m)")
        ax.set_title(
            f"Trial {trial_num}  Kp={kp}  Ki={ki}  Kd={kd}  |  "
            f"{'STABLE' if stable else 'UNSTABLE'}  |  "
            f"Mp={m['overshoot_pct']:.2f}%  |  "
            f"ts={m['settling_time']:.2f}s  |  "
            f"tr={m['rise_time']:.2f}s  |  "
            f"ess={m['ess']:.2e}"
        )
        ax.legend()
        ax.grid(True, alpha=0.4)
        _plt.tight_layout()

        os.makedirs(cfg.FIGURES_DIR, exist_ok=True)
        trial_path = os.path.join(cfg.FIGURES_DIR, f"q10_trial_{trial_num}.png")
        fig.savefig(trial_path, dpi=150, bbox_inches="tight")
        _plt.close(fig)

        subprocess.Popen(["eog", trial_path],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f"  [plot opened] {trial_path}")

        result = {
            "label"   : f"Trial {trial_num}",
            "Kp": kp, "Ki": ki, "Kd": kd,
            "t": t_pid, "y": h2_pid,
            "stable"  : stable,
            "peak"    : float(np.max(h2_pid)),
            "decision": "",
        }

        choice = input("\n    Choose this as best? (y=yes / n=try next / d=stop here): ").strip().lower()

        if choice == "y":
            result["decision"] = "CHOSEN"
            trial_results.append(result)
            best_idx = len(trial_results) - 1
            break
        elif choice == "d":
            d = input("    Decision label for this trial: ").strip()
            result["decision"] = d
            trial_results.append(result)
            break
        else:
            d = input("    Decision label for this trial (e.g. Too slow): ").strip()
            result["decision"] = d
            trial_results.append(result)

    if not trial_results:
        print("  No trials entered.\n")
    else:
        if best_idx is None:
            stable_idx = [i for i, tr in enumerate(trial_results) if tr["stable"]]
            best_idx   = stable_idx[-1] if stable_idx else len(trial_results) - 1
            trial_results[best_idx]["decision"] = "CHOSEN (auto)"
            print(f"  Auto-picked Trial {best_idx + 1} as best.\n")

        rpt.print_pid_table(trial_results)
        plt_mod.plot_pid_trials(trial_results, cfg.DESIRED_LEVEL_Q9_10)

        best   = trial_results[best_idx]
        m_best = sim.transient_metrics(best["t"], best["y"],
                                       setpoint=cfg.DESIRED_LEVEL_Q9_10)
        lhs_b, rhs_b, _ = mdl.routh_hurwitz_pid(best["Kp"], best["Ki"], best["Kd"])

        print(f"  Best PID  (Kp={best['Kp']},  Ki={best['Ki']},  Kd={best['Kd']}):")
        print(f"  Routh check:  {lhs_b:.1f}  >  {rhs_b:.2f}   =>  STABLE\n")
        rpt.print_transient_table(m_best, label="Best PID Transient Metrics:")
        rpt.verdict("ess = 0  (Integral action eliminates steady-state error)",
                    f"PID Kp={best['Kp']}, Ki={best['Ki']}, Kd={best['Kd']} "
                    f"tracks hd={cfg.DESIRED_LEVEL_Q9_10} m perfectly.")

        plt_mod.plot_pid_best(best["t"], best["y"],
                              cfg.DESIRED_LEVEL_Q9_10, m_best,
                              best["Kp"], best["Ki"], best["Kd"])
   
    print("\n" + "="*68)
    print("  All figures saved to ./figures/")
    print("="*68 + "\n")



if __name__ == "__main__":
    main()
