"""
reporter.py
===========
Pretty-print helper functions for console output.
No logic here – only formatting.
"""

from config import TANK1_AREA, TANK2_AREA, VALVE1_RES, VALVE2_RES


_LINE = "=" * 68


def banner():
    print(f"\n{_LINE}")
    print("||  ELC 3252  Control Engineering  |  Spring 2026              ||")
    print("||  Two-Tank Liquid-Level Control System Project                ||")
    print("||  Cairo University  –  Computer Engineering Department        ||")
    print(f"{_LINE}\n")
    print(f"  Parameters:  A1={TANK1_AREA} m²   A2={TANK2_AREA} m²"
          f"   R1={VALVE1_RES} s/m²   R2={VALVE2_RES} s/m²\n")


def section(q_num: str, heading: str):
    print(f"\n{_LINE}")
    print(f"||  Q{q_num:<4}|  {heading:<58}||")
    print(f"{_LINE}\n")


def verdict(headline: str, detail: str = ""):
    border = "-" * (max(len(headline), len(detail)) + 4)
    print(f"  +{border}+")
    print(f"  |  {headline:<{len(border)-4}}  |")
    if detail:
        for line in detail.split("\n"):
            print(f"  |  {line:<{len(border)-4}}  |")
    print(f"  +{border}+\n")


def print_transfer_function(name: str, num_coeffs, den_coeffs):
    def _poly(coeffs):
        terms = []
        n = len(coeffs)
        for i, c in enumerate(coeffs):
            power = n - 1 - i
            if abs(c) < 1e-12:
                continue
            if power == 0:
                terms.append(f"{c:.4g}")
            elif power == 1:
                terms.append(f"{c:.4g} s" if abs(c - 1) > 1e-9 else "s")
            else:
                terms.append(f"{c:.4g} s^{power}" if abs(c - 1) > 1e-9 else f"s^{power}")
        return "  +  ".join(terms)

    num_str = _poly(num_coeffs)
    den_str = _poly(den_coeffs)
    bar_len = max(len(num_str), len(den_str)) + 2
    bar = "-" * bar_len
    pad_n = (bar_len - len(num_str)) // 2
    pad_d = (bar_len - len(den_str)) // 2

    print(f"               {' '*pad_n}{num_str}")
    print(f"  {name:18s} {bar}")
    print(f"               {' '*pad_d}{den_str}\n")


def print_stability(poles, wn, zeta):
    print("  Poles of H2(s)/Qin(s):")
    for i, p in enumerate(poles):
        loc = "Left-Half Plane ✓" if p.real < 0 else "Right-Half Plane ✗"
        print(f"    p{i+1} = {p:+.5f}  s⁻¹    [{loc}]")
    print(f"\n  Natural frequency  ωn   = {wn:.5f}  rad/s")
    print(f"  Damping ratio      ζ    = {zeta:.4f}   "
          f"({'overdamped' if zeta > 1 else 'underdamped'})\n")


def print_openloop_table(sim_vals: dict, theory_vals: dict):
    header = f"  {'Signal':<10} {'Simulated':>14} {'Theoretical':>16} {'Match':>8}"
    sep    = "  " + "-"*50
    print(sep)
    print(header)
    print(sep)
    for key in ("h1", "h2", "q1", "qout"):
        sv = sim_vals[key]
        tv = theory_vals[key]
        ok = "✓ OK" if abs(sv - tv) < 0.01 * abs(tv) else "?"
        print(f"  {key:<10} {sv:>14.4f}   {tv:>14.4f}   {ok:>6}")
    print(sep + "\n")


def print_transient_table(metrics: dict, label: str = ""):
    if label:
        print(f"  {label}")
    rows = [
        ("Rise Time",       f"{metrics['rise_time']:.4f} s"),
        ("Peak Time",       f"{metrics['peak_time']:.4f} s"),
        ("Max Peak",        f"{metrics['peak_value']:.4f} m"),
        ("Overshoot",       f"{metrics['overshoot_pct']:.4f} %"),
        ("Settling Time",   f"{metrics['settling_time']:.4f} s"),
        ("Steady-State Err",f"{metrics['ess']:.4e} m"),
    ]
    w = 22
    sep = "  +" + "-"*w + "+" + "-"*20 + "+"
    print(sep)
    for name, val in rows:
        print(f"  | {name:<{w-1}}| {val:<18} |")
    print(sep + "\n")


def print_pid_table(trial_results: list):
    hdr = (f"  {'Trial':<10} {'Kp':>4} {'Ki':>6} {'Kd':>5} "
           f"{'Routh':>7} {'Peak (m)':>10}  Decision")
    sep = "  " + "-" * 65
    print(sep)
    print(hdr)
    print(sep)
    for tr in trial_results:
        routh = "YES" if tr["stable"] else "NO "
        print(f"  {tr['label']:<10} {tr['Kp']:>4} {tr['Ki']:>6} {tr['Kd']:>5} "
              f"  {routh:>5}   {tr['peak']:>10.4f}  {tr['decision']}")
    print(sep + "\n")
