

#  Physical Parameters 
TANK1_AREA   = 6      # m²    cross-sectional area of Tank 1
TANK2_AREA   = 5      # m²    cross-sectional area of Tank 2
VALVE1_RES   = 3      # s/m²  hydraulic resistance of Valve 1 (between tanks)
VALVE2_RES   = 4      # s/m²  hydraulic resistance of Valve 2 (outlet)

#Scenario Parameters 
OPEN_LOOP_FLOW      = 2.0   # m³/s  constant inflow for Q4 simulation
DESIRED_LEVEL_Q6    = 5.0   # m     reference h₂ for Q6
DESIRED_LEVEL_Q9_10 = 6.0   # m     reference h₂ for Q9 / Q10
TANK2_WALL_HEIGHT   = 6.0   # m     physical wall limit for overflow check

#  Simulation Time Windows 
SIM_OPENLOOP_END   = 800    # s
SIM_OPENLOOP_PTS   = 12_000

SIM_CLOSED_END     = 150    # s
SIM_CLOSED_PTS     = 15_000

SIM_PROP_END       = 120    # s
SIM_PROP_PTS       = 12_000

SIM_OVERFLOW_END   = 80     # s
SIM_OVERFLOW_PTS   = 10_000

SIM_PID_END        = 300    # s
SIM_PID_PTS        = 15_000

# ── Proportional Gains to Compare (Q8) 
PROP_GAINS = [1, 10, 100]

# ── PID Trial Configurations: (Kp, Ki, Kd) 
PID_TRIALS = [
    (1,  0.05,  2),
    (4,  0.10, 10),
    (8,  0.20, 25),
    (5,  0.12, 18),   # ← chosen "best"
]
PID_BEST_INDEX = 3   # 0-based index into PID_TRIALS

# ── Output ─────────────
FIGURES_DIR = "figures"
