import math

print("\n--- Task 7: Takeoff CLmax, CD0 and Balanced Field Length Check ---\n")

# =========================================================
# KNOWN PARAMETERS FROM TASK 2 / TASK 6
# =========================================================

g = 9.80665
rho_sl = 1.225

# From Task 2 (final design)
W0_kg = 191774.0
W0_N = 1880293.64

WS_design = 6000.0
TW_required_design = 0.2863
TW_chosen_design = 0.3000
TW_installed = 0.3243

# From Task 6
CD0_clean = 0.02037

# RFP / runway requirement
s_bfl_ft = 9000.0
s_bfl_m = s_bfl_ft * 0.3048

# Hot-day density ratio
T_hot = 288.15 + 15.0
p_sl = 101325.0
R_air = 287.05
rho_hot = p_sl / (R_air * T_hot)
sigma = rho_hot / rho_sl

# =========================================================
# NEW ASSUMPTIONS FOR TASK 7
# =========================================================

A = 9.5
sweep_quarter_deg = 30.0
sweep_quarter_rad = math.radians(sweep_quarter_deg)

airfoil_name = "NASA SC(2)-0612"
tc_ratio = 0.12

# High-lift-device choice:
# LE slats + double-slotted Fowler flaps
clmax_airfoil = 1.5
delta_clmax_LE_TO = 0.4
delta_clmax_TE_TO = 0.8

# Flap drag factor
FF_flap = 1.2 # because of double-slotted Fowler flaps

# =========================================================
# TAKEOFF CLmax
# =========================================================

CLmax_TO = 0.9 * (
    clmax_airfoil
    + delta_clmax_LE_TO
    + delta_clmax_TE_TO
) * math.cos(sweep_quarter_rad)

# =========================================================
# TAKEOFF CD0
# =========================================================

delta_CD0_HDL_TO = (0.03 * FF_flap - 0.004) / (A ** 0.33)
CD0_takeoff = CD0_clean + delta_CD0_HDL_TO

# =========================================================
# BALANCED FIELD LENGTH CHECK
# =========================================================

TW_required_BFL = (37.5 / 143.5) * WS_design / (sigma * CLmax_TO * s_bfl_m)

bfl_met_design_point = TW_chosen_design >= TW_required_BFL
bfl_met_engine = TW_installed >= TW_required_BFL

s_bfl_achieved_design = (37.5 / 143.5) * WS_design / (sigma * CLmax_TO * TW_chosen_design)
s_bfl_achieved_engine = (37.5 / 143.5) * WS_design / (sigma * CLmax_TO * TW_installed)

# =========================================================
# OUTPUT
# =========================================================

print("\n--- Task 7 Results ---\n")

print(f"CLmax_TO              = {CLmax_TO:.3f}")
print(f"CD0_takeoff           = {CD0_takeoff:.5f}")

print(f"\nT/W required (BFL)    = {TW_required_BFL:.4f}")
print(f"T/W chosen            = {TW_chosen_design:.4f}")
print(f"T/W installed         = {TW_installed:.4f}")

print(f"\ns_BFL (chosen)        = {s_bfl_achieved_design:.1f} m")
print(f"s_BFL (engine)        = {s_bfl_achieved_engine:.1f} m")
print(f"Requirement           = {s_bfl_m:.1f} m")

print(f"\nBFL met (design)?     = {bfl_met_design_point}")
print(f"BFL met (engine)?     = {bfl_met_engine}")