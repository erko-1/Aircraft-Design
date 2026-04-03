### Task 4 ###

import math

print("\n--- Task 4: Wing Design ---\n")

# =========================================================
# KNOWN PARAMETERS FROM TASK 2
# =========================================================

# Final values selected / obtained in Task 2
W0_kg = 191774.0
W0_N = 1880293.64

WS_design = 6000.0          # N/m^2
TW_required_design = 0.2863 # required at chosen design point
TW_chosen_design = 0.30     # chosen design T/W with margin
TW_installed = 0.3243       # installed engine T/W from selected engine

T_required_total_N = TW_required_design * W0_N
T_chosen_total_N = TW_chosen_design * W0_N
T_installed_total_N = TW_installed * W0_N

mach_cruise = 0.8

# =========================================================
# NEW ASSUMPTIONS FOR TASK 4
# =========================================================

# Selected example airfoil:
# NASA SC(2)-0612 supercritical airfoil
AR_wing = 9.5
e = 0.85
taper_ratio = 0.25
sweep_quarter_deg = 30.0
tc_ratio = 0.12

# High-lift assumptions
clmax_airfoil = 1.5
delta_cl_LE = 0.4
delta_cl_TE_TO = 0.8
delta_cl_TE_L = 1.5

# =========================================================
# WING GEOMETRY
# =========================================================

sweep_rad = math.radians(sweep_quarter_deg)

S = W0_N / WS_design
b = math.sqrt(AR_wing * S)

c_root = 2.0 * S / (b * (1.0 + taper_ratio))
c_tip = taper_ratio * c_root

MAC = (2.0 / 3.0) * c_root * ((1.0 + taper_ratio + taper_ratio**2) / (1.0 + taper_ratio))
y_MAC = (b / 6.0) * ((1.0 + 2.0 * taper_ratio) / (1.0 + taper_ratio))

K = 1.0 / (math.pi * e * AR_wing)

# =========================================================
# HIGH-LIFT ESTIMATE
# =========================================================

CLmax_TO = 0.9 * (clmax_airfoil + delta_cl_LE + delta_cl_TE_TO) * math.cos(sweep_rad)
CLmax_L = 0.9 * (clmax_airfoil + delta_cl_LE + delta_cl_TE_L) * math.cos(sweep_rad)

# =========================================================
# COMPRESSIBILITY
# =========================================================

Mcrit_unswept = 1.0 - 0.065 * (100.0 * tc_ratio) ** 0.6
Mcrit = 1.0 - (math.cos(sweep_rad) ** 0.6) * (1.0 - Mcrit_unswept)

delta_M = (0.1 / 80.0) ** (1.0 / 3.0)
MDD = Mcrit + delta_M

# =========================================================
# OUTPUT
# =========================================================

print("=" * 60)
print("TASK 4 WING DESIGN RESULTS")
print("=" * 60)

print("\n--- Known Input from Task 2 ---")
print(f"MTOM W0                    = {W0_kg:.0f} kg")
print(f"W0                         = {W0_N:.2f} N")
print(f"W/S design                 = {WS_design:.1f} N/m^2")
print(f"Required T/W at design pt  = {TW_required_design:.4f}")
print(f"Chosen design T/W          = {TW_chosen_design:.4f}")
print(f"Installed engine T/W       = {TW_installed:.4f}")
print(f"Required total thrust      = {T_required_total_N/1000:.2f} kN")
print(f"Chosen total thrust        = {T_chosen_total_N/1000:.2f} kN")
print(f"Installed total thrust     = {T_installed_total_N/1000:.2f} kN")

print("\n--- Selected Airfoil ---")
print("Airfoil                    = NASA SC(2)-0612")
print("Airfoil type               = Supercritical")
print(f"Thickness ratio t/c        = {tc_ratio:.2f}")

print("\n--- Wing Geometry ---")
print(f"Wing area S                = {S:.2f} m^2")
print(f"Aspect ratio AR            = {AR_wing:.2f}")
print(f"Oswald efficiency e        = {e:.2f}")
print(f"Induced drag factor K      = {K:.5f}")
print(f"Wingspan b                 = {b:.2f} m")
print(f"Taper ratio lambda         = {taper_ratio:.2f}")
print(f"Quarter-chord sweep        = {sweep_quarter_deg:.1f} deg")
print(f"Root chord c_root          = {c_root:.2f} m")
print(f"Tip chord c_tip            = {c_tip:.2f} m")
print(f"Mean aerodynamic chord MAC = {MAC:.2f} m")
print(f"y-location of MAC          = {y_MAC:.2f} m")

print("\n--- High-Lift Estimate ---")
print("Leading-edge devices       = Slats")
print("Trailing-edge devices      = Double-slotted Fowler flaps")
print("Winglets                   = Yes")
print(f"Assumed clmax airfoil      = {clmax_airfoil:.2f}")
print(f"CLmax,TO                   = {CLmax_TO:.3f}")
print(f"CLmax,L                    = {CLmax_L:.3f}")

print("\n--- Compressibility ---")
print(f"Cruise Mach number         = {mach_cruise:.3f}")
print(f"Mcrit unswept              = {Mcrit_unswept:.3f}")
print(f"Mcrit wing                 = {Mcrit:.3f}")
print(f"MDD                        = {MDD:.3f}")

print("\n--- Check ---")
print(f"MDD > M_cruise ?           = {MDD > mach_cruise}")

print("=" * 60)