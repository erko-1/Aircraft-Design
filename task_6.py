import math

print("\n--- Task 6: Cruise Drag and L/D Check ---\n")

# =========================================================
# KNOWN PARAMETERS FROM TASK 4 / 5
# =========================================================

mach_cruise = 0.8
rho_cruise = 0.4416
a_cruise = 295.0

# From Task 4
S = 313.38
MAC = 6.43
A = 9.5
e = 0.85
tc_ratio = 0.12

# From Task 5
S_exp = 256.3137
lambda_tmax_rad = math.radians(28.68)
CL_cruise = 0.4182     # from Task 5, at cruise conditions / low because of smaller S, due to higher W/S design point.

# Target from Task 2
LD_target = 18.0

# =========================================================
# DERIVED VALUES
# =========================================================

V_cruise = mach_cruise * a_cruise
q_cruise = 0.5 * rho_cruise * V_cruise**2

K = 1.0 / (math.pi * e * A)

# =========================================================
# DRAG BUILD-UP
# =========================================================

# Sutherland viscosity
T_cruise = 216.65
mu_ref = 1.716e-5
T_ref = 273.15
S_suth = 110.4

mu_cruise = mu_ref * (T_cruise / T_ref)**1.5 * (T_ref + S_suth) / (T_cruise + S_suth)

# Reynolds
Re_actual = rho_cruise * V_cruise * MAC / mu_cruise

# Roughness
k_surface = 0.634e-5

Re_cutoff = 38.21 * (MAC / k_surface)**1.053
Re_turb = min(Re_actual, Re_cutoff)

# Skin friction
Cf_lam = 1.328 / math.sqrt(Re_actual)
Cf_turb = 0.455 / ((math.log10(Re_turb))**2.58 * (1 + 0.144 * mach_cruise**2)**0.65)

laminar_fraction = 0.10
Cf_weighted = laminar_fraction * Cf_lam + (1 - laminar_fraction) * Cf_turb

# Form factor
x_tmax = 0.37

FF_wing = (
    1.0
    + (0.6 / x_tmax) * tc_ratio
    + 100.0 * tc_ratio**4
) * (
    1.34 * mach_cruise**0.18 * (math.cos(lambda_tmax_rad))**0.28
)

Q_wing = 1.05

# Wetted area
S_wet = (1.977 + 0.52 * tc_ratio) * S_exp

CD0_wing = Cf_weighted * FF_wing * Q_wing * (S_wet / S)

delta_CD0_nonwing = 0.015 # Estimate for non-wing contributions (fuselage, tail, nacelles, pylons, etc.) given from task!!
CD0_total = CD0_wing + delta_CD0_nonwing

# =========================================================
# FINAL DRAG & L/D
# =========================================================

CD_cruise = CD0_total + K * CL_cruise**2
LD_cruise = CL_cruise / CD_cruise

LD_error_pct = 100 * (LD_cruise - LD_target) / LD_target

# =========================================================
# OUTPUT
# =========================================================

print("=" * 70)
print("TASK 6 RESULTS")
print("=" * 70)

print("\n--- Inputs from previous tasks ---")
print(f"S                = {S:.2f} m^2")
print(f"CL_cruise        = {CL_cruise:.4f}")
print(f"S_exp/S          = {S_exp/S:.4f}")

print("\n--- Drag Build-Up ---")
print(f"CD0_wing         = {CD0_wing:.5f}")
print(f"CD0_total        = {CD0_total:.5f}")

print("\n--- Performance ---")
print(f"CD_cruise        = {CD_cruise:.5f}")
print(f"L/D_cruise       = {LD_cruise:.2f}")

print("\n--- Comparison ---")
print(f"L/D target       = {LD_target:.2f}")
print(f"Deviation        = {LD_error_pct:.2f} %")

print("=" * 70)