### Task 5 ###
# CL_alpha at cruise and cruise angle of attack

import math

print("\n--- Task 5: CL_alpha at Cruise and Cruise AoA ---\n")

# =========================================================
# KNOWN PARAMETERS
# =========================================================

g = 9.80665

# From Task 2
W0_kg = 191774.0
W0_N = 1880293.64

beta_weight_i = 0.9562  # weight fraction at start of cruise
wf5 = 0.7930

mach_cruise = 0.8
rho_cruise = 0.4416
a_cruise = 295.0

# From Task 4
S = 313.38           # m^2 
b = 54.56            # m
c_root = 9.19         # m
c_tip = 2.30         # m
A = 9.5
taper_ratio = 0.25
sweep_quarter_deg = 30.0

# Geometry / aircraft constants
fuselage_width = 6.5   # given

# =========================================================
# DERIVED CRUISE VALUES
# =========================================================

beta_weight_f = beta_weight_i * wf5 # weight fraction at end of cruise
beta_weight_avg = 0.5 * (beta_weight_i + beta_weight_f) # average weight fraction during cruise

V_cruise = mach_cruise * a_cruise
q_cruise = 0.5 * rho_cruise * V_cruise**2

# =========================================================
# SWEEP AT MAX THICKNESS
# =========================================================

x_tmax = 0.37
m_ref = 0.25

tan_lambda_tmax = math.tan(math.radians(sweep_quarter_deg)) - (
    4.0 / A
) * (
    (x_tmax - m_ref) * (1.0 - taper_ratio) / (1.0 + taper_ratio)
)

sweep_tmax_rad = math.atan(tan_lambda_tmax)
sweep_tmax_deg = math.degrees(sweep_tmax_rad)

# =========================================================
# EXPOSED WING AREA
# =========================================================

c_fuselage_side = c_root * (
    1.0 - (1.0 - taper_ratio) * fuselage_width / b
)

S_hidden = fuselage_width * (c_root + c_fuselage_side) / 2.0
S_exp = S - S_hidden

# =========================================================
# CL_ALPHA (MAIN TASK)
# =========================================================

beta_pg = math.sqrt(1.0 - mach_cruise**2)

# C_l_alpha for the airfoil section taken from airfoil tools .com
eta = ((0.5/5)*(180/math.pi))/(2*math.pi)

F = 1.07 * (1.0 + fuselage_width / b) ** 2
F = min(F, 1.15)

AR = A * (1+1.9*(1/b))
AR = min(AR, 1.2*A)

CL_alpha = (
    (2.0 * math.pi * AR)
    /
    (
        2.0
        + math.sqrt(
            4.0
            + (AR**2 * beta_pg**2 / eta**2)
            * (1.0 + (math.tan(sweep_tmax_rad) ** 2) / (beta_pg**2))
        )
    )
) * (S_exp / S) * F

CL_alpha_per_deg = CL_alpha / 57.2958

# =========================================================
# CL AT CRUISE
# =========================================================

W_cruise_avg = beta_weight_avg * W0_N
CL_cruise = W_cruise_avg / (q_cruise * S)

# =========================================================
# CRUISE AoA
# =========================================================

alpha_L0_deg = -2.0   # explicit assumption

alpha_cruise_deg = alpha_L0_deg + (CL_cruise / CL_alpha) * 57.2958
alpha_cruise_rad = math.radians(alpha_cruise_deg)

# =========================================================
# OUTPUT
# =========================================================

print("=" * 70)
print("TASK 5 RESULTS")
print("=" * 70)

print("\n--- Inputs (from previous tasks) ---")
print(f"S                = {S:.2f} m^2")
print(f"b                = {b:.2f} m")
print(f"A                = {A:.2f}")
print(f"sweep_1/4        = {sweep_quarter_deg:.2f} deg")

print("\n--- Exposed Wing ---")
print(f"S_exp        = {S_exp:.4f}")
print(f"S_exp / S        = {S_exp / S:.4f}")

print("\n--- Lift Curve Slope ---")
print(f"CL_alpha         = {CL_alpha:.4f} 1/rad")
print(f"CL_alpha         = {CL_alpha_per_deg:.4f} 1/deg")

print("\n--- Cruise ---")
print(f"CL_cruise        = {CL_cruise:.4f}")
print(f"alpha_cruise     = {alpha_cruise_deg:.3f} deg")

print("\n--- Sweep Angles ---")
print(f"Lambda_tmax       = {sweep_tmax_deg:.2f} deg")

print("=" * 70)