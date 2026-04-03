import math

print("\n--- Task 8: Landing CLmax and Approach Speed Check ---\n")

# =========================================================
# KNOWN PARAMETERS FROM TASK 2 / TASK 4
# =========================================================

rho_sl = 1.225

# From Task 2
W0_N = 1880293.64
beta_landing = 0.85
W_landing_N = beta_landing * W0_N

# From Task 4
S = 313.38

# RFP requirement
Vapp_max_kts = 145.0
Vapp_max_ms = Vapp_max_kts * 0.51444

# =========================================================
# NEW ASSUMPTIONS
# =========================================================

sweep_quarter_rad = math.radians(30.0)

# High-lift system
clmax_airfoil = 1.5
delta_clmax_LE_L = 0.4
delta_clmax_TE_L = 1.5

# =========================================================
# CLmax LANDING
# =========================================================

CLmax_L = 0.9 * (
    clmax_airfoil
    + delta_clmax_LE_L
    + delta_clmax_TE_L
) * math.cos(sweep_quarter_rad)

# =========================================================
# APPROACH SPEED
# =========================================================

Vs_landing_ms = math.sqrt(
    2.0 * W_landing_N / (rho_sl * S * CLmax_L)
)

Vapp_ms = 1.3 * Vs_landing_ms
Vapp_kts = Vapp_ms / 0.51444

requirement_met = Vapp_ms <= Vapp_max_ms

# Required CLmax (for validation)
CLmax_required = (
    2.0 * W_landing_N
) / (
    rho_sl * S * (Vapp_max_ms / 1.3)**2
)

# =========================================================
# OUTPUT
# =========================================================

print("\n--- Task 8 Results ---\n")

print(f"CLmax_L              = {CLmax_L:.3f}")
print(f"CLmax_required       = {CLmax_required:.3f}")

print(f"\nVs                   = {Vs_landing_ms:.2f} m/s ({Vs_landing_ms/0.51444:.1f} kts)")
print(f"Vapp                 = {Vapp_ms:.2f} m/s ({Vapp_kts:.1f} kts)")
print(f"Requirement          = {Vapp_max_kts:.1f} kts")

print(f"\nRequirement met?     = {requirement_met}")