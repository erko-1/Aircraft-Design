### Task 2 ###

print("\n--- Task 2: Mission Analysis ---\n")

import math
import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import fsolve

# =========================================================
# MISSION ANALYSIS
# =========================================================

# --- CONSTANTS & GIVEN PARAMETERS ---
num_passengers = 400
num_crew = 10

weight_per_person = 90.7   # kg  (~200 lb)
baggage_per_pax  = 13.6    # kg  (~30 lb)

range_m = 3500 * 1852      # 3500 nmi -> m
mach_cruise = 0.8
alt_cruise_m = 10973       # 36,000 ft -> m

# Atmosphere at 36,000 ft
a_36k  = 296.5             # m/s
a_sl   = 340.3             # m/s
rho_36k = 0.364            # kg/m^3  (consistent value for ~36,000 ft)

v_cruise = mach_cruise * a_36k   # m/s

L_D_max = 18    # chosen  from data of airbus a330 
L_D_cruise = 0.866 * L_D_max
L_D_loiter = L_D_max
TSFC_cruise = 0.53 / 3600        # 1/s chosen from data of Trent 7000 at cruise conditions

# --- 1) Fixed mass ---
w_crew    = num_crew * weight_per_person
w_pax     = num_passengers * weight_per_person
w_baggage = num_passengers * baggage_per_pax
w_fixed   = (w_crew + w_pax + w_baggage) * 1.05   # kg

print(f"Fixed Mass (Payload + Crew + Safety): {w_fixed:.0f} kg")

# --- 2) Mission fuel fractions wfi for transport jets---
wf1 = 0.990  # warmup
wf2 = 0.990 # taxi
wf3 = 0.995 # takeoff
wf4 = 1.0065 - 0.0325 * mach_cruise # climb to cruise altitude (CS-25 OEI balked landing)

# Main cruise
wf5 = math.exp(-(range_m * TSFC_cruise) / (v_cruise * L_D_cruise))

# Descent / landing segment at end of design mission
wf6 = 0.990

# Alternate range: 200 nmi
range_alt = 200 * 1852
wf7 = math.exp(-(range_alt * TSFC_cruise) / (v_cruise * L_D_cruise))

# Loiter: 30 min
TSFC_loiter = 0.65 * TSFC_cruise
endurance = 30 * 60  # s
wf8 = math.exp(-(endurance * TSFC_loiter) / L_D_loiter)

# Final landing
wf9 = 0.992

# Main mission / non-reserve block fuel
block_product = wf1 * wf2 * wf3 * wf4 * wf5 * wf6
block_fuel_fraction = 1 - block_product

# Reserve mission fuel (alternate + loiter + landing), referenced to W0
reserve_product = wf7 * wf8 * wf9
reserve_fuel_fraction = block_product * (1 - reserve_product)

# Contingency fuel: 5% of non-reserve block fuel
w_fuel_contingency_fraction = 0.05 * block_fuel_fraction

# Trapped fuel: 1% of non-reserve block fuel
w_fuel_trapped_fraction = 0.01 * block_fuel_fraction

total_fuel_fraction = (
    block_fuel_fraction
    + reserve_fuel_fraction
    + w_fuel_contingency_fraction
    + w_fuel_trapped_fraction
)

print(f"Block Fuel Fraction:       {block_fuel_fraction:.4f}")
print(f"Reserve Fuel Fraction:     {reserve_fuel_fraction:.4f}")
print(f"Contingency Fuel Fraction: {w_fuel_contingency_fraction:.4f}")
print(f"Trapped Fuel Fraction:     {w_fuel_trapped_fraction:.4f}")
print(f"Total Fuel Fraction:       {total_fuel_fraction:.4f}")
print(f"1 - Fuel Fraction:         {1 - total_fuel_fraction:.4f}")

# --- 3) Empty-weight iteration using Nicolai ---
# Nicolai relation is applied in imperial units
kg_to_lb = 2.20462
lb_to_kg = 1 / kg_to_lb

w_fixed_lb = w_fixed * kg_to_lb
W0_lb = 90000 * kg_to_lb   # initial guess in lb

tolerance = 1.0
error = 1e9

while error > tolerance:
    W_empty_lb = 0.911 * (W0_lb ** 0.947)   # Nicolai transport jet relation
    we_w0_ratio = W_empty_lb / W0_lb

    W0_new_lb = w_fixed_lb / ((1 - total_fuel_fraction) - we_w0_ratio)

    error = abs(W0_new_lb - W0_lb)
    W0_lb = W0_new_lb

# Convert back to kg
W0 = W0_lb * lb_to_kg
W_empty = W_empty_lb * lb_to_kg
W_fuel_total = total_fuel_fraction * W0

print(f"Converged MTOM: {W0:.0f} kg")
print(f"Empty Mass:     {W_empty:.0f} kg")
print(f"Fuel Mass:      {W_fuel_total:.0f} kg")

# =========================================================
# CONSTRAINT ANALYSIS
# =========================================================

print("\n--- Task 2: Constraint Analysis ---\n")

# --- 1. Constants and Requirements from RFP ---
g = 9.80665
W0_N = W0 * g

rho_sl = 1.225

s_tofl_ft = 9000
s_tofl_m  = s_tofl_ft * 0.3048

s_lfl_ft = 9000
s_lfl_m  = s_lfl_ft * 0.3048

v_approach_max_kts = 145
v_approach_max_ms  = v_approach_max_kts * 0.51444

# --- 2. Aerodynamic & engine assumptions ---
AR = 9.5
e = 0.85
K = 1 / (np.pi * e * AR)

# From (L/D)_max = 1 / (2 * sqrt(CD0 * K))
CD0 = 1 / (4 * (L_D_max ** 2) * K)

CL_max_to = 2.1       # With takeoff flaps
CL_max_l = 2.7        # With landing flaps (full)

beta_to = 1.0         # Weight fraction at takeoff
beta_cruise = 0.9562    # Weight fraction at start of cruise
beta_landing = 0.85   # Weight fraction at landing 

# Thrust lapse at 36,000 ft, M = 0.8
alpha_cruise = (1.0 - 0.46 * mach_cruise) * (rho_36k / rho_sl) ** 0.7

# --- 3. Constraint equations ---
WS_range = np.linspace(1000, 20000, 100)   # N/m^2

# A) Cruise constraint
v_cruise_ms = mach_cruise * 295.0
q_cruise = 0.5 * rho_36k * v_cruise_ms**2

TW_cruise = (beta_cruise / alpha_cruise) * (
    q_cruise * CD0 / (beta_cruise * WS_range) +
    K * beta_cruise * WS_range / q_cruise
)

# B) Takeoff field length constraint
f_obs   = 1.13   # 35 ft obstacle
f_MS_TO = 1.15   #CS-25 margin
f_V_TO  = 1.44   #Vcl = 1.2 Vs
mu_TO   = 0.025   # dry pavement
alpha_T_TO = 1.0

TW_takeoff = (
    (f_obs * f_MS_TO) * f_V_TO * beta_to**2
    / (alpha_T_TO * rho_sl * g * CL_max_to * s_tofl_m)
) * WS_range + 0.7 * CD0 / (beta_to * CL_max_to) + mu_TO

# C) Landing field length constraint (vertical line)
f_ms_l = 0.66  # CS 25 margin
f_v_l = 1.3    # V_approach = 1.3 * V_stall
mu_l = 0.4     # Braking coefficient
gamma = 3      # degrees
h_obs = 15.24  # 50 ft

WS_landing = f_ms_l * (
    (s_lfl_m - (h_obs / (f_ms_l * np.tan(np.radians(gamma)))))
    * rho_sl * g * mu_l * CL_max_l
) / ((f_v_l**2) * beta_landing)

# D) density ratio for BFL
T_hot = 288.15 + 15.0
p_sl = 101325
R_sl = 287.05
rho_hot = p_sl / (R_sl * T_hot)
sigma = rho_hot / rho_sl

# Balanced field length constraint
TW_bfl = (37.5 / 143.5) * WS_range / (sigma * CL_max_to * s_tofl_m)

# E) Climb constraint (OEI balked landing / simplified)
beta_climb = 1.0065 - 0.0325*0.8
alpha_climb = 1.0
gamma_climb = 0.021 #CS-25 OEI

TW0_climb = (beta_climb / alpha_climb) * (
    (1 / beta_climb) * (1.1**2 / CL_max_to) * (CD0 + K * CL_max_to**2 / 1.1**4)
    + gamma_climb
)

# Intersection of cruise and BFL
def intersection(WS):
    TWc = (beta_cruise / alpha_cruise) * (
        q_cruise * CD0 / (beta_cruise * WS) +
        K * beta_cruise * WS / q_cruise
    )
    TWb = (37.5 / 143.5) * WS / (sigma * CL_max_to * s_tofl_m)
    return TWc - TWb

WS_intersect = fsolve(intersection, 5000)[0]
TW_intersect = (beta_cruise / alpha_cruise) * (
    q_cruise * CD0 / (beta_cruise * WS_intersect) +
    K * beta_cruise * WS_intersect / q_cruise
)

print(f"Intersection of Cruise and BFL at W/S = {WS_intersect:.2f} N/m^2")

# =========================================================
# DESIGN POINT SELECTION
# =========================================================

print("\n--- Design Point Selection ---\n")

# Choose design point here
WS_chosen = 6000.0
TW_design = 0.30

# Required T/W at chosen W/S
TW_cruise_req  = np.interp(WS_chosen, WS_range, TW_cruise)
TW_takeoff_req = np.interp(WS_chosen, WS_range, TW_takeoff)
TW_bfl_req     = np.interp(WS_chosen, WS_range, TW_bfl)
TW_climb_req   = TW0_climb

TW_required = max(TW_cruise_req, TW_takeoff_req, TW_bfl_req, TW_climb_req)

# Determine governing constraint
constraint_dict = {
    "Cruise": TW_cruise_req,
    "Takeoff TOFL": TW_takeoff_req,
    "Balanced Field Length": TW_bfl_req,
    "Climb (OEI)": TW_climb_req
}
governing_constraint = max(constraint_dict, key=constraint_dict.get)

# Print chosen design point and required values
print(f"Chosen design point:")
print(f"W/S = {WS_chosen:.2f} N/m^2")
print(f"T/W = {TW_required:.4f}")
print(f"Governing constraint: {governing_constraint}")

print("\nConstraint values at chosen W/S:")
print(f"Cruise:               {TW_cruise_req:.4f}")
print(f"Takeoff TOFL:         {TW_takeoff_req:.4f}")
print(f"Balanced Field Length:{TW_bfl_req:.4f}")
print(f"Climb (OEI):          {TW_climb_req:.4f}")

# =========================================================
# ENGINE FIT CHECK
# =========================================================

print("\n--- Engine Fit Check ---\n")

# Installed thrust (SEA LEVEL!)
Thrust_sl_per_engine_lbf = 68555   # Trent 7000-68
Thrust_sl_per_engine_N = Thrust_sl_per_engine_lbf * 4.44822
num_engines = 2

Thrust_sl_total_N = Thrust_sl_per_engine_N * num_engines

# Installed thrust-to-weight ratio
TW_installed = Thrust_sl_total_N / W0_N

print(f"Installed T/W (T0/W0): {TW_installed:.4f}")

if TW_installed >= TW_required:
    print("Engine is FEASIBLE")
else:
    print("Engine is NOT FEASIBLE")

# =========================================================
# FINAL DESIGN VALUES FOR NEXT TASKS
# =========================================================

print("\n--- Final Design Values for Next Tasks ---\n")
print(f"Use these values in the following tasks:")
print(f"W/S_design = {WS_chosen:.2f} N/m^2")
print(f"Required T/W at W/S = {WS_chosen:.1f}: {TW_required:.4f}")
print(f"Chosen design T/W:                 {TW_design:.4f}")

# Optional: derive wing area and required total thrust from chosen design point
S_design = W0_N / WS_chosen
T_required_total = TW_required * W0_N

print(f"Wing area from chosen W/S:        S = {S_design:.2f} m^2")
print(f"Required total thrust at T/W:     T0 = {T_required_total:.2f} N")
print(f"Installed total sea-level thrust: T0 = {Thrust_sl_total_N:.2f} N")

# --- 4. Plot constraint diagram ---
plt.figure(figsize=(10, 7))

plt.plot(WS_range, TW_cruise, label='Cruise', linewidth=2)
plt.plot(WS_range, TW_takeoff, label='Takeoff TOFL', linewidth=2)
plt.plot(WS_range, TW_bfl, label='Balanced Field Length', linewidth=2)
plt.plot(WS_range, TW0_climb * np.ones_like(WS_range), label='Climb (OEI)', linewidth=2)
plt.axvline(x=WS_landing, linestyle='--', linewidth=2, label='Landing')
plt.plot(WS_intersect, TW_intersect, 'kx', label='Cruise-BFL Intersection')

# Chosen design point
plt.plot(WS_chosen, TW_design, 'ro', markersize=8, label='Chosen Design Point')

# Installed engine line
plt.axhline(y=TW_installed, linestyle='--', linewidth=2, label='Installed Engine T/W')

plt.xlabel(r'Wing Loading $W/S$ [N/m²]', fontsize=12)
plt.ylabel(r'Thrust-to-Weight $T/W$', fontsize=12)
plt.title('Aircraft Constraint Diagram', fontsize=14)

plt.grid(True)
plt.legend()
plt.xlim(500, 15000)
plt.ylim(0, 1.0)
plt.show()


# =========================================================
# TASK 3 - ENGINE PERFORMANCE ESTIMATION
# =========================================================

print("\n--- Task 3: Engine Performance Estimation ---\n")

# --- TSFC ---
TSFC_takeoff = TSFC_cruise * a_sl / a_36k

print(f"TSFC (cruise):  {TSFC_cruise:.6f} 1/s")
print(f"TSFC (takeoff): {TSFC_takeoff:.6f} 1/s")

# --- Engine thrust (per engine) ---
Thrust_sl_per_engine_lbf = 68555   # Trent 7000-68
Thrust_sl_per_engine_N = Thrust_sl_per_engine_lbf * 4.44822

print(f"\nPer engine:")
print(f"Sea-level thrust: {Thrust_sl_per_engine_lbf:.0f} lbf ({Thrust_sl_per_engine_N:.0f} N)")

# --- Thrust at cruise (per engine) ---
T_cruise_per_engine = Thrust_sl_per_engine_N * alpha_cruise

print(f"Cruise thrust:   {T_cruise_per_engine:.0f} N")

# --- Total aircraft (2 engines) ---
num_engines = 2

Thrust_sl_total_N = Thrust_sl_per_engine_N * num_engines
T_cruise_total = T_cruise_per_engine * num_engines

print(f"\nTotal aircraft ({num_engines} engines):")
print(f"Sea-level thrust: {Thrust_sl_total_N:.0f} N")
print(f"Cruise thrust:    {T_cruise_total:.0f} N")
