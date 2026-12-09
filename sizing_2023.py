"""
Sizing calculations for a low-altitude long-endurance (LALE) solar-powered UAV.

Repeats the conceptual and preliminary sizing from my B.Sc. thesis,
"Design and Fabrication of a Low Altitude Long Endurance Solar-Powered UAV"
(University of Ibadan, 2023). Equation numbers refer to the thesis.

NOTE: This repeats the original 2023 method, including the issues found in the
later review (revised-methodology.pdf). Comments marked "REVIEW" explain each
one. The results are kept as they were so the thesis numbers can be checked;
they are not corrected estimates.

Method: wing area from the solar cell layout -> weight from wing cube loading
-> aerodynamics -> tail sizing -> power budget -> solar and battery endurance.

Run with:  python sizing_2023.py   (standard Python only)
"""
import math

G = 9.81            # gravity (m/s^2)
RHO_CRUISE = 1.1675 # air density at 500 m (kg/m^3)
RHO_SL = 1.225      # air density at sea level (kg/m^3)
MU = 1.774e-5       # dynamic viscosity of air (Pa.s)


def heading(title):
    print(f"\n{title}\n{'-' * len(title)}")


def show(label, value, unit="", fmt=".3f"):
    print(f"  {label:<38}{value:{fmt}} {unit}")


# ---------------------------------------------------------------------------
# Mission requirements and design constraints (Section 3.1)
# Aim: find how much flight time 20 solar cells can give in the worst month
# of the year (August), and compare it with flying on batteries alone.
# REVIEW: the flight time was worked out for one design only. It was not
# searched for the best design, no battery reserve was kept, and the
# battery-only comparison was not made at the same weight.
# ---------------------------------------------------------------------------
N_CELLS = 20            # SunPower C60 cells (budget limit)
CELL_SIDE = 0.125       # m
CELL_AREA = 0.0153      # m^2, effective cell area (C60 cells have cut corners)
V_CRUISE = 8.5          # m/s (lower end of the 8.5-12 m/s range)
V_STALL_TARGET = 6.0    # m/s, for hand launch
WCL = 4.0               # wing cube loading, glider class (Table 3.2)

# ---------------------------------------------------------------------------
# 1. Wing geometry (Section 3.2.2.1)
# The span is one row of 20 cells plus 0.2 m of space. The chord is one
# 125 mm row of cells plus 25 mm of space at the front and a 50 mm aileron.
# REVIEW: the thesis area formula multiplied the cell area by 1.7 where it
# should have divided by 0.7, and the chord calculation was not written down.
# The 70% coverage target could not be met with one row of cells.
# ---------------------------------------------------------------------------
heading("1. Wing geometry")
S_raw = 1.7 * N_CELLS * CELL_SIDE**2
S = 0.54                                  # rounded up in the thesis
b = N_CELLS * CELL_SIDE + 0.2             # cells side by side + 0.2 m of space
chord = 0.125 + 0.025 + 0.050             # cell row + front space + aileron
AR = b**2 / S                             # Eq. 3.1
show("Wing area (thesis formula)", S_raw, "m^2")
show("Wing area (used)", S, "m^2")
show("Wingspan", b, "m", ".2f")
show("Chord", chord, "m", ".2f")
show("Aspect ratio", AR, "", ".1f")

# ---------------------------------------------------------------------------
# 2. Take-off weight from wing cube loading (Section 3.2.2.2, Eq. 3.2)
#    WCL = W / S^1.5. Reynolds' reference values are in oz/ft^3, but
#    1 oz/ft^3 is about 1.001 kg/m^3, so they carry over to SI almost exactly.
# ---------------------------------------------------------------------------
heading("2. Take-off weight from wing cube loading")
for name, mass, area in [("Sky-Sailor", 2.444, 0.776),
                         ("AtlantikSolar", 6.93, 1.737),
                         ("SoLong", 10.8, 1.5)]:
    show(f"WCL of {name}", mass / area**1.5, "", ".2f")
m_est = WCL * S**1.5
m = 1.6                                   # rounded up for margin
show("Estimated take-off mass", m_est, "kg")
show("Take-off mass used", m, "kg", ".1f")
W = m * G

# ---------------------------------------------------------------------------
# 3. Aerodynamics (Section 3.2.3.1)
# ---------------------------------------------------------------------------
heading("3. Aerodynamics")
Re_cruise = RHO_CRUISE * V_CRUISE * chord / MU          # Eq. 3.12
CL_cruise = W / (0.5 * RHO_CRUISE * V_CRUISE**2 * S)    # Eq. 3.13
CL_wing = CL_cruise / 0.95                              # other parts add lift
CL_max_wing_req = W / (0.5 * RHO_SL * V_STALL_TARGET**2 * S)
CL_max_airfoil_req = CL_max_wing_req / 0.9              # Raymer
CL_max_SD7043 = 1.368                                   # XFLR5, Re ~ 82,000
V_stall = math.sqrt(2 * W / (RHO_SL * S * 0.9 * CL_max_SD7043))
show("Reynolds number at cruise", Re_cruise, "", ",.0f")
show("Cruise lift coefficient", CL_cruise)
show("Required wing lift coefficient", CL_wing)
show("Required airfoil CL_max", CL_max_airfoil_req)
show("Stall speed with SD7043", V_stall, "m/s", ".2f")

# ---------------------------------------------------------------------------
# 4. Tail and fuselage sizing (Section 3.2.3.2)
# REVIEW: the thesis used two different horizontal tail volume coefficients
# (0.6 for the tail arm, 0.65 for the tail area). Both are kept here so the
# thesis values come out the same.
# ---------------------------------------------------------------------------
heading("4. Tail and fuselage")
D_equiv = math.sqrt(4 * 0.13 * 0.12 / math.pi)                    # Eq. 3.16
L_opt = 1.18 * math.sqrt(4 * chord * S * 0.6 / (math.pi * 0.14))  # Eq. 3.15
L_fus = L_opt / 0.65                                              # Eq. 3.14
AR_ht = 2 / 3 * AR                                                # Eq. 3.17
S_ht = 0.65 * chord * S / L_opt                                   # Eq. 3.18
b_ht = math.sqrt(AR_ht * S_ht)
taper = 0.4
Cr_ht = 2 * S_ht / ((1 + taper) * b_ht)                           # Eq. 3.20
Ct_ht = taper * Cr_ht                                             # Eq. 3.19
show("Equivalent fuselage diameter", D_equiv, "m")
show("Optimum tail moment arm", L_opt, "m", ".2f")
show("Fuselage length", L_fus, "m", ".2f")
show("Fineness ratio", L_fus / 0.14, "", ".1f")
show("Horizontal tail aspect ratio", AR_ht, "", ".1f")
show("Horizontal tail area", S_ht, "m^2")
show("Horizontal tail span", b_ht, "m", ".2f")
show("Horizontal tail root chord", Cr_ht, "m")
show("Horizontal tail tip chord", Ct_ht, "m")   # thesis misprints 0.533 m

# REVIEW: balance was not carried through to the full aircraft. The whole
# aircraft was checked in XFLR5 for the planned weights, and it was sound:
# neutral point 0.74c, centre of gravity 0.43c, static margin about 31%, steady
# flight at about 0.8 deg and 8.9 m/s with a 1 deg difference between wing and
# tail angles. But this was not written up in the thesis, and the aircraft that
# flew was different from the model. The flight test was a preliminary check:
# the solar parts were off, the Matek flight controller was bypassed (servos and
# battery connected straight to the SIYI receiver, so there was no autopilot and
# no flight log), the tail boom could not be attached firmly, and up to about
# 130 g of nose weight was added after balancing by hand at an unmeasured point.
# If that point followed the 25-33% chord rule of thumb, the centre of gravity
# ended up too far forward (static margin about 41-49%) and the plane wanted to
# fly at roughly 10-11 m/s, faster than a 6-8 m/s hand launch. This is the most
# likely cause of the nosedive; with no measured centre of gravity and no flight
# log, it is not confirmed.

# ---------------------------------------------------------------------------
# 5. Mass check (Sections 3.2.4 and 3.2.5)
# REVIEW: Noth's airframe model predicted 0.51 kg, but the built airframe
# weighed 0.871 kg. The cells were also counted twice (in the 640 g parts list
# and again in the encapsulation term, which should only cover encapsulation).
# ---------------------------------------------------------------------------
heading("5. Mass check")
m_avionics = 0.1291                                    # Table 3.14
m_power_prop = 0.640                                   # Table 3.15
m_airframe_noth = (0.44 / G) * AR**-0.25 * b**3.10     # Eq. 3.23
m_encaps = (0.46 + 0.26) * N_CELLS * CELL_AREA         # Eq. 3.24
m_predicted = m_avionics + m_power_prop + m_airframe_noth + m_encaps
m_budget = 0.87114 + m_avionics + m_power_prop         # measured airframe + listed parts
show("Airframe mass (Noth model)", m_airframe_noth, "kg")
show("Airframe mass (measured)", 0.87114, "kg")
show("Predicted total mass", m_predicted, "kg")
show("Mass budget (measured airframe)", m_budget, "kg")
show("Difference from mass used", (m_budget - m) / m * 100, "%", ".1f")

# ---------------------------------------------------------------------------
# 6. Power budget (Section 3.2.4)
# REVIEW: C_D0 = 0.02 and e = 0.9 describe a cleaner aircraft than this one
# (0.03-0.04 and 0.8 are more realistic). The efficiencies are Noth's values
# for high-end parts, not off-the-shelf ones. The servos were assumed to draw
# 375 mA each all the time, which is 7.5 W of the 10.7 W electronics budget.
# ---------------------------------------------------------------------------
heading("6. Power budget")
CD0, e = 0.02, 0.9
CD = CD0 + CL_wing**2 / (math.pi * e * AR)                        # Eq. 3.26
P_level = (CD / CL_wing**1.5) * math.sqrt(2 * AR * G**3 / RHO_CRUISE) \
          * m**1.5 / b                                            # Eq. 3.25
eta_ctrl, eta_mot, eta_prop, eta_bec = 0.95, 0.85, 0.85, 0.90     # Table 3.16
# Electronics and payload at 5 V (Table 3.14): camera 280, FC 160, GPS 40,
# receiver 150, airspeed 5, four servos at 375 mA each
P_av_pld = 5.0 * (280 + 160 + 40 + 150 + 5 + 4 * 375) / 1000
P_total = P_level / (eta_ctrl * eta_mot * eta_prop) + P_av_pld / eta_bec  # Eq. 3.27
show("Drag coefficient", CD, "", ".4f")
show("Power for level flight", P_level, "W", ".2f")
show("Electronics and payload power", P_av_pld, "W", ".2f")
show("Total electrical power", P_total, "W", ".2f")

# ---------------------------------------------------------------------------
# 7. Solar income and endurance (Sections 3.2.2.4, 3.2.2.5, 3.2.4)
# The design point is the worst month: August sunlight for Ibadan,
# 10.7 MJ/m^2/day (2.972 kWh/m^2/day), from 20 years of IITA measurements
# (Olatona & Adegoke, 2015).
# REVIEW: this step does not hold. Dividing the day's solar energy by the load
# treats all of it as usable at any time, but most of it arrives around
# midday. The battery backup time divides the day's energy by 24 h, which means
# it was worked out for a 5.5 W load instead of the real 21 W. The revised
# battery simulation gives about 5-7 h at the 2023 power estimate, not ~10 h.
# ---------------------------------------------------------------------------
heading("7. Solar income and endurance (2023 method)")
H_IBADAN = 2.972     # kWh/m^2/day, August (worst month)
eta_sc, eta_mppt, eta_batt = 0.225, 0.97, 0.95
eta_wthr = 0.70      # weather factor from Noth (2008), as used in the thesis.
                     # REVIEW: not needed, because the measured August value
                     # already includes cloud. It counts cloud twice and makes the
                     # solar estimate 30% lower (on the safe side), but it does not
                     # make up for treating the day's energy as usable at any time.
E_solar = N_CELLS * CELL_AREA * eta_sc * eta_mppt * H_IBADAN * 1000 \
          * eta_wthr * eta_batt                                   # Eq. 3.7
t_solar = E_solar / 21                                            # thesis rounds P to 21 W
battery_Wh = 3.7 * 3 * 3.0                                        # 3S, 3000 mAh cells
DOD = 0.85
t_backup = battery_Wh * DOD * eta_batt * eta_bec * 24 / E_solar   # Eq. 3.11
show("Daily solar energy", E_solar, "Wh", ".1f")
show("Flight time on solar", t_solar, "h", ".1f")
show("Battery capacity", battery_Wh, "Wh", ".1f")
show("Load implied by backup calc", E_solar / 24, "W", ".1f")
show("Battery backup time", t_backup, "h", ".1f")
show("Total daylight endurance", t_solar + t_backup, "h", ".1f")
show("Battery-only capacity for 10 h", 20 * 10, "Wh", ".0f")

# ---------------------------------------------------------------------------
# 8. Design checks
# REVIEW: the 2023 method had no spar sizing, and the motor and propeller were
# not matched at cruise and launch speeds. These checks are added in the
# revised method, along with balance and trim for every loading.
# ---------------------------------------------------------------------------
heading("8. Design checks")
coverage = N_CELLS * CELL_AREA / S
show("Solar cell wing coverage", coverage * 100, "% (target 70%)", ".1f")
show("Wingspan within 3 m limit", b <= 3.0, "", "")
show("Stall speed near 6 m/s target", abs(V_stall - 6) < 0.5, "", "")
