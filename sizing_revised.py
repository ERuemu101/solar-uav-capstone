"""
Revised sizing method for small solar-powered LALE UAVs
=======================================================

Implements Modules 0-13 of "Solar-Cell-Driven Sizing of Small Solar LALE UAVs:
The 2023 Work and a Revised Methodology" (revised-methodology.pdf).
Equation tags such as (E2.3) and (E11.6) refer to that document.

How to use in Google Colab:
  1. Paste this whole file into one cell and run it.
  2. It first runs the verification tests from Section 10 of the methodology.
     All should PASS before the scenario results are read.
  3. It then runs three scenarios:
       A  the 2023 aircraft checked again with the revised models
       B  a design sized to meet a required flight time
       C  the 2023 aim: the most flight time from 20 cells
     followed by the Objective 3 and 4 analyses and plots.
  4. Inputs can be changed in DEFAULTS or in the scenario dictionaries at the bottom.

The design point is the worst month of the year (August), as in 2023. H is a
measured monthly mean that already includes cloud, so no weather factor is used.
Component positions come from the 2023 XFLR5 whole-aircraft model.

No measurements of the 2023 aircraft are available, so inputs marked ASSUMED
are placeholders (methodology Section 11.1) and the scenario results are
estimates. Module 14 (testing approach for a future build) is a plan, not code.
"""
import math
import copy

try:
    import matplotlib.pyplot as plt
except ImportError:
    plt = None

G = 9.81

# =============================================================================
# 1. INPUTS
# =============================================================================
DEFAULTS = {
    # --- Module 0: objective and design point ---
    "lat_deg": 7.5,           # Ibadan, 7 deg 30 min N (Olatona & Adegoke, 2015)
    "z_site": 200.0,          # m, site elevation (ASSUMED, approximate)
    "dz": 300.0,              # m, cruise height above ground -> 500 m altitude as in 2023.
                              #    Note: many countries cap small drones at ~120 m above ground.
    "n_day": 227,             # mid-August: the worst month in the IITA data (2023 design point)
    "T_req": 6.0,             # h, required endurance (Scenario B only)
    "t_start": None,          # h after sunrise; None = window centred on solar noon
    "r_res": 0.10,            # battery reserve fraction (ASSUMED)
    "V_cr_min": None,         # m/s, minimum cruise speed (None = no limit)
    "V_s_max": 7.0,           # m/s, maximum stall speed for hand launch (ASSUMED)
    "V_launch": 8.0,          # m/s, hand-launch speed (ASSUMED)
    "ROC_min": 1.0,           # m/s, minimum rate of climb (2023 range 1-3 m/s)
    "b_max": 3.0, "N_max": 20, "k_pack_max": 0.85,
    "n_lim": 3.0, "n_ult": 4.5, "delta_max_frac": 0.03,   # delta_max = 0.03 * b/2
    "SM_min": 0.10, "SM_max": 0.15, "SM_t": 0.125,

    # --- Module 2: cell layout ---
    "a_c": 0.125, "A_cell": 0.0153, "m_cell": 0.007,
    "g_c": 0.0, "g_r": 0.0, "n_r": 1, "n_c": 20,
    "db_clear": 0.2, "f_LE": 0.125, "f_TE": 0.25,

    # --- Module 3: mass ---
    "WCL": 4.0,
    "mu_w": 0.75,    # kg/m^2 wing (ASSUMED placeholder, roughly matching the 0.87 kg 2023 airframe)
    "mu_t": 0.60,    # kg/m^2 tail surfaces (ASSUMED)
    "w_boom": 0.07,  # kg/m boom (ASSUMED)
    "m_pod": 0.15,   # kg pod structure (ASSUMED)
    "L_pod": 0.40,   # m pod length (ASSUMED)
    "mu_enc": 0.26,  # kg/m^2 cell encapsulation only (Noth's k_enc)
    "m_mppt": 0.208, "m_bms": 0.020, "m_mot": 0.080, "m_esc": 0.014,
    "m_prop": 0.040, "m_av": 0.1193, "m_pld": 0.0098,
    "m_wire": 0.030,  # ASSUMED
    "exclude_items": [],   # e.g. ["cells", "encapsulation", "MPPT"] for the 2023 flight-test loading

    # --- Module 4: aerodynamics ---
    "cl_max": 1.368, "CD0": 0.035, "e": 0.8, "kV": 1.2,
    "tc": 0.091,      # SD7043 thickness ratio
    "isa_dT": 0.0,    # K added to ISA temperature (tropical days are warmer than ISA)

    # --- Module 5: tail ---
    "Kc": 1.18, "VH": 0.70, "VV": 0.02, "lam_h": 0.4, "AR_v": 1.5,   # VH = 0.70 as built (2023 XFLR5 model)
    "A_cross": 0.13 * 0.12, "lv_offset": 0.08,   # l_v = l_h - lv_offset

    # --- Module 6: balance and trim ---
    "eta_h": 0.9, "dhn_f": 0.04,
    "cm_ac": -0.10,         # estimated from one point of the 2023 XFLR5 wing analysis
                            # (alpha = 0: Cm_LE = -0.183, CL = 0.336, XNP = 0.245c)
    "alpha0L_deg": -3.5,    # estimated from CL = 0.336 at alpha = 0 and the wing lift slope
    "r_e": 0.30, "de_max_deg": 25.0,
    "x_LE_fixed": None,     # m from propeller face; None = position the wing for the target CG
    # Item positions from the propeller face, converted from the 2023 XFLR5 model
    # (wing LE 0.275 m behind the propeller). Pod and wiring positions are estimates.
    "x_items": {"prop": 0.0, "mot": 0.0, "pld": 0.18, "esc": 0.09, "bms": 0.255,
                "wire": 0.25, "mppt": 0.325, "av": 0.44, "pod": 0.30},
    "x_bat_nom": 0.255, "bat_bay": (0.08, 0.35), "x_bal_nose": 0.02,
    "d_wing_frac": 0.42,    # wing structure CG as a fraction of chord (ASSUMED)

    # --- Module 7: wing structure ---
    "t_cap": 0.0005, "t_w": 0.0015, "ds": None,      # ds None = from (E7.4)
    "sigma_allow": 800e6, "E_Y": 125e9, "rho_cap": 1550.0,   # typical pultruded carbon values (ASSUMED)
    "rho_web": 150.0, "tau_web_allow": 2.0e6,        # balsa web (ASSUMED)

    # --- Module 8: propulsion ---
    "D": 0.4318, "pitch": 0.1397,                    # 17 x 5.5 in propeller
    "Kv": 360.0,
    "I0": 0.4, "Rm": 0.2,     # ASSUMED (hypothetical values, as in the review)
    "eta_esc": 0.95, "eta_p_fallback": 0.75, "slip": 0.8,
    "prop_table": None,       # optional list of (J, CT, CP), e.g. from the UIUC propeller database
    "U_cell_load": 3.5, "I_mot_max": 30.0, "I_esc_max": 20.0,   # I_mot_max ASSUMED
    "eta_mot_scale": 1.0,     # used by the sensitivity analysis only

    # --- Module 9: electrical load (2023 values) ---
    "av_items_mA": {"flight controller": 160, "GPS": 40, "receiver": 150, "airspeed": 5},
    "n_servo": 4,
    "servo_avg_mA": 375,      # 2023 assumption; the review's lower-load cases assume ~50 mA (ASSUMED)
    "U_av": 5.0, "P_pld": 1.4,   # camera: 280 mA at 5 V
    "eta_bec": 0.90, "P_av_scale": 1.0,

    # --- Module 10: solar income ---
    "H": 2972.0,              # Wh/m^2/day: August mean of 10.7 MJ/m^2/day, measured over 20 years
                              # at IITA, Ibadan (Olatona & Adegoke, 2015); includes cloud
    "Td_override": None,
    "eta_sc": 0.225,
    "gamma_P": -0.0038, "beta_V": -0.0027,   # temperature coefficients (ASSUMED, typical values)
    "dT_cell": 20.0,          # K above ambient (ASSUMED)
    "eta_cbr": 0.90, "eta_mppt": 0.90,       # eta_mppt ASSUMED
    "N_series": 20, "U_mp_cell": 0.574,      # ASSUMED from typical C60 data
    "mppt_U_in": (5.0, 30.0),                # ASSUMED MPPT input range

    # --- Module 11: battery ---
    "s_bat": 3, "U_bc": 3.7, "C_bc": 3.0, "m_bc": 0.0463, "I_bc_max": 15.0,
    "I_bc_chg_max": 3.0,      # A per cell (ASSUMED)
    "DOD": 0.85, "eta_chrg": 0.95, "eta_dchrg": 0.95, "dt": 1.0 / 12.0,
    "p_bat_fixed": None,      # None = size the battery to the requirement

    # --- Module 13 ---
    "m_wire_sol": 0.0,
}

RULES = {
    "energy": "Energy: reduce P_load (avionics, C_D0) -> increase N (cells per row up to b_max, "
              "then add a row) -> increase p_bat -> relax T_req and report T_end",
    "stall": "Stall: increase chord",
    "balance": "Balance or trim: move the battery -> move the wing -> change boom or tail -> add ballast",
    "structure": "Structure: larger caps -> thicker airfoil or longer chord",
    "propulsion": "Propulsion: change propeller pitch or diameter -> motor (Kv, I0) -> add a gearbox",
    "budget": "Budget (N > N_max): reduce loads or relax the requirement",
    "geometry": "Geometry: change the cell layout (cells per row, rows, gaps) or span clearance",
    "solar": "Solar string: change the cells in series or the MPPT so the string voltage suits the converter",
    "battery": "Battery current: add parallel strings or reduce launch and charge power",
}


def build_params(overrides):
    p = copy.deepcopy(DEFAULTS)
    p.update(copy.deepcopy(overrides))
    return p


def chk(checks, module, name, ok, detail, rule=None):
    checks.append({"module": module, "name": name, "ok": bool(ok), "detail": detail, "rule": rule})


def rad(d):
    return math.radians(d)


def bisect(f, lo, hi, iters=80):
    flo, fhi = f(lo), f(hi)
    if flo == 0:
        return lo
    if flo * fhi > 0:
        return None
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
    return 0.5 * (lo + hi)


# =============================================================================
# 2. MODULES
# =============================================================================

# --- Module 0: objective and design point -------------------------------------
def module0(p):
    dec = 23.45 * math.sin(rad(360.0 * (284 + p["n_day"]) / 365.0))       # (E0.1)
    x = max(-1.0, min(1.0, -math.tan(rad(p["lat_deg"])) * math.tan(rad(dec))))
    Td = (2.0 / 15.0) * math.degrees(math.acos(x))                          # (E0.2)
    if p["Td_override"]:
        Td = p["Td_override"]
    ts = Td / 2 - p["T_req"] / 2 if p["t_start"] is None else p["t_start"]  # (E0.3)
    return {"dec": dec, "Td": Td, "ts": ts, "te": ts + p["T_req"]}


# --- Module 2: cell layout -> wing geometry ----------------------------------
def module2(p, checks):
    N = p["n_r"] * p["n_c"]                                                  # (E2.1)
    b = p["n_c"] * (p["a_c"] + p["g_c"]) - p["g_c"] + p["db_clear"]         # (E2.2)
    c = (p["n_r"] * p["a_c"] + (p["n_r"] - 1) * p["g_r"]) / (1 - p["f_LE"] - p["f_TE"])  # (E2.3)
    S, AR = b * c, b / c                                                     # (E2.4)
    Asc = N * p["A_cell"]
    k = Asc / S                                                              # (E2.5)
    chk(checks, 2, "span within limit", b <= p["b_max"], f"b = {b:.2f} m (limit {p['b_max']} m)", "geometry")
    chk(checks, 2, "coverage within packing limit", k <= p["k_pack_max"], f"k = {k:.3f}", "geometry")
    chk(checks, 2, "cell count within budget", N <= p["N_max"], f"N = {N} (budget {p['N_max']})", "budget")
    return {"N": N, "b": b, "c": c, "S": S, "AR": AR, "Asc": Asc, "k": k}


# --- Module 3: mass build-up --------------------------------------------------
def module3(p, g2, tail, spar, p_bat):
    """(E3.2)-(E3.3). Nose items are positioned from the propeller face;
    wing items are positioned from the wing leading edge."""
    c = g2["c"]
    cell_mid = p["f_LE"] * c + (p["n_r"] * p["a_c"] + (p["n_r"] - 1) * p["g_r"]) / 2
    L_boom = max(0.0, tail["L_fus"] - p["L_pod"])
    d_tail = 0.25 * c + tail["lh"]
    x = p["x_items"]
    nose = {
        "propeller": (p["m_prop"], x["prop"]),
        "motor": (p["m_mot"], x["mot"]),
        "payload": (p["m_pld"], x["pld"]),
        "ESC": (p["m_esc"], x["esc"]),
        "BMS": (p["m_bms"], x["bms"]),
        "wiring": (p["m_wire"], x["wire"]),
        "MPPT": (p["m_mppt"], x["mppt"]),
        "avionics": (p["m_av"], x["av"]),
        "pod": (p["m_pod"], x["pod"]),
        "battery": (p["s_bat"] * p_bat * p["m_bc"], p["x_bat_nom"]),
    }
    wing = {
        "wing": (p["mu_w"] * g2["S"], p["d_wing_frac"] * c),
        "spar": (spar["m_spar"], 0.25 * c),
        "cells": (g2["N"] * p["m_cell"], cell_mid),
        "encapsulation": (p["mu_enc"] * g2["Asc"], cell_mid),
        "tail": (p["mu_t"] * (tail["Sh"] + tail["Sv"]), d_tail),
        "boom": (p["w_boom"] * L_boom, d_tail - L_boom / 2),
    }
    for name in p["exclude_items"]:
        for group in (nose, wing):
            if name in group:
                group[name] = (0.0, group[name][1])
    m = sum(v[0] for v in nose.values()) + sum(v[0] for v in wing.values())
    return m, nose, wing


# --- Module 4: atmosphere and aerodynamics -----------------------------------
def density(z):
    return 1.225 * (1 - 2.25577e-5 * z) ** 4.25588                           # (E4.1)


def module4(p, m, g2, checks):
    z = p["z_site"] + p["dz"]
    rho, rho_site = density(z), density(p["z_site"])
    T_amb = 288.15 - 0.0065 * z + p["isa_dT"]
    mu_air = 1.458e-6 * T_amb ** 1.5 / (T_amb + 110.4)                       # (E4.2)
    S, AR, c = g2["S"], g2["AR"], g2["c"]
    W = m * G
    CLmax_w = 0.9 * p["cl_max"]                                              # (E4.4)
    Vs = math.sqrt(2 * W / (rho_site * S * CLmax_w))                         # (E4.5)
    K = 1 / (math.pi * p["e"] * AR)                                          # (E4.6)
    options = [math.sqrt(3 * p["CD0"] / K), CLmax_w / p["kV"] ** 2]
    if p["V_cr_min"]:
        options.append(2 * W / (rho * S * p["V_cr_min"] ** 2))
    CL = min(options)                                                        # (E4.8)
    Vcr = math.sqrt(2 * W / (rho * S * CL))                                  # (E4.9)
    CD = p["CD0"] + K * CL ** 2                                              # (E4.7)
    Dcr = W * CD / CL
    Plev = Dcr * Vcr                                                         # (E4.10)
    Re = rho * Vcr * c / mu_air                                              # (E4.3)
    chk(checks, 4, "stall speed", Vs <= p["V_s_max"], f"V_s = {Vs:.2f} m/s (max {p['V_s_max']} m/s)", "stall")
    return {"z": z, "rho": rho, "rho_site": rho_site, "T_amb": T_amb, "CLmax_w": CLmax_w,
            "Vs": Vs, "K": K, "CL": CL, "Vcr": Vcr, "CD": CD, "Dcr": Dcr, "Plev": Plev,
            "Re": Re, "LD": CL / CD}


def cell_curvature_check(upper_xy, c, x_from, x_to, R_allow):
    """(E4.11) Optional. upper_xy: normalised upper-surface points (X, Y) sorted by X,
    e.g. SD7043 coordinates from airfoiltools.com. Returns (R_min_phys, passes)."""
    R_min = float("inf")
    for i in range(1, len(upper_xy) - 1):
        (x0, y0), (x1, y1), (x2, y2) = upper_xy[i - 1], upper_xy[i], upper_xy[i + 1]
        if not (x_from <= x1 <= x_to):
            continue
        h1, h2 = x1 - x0, x2 - x1
        d1 = (y2 - y0) / (h1 + h2)
        d2 = 2 * ((y2 - y1) / h2 - (y1 - y0) / h1) / (h1 + h2)
        if abs(d2) > 1e-12:
            R_min = min(R_min, (1 + d1 ** 2) ** 1.5 / abs(d2))
    return c * R_min, c * R_min >= R_allow


# --- Module 5: tail sizing ----------------------------------------------------
def module5(p, g2):
    c, S, b = g2["c"], g2["S"], g2["b"]
    Df = math.sqrt(4 * p["A_cross"] / math.pi)                               # (E5.1)
    L_opt = p["Kc"] * math.sqrt(4 * c * S * p["VH"] / (math.pi * Df))
    L_fus, lh = L_opt / 0.65, L_opt                                          # (E5.2)
    Sh = p["VH"] * c * S / lh                                                # (E5.3)
    ARh = min(10.0, max(6.0, (2.0 / 3.0) * g2["AR"]))                        # (E5.4)
    bh = math.sqrt(ARh * Sh)
    cr_h = 2 * Sh / (bh * (1 + p["lam_h"]))
    ct_h = p["lam_h"] * cr_h
    lv = lh - p["lv_offset"]
    Sv = p["VV"] * b * S / lv                                                # (E5.5)
    bv = math.sqrt(p["AR_v"] * Sv)
    return {"Df": Df, "L_opt": L_opt, "L_fus": L_fus, "lh": lh, "Sh": Sh, "ARh": ARh,
            "bh": bh, "cr_h": cr_h, "ct_h": ct_h, "lv": lv, "Sv": Sv, "bv": bv}


# --- Module 6: balance, trim and control -------------------------------------
def lift_slope(AR):
    return 2 * math.pi * AR / (2 + math.sqrt(AR ** 2 + 4))                   # (E6.1)


def neutral_point(AR, ARh, VH, eta_h, dhn_f):
    aw, ah = lift_slope(AR), lift_slope(ARh)
    deps = 2 * aw / (math.pi * AR)                                           # (E6.2)
    hn = 0.25 + eta_h * VH * (ah / aw) * (1 - deps) - dhn_f                  # (E6.4)
    return aw, ah, deps, hn


def module6(p, m, nose, wing, g2, aero, tail, checks):
    c, S, AR = g2["c"], g2["S"], g2["AR"]
    VH = tail["Sh"] * tail["lh"] / (S * c)                                   # (E6.3)
    aw, ah, deps, hn = neutral_point(AR, tail["ARh"], VH, p["eta_h"], p["dhn_f"])
    hcg_t = hn - p["SM_t"]                                                   # (E6.5)
    Mf = sum(mi * xi for mi, xi in nose.values())
    ma = sum(mj for mj, dj in wing.values())
    Ma = sum(mj * dj for mj, dj in wing.values())
    fixed = p["x_LE_fixed"] is not None
    x_LE = p["x_LE_fixed"] if fixed else (Mf + Ma - m * hcg_t * c) / (m - ma)   # (E6.7)
    x_cg = (Mf + ma * x_LE + Ma) / m                                         # (E6.6)
    x_cg_t = x_LE + hcg_t * c
    SM_laid = hn - (x_cg - x_LE) / c
    m_bat, x_bat = nose["battery"]
    m_bal, x_bal = 0.0, None
    if fixed and abs(x_cg - x_cg_t) > 1e-6:
        others = m * x_cg - m_bat * x_bat
        x_bat_req = (m * x_cg_t - others) / m_bat if m_bat > 0 else x_bat   # (E6.8)
        lo, hi = p["bat_bay"]
        chk(checks, 6, "battery can reach the target CG within its bay", lo <= x_bat_req <= hi,
            f"battery needed at x = {x_bat_req:.3f} m (bay {lo:.2f}-{hi:.2f} m)", "balance")
        x_bat = min(hi, max(lo, x_bat_req))
        x_cg = (others + m_bat * x_bat) / m
        if abs(x_cg - x_cg_t) > 1e-6:
            x_bal = p["x_bal_nose"] if x_cg > x_cg_t else x_LE + 0.25 * c + tail["lh"]
            m_bal = m * (x_cg_t - x_cg) / (x_bal - x_cg_t)                   # (E6.9)
            x_cg = x_cg_t
    hcg = (x_cg - x_LE) / c
    SM = hn - hcg
    m_tot = m + m_bal

    # Trim at cruise (E6.10)-(E6.11)
    a0 = rad(p["alpha0L_deg"])
    CLcr = aero["CL"]
    lh_p = tail["lh"] - (hcg - 0.25) * c
    VH_p = tail["Sh"] * lh_p / (S * c)
    CLh = (p["cm_ac"] + CLcr * (hcg - 0.25)) / (p["eta_h"] * VH_p)
    iw = a0 + CLcr / aw
    eps = 2 * CLcr / (math.pi * AR)
    ih = CLh / ah + eps
    # Elevator at launch (E6.12)-(E6.14)
    CL_L = 2 * m_tot * G / (aero["rho_site"] * S * p["V_launch"] ** 2)
    CLh_req = (p["cm_ac"] + CL_L * (hcg - 0.25)) / (p["eta_h"] * VH_p)
    af = a0 + CL_L / aw - iw
    a_h = af + ih - 2 * CL_L / (math.pi * AR)
    th = math.acos(2 * p["r_e"] - 1)
    ke = 0.8 * (1 - (th - math.sin(th)) / math.pi)
    de_req = (CLh_req / ah - a_h) / ke

    if fixed:
        chk(checks, 6, "static margin as laid out", p["SM_min"] <= SM_laid <= p["SM_max"],
            f"SM = {SM_laid:.3f} before moving the battery or adding ballast", "balance")
    chk(checks, 6, "static margin", p["SM_min"] <= SM <= p["SM_max"],
        f"SM = {SM:.3f} (band {p['SM_min']}-{p['SM_max']})", "balance")
    chk(checks, 6, "elevator deflection at launch", abs(de_req) <= 0.6 * rad(p["de_max_deg"]),
        f"needs {math.degrees(de_req):.1f} deg (limit {0.6 * p['de_max_deg']:.1f} deg)", "balance")
    chk(checks, 6, "launch lift coefficient below wing maximum", CL_L <= aero["CLmax_w"],
        f"C_L at launch = {CL_L:.2f} (max {aero['CLmax_w']:.2f})", "stall")
    return {"aw": aw, "ah": ah, "deps": deps, "hn": hn, "x_LE": x_LE, "x_cg": x_cg, "hcg": hcg,
            "SM": SM, "SM_laid": SM_laid, "x_bat": x_bat, "m_bal": m_bal, "x_bal": x_bal,
            "iw": iw, "ih": ih, "decalage": iw - ih, "CLh": CLh, "CL_L": CL_L, "de_req": de_req}


# --- Module 7: wing structure -------------------------------------------------
def spar_design(m, b, c, p, ds=None, n_steps=200):
    W = m * G
    if ds is None:
        ds = 0.9 * p["tc"] * c - 2 * p["t_cap"]                              # (E7.4)
    half = b / 2
    dy = half / n_steps
    ys = [i * dy for i in range(n_steps + 1)]

    def q(y, n_lf):                                                          # (E7.1) Schrenk
        r = max(0.0, 1 - (2 * y / b) ** 2)
        return (n_lf * W / b) * (0.5 + (2 / math.pi) * math.sqrt(r))

    def shear_moment(n_lf):                                                  # (E7.2)
        Fs = [0.0] * (n_steps + 1)
        Mb = [0.0] * (n_steps + 1)
        for i in range(n_steps - 1, -1, -1):
            Fs[i] = Fs[i + 1] + 0.5 * (q(ys[i], n_lf) + q(ys[i + 1], n_lf)) * dy
            Mb[i] = Mb[i + 1] + 0.5 * (Fs[i] + Fs[i + 1]) * dy
        return Fs, Mb

    Fs_u, Mb_u = shear_moment(p["n_ult"])
    Fs_l, Mb_l = shear_moment(p["n_lim"])
    A_strength = max(Mb_u) / (ds * p["sigma_allow"])                         # (E7.5)
    delta_max = p["delta_max_frac"] * half
    Iz_req = (p["n_lim"] * W / b) * half ** 4 / (8 * p["E_Y"] * delta_max)   # (E7.7), conservative
    A_stiff = 2 * Iz_req / ds ** 2
    A_cap = max(A_strength, A_stiff)
    Iz = A_cap * ds ** 2 / 2                                                 # (E7.6)
    theta, delta = 0.0, 0.0
    for i in range(n_steps):
        k0 = Mb_l[i] / (p["E_Y"] * Iz)
        k1 = Mb_l[i + 1] / (p["E_Y"] * Iz)
        theta_new = theta + 0.5 * (k0 + k1) * dy
        delta += 0.5 * (theta + theta_new) * dy
        theta = theta_new
    tau = Fs_u[0] / (p["t_w"] * ds) if p["t_w"] > 0 else 0.0                 # (E7.8)
    w_spar = 2 * A_cap * p["rho_cap"] + p["t_w"] * ds * p["rho_web"]         # (E7.9)
    return {"ds": ds, "Mb_root": Mb_u[0], "Mb_root_closed": 0.1155 * p["n_ult"] * W * b,  # (E7.3)
            "A_strength": A_strength, "A_stiff": A_stiff, "A_cap": A_cap, "Iz": Iz,
            "delta_tip": delta, "delta_tip_closed": (p["n_lim"] * W / b) * half ** 4 / (8 * p["E_Y"] * Iz),
            "delta_max": delta_max, "tau_web": tau, "w_spar": w_spar, "m_spar": w_spar * b,
            "cap_width": A_cap / p["t_cap"]}


def module7(p, m, g2, checks):
    s = spar_design(m, g2["b"], g2["c"], p, ds=p["ds"])
    chk(checks, 7, "spar depth positive", s["ds"] > 0, f"d_s = {s['ds'] * 1000:.1f} mm", "structure")
    chk(checks, 7, "tip deflection", s["delta_tip"] <= s["delta_max"],
        f"{s['delta_tip'] * 1000:.1f} mm (limit {s['delta_max'] * 1000:.1f} mm)", "structure")
    if p["t_w"] > 0:
        chk(checks, 7, "web shear stress", s["tau_web"] <= p["tau_web_allow"],
            f"{s['tau_web'] / 1e6:.2f} MPa (allow {p['tau_web_allow'] / 1e6:.2f} MPa)", "structure")
    chk(checks, 7, "spar cap width", s["cap_width"] <= 0.15 * g2["c"],
        f"{s['cap_width'] * 1000:.1f} mm (limit {0.15 * g2['c'] * 1000:.1f} mm)", "structure")
    return s


# --- Module 8: propulsion at operating points --------------------------------
def motor_point(P_sh, n, p):
    """(E8.2) n in rev/s."""
    Kt = 60.0 / (2 * math.pi * p["Kv"])
    Q = P_sh / (2 * math.pi * n)
    Im = Q / Kt + p["I0"]
    U = 2 * math.pi * n * Kt + Im * p["Rm"]
    P_el = U * Im / p.get("eta_mot_scale", 1.0)
    return {"Kt": Kt, "Q": Q, "Im": Im, "U": U, "P_el": P_el, "eta_mot": P_sh / P_el}


def prop_coeffs(table, J):
    pts = sorted(table)
    if J <= pts[0][0]:
        return pts[0][1], pts[0][2]
    if J >= pts[-1][0]:
        return pts[-1][1], pts[-1][2]
    for (J0, ct0, cp0), (J1, ct1, cp1) in zip(pts, pts[1:]):
        if J0 <= J <= J1:
            f = (J - J0) / (J1 - J0)
            return ct0 + f * (ct1 - ct0), cp0 + f * (cp1 - cp0)


def module8(p, m, g2, aero, p_bat, checks):
    W = m * G
    U_min = p["s_bat"] * p["U_cell_load"]
    V_cl = p["V_launch"]
    CL_cl = 2 * W / (aero["rho_site"] * g2["S"] * V_cl ** 2)
    CD_cl = p["CD0"] + aero["K"] * CL_cl ** 2
    T_cl = W * (CD_cl / CL_cl + p["ROC_min"] / V_cl)                          # (E8.0)
    T_cr, V_cr = aero["Dcr"], aero["Vcr"]
    D, pitch = p["D"], p["pitch"]
    T_avail, pitch_speed = None, None

    if p["prop_table"]:                                                      # (E8.1), (E8.4), (E8.5)
        tab = p["prop_table"]

        def prop_at(n, V, rho):
            ct, cp = prop_coeffs(tab, V / (n * D))
            return ct * rho * n ** 2 * D ** 4, cp * rho * n ** 3 * D ** 5

        def solve_n(T_target, V, rho):
            return bisect(lambda n: prop_at(n, V, rho)[0] - T_target, 5.0, 500.0)

        n_cr = solve_n(T_cr, V_cr, aero["rho"])
        n_cl = solve_n(T_cl, V_cl, aero["rho_site"])
        if n_cr is None or n_cl is None:
            raise ValueError("Propeller table cannot produce the required thrust; extend it or change propeller.")
        P_sh_cr = prop_at(n_cr, V_cr, aero["rho"])[1]
        P_sh_cl = prop_at(n_cl, V_cl, aero["rho_site"])[1]
        Kt = 60.0 / (2 * math.pi * p["Kv"])

        def torque_balance(n):
            cp = prop_coeffs(tab, V_cl / (n * D))[1]
            return (Kt * ((U_min - 2 * math.pi * n * Kt) / p["Rm"] - p["I0"])
                    - cp * aero["rho_site"] * n ** 2 * D ** 5 / (2 * math.pi))

        n_launch = bisect(torque_balance, 5.0, U_min / (2 * math.pi * Kt))
        if n_launch:
            ct = prop_coeffs(tab, V_cl / (n_launch * D))[0]
            T_avail = ct * aero["rho_site"] * n_launch ** 2 * D ** 4
        else:
            T_avail = 0.0
        mode = "propeller data"
    else:                                                                    # (E8.6) fallback
        eta_p = p["eta_p_fallback"]
        n_cr = V_cr / (p["slip"] * pitch)
        n_cl = V_cl / (p["slip"] * pitch)
        P_sh_cr = T_cr * V_cr / eta_p
        P_sh_cl = T_cl * V_cl / eta_p
        n_max = 0.85 * p["Kv"] * U_min / 60.0
        pitch_speed = pitch * n_max
        mode = "fallback (no propeller data)"

    mot_cr = motor_point(P_sh_cr, n_cr, p)
    mot_cl = motor_point(P_sh_cl, n_cl, p)
    P_prop_cr = mot_cr["P_el"] / p["eta_esc"]                                # (E8.3)
    P_prop_cl = mot_cl["P_el"] / p["eta_esc"]
    I_lim = min(p["I_mot_max"], p["I_esc_max"], p_bat * p["I_bc_max"])

    chk(checks, 8, "motor voltage at cruise", mot_cr["U"] <= U_min,
        f"needs {mot_cr['U']:.2f} V; battery under load {U_min:.2f} V", "propulsion")
    chk(checks, 8, "motor voltage at climb", mot_cl["U"] <= U_min,
        f"needs {mot_cl['U']:.2f} V; battery under load {U_min:.2f} V", "propulsion")
    chk(checks, 8, "motor current at climb", mot_cl["Im"] <= I_lim,
        f"{mot_cl['Im']:.2f} A (limit {I_lim:.1f} A)", "propulsion")
    if T_avail is not None:
        chk(checks, 8, "launch thrust", T_avail >= T_cl,
            f"available {T_avail:.2f} N, required {T_cl:.2f} N", "propulsion")
    else:
        chk(checks, 8, "pitch-speed screen (fallback)", pitch_speed >= 1.5 * V_cl,
            f"pitch speed {pitch_speed:.2f} m/s, needs {1.5 * V_cl:.2f} m/s; a prop_table gives a full check",
            "propulsion")
    return {"T_cr": T_cr, "T_cl": T_cl, "U_bat_min": U_min, "n_cr": n_cr, "n_cl": n_cl,
            "mot_cr": mot_cr, "mot_cl": mot_cl, "P_prop_cr": P_prop_cr, "P_prop_cl": P_prop_cl,
            "eta_chain": aero["Plev"] / P_prop_cr, "T_avail": T_avail, "pitch_speed": pitch_speed,
            "mode": mode}


# --- Module 9: electrical load ------------------------------------------------
def module9(p, prop):
    I_total = sum(p["av_items_mA"].values()) + p["n_servo"] * p["servo_avg_mA"]
    P_av = p["U_av"] * I_total / 1000.0 * p["P_av_scale"]                    # (E9.1)
    P_aux = (P_av + p["P_pld"]) / p["eta_bec"]
    P_load = prop["P_prop_cr"] + P_aux                                       # (E9.2)
    P_launch = prop["P_prop_cl"] + P_aux
    E_climb = P_launch * (p["dz"] / p["ROC_min"]) / 3600.0                   # (E9.3)
    return {"P_av": P_av, "P_aux": P_aux, "P_load": P_load, "P_launch": P_launch, "E_climb": E_climb}


# --- Module 10: solar income --------------------------------------------------
def make_psol(P_max, Td):
    def psol(t):                                                             # (E10.2), (E10.5)
        return P_max * math.sin(math.pi * t / Td) if 0.0 <= t <= Td else 0.0
    return psol


def module10(p, g2, d0, aero, load, checks):
    Td = d0["Td"]
    Gmax = math.pi * p["H"] / (2 * Td)                                       # (E10.1)
    T_cell = (aero["T_amb"] - 273.15) + p["dT_cell"]                         # (E10.3)
    eta_T = 1 + p["gamma_P"] * (T_cell - 25)
    eta_solar = p["eta_sc"] * eta_T * p["eta_cbr"] * p["eta_mppt"]          # (E10.4)
    P_max = g2["Asc"] * eta_solar * Gmax                                     # (E10.5)
    E_day = g2["Asc"] * eta_solar * p["H"]                                   # (E10.6)
    U_str = p["N_series"] * p["U_mp_cell"] * (1 + p["beta_V"] * (T_cell - 25))   # (E10.7)
    R = P_max / load["P_load"]                                               # (E10.8)
    mode = "step up (boost)" if U_str < p["s_bat"] * 4.2 else "step down (buck)"
    lo, hi = p["mppt_U_in"]
    chk(checks, 10, "string voltage within MPPT input range", lo <= U_str <= hi,
        f"U_mp,str = {U_str:.2f} V; the converter must {mode} to charge the battery", "solar")
    return {"Gmax": Gmax, "T_cell": T_cell, "eta_T": eta_T, "eta_solar": eta_solar,
            "P_max": P_max, "E_day": E_day, "U_str": U_str, "R": R, "conv_mode": mode}


# --- Module 11: battery and endurance ----------------------------------------
def simulate(ts, te, E_nom, E_min, E_climb, P_load, psol, eta_c, eta_d, dt, record=False):
    """(E11.2)-(E11.4). Returns (feasible, lowest energy, trace)."""
    E = E_nom - E_climb / eta_d
    low, t = E, ts
    trace = [(t, E)] if record else None
    ok = E >= E_min - 1e-9
    while ok or record:
        if t >= te - 1e-9:
            break
        h = min(dt, te - t)
        Ps = psol(t + h / 2)
        dE = (eta_c * max(Ps - P_load, 0.0) - max(P_load - Ps, 0.0) / eta_d) * h
        E = min(E_nom, E + dE)
        t += h
        low = min(low, E)
        if E < E_min - 1e-9:
            ok = False
        if record:
            trace.append((t, E))
    return ok, low, trace


def _max_length(feasible, T_cap=24.0, iters=25):
    if not feasible(0.0):
        return 0.0
    if feasible(T_cap):
        return T_cap
    lo, hi = 0.0, T_cap
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if feasible(mid):
            lo = mid
        else:
            hi = mid
    return lo


def endurance(E_nom, E_min, E_climb, P_load, P_max, Td, eta_c, eta_d, dt, centred_only=False):
    """Longest feasible window (E11.4). Returns (T_end, best start, centred-window length)."""
    psol = make_psol(P_max, Td)

    def feas(ts, T):
        return simulate(ts, ts + T, E_nom, E_min, E_climb, P_load, psol, eta_c, eta_d, dt)[0]

    T_c = _max_length(lambda T: feas(Td / 2 - T / 2, T))
    if centred_only:
        return T_c, Td / 2 - T_c / 2, T_c
    best_T, best_ts = T_c, Td / 2 - T_c / 2
    ts = -2.0
    while ts <= Td:
        T = _max_length(lambda T, s=ts: feas(s, T))
        if T > best_T:
            best_T, best_ts = T, ts
        ts += 0.25
    return best_T, best_ts, T_c


def psol_integral(a, b, P_max, Td):                                         # (E11.5)
    a, b = max(a, 0.0), min(b, Td)
    if b <= a:
        return 0.0
    return (Td / math.pi) * P_max * (math.cos(math.pi * a / Td) - math.cos(math.pi * b / Td))


def net_deficit(a, b, P_load, P_max, Td):
    if b <= a:
        return 0.0
    return P_load * (b - a) - psol_integral(a, b, P_max, Td)


def required_energy(ts, te, P_load, P_max, Td, E_climb, eta_c, eta_d):
    """(E11.6)-(E11.7) Required usable stored energy C_req."""
    R = P_max / P_load
    if R > 1:
        t1 = (Td / math.pi) * math.asin(1 / R)
        t2 = Td - t1
        E_def_m = net_deficit(ts, min(t1, te), P_load, P_max, Td)
        E_sur = -net_deficit(max(t1, ts), min(t2, te), P_load, P_max, Td)
        E_def_e = net_deficit(max(t2, ts), te, P_load, P_max, Td)
        return max((E_def_m + E_climb) / eta_d,
                   (E_def_m + E_climb + E_def_e) / eta_d - eta_c * E_sur,
                   E_def_e / eta_d)
    return (net_deficit(ts, te, P_load, P_max, Td) + E_climb) / eta_d


def module11(p, d0, sol, load, checks, find_longest=False):
    Td, P_max = d0["Td"], sol["P_max"]
    P_load, E_climb = load["P_load"], load["E_climb"]
    eta_c, eta_d, dt = p["eta_chrg"], p["eta_dchrg"], p["dt"]
    ts, te = d0["ts"], d0["te"]
    psol = make_psol(P_max, Td)
    E_string = p["s_bat"] * p["U_bc"] * p["C_bc"]
    usable = p["DOD"] - p["r_res"]

    def window_ok(pb):
        En = pb * E_string
        return simulate(ts, te, En, En * (1 - p["DOD"] + p["r_res"]), E_climb,
                        P_load, psol, eta_c, eta_d, dt)[0]

    C_req = required_energy(ts, te, P_load, P_max, Td, E_climb, eta_c, eta_d)
    if p["p_bat_fixed"]:
        p_bat = int(p["p_bat_fixed"])
    else:
        p_bat = max(1, math.ceil(C_req / usable / E_string))                 # (E11.8)
        while p_bat < 40 and not window_ok(p_bat):
            p_bat += 1
    E_nom = p_bat * E_string                                                 # (E11.1)
    E_min = E_nom * (1 - p["DOD"] + p["r_res"])
    ok_req = window_ok(p_bat)
    chk(checks, 11, f"energy over the required {p['T_req']:.1f} h window", ok_req,
        f"{p['s_bat']}S{p_bat}P, {E_nom:.1f} Wh nominal; C_req = {C_req:.1f} Wh usable", "energy")
    I_launch = load["P_launch"] / (p["s_bat"] * p["U_cell_load"])
    chk(checks, 11, "battery current at launch", I_launch <= p_bat * p["I_bc_max"],
        f"{I_launch:.2f} A (limit {p_bat * p['I_bc_max']:.1f} A)", "battery")       # (E11.9)
    P_chg = eta_c * max(P_max - P_load, 0.0)
    P_chg_lim = p_bat * p["I_bc_chg_max"] * p["s_bat"] * p["U_bc"]
    chk(checks, 11, "peak charge power", P_chg <= P_chg_lim,
        f"{P_chg:.1f} W (limit {P_chg_lim:.1f} W)", "battery")
    out = {"p_bat": p_bat, "m_bat": p["s_bat"] * p_bat * p["m_bc"], "E_nom": E_nom,
           "E_min": E_min, "C_req": C_req, "ok_req": ok_req, "E_string": E_string,
           "T_end": None, "ts_best": None, "T_centred": None}
    if find_longest:
        T_end, ts_best, T_c = endurance(E_nom, E_min, E_climb, P_load, P_max, Td, eta_c, eta_d, dt)
        out.update({"T_end": T_end, "ts_best": ts_best, "T_centred": T_c})
    return out


# =============================================================================
# 3. MODULE 12: CLOSURE LOOP
# =============================================================================
def run_design(overrides=None, label="Design", verbose=True, find_longest=True):
    p = build_params(overrides or {})
    d0 = module0(p)
    base_checks = []
    g2 = module2(p, base_checks)
    m = p["WCL"] * g2["S"] ** 1.5                                            # (E3.1) Pass 1 seed
    history = [m]
    p_bat = int(p["p_bat_fixed"] or 1)
    converged = False
    for it in range(1, 41):
        checks = list(base_checks)
        aero = module4(p, m, g2, checks)
        tail = module5(p, g2)
        spar = module7(p, m, g2, checks)
        prop = module8(p, m, g2, aero, p_bat, checks)
        load = module9(p, prop)
        sol = module10(p, g2, d0, aero, load, checks)
        bat = module11(p, d0, sol, load, checks)
        p_bat = bat["p_bat"]
        m_new, nose, wing = module3(p, g2, tail, spar, p_bat)
        bal = module6(p, m_new, nose, wing, g2, aero, tail, checks)
        m_new += bal["m_bal"]
        history.append(m_new)
        done = abs(m_new - m) / m_new < 0.01
        m = m_new
        if done:
            converged = True
            break
    if find_longest:
        final = module11(p, d0, sol, load, [], find_longest=True)
        bat.update({k: final[k] for k in ("T_end", "ts_best", "T_centred")})
    res = {"label": label, "p": p, "d0": d0, "g2": g2, "aero": aero, "tail": tail, "spar": spar,
           "prop": prop, "load": load, "sol": sol, "bat": bat, "bal": bal, "nose": nose,
           "wing": wing, "m": m, "history": history, "iterations": it,
           "converged": converged, "checks": checks}
    if verbose:
        report(res)
    return res


def line(label, value, unit="", fmt=".3f"):
    if value is None:
        print(f"    {label:<42}n/a")
    else:
        print(f"    {label:<42}{value:{fmt}} {unit}")


def report(res):
    p, g2, aero, tail, spar = res["p"], res["g2"], res["aero"], res["tail"], res["spar"]
    prop, load, sol, bat, bal = res["prop"], res["load"], res["sol"], res["bat"], res["bal"]
    print("\n" + "=" * 76)
    print(res["label"])
    print("=" * 76)
    status = "Mass converged" if res["converged"] else "Mass did NOT converge"
    n_fail = sum(1 for c_ in res["checks"] if not c_["ok"])
    print(f"  {status} after {res['iterations']} passes; {n_fail} check(s) failed. Mass history (kg): "
          + ", ".join(f"{x:.3f}" for x in res["history"]))

    print("\n  Geometry (Module 2)")
    line("Span", g2["b"], "m", ".2f"); line("Chord", g2["c"], "m", ".3f")
    line("Wing area", g2["S"], "m^2"); line("Aspect ratio", g2["AR"], "", ".1f")
    line("Cell coverage", g2["k"], "")

    print("\n  Mass (Module 3)")
    items = [(k, v[0]) for k, v in list(res["nose"].items()) + list(res["wing"].items())]
    if bal["m_bal"] > 0:
        items.append(("ballast", bal["m_bal"]))
    for name, mass in sorted(items, key=lambda x: -x[1]):
        line(name, mass * 1000, "g", ".0f")
    line("TOTAL", res["m"], "kg")

    print("\n  Aerodynamics (Module 4)")
    line("Cruise C_L", aero["CL"]); line("Cruise speed", aero["Vcr"], "m/s", ".2f")
    line("Stall speed (site density)", aero["Vs"], "m/s", ".2f")
    line("L/D at cruise", aero["LD"], "", ".1f"); line("Level-flight power", aero["Plev"], "W", ".2f")
    line("Reynolds number", aero["Re"], "", ",.0f")

    print("\n  Tail (Module 5)")
    line("Fuselage length", tail["L_fus"], "m", ".2f"); line("Tail arm l_h", tail["lh"], "m", ".2f")
    line("Horizontal tail area", tail["Sh"], "m^2", ".4f"); line("Vertical tail area", tail["Sv"], "m^2", ".4f")

    print("\n  Wing structure (Module 7)")
    line("Spar depth", spar["ds"] * 1000, "mm", ".1f"); line("Cap area (each)", spar["A_cap"] * 1e6, "mm^2", ".2f")
    line("Spar mass", spar["m_spar"] * 1000, "g", ".0f")
    line("Tip deflection (integrated)", spar["delta_tip"] * 1000, "mm", ".1f")

    print(f"\n  Propulsion (Module 8, {prop['mode']})")
    line("Cruise propeller speed", prop["n_cr"] * 60, "rpm", ".0f")
    line("Motor efficiency at cruise", prop["mot_cr"]["eta_mot"])
    line("Drivetrain efficiency", prop["eta_chain"])
    line("Propulsion power at cruise", prop["P_prop_cr"], "W", ".2f")
    line("Propulsion power at climb", prop["P_prop_cl"], "W", ".2f")

    print("\n  Electrical load (Module 9)")
    line("Avionics power", load["P_av"], "W", ".2f"); line("Total load P_load", load["P_load"], "W", ".2f")
    line("Climb energy", load["E_climb"], "Wh", ".2f")

    print("\n  Solar income (Module 10, worst-month design point)")
    line("Day length", res["d0"]["Td"], "h", ".2f"); line("Solar chain efficiency", sol["eta_solar"], "", ".4f")
    line("Peak irradiance", sol["Gmax"], "W/m^2", ".0f"); line("Peak solar power", sol["P_max"], "W", ".2f")
    line("Daily solar energy", sol["E_day"], "Wh", ".1f"); line("Power ratio R", sol["R"], "", ".2f")

    print("\n  Battery and endurance (Module 11)")
    print(f"    {'Configuration':<42}{p['s_bat']}S{bat['p_bat']}P ({bat['E_nom']:.1f} Wh)")
    line("Endurance, longest window T_end", bat["T_end"], "h", ".2f")
    if bat["ts_best"] is not None:
        line("  best start (h after sunrise)", bat["ts_best"], "h", ".2f")
    line("Endurance, window centred on noon", bat["T_centred"], "h", ".2f")

    print("\n  Balance and trim (Module 6)")
    line("Neutral point h_n", bal["hn"]); line("Wing LE position", bal["x_LE"], "m")
    line("CG position", bal["x_cg"], "m")
    if p["x_LE_fixed"] is not None:
        line("Static margin as laid out", bal["SM_laid"])
    line("Static margin", bal["SM"]); line("Battery position", bal["x_bat"], "m")
    line("Ballast", bal["m_bal"] * 1000, "g", ".0f")
    line("Decalage", math.degrees(bal["decalage"]), "deg", ".2f")
    line("Elevator needed at launch", math.degrees(bal["de_req"]), "deg", ".1f")

    print("\n  Checks")
    failed = []
    for c_ in res["checks"]:
        print(f"    [{'PASS' if c_['ok'] else 'FAIL'}] M{c_['module']:<3}{c_['name']}: {c_['detail']}")
        if not c_["ok"]:
            failed.append(c_)
    if failed:
        print("\n  Re-selection rules for the failed checks (Module 12; applied in order):")
        seen = set()
        for c_ in failed:
            rule = RULES.get(c_["rule"], c_["rule"])
            if rule and rule not in seen:
                print(f"    - {rule}")
                seen.add(rule)
    else:
        print("\n  All checks pass.")


# =============================================================================
# 4. MODULE 13: OBJECTIVES 3 AND 4
# =============================================================================
def battery_only(m_sol, p_bat, s_bat, m_bc, U_bc, C_bc, DOD, r_res, eta_d, E_climb, P_load_alt):
    """(E13.1) Replace the solar hardware with battery strings of equal mass."""
    p_alt = p_bat + math.floor(m_sol / (s_bat * m_bc))
    E_alt = s_bat * p_alt * U_bc * C_bc
    T = (E_alt * (DOD - r_res) * eta_d - E_climb) / P_load_alt
    return p_alt, T


def objective3(res):
    p, g2, bat = res["p"], res["g2"], res["bat"]
    m_sol = g2["N"] * p["m_cell"] + p["mu_enc"] * g2["Asc"] + p["m_mppt"] + p["m_wire_sol"]
    string_mass = p["s_bat"] * p["m_bc"]
    p_alt = bat["p_bat"] + math.floor(m_sol / string_mass)
    m_alt = res["m"] - m_sol + (p_alt - bat["p_bat"]) * string_mass
    aero = module4(p, m_alt, g2, [])
    prop = module8(p, m_alt, g2, aero, p_alt, [])
    load = module9(p, prop)
    p_alt, T_batt = battery_only(m_sol, bat["p_bat"], p["s_bat"], p["m_bc"], p["U_bc"], p["C_bc"],
                                 p["DOD"], p["r_res"], p["eta_dchrg"], load["E_climb"], load["P_load"])
    print("\n" + "=" * 76)
    print(f"OBJECTIVE 3: hybrid vs battery-only at equal mass ({res['label']})")
    print("=" * 76)
    line("Solar hardware mass replaced", m_sol * 1000, "g", ".0f")
    print(f"    {'Battery-only configuration':<42}{p['s_bat']}S{p_alt}P")
    line("Battery-only load", load["P_load"], "W", ".2f")
    line("Battery-only endurance T_batt", T_batt, "h", ".2f")
    line("Hybrid endurance T_end", bat["T_end"], "h", ".2f")
    if T_batt > 0:
        line("Ratio T_end / T_batt", bat["T_end"] / T_batt, "", ".2f")
    return T_batt


SENSITIVITY = [("eta_sc", "Solar cell efficiency"), ("eta_mppt", "MPPT efficiency"),
               ("eta_mot_scale", "Motor efficiency"), ("C_bc", "Battery specific energy"),
               ("P_av_scale", "Avionics power"), ("mu_w", "Wing areal mass"),
               ("CD0", "Zero-lift drag C_D0"), ("H", "Daily irradiation H")]


def objective4(base_overrides, base_res, plot=True):
    """(E13.2) Vary each input by +/-10% with the battery fixed; record the change in T_end."""
    T0 = base_res["bat"]["T_end"]
    fixed = dict(base_overrides, p_bat_fixed=base_res["bat"]["p_bat"])
    rows = []
    for key, name in SENSITIVITY:
        deltas = []
        for f in (0.9, 1.1):
            ov = dict(fixed)
            ov[key] = base_res["p"][key] * f
            r = run_design(ov, verbose=False)
            deltas.append((r["bat"]["T_end"] - T0) / T0 if T0 > 0 else 0.0)
        rows.append((name, deltas[0], deltas[1]))
    rows.sort(key=lambda r: -max(abs(r[1]), abs(r[2])))
    print("\n" + "=" * 76)
    print(f"OBJECTIVE 4: sensitivity of endurance to +/-10% input changes ({base_res['label']})")
    print("=" * 76)
    print(f"    {'Input':<30}{'-10%':>10}{'+10%':>10}")
    for name, lo, hi in rows:
        print(f"    {name:<30}{lo * 100:>9.1f}%{hi * 100:>9.1f}%")
    if plot and plt is not None:
        fig, ax = plt.subplots(figsize=(8, 0.5 * len(rows) + 1.5))
        y = list(range(len(rows)))
        ax.barh(y, [r[1] * 100 for r in rows], color="#4c72b0", label="-10% input")
        ax.barh(y, [r[2] * 100 for r in rows], color="#dd8452", label="+10% input")
        ax.set_yticks(y)
        ax.set_yticklabels([r[0] for r in rows])
        ax.invert_yaxis()
        ax.axvline(0, color="black", lw=0.8)
        ax.set_xlabel("Change in endurance T_end (%)")
        ax.set_title("Sensitivity of endurance (Objective 4)")
        ax.legend()
        plt.tight_layout()
        plt.show()
    return rows


def scenario_c(max_strings=6, extra=None, label="SCENARIO C"):
    """The 2023 aim: the most worst-month flight time from 20 cells, found by
    trying different battery sizes, with the wing positioned for balance each time.
    'extra' passes other input changes, e.g. {"servo_avg_mA": 50}."""
    extra = extra or {}
    print("\n" + "=" * 76)
    print(f"{label}: maximise endurance with 20 cells (battery size sweep)")
    print("=" * 76)
    print(f"    {'Battery':<10}{'Mass (kg)':>10}{'T_end (h)':>11}   Failed checks (T_req check ignored)")
    sweep = []
    for pb in range(1, max_strings + 1):
        r = run_design(dict(extra, p_bat_fixed=pb), label=f"{label}: 3S{pb}P", verbose=False)
        failed = [c["name"] for c in r["checks"] if not c["ok"] and c["rule"] != "energy"]
        sweep.append(r)
        print(f"    {'3S' + str(pb) + 'P':<10}{r['m']:>10.3f}{r['bat']['T_end']:>11.2f}   "
              + (", ".join(failed) if failed else "none"))

    def passes(r):
        return not any((not c["ok"]) and c["rule"] in ("stall", "structure", "battery")
                       for c in r["checks"])

    feasible = [r for r in sweep if passes(r)]
    best = max(feasible or sweep, key=lambda r: r["bat"]["T_end"])
    print(f"\n  Most endurance: 3S{best['bat']['p_bat']}P with T_end = {best['bat']['T_end']:.2f} h")
    if not feasible:
        print("  (No configuration passed the stall, structure and battery checks; best shown anyway.)")
    return best

    def passes(r):
        return not any((not c["ok"]) and c["rule"] in ("stall", "structure", "battery")
                       for c in r["checks"])

    feasible = [r for r in sweep if passes(r)]
    best = max(feasible or sweep, key=lambda r: r["bat"]["T_end"])
    print(f"\n  Most endurance: 3S{best['bat']['p_bat']}P with T_end = {best['bat']['T_end']:.2f} h")
    if not feasible:
        print("  (No configuration passed the stall, structure and battery checks; best shown anyway.)")
    return best


def plot_energy(res):
    if plt is None or not res["bat"]["T_end"]:
        return
    p, bat, d0 = res["p"], res["bat"], res["d0"]
    psol = make_psol(res["sol"]["P_max"], d0["Td"])
    ts = bat["ts_best"]
    te = ts + bat["T_end"]
    _, _, trace = simulate(ts, te, bat["E_nom"], bat["E_min"], res["load"]["E_climb"],
                           res["load"]["P_load"], psol, p["eta_chrg"], p["eta_dchrg"], p["dt"], record=True)
    fig, ax = plt.subplots(figsize=(9, 4))
    ax.plot([t for t, _ in trace], [E for _, E in trace], color="#4c72b0", label="Battery energy")
    ax.axhline(bat["E_min"], color="gray", ls="--", label="Minimum allowed energy")
    ax.set_xlabel("Time after sunrise (h)")
    ax.set_ylabel("Battery energy (Wh)")
    ax2 = ax.twinx()
    t0, t1 = min(ts, 0.0), max(te, d0["Td"])
    tt = [t0 + (t1 - t0) * i / 300 for i in range(301)]
    ax2.plot(tt, [psol(t) for t in tt], color="#dd8452", label="Solar power")
    ax2.axhline(res["load"]["P_load"], color="#c44e52", ls=":", label="Load")
    ax2.set_ylabel("Power (W)")
    lines = ax.get_legend_handles_labels()
    lines2 = ax2.get_legend_handles_labels()
    ax.legend(lines[0] + lines2[0], lines[1] + lines2[1], loc="lower center", fontsize=8)
    ax.set_title(f"Energy over the longest feasible window: {res['label']}")
    plt.tight_layout()
    plt.show()


# =============================================================================
# 5. VERIFICATION TESTS (methodology Section 10)
# =============================================================================
def run_verification():
    print("=" * 76)
    print("VERIFICATION TESTS (methodology Section 10)")
    print("=" * 76)
    tally = {"passed": 0, "total": 0}

    def t(name, got, expected, tol=0.01):
        ok = abs(got - expected) <= tol * abs(expected)
        tally["total"] += 1
        tally["passed"] += ok
        print(f"  [{'PASS' if ok else 'FAIL'}] {name:<48} got {got:<10.4g} expected {expected:.4g}")

    def tb(name, cond):
        tally["total"] += 1
        tally["passed"] += bool(cond)
        print(f"  [{'PASS' if cond else 'FAIL'}] {name}")

    p = build_params({})
    g2 = module2(p, [])
    t("M2 span b (m)", g2["b"], 2.70)
    t("M2 chord c (m)", g2["c"], 0.200)
    t("M2 wing area S (m^2)", g2["S"], 0.54)
    t("M2 aspect ratio", g2["AR"], 13.5)
    t("M2 coverage k", g2["k"], 0.567)
    t("M3 seed mass m0 (kg)", p["WCL"] * g2["S"] ** 1.5, 1.587)
    t("M4 density at 500 m (kg/m^3)", density(500.0), 1.167)

    rho, W, CL = density(500.0), 1.6 * G, 0.725
    K = 1 / (math.pi * 0.9 * 13.5)
    V = math.sqrt(2 * W / (rho * 0.54 * CL))
    t("M4 2023 point: speed (m/s)", V, 8.29)
    t("M4 2023 point: level-flight power (W)", W * (0.02 + K * CL ** 2) / CL * V, 6.10, tol=0.015)

    aero = module4(p, 1.6, g2, [])
    t("M4 revised: cruise C_L", aero["CL"], 0.855)
    t("M4 revised: cruise speed (m/s)", aero["Vcr"], 7.63)
    t("M4 revised: level-flight power (W)", aero["Plev"], 7.92)

    aw, ah, deps, hn = neutral_point(13.5, 9.0, 0.65, 0.9, 0.0)
    t("M6 wing lift-curve slope (1/rad)", aw, 5.42)
    t("M6 tail lift-curve slope (1/rad)", ah, 5.04)
    t("M6 downwash gradient", deps, 0.256)
    t("M6 neutral point h_n", hn, 0.655)
    hn_x = neutral_point(13.5, 9.7, 0.70, 1.0, 0.0)[3]
    t("M6 check against 2023 XFLR5 model, h_n", hn_x, 0.74, tol=0.02)

    s = spar_design(1.6, 2.7, 0.2, dict(p, t_w=0.0), ds=0.016)
    t("M7 root bending moment (N m)", s["Mb_root"], 22.0)
    t("M7 cap area, strength (mm^2)", s["A_strength"] * 1e6, 1.72)
    t("M7 cap area, stiffness (mm^2)", s["A_stiff"] * 1e6, 11.2)
    t("M7 constant-section cap mass (g)", s["m_spar"] * 1000, 94.0, tol=0.02)

    mp = motor_point(9.0, 3500.0 / 60.0, dict(p, Kv=360.0, I0=0.4, Rm=0.2, eta_mot_scale=1.0))
    t("M8 motor current (A)", mp["Im"], 1.33)
    t("M8 motor voltage (V)", mp["U"], 9.99)
    t("M8 motor efficiency", mp["eta_mot"], 0.68)

    Gmax = math.pi * 2972.0 / (2 * 12.0)
    t("M10 peak irradiance (W/m^2)", Gmax, 389.0)
    t("M10 peak solar power (W)", 0.306 * 0.164 * Gmax, 19.5)
    t("M10 daily solar energy (Wh)", 0.306 * 0.164 * 2972.0, 149.0)

    E_nom = 33.3
    E_min = E_nom * (1 - 0.85)
    args = (0.95, 0.95, 1.0 / 12.0)
    T1 = endurance(E_nom, E_min, 0.0, 20.75, 19.5, 12.0, *args, centred_only=True)[0]
    t("M11 endurance at 20.75 W, centred window (h)", T1, 7.0, tol=0.02)
    T2 = endurance(E_nom, E_min, 0.0, 17.4, 19.5, 12.0, *args, centred_only=True)[0]
    t("M11 endurance at 17.4 W, centred window (h)", T2, 9.7, tol=0.02)
    ok = simulate(0.0, 12.0, E_nom, E_min, 0.0, 13.5, make_psol(19.5, 12.0), *args)[0]
    tb("M11 full daylight at 13.5 W", ok)
    E_req = required_energy(0.0, 12.0, 17.4, 19.5, 12.0, 0.0, 0.95, 0.95) / 0.85
    t("M11 sizing: required nominal energy (Wh)", E_req, 74.6)
    tb("M11 sizing: 3S3P battery", math.ceil(E_req / 33.3) == 3)

    p_alt, T_b = battery_only(0.348, 1, 3, 0.0463, 3.7, 3.0, 0.85, 0.0, 0.95, 0.0, 20.75)
    tb("M13 battery-only alternative is 3S3P", p_alt == 3)
    t("M13 battery-only endurance (h)", T_b, 3.9, tol=0.02)

    print(f"\n  {tally['passed']} of {tally['total']} tests passed.")
    return tally["passed"] == tally["total"]


# =============================================================================
# 6. SCENARIOS
# =============================================================================
# A: the 2023 aircraft checked again with the revised models
SCENARIO_A = {
    "p_bat_fixed": 1,      # the 2023 battery: 3S1P
    "x_LE_fixed": 0.275,   # the 2023 wing position from the XFLR5 model
}
# A2: the same aircraft with a realistic average servo current (50 mA instead of 375 mA)
SCENARIO_A2 = dict(SCENARIO_A, servo_avg_mA=50)
# A-test: the 2023 flight-test loading (no cells, encapsulation or MPPT).
# The flight-controller bypass and the nose ballast are not modelled.
SCENARIO_A_TEST = dict(SCENARIO_A, exclude_items=["cells", "encapsulation", "MPPT"])
# B: size the battery to T_req and position the wing for the target static margin
SCENARIO_B = {}

if __name__ == "__main__":
    all_pass = run_verification()
    if not all_pass:
        print("\n  Some verification tests failed, so the scenario results below are not reliable.")

    print("\n  NOTE: scenario results depend on inputs marked ASSUMED in DEFAULTS, so they are estimates.")

    res_A = run_design(SCENARIO_A, label="SCENARIO A: 2023 aircraft checked again with revised models")
    res_A2 = run_design(SCENARIO_A2, label="SCENARIO A2: 2023 aircraft with realistic servo current (50 mA)")

    res_T = run_design(SCENARIO_A_TEST, label="A-test", verbose=False, find_longest=False)
    print("\n" + "=" * 76)
    print("2023 FLIGHT-TEST LOADING (no cells, encapsulation or MPPT): balance only")
    print("=" * 76)
    line("Static margin as laid out", res_T["bal"]["SM_laid"])
    line("Battery position needed", res_T["bal"]["x_bat"], "m")
    line("Ballast needed", res_T["bal"]["m_bal"] * 1000, "g", ".0f")
    print("    Pod and wiring positions are estimates. The 2023 hand-balance point, the")
    print("    flight-controller bypass and the nose ballast were not recorded and are not modelled.")

    res_B = run_design(SCENARIO_B, label="SCENARIO B: battery sized to the requirement, wing positioned for balance")

    best_C = scenario_c()
    best_C2 = scenario_c(extra={"servo_avg_mA": 50}, label="SCENARIO C2 (50 mA servos)")

    objective3(res_A)
    objective3(res_A2)
    objective3(best_C)
    objective3(best_C2)
    objective4(SCENARIO_A, res_A)
    plot_energy(res_A)
    plot_energy(res_A2)
    plot_energy(best_C2)
