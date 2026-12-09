# A Low-Altitude Long-Endurance Solar-Powered UAV: 2023 Capstone, Review and Revised Method

Ogheneruemu Peter Ejegbavwo · B.Sc. Mechanical Engineering (First-Class Honours), University of Ibadan
[Portfolio](https://eruemu101.github.io/portfolio/) · [Email](mailto:ruemuejegbavwo@gmail.com) · [LinkedIn](https://www.linkedin.com/in/ogheneruemu-ejegbavwo-a6a010199)

---

## Overview

This repository is a record of my final year project, a small solar-powered low-altitude
long-endurance (LALE) UAV for surveillance in places with limited resources. It covers what
I did in 2023, what I found when I reviewed the work later, and the notes I am carrying
forward into my research: using **Bayesian networks** to support engineering design when
information is uncertain.

The project was also my first time turning an aircraft design on paper into a real build.
The build was not as precise as the model, and that experience is a large part of why I am
interested in manufacturing as well as design.

| Stage | Status |
|---|---|
| Capstone: design and fabrication of a solar LALE UAV | Completed (2023) |
| Original sizing repeated in Python (`sizing_2023.py`) | Completed |
| Review of the 2023 work and revised method | Completed |
| Revised method in Python (`sizing_revised.py`) | Completed; all 34 verification tests pass |
| Bayesian networks for catalog-based design | Proposed (postgraduate research) |

## What is in this repository

| File | Description |
|---|---|
| `sizing_2023.py` | Repeats the original 2023 sizing, with comments on each issue found in the review |
| `sizing_revised.py` | The revised 14-part method, with verification tests and example scenarios |
| `revised-methodology.pdf` | The 2023 method, its original contribution, the issues found in the review, the revised method and its results |

The original thesis is not included here, but it is available on request.

## Running the code

Both scripts run in Python 3 or Google Colab. `sizing_2023.py` only needs standard
Python; `sizing_revised.py` also uses matplotlib for the plots.

```bash
python sizing_2023.py
python sizing_revised.py
```

`sizing_2023.py` gives the same numbers as the thesis, so the original results can be
checked. **It is not a corrected model.** Comments marked `REVIEW` explain where the
original method falls short.

`sizing_revised.py` first runs the verification tests from Section 10 of
`revised-methodology.pdf` (all 34 pass). Then it runs the scenarios: (A) the 2023 aircraft
checked again with the revised models, (A2) the same aircraft with a realistic average
servo current, (B) a design sized to meet a required flight time, and (C, C2) the 2023 aim,
finding the most flight time from 20 cells, with each servo assumption. No measurements of
the 2023 aircraft are available, so inputs marked `ASSUMED` are placeholders and the
scenario results are estimates.

---

## 1. Background and problem

Long-endurance aerial surveillance is useful for watching over pipelines, infrastructure
and large farms, which are real needs in Nigeria. Battery-powered UAVs can do this work,
but how long they stay in the air is limited by how much energy their batteries can
store, so they often cannot meet the needs of long missions. Many of the drones used for
long missions also burn fossil fuels. Solar LALE UAVs are well suited to these tasks,
because Nigeria receives plenty of sunlight for most of the year. But where resources are
limited, they have to be built mostly from parts that can be bought off the shelf rather
than made specially.

My thesis started from these points:

- Battery-powered UAVs have limited flight time, so they are mostly kept to short missions.
- Most drones used for long missions rely on fossil fuels.
- The advantage of a solar-plus-battery (hybrid) power system over batteries alone had not
  been fully explored, especially for daytime missions.
- Design methods were needed that give better performance predictions for hybrid power at
  the early design stage.
- It was not clear which of the two power sources deserved more attention for longer,
  more efficient flight.

**Aim.** To design and build a low-altitude long-endurance (LALE) solar-powered UAV that
could carry and power a camera for aerial mapping and surveillance.

**Objectives.**

1. Design a fixed-wing UAV with extended flight time, using a hybrid power system mainly
   powered by the sun and supported by batteries, built from off-the-shelf parts.
2. Develop a new way of designing solar UAVs that combines the sizing of stand-alone solar
   systems with the traditional aircraft design process.
3. Show the advantage of the hybrid power system over batteries alone for this aircraft.
4. Find out which of the two power sources deserves more attention for longer, more
   efficient flight.

**Scope.** The focus was extended daytime flight, not multi-day flight. The method was
kept simple on purpose, with no optimisation, and assumed a constant flight altitude, a
single flat solar surface and fixed efficiency values.

## 2. The 2023 project

**Design and Fabrication of a Low-Altitude Long-Endurance (LALE) Solar-Powered UAV**
University of Ibadan · Supervisor: Dr. Moses Omolayo Petinrin

The objective of the sizing was to find how much flight time 20 solar cells could give in
the worst month of the year, and to compare it with flying on batteries alone. I fixed the
layout first (high wing, glider-like body with a tail boom, normal tail, front propeller,
hand launch, EPS foam with carbon and balsa reinforcement), and then sized the aircraft in
one pass:

- **The solar cells set the wing.** I could only get 20 SunPower C60 cells. The span was
  20 × 0.125 m of cells plus 0.2 m of space (2.7 m). The chord was one 125 mm row of cells
  plus 25 mm of space at the front and a 50 mm aileron (0.20 m). Result: S = 0.54 m²,
  AR = 13.5.
- **Wing cube loading for the weight.** Based on Sky-Sailor, AtlantikSolar and SoLong, a
  value of 4 gave 1.6 kg.
- **Standard methods for the rest.** Glider power loading guided the motor choice, XFLR5
  helped choose the SD7043 airfoil and analyse both the wing and the whole aircraft, and
  Sadraey's tail volume method sized the tail.
- **Worst-month energy model.** Equations adapted from stand-alone solar sizing estimated
  the flight time using Ibadan's August sunlight of 2.972 kWh/m² per day (10.7 MJ/m² per
  day), the lowest month in 20 years of measurements at IITA (Olatona & Adegoke, 2015).

**Why this layout.** I chose the layout from the options in Sadraey (2013), following the way
sailplanes are built and Raymer's guidance, with simplicity, ease of building and cost as the
main guide. It was a qualitative choice rather than a formal trade study, since optimisation
was outside the scope of the thesis.

| Choice | Reason |
|---|---|
| High wing, single, cantilever | Steady, glider-like handling; lower stall speed; a clean underside; and an upper surface fully open to the sun, with no shade from the body |
| Rectangular, unswept, fixed wing with no flaps | Simplest to design and build; fewer control surfaces means less drag and power |
| Pod with a tail boom | Nothing is carried at the rear, so a thin boom saves weight and drag, as on sailplanes, while giving the tail a long arm |
| Normal tail, fixed | Common, light and reliable; a T-tail was avoided because it needs a heavier fin and can suffer a deep stall |
| One front (tractor) propeller | Simple, with good directional stability |
| Hand launch, no landing gear | Simple and light |
| EPS foam with carbon and balsa | Light, absorbs knocks, cheap, and easy to find and replace locally |

| Result (2023) | Value |
|---|---|
| Wingspan / wing area | 2.7 m / 0.54 m² |
| Wing cube loading estimate | 1.6 kg |
| Mass budget (measured airframe + listed parts) | 1.64 kg, within 2.5% of the estimate |
| Whole-aircraft balance in XFLR5 (planned weights) | Static margin about 31%, steady flight at about 8.9 m/s |
| Cost | about ₦547,500 (≈ US$730) |
| Flight time claimed in thesis | ~10 h (**does not hold**, see Section 3) |

**Building.** The build was my first attempt at turning a design on paper into a real
aircraft, and it was not as precise as the model. Joining the balsa tail boom firmly to
the foam fuselage was hard, and I could not get it to hold without some wobble.

**Flight test.** The first test was a preliminary check, to see whether the build was
heading in the right direction. The solar cells and MPPT were left off to protect them. I
was having trouble getting the Matek flight controller to work with the aircraft, so I
bypassed it and connected the servos and battery straight to the SIYI radio receiver,
flying by hand control. There was therefore no autopilot and no flight log. The aircraft
tipped tail-down when I balanced it by hand under the wing, so I added an aluminium rod of
up to about 130 g in the nose. It nosedived at hand launch. The crashes damaged the
airframe, the loose tail boom made repairs harder, and I did not have the resources for a
second airframe, so it never flew with the solar system fitted. Photos and the full story
are in the [project write-up](https://eruemu101.github.io/portfolio/#projects).

## 3. Looking back: the review

Going back over every step of the thesis later, I found these issues:

| Issue | What happened | Revised approach |
|---|---|---|
| Sizing done in one pass | Results never fed back into earlier choices | A loop that repeats until the weight settles, with every check reported and fixed (Noth's step-by-step method) |
| Objective not fully explored | The aim was the most worst-month (August) flight time from 20 cells, compared with batteries alone, but flight time was worked out for one design only, with no battery reserve, and the comparison was not at the same weight | Aim and worst-month design point kept; most flight time for a fixed number of cells, with a reserve; fair same-weight comparison (Module 13) |
| Balance not carried through to the full aircraft | The XFLR5 balance check for the planned weights was sound (neutral point 0.74c, centre of gravity 0.43c, static margin about 31%, steady flight at about 0.8° and 8.9 m/s) but was not in the thesis; the flown aircraft differed from the model and was balanced by hand at an unmeasured point, with up to 130 g in the nose | Centre of gravity set from the neutral point and a 10–15% static margin, tail angle chosen for steady flight at the design speed; balance checked for every loading and recorded as flown |
| Build and first test | Build less precise than the model; tail boom could not be attached firmly; flight controller bypassed, so no autopilot and no flight data | A future build would be tested in stages (glide tests, then powered flights with logging), with secure joints, before fitting the solar parts |
| Endurance estimate | The whole day's solar energy was treated as usable at any time; battery backup was worked out for 5.5 W instead of 21 W | A simulation of battery charge through the day, with a reserve and the climb included |
| Optimistic inputs | Servos at 375 mA all the time; C<sub>D0</sub> = 0.02, e = 0.9; efficiencies meant for high-end parts | Realistic average currents; C<sub>D0</sub> 0.03–0.04, e = 0.8; efficiencies worked out at real operating points |
| Airframe mass | Noth's model predicted 0.51 kg against 0.871 kg built; cells counted twice | Weight build-up based on weighing sample pieces |
| Cell coverage | The 70% target could not be met with one row of cells; the area formula multiplied by 1.7 instead of dividing by 0.7 | Chord calculation written out in full; coverage checked against the layout |
| Missing checks | No spar sizing; motor and propeller not matched at cruise and launch | Spar sizing with a limit on wing bending; motor and propeller checked at real flight speeds |

**The likely cause of the nosedive.** The flown aircraft was different from the XFLR5
model: the solar parts were off, the flight controller was bypassed and nose weight was
added, and I did not work out how these changes moved the balance. If it was balanced near
the common 25–33% chord rule of thumb, which does not allow for this aircraft's unusually
large tail, the centre of gravity ended up too far forward, with a static margin of about
41–49%. The aircraft would then have wanted to fly at roughly 10–11 m/s, faster than a
6–8 m/s hand launch. The extra weight also loaded the motor, and a tail that could wobble
could not hold the angle the design depended on. The revised model supports this: without
the solar parts, the natural centre of gravity was about half-way along the chord, so the
aircraft would feel tail-heavy at the rule-of-thumb point, and the motor and propeller were
marginal for thrust. The centre of gravity was not measured and no flight logs exist, so
this is the most likely explanation rather than a confirmed one.

### Corrected findings

Results from `sizing_revised.py` for the 2023 aircraft, with a 10% battery reserve and the
climb included:

| | Thesis servo assumption (375 mA) | Realistic servo current (50 mA) |
|---|---|---|
| Total electrical load | 29.3 W | 22.1 W |
| Flight time, 2023 battery (3S1P) | about 2.2 h | about 5.9 h |
| Best design from 20 cells (3S2P) | about 3.8 h | about 7.3 h |
| Solar-plus-battery vs battery-only, same weight | about 0.7× | about 1.4× |

- **Flight time:** about 6 h in August with realistic servo current, not ~10 h.
- **Solar-plus-battery against battery-only (thesis Objective 3):** about 1.4 times longer
  at the same weight with realistic servo current. With the thesis's servo assumption the
  solar version flies less long, because the 428 g of solar hardware (including a 208 g
  MPPT rated for 300 W, far more than the cells could supply) outweighs the energy it adds.
  Solar pays for itself only when the load is low and the solar hardware is light.
- **Where to focus effort (thesis Objective 4):** the biggest realistic gain is on the load
  side: correcting the servo current alone takes the flight time from about 2 h to about
  6 h. For equal ±10% changes, the solar chain (cell efficiency, MPPT efficiency, sunlight)
  and motor efficiency matter most.
- **Motor and propeller:** a simple pitch-speed check suggests the 360 kV motor and
  17 × 5.5 propeller on 3S cannot reach the cruise speed (pitch speed about 7.5 m/s against
  a cruise speed of about 7.9 m/s). Propeller data would be needed to confirm it.

> These values are estimates. They rest partly on assumed inputs (listed in Section 11.1
> of `revised-methodology.pdf`), and the propeller check uses a simple rule rather than
> measured propeller data.

### Status of the thesis objectives

| Objective | Status |
|---|---|
| 1. Hybrid-powered fixed-wing UAV from off-the-shelf parts | Partly met: designed and built, but not flown with the solar system |
| 2. New design approach combining solar sizing and aircraft design | Partly met: the approach was developed; the review found gaps, addressed in the revised method |
| 3. Hybrid against battery-only | Not shown in 2023; the revised model gives about 1.4× at the same weight with realistic servo current, and about 0.7× with the thesis's servo assumption |
| 4. Where to focus effort | Not shown in 2023; the revised model shows the load side, especially electronics power, offers the biggest realistic gain |

## 4. The revised method

The review led to a 14-part sizing method with every equation written out so it can be
put into code. It keeps what worked in 2023 (fixed layout, worst-month design point, cells
setting the wing, wing cube loading for the first weight estimate) and adds a clear
objective, balance and trim, wing structure, motor and propeller matching, a simulation of
solar energy and battery charge through the day, a repeating loop, a fair comparison with
battery-only flight, and a staged testing approach for any future build. The details,
test values and results are in `revised-methodology.pdf`, and the code is
`sizing_revised.py`.

## 5. Research direction: Bayesian networks for design

**Proposed research question:** How can a Bayesian network combine sizing equations with
uncertain, off-the-shelf component data to help decide which parts to use in a small
solar-powered UAV?

Classic sizing gives exact "best" values that often do not exist in catalogs. Once the
parts come from catalogs, the designer chooses between separate options, and the numbers
on the datasheets are not always reliable. Bayesian networks suit this because they:

- handle **separate choices** naturally
- can reason **backwards**: which parts most likely give the flight time I need?
- combine **limited data with expert knowledge**
- are **easy to read**, showing which links drive the risk

**Planned approach:** use the equations of the revised method as the structure of the
network; build a database of cells, batteries, motors and propellers with ranges on their
datasheet values; build and query the network in **Python (pgmpy)**; and compare it with the
usual approach of sizing first and then picking the nearest catalog part, using Monte Carlo
simulation.

**Related planned work:** how close the revised iterative method comes to full optimisation
(MDO in OpenMDAO), with both run on the same problem and checked against published aircraft.
The 2023 single-pass result gives a baseline for how much the iteration itself gains.

### Bayesian networks in practice

**Ejegbavwo, O. P., & Kagho, G. O. (2026).** *Bayesian networks for population models in
data-scarce regions.* 17th World Conference on Transport Research (WCTR 2026), Toulouse, France.

A pipeline that uses Bayesian networks to create synthetic populations for agent-based
simulation in regions with little data, built with Dr. Grace Kagho (ETH Zurich) as part of
the UrbanEcho project.

## 6. Tools and skills

- **CAD/CAE:** Fusion 360, SolidWorks, XFLR5, ANSYS Fluent, ANSYS Mechanical
- **Programming:** Python (pgmpy, pandas, NumPy, SciPy)
- **Methods:** Bayesian networks, conceptual aircraft sizing, PV system sizing,
  design under uncertainty

## 7. Key references

- Bakar, A., Ke, L., Liu, H., Xu, Z., & Wen, D. (2021). Design of low altitude long endurance
  solar-powered UAV using genetic algorithm. *Aerospace*, 8(8), 228. https://doi.org/10.3390/aerospace8080228
- Chu, Y., Ho, C., Lee, Y., & Li, B. (2021). Development of a solar-powered unmanned aerial
  vehicle for extended flight endurance. *Drones*, 5(2), 44. https://doi.org/10.3390/drones5020044
- Gray, J. S., Hwang, J. T., Martins, J. R. R. A., Moore, K. T., & Naylor, B. A. (2019).
  OpenMDAO: An open-source framework for multidisciplinary design, analysis, and optimization.
  *Structural and Multidisciplinary Optimization*, 59, 1075–1104.
- Koller, D., & Friedman, N. (2009). *Probabilistic Graphical Models: Principles and Techniques.* MIT Press.
- Leutenegger, S., Jabas, M., & Siegwart, R. Y. (2011). Solar airplane conceptual design
  and performance estimation. *Journal of Intelligent & Robotic Systems*, 61, 545–561.
- Noth, A. (2008). *Design of Solar Powered Airplanes for Continuous Flight.* Doctoral thesis, ETH Zurich.
- Oettershagen, P., et al. (2017). Design of small hand-launched solar-powered UAVs: From
  concept study to a multi-day world endurance record flight. *Journal of Field Robotics*, 34(7), 1352–1377.
- Olatona, G. I., & Adegoke, C. W. (2015). Analysis of solar radiation availability for
  deployment of solar photovoltaic (PV) technology in a tropical city. *International Journal
  of Applied Power Engineering*, 4(1), 41–46. https://doi.org/10.11591/ijape.v4.i1.pp41-46
- Raymer, D. P. (2018). *Aircraft Design: A Conceptual Approach* (6th ed.). AIAA.
- Sadraey, M. H. (2013). *Aircraft Design: A Systems Engineering Approach.* Wiley.

## 8. Roadmap

- [x] Repeat the 2023 sizing in Python (`sizing_2023.py`)
- [x] Review the 2023 work and write the revised method
- [x] Write the revised method in Python (`sizing_revised.py`), with verification tests (34 of 34 pass)
- [x] Whole-aircraft balance and trim in XFLR5 for the planned weights (2023 model, re-run during the review)
- [ ] Add propeller data (for example from the UIUC propeller database) for a full propulsion check
- [ ] Build a wing cube loading dataset of published small solar UAVs and electric gliders
- [ ] Build a starter database of off-the-shelf parts (cells, batteries, motors, propellers)
- [ ] Build a first Bayesian network over the sizing steps in pgmpy
- [ ] Compare the revised iterative method with MDO (OpenMDAO) on the same problem

---

*Open to postgraduate research opportunities in probabilistic methods for engineering design,
aircraft design and manufacturing, and MDO.*
