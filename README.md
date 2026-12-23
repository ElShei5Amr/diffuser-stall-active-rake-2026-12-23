# Ground-Effect Diffuser Stall & Active Ride-Height / Rake Control (ARHC)

Independent aerodynamics & vehicle dynamics research investigating **underbody ground-effect diffuser stall ("porpoising")** at high speed (180 → 310 km/h) and eliminating it using **Active Ride-Height & Rake Control (`ARHC`)**.

## Simple Summary (Problem, Hypothesis, Fix & Result)

- **The Problem**: Ground-effect race cars generate up to 60% of their downforce from the underbody floor and rear diffuser. As speed climbs toward 300+ km/h, aerodynamic downforce compresses the passive suspension lower and lower—until road bumps push the rear ride height below a critical ~20 mm boundary. When that happens, airflow under the diffuser stalls, downforce suddenly collapses, the car bounces upward, airflow reattaches, and the cycle repeats violently ("porpoising").
- **Hypothesis**: If an active suspension controller uses unilateral (upward-only) aerodynamic load feedforward, skyhook vertical/pitch damping, and a soft stall-boundary barrier just above 20 mm, it will completely prevent diffuser stall while holding the floor closer to its peak-downforce sweet spot (~25 mm).
- **The Fix (`ARHC`)**: A 1000 Hz Active Ride-Height & Rake Controller that supports excess aero compression without ever pulling the floor into the road, damps vertical/pitch bounce, and ramps up restoring force before the 20 mm stall cliff.
- **The Result**: In a 10-second 180 → 310 km/h virtual physics sweep over a bumpy straight in **GNU Octave 8.4.0**, `ARHC` **eliminated all 29 diffuser stall events** (`2.277 s → 0.000 s` stall time), cut **RMS vertical porpoising acceleration by 71.0%** (`0.346 g → 0.100 g`), and **increased both mean downforce (+2.9%) and aero efficiency L/D (+4.2%)**.

## Repository Structure

- `matlab/run_virtual_test.m` — 1000 Hz 2-DOF heave-pitch vehicle dynamics, nonlinear ground-effect diffuser stall map, and A/B test (MATLAB & GNU Octave compatible).
- `simulink/build_and_run_simulink.m` — Programmatic Simulink model builder (`new_system`, `add_block`, `add_line`, `set_param`) that generates `diffuser_arhc_model.slx`.
- `data/porpoising_ab_summary.csv` — Verified numerical A/B output from GNU Octave.
- `docs/ANALYSIS_REPORT.md` — Full technical report with clickable source URLs, parameter provenance, governing equations, Simulink architecture, and verified results.

## Verified Results (180 → 310 km/h Bumpy Straight Sweep)

| Metric | Passive Stiff Suspension | ARHC (Active Ride-Height & Rake) | Improvement |
| :--- | :---: | :---: | :---: |
| **Mean Downforce** | 13,348.8 N | **13,741.4 N** | **+2.9%** |
| **Mean Aero Efficiency (L/D)** | 2.862 | **2.982** | **+4.2%** |
| **Min Rear Ride Height** | 14.46 mm (stalled) | **25.09 mm** | **Safe above 20 mm** |
| **Diffuser Stall Events** | 29 | **0** | **100% eliminated** |
| **Diffuser Stall Time** | 2.277 s | **0.000 s** | **-2.277 s** |
| **RMS Vertical Accel (Porpoising)** | 0.346 g | **0.100 g** | **-71.0%** |
| **Peak Vertical Accel** | 1.328 g | **0.716 g** | **-46.1%** |
