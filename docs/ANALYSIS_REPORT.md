# Technical Analysis Report: Ground-Effect Diffuser Stall & Active Ride-Height / Rake Control (ARHC)

**Date**: 2026-12-23  
**Verification Runtime**: GNU Octave 8.4.0 (1000 Hz fixed-step integration); Simulink `.slx` builder provided in `simulink/build_and_run_simulink.m`.

---

## Simple Summary (Problem, Hypothesis, Fix & Result)

- **The Problem**: Ground-effect race cars generate up to 60% of their downforce from the underbody floor and rear diffuser. As speed climbs toward 300+ km/h, aerodynamic downforce compresses the passive suspension lower and lower until road bumps push the rear ride height below ~20 mm. Below that threshold, viscous boundary-layer blockage stalls the diffuser, downforce collapses, the car bounces up, airflow reattaches, and violent "porpoising" begins.
- **Hypothesis**: A unilateral (upward-only) active suspension controller combining aerodynamic load feedforward, skyhook heave/pitch damping, and a nonlinear stall-boundary barrier just above 20 mm will eliminate diffuser stall and porpoising while increasing average downforce and $L/D$ efficiency.
- **The Fix (`ARHC`)**: A 1000 Hz Active Ride-Height & Rake Controller that supports excess aero compression (without pulling the car downward into bumps), damps vertical/pitch velocity, and activates a steep restoring barrier below 23.5 mm.
- **The Result**: Across a 10-second 180 → 310 km/h bumpy straight sweep in GNU Octave, `ARHC` eliminated all **29** diffuser stall events (`2.277 s → 0.000 s`), reduced **RMS vertical acceleration by 71.0%** (`0.346 g → 0.100 g`), increased **mean downforce by +2.9%** (`13,348.8 N → 13,741.4 N`), and raised **mean $L/D$ efficiency by +4.2%** (`2.862 → 2.982`).

---

## 1. Public Data Sources & Parameter Provenance

1. **Ground-Effect Diffuser Physics & Viscous Stall** — *A Review of Ground-Effect Diffuser Aerodynamics*, ASME *Journal of Fluids Engineering* (`141(2): 020801`):
   - Source: https://asmedigitalcollection.asme.org/fluidsengineering/article/141/2/020801/368866/A-Review-of-Ground-Effect-Diffuser-Aerodynamics
   - Physics used: Underbody flow accelerates as ride height decreases (Bernoulli suction), until viscous boundary-layer blockage limits mass flow and triggers diffuser stall.
2. **High-Downforce Race Car Vertical Dynamics & 20 mm Stall Threshold** — USP *High-downforce race car vertical dynamics: aerodynamic index*:
   - Source: https://sites.usp.br/ldsv/wp-content/uploads/sites/1453/2024/08/High-downforce-race-car-vertical-dynamics-aerodynamic-index_17.pdf
   - Benchmark parameter used: Critical rear ride-height stall onset at $h_r < 20\text{ mm}$ ($0.020\text{ m}$).
3. **Diffuser Ramp Angle, Ride-Height Ratio & Separation** — *Computational study on an Ahmed Body equipped with simplified diffuser* (`arXiv:2001.11074`) & *Investigation of vehicle ride height and diffuser ramp angle on downforce and efficiency*:
   - Sources: https://arxiv.org/abs/2001.11074, https://www.tsfp-conference.org/proceedings/2019/336.pdf, and https://www.researchgate.net/publication/325400439_Investigation_of_vehicle_ride_height_and_diffuser_ramp_angle_on_downforce_and_efficiency
   - Literature context: Floor/diffuser systems contribute up to ~60% of total downforce (https://fluidjobs.com/blog/aerodynamic-floors-and-diffusers-in-f1-how-do-they-work-) with strong sensitivity to ride height and rake.
4. **Parameter Provenance**:
   - **From published literature**: Critical rear stall threshold ($h_{\text{stall}} = 20\text{ mm}$), hyperbolic downforce-vs-ride-height sensitivity, and separation drag spike behavior.
   - **Synthesized benchmark vehicle parameters**: 2-DOF race car mass ($m = 798\text{ kg}$), pitch inertia ($I_y = 1150\text{ kg}\cdot\text{m}^2$), wheelbase ($L = 3.40\text{ m}$), passive wheel rates ($k_f = 210\text{ kN/m}, k_r = 230\text{ kN/m}$), and multi-frequency $\pm 4\text{ mm}$ road undulation profile (not raw proprietary F1/LMP telemetry).

---

## 2. Flaws Uncovered in Passive Ground-Effect Suspensions

1. **Trade-off Trap Between Stiffness and Mechanical Grip**: Passive springs stiff enough to resist $13+\text{ kN}$ of downforce at 310 km/h still compress by $>30\text{ mm}$ from static ride height, leaving tiny bump margin above the $20\text{ mm}$ stall cliff.
2. **Hysteretic Porpoising Loop**: Once $h_r < 20\text{ mm}$, downforce collapses and drag spikes ($C_{d,\text{diff}} \to 0.28$), unloading the springs so the car rebounds violently; airflow reattaches and pulls it back down, sustaining limit-cycle oscillations (29 stall events in 10 s).

---

## 3. Novel Solution (`ARHC`) & Governing Equations

- **2-DOF Heave & Pitch Dynamics**:
  $$m \ddot{z} = F_{\text{down},f} + F_{\text{down},r} - F_{s,f} - F_{s,r}$$
  $$I_y \ddot{\theta} = (F_{\text{down},f} - F_{s,f})a - (F_{\text{down},r} - F_{s,r})b$$
- **Unilateral Active Control Law** (upward-only support, never pulling the floor into the road):
  $$u_{\text{cmd},r} = \max\Big(0,\; 0.50\,F_{\text{down},r} + K_{h,r}(h_{r,\text{target}} - h_r) + C_{\text{sky},r}(\dot{z} - b\dot{\theta}) + K_{\text{bar}}\max(0, 0.0235 - h_r)\Big)$$
  with actuator lag $\tau_{\text{act}} = 15\text{ ms}$ and saturation $\pm 8500\text{ N}$.

---

## 4. Simulink Model Architecture

```mermaid
flowchart LR
    V["Speed Ramp v(t) & Road Bumps"] --> AERO["Nonlinear Diffuser Stall Map (hr < 20 mm)"]
    AERO --> DYN["2-DOF Heave (z) & Pitch (theta) Integrators"]
    DYN --> HR["Instantaneous Ride Heights (hf, hr)"]
    HR --> ARHC["ARHC Unilateral Feedforward + Skyhook + Barrier"]
    ARHC --> ACT["Electro-Hydraulic Actuator Lag (tau = 0.015 s)"]
    ACT --> DYN
```

---

## 5. Verified GNU Octave A/B Test Results

Executed via `octave --no-gui --eval "addpath('matlab'); run_virtual_test"`:

| Metric | Passive Suspension | ARHC | Delta |
| :--- | :---: | :---: | :---: |
| Mean Downforce (N) | 13348.8 | **13741.4** | **+2.9%** |
| Mean Aero Efficiency ($L/D$) | 2.862 | **2.982** | **+4.2%** |
| Min Rear Ride Height (mm) | 14.46 | **25.09** | **+10.63 mm** |
| Diffuser Stall Time (s) | 2.277 | **0.000** | **-2.277 s** |
| Diffuser Stall Events | 29 | **0** | **-29** |
| RMS Vertical Accel ($g$) | 0.346 | **0.100** | **-71.0%** |
| Peak Vertical Accel ($g$) | 1.328 | **0.716** | **-46.1%** |
