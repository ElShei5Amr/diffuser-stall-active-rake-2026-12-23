function run_virtual_test()
%% Ground-Effect Diffuser Stall & Active Ride-Height / Rake Control (ARHC)
% Virtual Physics A/B Test: Passive Stiff Suspension vs. Active Ride-Height
% & Stall-Boundary Predictive Control (ARHC)
%
% Compatible with both MATLAB (R2020b+) and GNU Octave (6.0+).
% Models:
%   1. 2-DOF Heave + Pitch vehicle vertical dynamics (front/rear suspension)
%   2. Nonlinear ground-effect diffuser downforce & drag map with viscous
%      boundary-layer stall below critical ride height (h_r < 20 mm)
%   3. Multi-frequency road undulation profile over 180 -> 310 km/h sweep
%   4. Active aero-load feedforward + skyhook pitch/heave damping (ARHC)

clc;

fprintf('=================================================================\n');
fprintf('  Ground-Effect Diffuser Stall & Active Rake Virtual Test (A/B)\n');
fprintf('=================================================================\n\n');

%% 1. Vehicle, Suspension & Ground-Effect Aero Parameters
p.m       = 798.0;       % High-downforce race car mass [kg]
p.Iy      = 1150.0;      % Pitch moment of inertia [kg*m^2]
p.L       = 3.40;        % Wheelbase [m]
p.a       = 1.80;        % CG to front axle [m]
p.b       = p.L - p.a;   % CG to rear axle [m]

% Passive suspension stiffness & damping (per axle)
p.kf      = 210000.0;    % Front wheel-rate stiffness [N/m]
p.kr      = 230000.0;    % Rear wheel-rate stiffness [N/m]
p.cf      = 5800.0;      % Front damping [N*s/m]
p.cr      = 6200.0;      % Rear damping [N*s/m]

% Static ride heights [m]
p.hf_0    = 0.042;       % 42 mm static front ride height
p.hr_0    = 0.058;       % 58 mm static rear ride height (16 mm rake)

% Aerodynamics (Ground-effect floor + diffuser + wings)
p.rho     = 1.225;       % Air density [kg/m^3]
p.A_ref   = 1.55;        % Frontal reference area [m^2]
p.Cl_wing = 1.65;        % Upper-body / wing downforce coeff (height-insensitive)
p.Cd_0    = 0.88;        % Base drag coeff
p.h_stall = 0.020;       % Critical rear diffuser stall ride height (20 mm)
p.h_opt   = 0.026;       % Target rear ride height (26 mm, just above stall)

% Active actuator limits (ARHC)
p.F_act_max = 8500.0;    % Max active force per axle [N]
p.tau_act   = 0.015;     % Electro-hydraulic actuator time constant [s]

%% 2. Run 10-second High-Speed Straight Sweep (180 km/h -> 310 km/h)
res_base = run_sweep(p, 'passive');
res_arhc = run_sweep(p, 'arhc');

%% 3. Print Quantitative Comparison
fprintf('--- High-Speed Aero & Porpoising Comparison (180 -> 310 km/h) ---\n');
fprintf('Mean Downforce         : Passive = %7.1f N | ARHC = %7.1f N (%+.1f%%)\n', ...
        res_base.mean_Fdown, res_arhc.mean_Fdown, ...
        100 * (res_arhc.mean_Fdown - res_base.mean_Fdown) / res_base.mean_Fdown);
fprintf('Mean Aero Efficiency L/D: Passive = %7.3f   | ARHC = %7.3f   (%+.1f%%)\n', ...
        res_base.mean_LD, res_arhc.mean_LD, ...
        100 * (res_arhc.mean_LD - res_base.mean_LD) / res_base.mean_LD);
fprintf('Min Rear Ride Height   : Passive = %7.2f mm | ARHC = %7.2f mm\n', ...
        res_base.min_hr * 1000, res_arhc.min_hr * 1000);
fprintf('Diffuser Stall Time    : Passive = %7.3f s  | ARHC = %7.3f s\n', ...
        res_base.stall_time, res_arhc.stall_time);
fprintf('Diffuser Stall Events  : Passive = %7d    | ARHC = %7d\n', ...
        res_base.stall_events, res_arhc.stall_events);
fprintf('RMS Vertical Accel     : Passive = %7.3f g  | ARHC = %7.3f g  (%.1f%% reduction)\n', ...
        res_base.rms_az_g, res_arhc.rms_az_g, ...
        100 * (res_base.rms_az_g - res_arhc.rms_az_g) / res_base.rms_az_g);
fprintf('Peak Vertical Accel    : Passive = %7.3f g  | ARHC = %7.3f g\n', ...
        res_base.peak_az_g, res_arhc.peak_az_g);

%% 4. Save Summary CSV
out_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
csv_path = fullfile(out_dir, 'porpoising_ab_summary.csv');
fid = fopen(csv_path, 'w');
fprintf(fid, 'mode,mean_downforce_N,mean_LD,min_rear_ride_height_mm,stall_time_s,stall_events,rms_vertical_g,peak_vertical_g\n');
fprintf(fid, 'passive,%.2f,%.4f,%.3f,%.4f,%d,%.4f,%.4f\n', ...
        res_base.mean_Fdown, res_base.mean_LD, res_base.min_hr*1000, ...
        res_base.stall_time, res_base.stall_events, res_base.rms_az_g, res_base.peak_az_g);
fprintf(fid, 'arhc,%.2f,%.4f,%.3f,%.4f,%d,%.4f,%.4f\n', ...
        res_arhc.mean_Fdown, res_arhc.mean_LD, res_arhc.min_hr*1000, ...
        res_arhc.stall_time, res_arhc.stall_events, res_arhc.rms_az_g, res_arhc.peak_az_g);
fclose(fid);
fprintf('\nSaved summary CSV to: %s\n', csv_path);
end

%% ========================================================================
%  Local Physics & Controller Functions
% =========================================================================

function res = run_sweep(p, mode)
    dt = 0.001; % 1000 Hz integration
    T_end = 10.0;
    N = round(T_end / dt);

    % States: z (CG heave deflection, +down), dz, theta (pitch, +nose down), dtheta
    z = 0.0; dz = 0.0;
    theta = 0.0; dtheta = 0.0;
    u_act_f = 0.0; u_act_r = 0.0;

    sum_Fdown = 0.0;
    sum_LD = 0.0;
    min_hr = 1.0;
    stall_time = 0.0;
    stall_events = 0;
    was_stalled = false;
    az_hist = zeros(1, N);

    for k = 1:N
        t = (k - 1) * dt;
        % Speed ramps smoothly 180 km/h (50 m/s) -> 310 km/h (86.11 m/s)
        v = 50.0 + 36.11 * (t / T_end);
        q_dyn = 0.5 * p.rho * v^2;

        % Multi-frequency road bumps (+/- 4 mm undulation)
        z_road_f = 0.0025 * sin(2*pi*2.8*t) + 0.0015 * sin(2*pi*6.1*t);
        z_road_r = 0.0025 * sin(2*pi*2.8*(t - p.L/v)) + 0.0015 * sin(2*pi*6.1*(t - p.L/v));

        % Instantaneous front & rear ride heights [m]
        hf = max(0.002, p.hf_0 - z - p.a * theta + z_road_f);
        hr = max(0.002, p.hr_0 - z + p.b * theta + z_road_r);
        min_hr = min(min_hr, hr);

        % Ground-effect diffuser aero map with viscous stall below 20 mm
        [Cl_diff, Cd_diff, cop_diff, is_stalled] = diffuser_aero(hf, hr, p);
        if is_stalled
            stall_time = stall_time + dt;
            if ~was_stalled
                stall_events = stall_events + 1;
            end
        end
        was_stalled = is_stalled;

        Cl_tot = p.Cl_wing + Cl_diff;
        Cd_tot = p.Cd_0 + Cd_diff;
        F_down = q_dyn * p.A_ref * Cl_tot;
        F_drag = q_dyn * p.A_ref * Cd_tot;

        % Split downforce to front & rear axles
        cop_tot = 0.44 * (p.Cl_wing / Cl_tot) + cop_diff * (Cl_diff / Cl_tot);
        F_down_f = F_down * cop_tot;
        F_down_r = F_down * (1.0 - cop_tot);

        % Suspension deflections (+compression)
        def_f = z + p.a * theta - z_road_f;
        def_r = z - p.b * theta - z_road_r;
        ddef_f = dz + p.a * dtheta;
        ddef_r = dz - p.b * dtheta;

        % Active Ride-Height & Rake Control (ARHC)
        if strcmp(mode, 'passive')
            cmd_f = 0.0;
            cmd_r = 0.0;
        else
            % Unilateral upward-only support: never pull the floor into the road.
            % Feedforward cancels excess aero compression; feedback + skyhook
            % holds rear ride height cleanly at ~24-25 mm above the 20 mm stall cliff.
            hr_target = 0.0255;
            hf_target = 0.0215;
            cmd_f = max(0.0, 0.50 * F_down_f + 160000.0 * (hf_target - hf) + 5500.0 * (dz + p.a * dtheta));
            cmd_r = max(0.0, 0.50 * F_down_r + 220000.0 * (hr_target - hr) + 6500.0 * (dz - p.b * dtheta));
            if hr < 0.0235
                % Nonlinear barrier push before reaching 20 mm stall cliff
                cmd_r = cmd_r + 350000.0 * (0.0235 - hr);
            end
        end

        cmd_f = max(-p.F_act_max, min(p.F_act_max, cmd_f));
        cmd_r = max(-p.F_act_max, min(p.F_act_max, cmd_r));
        u_act_f = u_act_f + (dt / p.tau_act) * (cmd_f - u_act_f);
        u_act_r = u_act_r + (dt / p.tau_act) * (cmd_r - u_act_r);

        % Total suspension restoring forces (upward)
        Fs_f = p.kf * def_f + p.cf * ddef_f + u_act_f;
        Fs_r = p.kr * def_r + p.cr * ddef_r + u_act_r;

        % 2-DOF Heave (+down) & Pitch (+nose down) dynamics
        ddz = (F_down_f + F_down_r - Fs_f - Fs_r) / p.m;
        ddtheta = ((F_down_f - Fs_f) * p.a - (F_down_r - Fs_r) * p.b) / p.Iy;

        dz = dz + ddz * dt;
        z  = z + dz * dt;
        dtheta = dtheta + ddtheta * dt;
        theta  = theta + dtheta * dt;

        sum_Fdown = sum_Fdown + F_down;
        sum_LD = sum_LD + (F_down / max(1.0, F_drag));
        az_hist(k) = abs(ddz) / 9.81;
    end

    res.mean_Fdown   = sum_Fdown / N;
    res.mean_LD      = sum_LD / N;
    res.min_hr       = min_hr;
    res.stall_time   = stall_time;
    res.stall_events = stall_events;
    res.rms_az_g     = sqrt(mean(az_hist.^2));
    res.peak_az_g    = max(az_hist);
end

function [Cl_diff, Cd_diff, cop_diff, is_stalled] = diffuser_aero(hf, hr, p)
    % Ground-effect diffuser Cl rises as hr drops, then stalls sharply < 20 mm
    if hr >= p.h_stall
        % Attached Venturi regime: downforce increases hyperbolically near ground
        Cl_diff = 1.15 * (0.045 / hr)^0.65;
        Cl_diff = min(2.45, Cl_diff);
        Cd_diff = 0.08 + 0.04 * Cl_diff;
        cop_diff = 0.48 + 0.04 * max(0, (hr - hf) / 0.02); % rake shifts CoP
        is_stalled = false;
    else
        % Viscous boundary-layer blockage & diffuser stall (< 20 mm)
        stall_ratio = max(0.25, (hr / p.h_stall)^1.8);
        Cl_diff = 0.95 * stall_ratio;
        Cd_diff = 0.28; % Separation wake drag spike
        cop_diff = 0.58; % Sudden forward aero shift
        is_stalled = true;
    end
end
