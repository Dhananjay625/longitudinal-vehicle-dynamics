% Parameters
m = 1640;                % kg
g = 9.8;                 % m/s^2
wheel_radius = 0.335;    % m
gear_ratios = [3.91, 2.29, 1.61, 1.27, 1.00, 0.84, 0.67];
final_drive_ratio = 3.67;
driveline_efficiency = 0.88;

C_d = 0.36;
A = 2.10;                % m^2
air_density = 1.225;     % kg/m^3
Crr = 0.012;
grade_angle = 0;        % rad\

rpm = [1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500];
torque = [420, 550, 630, 630, 630, 630, 620, 600, 570, 540, 500, 460]; % Nm
redline_rpm = 7000;
shift_rpm = 6900;

%%  Plots
plot_t   = [];
plot_v   = [];
plot_rpm = [];
plot_a   = [];

%% Engine Torque Plot
figure;
plot(rpm, torque, 'o-', 'LineWidth', 1.5);
grid on;
xlabel('Engine Speed (rpm)');
ylabel('Torque (N·m)');
title('Engine Torque vs RPM');

%% Engine Power plot
omega_curve = 2*pi*rpm/60;        % rad/s
P_kW_curve  = torque .* omega_curve / 1000;

figure;
plot(rpm, P_kW_curve, 'o-', 'LineWidth', 1.5);
grid on;
xlabel('Engine Speed (rpm)');
ylabel('Power (kW)');
title('Engine Power vs RPM');

%% Time Plot
figure;

subplot(3,1,1);
h_speed = plot(NaN, NaN, 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Speed (km/h)');
title('Speed vs Time');
grid on;

subplot(3,1,2);
h_rpm = plot(NaN, NaN, 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Engine RPM');
title('RPM vs Time');
grid on;

subplot(3,1,3);
h_acc = plot(NaN, NaN, 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
title('Acceleration vs Time');
grid on;

% Simulation
v = 0;           % speed of the vehicle m/s
dt = 0.01;
t = 0;

gear = 1;
num_gears = length(gear_ratios);


while gear < num_gears


    w_w = v/wheel_radius;
    w_e = w_w * gear_ratios(gear) * final_drive_ratio;
    rpm_i = w_e * (60/(2*pi));
    rpm_i = max(rpm_i, 1000); 

    % Shifting
    if rpm_i >= shift_rpm && gear < num_gears
        gear = gear + 1;
        w_e = w_w * gear_ratios(gear) * final_drive_ratio;
        rpm_i = w_e * (60/(2*pi));
    end

    % Engine/Wheel Torque
    t_e = interp1(rpm, torque, rpm_i, 'linear', 'extrap');
    t_w = t_e * gear_ratios(gear) * final_drive_ratio * driveline_efficiency;
    
    % Tractive Force with limit
    F_tractive = t_w/wheel_radius;
    mu = 0.9;  
    F_max = mu * m * g;
    F_tractive = min(F_tractive, F_max);
    
    % Resistive Forces
    Aerodynamic_drag = 0.5 * air_density * C_d * A * v*v;
    Rolling_resistance = Crr * m * g;
    grade_resistance = m * g * sin(grade_angle);
    F_resistive = Aerodynamic_drag + Rolling_resistance + grade_resistance;
    
    % Acceleration
    a = (F_tractive - F_resistive)/m;
    v = v + (a*dt);
    t = t+dt;

    % Prining out the gear and speed
    fprintf('Gear %d | Speed %.1f km/h | RPM %.0f | a %.2f\n', ...
        gear, v*3.6, rpm_i, a);


    % Update plots
    plot_t(end+1)   = t;
    plot_v(end+1)   = v;
    plot_rpm(end+1) = rpm_i;
    plot_a(end+1)   = a;
    

    set(h_speed, 'XData', plot_t, 'YData', plot_v * 3.6);  % convert to km/h
    set(h_rpm,   'XData', plot_t, 'YData', plot_rpm);
    set(h_acc,   'XData', plot_t, 'YData', plot_a);

    drawnow;
    
end



%% 

clear; clc; close all;

%% REDUCED-ORDER F1 LONGITUDINAL MODEL
% This model is intended for telemetry-informed lap analysis,
% not exact team-level vehicle replication.

%% PARAMETERS
m = 780;                 % kg, effective mass
g = 9.81;                % m/s^2
rho = 1.225;             % air density (kg/m^3)

CdA = 1.10;              % effective drag area (m^2)
ClA = 3.20;              % effective downforce area (m^2)

Crr = 0.005;             % rolling resistance coefficient
mu = 1.75;               % effective friction coefficient

Pmax = 750000;           % W, effective max combined power
F_brake_max = 45000;     % N, effective max braking force

grade_angle = 0;         % rad, assumed flat track

%% SIMULATION SETTINGS
dt = 0.01;               % time step (s)
t_end = 20;              % total simulation time (s)

% Initial conditions
t = 0;
v = 1.0;                 % m/s, avoid divide-by-zero at start
s = 0;                   % distance (m)

%% DRIVER INPUTS
% For now, use simple full-throttle straight-line simulation.
% Later these can come from telemetry or custom scenarios.

% throttle = 1 means full throttle
% brake = 0 means no braking
% You can replace this later with arrays from FastF1-based processing.

%% STORAGE
plot_t      = [];
plot_s      = [];
plot_v      = [];
plot_a      = [];
plot_Fdrive = [];
plot_Fdrag  = [];
plot_Fdown  = [];
plot_Fbrake = [];
plot_Fres   = [];
plot_mode   = [];   % 1 = traction limited, 2 = power limited

%% PLOTS
figure;

subplot(4,1,1);
h1 = plot(NaN, NaN, 'LineWidth', 1.5);
xlabel('Distance (m)');
ylabel('Speed (km/h)');
title('Speed vs Distance');
grid on;

subplot(4,1,2);
h2 = plot(NaN, NaN, 'LineWidth', 1.5);
xlabel('Distance (m)');
ylabel('Acceleration (m/s^2)');
title('Acceleration vs Distance');
grid on;

subplot(4,1,3);
h3 = plot(NaN, NaN, 'LineWidth', 1.5);
xlabel('Distance (m)');
ylabel('Force (N)');
title('Drive Force vs Distance');
grid on;

subplot(4,1,4);
h4 = plot(NaN, NaN, 'LineWidth', 1.5);
xlabel('Distance (m)');
ylabel('Downforce (N)');
title('Downforce vs Distance');
grid on;

%% MAIN SIMULATION LOOP
while t < t_end

    % -----------------------------
    % DRIVER COMMANDS
    % -----------------------------
    % Simple baseline case:
    throttle_cmd = 1.0;   % full throttle
    brake_cmd    = 0.0;   % no braking

    % -----------------------------
    % AERODYNAMIC FORCES
    % -----------------------------
    F_drag = 0.5 * rho * CdA * v^2;
    F_down = 0.5 * rho * ClA * v^2;

    % -----------------------------
    % NORMAL LOAD AND TRACTION LIMIT
    % -----------------------------
    Fz_total = m*g + F_down;
    F_traction_limit = mu * Fz_total;

    % -----------------------------
    % POWER-LIMITED DRIVE FORCE
    % -----------------------------
    F_power_limit = Pmax / max(v, 1.0);

    % Commanded drive force
    F_drive_available = min(F_traction_limit, F_power_limit);
    F_drive = throttle_cmd * F_drive_available;

    % Determine active limit mode
    if F_traction_limit < F_power_limit
        mode_flag = 1;   % traction-limited
    else
        mode_flag = 2;   % power-limited
    end

    % -----------------------------
    % BRAKING FORCE
    % -----------------------------
    F_brake = brake_cmd * F_brake_max;

    % -----------------------------
    % RESISTIVE FORCES
    % -----------------------------
    F_roll  = Crr * m * g;
    F_grade = m * g * sin(grade_angle);
    F_res   = F_drag + F_roll + F_grade;

    % -----------------------------
    % LONGITUDINAL FORCE BALANCE
    % -----------------------------
    F_net = F_drive - F_brake - F_res;
    a = F_net / m;

    % Prevent negative-speed instability
    if v <= 0 && a < 0
        a = 0;
    end

    % -----------------------------
    % INTEGRATION
    % -----------------------------
    v = v + a*dt;
    v = max(v, 0);

    s = s + v*dt;
    t = t + dt;

    % -----------------------------
    % STORE DATA
    % -----------------------------
    plot_t(end+1)      = t;
    plot_s(end+1)      = s;
    plot_v(end+1)      = v;
    plot_a(end+1)      = a;
    plot_Fdrive(end+1) = F_drive;
    plot_Fdrag(end+1)  = F_drag;
    plot_Fdown(end+1)  = F_down;
    plot_Fbrake(end+1) = F_brake;
    plot_Fres(end+1)   = F_res;
    plot_mode(end+1)   = mode_flag;

    % -----------------------------
    % UPDATE PLOTS
    % -----------------------------
    set(h1, 'XData', plot_s, 'YData', plot_v*3.6);
    set(h2, 'XData', plot_s, 'YData', plot_a);
    set(h3, 'XData', plot_s, 'YData', plot_Fdrive);
    set(h4, 'XData', plot_s, 'YData', plot_Fdown);

    drawnow;
end

%% EXTRA FORCE PLOT
figure;
plot(plot_s, plot_Fdrive, 'LineWidth', 1.5); hold on;
plot(plot_s, plot_Fdrag,  'LineWidth', 1.5);
plot(plot_s, plot_Fres,   'LineWidth', 1.5);
grid on;
xlabel('Distance (m)');
ylabel('Force (N)');
title('Force Balance');
legend('Drive Force','Drag Force','Total Resistive Force');

%% LIMIT MODE PLOT
figure;
stairs(plot_s, plot_mode, 'LineWidth', 1.5);
grid on;
xlabel('Distance (m)');
ylabel('Mode');
title('Active Drive Limit');
yticks([1 2]);
yticklabels({'Traction-limited','Power-limited'});
