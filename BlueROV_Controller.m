clc; clear; close all;

% === MPC SETUP FOR BlueROV2 Heavy (8-Thruster Standard) ===
% Vehicle: BlueROV2
% Config:  8 Thrusters (Vector Layout)

params = [];
params.Ts = 0.1; % Sample time (10Hz)

% === BlueROV2 PHYSICAL PARAMETERS ===
% Standard parameters for the BlueROV2 in Simulator
params.mass = 13.0;
params.W = params.mass * 9.81; % Weight in Newtons
params.B = params.W; % Buoyancy - assumes neutrally buoyant
params.BGz = 0.049; % Distance between CoG and Center of Buoyancy (meters)

% Moments of Inertia (kg*m^2)
params.Ixx = 0.26;
params.Iyy = 0.23;
params.Izz = 0.37;

% Added Mass (Hydrodynamic - SDF has this at 0 for BlueROV2) 
params.M_add = zeros(6);

% Linear Damping
params.D = diag([58.42, 55.137, 124.818, 4.0, 4.0, 4.0]); 

% === 8-THRUSTER CONFIGURATION (Standard Vector Layout) ===
% T1-T4: Horizontal (Vector), T5-T8: Vertical
d2r = pi/180;
params.thrusters = struct(...
    'alpha', {3*pi/4, -3*pi/4, pi/4, -pi/4, 0, 0, 0, 0}, ... % thrusters 1:4 angled at 45 degrees, 5:8 pointed straight up/down
    'beta',  {pi/2, pi/2, pi/2, pi/2, 0, 0, 0, 0, }, ...       % pi/2=Horizontal, 0=Vertical
    'x',     {0.14, 0.14, -0.15, -0.15, 0.118, 0.118, -0.118, -0.118}, ... % distance forward/backward from CoG
    'y',     {0.092, -0.092, 0.092, -0.092, 0.215, -0.215, 0.215, -0.215}, ... % Left/Right positions
    'z',     {0, 0, 0, 0, -0.053, -0.053, -0.053, -0.053}, ... % Horizontal are lower, Vertical are higher
    'fmin',  repmat({-50}, 1, 8), ... % Max Reverse Force (Newtons)
    'fmax',  repmat({50}, 1, 8), ... % Max Forward Force (Newtons)
    'w',     repmat({1}, 1, 8) );

% === BUILD PLANT MODEL ===
out = buildPlant(params);
sysc = out.sysc; 
sysd = out.sysd;
Ts   = out.Ts;

% === MPC DESIGN ===
% Augment system for observability
% Necessary to prevent Kalman Filter Error - result is that there is very
% small continous usage of thrusters as the 0.999 pulls the model back a
% bit to allow the system to be obersvable
A_aug = sysd.A;
A_aug(1:6, 1:6) = 0.999 * eye(6); % Tiny decay to prevent integrator drift calc issues
sysd_aug = ss(A_aug, sysd.B, sysd.C, sysd.D, Ts);
% sysd_aug = sysd;

% Label Signals
sysd_aug = setmpcsignals(sysd_aug, 'MV', 1:8, 'MO', 1:12);
sysd_aug.StateName = sysd.StateName;
sysd_aug.InputName = sysd.InputName;
sysd_aug.OutputName = sysd.OutputName;

% Create MPC Object
mpcobj = mpc(sysd_aug, Ts, 40, 5);

for i = 1:8
    mpcobj.MV(i).ScaleFactor = 50;
end

% Scale factor to normalize math for matrices
for i = 1:3
    mpcobj.OV(i).ScaleFactor = 10; % X, Y, Z (works in tens)
end

for i = 4:6
    mpcobj.OV(i).ScaleFactor = 3.14; % Roll, Pitch, Yaw (Radians- 0 to pi)
end

for i = 7:12
    mpcobj.OV(i).ScaleFactor = 2; % Velocities ~ 2m/s
end

% Apply Thruster Limits (Loop runs 8 times now)
for i = 1:length(out.fmin)
    mpcobj.MV(i).Min = out.fmin(i);
    mpcobj.MV(i).Max = out.fmax(i);
    mpcobj.MV(i).RateMin = -20; 
    mpcobj.MV(i).RateMax = 20;
end

% Tuning Weights
% Output Weights
% Order: [x y z phi theta psi u v w p q r]
% Velocity weights lower to encourage more movement of model
% Position weights high because we want vehicle to be accurate position
% wise
% Increasing first 3 weights will allow for lower positioning error
mpcobj.Weights.OutputVariables = [100 100 100 100 100 100 20 20 20 20 20 20]; 

% Input Weights: Minimal penalty to allow thrusters to work against current
% We use 8 values here for the 8 thrusters
mpcobj.Weights.ManipulatedVariables = 0.05 * ones(1, 8);

% Set the weight of changing throttle
mpcobj.Weights.ManipulatedVariablesRate = 0.01 * ones(1,8);

% Allow the min/max power a little flexibility to help the solver
% This softens the limits instead of it being exactly +-50N of force
% Newly set to 0 for lighter BlueROV2, dont need to be ass aggresive with
% thrusters
for i = 1:8
    mpcobj.MV(i).MinECR = 0;
    mpcobj.MV(i).MaxECR = 0;
end

% Nominal Values (Station Keeping)
mpcobj.Model.Nominal.X = zeros(12,1);
mpcobj.Model.Nominal.U = zeros(8, 1); 
mpcobj.Model.Nominal.Y = zeros(12,1);
mpcobj.Model.Nominal.DX = zeros(12,1);

% Display System Summary
fprintf('\n=== MPC Ready: BlueROV2 (8-Thruster Standard) ===\n');
% fprintf('Mass: %.2f kg\n', params.mass);
% fprintf('Total Max Vertical Thrust: %.0f N\n', 4 * out.fmax(5)); 
% fprintf('Opening MPC Designer...\n');

mpcDesigner(mpcobj);

mpcstateobj = mpcstate(mpcobj);
save bluerov_controller.mat mpcobj mpcstateobj


% === BUILD PLANT FUNCTION ===
function out = buildPlant(params)
    m = params.mass;
    Ixx = params.Ixx; Iyy = params.Iyy; Izz = params.Izz;
    
    % Mass Matrix (Rigid Body + Added Mass)
    M_rb = [ m*eye(3), zeros(3); zeros(3), diag([Ixx,Iyy,Izz]) ];
    if isfield(params,'M_add') && ~isempty(params.M_add)
        M = M_rb + params.M_add;
    else
        M = M_rb;
    end
    
    % Damping Matrix
    D = params.D;
    
    % Thruster Allocation Matrix (B)
    thr = params.thrusters;
    n = numel(thr);
    B = zeros(6,n);
    
    for i = 1:n
        alpha = thr(i).alpha;
        beta  = thr(i).beta;
        xi = thr(i).x; yi = thr(i).y; zi = thr(i).z;
        
        % Force decomposition
        % Horizontal plane (x,y) depends on alpha
        % Vertical plane (z) depends on beta (pi/2 = up)
        
        % Component breakdown:
        % Thrust vector T in body frame:
        % Tx = F * sin(beta) * cos(alpha)
        % Ty = F * sin(beta) * sin(alpha)
        % Tz = F * cos(beta)  (Note: cos(beta) because +z is DOWN in NED, but thruster facing UP pushes vehicle DOWN)
        
        % For standard ROV conventions where beta=0 means thruster points UP (force DOWN):
        Fx = sin(beta) * cos(alpha);
        Fy = sin(beta) * sin(alpha);
        Fz = cos(beta); 
        
        % Moments (Cross Product: r x F)
        Mx = yi*Fz - zi*Fy;
        My = zi*Fx - xi*Fz;
        Mz = xi*Fy - yi*Fx;
        
        B(:,i) = [Fx; Fy; Fz; Mx; My; Mz];
    end
    
    % State Space Matrices
    % State: [x y z phi theta psi u v w p q r]
    W = m * 9.81;

    % Default BGz to 0.15 if it doesn't exist
    if isfield(params, 'BGz'), BGz = params.BGz; else, BGz = 0.15; end

    % matrices for buoyancy
    G_rest = zeros(6,6);
    G_rest(4,4) = W * BGz; % Spring pushing Roll flat - Roll stiffness
    G_rest(5,5) = W * BGz; % Pitch stiffness

    A = zeros(12,12);
    A(1:6, 7:12) = eye(6);       % Kinematics
    A(7:12, 1:6) = -(M \ G_rest); % Restore velocity based on tilt
    A(7:12, 7:12) = -(M \ D);    % Dynamics
    
    B_u = zeros(12, n);
    B_u(7:12, :) = M \ B;        % Forces to Acceleration
    
    C = eye(12);
    Dmat = zeros(12, n);
    
    sysc = ss(A, B_u, C, Dmat);
    sysc.StateName = {'x', 'y', 'z', 'phi', 'theta', 'psi', 'u', 'v', 'w', 'p', 'q', 'r'};
    sysc.InputName = arrayfun(@(i) sprintf('Thruster_%d', i), 1:n, 'UniformOutput', false);
    sysc.OutputName = sysc.StateName;
    
    % Discretize
    sysd = c2d(sysc, params.Ts, 'zoh');
    sysd = setmpcsignals(sysd, 'MV', 1:n, 'MO', 1:12);
    
    % Outputs
    out.sysc = sysc;
    out.sysd = sysd;
    out.Ts = params.Ts;
    out.fmin = [thr.fmin];
    out.fmax = [thr.fmax];
    out.w = [thr.w];
end