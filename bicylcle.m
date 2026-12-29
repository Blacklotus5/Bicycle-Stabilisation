%% Bicycle Stabilisation Project
% Based on the Benchmark Bicycle Model (Meijaard et al., 2007)
clear; clc; close all;

%% 1. Define Benchmark Bicycle Parameters
g = 9.81; % Gravity

% Benchmark Matrices (Pre-calculated for a standard bicycle)
M  = [80.81722, 2.31941; 
      2.31941,  0.29710];
  
C  = [0,      33.86641; 
     -0.85038, 2.86851];

K0 = [-80.95, -2.59952; 
      -2.59952, -0.80329];

K2 = [0, 76.59734; 
      0, 2.65432];

%% 2. Stability Analysis: Finding the Stable Velocity Range
v_range = 0:0.1:10; % Velocity from 0 to 10 m/s
eigenvalues = zeros(4, length(v_range));

for i = 1:length(v_range)
    v = v_range(i);
    
    % Construct State-Space A matrix for current velocity
    A_bottom_left = -inv(M) * (g*K0 + v^2*K2);
    A_bottom_right = -inv(M) * (v*C);
    
    A = [zeros(2,2), eye(2);
         A_bottom_left, A_bottom_right];
     
    % Calculate and store poles (eigenvalues)
    eigenvalues(:, i) = eig(A);
end

% Plot Root trajectories vs Velocity
figure(1);
plot(v_range, real(eigenvalues), 'LineWidth', 2);
grid on;
title('Eigenvalue Real Parts vs. Forward Velocity (v)');
xlabel('Velocity (m/s)');
ylabel('Real Part of Eigenvalues (sec^{-1})');
legend('Pole 1', 'Pole 2', 'Pole 3', 'Pole 4');
xline(4.3, 'r--', 'Weave Stable');
xline(6.0, 'r--', 'Capsize Unstable');
% Note: The bike is naturally stable where ALL lines are below 0 (approx 4.3 to 6.0 m/s)

%% 3. Controller Design at an Unstable Velocity (v = 2 m/s)
v_design = 2.0; % Choosing a low speed where the bike falls over (unstable)

A_des = [zeros(2,2), eye(2);
         -inv(M)*(g*K0 + v_design^2*K2), -inv(M)*(v_design*C)];
B_des = [zeros(2,1); 
         inv(M)*[0; 1]]; % Input is steering torque (T_delta)

% We want to control Lean Angle (phi), which is the 1st state
C_mat = [1, 0, 0, 0]; 
D_mat = 0;

% Create State-Space and Transfer Function Plant
sys_ss = ss(A_des, B_des, C_mat, D_mat);
sys_tf = tf(sys_ss);

%% 4. PID Design and Plotting
% Design a PD controller (Proportional for lean, Derivative for roll rate)
% A standard PID tune can be done using the pidtune command
[C_pid, info] = pidtune(sys_tf, 'PID');

disp('Designed PID Controller:');
C_pid

% Create Open-Loop and Closed-Loop systems
L = C_pid * sys_tf; % Open Loop (Controller * Plant)
T = feedback(L, 1); % Closed Loop

%% 5. Generate Nyquist, Bode, and Root Locus Plots
figure(2);
subplot(2,2,1);
rlocus(sys_tf);
title('Root Locus of Open-Loop Plant (v = 2 m/s)');

subplot(2,2,2);
rlocus(L);
title('Root Locus with PID Controller');

subplot(2,2,3);
margin(L);
title('Bode Plot & Stability Margins');

subplot(2,2,4);
nyquist(L);
title('Nyquist Plot');
xlim([-2 2]); ylim([-2 2]);

%% 6. Time-Domain Simulation (Step Response)
figure(3);
step(T);
title('Closed-Loop Step Response (Lean Angle to Steer Torque Command)');
ylabel('Lean Angle (rad)');
grid on;