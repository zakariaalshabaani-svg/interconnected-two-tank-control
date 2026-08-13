% =============================================================
% TWO-TANK SYSTEM
% FULL STATE FEEDBACK + INTEGRAL CONTROLLER DESIGN
% MATLAB DESIGN SCRIPT
% =============================================================
%
% Project:
% Real-Time Water Level Control of a Coupled Two-Tank System
%
% Controller Type:
% Full State Feedback with Integral Action
%
% =============================================================
% MAIN OBJECTIVE
% =============================================================
%
% The purpose of this script is to:
%
% 1) Use the identified discrete-time state-space model
%    of the coupled two-tank system.
%
% 2) Build an augmented system including integral action
%    to eliminate steady-state error.
%
% 3) Verify controllability of the augmented system.
%
% 4) Design a Full State Feedback controller using:
%
%           Pole Placement Technique
%
% 5) Compute:
%
%       - State feedback gains
%       - Integral gain
%       - Closed-loop poles
%
% 6) Generate final controller constants ready for
%    Arduino real-time implementation.
%
% =============================================================
% CONTROL PRINCIPLE
% =============================================================
%
% The controller uses both tank levels as system states:
%
%               x = [h1  h2]^T
%
% An integral state is added to:
%
%   - remove steady-state error
%   - improve reference tracking
%   - compensate disturbances
%
% The final control law is:
%
%   u = u*
%       - K1*x1
%       - K2*x2
%       - KI*z
%
% where:
%
%   u* : operating point PWM
%   x1 : deviation of tank 1 level
%   x2 : deviation of tank 2 level
%   z  : integral of tracking error
%
% =============================================================
% GENERAL DESIGN ALGORITHM
% =============================================================
%
% STEP 1:
% Load the identified discrete-time state-space model.
%
% STEP 2:
% Define operating point values.
%
% STEP 3:
% Build the augmented system including integral action.
%
% STEP 4:
% Compute controllability matrix and verify:
%
%           rank(C) = number of states
%
% STEP 5:
% Select desired closed-loop poles.
%
% STEP 6:
% Use MATLAB place() function to calculate:
%
%           Kx
%           Ki
%
% STEP 7:
% Verify closed-loop stability.
%
% STEP 8:
% Export final gains for Arduino implementation.
%
% =============================================================
% EXPECTED RESULTS
% =============================================================
%
% The designed controller should provide:
%
%   - Stable closed-loop response
%   - Accurate tracking
%   - Near-zero steady-state error
%   - Fast response
%   - Smooth practical control action
%
% =============================================================


clc; clear; close all;

%% Final identified model
Ad = [0.9632  0.0414;
      0.0326  0.9646];

Bd = [0.0005506;
      0.0001415];

Ts = 0.2733;

%% Operating point
u_star  = 110.2989;
h1_star = 9.6716;
h2_star = 10.4760;

%% Output to control: h2
C2 = [0 1];

%% Augmented system with integral action
A_aug = [Ad zeros(2,1);
        -C2 1];

B_aug = [Bd;
         0];

%% Controllability
Co_aug = ctrb(A_aug, B_aug);
rank_aug = rank(Co_aug);

fprintf('\n========== AUGMENTED CONTROLLABILITY ==========\n');
disp(Co_aug);
fprintf('Rank = %d\n', rank_aug);

%% Modified pole placement
% ????? ???????? ???? ???? ?????? steady-state error
poles = [0.90 0.92 0.94];

K_aug = place(A_aug, B_aug, poles);

Kx = K_aug(1:2);
Ki = K_aug(3);

fprintf('\n========== MODIFIED CONTROLLER GAINS ==========\n');
fprintf('Kx = [%.6f  %.6f]\n', Kx(1), Kx(2));
fprintf('Ki = %.6f\n', Ki);

%% Closed-loop poles
Acl = A_aug - B_aug*K_aug;
cl_poles = eig(Acl);

fprintf('\n========== CLOSED LOOP POLES ==========\n');
disp(cl_poles);

%% Arduino constants
fprintf('\n========== ARDUINO CONSTANTS ==========\n');
fprintf('const double U_STAR  = %.6f;\n', u_star);
fprintf('const double H1_STAR = %.6f;\n', h1_star);
fprintf('const double H2_STAR = %.6f;\n', h2_star);
fprintf('const double K1 = %.6f;\n', Kx(1));
fprintf('const double K2 = %.6f;\n', Kx(2));
fprintf('const double KI = %.6f;\n', Ki);